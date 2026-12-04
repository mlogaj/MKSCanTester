//! gs_usb [`CanTransport`] implementation with background I/O threads.

use std::io;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, PoisonError};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use crossbeam_channel::{Receiver, RecvTimeoutError, Sender, TryRecvError, TrySendError};

use super::codec::{
    self, BitTiming, BtConst, DeviceConfig, ErrorFrame, HostFrame, MODE_RESET, MODE_START,
};
use super::device::{
    GsUsbBulkIn, GsUsbBulkOut, GsUsbControl, GsUsbDeviceInfo, GsUsbParts, UsbError, list_devices,
    open_nusb, select_device,
};
use crate::{Bitrate, CanTransport, Frame, TransportError};

/// Tunables for [`GsUsbTransport`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct GsUsbOptions {
    /// CAN bitrate.
    pub bitrate: Bitrate,
    /// Sample point in per mille used for the bit timing calculation.
    pub sample_point_permille: u32,
    /// CAN channel of the adapter (always 0 for the CANable).
    pub channel: u8,
    /// Bulk IN wait per read. Bounds how long the reader thread needs to notice shutdown.
    pub read_timeout: Duration,
    /// Maximum time to hand one frame to the adapter.
    pub write_timeout: Duration,
    /// Maximum number of transmitted frames waiting for their echo.
    pub max_in_flight: usize,
    /// A frame not echoed within this time is considered lost (typically not acknowledged on
    /// the bus) and its echo slot is reused.
    pub echo_timeout: Duration,
    /// Capacity of the transmit queue.
    pub tx_queue_len: usize,
    /// Capacity of the receive queue; frames arriving while it is full are dropped and counted
    /// in [`GsUsbStats::rx_dropped`].
    pub rx_queue_len: usize,
}

impl GsUsbOptions {
    /// Default options with the given bitrate.
    pub fn new(bitrate: Bitrate) -> Self {
        Self {
            bitrate,
            sample_point_permille: codec::DEFAULT_SAMPLE_POINT_PERMILLE,
            channel: 0,
            read_timeout: Duration::from_millis(20),
            write_timeout: Duration::from_millis(500),
            // The Linux driver keeps at most 10 frames in flight.
            max_in_flight: 8,
            echo_timeout: Duration::from_secs(1),
            tx_queue_len: 256,
            rx_queue_len: 4096,
        }
    }
}

impl Default for GsUsbOptions {
    fn default() -> Self {
        Self::new(Bitrate::default())
    }
}

/// Counters collected by a [`GsUsbTransport`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct GsUsbStats {
    /// Standard data frames received and queued for [`CanTransport::recv`].
    pub rx_frames: u64,
    /// Frames handed to the adapter.
    pub tx_submitted: u64,
    /// Transmitted frames confirmed by their echo (sent on the bus).
    pub tx_echoed: u64,
    /// Frames whose echo never arrived within [`GsUsbOptions::echo_timeout`].
    pub tx_lost: u64,
    /// Echoes with an unknown echo ID.
    pub unknown_echoes: u64,
    /// Error frames reported by the adapter.
    pub error_frames: u64,
    /// Overflow notifications (frames lost in the adapter).
    pub overflows: u64,
    /// Received extended or remote frames, which are not supported and were ignored.
    pub ignored_frames: u64,
    /// Transfers that could not be decoded.
    pub decode_errors: u64,
    /// Received items dropped because the receive queue was full.
    pub rx_dropped: u64,
}

/// Bookkeeping of transmitted frames waiting for their echo; the index is the echo ID.
#[derive(Debug)]
struct EchoSlots {
    sent_at: Vec<Option<Instant>>,
}

impl EchoSlots {
    fn new(n: usize) -> Self {
        Self {
            sent_at: vec![None; n.max(1)],
        }
    }

    fn acquire(&mut self, now: Instant) -> Option<u32> {
        let (i, slot) = self
            .sent_at
            .iter_mut()
            .enumerate()
            .find(|(_, s)| s.is_none())?;
        *slot = Some(now);
        u32::try_from(i).ok()
    }

    fn release(&mut self, echo_id: u32) -> bool {
        usize::try_from(echo_id)
            .ok()
            .and_then(|i| self.sent_at.get_mut(i))
            .and_then(Option::take)
            .is_some()
    }

    /// Frees slots older than `timeout`; returns how many.
    fn expire(&mut self, now: Instant, timeout: Duration) -> usize {
        let mut n = 0;
        for slot in &mut self.sent_at {
            if slot.is_some_and(|t| now.duration_since(t) >= timeout) {
                *slot = None;
                n += 1;
            }
        }
        n
    }
}

/// State shared between the transport handle and its I/O threads.
#[derive(Debug)]
struct Shared {
    stop: AtomicBool,
    closing: AtomicBool,
    disconnected: AtomicBool,
    echo: Mutex<EchoSlots>,
    rx_frames: AtomicU64,
    tx_submitted: AtomicU64,
    tx_echoed: AtomicU64,
    tx_lost: AtomicU64,
    unknown_echoes: AtomicU64,
    error_frames: AtomicU64,
    overflows: AtomicU64,
    ignored_frames: AtomicU64,
    decode_errors: AtomicU64,
    rx_dropped: AtomicU64,
}

impl Shared {
    fn new(max_in_flight: usize) -> Self {
        Self {
            stop: AtomicBool::new(false),
            closing: AtomicBool::new(false),
            disconnected: AtomicBool::new(false),
            echo: Mutex::new(EchoSlots::new(max_in_flight)),
            rx_frames: AtomicU64::new(0),
            tx_submitted: AtomicU64::new(0),
            tx_echoed: AtomicU64::new(0),
            tx_lost: AtomicU64::new(0),
            unknown_echoes: AtomicU64::new(0),
            error_frames: AtomicU64::new(0),
            overflows: AtomicU64::new(0),
            ignored_frames: AtomicU64::new(0),
            decode_errors: AtomicU64::new(0),
            rx_dropped: AtomicU64::new(0),
        }
    }

    fn bump(counter: &AtomicU64) {
        counter.fetch_add(1, Ordering::Relaxed);
    }

    fn echo(&self) -> std::sync::MutexGuard<'_, EchoSlots> {
        self.echo.lock().unwrap_or_else(PoisonError::into_inner)
    }

    fn mark_disconnected(&self) {
        self.disconnected.store(true, Ordering::Release);
    }

    fn is_disconnected(&self) -> bool {
        self.disconnected.load(Ordering::Acquire)
    }
}

type RxItem = Result<Frame, TransportError>;

/// What the adapter reported while the channel was set up.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GsUsbSetup {
    /// `GS_USB_BREQ_DEVICE_CONFIG` answer.
    pub device: DeviceConfig,
    /// `GS_USB_BREQ_BT_CONST` answer of the channel.
    pub bt_const: BtConst,
    /// Bit timing sent with `GS_USB_BREQ_BITTIMING`.
    pub timing: BitTiming,
}

/// CAN transport for adapters with candleLight (gs_usb) firmware, such as the CANable /
/// CANable Pro, accessed through `nusb` (WinUSB on Windows, usbfs on Linux, IOKit on macOS).
///
/// Opening sends `HOST_FORMAT`, reads `DEVICE_CONFIG`, resets the channel (`MODE` reset,
/// discards a stale session), reads `BT_CONST`, computes and sends `BITTIMING` and starts the
/// channel (`MODE` start). A reader thread decodes bulk IN transfers into a queue consumed by
/// [`CanTransport::recv`]; a writer thread sends frames queued by [`CanTransport::send`] on the
/// bulk OUT endpoint. Every transmitted frame carries an echo ID; the adapter returns it once
/// the frame is on the bus. Echoes are counted, not reported as received frames. Dropping the
/// transport flushes the queue, resets the channel and joins both threads.
///
/// Error reporting from [`CanTransport::recv`]:
/// * [`TransportError::Disconnected`] – the adapter is gone (unplugged, USB failure); fatal.
/// * [`TransportError::Bus`] – error frame from the adapter (bus off, error passive, no ACK…),
///   receive overflow, or transmitted frames that were never echoed; non-fatal.
/// * [`TransportError::Io`] with [`io::ErrorKind::TimedOut`] – the adapter did not accept a
///   frame in time; non-fatal.
#[derive(Debug)]
pub struct GsUsbTransport {
    description: String,
    setup: GsUsbSetup,
    channel: u8,
    control: Option<ControlHandle>,
    tx: Option<Sender<Frame>>,
    rx: Receiver<RxItem>,
    shared: Arc<Shared>,
    writer: Option<JoinHandle<()>>,
    reader: Option<JoinHandle<()>>,
}

/// Wrapper to give the boxed control channel a `Debug` impl.
struct ControlHandle(Box<dyn GsUsbControl>);

impl std::fmt::Debug for ControlHandle {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("ControlHandle")
    }
}

impl GsUsbTransport {
    /// Opens the adapter selected by `selector` (serial number, `bus:address` or index in
    /// [`list_devices`]; empty = first adapter) at `bitrate`.
    pub fn open(selector: &str, bitrate: Bitrate) -> Result<Self, TransportError> {
        Self::open_with_options(selector, GsUsbOptions::new(bitrate))
    }

    /// Like [`GsUsbTransport::open`] with explicit [`GsUsbOptions`].
    pub fn open_with_options(
        selector: &str,
        options: GsUsbOptions,
    ) -> Result<Self, TransportError> {
        let devices = list_devices()?;
        let info = select_device(&devices, selector)?;
        Self::open_device(info, options)
    }

    /// Opens the adapter `info` found by [`list_devices`].
    pub fn open_device(
        info: &GsUsbDeviceInfo,
        options: GsUsbOptions,
    ) -> Result<Self, TransportError> {
        tracing::info!(device = %info.label(), bitrate = %options.bitrate, "opening gs_usb adapter");
        let parts = open_nusb(info)?;
        let description = format!("gs_usb {} @ {}", info.id(), options.bitrate);
        Self::from_parts(parts, options, description)
    }

    /// Runs the gs_usb protocol over arbitrary control/bulk channels (used with a mock device
    /// in tests).
    ///
    /// [`GsUsbBulkIn::read`] must return within about [`GsUsbOptions::read_timeout`],
    /// otherwise dropping the transport hangs. [`UsbError::Timeout`] from a read is treated as
    /// "no data", any other read or write error (except a write timeout) as a disconnect.
    pub fn from_parts(
        parts: GsUsbParts,
        options: GsUsbOptions,
        description: String,
    ) -> Result<Self, TransportError> {
        let GsUsbParts {
            mut control,
            bulk_in,
            bulk_out,
        } = parts;
        let setup = handshake(control.as_mut(), &options)?;
        tracing::info!(
            channels = setup.device.channels,
            sw_version = setup.device.sw_version,
            hw_version = setup.device.hw_version,
            fclk = setup.bt_const.fclk_can,
            timing = %setup.timing,
            "gs_usb channel started"
        );

        let shared = Arc::new(Shared::new(options.max_in_flight));
        let (rx_sender, rx) = crossbeam_channel::bounded(options.rx_queue_len.max(1));
        let (tx, tx_receiver) = crossbeam_channel::bounded(options.tx_queue_len.max(1));
        let timestamps = false;

        let reader_shared = Arc::clone(&shared);
        let reader_out = rx_sender.clone();
        let reader_options = options.clone();
        let reader = thread::Builder::new()
            .name("gs_usb-rx".into())
            .spawn(move || {
                reader_loop(
                    bulk_in,
                    &reader_options,
                    timestamps,
                    &reader_shared,
                    &reader_out,
                );
            });
        let reader = match reader {
            Ok(h) => h,
            Err(e) => {
                stop_channel(control.as_mut(), options.channel);
                return Err(TransportError::Open(format!(
                    "cannot spawn reader thread: {e}"
                )));
            }
        };

        let writer_shared = Arc::clone(&shared);
        let writer_options = options.clone();
        let writer = thread::Builder::new()
            .name("gs_usb-tx".into())
            .spawn(move || {
                writer_loop(
                    bulk_out,
                    &tx_receiver,
                    &writer_options,
                    &writer_shared,
                    &rx_sender,
                );
            });
        let writer = match writer {
            Ok(h) => h,
            Err(e) => {
                shared.stop.store(true, Ordering::Release);
                let _ = reader.join();
                stop_channel(control.as_mut(), options.channel);
                return Err(TransportError::Open(format!(
                    "cannot spawn writer thread: {e}"
                )));
            }
        };

        Ok(Self {
            description,
            setup,
            channel: options.channel,
            control: Some(ControlHandle(control)),
            tx: Some(tx),
            rx,
            shared,
            writer: Some(writer),
            reader: Some(reader),
        })
    }

    /// Device configuration, bit timing limits and the bit timing in use.
    pub fn setup(&self) -> &GsUsbSetup {
        &self.setup
    }

    /// Snapshot of the transport counters.
    pub fn stats(&self) -> GsUsbStats {
        let s = &self.shared;
        let get = |c: &AtomicU64| c.load(Ordering::Relaxed);
        GsUsbStats {
            rx_frames: get(&s.rx_frames),
            tx_submitted: get(&s.tx_submitted),
            tx_echoed: get(&s.tx_echoed),
            tx_lost: get(&s.tx_lost),
            unknown_echoes: get(&s.unknown_echoes),
            error_frames: get(&s.error_frames),
            overflows: get(&s.overflows),
            ignored_frames: get(&s.ignored_frames),
            decode_errors: get(&s.decode_errors),
            rx_dropped: get(&s.rx_dropped),
        }
    }
}

impl CanTransport for GsUsbTransport {
    fn send(&mut self, frame: &Frame) -> Result<(), TransportError> {
        if self.shared.is_disconnected() {
            return Err(TransportError::Disconnected);
        }
        let Some(tx) = &self.tx else {
            return Err(TransportError::Disconnected);
        };
        tracing::trace!(%frame, "gs_usb tx queued");
        match tx.try_send(*frame) {
            Ok(()) => Ok(()),
            Err(TrySendError::Full(_)) => Err(TransportError::Io(io::Error::new(
                io::ErrorKind::WouldBlock,
                "gs_usb transmit queue full (adapter not accepting frames)",
            ))),
            Err(TrySendError::Disconnected(_)) => {
                self.shared.mark_disconnected();
                Err(TransportError::Disconnected)
            }
        }
    }

    fn recv(&mut self, timeout: Duration) -> Result<Option<Frame>, TransportError> {
        let item = if self.shared.is_disconnected() || timeout.is_zero() {
            match self.rx.try_recv() {
                Ok(item) => item,
                Err(TryRecvError::Empty) if !self.shared.is_disconnected() => return Ok(None),
                Err(_) => return Err(TransportError::Disconnected),
            }
        } else {
            match self.rx.recv_timeout(timeout) {
                Ok(item) => item,
                Err(RecvTimeoutError::Timeout) => {
                    if self.shared.is_disconnected() {
                        return Err(TransportError::Disconnected);
                    }
                    return Ok(None);
                }
                Err(RecvTimeoutError::Disconnected) => {
                    self.shared.mark_disconnected();
                    return Err(TransportError::Disconnected);
                }
            }
        };
        item.map(Some)
    }

    fn describe(&self) -> String {
        self.description.clone()
    }
}

impl Drop for GsUsbTransport {
    fn drop(&mut self) {
        // Closing the queue makes the writer flush pending frames and exit.
        self.shared.closing.store(true, Ordering::Release);
        self.tx.take();
        if self.writer.take().is_some_and(|h| h.join().is_err()) {
            tracing::error!("gs_usb writer thread panicked");
        }
        if let Some(mut control) = self.control.take()
            && !self.shared.is_disconnected()
        {
            stop_channel(control.0.as_mut(), self.channel);
        }
        self.shared.stop.store(true, Ordering::Release);
        if self.reader.take().is_some_and(|h| h.join().is_err()) {
            tracing::error!("gs_usb reader thread panicked");
        }
        tracing::info!(description = %self.description, "gs_usb transport closed");
    }
}

fn stop_channel(control: &mut dyn GsUsbControl, channel: u8) {
    match control.control_out(
        codec::BREQ_MODE,
        u16::from(channel),
        &codec::encode_mode(MODE_RESET, 0),
    ) {
        Ok(()) => tracing::debug!("gs_usb channel reset"),
        Err(e) => tracing::debug!(%e, "could not reset gs_usb channel"),
    }
}

fn setup_error(what: &str, e: &UsbError) -> TransportError {
    TransportError::Open(format!("{what}: {e}"))
}

/// Host format, device config, reset, bit timing constants, bit timing, start.
fn handshake(
    control: &mut dyn GsUsbControl,
    options: &GsUsbOptions,
) -> Result<GsUsbSetup, TransportError> {
    let channel = u16::from(options.channel);
    // HOST_FORMAT and DEVICE_CONFIG use wValue = 1 like the Linux driver.
    control
        .control_out(codec::BREQ_HOST_FORMAT, 1, &codec::encode_host_format())
        .map_err(|e| setup_error("cannot send host format", &e))?;
    let bytes = control
        .control_in(
            codec::BREQ_DEVICE_CONFIG,
            1,
            codec::DEVICE_CONFIG_SIZE as u16,
        )
        .map_err(|e| setup_error("cannot read device config", &e))?;
    let device = DeviceConfig::decode(&bytes)
        .map_err(|e| TransportError::Open(format!("invalid device config: {e}")))?;
    if channel >= device.channels {
        return Err(TransportError::Open(format!(
            "channel {channel} not available (adapter has {} channel(s))",
            device.channels
        )));
    }

    // Like slcan's close-first: a previous session may have left the channel running.
    control
        .control_out(
            codec::BREQ_MODE,
            channel,
            &codec::encode_mode(MODE_RESET, 0),
        )
        .map_err(|e| setup_error("cannot reset channel", &e))?;

    let bytes = control
        .control_in(codec::BREQ_BT_CONST, channel, codec::BT_CONST_SIZE as u16)
        .map_err(|e| setup_error("cannot read bit timing constants", &e))?;
    let bt_const = BtConst::decode(&bytes)
        .map_err(|e| TransportError::Open(format!("invalid bit timing constants: {e}")))?;
    let timing = codec::calc_bit_timing(
        bt_const.fclk_can,
        &bt_const.btc,
        options.bitrate.bits_per_second(),
        options.sample_point_permille,
    )
    .map_err(|e| TransportError::Open(format!("bitrate {}: {e}", options.bitrate)))?;
    tracing::debug!(%timing, fclk = bt_const.fclk_can, "gs_usb bit timing");
    control
        .control_out(codec::BREQ_BITTIMING, channel, &timing.encode())
        .map_err(|e| setup_error(&format!("adapter rejected bitrate {}", options.bitrate), &e))?;

    control
        .control_out(
            codec::BREQ_MODE,
            channel,
            &codec::encode_mode(MODE_START, 0),
        )
        .map_err(|e| setup_error("cannot start channel", &e))?;
    Ok(GsUsbSetup {
        device,
        bt_const,
        timing,
    })
}

fn deliver(item: RxItem, shared: &Shared, out: &Sender<RxItem>) {
    match out.try_send(item) {
        Ok(()) => {}
        Err(TrySendError::Full(_)) => {
            Shared::bump(&shared.rx_dropped);
            tracing::warn!("gs_usb receive queue full, dropping item");
        }
        // The transport handle is gone; nothing to deliver to.
        Err(TrySendError::Disconnected(_)) => {}
    }
}

fn handle_transfer(
    bytes: &[u8],
    channel: u8,
    timestamps: bool,
    shared: &Shared,
    out: &Sender<RxItem>,
) {
    let hf = match HostFrame::decode(bytes, timestamps) {
        Ok(hf) => hf,
        Err(e) => {
            Shared::bump(&shared.decode_errors);
            tracing::warn!(%e, "undecodable transfer from gs_usb adapter");
            return;
        }
    };
    if hf.channel != channel {
        Shared::bump(&shared.ignored_frames);
        tracing::debug!(channel = hf.channel, "ignoring frame of another channel");
        return;
    }
    if hf.is_rx() {
        if hf.is_error() {
            Shared::bump(&shared.error_frames);
            let error = ErrorFrame::decode(hf.can_id, &hf.data);
            if error.is_problem() {
                tracing::warn!(%error, "gs_usb error frame");
                deliver(Err(TransportError::Bus(error.to_string())), shared, out);
            } else {
                tracing::info!(%error, "gs_usb error frame");
            }
        } else if let Some(frame) = hf.to_frame() {
            tracing::trace!(%frame, "gs_usb rx");
            Shared::bump(&shared.rx_frames);
            deliver(Ok(frame), shared, out);
        } else {
            Shared::bump(&shared.ignored_frames);
            tracing::debug!(can_id = hf.can_id, "ignoring extended/remote frame");
        }
    } else if shared.echo().release(hf.echo_id) {
        Shared::bump(&shared.tx_echoed);
        tracing::trace!(echo_id = hf.echo_id, "gs_usb tx echo");
    } else {
        Shared::bump(&shared.unknown_echoes);
        tracing::debug!(echo_id = hf.echo_id, "gs_usb echo with unknown id");
    }
    if hf.overflow() {
        Shared::bump(&shared.overflows);
        tracing::warn!("gs_usb adapter reports receive overflow");
        deliver(
            Err(TransportError::Bus(
                "adapter receive overflow, frames were lost".into(),
            )),
            shared,
            out,
        );
    }
}

fn reader_loop(
    mut bulk_in: Box<dyn GsUsbBulkIn>,
    options: &GsUsbOptions,
    timestamps: bool,
    shared: &Shared,
    out: &Sender<RxItem>,
) {
    while !shared.stop.load(Ordering::Acquire) {
        match bulk_in.read(options.read_timeout) {
            Ok(Some(bytes)) => handle_transfer(&bytes, options.channel, timestamps, shared, out),
            Ok(None) | Err(UsbError::Timeout) => {}
            Err(e) => {
                tracing::warn!(%e, "gs_usb read failed, adapter disconnected");
                shared.mark_disconnected();
                break;
            }
        }
    }
    tracing::debug!("gs_usb reader thread stopped");
}

/// Waits for a free echo slot. Expired slots are reclaimed and reported. Returns `None` when
/// the transport is disconnected or, while closing, no slot became free in time.
fn acquire_echo_id(
    options: &GsUsbOptions,
    shared: &Shared,
    out: &Sender<RxItem>,
    closing_deadline: &mut Option<Instant>,
) -> Option<u32> {
    loop {
        if shared.is_disconnected() {
            return None;
        }
        let now = Instant::now();
        let (id, expired) = {
            let mut echo = shared.echo();
            match echo.acquire(now) {
                Some(id) => (Some(id), 0),
                None => {
                    let expired = echo.expire(now, options.echo_timeout);
                    (echo.acquire(now), expired)
                }
            }
        };
        if expired > 0 {
            shared.tx_lost.fetch_add(expired as u64, Ordering::Relaxed);
            tracing::warn!(expired, "gs_usb frames were not echoed (not acknowledged?)");
            deliver(
                Err(TransportError::Bus(format!(
                    "{expired} frame(s) not confirmed by the adapter within {} ms (no ACK on \
                     the bus? check wiring, termination and bitrate)",
                    options.echo_timeout.as_millis()
                ))),
                shared,
                out,
            );
        }
        if id.is_some() {
            return id;
        }
        if shared.closing.load(Ordering::Acquire) {
            let deadline = *closing_deadline.get_or_insert(now + options.echo_timeout);
            if now >= deadline {
                return None;
            }
        }
        thread::sleep(Duration::from_millis(1));
    }
}

fn writer_loop(
    mut bulk_out: Box<dyn GsUsbBulkOut>,
    frames: &Receiver<Frame>,
    options: &GsUsbOptions,
    shared: &Shared,
    out: &Sender<RxItem>,
) {
    let mut closing_deadline = None;
    // Ends when the transport handle drops its sender.
    for frame in frames.iter() {
        let Some(echo_id) = acquire_echo_id(options, shared, out, &mut closing_deadline) else {
            if shared.is_disconnected() {
                break;
            }
            tracing::warn!(%frame, "gs_usb closing: adapter not accepting frames, dropping");
            continue;
        };
        let bytes = HostFrame::from_frame(&frame, echo_id, options.channel).encode();
        match bulk_out.write(&bytes, options.write_timeout) {
            Ok(()) => {
                Shared::bump(&shared.tx_submitted);
                tracing::trace!(%frame, echo_id, "gs_usb tx");
            }
            Err(UsbError::Timeout) => {
                shared.echo().release(echo_id);
                tracing::warn!(%frame, "gs_usb write timed out");
                deliver(
                    Err(TransportError::Io(io::Error::new(
                        io::ErrorKind::TimedOut,
                        format!("adapter did not accept frame {frame} in time"),
                    ))),
                    shared,
                    out,
                );
            }
            Err(e) => {
                tracing::warn!(%e, "gs_usb write failed, adapter disconnected");
                shared.mark_disconnected();
                break;
            }
        }
    }
    tracing::debug!("gs_usb writer thread stopped");
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gs_usb::codec::{BitTimingConst, CAN_EFF_FLAG, CAN_ERR_FLAG, ECHO_ID_RX};
    use std::collections::{HashMap, VecDeque};

    /// What the mock device does with a host frame on bulk OUT.
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    enum EchoMode {
        /// Echo every frame (frame transmitted on the bus).
        Echo,
        /// Never echo (frame stuck, e.g. no ACK on the bus).
        Silent,
    }

    struct MockState {
        /// Control OUT requests: (request, value, data).
        control_log: Vec<(u8, u16, Vec<u8>)>,
        /// Answers to control IN requests by request number.
        control_in: HashMap<u8, Vec<u8>>,
        /// Control request that fails with a stall.
        reject: Option<(u8, u16)>,
        /// Transfers queued for bulk IN.
        to_host: VecDeque<Vec<u8>>,
        /// Transfers written to bulk OUT.
        from_host: Vec<Vec<u8>>,
        unplugged: bool,
        echo: EchoMode,
        write_timeout: bool,
    }

    #[derive(Clone)]
    struct Mock(Arc<Mutex<MockState>>);

    const BXCAN: BtConst = BtConst {
        feature: 0,
        fclk_can: 48_000_000,
        btc: BitTimingConst {
            tseg1_min: 1,
            tseg1_max: 16,
            tseg2_min: 1,
            tseg2_max: 8,
            sjw_max: 4,
            brp_min: 1,
            brp_max: 1024,
            brp_inc: 1,
        },
    };

    impl Mock {
        fn new() -> Self {
            let mut control_in = HashMap::new();
            // icount 0 (one channel), sw 2, hw 1.
            control_in.insert(
                codec::BREQ_DEVICE_CONFIG,
                vec![0, 0, 0, 0, 2, 0, 0, 0, 1, 0, 0, 0],
            );
            control_in.insert(codec::BREQ_BT_CONST, BXCAN.encode().to_vec());
            Self(Arc::new(Mutex::new(MockState {
                control_log: Vec::new(),
                control_in,
                reject: None,
                to_host: VecDeque::new(),
                from_host: Vec::new(),
                unplugged: false,
                echo: EchoMode::Echo,
                write_timeout: false,
            })))
        }

        fn state(&self) -> std::sync::MutexGuard<'_, MockState> {
            self.0.lock().expect("mock lock")
        }

        fn parts(&self) -> GsUsbParts {
            GsUsbParts {
                control: Box::new(self.clone()),
                bulk_in: Box::new(self.clone()),
                bulk_out: Box::new(self.clone()),
            }
        }

        fn inject(&self, hf: &HostFrame) {
            self.state().to_host.push_back(hf.encode().to_vec());
        }

        fn inject_raw(&self, bytes: &[u8]) {
            self.state().to_host.push_back(bytes.to_vec());
        }

        fn unplug(&self) {
            self.state().unplugged = true;
        }

        fn control_requests(&self) -> Vec<(u8, u16)> {
            self.state()
                .control_log
                .iter()
                .map(|(r, v, _)| (*r, *v))
                .collect()
        }

        fn sent_frames(&self) -> Vec<HostFrame> {
            self.state()
                .from_host
                .iter()
                .map(|b| HostFrame::decode(b, false).expect("host frame"))
                .collect()
        }
    }

    impl GsUsbControl for Mock {
        fn control_out(&mut self, request: u8, value: u16, data: &[u8]) -> Result<(), UsbError> {
            let mut s = self.state();
            if s.unplugged {
                return Err(UsbError::Disconnected);
            }
            s.control_log.push((request, value, data.to_vec()));
            if s.reject == Some((request, value)) {
                return Err(UsbError::Stall);
            }
            Ok(())
        }

        fn control_in(
            &mut self,
            request: u8,
            value: u16,
            length: u16,
        ) -> Result<Vec<u8>, UsbError> {
            let mut s = self.state();
            if s.unplugged {
                return Err(UsbError::Disconnected);
            }
            s.control_log.push((request, value, Vec::new()));
            if s.reject == Some((request, value)) {
                return Err(UsbError::Stall);
            }
            let mut answer = s.control_in.get(&request).cloned().ok_or(UsbError::Stall)?;
            answer.truncate(usize::from(length));
            Ok(answer)
        }
    }

    impl GsUsbBulkIn for Mock {
        fn read(&mut self, timeout: Duration) -> Result<Option<Vec<u8>>, UsbError> {
            let mut s = self.state();
            if s.unplugged {
                return Err(UsbError::Disconnected);
            }
            if let Some(t) = s.to_host.pop_front() {
                return Ok(Some(t));
            }
            drop(s);
            thread::sleep(timeout.min(Duration::from_millis(2)));
            Ok(None)
        }
    }

    impl GsUsbBulkOut for Mock {
        fn write(&mut self, data: &[u8], _timeout: Duration) -> Result<(), UsbError> {
            let mut s = self.state();
            if s.unplugged {
                return Err(UsbError::Other("device gone".into()));
            }
            if s.write_timeout {
                return Err(UsbError::Timeout);
            }
            s.from_host.push(data.to_vec());
            if s.echo == EchoMode::Echo {
                // candleLight returns the frame with the echo ID (and dlc/data) unchanged.
                s.to_host.push_back(data.to_vec());
            }
            Ok(())
        }
    }

    fn options() -> GsUsbOptions {
        GsUsbOptions {
            echo_timeout: Duration::from_millis(100),
            max_in_flight: 2,
            ..GsUsbOptions::new(Bitrate::K500)
        }
    }

    fn open_with(mock: &Mock, options: GsUsbOptions) -> GsUsbTransport {
        GsUsbTransport::from_parts(mock.parts(), options, "mock".into()).expect("open succeeds")
    }

    fn open(mock: &Mock) -> GsUsbTransport {
        open_with(mock, options())
    }

    fn wait_until(mut cond: impl FnMut() -> bool) -> bool {
        let deadline = Instant::now() + Duration::from_secs(2);
        while Instant::now() < deadline {
            if cond() {
                return true;
            }
            thread::sleep(Duration::from_millis(2));
        }
        false
    }

    fn frame(id: u16, data: &[u8]) -> Frame {
        Frame::new(id, data).expect("valid frame")
    }

    fn rx(id: u32, data: &[u8]) -> HostFrame {
        let mut hf = HostFrame::from_frame(&frame(0, data), ECHO_ID_RX, 0);
        hf.can_id = id;
        hf
    }

    const LONG: Duration = Duration::from_secs(2);

    #[test]
    fn open_sequence() {
        let mock = Mock::new();
        let t = open(&mock);
        assert_eq!(
            mock.control_requests(),
            [
                (codec::BREQ_HOST_FORMAT, 1),
                (codec::BREQ_DEVICE_CONFIG, 1),
                (codec::BREQ_MODE, 0),
                (codec::BREQ_BT_CONST, 0),
                (codec::BREQ_BITTIMING, 0),
                (codec::BREQ_MODE, 0),
            ]
        );
        let log = mock.state().control_log.clone();
        assert_eq!(log[0].2, [0xEF, 0xBE, 0, 0]);
        assert_eq!(log[2].2, codec::encode_mode(MODE_RESET, 0));
        let timing = BitTiming::decode(&log[4].2).expect("bit timing");
        assert_eq!((timing.brp, timing.tq_per_bit()), (6, 16));
        assert_eq!(log[5].2, codec::encode_mode(MODE_START, 0));
        assert_eq!(t.setup().timing, timing);
        assert_eq!(t.setup().device.channels, 1);
        assert_eq!(t.describe(), "mock");
    }

    #[test]
    fn open_uses_requested_bitrate() {
        let mock = Mock::new();
        let t = open_with(
            &mock,
            GsUsbOptions {
                bitrate: Bitrate::K125,
                ..options()
            },
        );
        assert_eq!(t.setup().timing.brp, 24);
    }

    #[test]
    fn open_fails_when_bitrate_rejected() {
        let mock = Mock::new();
        mock.state().reject = Some((codec::BREQ_BITTIMING, 0));
        let err = GsUsbTransport::from_parts(mock.parts(), options(), "mock".into())
            .expect_err("must fail");
        assert!(
            matches!(err, TransportError::Open(ref m) if m.contains("500k")),
            "{err}"
        );
        // The channel must not be started.
        assert_eq!(
            mock.control_requests().last(),
            Some(&(codec::BREQ_BITTIMING, 0))
        );
    }

    #[test]
    fn open_fails_on_bad_device_answers() {
        let mock = Mock::new();
        mock.state()
            .control_in
            .insert(codec::BREQ_BT_CONST, vec![0; 10]);
        assert!(matches!(
            GsUsbTransport::from_parts(mock.parts(), options(), "mock".into()),
            Err(TransportError::Open(_))
        ));

        let mock = Mock::new();
        let mut c = BXCAN;
        c.fclk_can = 0;
        mock.state()
            .control_in
            .insert(codec::BREQ_BT_CONST, c.encode().to_vec());
        assert!(matches!(
            GsUsbTransport::from_parts(mock.parts(), options(), "mock".into()),
            Err(TransportError::Open(_))
        ));

        let mock = Mock::new();
        let opts = GsUsbOptions {
            channel: 1,
            ..options()
        };
        let err = GsUsbTransport::from_parts(mock.parts(), opts, "mock".into())
            .expect_err("channel 1 does not exist");
        assert!(err.to_string().contains("channel 1"), "{err}");

        let mock = Mock::new();
        mock.unplug();
        assert!(matches!(
            GsUsbTransport::from_parts(mock.parts(), options(), "mock".into()),
            Err(TransportError::Open(_))
        ));
    }

    #[test]
    fn send_writes_host_frame_and_counts_echo() {
        let mock = Mock::new();
        let mut t = open(&mock);
        t.send(&frame(1, &[0xF3, 0x01, 0xF5])).expect("send");
        assert!(wait_until(|| t.stats().tx_echoed == 1));
        let sent = mock.sent_frames();
        assert_eq!(sent.len(), 1);
        assert_eq!(sent[0].can_id, 1);
        assert_eq!(sent[0].payload(), &[0xF3, 0x01, 0xF5]);
        assert_ne!(sent[0].echo_id, ECHO_ID_RX);
        // The echo is not reported as a received frame.
        assert_eq!(t.recv(Duration::from_millis(30)).expect("ok"), None);
        assert_eq!(t.stats().rx_frames, 0);
        assert_eq!(t.stats().tx_submitted, 1);
    }

    #[test]
    fn echo_ids_are_reused() {
        let mock = Mock::new();
        let mut t = open(&mock);
        for i in 0..10 {
            t.send(&frame(i, &[])).expect("send");
        }
        assert!(wait_until(|| t.stats().tx_echoed == 10));
        let ids: Vec<u32> = mock.sent_frames().iter().map(|f| f.echo_id).collect();
        assert!(ids.iter().all(|&id| id < 2), "{ids:?}");
        assert_eq!(t.stats().tx_lost, 0);
    }

    #[test]
    fn missing_echoes_are_reported_as_bus_error() {
        let mock = Mock::new();
        mock.state().echo = EchoMode::Silent;
        let mut t = open(&mock);
        for i in 0..3 {
            t.send(&frame(i, &[])).expect("send");
        }
        // Two frames fill the slots; the third waits until they expire. Under load the two
        // slots may expire in different reader cycles and be reported as separate errors.
        let mut reported = 0;
        while reported < 2 {
            match t.recv(LONG) {
                Err(TransportError::Bus(msg)) => {
                    let n = if msg.contains("2 frame(s)") { 2 } else { 1 };
                    assert!(msg.contains("frame(s)"), "{msg}");
                    reported += n;
                }
                other => panic!("expected bus error, got {other:?}"),
            }
        }
        assert!(wait_until(|| mock.sent_frames().len() == 3));
        assert_eq!(t.stats().tx_lost, 2);
        // Still usable.
        t.send(&frame(1, &[])).expect("send");
    }

    #[test]
    fn unknown_echo_is_counted() {
        let mock = Mock::new();
        let mut t = open(&mock);
        let mut hf = rx(1, &[]);
        hf.echo_id = 5;
        mock.inject(&hf);
        assert!(wait_until(|| t.stats().unknown_echoes == 1));
        assert_eq!(t.recv(Duration::from_millis(20)).expect("ok"), None);
    }

    #[test]
    fn receives_frames() {
        let mock = Mock::new();
        let mut t = open(&mock);
        mock.inject(&rx(0x001, &[0xAB, 0xCD]));
        // A short transfer containing only the dlc bytes and a padded one.
        mock.inject_raw(&[0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x07, 0, 0, 0, 0, 0, 0]);
        let mut padded = rx(0x002, &[1]).encode().to_vec();
        padded.resize(64, 0);
        mock.inject_raw(&padded);
        assert_eq!(t.recv(LONG).expect("ok"), Some(frame(1, &[0xAB, 0xCD])));
        assert_eq!(t.recv(LONG).expect("ok"), Some(frame(0x7FF, &[])));
        assert_eq!(t.recv(LONG).expect("ok"), Some(frame(2, &[1])));
        assert_eq!(t.stats().rx_frames, 3);
    }

    #[test]
    fn recv_zero_timeout_polls() {
        let mock = Mock::new();
        let mut t = open(&mock);
        assert_eq!(t.recv(Duration::ZERO).expect("ok"), None);
        mock.inject(&rx(1, &[]));
        assert!(wait_until(|| t.stats().rx_frames == 1));
        assert_eq!(t.recv(Duration::ZERO).expect("ok"), Some(frame(1, &[])));
    }

    #[test]
    fn recv_times_out() {
        let mock = Mock::new();
        let mut t = open(&mock);
        let start = Instant::now();
        assert_eq!(t.recv(Duration::from_millis(40)).expect("ok"), None);
        let elapsed = start.elapsed();
        assert!(elapsed >= Duration::from_millis(35), "{elapsed:?}");
        assert!(elapsed < Duration::from_secs(1), "{elapsed:?}");
    }

    #[test]
    fn error_frames_are_bus_errors_and_not_fatal() {
        let mock = Mock::new();
        let mut t = open(&mock);
        let mut err = rx(CAN_ERR_FLAG | 0x0040, &[0; 8]); // bus off
        err.can_dlc = 8;
        mock.inject(&err);
        // Recovery notice only: logged, not reported.
        mock.inject(&rx(CAN_ERR_FLAG | 0x0004, &[0, 0x40, 0, 0, 0, 0, 0, 0]));
        mock.inject(&rx(1, &[]));
        match t.recv(LONG) {
            Err(e @ TransportError::Bus(_)) => {
                assert!(e.to_string().contains("bus off"), "{e}");
                assert!(!e.is_fatal());
            }
            other => panic!("expected bus error, got {other:?}"),
        }
        assert_eq!(t.recv(LONG).expect("ok"), Some(frame(1, &[])));
        assert_eq!(t.stats().error_frames, 2);
        t.send(&frame(2, &[])).expect("still usable");
    }

    #[test]
    fn overflow_flag_is_reported() {
        let mock = Mock::new();
        let mut t = open(&mock);
        let mut hf = rx(3, &[9]);
        hf.flags = codec::FLAG_OVERFLOW;
        mock.inject(&hf);
        assert_eq!(t.recv(LONG).expect("frame first"), Some(frame(3, &[9])));
        assert!(matches!(t.recv(LONG), Err(TransportError::Bus(_))));
        assert_eq!(t.stats().overflows, 1);
    }

    #[test]
    fn extended_remote_other_channel_and_garbage_are_ignored() {
        let mock = Mock::new();
        let mut t = open(&mock);
        mock.inject(&rx(0x1234_5678 | CAN_EFF_FLAG, &[1]));
        mock.inject(&rx(0x001 | codec::CAN_RTR_FLAG, &[]));
        let mut other = rx(1, &[]);
        other.channel = 1;
        mock.inject(&other);
        mock.inject_raw(&[1, 2, 3]);
        mock.inject(&rx(2, &[]));
        assert_eq!(t.recv(LONG).expect("ok"), Some(frame(2, &[])));
        let stats = t.stats();
        assert_eq!(stats.ignored_frames, 3);
        assert_eq!(stats.decode_errors, 1);
    }

    #[test]
    fn unplug_reports_disconnected() {
        let mock = Mock::new();
        let mut t = open(&mock);
        mock.inject(&rx(1, &[]));
        assert!(wait_until(|| t.stats().rx_frames == 1));
        mock.unplug();
        // Queued frame is still delivered, then the disconnect.
        assert_eq!(t.recv(LONG).expect("queued frame"), Some(frame(1, &[])));
        assert!(matches!(t.recv(LONG), Err(TransportError::Disconnected)));
        assert!(matches!(
            t.recv(Duration::ZERO),
            Err(TransportError::Disconnected)
        ));
        assert!(matches!(
            t.send(&frame(1, &[])),
            Err(TransportError::Disconnected)
        ));
        // Dropping after a disconnect must not hang or panic, and must not touch the device.
        let before = mock.control_requests().len();
        drop(t);
        assert_eq!(mock.control_requests().len(), before);
    }

    #[test]
    fn write_timeout_is_not_fatal() {
        let mock = Mock::new();
        let mut t = open(&mock);
        mock.state().write_timeout = true;
        t.send(&frame(1, &[])).expect("queued");
        match t.recv(LONG) {
            Err(e @ TransportError::Io(_)) => assert!(!e.is_fatal(), "{e}"),
            other => panic!("expected I/O timeout, got {other:?}"),
        }
        mock.state().write_timeout = false;
        t.send(&frame(2, &[])).expect("queued");
        assert!(wait_until(|| t.stats().tx_echoed == 1));
    }

    #[test]
    fn drop_flushes_queue_and_resets_channel() {
        let mock = Mock::new();
        let mut t = open(&mock);
        for i in 0..5 {
            t.send(&frame(i, &[0x01])).expect("send");
        }
        drop(t);
        assert_eq!(mock.sent_frames().len(), 5);
        let log = mock.state().control_log.clone();
        let last = log.last().expect("requests");
        assert_eq!((last.0, last.1), (codec::BREQ_MODE, 0));
        assert_eq!(last.2, codec::encode_mode(MODE_RESET, 0));
    }

    #[test]
    fn drop_does_not_hang_when_frames_are_never_echoed() {
        let mock = Mock::new();
        mock.state().echo = EchoMode::Silent;
        let mut t = open(&mock);
        for i in 0..20 {
            t.send(&frame(i, &[])).expect("send");
        }
        let start = Instant::now();
        drop(t);
        // Bounded by roughly one echo timeout (100 ms) plus slack.
        assert!(
            start.elapsed() < Duration::from_secs(1),
            "{:?}",
            start.elapsed()
        );
    }

    #[test]
    fn transport_is_object_safe_and_send() {
        fn assert_send<T: Send>(_: &T) {}
        let mock = Mock::new();
        let t: Box<dyn CanTransport> = Box::new(open(&mock));
        assert_send(&t);
        assert_eq!(t.describe(), "mock");
    }

    #[test]
    fn options_defaults() {
        let o = GsUsbOptions::default();
        assert_eq!(o.bitrate, Bitrate::K500);
        assert_eq!(o.sample_point_permille, 875);
        assert!(o.read_timeout < o.echo_timeout);
    }

    #[test]
    fn echo_slots() {
        let mut s = EchoSlots::new(2);
        let t0 = Instant::now();
        assert_eq!(s.acquire(t0), Some(0));
        assert_eq!(s.acquire(t0), Some(1));
        assert_eq!(s.acquire(t0), None);
        assert!(s.release(1));
        assert!(!s.release(1));
        assert!(!s.release(99));
        assert_eq!(
            s.expire(t0 + Duration::from_secs(1), Duration::from_millis(500)),
            1
        );
        assert_eq!(s.acquire(t0), Some(0));
    }
}
