//! slcan [`CanTransport`] implementation with background I/O threads.

use std::io::{self, Read, Write};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU16, AtomicU64, Ordering};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use crossbeam_channel::{Receiver, RecvTimeoutError, Sender, TryRecvError, TrySendError};

use super::codec::{self, LineDecoder, Message, StatusFlags};
use crate::{Bitrate, CanTransport, Frame, TransportError};

/// Tunables for [`SlcanTransport`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SlcanOptions {
    /// CAN bitrate configured with the `Sn` command.
    pub bitrate: Bitrate,
    /// How long to wait for the adapter's answer to each setup command (`C`, `Sn`, `O`).
    ///
    /// Some firmwares do not acknowledge commands at all; a missing answer is therefore not an
    /// error, only an explicit BEL is.
    pub ack_timeout: Duration,
    /// Serial read timeout. Bounds how long the reader thread needs to notice shutdown.
    pub read_timeout: Duration,
    /// Maximum time to complete writing one command before the adapter is considered gone.
    pub write_timeout: Duration,
    /// Capacity of the transmit queue (frames waiting for the writer thread).
    pub tx_queue_len: usize,
    /// Capacity of the receive queue. Frames arriving while it is full are dropped and counted
    /// in [`SlcanStats::rx_dropped`].
    pub rx_queue_len: usize,
}

impl SlcanOptions {
    /// Default options with the given bitrate.
    pub fn new(bitrate: Bitrate) -> Self {
        Self {
            bitrate,
            ack_timeout: Duration::from_millis(100),
            read_timeout: Duration::from_millis(10),
            write_timeout: Duration::from_millis(500),
            tx_queue_len: 256,
            rx_queue_len: 4096,
        }
    }
}

impl Default for SlcanOptions {
    fn default() -> Self {
        Self::new(Bitrate::default())
    }
}

/// Counters collected by an [`SlcanTransport`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct SlcanStats {
    /// Standard data frames received and queued for [`CanTransport::recv`].
    pub rx_frames: u64,
    /// Frames written to the adapter.
    pub tx_frames: u64,
    /// BEL (error) responses from the adapter.
    pub adapter_errors: u64,
    /// Received extended or remote frames, which are not supported and were ignored.
    pub ignored_frames: u64,
    /// Lines from the adapter that could not be decoded.
    pub decode_errors: u64,
    /// Received items dropped because the receive queue was full.
    pub rx_dropped: u64,
    /// Last status flags reported in answer to [`SlcanTransport::request_status`].
    pub last_status: Option<StatusFlags>,
}

/// State shared between the transport handle and its I/O threads.
#[derive(Debug, Default)]
struct Shared {
    stop: AtomicBool,
    disconnected: AtomicBool,
    rx_frames: AtomicU64,
    tx_frames: AtomicU64,
    adapter_errors: AtomicU64,
    ignored_frames: AtomicU64,
    decode_errors: AtomicU64,
    rx_dropped: AtomicU64,
    /// `0` = none, otherwise `0x100 | flags`.
    last_status: AtomicU16,
}

impl Shared {
    fn bump(counter: &AtomicU64) {
        counter.fetch_add(1, Ordering::Relaxed);
    }

    fn mark_disconnected(&self) {
        self.disconnected.store(true, Ordering::Release);
    }

    fn is_disconnected(&self) -> bool {
        self.disconnected.load(Ordering::Acquire)
    }
}

type RxItem = Result<Frame, TransportError>;

/// CAN transport for adapters speaking the slcan (Lawicel) protocol over a serial port,
/// such as the CANable / CANable Pro with slcan firmware.
///
/// Opening performs `C` (close, discards a stale session), `Sn` (bitrate) and `O` (open).
/// A reader thread decodes incoming data into a queue consumed by [`CanTransport::recv`];
/// a writer thread transmits frames queued by [`CanTransport::send`], so neither call blocks
/// on device I/O. Dropping the transport sends `C` and joins both threads.
///
/// Error reporting from [`CanTransport::recv`]:
/// * [`TransportError::Disconnected`] – the adapter is gone (unplugged, I/O failure); fatal.
/// * [`TransportError::Protocol`] – the adapter answered BEL (rejected a command, e.g. a frame
///   while the bus is off); non-fatal, subsequent calls continue to deliver frames.
/// * [`TransportError::Bus`] – status flags (see [`SlcanTransport::request_status`]) report a
///   bus problem; non-fatal.
///
/// Extended (29-bit) and remote frames cannot be represented by [`Frame`] and are ignored
/// (counted in [`SlcanStats::ignored_frames`]).
#[derive(Debug)]
pub struct SlcanTransport {
    description: String,
    tx: Option<Sender<Vec<u8>>>,
    rx: Receiver<RxItem>,
    shared: Arc<Shared>,
    writer: Option<JoinHandle<()>>,
    reader: Option<JoinHandle<()>>,
}

impl SlcanTransport {
    /// Opens the serial port `port` (e.g. `COM5`, `/dev/ttyACM0`) and starts the CAN channel at
    /// `bitrate`.
    pub fn open(port: &str, bitrate: Bitrate) -> Result<Self, TransportError> {
        Self::open_with_options(port, SlcanOptions::new(bitrate))
    }

    /// Like [`SlcanTransport::open`] with explicit [`SlcanOptions`].
    pub fn open_with_options(port: &str, options: SlcanOptions) -> Result<Self, TransportError> {
        tracing::info!(port, bitrate = %options.bitrate, "opening slcan adapter");
        // The baud rate is irrelevant for USB CDC devices but required by the API.
        let serial = serialport::new(port, 115_200)
            .timeout(options.read_timeout)
            .open()
            .map_err(|e| open_error(port, &e))?;
        let reader = serial
            .try_clone()
            .map_err(|e| TransportError::Open(format!("{port}: cannot clone port handle: {e}")))?;
        let description = format!("slcan {port} @ {}", options.bitrate);
        Self::from_io(reader, serial, options, description)
    }

    /// Runs the slcan protocol over arbitrary byte streams.
    ///
    /// `reader` and `writer` usually are two handles of the same serial port. `reader.read`
    /// must not block indefinitely: when no data is available it has to return an error of kind
    /// [`io::ErrorKind::TimedOut`], [`io::ErrorKind::WouldBlock`] or
    /// [`io::ErrorKind::Interrupted`] within about [`SlcanOptions::read_timeout`], otherwise
    /// dropping the transport hangs. `Ok(0)` (end of stream) and any other error are treated as
    /// a disconnect.
    pub fn from_io<R, W>(
        mut reader: R,
        mut writer: W,
        options: SlcanOptions,
        description: String,
    ) -> Result<Self, TransportError>
    where
        R: Read + Send + 'static,
        W: Write + Send + 'static,
    {
        let mut decoder = LineDecoder::new();
        let early = handshake(&mut reader, &mut writer, &mut decoder, &options)?;

        let shared = Arc::new(Shared::default());
        let (rx_sender, rx) = crossbeam_channel::bounded(options.rx_queue_len.max(1));
        for msg in early {
            handle_message(Ok(msg), &shared, &rx_sender);
        }
        let (tx, tx_receiver) = crossbeam_channel::bounded(options.tx_queue_len.max(1));

        let reader_shared = Arc::clone(&shared);
        let reader = thread::Builder::new()
            .name("slcan-rx".into())
            .spawn(move || reader_loop(reader, decoder, &reader_shared, &rx_sender))
            .map_err(|e| TransportError::Open(format!("cannot spawn reader thread: {e}")))?;

        let writer_shared = Arc::clone(&shared);
        let write_timeout = options.write_timeout;
        let writer = thread::Builder::new()
            .name("slcan-tx".into())
            .spawn(move || writer_loop(writer, &tx_receiver, &writer_shared, write_timeout));
        let writer = match writer {
            Ok(handle) => handle,
            Err(e) => {
                shared.stop.store(true, Ordering::Release);
                let _ = reader.join();
                return Err(TransportError::Open(format!(
                    "cannot spawn writer thread: {e}"
                )));
            }
        };

        tracing::info!(%description, "slcan channel open");
        Ok(Self {
            description,
            tx: Some(tx),
            rx,
            shared,
            writer: Some(writer),
            reader: Some(reader),
        })
    }

    /// Asks the adapter for its status flags (`F` command).
    ///
    /// The answer arrives asynchronously: it is stored in [`SlcanStats::last_status`] and, if it
    /// reports a bus problem, returned as [`TransportError::Bus`] by the next
    /// [`CanTransport::recv`]. Firmwares without `F` support answer BEL instead.
    pub fn request_status(&mut self) -> Result<(), TransportError> {
        self.enqueue(codec::READ_STATUS.to_vec())
    }

    /// Snapshot of the transport counters.
    pub fn stats(&self) -> SlcanStats {
        let s = &self.shared;
        let status = s.last_status.load(Ordering::Relaxed);
        SlcanStats {
            rx_frames: s.rx_frames.load(Ordering::Relaxed),
            tx_frames: s.tx_frames.load(Ordering::Relaxed),
            adapter_errors: s.adapter_errors.load(Ordering::Relaxed),
            ignored_frames: s.ignored_frames.load(Ordering::Relaxed),
            decode_errors: s.decode_errors.load(Ordering::Relaxed),
            rx_dropped: s.rx_dropped.load(Ordering::Relaxed),
            // The low byte holds the flags, bit 8 marks presence.
            last_status: (status & 0x100 != 0).then_some(StatusFlags((status & 0xFF) as u8)),
        }
    }

    fn enqueue(&self, line: Vec<u8>) -> Result<(), TransportError> {
        if self.shared.is_disconnected() {
            return Err(TransportError::Disconnected);
        }
        let Some(tx) = &self.tx else {
            return Err(TransportError::Disconnected);
        };
        match tx.try_send(line) {
            Ok(()) => Ok(()),
            Err(TrySendError::Full(_)) => Err(TransportError::Io(io::Error::new(
                io::ErrorKind::WouldBlock,
                "slcan transmit queue full (adapter not accepting data)",
            ))),
            Err(TrySendError::Disconnected(_)) => {
                self.shared.mark_disconnected();
                Err(TransportError::Disconnected)
            }
        }
    }
}

impl CanTransport for SlcanTransport {
    fn send(&mut self, frame: &Frame) -> Result<(), TransportError> {
        tracing::trace!(%frame, "slcan tx queued");
        self.enqueue(codec::encode_frame(frame))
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
                Err(RecvTimeoutError::Timeout) => return Ok(None),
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

impl Drop for SlcanTransport {
    fn drop(&mut self) {
        // Closing the queue makes the writer flush pending frames, send `C` and exit.
        self.tx.take();
        if self.writer.take().is_some_and(|h| h.join().is_err()) {
            tracing::error!("slcan writer thread panicked");
        }
        self.shared.stop.store(true, Ordering::Release);
        if self.reader.take().is_some_and(|h| h.join().is_err()) {
            tracing::error!("slcan reader thread panicked");
        }
        tracing::info!(description = %self.description, "slcan transport closed");
    }
}

fn open_error(port: &str, e: &serialport::Error) -> TransportError {
    use serialport::ErrorKind;
    let hint = match e.kind() {
        ErrorKind::NoDevice => " (port not found or in use by another program)",
        ErrorKind::Io(io::ErrorKind::PermissionDenied) => {
            " (access denied – port busy or insufficient permissions)"
        }
        ErrorKind::Io(io::ErrorKind::NotFound) => " (port not found)",
        _ => "",
    };
    TransportError::Open(format!("{port}: {e}{hint}"))
}

fn is_transient(e: &io::Error) -> bool {
    matches!(
        e.kind(),
        io::ErrorKind::TimedOut | io::ErrorKind::WouldBlock | io::ErrorKind::Interrupted
    )
}

/// Writes a complete command, retrying on timeouts until `timeout` elapses.
fn write_command<W: Write>(w: &mut W, bytes: &[u8], timeout: Duration) -> io::Result<()> {
    let deadline = Instant::now() + timeout;
    let mut rest = bytes;
    while !rest.is_empty() {
        match w.write(rest) {
            Ok(0) => return Err(io::ErrorKind::WriteZero.into()),
            Ok(n) => rest = rest.get(n..).unwrap_or_default(),
            Err(e) if is_transient(&e) => {
                if Instant::now() >= deadline {
                    return Err(io::Error::new(io::ErrorKind::TimedOut, "write timed out"));
                }
                thread::sleep(Duration::from_millis(1));
            }
            Err(e) => return Err(e),
        }
    }
    match w.flush() {
        Err(e) if !is_transient(&e) => Err(e),
        _ => Ok(()),
    }
}

/// Outcome of waiting for the answer to a setup command.
#[derive(Debug, PartialEq, Eq)]
enum Answer {
    Ack,
    Bel,
    Timeout,
}

/// Reads until the first ACK/BEL or until `timeout`. Other messages are appended to `extra`.
fn await_answer<R: Read>(
    r: &mut R,
    decoder: &mut LineDecoder,
    timeout: Duration,
    extra: &mut Vec<Message>,
) -> Result<Answer, TransportError> {
    let deadline = Instant::now() + timeout;
    let mut buf = [0u8; 256];
    while Instant::now() < deadline {
        let n = match r.read(&mut buf) {
            Ok(0) => return Err(TransportError::Open("adapter closed the connection".into())),
            Ok(n) => n,
            Err(e) if is_transient(&e) => continue,
            Err(e) => return Err(TransportError::Open(format!("read failed: {e}"))),
        };
        let mut answer = None;
        for msg in decoder.push(buf.get(..n).unwrap_or_default()) {
            match msg {
                Ok(Message::Ack) if answer.is_none() => answer = Some(Answer::Ack),
                Ok(Message::Error) if answer.is_none() => answer = Some(Answer::Bel),
                Ok(other) => extra.push(other),
                Err(e) => tracing::debug!(%e, "ignoring undecodable line during open"),
            }
        }
        if let Some(answer) = answer {
            return Ok(answer);
        }
    }
    Ok(Answer::Timeout)
}

/// Performs `C`, `Sn`, `O`. Returns messages received right after `O` (e.g. first frames).
fn handshake<R: Read, W: Write>(
    r: &mut R,
    w: &mut W,
    decoder: &mut LineDecoder,
    options: &SlcanOptions,
) -> Result<Vec<Message>, TransportError> {
    let write = |w: &mut W, cmd: &[u8], what: &str| {
        tracing::debug!(command = what, "slcan setup");
        write_command(w, cmd, options.write_timeout)
            .map_err(|e| TransportError::Open(format!("cannot send {what} command: {e}")))
    };

    // Close first: a previous session may have left the channel open. BEL here only means
    // "already closed"; everything received before the answer is stale and discarded.
    write(w, codec::CLOSE, "close")?;
    let answer = await_answer(r, decoder, options.ack_timeout, &mut Vec::new())?;
    tracing::debug!(?answer, "answer to close");
    decoder.reset();

    let bitrate_cmd = codec::bitrate_command(options.bitrate);
    write(w, &bitrate_cmd, "bitrate")?;
    match await_answer(r, decoder, options.ack_timeout, &mut Vec::new())? {
        Answer::Bel => {
            return Err(TransportError::Open(format!(
                "adapter rejected bitrate {} (S{})",
                options.bitrate,
                codec::bitrate_code(options.bitrate)
            )));
        }
        Answer::Timeout => tracing::debug!("no answer to bitrate command, assuming success"),
        Answer::Ack => {}
    }

    let mut early = Vec::new();
    write(w, codec::OPEN, "open")?;
    match await_answer(r, decoder, options.ack_timeout, &mut early)? {
        Answer::Bel => {
            return Err(TransportError::Open(
                "adapter rejected the open command".into(),
            ));
        }
        Answer::Timeout => tracing::debug!("no answer to open command, assuming success"),
        Answer::Ack => {}
    }
    Ok(early)
}

fn deliver(item: RxItem, shared: &Shared, out: &Sender<RxItem>) {
    match out.try_send(item) {
        Ok(()) => {}
        Err(TrySendError::Full(_)) => {
            Shared::bump(&shared.rx_dropped);
            tracing::warn!("slcan receive queue full, dropping item");
        }
        // The transport handle is gone; nothing to deliver to.
        Err(TrySendError::Disconnected(_)) => {}
    }
}

fn handle_message(msg: Result<Message, codec::DecodeError>, shared: &Shared, out: &Sender<RxItem>) {
    match msg {
        Ok(Message::Frame(raw)) => match raw.to_frame() {
            Some(frame) => {
                tracing::trace!(%frame, "slcan rx");
                Shared::bump(&shared.rx_frames);
                deliver(Ok(frame), shared, out);
            }
            None => {
                Shared::bump(&shared.ignored_frames);
                tracing::debug!(?raw, "ignoring extended/remote frame");
            }
        },
        Ok(Message::Ack) => tracing::trace!("slcan ack"),
        Ok(Message::Error) => {
            Shared::bump(&shared.adapter_errors);
            tracing::warn!("slcan adapter answered BEL (command rejected)");
            deliver(
                Err(TransportError::Protocol(
                    "adapter rejected a command (BEL)".into(),
                )),
                shared,
                out,
            );
        }
        Ok(Message::Status(flags)) => {
            shared
                .last_status
                .store(0x100 | u16::from(flags.0), Ordering::Relaxed);
            if flags.has_error() {
                tracing::warn!(%flags, "slcan status reports bus problem");
                deliver(Err(TransportError::Bus(flags.to_string())), shared, out);
            } else {
                tracing::debug!(%flags, "slcan status");
            }
        }
        Ok(Message::Info(info)) => tracing::debug!(%info, "slcan info"),
        Err(e) => {
            Shared::bump(&shared.decode_errors);
            tracing::warn!(%e, "undecodable data from slcan adapter");
        }
    }
}

fn reader_loop<R: Read>(mut r: R, mut decoder: LineDecoder, shared: &Shared, out: &Sender<RxItem>) {
    let mut buf = [0u8; 512];
    while !shared.stop.load(Ordering::Acquire) {
        match r.read(&mut buf) {
            Ok(0) => {
                tracing::warn!("slcan adapter closed the stream");
                shared.mark_disconnected();
                break;
            }
            Ok(n) => {
                for msg in decoder.push(buf.get(..n).unwrap_or_default()) {
                    handle_message(msg, shared, out);
                }
            }
            Err(e) if is_transient(&e) => {}
            Err(e) => {
                tracing::warn!(%e, "slcan read failed, adapter disconnected");
                shared.mark_disconnected();
                break;
            }
        }
    }
    tracing::debug!("slcan reader thread stopped");
}

fn writer_loop<W: Write>(
    mut w: W,
    lines: &Receiver<Vec<u8>>,
    shared: &Shared,
    write_timeout: Duration,
) {
    // Ends when the transport handle drops its sender.
    for line in lines.iter() {
        if let Err(e) = write_command(&mut w, &line, write_timeout) {
            tracing::warn!(%e, "slcan write failed, adapter disconnected");
            shared.mark_disconnected();
            return;
        }
        if line.first() == Some(&b't') {
            Shared::bump(&shared.tx_frames);
        }
    }
    if !shared.is_disconnected() {
        match write_command(&mut w, codec::CLOSE, write_timeout) {
            Ok(()) => tracing::debug!("slcan channel closed"),
            Err(e) => tracing::debug!(%e, "could not send close command"),
        }
    }
    tracing::debug!("slcan writer thread stopped");
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::VecDeque;
    use std::sync::Mutex;

    type Responder = Box<dyn FnMut(&[u8]) -> Vec<u8> + Send>;

    /// In-memory serial port. Reads time out like a real port configured with a timeout.
    struct MockState {
        to_host: VecDeque<u8>,
        from_host: Vec<u8>,
        line: Vec<u8>,
        disconnected: bool,
        /// Maximum bytes returned per read (exercises partial reads).
        chunk: usize,
        /// Called for every complete command line written by the host.
        responder: Responder,
    }

    #[derive(Clone)]
    struct Mock(Arc<Mutex<MockState>>);

    impl Mock {
        fn new(responder: impl FnMut(&[u8]) -> Vec<u8> + Send + 'static) -> Self {
            Self(Arc::new(Mutex::new(MockState {
                to_host: VecDeque::new(),
                from_host: Vec::new(),
                line: Vec::new(),
                disconnected: false,
                chunk: 3,
                responder: Box::new(responder),
            })))
        }

        fn acking() -> Self {
            Self::new(|_| b"\r".to_vec())
        }

        fn state(&self) -> std::sync::MutexGuard<'_, MockState> {
            self.0.lock().expect("mock lock")
        }

        fn inject(&self, bytes: &[u8]) {
            self.state().to_host.extend(bytes);
        }

        fn written(&self) -> Vec<u8> {
            self.state().from_host.clone()
        }

        fn unplug(&self) {
            self.state().disconnected = true;
        }
    }

    impl Read for Mock {
        fn read(&mut self, buf: &mut [u8]) -> io::Result<usize> {
            let mut s = self.state();
            if s.disconnected {
                return Err(io::Error::new(io::ErrorKind::BrokenPipe, "unplugged"));
            }
            if s.to_host.is_empty() {
                drop(s);
                thread::sleep(Duration::from_millis(2));
                return Err(io::ErrorKind::TimedOut.into());
            }
            let n = buf.len().min(s.chunk).min(s.to_host.len());
            for slot in buf.iter_mut().take(n) {
                *slot = s.to_host.pop_front().unwrap_or_default();
            }
            Ok(n)
        }
    }

    impl Write for Mock {
        fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
            let mut s = self.state();
            if s.disconnected {
                return Err(io::Error::new(io::ErrorKind::BrokenPipe, "unplugged"));
            }
            s.from_host.extend_from_slice(buf);
            for &b in buf {
                s.line.push(b);
                if b == b'\r' {
                    let line = std::mem::take(&mut s.line);
                    let answer = (s.responder)(&line);
                    s.to_host.extend(answer);
                }
            }
            Ok(buf.len())
        }

        fn flush(&mut self) -> io::Result<()> {
            Ok(())
        }
    }

    fn options() -> SlcanOptions {
        SlcanOptions {
            ack_timeout: Duration::from_millis(50),
            ..SlcanOptions::new(Bitrate::K500)
        }
    }

    fn open(mock: &Mock) -> SlcanTransport {
        SlcanTransport::from_io(mock.clone(), mock.clone(), options(), "mock".into())
            .expect("open succeeds")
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

    const LONG: Duration = Duration::from_secs(2);

    #[test]
    fn open_sequence_is_close_bitrate_open() {
        let mock = Mock::acking();
        let t = open(&mock);
        assert_eq!(mock.written(), b"C\rS6\rO\r");
        assert_eq!(t.describe(), "mock");
    }

    #[test]
    fn open_uses_requested_bitrate() {
        let mock = Mock::acking();
        let opts = SlcanOptions {
            bitrate: Bitrate::M1,
            ..options()
        };
        let _t = SlcanTransport::from_io(mock.clone(), mock.clone(), opts, "mock".into())
            .expect("open succeeds");
        assert!(mock.written().starts_with(b"C\rS8\rO\r"));
    }

    #[test]
    fn open_succeeds_with_silent_firmware() {
        let mock = Mock::new(|_| Vec::new());
        let _t = open(&mock);
        assert_eq!(mock.written(), b"C\rS6\rO\r");
    }

    #[test]
    fn open_ignores_bel_for_close_and_stale_data() {
        let mock = Mock::new(|line| match line {
            b"C\r" => b"t0010\r\x07".to_vec(),
            _ => b"\r".to_vec(),
        });
        let mut t = open(&mock);
        assert_eq!(t.recv(Duration::from_millis(50)).expect("no error"), None);
        assert_eq!(t.stats().adapter_errors, 0);
    }

    #[test]
    fn open_fails_when_bitrate_rejected() {
        let mock = Mock::new(|line| {
            if line.starts_with(b"S") {
                b"\x07".to_vec()
            } else {
                b"\r".to_vec()
            }
        });
        let err = SlcanTransport::from_io(mock.clone(), mock.clone(), options(), "mock".into())
            .expect_err("must fail");
        assert!(
            matches!(err, TransportError::Open(ref m) if m.contains("500k")),
            "{err}"
        );
        assert_eq!(mock.written(), b"C\rS6\r", "must not open the channel");
    }

    #[test]
    fn open_fails_when_open_rejected() {
        let mock = Mock::new(|line| {
            if line == b"O\r" {
                b"\x07".to_vec()
            } else {
                b"\r".to_vec()
            }
        });
        let err = SlcanTransport::from_io(mock.clone(), mock.clone(), options(), "mock".into())
            .expect_err("must fail");
        assert!(matches!(err, TransportError::Open(_)));
    }

    #[test]
    fn open_fails_when_port_dead() {
        let mock = Mock::acking();
        mock.unplug();
        let err = SlcanTransport::from_io(mock.clone(), mock.clone(), options(), "mock".into())
            .expect_err("must fail");
        assert!(matches!(err, TransportError::Open(_)));
    }

    #[test]
    fn frames_right_after_open_ack_are_kept() {
        let mock = Mock::new(|line| match line {
            b"O\r" => b"\rt0011AA\r".to_vec(),
            _ => b"\r".to_vec(),
        });
        let mut t = open(&mock);
        assert_eq!(t.recv(LONG).expect("ok"), Some(frame(1, &[0xAA])));
    }

    #[test]
    fn send_writes_encoded_frame() {
        let mock = Mock::acking();
        let mut t = open(&mock);
        t.send(&frame(1, &[0xF3, 0x01, 0xF5])).expect("send");
        assert!(wait_until(|| mock.written().ends_with(b"t0013F301F5\r")));
        assert!(wait_until(|| t.stats().tx_frames == 1));
    }

    #[test]
    fn receives_frames_split_across_reads() {
        let mock = Mock::acking();
        let mut t = open(&mock);
        mock.inject(b"t0012AB");
        assert_eq!(t.recv(Duration::from_millis(30)).expect("ok"), None);
        mock.inject(b"CD\rt7FF0\r");
        assert_eq!(t.recv(LONG).expect("ok"), Some(frame(1, &[0xAB, 0xCD])));
        assert_eq!(t.recv(LONG).expect("ok"), Some(frame(0x7FF, &[])));
        assert_eq!(t.stats().rx_frames, 2);
    }

    #[test]
    fn recv_zero_timeout_polls() {
        let mock = Mock::acking();
        let mut t = open(&mock);
        assert_eq!(t.recv(Duration::ZERO).expect("ok"), None);
        mock.inject(b"t0010\r");
        assert!(wait_until(|| t.stats().rx_frames == 1));
        assert_eq!(t.recv(Duration::ZERO).expect("ok"), Some(frame(1, &[])));
    }

    #[test]
    fn recv_times_out() {
        let mock = Mock::acking();
        let mut t = open(&mock);
        let start = Instant::now();
        assert_eq!(t.recv(Duration::from_millis(40)).expect("ok"), None);
        let elapsed = start.elapsed();
        assert!(elapsed >= Duration::from_millis(35), "{elapsed:?}");
        assert!(elapsed < Duration::from_secs(1), "{elapsed:?}");
    }

    #[test]
    fn bel_is_reported_and_not_fatal() {
        let mock = Mock::acking();
        let mut t = open(&mock);
        mock.inject(b"\x07t0010\r");
        assert!(matches!(t.recv(LONG), Err(TransportError::Protocol(_))));
        assert_eq!(t.recv(LONG).expect("ok"), Some(frame(1, &[])));
        assert_eq!(t.stats().adapter_errors, 1);
        t.send(&frame(2, &[])).expect("still usable");
    }

    #[test]
    fn extended_remote_and_garbage_are_ignored() {
        let mock = Mock::acking();
        let mut t = open(&mock);
        mock.inject(b"T12345678111\rr0010\rgarbage\r\xFF\xFF\rt0020\r");
        assert_eq!(t.recv(LONG).expect("ok"), Some(frame(2, &[])));
        let stats = t.stats();
        assert_eq!(stats.ignored_frames, 2);
        assert_eq!(stats.decode_errors, 2);
    }

    #[test]
    fn status_flags_are_requested_and_reported() {
        let mock = Mock::new(|line| match line {
            b"F\r" => b"FA0\r".to_vec(),
            _ => b"\r".to_vec(),
        });
        let mut t = open(&mock);
        t.request_status().expect("queued");
        match t.recv(LONG) {
            Err(TransportError::Bus(msg)) => assert!(msg.contains("bus error"), "{msg}"),
            other => panic!("expected bus error, got {other:?}"),
        }
        assert_eq!(t.stats().last_status, Some(StatusFlags(0xA0)));
    }

    #[test]
    fn healthy_status_is_not_an_error() {
        let mock = Mock::new(|line| match line {
            b"F\r" => b"F00\r".to_vec(),
            _ => b"\r".to_vec(),
        });
        let mut t = open(&mock);
        t.request_status().expect("queued");
        assert!(wait_until(|| t.stats().last_status == Some(StatusFlags(0))));
        assert_eq!(t.recv(Duration::from_millis(20)).expect("ok"), None);
    }

    #[test]
    fn unplug_reports_disconnected() {
        let mock = Mock::acking();
        let mut t = open(&mock);
        mock.inject(b"t0010\r");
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
        // Dropping after a disconnect must not hang or panic.
        drop(t);
    }

    #[test]
    fn write_failure_reports_disconnected() {
        let mock = Mock::acking();
        let mut t = open(&mock);
        mock.unplug();
        // The first send may be accepted into the queue before the writer notices.
        let _ = t.send(&frame(1, &[]));
        assert!(wait_until(|| matches!(
            t.send(&frame(1, &[])),
            Err(TransportError::Disconnected)
        )));
        assert!(wait_until(|| matches!(
            t.recv(Duration::from_millis(5)),
            Err(TransportError::Disconnected)
        )));
    }

    #[test]
    fn drop_flushes_queue_and_closes_channel() {
        let mock = Mock::acking();
        let mut t = open(&mock);
        t.send(&frame(1, &[0x01])).expect("send");
        drop(t);
        assert_eq!(mock.written(), b"C\rS6\rO\rt001101\rC\r");
    }

    #[test]
    fn transport_is_object_safe_and_send() {
        fn assert_send<T: Send>(_: &T) {}
        let mock = Mock::acking();
        let t: Box<dyn CanTransport> = Box::new(open(&mock));
        assert_send(&t);
        assert_eq!(t.describe(), "mock");
    }

    #[test]
    fn options_defaults() {
        let o = SlcanOptions::default();
        assert_eq!(o.bitrate, Bitrate::K500);
        assert!(o.read_timeout < o.ack_timeout);
    }
}
