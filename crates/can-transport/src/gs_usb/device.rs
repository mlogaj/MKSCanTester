//! USB access for gs_usb: a small device abstraction (so the transport can be tested with a
//! mock), its `nusb` implementation, and device enumeration.

use std::time::{Duration, Instant};

use nusb::MaybeFuture;
use nusb::transfer::{Buffer, Bulk, ControlIn, ControlOut, ControlType, In, Out, Recipient};

use crate::TransportError;

/// Error of a single USB transfer.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum UsbError {
    /// The transfer did not complete within its timeout.
    #[error("USB transfer timed out")]
    Timeout,
    /// The device is gone.
    #[error("USB device disconnected")]
    Disconnected,
    /// The device rejected the request (STALL).
    #[error("request rejected by the device (stall)")]
    Stall,
    /// Any other failure.
    #[error("USB error: {0}")]
    Other(String),
}

impl From<nusb::transfer::TransferError> for UsbError {
    fn from(e: nusb::transfer::TransferError) -> Self {
        use nusb::transfer::TransferError as E;
        match e {
            E::Cancelled => UsbError::Timeout,
            E::Disconnected => UsbError::Disconnected,
            E::Stall => UsbError::Stall,
            other => UsbError::Other(other.to_string()),
        }
    }
}

/// Vendor control requests to the gs_usb interface (recipient: interface).
pub trait GsUsbControl: Send {
    /// Host → device request with data stage.
    fn control_out(&mut self, request: u8, value: u16, data: &[u8]) -> Result<(), UsbError>;
    /// Device → host request reading up to `length` bytes.
    fn control_in(&mut self, request: u8, value: u16, length: u16) -> Result<Vec<u8>, UsbError>;
}

/// The bulk IN endpoint (frames from the device).
pub trait GsUsbBulkIn: Send {
    /// Waits up to `timeout` for one transfer. `Ok(None)` when nothing arrived.
    fn read(&mut self, timeout: Duration) -> Result<Option<Vec<u8>>, UsbError>;
}

/// The bulk OUT endpoint (frames to the device).
pub trait GsUsbBulkOut: Send {
    /// Sends one transfer, giving up after `timeout`.
    fn write(&mut self, data: &[u8], timeout: Duration) -> Result<(), UsbError>;
}

/// The three channels of an opened gs_usb interface.
pub struct GsUsbParts {
    /// Control requests.
    pub control: Box<dyn GsUsbControl>,
    /// Bulk IN.
    pub bulk_in: Box<dyn GsUsbBulkIn>,
    /// Bulk OUT.
    pub bulk_out: Box<dyn GsUsbBulkOut>,
}

impl std::fmt::Debug for GsUsbParts {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("GsUsbParts").finish_non_exhaustive()
    }
}

/// A known gs_usb compatible adapter (VID, PID, name).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct KnownDevice {
    /// USB vendor ID.
    pub vid: u16,
    /// USB product ID.
    pub pid: u16,
    /// Description.
    pub name: &'static str,
}

/// USB vendor ID of candleLight_fw (OpenMoko), used by every board it supports including the
/// CANable / CANable Pro / CANable 2.x builds and the Makerbase "CANable-MKS".
pub const CANDLELIGHT_VID: u16 = 0x1D50;
/// USB product ID of candleLight_fw.
pub const CANDLELIGHT_PID: u16 = 0x606F;

/// Adapters known to speak gs_usb (device table of the Linux `gs_usb` driver).
pub const KNOWN_DEVICES: [KnownDevice; 6] = [
    KnownDevice {
        vid: CANDLELIGHT_VID,
        pid: CANDLELIGHT_PID,
        name: "candleLight / CANable (gs_usb)",
    },
    KnownDevice {
        vid: 0x1209,
        pid: 0x2323,
        name: "candleLight (pid.codes)",
    },
    KnownDevice {
        vid: 0x1CD2,
        pid: 0x606F,
        name: "CES CANext FD",
    },
    KnownDevice {
        vid: 0x16D0,
        pid: 0x10B8,
        name: "ABE CANdebugger FD",
    },
    KnownDevice {
        vid: 0x16D0,
        pid: 0x0F30,
        name: "Xylanta SAINT3",
    },
    KnownDevice {
        vid: 0x1209,
        pid: 0xCA01,
        name: "Cannectivity",
    },
];

/// The known gs_usb adapter with these IDs, if any.
pub fn known_device(vid: u16, pid: u16) -> Option<&'static KnownDevice> {
    KNOWN_DEVICES.iter().find(|d| d.vid == vid && d.pid == pid)
}

/// `true` if the USB VID/PID belong to a known gs_usb (candleLight) adapter.
pub fn is_gs_usb(vid: u16, pid: u16) -> bool {
    known_device(vid, pid).is_some()
}

/// A gs_usb adapter found by [`list_devices`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct GsUsbDeviceInfo {
    /// USB vendor ID.
    pub vid: u16,
    /// USB product ID.
    pub pid: u16,
    /// Manufacturer string, if known without opening the device.
    pub manufacturer: Option<String>,
    /// Product string, e.g. `"canable gs_usb"`.
    pub product: Option<String>,
    /// Serial number (candleLight: 24 hex digits of the MCU unique ID).
    pub serial_number: Option<String>,
    /// Bus / host controller identifier.
    pub bus_id: String,
    /// Address on the bus.
    pub address: u8,
    /// Number of the gs_usb interface (normally 0).
    pub interface: u8,
    /// Driver bound to the device (Windows only), e.g. `WinUSB` or `usbccgp`.
    pub driver: Option<String>,
}

impl GsUsbDeviceInfo {
    /// Stable identifier used to select the device: the serial number, or
    /// `bus:address` if the device has none.
    pub fn id(&self) -> String {
        match &self.serial_number {
            Some(s) if !s.is_empty() => s.clone(),
            _ => format!("{}:{}", self.bus_id, self.address),
        }
    }

    /// Human readable label, e.g. `"canable gs_usb – SN 0034… (1D50:606F)"`.
    pub fn label(&self) -> String {
        let name = self
            .product
            .clone()
            .or_else(|| known_device(self.vid, self.pid).map(|d| d.name.to_owned()))
            .unwrap_or_else(|| "gs_usb adapter".to_owned());
        let id = match &self.serial_number {
            Some(s) if !s.is_empty() => format!("SN {s}"),
            _ => format!("bus {} addr {}", self.bus_id, self.address),
        };
        format!("{name} – {id} ({:04X}:{:04X})", self.vid, self.pid)
    }
}

/// Picks the device matching `selector` from `devices`.
///
/// `selector` is matched (case-insensitively) against [`GsUsbDeviceInfo::id`] and the serial
/// number first, then interpreted as a zero-based index into `devices`. An empty selector
/// selects the first device.
pub fn select_device<'a>(
    devices: &'a [GsUsbDeviceInfo],
    selector: &str,
) -> Result<&'a GsUsbDeviceInfo, TransportError> {
    let selector = selector.trim();
    if devices.is_empty() {
        return Err(TransportError::Open(
            "no gs_usb (candleLight) adapter found".into(),
        ));
    }
    if selector.is_empty() {
        return devices
            .first()
            .ok_or_else(|| TransportError::Open("no gs_usb adapter found".into()));
    }
    let by_id = devices.iter().find(|d| {
        d.id().eq_ignore_ascii_case(selector)
            || d.serial_number
                .as_deref()
                .is_some_and(|s| s.eq_ignore_ascii_case(selector))
    });
    if let Some(d) = by_id {
        return Ok(d);
    }
    if let Ok(index) = selector.parse::<usize>() {
        return devices.get(index).ok_or_else(|| {
            TransportError::Open(format!(
                "gs_usb adapter index {index} out of range ({} found)",
                devices.len()
            ))
        });
    }
    Err(TransportError::Open(format!(
        "gs_usb adapter '{selector}' not found (use the serial number or index shown by the \
         device list)"
    )))
}

/// Lists connected gs_usb (candleLight) adapters by their USB IDs.
///
/// Only the OS device list is queried; no device is opened.
pub fn list_devices() -> Result<Vec<GsUsbDeviceInfo>, TransportError> {
    let devices = nusb::list_devices()
        .wait()
        .map_err(|e| TransportError::Open(format!("cannot enumerate USB devices: {e}")))?;
    let mut found: Vec<GsUsbDeviceInfo> = devices
        .filter(|d| is_gs_usb(d.vendor_id(), d.product_id()))
        .map(|d| device_info(&d))
        .collect();
    found.sort_by_key(GsUsbDeviceInfo::id);
    tracing::debug!(count = found.len(), "enumerated gs_usb adapters");
    Ok(found)
}

fn device_info(d: &nusb::DeviceInfo) -> GsUsbDeviceInfo {
    // The gs_usb function is the first vendor specific interface (candleLight: 0, DFU: 1).
    let interface = d
        .interfaces()
        .find(|i| i.class() == 0xFF)
        .map_or(0, nusb::InterfaceInfo::interface_number);
    #[cfg(target_os = "windows")]
    let driver = d.driver().map(str::to_owned);
    #[cfg(not(target_os = "windows"))]
    let driver = None;
    GsUsbDeviceInfo {
        vid: d.vendor_id(),
        pid: d.product_id(),
        manufacturer: d.manufacturer_string().map(str::to_owned),
        product: d.product_string().map(str::to_owned),
        serial_number: d.serial_number().map(str::to_owned),
        bus_id: bus_id(d),
        address: address(d),
        interface,
        driver,
    }
}

#[cfg(any(target_os = "linux", target_os = "macos", target_os = "windows"))]
fn bus_id(d: &nusb::DeviceInfo) -> String {
    d.bus_id().to_owned()
}

#[cfg(not(any(target_os = "linux", target_os = "macos", target_os = "windows")))]
fn bus_id(_: &nusb::DeviceInfo) -> String {
    String::new()
}

#[cfg(any(target_os = "linux", target_os = "macos", target_os = "windows"))]
fn address(d: &nusb::DeviceInfo) -> u8 {
    d.device_address()
}

#[cfg(not(any(target_os = "linux", target_os = "macos", target_os = "windows")))]
fn address(_: &nusb::DeviceInfo) -> u8 {
    0
}

/// Finds the device `info` again and opens its gs_usb interface.
pub(crate) fn open_nusb(info: &GsUsbDeviceInfo) -> Result<GsUsbParts, TransportError> {
    let label = info.label();
    let devices = nusb::list_devices()
        .wait()
        .map_err(|e| TransportError::Open(format!("cannot enumerate USB devices: {e}")))?;
    let device_info = devices
        .filter(|d| is_gs_usb(d.vendor_id(), d.product_id()))
        .find(|d| device_info(d).id() == info.id())
        .ok_or_else(|| TransportError::Open(format!("{label}: device not found")))?;
    let device = device_info
        .open()
        .wait()
        .map_err(|e| open_error(&label, "cannot open device", &e))?;
    // Linux binds the in-kernel gs_usb driver; detach it (no-op elsewhere).
    let interface = device
        .detach_and_claim_interface(info.interface)
        .wait()
        .map_err(|e| open_error(&label, "cannot claim the gs_usb interface", &e))?;

    let (mut ep_in, mut ep_out) = (None, None);
    if let Some(desc) = interface.descriptor() {
        for ep in desc.endpoints() {
            if ep.transfer_type() != nusb::descriptors::TransferType::Bulk {
                continue;
            }
            if ep.address() & 0x80 != 0 {
                ep_in.get_or_insert(ep.address());
            } else {
                ep_out.get_or_insert(ep.address());
            }
        }
    }
    let (Some(ep_in), Some(ep_out)) = (ep_in, ep_out) else {
        return Err(TransportError::Open(format!(
            "{label}: bulk endpoints not found on interface {}",
            info.interface
        )));
    };
    let bulk_in = interface
        .endpoint::<Bulk, In>(ep_in)
        .map_err(|e| open_error(&label, "cannot open bulk IN endpoint", &e))?;
    let bulk_out = interface
        .endpoint::<Bulk, Out>(ep_out)
        .map_err(|e| open_error(&label, "cannot open bulk OUT endpoint", &e))?;
    Ok(GsUsbParts {
        control: Box::new(NusbControl { interface }),
        bulk_in: Box::new(NusbBulkIn::new(bulk_in)),
        bulk_out: Box::new(NusbBulkOut { ep: bulk_out }),
    })
}

fn open_error(label: &str, what: &str, e: &nusb::Error) -> TransportError {
    let hint = match e.kind() {
        nusb::ErrorKind::Busy => " (in use by another program?)",
        nusb::ErrorKind::PermissionDenied => " (permission denied – udev rule missing?)",
        nusb::ErrorKind::NotFound | nusb::ErrorKind::Unsupported if cfg!(windows) => {
            " (WinUSB driver not installed for the adapter? See README: candleLight on Windows)"
        }
        _ => "",
    };
    TransportError::Open(format!("{label}: {what}: {e}{hint}"))
}

/// Timeout of control requests.
const CONTROL_TIMEOUT: Duration = Duration::from_millis(1000);

struct NusbControl {
    interface: nusb::Interface,
}

impl GsUsbControl for NusbControl {
    fn control_out(&mut self, request: u8, value: u16, data: &[u8]) -> Result<(), UsbError> {
        self.interface
            .control_out(
                ControlOut {
                    control_type: ControlType::Vendor,
                    recipient: Recipient::Interface,
                    request,
                    value,
                    // WinUSB requires the interface number in the low byte of wIndex.
                    index: u16::from(self.interface.interface_number()),
                    data,
                },
                CONTROL_TIMEOUT,
            )
            .wait()
            .map_err(UsbError::from)
    }

    fn control_in(&mut self, request: u8, value: u16, length: u16) -> Result<Vec<u8>, UsbError> {
        self.interface
            .control_in(
                ControlIn {
                    control_type: ControlType::Vendor,
                    recipient: Recipient::Interface,
                    request,
                    value,
                    index: u16::from(self.interface.interface_number()),
                    length,
                },
                CONTROL_TIMEOUT,
            )
            .wait()
            .map_err(UsbError::from)
    }
}

/// Number of IN transfers kept queued so no frame is missed between reads.
const IN_TRANSFERS: usize = 8;

struct NusbBulkIn {
    ep: nusb::Endpoint<Bulk, In>,
    transfer_len: usize,
}

impl NusbBulkIn {
    fn new(ep: nusb::Endpoint<Bulk, In>) -> Self {
        // One max-size packet holds a classic frame (20/24 bytes, or 64 when the firmware pads).
        let transfer_len = ep.max_packet_size().max(1);
        let mut this = Self { ep, transfer_len };
        while this.ep.pending() < IN_TRANSFERS {
            this.submit(Buffer::new(transfer_len));
        }
        this
    }

    fn submit(&mut self, mut buffer: Buffer) {
        buffer.clear();
        buffer.set_requested_len(self.transfer_len);
        self.ep.submit(buffer);
    }
}

impl GsUsbBulkIn for NusbBulkIn {
    fn read(&mut self, timeout: Duration) -> Result<Option<Vec<u8>>, UsbError> {
        if self.ep.pending() == 0 {
            self.submit(Buffer::new(self.transfer_len));
        }
        let Some(completion) = self.ep.wait_next_complete(timeout) else {
            return Ok(None);
        };
        let data = completion
            .buffer
            .get(..completion.actual_len)
            .map(<[u8]>::to_vec);
        let status = completion.status;
        self.submit(completion.buffer);
        status.map_err(|e| match UsbError::from(e) {
            // A cancelled IN transfer was not requested by us: treat it as a lost device.
            UsbError::Timeout => UsbError::Other("IN transfer cancelled".into()),
            other => other,
        })?;
        Ok(data)
    }
}

impl Drop for NusbBulkIn {
    fn drop(&mut self) {
        self.ep.cancel_all();
        let deadline = Instant::now() + Duration::from_millis(500);
        while self.ep.pending() > 0 && Instant::now() < deadline {
            let _ = self.ep.wait_next_complete(Duration::from_millis(50));
        }
    }
}

struct NusbBulkOut {
    ep: nusb::Endpoint<Bulk, Out>,
}

impl GsUsbBulkOut for NusbBulkOut {
    fn write(&mut self, data: &[u8], timeout: Duration) -> Result<(), UsbError> {
        let mut buffer = Buffer::new(data.len());
        buffer.extend_from_slice(data);
        self.ep.submit(buffer);
        if let Some(completion) = self.ep.wait_next_complete(timeout) {
            return completion.status.map_err(UsbError::from);
        }
        // Timed out: cancel and collect the transfer, but never wait unboundedly.
        self.ep.cancel_all();
        let deadline = Instant::now() + Duration::from_secs(1);
        while self.ep.pending() > 0 {
            if Instant::now() >= deadline {
                return Err(UsbError::Other(
                    "cancelled OUT transfer did not complete".into(),
                ));
            }
            let _ = self.ep.wait_next_complete(Duration::from_millis(50));
        }
        Err(UsbError::Timeout)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn info(serial: Option<&str>, address: u8) -> GsUsbDeviceInfo {
        GsUsbDeviceInfo {
            vid: CANDLELIGHT_VID,
            pid: CANDLELIGHT_PID,
            manufacturer: Some("canable.io".into()),
            product: Some("canable gs_usb".into()),
            serial_number: serial.map(str::to_owned),
            bus_id: "1".into(),
            address,
            interface: 0,
            driver: None,
        }
    }

    #[test]
    fn known_ids() {
        assert!(is_gs_usb(0x1D50, 0x606F));
        assert!(is_gs_usb(0x1209, 0x2323));
        // CANable slcan firmware is not gs_usb.
        assert!(!is_gs_usb(0x16D0, 0x117E));
        assert_eq!(
            known_device(0x1D50, 0x606F).map(|d| d.name),
            Some("candleLight / CANable (gs_usb)")
        );
    }

    #[test]
    fn ids_and_labels() {
        let d = info(Some("0034002A5734570520383236"), 5);
        assert_eq!(d.id(), "0034002A5734570520383236");
        assert_eq!(
            d.label(),
            "canable gs_usb – SN 0034002A5734570520383236 (1D50:606F)"
        );
        let mut d = info(None, 7);
        assert_eq!(d.id(), "1:7");
        d.product = None;
        assert_eq!(
            d.label(),
            "candleLight / CANable (gs_usb) – bus 1 addr 7 (1D50:606F)"
        );
    }

    #[test]
    fn selection() {
        let devices = [info(Some("AA01"), 3), info(Some("0001"), 4), info(None, 9)];
        let pick = |s: &str| select_device(&devices, s).map(|d| d.address).ok();
        assert_eq!(pick(""), Some(3));
        assert_eq!(pick("aa01"), Some(3));
        // A serial number that looks like an index wins over the index.
        assert_eq!(pick("0001"), Some(4));
        assert_eq!(pick("1"), Some(4));
        assert_eq!(pick("2"), Some(9));
        assert_eq!(pick("1:9"), Some(9));
        assert_eq!(pick("3"), None);
        assert_eq!(pick("nope"), None);
        assert!(select_device(&[], "").is_err());
    }

    #[test]
    fn transfer_errors_map() {
        use nusb::transfer::TransferError as E;
        assert_eq!(UsbError::from(E::Cancelled), UsbError::Timeout);
        assert_eq!(UsbError::from(E::Disconnected), UsbError::Disconnected);
        assert_eq!(UsbError::from(E::Stall), UsbError::Stall);
        assert!(matches!(UsbError::from(E::Fault), UsbError::Other(_)));
    }
}
