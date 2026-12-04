//! Serial port enumeration with CANable detection.

use crate::TransportError;

/// USB vendor ID of the CANable slcan firmware (pid.codes).
pub const CANABLE_SLCAN_VID: u16 = 0x16D0;
/// USB product ID of the CANable slcan firmware (pid.codes).
pub const CANABLE_SLCAN_PID: u16 = 0x117E;

/// `true` if the USB VID/PID belong to a CANable (incl. CANable Pro) running slcan firmware.
pub fn is_canable_slcan(vid: u16, pid: u16) -> bool {
    vid == CANABLE_SLCAN_VID && pid == CANABLE_SLCAN_PID
}

/// USB details of a serial port.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UsbDetails {
    /// USB vendor ID.
    pub vid: u16,
    /// USB product ID.
    pub pid: u16,
    /// Manufacturer string, if reported.
    pub manufacturer: Option<String>,
    /// Product string, if reported.
    pub product: Option<String>,
    /// Serial number string, if reported.
    pub serial_number: Option<String>,
}

/// A serial port found on the system.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct PortInfo {
    /// Port name to pass to [`SlcanTransport::open`](super::SlcanTransport::open), e.g. `COM5`
    /// or `/dev/ttyACM0`.
    pub name: String,
    /// USB details, `None` for non-USB ports (PCI, Bluetooth, unknown).
    pub usb: Option<UsbDetails>,
    /// `true` if the USB VID/PID identify a CANable with slcan firmware.
    pub likely_canable: bool,
}

impl PortInfo {
    /// Builds an entry, deriving [`PortInfo::likely_canable`] from the USB IDs.
    pub fn new(name: impl Into<String>, usb: Option<UsbDetails>) -> Self {
        let likely_canable = usb.as_ref().is_some_and(|u| is_canable_slcan(u.vid, u.pid));
        Self {
            name: name.into(),
            usb,
            likely_canable,
        }
    }

    /// Short human readable label, e.g. `"COM5 – CANable 2.0 (16D0:117E)"`.
    pub fn label(&self) -> String {
        match &self.usb {
            Some(u) => {
                let product = u.product.as_deref().unwrap_or("USB serial");
                format!("{} – {} ({:04X}:{:04X})", self.name, product, u.vid, u.pid)
            }
            None => self.name.clone(),
        }
    }
}

impl From<serialport::SerialPortInfo> for PortInfo {
    fn from(info: serialport::SerialPortInfo) -> Self {
        let usb = match info.port_type {
            serialport::SerialPortType::UsbPort(u) => Some(UsbDetails {
                vid: u.vid,
                pid: u.pid,
                manufacturer: u.manufacturer,
                product: u.product,
                serial_number: u.serial_number,
            }),
            _ => None,
        };
        PortInfo::new(info.port_name, usb)
    }
}

/// Sorts likely CANables first, then other USB ports, then the rest; by name within groups.
fn sort_ports(ports: &mut [PortInfo]) {
    ports.sort_by(|a, b| {
        (!a.likely_canable, a.usb.is_none(), &a.name).cmp(&(
            !b.likely_canable,
            b.usb.is_none(),
            &b.name,
        ))
    });
}

/// Lists the serial ports of the system.
///
/// All ports are returned (likely CANables first, then other USB serial ports, then non-USB
/// ports) so that adapters with unknown USB IDs can still be selected. This function only
/// queries the OS; it does not open any port.
pub fn list_ports() -> Result<Vec<PortInfo>, TransportError> {
    let ports = serialport::available_ports()
        .map_err(|e| TransportError::Open(format!("cannot enumerate serial ports: {e}")))?;
    let mut ports: Vec<PortInfo> = ports.into_iter().map(PortInfo::from).collect();
    sort_ports(&mut ports);
    tracing::debug!(count = ports.len(), "enumerated serial ports");
    Ok(ports)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn usb(vid: u16, pid: u16, product: Option<&str>) -> Option<UsbDetails> {
        Some(UsbDetails {
            vid,
            pid,
            manufacturer: None,
            product: product.map(str::to_owned),
            serial_number: Some("123".into()),
        })
    }

    #[test]
    fn detects_canable() {
        assert!(is_canable_slcan(0x16D0, 0x117E));
        assert!(!is_canable_slcan(0x16D0, 0x0001));
        assert!(!is_canable_slcan(0x0403, 0x6001));
        assert!(PortInfo::new("COM5", usb(0x16D0, 0x117E, None)).likely_canable);
        assert!(!PortInfo::new("COM3", usb(0x0403, 0x6001, None)).likely_canable);
        assert!(!PortInfo::new("COM1", None).likely_canable);
    }

    #[test]
    fn labels() {
        let p = PortInfo::new("COM5", usb(0x16D0, 0x117E, Some("CANable 2.0")));
        assert_eq!(p.label(), "COM5 – CANable 2.0 (16D0:117E)");
        assert_eq!(PortInfo::new("COM1", None).label(), "COM1");
        assert_eq!(
            PortInfo::new("COM3", usb(0x0403, 0x6001, None)).label(),
            "COM3 – USB serial (0403:6001)"
        );
    }

    #[test]
    fn converts_from_serialport_info() {
        let info = serialport::SerialPortInfo {
            port_name: "COM9".into(),
            port_type: serialport::SerialPortType::PciPort,
        };
        assert_eq!(PortInfo::from(info), PortInfo::new("COM9", None));
    }

    #[test]
    fn sorts_canable_first_then_usb() {
        let mut ports = vec![
            PortInfo::new("COM1", None),
            PortInfo::new("COM7", usb(0x0403, 0x6001, None)),
            PortInfo::new("COM9", usb(0x16D0, 0x117E, None)),
            PortInfo::new("COM4", usb(0x16D0, 0x117E, None)),
        ];
        sort_ports(&mut ports);
        let names: Vec<_> = ports.iter().map(|p| p.name.as_str()).collect();
        assert_eq!(names, ["COM4", "COM9", "COM7", "COM1"]);
    }
}
