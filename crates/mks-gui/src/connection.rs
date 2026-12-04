//! Connection parameters and the single factory that opens a CAN transport.
//!
//! Every transport the GUI uses is created by [`open_transport`]. Adding a new interface
//! (the simulator from #4, gs_usb from #12) means: make [`Interface::is_available`] return
//! `true` for it and add one match arm to [`open_transport`].

use can_transport::slcan::SlcanTransport;
use can_transport::{Bitrate, CanTransport, TransportError};
use serde::{Deserialize, Serialize};

/// The kind of CAN interface to connect through.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
pub enum Interface {
    /// CANable (or compatible) with slcan firmware on a serial port.
    #[default]
    Slcan,
    /// CANable with candleLight (gs_usb) firmware – planned in #12.
    GsUsb,
    /// In-process simulated motors on a virtual bus – planned in #4.
    Simulator,
}

impl Interface {
    /// All interfaces in the order shown in the selector.
    pub const ALL: [Interface; 3] = [Interface::Slcan, Interface::GsUsb, Interface::Simulator];

    /// Name shown in the interface selector.
    pub fn label(self) -> &'static str {
        match self {
            Interface::Slcan => "slcan (CANable)",
            Interface::GsUsb => "gs_usb (candleLight)",
            Interface::Simulator => "Simulator",
        }
    }

    /// `true` if this build can open the interface.
    pub fn is_available(self) -> bool {
        matches!(self, Interface::Slcan)
    }

    /// Why the interface is unavailable (shown as a tooltip), `None` if it is available.
    pub fn unavailable_reason(self) -> Option<&'static str> {
        match self {
            Interface::Slcan => None,
            Interface::GsUsb => Some("coming with #12"),
            Interface::Simulator => Some("coming with #4"),
        }
    }

    /// `true` if the interface is addressed by a serial port name.
    pub fn uses_serial_port(self) -> bool {
        matches!(self, Interface::Slcan)
    }
}

/// Everything needed to open a transport.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ConnectionSettings {
    /// Interface kind.
    pub interface: Interface,
    /// Serial port name (e.g. `COM5`), ignored by interfaces that do not use one.
    pub port: String,
    /// CAN bitrate.
    pub bitrate: Bitrate,
}

/// Opens the transport described by `settings`.
///
/// This may block (opening a serial port, adapter handshake) and is therefore called on the
/// communication worker thread, never on the GUI thread.
pub fn open_transport(
    settings: &ConnectionSettings,
) -> Result<Box<dyn CanTransport>, TransportError> {
    match settings.interface {
        Interface::Slcan => {
            if settings.port.is_empty() {
                return Err(TransportError::Open("no serial port selected".into()));
            }
            let transport = SlcanTransport::open(&settings.port, settings.bitrate)?;
            Ok(Box::new(transport))
        }
        // Simulator (#4): `Interface::Simulator => Ok(Box::new(<virtual bus endpoint>))`.
        Interface::GsUsb | Interface::Simulator => Err(TransportError::Open(format!(
            "{} is not available yet",
            settings.interface.label()
        ))),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unavailable_interfaces_report_errors() {
        for interface in [Interface::GsUsb, Interface::Simulator] {
            assert!(!interface.is_available());
            assert!(interface.unavailable_reason().is_some());
            let settings = ConnectionSettings {
                interface,
                port: String::new(),
                bitrate: Bitrate::K500,
            };
            assert!(open_transport(&settings).is_err());
        }
    }

    #[test]
    fn slcan_without_port_is_rejected_without_io() {
        let settings = ConnectionSettings {
            interface: Interface::Slcan,
            port: String::new(),
            bitrate: Bitrate::K500,
        };
        let err = open_transport(&settings).err().map(|e| e.to_string());
        assert_eq!(
            err.as_deref(),
            Some("cannot open CAN adapter: no serial port selected")
        );
    }
}
