//! Connection parameters and the single factory that opens a CAN transport.
//!
//! Every transport the GUI uses is created by [`open_transport`]. Adding a new interface
//! means: make [`Interface::is_available`] return `true` for it and add one match arm to
//! [`open_transport`].

use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Mutex, PoisonError};
use std::time::Duration;

use can_transport::gs_usb::{GsUsbDeviceInfo, GsUsbTransport};
use can_transport::slcan::SlcanTransport;
use can_transport::virtual_bus::VirtualEndpoint;
use can_transport::{Bitrate, CanTransport, Frame, TransportError};
use serde::{Deserialize, Serialize};

/// CAN IDs of the motors created when connecting to the simulator.
pub const SIMULATED_MOTOR_IDS: [u16; 2] = [1, 2];

/// The kind of CAN interface to connect through.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
pub enum Interface {
    /// CANable (or compatible) with slcan firmware on a serial port.
    #[default]
    Slcan,
    /// CANable with candleLight (gs_usb) firmware, accessed over USB.
    GsUsb,
    /// In-process simulated motors on a virtual bus (see [`SIMULATED_MOTOR_IDS`]).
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
        self.unavailable_reason().is_none()
    }

    /// Why the interface is unavailable (shown as a tooltip), `None` if it is available.
    pub fn unavailable_reason(self) -> Option<&'static str> {
        match self {
            Interface::Slcan => None,
            Interface::GsUsb => None,
            Interface::Simulator => None,
        }
    }

    /// `true` if the interface is addressed by the port setting: a serial port name for slcan,
    /// the adapter ID ([`GsUsbDeviceInfo::id`], serial number) for gs_usb.
    pub fn uses_serial_port(self) -> bool {
        matches!(self, Interface::Slcan | Interface::GsUsb)
    }
}

/// Everything needed to open a transport.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ConnectionSettings {
    /// Interface kind.
    pub interface: Interface,
    /// Serial port name (e.g. `COM5`) for slcan, adapter ID for gs_usb; ignored by the
    /// simulator.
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
        Interface::GsUsb => {
            // Never fall back to "the first adapter": only the selected one is opened.
            if settings.port.trim().is_empty() {
                return Err(TransportError::Open("no gs_usb adapter selected".into()));
            }
            let transport = GsUsbTransport::open(&settings.port, settings.bitrate)?;
            Ok(Box::new(transport))
        }
        Interface::Simulator => Ok(Box::new(SimulatorTransport::start())),
    }
}

/// gs_usb (candleLight) adapters found by [`list_gs_usb_devices`].
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct GsUsbDeviceList {
    /// Adapters, sorted by ID.
    pub devices: Vec<GsUsbDeviceInfo>,
    /// Error of the enumeration, if it failed.
    pub error: Option<String>,
}

impl GsUsbDeviceList {
    /// The adapter whose [`GsUsbDeviceInfo::id`] is `id`.
    pub fn find(&self, id: &str) -> Option<&GsUsbDeviceInfo> {
        self.devices.iter().find(|d| d.id() == id)
    }
}

/// Enumerates gs_usb adapters. Only queries the OS; no device is opened.
pub fn list_gs_usb_devices() -> GsUsbDeviceList {
    match can_transport::gs_usb::list_devices() {
        Ok(devices) => GsUsbDeviceList {
            devices,
            error: None,
        },
        Err(e) => GsUsbDeviceList {
            devices: Vec::new(),
            error: Some(e.to_string()),
        },
    }
}

/// The simulator of the open simulator connection (generation, handle).
static ACTIVE_SIMULATOR: Mutex<Option<(u64, mks_sim::SimHandle)>> = Mutex::new(None);
/// Generation counter so that an old connection cannot clear a newer one's handle.
static SIMULATOR_GENERATION: AtomicU64 = AtomicU64::new(0);

/// Handle to the motors of the currently open [`Interface::Simulator`] connection, for
/// fault injection from the GUI (lock rotor, mute, trip stall protection). `None` while
/// no simulator connection is open.
pub fn active_simulator() -> Option<mks_sim::SimHandle> {
    ACTIVE_SIMULATOR
        .lock()
        .unwrap_or_else(PoisonError::into_inner)
        .as_ref()
        .map(|(_, handle)| handle.clone())
}

/// A virtual bus endpoint together with the simulator that owns the motors on that bus.
///
/// The simulator thread lives exactly as long as the connection.
struct SimulatorTransport {
    // Field order matters: the endpoint is dropped before the simulator is stopped.
    endpoint: VirtualEndpoint,
    _simulator: mks_sim::Simulator,
    generation: u64,
}

impl SimulatorTransport {
    fn start() -> Self {
        let (simulator, endpoint) = mks_sim::connect(SIMULATED_MOTOR_IDS);
        let generation = SIMULATOR_GENERATION.fetch_add(1, Ordering::Relaxed) + 1;
        *ACTIVE_SIMULATOR
            .lock()
            .unwrap_or_else(PoisonError::into_inner) = Some((generation, simulator.handle()));
        Self {
            endpoint,
            _simulator: simulator,
            generation,
        }
    }
}

impl Drop for SimulatorTransport {
    fn drop(&mut self) {
        let mut active = ACTIVE_SIMULATOR
            .lock()
            .unwrap_or_else(PoisonError::into_inner);
        if active.as_ref().is_some_and(|(g, _)| *g == self.generation) {
            *active = None;
        }
    }
}

impl CanTransport for SimulatorTransport {
    fn send(&mut self, frame: &Frame) -> Result<(), TransportError> {
        self.endpoint.send(frame)
    }

    fn recv(&mut self, timeout: Duration) -> Result<Option<Frame>, TransportError> {
        self.endpoint.recv(timeout)
    }

    fn describe(&self) -> String {
        format!("Simulator (motor IDs {SIMULATED_MOTOR_IDS:?})")
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mks_protocol::{Command, Response};

    #[test]
    fn simulator_answers_through_the_factory() {
        let settings = ConnectionSettings {
            interface: Interface::Simulator,
            port: String::new(),
            bitrate: Bitrate::K500,
        };
        let mut transport = open_transport(&settings).expect("simulator opens");
        let frame = Command::Enable(true).encode(1).expect("valid command");
        transport.send(&frame).expect("send");
        let reply = transport
            .recv(Duration::from_secs(1))
            .expect("recv")
            .expect("simulated motor replies");
        assert!(matches!(Response::decode(&reply), Ok(Response::Ack { .. })));
    }

    #[test]
    fn all_interfaces_are_available() {
        for interface in Interface::ALL {
            assert!(interface.is_available(), "{interface:?}");
            assert_eq!(interface.unavailable_reason(), None);
        }
        assert!(Interface::GsUsb.uses_serial_port());
        assert!(!Interface::Simulator.uses_serial_port());
    }

    #[test]
    fn gs_usb_without_adapter_is_rejected_without_io() {
        let settings = ConnectionSettings {
            interface: Interface::GsUsb,
            port: "  ".into(),
            bitrate: Bitrate::K500,
        };
        let err = open_transport(&settings).err().map(|e| e.to_string());
        assert_eq!(
            err.as_deref(),
            Some("cannot open CAN adapter: no gs_usb adapter selected")
        );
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
