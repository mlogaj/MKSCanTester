//! Connection parameters and the single factory that opens a CAN transport.
//!
//! Every transport the GUI uses is created by [`open_transport`]. Adding a new interface
//! (gs_usb from #12) means: make [`Interface::is_available`] return `true` for it and add one
//! match arm to [`open_transport`].

use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Mutex, PoisonError};
use std::time::Duration;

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
    /// CANable with candleLight (gs_usb) firmware – planned in #12.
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
        matches!(self, Interface::Slcan | Interface::Simulator)
    }

    /// Why the interface is unavailable (shown as a tooltip), `None` if it is available.
    pub fn unavailable_reason(self) -> Option<&'static str> {
        match self {
            Interface::Slcan => None,
            Interface::GsUsb => Some("coming with #12"),
            Interface::Simulator => None,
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
        Interface::Simulator => Ok(Box::new(SimulatorTransport::start())),
        Interface::GsUsb => Err(TransportError::Open(format!(
            "{} is not available yet",
            settings.interface.label()
        ))),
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
    fn unavailable_interfaces_report_errors() {
        let interface = Interface::GsUsb;
        assert!(!interface.is_available());
        assert!(interface.unavailable_reason().is_some());
        let settings = ConnectionSettings {
            interface,
            port: String::new(),
            bitrate: Bitrate::K500,
        };
        assert!(open_transport(&settings).is_err());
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
