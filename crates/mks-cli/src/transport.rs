//! Opens the CAN transport selected on the command line.
//!
//! This mirrors the GUI's factory in `mks-gui/src/connection.rs`; both could move into a
//! shared place (e.g. `can-transport` behind a feature, or a small `mks-connect` crate).

use std::time::Duration;

use anyhow::{Context, Result, bail};
use can_transport::gs_usb::GsUsbTransport;
use can_transport::slcan::SlcanTransport;
use can_transport::virtual_bus::VirtualEndpoint;
use can_transport::{CanTransport, Frame, TransportError};

use crate::args::{Cli, Interface};

/// CAN IDs of the motors created for `--interface sim`.
pub const SIMULATED_MOTOR_IDS: [u16; 2] = [1, 2];

/// Opens the transport described by the global options.
pub fn open_transport(cli: &Cli) -> Result<Box<dyn CanTransport>> {
    match cli.interface {
        Interface::Slcan => {
            let Some(port) = cli.port.as_deref().filter(|p| !p.is_empty()) else {
                bail!(
                    "--port is required for the slcan interface (run `mks-cli ports` to list \
                     serial ports, or use `--interface sim`)"
                );
            };
            let transport = SlcanTransport::open(port, cli.bitrate)
                .with_context(|| format!("cannot open slcan adapter on {port}"))?;
            Ok(Box::new(transport))
        }
        Interface::Gsusb => {
            // An explicit selection is required so that no adapter is opened by accident.
            let Some(selector) = cli.port.as_deref().filter(|p| !p.trim().is_empty()) else {
                bail!(
                    "--port is required for the gsusb interface: the adapter's serial number or                      index (run `mks-cli ports` to list gs_usb adapters)"
                );
            };
            let transport = GsUsbTransport::open(selector, cli.bitrate)
                .with_context(|| format!("cannot open gs_usb adapter '{selector}'"))?;
            Ok(Box::new(transport))
        }
        Interface::Sim => Ok(Box::new(SimulatorTransport::start())),
    }
}

/// A virtual bus endpoint together with the simulator that owns the motors on that bus.
struct SimulatorTransport {
    // Field order matters: the endpoint is dropped before the simulator is stopped.
    endpoint: VirtualEndpoint,
    _simulator: mks_sim::Simulator,
}

impl SimulatorTransport {
    fn start() -> Self {
        let (simulator, endpoint) = mks_sim::connect(SIMULATED_MOTOR_IDS);
        Self {
            endpoint,
            _simulator: simulator,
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
