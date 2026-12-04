//! slcan (Lawicel ASCII) transport for CANable adapters with slcan firmware.
//!
//! * [`codec`] – pure encoding/decoding of the ASCII protocol (no I/O)
//! * [`SlcanTransport`] – [`CanTransport`](crate::CanTransport) over a serial port
//! * [`list_ports`] – serial port enumeration with CANable detection
//!
//! ```no_run
//! use std::time::Duration;
//! use can_transport::{Bitrate, CanTransport, Frame};
//! use can_transport::slcan::SlcanTransport;
//!
//! # fn main() -> Result<(), Box<dyn std::error::Error>> {
//! let mut bus = SlcanTransport::open("COM5", Bitrate::K500)?;
//! bus.send(&Frame::with_crc(1, &[0x30])?)?;
//! if let Some(reply) = bus.recv(Duration::from_millis(100))? {
//!     println!("{reply}");
//! }
//! # Ok(())
//! # }
//! ```

pub mod codec;
mod ports;
mod transport;

pub use ports::{
    CANABLE_SLCAN_PID, CANABLE_SLCAN_VID, PortInfo, UsbDetails, is_canable_slcan, list_ports,
};
pub use transport::{SlcanOptions, SlcanStats, SlcanTransport};
