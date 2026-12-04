//! CAN transports behind the common [`CanTransport`] trait.
//!
//! Implementations (one module each):
//! * [`slcan`] – CANable with slcan firmware (virtual COM port)
//! * [`gs_usb`] – CANable with candleLight firmware (USB, `nusb`)
//! * [`virtual_bus`] – in-process bus used by the simulator and tests

use std::fmt;
use std::time::Duration;

pub use mks_protocol::Frame;

pub mod gs_usb;
pub mod slcan;
pub mod virtual_bus;

/// CAN bus bitrate.
///
/// The MKS SERVO57D supports 125k, 250k, 500k (default) and 1M.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum Bitrate {
    /// 10 kbit/s
    K10,
    /// 20 kbit/s
    K20,
    /// 50 kbit/s
    K50,
    /// 100 kbit/s
    K100,
    /// 125 kbit/s
    K125,
    /// 250 kbit/s
    K250,
    /// 500 kbit/s (MKS default)
    #[default]
    K500,
    /// 800 kbit/s
    K800,
    /// 1 Mbit/s
    M1,
}

impl Bitrate {
    /// All bitrates in ascending order.
    pub const ALL: [Bitrate; 9] = [
        Bitrate::K10,
        Bitrate::K20,
        Bitrate::K50,
        Bitrate::K100,
        Bitrate::K125,
        Bitrate::K250,
        Bitrate::K500,
        Bitrate::K800,
        Bitrate::M1,
    ];

    /// Bitrates supported by the MKS SERVO57D.
    pub const MKS_SUPPORTED: [Bitrate; 4] =
        [Bitrate::K125, Bitrate::K250, Bitrate::K500, Bitrate::M1];

    /// Bitrate in bits per second.
    pub fn bits_per_second(self) -> u32 {
        match self {
            Bitrate::K10 => 10_000,
            Bitrate::K20 => 20_000,
            Bitrate::K50 => 50_000,
            Bitrate::K100 => 100_000,
            Bitrate::K125 => 125_000,
            Bitrate::K250 => 250_000,
            Bitrate::K500 => 500_000,
            Bitrate::K800 => 800_000,
            Bitrate::M1 => 1_000_000,
        }
    }
}

impl fmt::Display for Bitrate {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let bps = self.bits_per_second();
        if bps >= 1_000_000 {
            write!(f, "{}M", bps / 1_000_000)
        } else {
            write!(f, "{}k", bps / 1_000)
        }
    }
}

/// Errors reported by a transport.
#[derive(Debug, thiserror::Error)]
pub enum TransportError {
    /// The adapter could not be opened (port busy, not found, driver missing …).
    #[error("cannot open CAN adapter: {0}")]
    Open(String),
    /// The adapter was disconnected or the transport was closed.
    #[error("CAN adapter disconnected")]
    Disconnected,
    /// The adapter reported a CAN bus error (bus-off, error passive, …).
    #[error("CAN bus error: {0}")]
    Bus(String),
    /// The adapter sent data that could not be understood.
    #[error("protocol error from adapter: {0}")]
    Protocol(String),
    /// Underlying I/O error.
    #[error(transparent)]
    Io(#[from] std::io::Error),
}

impl TransportError {
    /// `true` if the transport is unusable after this error and must be reopened.
    ///
    /// Non-fatal errors (adapter rejected a command, bus warning, transient I/O such as a full
    /// transmit queue) are reported once; the transport keeps working afterwards.
    pub fn is_fatal(&self) -> bool {
        match self {
            TransportError::Open(_) | TransportError::Disconnected => true,
            TransportError::Bus(_) | TransportError::Protocol(_) => false,
            TransportError::Io(e) => !matches!(
                e.kind(),
                std::io::ErrorKind::WouldBlock
                    | std::io::ErrorKind::TimedOut
                    | std::io::ErrorKind::Interrupted
            ),
        }
    }
}

/// A bidirectional CAN connection.
///
/// A transport is opened by its implementation-specific constructor and closed when dropped.
/// Implementations must not block longer than the given timeout in [`CanTransport::recv`] and
/// should do blocking device I/O on a background thread.
pub trait CanTransport: Send {
    /// Queues a frame for transmission.
    fn send(&mut self, frame: &Frame) -> Result<(), TransportError>;

    /// Waits up to `timeout` for a received frame.
    ///
    /// Returns `Ok(None)` when the timeout elapses without a frame.
    /// A zero timeout performs a non-blocking poll.
    fn recv(&mut self, timeout: Duration) -> Result<Option<Frame>, TransportError>;

    /// Human readable description of the adapter, e.g. `"slcan COM5 @ 500k"`.
    fn describe(&self) -> String;
}

impl<T: CanTransport + ?Sized> CanTransport for Box<T> {
    fn send(&mut self, frame: &Frame) -> Result<(), TransportError> {
        (**self).send(frame)
    }

    fn recv(&mut self, timeout: Duration) -> Result<Option<Frame>, TransportError> {
        (**self).recv(timeout)
    }

    fn describe(&self) -> String {
        (**self).describe()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bitrate_display() {
        assert_eq!(Bitrate::K500.to_string(), "500k");
        assert_eq!(Bitrate::M1.to_string(), "1M");
        assert_eq!(Bitrate::default(), Bitrate::K500);
    }
}
