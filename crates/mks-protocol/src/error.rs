//! Error types for encoding and decoding.

use crate::frame::FrameError;

/// Error returned when a [`Command`](crate::Command) cannot be encoded.
#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
pub enum EncodeError {
    /// A parameter is outside the range allowed by the manual.
    #[error("{field} = {value} is out of range ({min}..={max})")]
    OutOfRange {
        /// Name of the offending parameter.
        field: &'static str,
        /// The supplied value.
        value: i64,
        /// Smallest allowed value.
        min: i64,
        /// Largest allowed value.
        max: i64,
    },
    /// The CAN frame could not be built (e.g. the CAN ID exceeds 11 bits).
    #[error(transparent)]
    Frame(#[from] FrameError),
}

impl EncodeError {
    pub(crate) fn out_of_range(
        field: &'static str,
        value: impl Into<i64>,
        min: impl Into<i64>,
        max: impl Into<i64>,
    ) -> Self {
        EncodeError::OutOfRange {
            field,
            value: value.into(),
            min: min.into(),
            max: max.into(),
        }
    }
}

/// Error returned when a [`Frame`](crate::Frame) cannot be decoded into a
/// [`Command`](crate::Command) or [`Response`](crate::Response).
#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
pub enum DecodeError {
    /// The frame needs at least a command code and a CRC byte.
    #[error("frame too short (need command code and CRC)")]
    TooShort,
    /// The trailing CRC byte does not match.
    #[error("CRC mismatch: expected {expected:#04x}, found {found:#04x}")]
    BadCrc {
        /// The CRC computed over ID and payload.
        expected: u8,
        /// The CRC byte present in the frame.
        found: u8,
    },
    /// The command code is not known.
    #[error("unknown command code {0:#04x}")]
    UnknownCode(u8),
    /// The number of parameter bytes does not match the layout for this code.
    #[error("invalid length for code {code:#04x}: {len} parameter byte(s)")]
    BadLength {
        /// Command code (`data[0]`).
        code: u8,
        /// Number of parameter bytes (excluding code and CRC).
        len: usize,
    },
    /// A parameter has a value not allowed by the manual.
    #[error("invalid value for {field} in code {code:#04x}: {value}")]
    InvalidValue {
        /// Command code (`data[0]`).
        code: u8,
        /// Name of the offending parameter.
        field: &'static str,
        /// The value found.
        value: i64,
    },
}
