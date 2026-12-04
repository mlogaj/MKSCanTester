//! Encoding and decoding of MKS SERVO57D CAN messages.
//!
//! This crate is pure: it performs no I/O. It defines the [`Frame`] type shared by the
//! whole workspace and the MKS checksum ([`crc`]).
//!
//! Frame layout used by the MKS SERVO57D CAN protocol:
//!
//! * CAN 2.0A standard frame, CAN ID = motor address (default `1`, `0` = broadcast)
//! * `data[0]` = command code, `data[1..n-1]` = parameters (big-endian)
//! * `data[n-1]` = CRC = `(CAN_ID + sum(data[0..n-1])) & 0xFF`

mod frame;

pub use frame::{Frame, FrameError, MAX_DATA_LEN, MAX_STANDARD_ID, crc};
