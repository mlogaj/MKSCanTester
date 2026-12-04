//! Encoding and decoding of MKS SERVO42D/57D CAN messages.
//!
//! This crate is pure: it performs no I/O and never panics on malformed input.
//!
//! # Reference
//!
//! All command codes, layouts, ranges and status codes are taken from the official
//! **"MKS SERVO42D/57D CAN User Manual V1.0.9"** (firmware V1.0.9, dated
//! 2026-11-12), published by Makerbase at
//! <https://github.com/makerbase-motor/MKS-SERVO42D-57D/tree/master/User%20Manual/V1.0.9>
//! (file `MKS SERVO42&57D_CAN User Manual V1.0.9_20261112.pdf`). Section numbers in
//! the documentation of this crate refer to that manual. SERVO42D and SERVO57D share
//! the protocol. Items the manual leaves ambiguous are marked `TODO(verify)` in the
//! source.
//!
//! # Frame layout (manual Part 4)
//!
//! * CAN 2.0A standard frame, CAN ID = motor address (default `1`, `0` = broadcast,
//!   valid range up to `0x7FF`); broadcast and group IDs are never answered.
//! * `data[0]` = command code, `data[1..n-1]` = parameters (**big-endian**)
//! * `data[n-1]` = CRC = `(CAN_ID + sum(data[0..n-1])) & 0xFF` – or the constant
//!   `0x6B` if [`ChecksumMode::Fixed6B`] was selected with `4CH`.
//!
//! # Overview
//!
//! * [`Frame`] – the CAN frame type shared by the whole workspace, [`crc`].
//! * [`Command`] – typed requests: [`Command::encode`] / [`Command::decode`].
//! * [`Response`] – typed answers: [`Response::decode`]; answers to
//!   [`Command::ReadParam`] via [`Response::decode_param`].
//! * [`describe()`] – one-line human-readable description of any frame.
//! * [`units`] – pulses ↔ degrees ↔ revolutions ↔ encoder counts.
//! * [`code`] – the raw command code constants.
//!
//! ```
//! use mks_protocol::{Command, Direction, Frame, Response};
//!
//! let frame = Command::MoveRelativePulses {
//!     dir: Direction::Ccw,
//!     speed: 0x140,
//!     acc: 2,
//!     pulses: 0xFA00,
//! }
//! .encode(1)?;
//! // Example from manual 11.1.1.
//! assert_eq!(frame.data(), &[0xFD, 0x01, 0x40, 0x02, 0x00, 0xFA, 0x00, 0x3B]);
//!
//! let reply = Frame::with_crc(1, &[0xFD, 0x02])?;
//! assert!(Response::decode(&reply)?.is_motion_final());
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```

#![warn(missing_docs)]

pub mod code;
mod codec;
mod command;
mod describe;
mod error;
mod frame;
mod response;
mod types;
pub mod units;

pub use command::{
    Command, HomeParams, MAX_CURRENT_MA, MAX_INT24, MAX_PID, MAX_RELATIVE_PULSES, MAX_RUN_TIME,
    MAX_SINGLE_TURN_SPEED, MAX_SPEED_RPM, SingleTurnHome,
};
pub use describe::{FrameDirection, describe, describe_with};
pub use error::{DecodeError, EncodeError};
pub use frame::{FIXED_CHECKSUM, Frame, FrameError, MAX_DATA_LEN, MAX_STANDARD_ID, checksum, crc};
pub use response::{ParamValue, Response, VersionInfo};
pub use types::{
    AckStatus, AutoRunStatus, CalibrationStatus, CanBitrate, ChecksumMode, CurrentStatus,
    Direction, EnLevel, GoHomeMode, GoHomeStatus, HoldCurrent, HomeMode, HomeState, IoStatus,
    Microstep, MotionStatus, MotorStatus, OutputWrite, PidLoop, PidPair, SingleTurnHomeMode,
    WorkMode, ZeroPointAction,
};
