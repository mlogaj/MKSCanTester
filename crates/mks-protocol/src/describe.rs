//! Human-readable descriptions of raw frames, e.g. for a CAN traffic log.

use std::fmt;

use crate::code;
use crate::command::Command;
use crate::frame::Frame;
use crate::response::Response;
use crate::types::ChecksumMode;

/// Direction of a frame on the bus.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum FrameDirection {
    /// Host → driver ("downlink", a [`Command`]).
    Request,
    /// Driver → host ("uplink", a [`Response`]).
    Response,
}

impl fmt::Display for FrameDirection {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            FrameDirection::Request => "TX",
            FrameDirection::Response => "RX",
        })
    }
}

/// Describes a frame using the default checksum method.
///
/// Examples: `enable motor`, `read speed: -120 rpm`,
/// `broadcast: move relative (pulses): CW 3200 pulses @ 300 rpm, acc 2`,
/// `set work mode (invalid: CRC mismatch: expected 0x88, found 0x00)`.
///
/// Never panics; undecodable frames are described with the decode error.
pub fn describe(frame: &Frame, direction: FrameDirection) -> String {
    describe_with(frame, direction, ChecksumMode::Checksum8)
}

/// Like [`describe`] with a selectable checksum method.
pub fn describe_with(frame: &Frame, direction: FrameDirection, mode: ChecksumMode) -> String {
    let prefix = if frame.id() == 0 { "broadcast: " } else { "" };
    let decoded = match direction {
        FrameDirection::Request => Command::decode_with(frame, mode).map(|c| c.to_string()),
        FrameDirection::Response => Response::decode_with(frame, mode).map(|r| r.to_string()),
    };
    match decoded {
        Ok(text) => format!("{prefix}{text}"),
        Err(err) => {
            let name = frame.data().first().and_then(|&c| code::name(c));
            match name {
                Some(n) => format!("{prefix}{n} (invalid: {err})"),
                None => format!("{prefix}invalid: {err}"),
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn describes_valid_and_invalid_frames() {
        let f = Frame::with_crc(1, &[0xF3, 0x01]).expect("frame");
        assert_eq!(describe(&f, FrameDirection::Request), "enable motor");

        let f = Frame::with_crc(1, &[0x32, 0xFF, 0x88]).expect("frame");
        assert_eq!(
            describe(&f, FrameDirection::Response),
            "read speed: -120 rpm"
        );

        let f = Frame::new(1, &[0x82, 0x05, 0x00]).expect("frame");
        assert_eq!(
            describe(&f, FrameDirection::Request),
            "set work mode (invalid: CRC mismatch: expected 0x88, found 0x00)"
        );

        let f = Frame::new(1, &[]).expect("frame");
        assert!(describe(&f, FrameDirection::Response).starts_with("invalid"));

        let f = Frame::with_crc(0, &[0x4B]).expect("frame");
        assert_eq!(
            describe(&f, FrameDirection::Request),
            "broadcast: sync execute"
        );
    }
}
