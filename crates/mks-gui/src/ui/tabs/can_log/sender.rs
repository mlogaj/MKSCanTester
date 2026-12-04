//! Raw frame sender: input fields, validation and history.

use std::collections::VecDeque;

use mks_protocol::{Frame, MAX_DATA_LEN};

use super::hex::{format_hex, format_id, parse_can_id, parse_hex_bytes};

/// Number of sent frames kept in the history.
pub const HISTORY_LEN: usize = 20;

/// A frame sent with the raw sender, as the user entered it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct SentRaw {
    /// Target CAN ID.
    pub id: u16,
    /// Bytes entered (without the CRC if `append_crc`).
    pub bytes: Vec<u8>,
    /// Whether the CRC was appended.
    pub append_crc: bool,
}

impl SentRaw {
    /// Short label for the history list, e.g. `0x001: F3 01 +CRC`.
    pub fn label(&self) -> String {
        let crc = if self.append_crc { " +CRC" } else { "" };
        format!("{}: {}{crc}", format_id(self.id), format_hex(&self.bytes))
    }
}

/// State of the raw sender.
#[derive(Debug, Clone)]
pub struct RawSender {
    /// CAN ID input (`1`, `0x01`, `01h`).
    pub id_text: String,
    /// Data bytes input (`F3 01`, `0xF3,0x01`, …).
    pub data_text: String,
    /// Append the MKS CRC to the entered bytes.
    pub append_crc: bool,
    /// Recently sent frames, newest first, without duplicates.
    pub history: VecDeque<SentRaw>,
}

impl Default for RawSender {
    fn default() -> Self {
        Self {
            id_text: String::new(),
            data_text: String::new(),
            append_crc: true,
            history: VecDeque::new(),
        }
    }
}

impl RawSender {
    /// Parses the inputs.
    pub fn parse(&self) -> Result<SentRaw, String> {
        let id = parse_can_id(&self.id_text)?;
        let bytes = parse_hex_bytes(&self.data_text).map_err(|e| format!("data: {e}"))?;
        if bytes.is_empty() {
            return Err("enter data bytes, e.g. F3 01".into());
        }
        let max = if self.append_crc {
            MAX_DATA_LEN - 1
        } else {
            MAX_DATA_LEN
        };
        if bytes.len() > max {
            let crc = if self.append_crc { " + CRC" } else { "" };
            return Err(format!(
                "{} bytes entered, at most {max}{crc} fit into a CAN frame",
                bytes.len()
            ));
        }
        Ok(SentRaw {
            id,
            bytes,
            append_crc: self.append_crc,
        })
    }

    /// The frame that would be sent, or why the input is invalid.
    pub fn build(&self) -> Result<Frame, String> {
        let raw = self.parse()?;
        let frame = if raw.append_crc {
            Frame::with_crc(raw.id, &raw.bytes)
        } else {
            Frame::new(raw.id, &raw.bytes)
        };
        frame.map_err(|e| e.to_string())
    }

    /// Records the current input as sent (moves duplicates to the front).
    pub fn record_sent(&mut self) {
        if let Ok(raw) = self.parse() {
            self.history.retain(|h| *h != raw);
            self.history.push_front(raw);
            self.history.truncate(HISTORY_LEN);
        }
    }

    /// Fills the inputs from a history entry.
    pub fn load(&mut self, raw: &SentRaw) {
        self.id_text = format_id(raw.id);
        self.data_text = format_hex(&raw.bytes);
        self.append_crc = raw.append_crc;
    }

    /// Fills the inputs from a logged frame. A valid CRC is stripped and re-appended
    /// automatically, so the payload can be edited.
    pub fn load_frame(&mut self, frame: &Frame) {
        let append_crc = frame.has_valid_crc();
        let bytes = if append_crc {
            frame.payload()
        } else {
            frame.data()
        };
        self.load(&SentRaw {
            id: frame.id(),
            bytes: bytes.to_vec(),
            append_crc,
        });
    }
}

#[cfg(test)]
mod tests {
    use std::time::{Duration, Instant};

    use mks_protocol::{Response, describe};

    use super::*;

    fn sender(id: &str, data: &str, append_crc: bool) -> RawSender {
        RawSender {
            id_text: id.into(),
            data_text: data.into(),
            append_crc,
            ..RawSender::default()
        }
    }

    #[test]
    fn builds_frame_with_crc() {
        let s = sender("1", "F3 01", true);
        let f = s.build().expect("frame");
        assert_eq!(f.id(), 1);
        assert_eq!(f.data(), &[0xF3, 0x01, 0xF5]);
        assert_eq!(
            describe(&f, mks_protocol::FrameDirection::Request),
            "enable motor"
        );
    }

    #[test]
    fn builds_frame_without_crc() {
        let s = sender("0x02", "0x82, 0x05, 0x00", false);
        let f = s.build().expect("frame");
        assert_eq!(f.id(), 2);
        assert_eq!(f.data(), &[0x82, 0x05, 0x00]);
        assert!(!f.has_valid_crc());
    }

    #[test]
    fn rejects_invalid_input() {
        assert!(sender("", "F3 01", true).build().is_err());
        assert!(sender("0x800", "F3 01", true).build().is_err());
        assert!(sender("1", "", true).build().is_err());
        assert!(sender("1", "zz", true).build().is_err());
        assert!(
            sender("1", "01 02 03 04 05 06 07 08", true)
                .build()
                .is_err()
        );
        assert!(
            sender("1", "01 02 03 04 05 06 07 08", false)
                .build()
                .is_ok()
        );
        assert!(
            sender("1", "01 02 03 04 05 06 07 08 09", false)
                .build()
                .is_err()
        );
        assert!(sender("1", "01 02 03 04 05 06 07", true).build().is_ok());
    }

    #[test]
    fn history_is_deduplicated_and_bounded() {
        let mut s = sender("1", "F3 01", true);
        s.record_sent();
        s.data_text = "F3 00".into();
        s.record_sent();
        s.data_text = "f3,01".into();
        s.record_sent();
        assert_eq!(s.history.len(), 2);
        assert_eq!(s.history[0].bytes, [0xF3, 0x01]);
        assert_eq!(s.history[0].label(), "0x001: F3 01 +CRC");

        for i in 0..30u8 {
            s.data_text = format!("{i:02X}");
            s.record_sent();
        }
        assert_eq!(s.history.len(), HISTORY_LEN);

        let first = s.history[HISTORY_LEN - 1].clone();
        let mut other = RawSender::default();
        other.load(&first);
        assert_eq!(other.parse(), Ok(first));
    }

    #[test]
    fn loads_logged_frames() {
        let mut s = RawSender::default();
        s.load_frame(&Frame::with_crc(3, &[0xF3, 0x01]).expect("frame"));
        assert_eq!(
            (s.id_text.as_str(), s.data_text.as_str()),
            ("0x003", "F3 01")
        );
        assert!(s.append_crc);
        s.load_frame(&Frame::new(3, &[0x82, 0x05, 0x00]).expect("frame"));
        assert_eq!(s.data_text, "82 05 00");
        assert!(!s.append_crc);
    }

    /// Acceptance criterion of #11: raw frames with automatic CRC are accepted by the motor.
    #[test]
    fn raw_frame_with_auto_crc_is_accepted_by_simulated_motor() {
        let mut motor = mks_sim::SimMotor::new(1);
        let frame = sender("1", "F3 01", true).build().expect("frame");
        let replies = motor.handle_frame(&frame, Instant::now());
        let reply = replies.first().expect("reply");
        assert!(reply.has_valid_crc());
        assert!(Response::decode(reply).is_ok());
        assert!(motor.state().enabled);

        // The same bytes without CRC are ignored.
        let mut motor = mks_sim::SimMotor::new(1);
        let frame = sender("1", "F3 01", false).build().expect("frame");
        let later = Instant::now() + Duration::from_millis(1);
        assert!(motor.handle_frame(&frame, later).is_empty());
        assert!(!motor.state().enabled);
    }
}
