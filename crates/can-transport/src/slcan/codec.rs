//! Pure encoder/decoder for the slcan (Lawicel) ASCII protocol.
//!
//! Nothing in this module performs I/O; every function is deterministic and safe to call with
//! arbitrary (garbage) input – decoding never panics.
//!
//! Commands sent to the adapter are terminated by `\r`. The adapter answers with
//! `\r` (ACK) or `\x07` (BEL, error) and spontaneously sends received frames:
//!
//! | Line            | Meaning                                         |
//! |-----------------|-------------------------------------------------|
//! | `tIIILDD..`     | standard (11-bit) data frame                    |
//! | `TIIIIIIIILDD..`| extended (29-bit) data frame                    |
//! | `rIIIL`         | standard remote frame                           |
//! | `RIIIIIIIIL`    | extended remote frame                           |
//! | `Fxx`           | status flags (answer to `F`)                    |
//! | `z` / `Z`       | transmit acknowledge (some firmwares)           |
//!
//! Frame lines may carry an optional trailing 4-hex-digit timestamp, which is parsed and kept
//! in [`SlcanFrame::timestamp`].

use std::fmt;

use crate::{Bitrate, Frame};

/// Command opening the CAN channel.
pub const OPEN: &[u8] = b"O\r";
/// Command closing the CAN channel.
pub const CLOSE: &[u8] = b"C\r";
/// Command requesting the status flags (answered with `Fxx\r`).
pub const READ_STATUS: &[u8] = b"F\r";
/// Positive acknowledge / line terminator.
pub const CR: u8 = b'\r';
/// Error response (BEL).
pub const BEL: u8 = 0x07;
/// Longest line accepted by [`LineDecoder`] before it is discarded as garbage.
///
/// The longest valid line (`T` + 8 ID + 1 DLC + 16 data + 4 timestamp) has 30 characters.
pub const MAX_LINE_LEN: usize = 64;

/// Highest valid 29-bit (CAN 2.0B) identifier.
pub const MAX_EXTENDED_ID: u32 = 0x1FFF_FFFF;

const HEX: &[u8; 16] = b"0123456789ABCDEF";

/// slcan setup code (`0`..=`8`) for a bitrate, as used in the `Sn` command.
pub fn bitrate_code(bitrate: Bitrate) -> u8 {
    match bitrate {
        Bitrate::K10 => 0,
        Bitrate::K20 => 1,
        Bitrate::K50 => 2,
        Bitrate::K100 => 3,
        Bitrate::K125 => 4,
        Bitrate::K250 => 5,
        Bitrate::K500 => 6,
        Bitrate::K800 => 7,
        Bitrate::M1 => 8,
    }
}

/// Inverse of [`bitrate_code`]; `None` for codes outside `0..=8`.
pub fn bitrate_from_code(code: u8) -> Option<Bitrate> {
    Bitrate::ALL.get(usize::from(code)).copied()
}

/// The complete `Sn\r` command selecting `bitrate`.
pub fn bitrate_command(bitrate: Bitrate) -> [u8; 3] {
    [b'S', b'0' + bitrate_code(bitrate), CR]
}

/// Encodes a standard data frame as `tIIILDD..\r`.
pub fn encode_frame(frame: &Frame) -> Vec<u8> {
    let data = frame.data();
    let mut out = Vec::with_capacity(6 + 2 * data.len());
    out.push(b't');
    push_hex(&mut out, u32::from(frame.id()), 3);
    // Length is at most 8 (guaranteed by `Frame`).
    out.push(HEX[data.len() & 0xF]);
    for &b in data {
        push_hex(&mut out, u32::from(b), 2);
    }
    out.push(CR);
    out
}

/// Encodes a standard remote frame request as `rIIIL\r`.
///
/// Returns `None` if `id` exceeds 11 bits or `dlc` exceeds 8.
pub fn encode_remote_frame(id: u16, dlc: u8) -> Option<Vec<u8>> {
    if id > mks_protocol::MAX_STANDARD_ID || usize::from(dlc) > mks_protocol::MAX_DATA_LEN {
        return None;
    }
    let mut out = Vec::with_capacity(6);
    out.push(b'r');
    push_hex(&mut out, u32::from(id), 3);
    out.push(HEX[usize::from(dlc)]);
    out.push(CR);
    Some(out)
}

fn push_hex(out: &mut Vec<u8>, value: u32, digits: u32) {
    for i in (0..digits).rev() {
        // Masked to 0..=15, always a valid index.
        out.push(HEX[((value >> (4 * i)) & 0xF) as usize]);
    }
}

/// A CAN frame as reported by an slcan adapter (standard or extended, data or remote).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SlcanFrame {
    /// CAN identifier (11 or 29 bits, see [`SlcanFrame::extended`]).
    pub id: u32,
    /// `true` for a 29-bit identifier (`T`/`R` lines).
    pub extended: bool,
    /// `true` for a remote transmission request (`r`/`R` lines).
    pub remote: bool,
    /// Data length code (0..=8). For remote frames no data bytes are present.
    pub dlc: u8,
    data: [u8; 8],
    /// Optional adapter timestamp in milliseconds (0..=59999) if timestamps are enabled.
    pub timestamp: Option<u16>,
}

impl SlcanFrame {
    /// The data bytes (empty for remote frames).
    pub fn data(&self) -> &[u8] {
        if self.remote {
            &[]
        } else {
            &self.data[..usize::from(self.dlc.min(8))]
        }
    }

    /// Converts to the workspace [`Frame`] type.
    ///
    /// Only standard data frames are representable; extended and remote frames return `None`.
    pub fn to_frame(&self) -> Option<Frame> {
        if self.extended || self.remote {
            return None;
        }
        let id = u16::try_from(self.id).ok()?;
        Frame::new(id, self.data()).ok()
    }
}

/// slcan status flags as returned by the `F` command.
///
/// Bit layout (Lawicel): 0 RX FIFO full, 1 TX FIFO full, 2 error warning, 3 data overrun,
/// 5 error passive, 6 arbitration lost, 7 bus error.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct StatusFlags(pub u8);

impl StatusFlags {
    const NAMES: [(u8, &'static str); 7] = [
        (0, "RX FIFO full"),
        (1, "TX FIFO full"),
        (2, "error warning"),
        (3, "data overrun"),
        (5, "error passive"),
        (6, "arbitration lost"),
        (7, "bus error"),
    ];

    fn bit(self, n: u8) -> bool {
        self.0 & (1 << n) != 0
    }

    /// Receive FIFO full.
    pub fn rx_fifo_full(self) -> bool {
        self.bit(0)
    }
    /// Transmit FIFO full.
    pub fn tx_fifo_full(self) -> bool {
        self.bit(1)
    }
    /// Error warning (error counter above 96).
    pub fn error_warning(self) -> bool {
        self.bit(2)
    }
    /// Data overrun.
    pub fn data_overrun(self) -> bool {
        self.bit(3)
    }
    /// Error passive (error counter above 127).
    pub fn error_passive(self) -> bool {
        self.bit(5)
    }
    /// Arbitration lost.
    pub fn arbitration_lost(self) -> bool {
        self.bit(6)
    }
    /// Bus error.
    pub fn bus_error(self) -> bool {
        self.bit(7)
    }

    /// `true` if any flag indicating a bus problem is set
    /// (error warning, data overrun, error passive or bus error).
    pub fn has_error(self) -> bool {
        self.error_warning() || self.data_overrun() || self.error_passive() || self.bus_error()
    }
}

impl fmt::Display for StatusFlags {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let mut first = true;
        for (bit, name) in Self::NAMES {
            if self.bit(bit) {
                if !first {
                    f.write_str(", ")?;
                }
                f.write_str(name)?;
                first = false;
            }
        }
        if first {
            f.write_str("ok")?;
        }
        Ok(())
    }
}

/// One decoded message from the adapter.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Message {
    /// Positive acknowledge (`\r`, `z\r` or `Z\r`).
    Ack,
    /// Error response (BEL): the adapter rejected the last command.
    Error,
    /// A received CAN frame.
    Frame(SlcanFrame),
    /// Status flags (`Fxx`).
    Status(StatusFlags),
    /// Informational answer (`V`, `v`, `N` – version / serial number) kept verbatim.
    Info(String),
}

/// Reasons a line from the adapter could not be decoded.
#[derive(Debug, Clone, PartialEq, Eq, thiserror::Error)]
pub enum DecodeError {
    /// The line starts with an unknown command character.
    #[error("unknown slcan response {0:?}")]
    Unknown(String),
    /// The line has a wrong length for its type.
    #[error("malformed slcan line {0:?}")]
    Malformed(String),
    /// A field contains a non-hex character or is out of range.
    #[error("invalid field in slcan line {0:?}")]
    InvalidField(String),
    /// The line exceeded [`MAX_LINE_LEN`] and was discarded.
    #[error("slcan line too long (> {MAX_LINE_LEN} bytes), discarded")]
    TooLong,
}

fn lossy(line: &[u8]) -> String {
    String::from_utf8_lossy(line).into_owned()
}

fn hex_digit(c: u8) -> Option<u8> {
    match c {
        b'0'..=b'9' => Some(c - b'0'),
        b'a'..=b'f' => Some(c - b'a' + 10),
        b'A'..=b'F' => Some(c - b'A' + 10),
        _ => None,
    }
}

/// Parses up to 8 hex digits into a `u32`.
fn parse_hex(digits: &[u8]) -> Option<u32> {
    if digits.is_empty() || digits.len() > 8 {
        return None;
    }
    digits
        .iter()
        .try_fold(0u32, |acc, &c| Some((acc << 4) | u32::from(hex_digit(c)?)))
}

/// Decodes one line received from the adapter, **without** its `\r` terminator.
///
/// An empty line is the ACK response.
pub fn decode_line(line: &[u8]) -> Result<Message, DecodeError> {
    let Some((&cmd, rest)) = line.split_first() else {
        return Ok(Message::Ack);
    };
    match cmd {
        b't' => decode_frame(line, rest, false, false),
        b'T' => decode_frame(line, rest, true, false),
        b'r' => decode_frame(line, rest, false, true),
        b'R' => decode_frame(line, rest, true, true),
        b'z' | b'Z' if rest.is_empty() => Ok(Message::Ack),
        b'F' => {
            if rest.len() != 2 {
                return Err(DecodeError::Malformed(lossy(line)));
            }
            let flags = parse_hex(rest).ok_or_else(|| DecodeError::InvalidField(lossy(line)))?;
            // Two hex digits always fit into a u8.
            Ok(Message::Status(StatusFlags(flags as u8)))
        }
        b'V' | b'v' | b'N' => Ok(Message::Info(lossy(line))),
        _ => Err(DecodeError::Unknown(lossy(line))),
    }
}

fn decode_frame(
    line: &[u8],
    rest: &[u8],
    extended: bool,
    remote: bool,
) -> Result<Message, DecodeError> {
    let malformed = || DecodeError::Malformed(lossy(line));
    let invalid = || DecodeError::InvalidField(lossy(line));

    let id_len = if extended { 8 } else { 3 };
    if rest.len() < id_len + 1 {
        return Err(malformed());
    }
    let (id_digits, rest) = rest.split_at(id_len);
    let id = parse_hex(id_digits).ok_or_else(invalid)?;
    let max_id = if extended {
        MAX_EXTENDED_ID
    } else {
        u32::from(mks_protocol::MAX_STANDARD_ID)
    };
    if id > max_id {
        return Err(invalid());
    }

    let (&dlc_char, rest) = rest.split_first().ok_or_else(malformed)?;
    let dlc = hex_digit(dlc_char).ok_or_else(invalid)?;
    if dlc > 8 {
        return Err(invalid());
    }

    let data_chars = if remote { 0 } else { 2 * usize::from(dlc) };
    let (data_digits, ts_digits) = match rest.len() {
        n if n == data_chars => (rest, &[][..]),
        n if n == data_chars + 4 => rest.split_at(data_chars),
        _ => return Err(malformed()),
    };

    let mut data = [0u8; 8];
    for (byte, pair) in data.iter_mut().zip(data_digits.as_chunks::<2>().0) {
        // Two hex digits always fit into a u8.
        *byte = parse_hex(pair.as_slice()).ok_or_else(invalid)? as u8;
    }
    let timestamp = if ts_digits.is_empty() {
        None
    } else {
        // Four hex digits always fit into a u16.
        Some(parse_hex(ts_digits).ok_or_else(invalid)? as u16)
    };

    Ok(Message::Frame(SlcanFrame {
        id,
        extended,
        remote,
        dlc,
        data,
        timestamp,
    }))
}

/// Splits a byte stream from the adapter into messages.
///
/// Bytes may arrive in arbitrary chunks; incomplete lines are buffered until their `\r`
/// terminator arrives. A BEL byte is reported immediately (it is not `\r`-terminated). `\n` and
/// NUL bytes are ignored. Lines longer than [`MAX_LINE_LEN`] are discarded and reported as
/// [`DecodeError::TooLong`].
#[derive(Debug, Default, Clone)]
pub struct LineDecoder {
    buf: Vec<u8>,
    overflow: bool,
}

impl LineDecoder {
    /// Creates an empty decoder.
    pub fn new() -> Self {
        Self::default()
    }

    /// Feeds received bytes, returning every message completed by them (in order).
    pub fn push(&mut self, bytes: &[u8]) -> Vec<Result<Message, DecodeError>> {
        let mut out = Vec::new();
        for &b in bytes {
            match b {
                CR => {
                    if self.overflow {
                        out.push(Err(DecodeError::TooLong));
                    } else {
                        out.push(decode_line(&self.buf));
                    }
                    self.buf.clear();
                    self.overflow = false;
                }
                BEL => out.push(Ok(Message::Error)),
                b'\n' | 0 => {}
                _ if self.overflow => {}
                _ if self.buf.len() >= MAX_LINE_LEN => {
                    self.overflow = true;
                    self.buf.clear();
                }
                _ => self.buf.push(b),
            }
        }
        out
    }

    /// Discards any partially received line.
    pub fn reset(&mut self) {
        self.buf.clear();
        self.overflow = false;
    }

    /// `true` if a partial line is buffered.
    pub fn has_partial(&self) -> bool {
        !self.buf.is_empty() || self.overflow
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(id: u16, data: &[u8]) -> Frame {
        Frame::new(id, data).expect("valid frame")
    }

    fn decoded_frame(line: &[u8]) -> SlcanFrame {
        match decode_line(line) {
            Ok(Message::Frame(f)) => f,
            other => panic!("expected frame, got {other:?}"),
        }
    }

    #[test]
    fn bitrate_codes_match_lawicel_table() {
        let expected = [
            (Bitrate::K10, b"S0\r"),
            (Bitrate::K20, b"S1\r"),
            (Bitrate::K50, b"S2\r"),
            (Bitrate::K100, b"S3\r"),
            (Bitrate::K125, b"S4\r"),
            (Bitrate::K250, b"S5\r"),
            (Bitrate::K500, b"S6\r"),
            (Bitrate::K800, b"S7\r"),
            (Bitrate::M1, b"S8\r"),
        ];
        for (bitrate, cmd) in expected {
            assert_eq!(&bitrate_command(bitrate), cmd, "{bitrate}");
            assert_eq!(bitrate_from_code(bitrate_code(bitrate)), Some(bitrate));
        }
        assert_eq!(bitrate_from_code(9), None);
        assert_eq!(bitrate_from_code(255), None);
    }

    #[test]
    fn open_close_status_commands() {
        assert_eq!(OPEN, b"O\r");
        assert_eq!(CLOSE, b"C\r");
        assert_eq!(READ_STATUS, b"F\r");
    }

    #[test]
    fn encodes_standard_frames() {
        assert_eq!(
            encode_frame(&frame(0x001, &[0xF3, 0x01, 0xF5])),
            b"t0013F301F5\r"
        );
        assert_eq!(encode_frame(&frame(0x7FF, &[])), b"t7FF0\r");
        assert_eq!(
            encode_frame(&frame(0x123, &[0, 1, 2, 3, 0xAB, 0xCD, 0xEF, 0xFF])),
            b"t123800010203ABCDEFFF\r"
        );
    }

    #[test]
    fn encodes_remote_frames() {
        assert_eq!(encode_remote_frame(0x001, 3), Some(b"r0013\r".to_vec()));
        assert_eq!(encode_remote_frame(0x800, 0), None);
        assert_eq!(encode_remote_frame(1, 9), None);
    }

    #[test]
    fn decode_roundtrips_encoded_frames() {
        for f in [
            frame(0, &[]),
            frame(1, &[0xF3, 0x01, 0xF5]),
            frame(0x7FF, &[0xFF; 8]),
        ] {
            let line = encode_frame(&f);
            let decoded = decoded_frame(&line[..line.len() - 1]);
            assert_eq!(decoded.to_frame(), Some(f));
        }
    }

    #[test]
    fn decodes_standard_frame_with_lowercase_hex_and_timestamp() {
        let f = decoded_frame(b"t0012abcdEA60");
        assert_eq!(f.id, 1);
        assert!(!f.extended && !f.remote);
        assert_eq!(f.data(), &[0xAB, 0xCD]);
        assert_eq!(f.timestamp, Some(0xEA60));
        assert_eq!(f.to_frame(), Some(frame(1, &[0xAB, 0xCD])));
    }

    #[test]
    fn decodes_extended_and_remote_frames() {
        let ext = decoded_frame(b"T1FFFFFFF21122");
        assert_eq!(ext.id, 0x1FFF_FFFF);
        assert!(ext.extended);
        assert_eq!(ext.data(), &[0x11, 0x22]);
        assert_eq!(ext.to_frame(), None);

        let rtr = decoded_frame(b"r1238");
        assert!(rtr.remote && !rtr.extended);
        assert_eq!(rtr.dlc, 8);
        assert!(rtr.data().is_empty());
        assert_eq!(rtr.to_frame(), None);

        let ext_rtr = decoded_frame(b"R000000010");
        assert!(ext_rtr.remote && ext_rtr.extended);
        assert_eq!(ext_rtr.id, 1);
    }

    #[test]
    fn decodes_acks_status_and_info() {
        assert_eq!(decode_line(b""), Ok(Message::Ack));
        assert_eq!(decode_line(b"z"), Ok(Message::Ack));
        assert_eq!(decode_line(b"Z"), Ok(Message::Ack));
        assert_eq!(decode_line(b"F00"), Ok(Message::Status(StatusFlags(0))));
        assert_eq!(decode_line(b"FA4"), Ok(Message::Status(StatusFlags(0xA4))));
        assert_eq!(decode_line(b"V1013"), Ok(Message::Info("V1013".into())));
    }

    #[test]
    fn status_flags_bits_and_display() {
        let ok = StatusFlags(0);
        assert!(!ok.has_error());
        assert_eq!(ok.to_string(), "ok");

        let f = StatusFlags(0xA4);
        assert!(f.bus_error() && f.error_passive() && f.error_warning());
        assert!(!f.rx_fifo_full() && !f.tx_fifo_full() && !f.data_overrun());
        assert!(!f.arbitration_lost());
        assert!(f.has_error());
        assert_eq!(f.to_string(), "error warning, error passive, bus error");

        let fifo = StatusFlags(0x43);
        assert!(fifo.rx_fifo_full() && fifo.tx_fifo_full() && fifo.arbitration_lost());
        assert!(!fifo.has_error());
        assert!(StatusFlags(0x08).data_overrun());
    }

    #[test]
    fn rejects_malformed_lines() {
        let bad: &[&[u8]] = &[
            b"t",
            b"t00",
            b"t001",
            b"t0012AB",    // too short for DLC 2
            b"t0012ABCDE", // odd length
            b"t0019",      // DLC 9
            b"t00G0",      // bad hex in ID
            b"t8000",      // standard ID out of range
            b"T200000000", // extended ID out of range
            b"t0011ZZ",    // bad hex in data
            b"t0010ZZZZ",  // bad timestamp
            b"r0011AB",    // remote with data
            b"F1",         // short status
            b"FXX",        // bad status hex
            b"x",          // unknown
            b"z1",         // ack with garbage
            b"\xFF\xFE",   // binary garbage
            b"t+01",       // sign characters are not hex
        ];
        for line in bad {
            assert!(decode_line(line).is_err(), "{:?} should fail", lossy(line));
        }
    }

    #[test]
    fn line_decoder_handles_partial_reads() {
        let mut d = LineDecoder::new();
        assert!(d.push(b"t00").is_empty());
        assert!(d.has_partial());
        assert!(d.push(b"13F3").is_empty());
        let out = d.push(b"01F5\rt0020\r");
        assert!(!d.has_partial());
        assert_eq!(out.len(), 2);
        match &out[0] {
            Ok(Message::Frame(f)) => assert_eq!(f.to_frame(), Some(frame(1, &[0xF3, 0x01, 0xF5]))),
            other => panic!("unexpected {other:?}"),
        }
        match &out[1] {
            Ok(Message::Frame(f)) => assert_eq!(f.to_frame(), Some(frame(2, &[]))),
            other => panic!("unexpected {other:?}"),
        }
    }

    #[test]
    fn line_decoder_byte_by_byte() {
        let mut d = LineDecoder::new();
        let mut all = Vec::new();
        for b in b"\r\x07t0011AA\r\nF00\r" {
            all.extend(d.push(&[*b]));
        }
        assert_eq!(all.len(), 4);
        assert_eq!(all[0], Ok(Message::Ack));
        assert_eq!(all[1], Ok(Message::Error));
        assert!(matches!(all[2], Ok(Message::Frame(_))));
        assert_eq!(all[3], Ok(Message::Status(StatusFlags(0))));
    }

    #[test]
    fn line_decoder_reports_bel_inside_partial_line() {
        let mut d = LineDecoder::new();
        let out = d.push(b"t001\x071AA\r");
        assert_eq!(out.len(), 2);
        assert_eq!(out[0], Ok(Message::Error));
        assert!(matches!(out[1], Ok(Message::Frame(_))));
    }

    #[test]
    fn line_decoder_discards_overlong_lines_and_recovers() {
        let mut d = LineDecoder::new();
        let garbage = vec![b'A'; MAX_LINE_LEN * 3];
        assert!(d.push(&garbage).is_empty());
        assert!(d.has_partial());
        let out = d.push(b"\rt0010\r");
        assert_eq!(out.len(), 2);
        assert_eq!(out[0], Err(DecodeError::TooLong));
        assert!(matches!(out[1], Ok(Message::Frame(_))));
    }

    #[test]
    fn line_decoder_reset_discards_partial() {
        let mut d = LineDecoder::new();
        d.push(b"t00");
        d.reset();
        assert!(!d.has_partial());
        assert_eq!(d.push(b"\r"), vec![Ok(Message::Ack)]);
    }

    #[test]
    fn never_panics_on_pseudo_random_garbage() {
        // Simple xorshift generator: deterministic, no extra dependencies.
        let mut state = 0x2545_F491_4F6C_DD1Du64;
        let mut d = LineDecoder::new();
        let alphabet = b"tTrRFzZVN0123456789abcdefABCDEFxyz\r\x07\n\0\xFF";
        for _ in 0..20_000 {
            let mut chunk = Vec::new();
            for _ in 0..(state % 40) {
                state ^= state << 13;
                state ^= state >> 7;
                state ^= state << 17;
                chunk.push(alphabet[(state % alphabet.len() as u64) as usize]);
            }
            for msg in d.push(&chunk) {
                if let Ok(Message::Frame(f)) = msg {
                    assert!(f.dlc <= 8);
                    let _ = f.to_frame();
                }
            }
        }
    }
}
