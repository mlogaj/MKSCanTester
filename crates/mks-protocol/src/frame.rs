use std::fmt;

use crate::types::ChecksumMode;

/// Maximum number of data bytes in a classic CAN frame.
pub const MAX_DATA_LEN: usize = 8;

/// Highest valid 11-bit (CAN 2.0A) identifier.
pub const MAX_STANDARD_ID: u16 = 0x7FF;

/// Errors when constructing a [`Frame`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
pub enum FrameError {
    /// The identifier does not fit into 11 bits.
    #[error("CAN ID {0:#x} exceeds the standard 11-bit range (max {MAX_STANDARD_ID:#x})")]
    InvalidId(u16),
    /// More than [`MAX_DATA_LEN`] data bytes were supplied.
    #[error("frame data length {0} exceeds {MAX_DATA_LEN} bytes")]
    TooLong(usize),
}

/// A classic CAN 2.0A data frame (standard 11-bit identifier, up to 8 data bytes).
///
/// This is the frame type exchanged between all crates of the workspace.
#[derive(Clone, Copy, PartialEq, Eq, Hash)]
pub struct Frame {
    id: u16,
    len: u8,
    data: [u8; MAX_DATA_LEN],
}

impl Frame {
    /// Creates a frame with the given raw data bytes (no CRC is added).
    pub fn new(id: u16, data: &[u8]) -> Result<Self, FrameError> {
        if id > MAX_STANDARD_ID {
            return Err(FrameError::InvalidId(id));
        }
        if data.len() > MAX_DATA_LEN {
            return Err(FrameError::TooLong(data.len()));
        }
        let mut buf = [0u8; MAX_DATA_LEN];
        buf[..data.len()].copy_from_slice(data);
        Ok(Self {
            id,
            // Length is at most 8, checked above.
            len: data.len() as u8,
            data: buf,
        })
    }

    /// Creates an MKS frame: `payload` (command code + parameters) followed by the MKS CRC.
    ///
    /// `payload` may therefore contain at most 7 bytes.
    pub fn with_crc(id: u16, payload: &[u8]) -> Result<Self, FrameError> {
        if payload.len() >= MAX_DATA_LEN {
            return Err(FrameError::TooLong(payload.len() + 1));
        }
        let mut buf = [0u8; MAX_DATA_LEN];
        buf[..payload.len()].copy_from_slice(payload);
        buf[payload.len()] = crc(id, payload);
        Self::new(id, &buf[..=payload.len()])
    }

    /// The 11-bit CAN identifier.
    pub fn id(&self) -> u16 {
        self.id
    }

    /// The data bytes (length 0..=8).
    pub fn data(&self) -> &[u8] {
        &self.data[..usize::from(self.len)]
    }

    /// Data length code.
    pub fn len(&self) -> usize {
        usize::from(self.len)
    }

    /// `true` if the frame carries no data bytes.
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// `true` if the last byte is a valid MKS CRC over the ID and the preceding bytes.
    pub fn has_valid_crc(&self) -> bool {
        match self.data().split_last() {
            Some((&last, payload)) => crc(self.id, payload) == last,
            None => false,
        }
    }

    /// Payload without the trailing CRC byte (empty if the frame has no data).
    pub fn payload(&self) -> &[u8] {
        self.data().split_last().map_or(&[], |(_, p)| p)
    }

    /// Like [`Frame::with_crc`], but with a selectable checksum method (`4CH`).
    pub fn with_checksum(id: u16, payload: &[u8], mode: ChecksumMode) -> Result<Self, FrameError> {
        if payload.len() >= MAX_DATA_LEN {
            return Err(FrameError::TooLong(payload.len() + 1));
        }
        let mut buf = [0u8; MAX_DATA_LEN];
        buf[..payload.len()].copy_from_slice(payload);
        buf[payload.len()] = checksum(id, payload, mode);
        Self::new(id, &buf[..=payload.len()])
    }

    /// `true` if the last byte is a valid checksum for the given method.
    pub fn has_valid_checksum(&self, mode: ChecksumMode) -> bool {
        match self.data().split_last() {
            Some((&last, payload)) => checksum(self.id, payload, mode) == last,
            None => false,
        }
    }

    /// The trailing CRC byte, if the frame has any data.
    pub fn crc_byte(&self) -> Option<u8> {
        self.data().last().copied()
    }
}

impl fmt::Debug for Frame {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "Frame({self})")
    }
}

impl fmt::Display for Frame {
    /// Formats as `ID#BYTES`, e.g. `001#F3011A` (candump style).
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{:03X}#", self.id)?;
        for b in self.data() {
            write!(f, "{b:02X}")?;
        }
        Ok(())
    }
}

/// MKS checksum: `(id + sum(bytes)) & 0xFF`.
pub fn crc(id: u16, bytes: &[u8]) -> u8 {
    let sum = bytes
        .iter()
        .fold(u32::from(id), |acc, &b| acc.wrapping_add(u32::from(b)));
    (sum & 0xFF) as u8
}

/// Checksum byte for the given method: [`crc`] for [`ChecksumMode::Checksum8`],
/// the constant `0x6B` for [`ChecksumMode::Fixed6B`].
pub fn checksum(id: u16, bytes: &[u8], mode: ChecksumMode) -> u8 {
    match mode {
        ChecksumMode::Checksum8 => crc(id, bytes),
        ChecksumMode::Fixed6B => FIXED_CHECKSUM,
    }
}

/// The constant checksum byte used with [`ChecksumMode::Fixed6B`].
pub const FIXED_CHECKSUM: u8 = 0x6B;

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crc_enable_example() {
        // Enable motor on ID 1: 01 F3 01 -> CRC = 0x01 + 0xF3 + 0x01 = 0xF5
        assert_eq!(crc(1, &[0xF3, 0x01]), 0xF5);
    }

    #[test]
    fn crc_wraps_and_includes_high_id_bits() {
        assert_eq!(
            crc(0x7FF, &[0xFF, 0xFF]),
            ((0x7FF + 0xFF + 0xFF) & 0xFF) as u8
        );
    }

    #[test]
    fn with_crc_appends_checksum() {
        let f = Frame::with_crc(1, &[0xF3, 0x01]).expect("valid frame");
        assert_eq!(f.data(), &[0xF3, 0x01, 0xF5]);
        assert!(f.has_valid_crc());
        assert_eq!(f.payload(), &[0xF3, 0x01]);
        assert_eq!(f.to_string(), "001#F301F5");
    }

    #[test]
    fn rejects_invalid_frames() {
        assert_eq!(Frame::new(0x800, &[]), Err(FrameError::InvalidId(0x800)));
        assert_eq!(Frame::new(1, &[0; 9]), Err(FrameError::TooLong(9)));
        assert_eq!(Frame::with_crc(1, &[0; 8]), Err(FrameError::TooLong(9)));
    }

    #[test]
    fn crc_examples_from_manual() {
        // Manual 1.11.1: "01 83 0C 80 CRC" -> CRC = 0x10.
        assert_eq!(crc(1, &[0x83, 0x0C, 0x80]), 0x10);
        // Manual Part 4: read encoder "01 30 CRC" -> CRC = 0x31.
        assert_eq!(crc(1, &[0x30]), 0x31);
        // Manual 5.2.15: group ID 0x51, "51 FD 01 2C 64 00 0C 80 6B".
        assert_eq!(crc(0x51, &[0xFD, 0x01, 0x2C, 0x64, 0x00, 0x0C, 0x80]), 0x6B);
    }

    #[test]
    fn fixed_checksum_mode() {
        let f = Frame::with_checksum(5, &[0x30], ChecksumMode::Fixed6B).expect("valid frame");
        assert_eq!(f.data(), &[0x30, 0x6B]);
        assert!(f.has_valid_checksum(ChecksumMode::Fixed6B));
        assert!(!f.has_valid_checksum(ChecksumMode::Checksum8));
        assert_eq!(f.crc_byte(), Some(0x6B));
    }

    #[test]
    fn empty_frame_has_no_valid_crc() {
        let f = Frame::new(1, &[]).expect("valid frame");
        assert!(f.is_empty());
        assert!(!f.has_valid_crc());
        assert!(f.payload().is_empty());
    }
}
