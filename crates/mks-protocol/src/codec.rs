//! Crate-private big-endian byte writer/reader used by the command and response codecs.

use crate::error::DecodeError;
use crate::frame::{Frame, MAX_DATA_LEN, checksum};
use crate::types::ChecksumMode;

/// Maximum payload (code + parameters) length; the last byte of a frame is the CRC.
pub(crate) const MAX_PAYLOAD: usize = MAX_DATA_LEN - 1;

/// Fixed-capacity payload builder. Writes beyond capacity are dropped (never panics);
/// the command layouts never exceed [`MAX_PAYLOAD`] bytes.
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct Writer {
    buf: [u8; MAX_PAYLOAD],
    len: usize,
}

impl Writer {
    pub(crate) fn new(code: u8) -> Self {
        let mut w = Writer::default();
        w.u8(code);
        w
    }

    pub(crate) fn u8(&mut self, b: u8) -> &mut Self {
        if let Some(slot) = self.buf.get_mut(self.len) {
            *slot = b;
            self.len += 1;
        }
        self
    }

    pub(crate) fn bytes(&mut self, bytes: &[u8]) -> &mut Self {
        for &b in bytes {
            self.u8(b);
        }
        self
    }

    pub(crate) fn u16(&mut self, v: u16) -> &mut Self {
        self.bytes(&v.to_be_bytes())
    }

    /// Lower 24 bits of `v`, big-endian (also used for two's-complement int24).
    pub(crate) fn u24(&mut self, v: u32) -> &mut Self {
        let [_, a, b, c] = v.to_be_bytes();
        self.bytes(&[a, b, c])
    }

    pub(crate) fn i24(&mut self, v: i32) -> &mut Self {
        self.u24(v as u32)
    }

    pub(crate) fn u32(&mut self, v: u32) -> &mut Self {
        self.bytes(&v.to_be_bytes())
    }

    pub(crate) fn as_slice(&self) -> &[u8] {
        &self.buf[..self.len.min(MAX_PAYLOAD)]
    }
}

/// Verifies the checksum and splits a frame into `(code, parameters)`.
pub(crate) fn split_frame(frame: &Frame, mode: ChecksumMode) -> Result<(u8, &[u8]), DecodeError> {
    let (&found, payload) = frame.data().split_last().ok_or(DecodeError::TooShort)?;
    let expected = checksum(frame.id(), payload, mode);
    if expected != found {
        return Err(DecodeError::BadCrc { expected, found });
    }
    split_payload(payload)
}

/// Splits a payload (without CRC) into `(code, parameters)`.
pub(crate) fn split_payload(payload: &[u8]) -> Result<(u8, &[u8]), DecodeError> {
    payload
        .split_first()
        .map(|(&code, params)| (code, params))
        .ok_or(DecodeError::TooShort)
}

/// Sequential big-endian reader over the parameter bytes of one frame.
#[derive(Debug)]
pub(crate) struct Reader<'a> {
    code: u8,
    all: &'a [u8],
    rest: &'a [u8],
}

impl<'a> Reader<'a> {
    pub(crate) fn new(code: u8, params: &'a [u8]) -> Self {
        Reader {
            code,
            all: params,
            rest: params,
        }
    }

    fn bad_len(&self) -> DecodeError {
        DecodeError::BadLength {
            code: self.code,
            len: self.all.len(),
        }
    }

    fn take<const N: usize>(&mut self) -> Result<[u8; N], DecodeError> {
        if self.rest.len() < N {
            return Err(self.bad_len());
        }
        let (head, tail) = self.rest.split_at(N);
        self.rest = tail;
        let mut out = [0u8; N];
        out.copy_from_slice(head);
        Ok(out)
    }

    pub(crate) fn u8(&mut self) -> Result<u8, DecodeError> {
        self.take::<1>().map(|[b]| b)
    }

    pub(crate) fn u16(&mut self) -> Result<u16, DecodeError> {
        self.take::<2>().map(u16::from_be_bytes)
    }

    pub(crate) fn i16(&mut self) -> Result<i16, DecodeError> {
        self.take::<2>().map(i16::from_be_bytes)
    }

    pub(crate) fn u24(&mut self) -> Result<u32, DecodeError> {
        self.take::<3>()
            .map(|[a, b, c]| u32::from_be_bytes([0, a, b, c]))
    }

    /// Signed 24-bit two's complement, sign-extended.
    pub(crate) fn i24(&mut self) -> Result<i32, DecodeError> {
        // Shift up into the top 24 bits, then arithmetic shift back to sign-extend.
        self.take::<3>()
            .map(|[a, b, c]| i32::from_be_bytes([a, b, c, 0]) >> 8)
    }

    pub(crate) fn u32(&mut self) -> Result<u32, DecodeError> {
        self.take::<4>().map(u32::from_be_bytes)
    }

    pub(crate) fn i32(&mut self) -> Result<i32, DecodeError> {
        self.take::<4>().map(i32::from_be_bytes)
    }

    /// Signed 48-bit two's complement, sign-extended.
    pub(crate) fn i48(&mut self) -> Result<i64, DecodeError> {
        self.take::<6>()
            .map(|[a, b, c, d, e, f]| i64::from_be_bytes([a, b, c, d, e, f, 0, 0]) >> 16)
    }

    pub(crate) fn is_empty(&self) -> bool {
        self.rest.is_empty()
    }

    pub(crate) fn remaining(&self) -> usize {
        self.rest.len()
    }

    /// Fails with [`DecodeError::BadLength`] if unread bytes remain.
    pub(crate) fn finish(self) -> Result<(), DecodeError> {
        if self.rest.is_empty() {
            Ok(())
        } else {
            Err(self.bad_len())
        }
    }

    pub(crate) fn invalid(&self, field: &'static str, value: impl Into<i64>) -> DecodeError {
        DecodeError::InvalidValue {
            code: self.code,
            field,
            value: value.into(),
        }
    }

    pub(crate) fn bool(&mut self, field: &'static str) -> Result<bool, DecodeError> {
        match self.u8()? {
            0 => Ok(false),
            1 => Ok(true),
            other => Err(self.invalid(field, other)),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn signed_reads_sign_extend() {
        let bytes = [0xFF, 0xF3, 0x80];
        let mut r = Reader::new(0, &bytes);
        assert_eq!(r.i24(), Ok(-0x0C80));
        let bytes = [0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xF0];
        let mut r = Reader::new(0, &bytes);
        assert_eq!(r.i48(), Ok(-0x10));
        let bytes = [0x7F, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF];
        let mut r = Reader::new(0, &bytes);
        assert_eq!(r.i48(), Ok((1i64 << 47) - 1));
    }

    #[test]
    fn short_read_is_error() {
        let mut r = Reader::new(0x30, &[1, 2]);
        assert_eq!(r.u32(), Err(DecodeError::BadLength { code: 0x30, len: 2 }));
    }

    #[test]
    fn writer_never_overflows() {
        let mut w = Writer::new(1);
        w.u32(0).u32(0);
        assert_eq!(w.as_slice().len(), MAX_PAYLOAD);
    }
}
