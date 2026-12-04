//! Ring buffer of logged frames.

use std::collections::VecDeque;

use mks_protocol::{Frame, FrameDirection, describe};

use super::hex::format_hex;

/// Default number of frames kept.
pub const DEFAULT_CAPACITY: usize = 10_000;
/// Smallest capacity selectable in the UI.
pub const MIN_CAPACITY: usize = 100;
/// Largest capacity selectable in the UI.
pub const MAX_CAPACITY: usize = 1_000_000;

/// Direction of a logged frame as seen from the application.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Dir {
    /// Sent by the application (decoded as a request).
    Tx,
    /// Received from the bus (decoded as a response).
    Rx,
}

impl Dir {
    /// `TX` or `RX`.
    pub fn label(self) -> &'static str {
        match self {
            Dir::Tx => "TX",
            Dir::Rx => "RX",
        }
    }

    /// How the frame is decoded.
    pub fn protocol_direction(self) -> FrameDirection {
        match self {
            Dir::Tx => FrameDirection::Request,
            Dir::Rx => FrameDirection::Response,
        }
    }
}

/// One logged frame. Description and hex text are computed once when the frame is logged.
#[derive(Debug, Clone)]
pub struct LogEntry {
    /// Monotonic sequence number (never reused, also not after [`FrameLog::clear`]).
    pub seq: u64,
    /// Milliseconds since the session start.
    pub time_ms: f64,
    /// TX or RX.
    pub dir: Dir,
    /// The frame.
    pub frame: Frame,
    /// `true` if the last data byte is a valid MKS CRC.
    pub crc_ok: bool,
    /// Data bytes as hex, e.g. `F3 01 F5`.
    pub data_hex: String,
    /// Decoded meaning (TX as request, RX as response).
    pub description: String,
}

impl LogEntry {
    /// Builds an entry, decoding the frame.
    pub fn new(seq: u64, time_ms: f64, dir: Dir, frame: Frame) -> Self {
        Self {
            seq,
            time_ms,
            dir,
            crc_ok: frame.has_valid_crc(),
            data_hex: format_hex(frame.data()),
            description: describe(&frame, dir.protocol_direction()),
            frame,
        }
    }

    /// The command code (`data[0]`), if the frame has data.
    pub fn code(&self) -> Option<u8> {
        self.frame.data().first().copied()
    }
}

/// Bounded log of frames; the oldest frames are dropped when full.
#[derive(Debug)]
pub struct FrameLog {
    entries: VecDeque<LogEntry>,
    capacity: usize,
    next_seq: u64,
    /// Frames evicted because the buffer was full (since the last clear).
    dropped: u64,
    /// Incremented by [`FrameLog::clear`] so that views know to rebuild.
    generation: u64,
}

impl Default for FrameLog {
    fn default() -> Self {
        Self::with_capacity(DEFAULT_CAPACITY)
    }
}

impl FrameLog {
    /// Creates an empty log keeping at most `capacity` frames (at least one).
    pub fn with_capacity(capacity: usize) -> Self {
        let capacity = capacity.max(1);
        Self {
            entries: VecDeque::with_capacity(capacity.min(DEFAULT_CAPACITY)),
            capacity,
            next_seq: 0,
            dropped: 0,
            generation: 0,
        }
    }

    /// Logs a frame, evicting the oldest one if the log is full.
    pub fn push(&mut self, dir: Dir, time_ms: f64, frame: Frame) {
        if self.entries.len() >= self.capacity {
            self.entries.pop_front();
            self.dropped += 1;
        }
        self.entries
            .push_back(LogEntry::new(self.next_seq, time_ms, dir, frame));
        self.next_seq += 1;
    }

    /// Maximum number of frames kept.
    pub fn capacity(&self) -> usize {
        self.capacity
    }

    /// Changes the capacity, evicting the oldest frames if necessary.
    pub fn set_capacity(&mut self, capacity: usize) {
        self.capacity = capacity.max(1);
        while self.entries.len() > self.capacity {
            self.entries.pop_front();
            self.dropped += 1;
        }
    }

    /// Removes all frames.
    pub fn clear(&mut self) {
        self.entries.clear();
        self.dropped = 0;
        self.generation += 1;
    }

    /// Number of frames in the log.
    pub fn len(&self) -> usize {
        self.entries.len()
    }

    /// `true` if no frames are logged.
    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    /// Frames evicted because the log was full.
    pub fn dropped(&self) -> u64 {
        self.dropped
    }

    /// Changes whenever the log is cleared.
    pub fn generation(&self) -> u64 {
        self.generation
    }

    /// Sequence number the next frame will get.
    pub fn next_seq(&self) -> u64 {
        self.next_seq
    }

    /// Sequence number of the oldest frame (== [`Self::next_seq`] if empty).
    pub fn first_seq(&self) -> u64 {
        self.entries.front().map_or(self.next_seq, |e| e.seq)
    }

    /// The frame with sequence number `seq`, if it is still in the log.
    pub fn get_by_seq(&self, seq: u64) -> Option<&LogEntry> {
        let index = seq.checked_sub(self.first_seq())?;
        self.entries.get(usize::try_from(index).ok()?)
    }

    /// Frames with `seq >= from`, oldest first.
    pub fn iter_from(&self, from: u64) -> impl Iterator<Item = &LogEntry> {
        let skip = usize::try_from(from.saturating_sub(self.first_seq())).unwrap_or(usize::MAX);
        self.entries.iter().skip(skip)
    }

    /// All frames, oldest first.
    pub fn iter(&self) -> impl Iterator<Item = &LogEntry> {
        self.entries.iter()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(code: u8) -> Frame {
        Frame::with_crc(1, &[code]).expect("frame")
    }

    #[test]
    fn evicts_oldest_when_full() {
        let mut log = FrameLog::with_capacity(3);
        for i in 0..5u8 {
            log.push(Dir::Tx, f64::from(i), frame(i));
        }
        assert_eq!(log.len(), 3);
        assert_eq!(log.dropped(), 2);
        assert_eq!(log.first_seq(), 2);
        assert_eq!(log.next_seq(), 5);
        let codes: Vec<_> = log.iter().filter_map(LogEntry::code).collect();
        assert_eq!(codes, [2, 3, 4]);
    }

    #[test]
    fn lookup_by_sequence_number() {
        let mut log = FrameLog::with_capacity(2);
        for i in 0..4u8 {
            log.push(Dir::Rx, 0.0, frame(i));
        }
        assert!(log.get_by_seq(1).is_none());
        assert_eq!(log.get_by_seq(2).and_then(LogEntry::code), Some(2));
        assert_eq!(log.get_by_seq(3).and_then(LogEntry::code), Some(3));
        assert!(log.get_by_seq(4).is_none());
        let from: Vec<_> = log.iter_from(3).map(|e| e.seq).collect();
        assert_eq!(from, [3]);
        assert_eq!(log.iter_from(0).count(), 2);
        assert_eq!(log.iter_from(9).count(), 0);
    }

    #[test]
    fn shrinking_capacity_evicts() {
        let mut log = FrameLog::with_capacity(10);
        for i in 0..10u8 {
            log.push(Dir::Tx, 0.0, frame(i));
        }
        log.set_capacity(4);
        assert_eq!(log.len(), 4);
        assert_eq!(log.dropped(), 6);
        assert_eq!(log.first_seq(), 6);
        log.set_capacity(0);
        assert_eq!(log.capacity(), 1);
        assert_eq!(log.len(), 1);
    }

    #[test]
    fn clear_keeps_sequence_numbers_monotonic() {
        let mut log = FrameLog::default();
        assert_eq!(log.capacity(), DEFAULT_CAPACITY);
        log.push(Dir::Tx, 0.0, frame(1));
        let generation = log.generation();
        log.clear();
        assert!(log.is_empty());
        assert_ne!(log.generation(), generation);
        assert_eq!(log.first_seq(), 1);
        log.push(Dir::Tx, 0.0, frame(2));
        assert_eq!(log.iter().next().map(|e| e.seq), Some(1));
    }

    #[test]
    fn entries_are_decoded() {
        let mut log = FrameLog::default();
        log.push(
            Dir::Tx,
            1.5,
            Frame::with_crc(1, &[0xF3, 0x01]).expect("frame"),
        );
        log.push(
            Dir::Rx,
            2.0,
            Frame::with_crc(1, &[0x32, 0xFF, 0x88]).expect("frame"),
        );
        log.push(
            Dir::Tx,
            3.0,
            Frame::new(1, &[0x82, 0x05, 0x00]).expect("frame"),
        );
        let e: Vec<_> = log.iter().collect();
        assert_eq!(e[0].description, "enable motor");
        assert!(e[0].crc_ok);
        assert_eq!(e[0].data_hex, "F3 01 F5");
        assert_eq!(e[1].description, "read speed: -120 rpm");
        assert!(!e[2].crc_ok);
        assert!(e[2].description.contains("CRC mismatch"));
    }

    #[test]
    fn ten_thousand_frames() {
        let mut log = FrameLog::default();
        for i in 0..25_000u32 {
            log.push(Dir::Rx, f64::from(i), frame(0x32));
        }
        assert_eq!(log.len(), DEFAULT_CAPACITY);
        assert_eq!(log.dropped(), 15_000);
        assert_eq!(log.get_by_seq(24_999).map(|e| e.time_ms), Some(24_999.0));
    }
}
