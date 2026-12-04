//! Log filters and the incrementally maintained list of visible frames.

use std::collections::VecDeque;

use mks_protocol::code;

use super::buffer::{Dir, FrameLog, LogEntry};
use super::hex::format_id;

/// Which directions are shown.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum DirFilter {
    /// TX and RX.
    #[default]
    All,
    /// Only frames sent by the application.
    Tx,
    /// Only received frames.
    Rx,
}

impl DirFilter {
    /// All options in display order.
    pub const ALL: [DirFilter; 3] = [DirFilter::All, DirFilter::Tx, DirFilter::Rx];

    /// Label shown in the selector.
    pub fn label(self) -> &'static str {
        match self {
            DirFilter::All => "TX + RX",
            DirFilter::Tx => "TX only",
            DirFilter::Rx => "RX only",
        }
    }

    fn accepts(self, dir: Dir) -> bool {
        match self {
            DirFilter::All => true,
            DirFilter::Tx => dir == Dir::Tx,
            DirFilter::Rx => dir == Dir::Rx,
        }
    }
}

/// `true` for read-only query commands (and their answers) that periodic status polling
/// sends; hidden by [`LogFilter::hide_polling`].
pub fn is_poll_code(c: u8) -> bool {
    matches!(
        c,
        code::READ_PARAM
            | code::READ_ENCODER_CARRY
            | code::READ_ENCODER_ADDITION
            | code::READ_SPEED
            | code::READ_PULSES
            | code::READ_IO
            | code::READ_ENCODER_RAW
            | code::READ_VOLTAGE_CURRENT
            | code::READ_ANGLE_ERROR
            | code::READ_ENABLE
            | code::READ_HOME_STATUS
            | code::READ_STALL
            | code::READ_VERSION
            | code::READ_MOTOR_STATUS
    )
}

/// Known command codes with their names, ordered by code (for the command selector).
pub fn known_codes() -> impl Iterator<Item = (u8, &'static str)> {
    (0..=u8::MAX).filter_map(|c| code::name(c).map(|n| (c, n)))
}

/// What the table shows. The default shows everything.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct LogFilter {
    /// Direction filter.
    pub direction: DirFilter,
    /// Only this CAN ID.
    pub id: Option<u16>,
    /// Only this command code (`data[0]`).
    pub code: Option<u8>,
    /// Case-insensitive text contained in the ID (`0x001`), data hex or description.
    pub text: String,
    /// Hide read-only queries and their answers (status polling).
    pub hide_polling: bool,
}

impl LogFilter {
    /// `true` if any criterion is set.
    pub fn is_active(&self) -> bool {
        *self != LogFilter::default()
    }

    /// `true` if `entry` passes the filter.
    pub fn matches(&self, entry: &LogEntry) -> bool {
        if !self.direction.accepts(entry.dir) {
            return false;
        }
        if self.id.is_some_and(|id| id != entry.frame.id()) {
            return false;
        }
        let code = entry.code();
        if self.code.is_some() && self.code != code {
            return false;
        }
        if self.hide_polling && code.is_some_and(is_poll_code) {
            return false;
        }
        let needle = self.text.trim();
        if !needle.is_empty() {
            return contains_ignore_ascii_case(&entry.description, needle)
                || contains_ignore_ascii_case(&entry.data_hex, needle)
                || contains_ignore_ascii_case(&format_id(entry.frame.id()), needle);
        }
        true
    }
}

/// ASCII case-insensitive substring search without allocating.
fn contains_ignore_ascii_case(haystack: &str, needle: &str) -> bool {
    let (h, n) = (haystack.as_bytes(), needle.as_bytes());
    n.is_empty() || h.windows(n.len()).any(|w| w.eq_ignore_ascii_case(n))
}

/// Sequence numbers of the frames that pass the filter, maintained incrementally:
/// new frames are appended, evicted ones dropped, and the list is rebuilt only when the
/// filter changes or the log is cleared.
///
/// While paused, frames logged after the pause are not added (they stay in the log and
/// appear on resume).
#[derive(Debug, Default)]
pub struct LogView {
    seqs: VecDeque<u64>,
    filter: LogFilter,
    /// Frames with a lower sequence number have been examined.
    examined_to: u64,
    generation: u64,
}

impl LogView {
    /// Brings the view up to date with `log` and `filter`. `limit`: only frames with a
    /// lower sequence number are considered (the pause point), `None` for all.
    pub fn update(&mut self, log: &FrameLog, filter: &LogFilter, limit: Option<u64>) {
        if *filter != self.filter || log.generation() != self.generation {
            self.filter = filter.clone();
            self.generation = log.generation();
            self.seqs.clear();
            self.examined_to = 0;
        }
        let first = log.first_seq();
        while self.seqs.front().is_some_and(|&s| s < first) {
            self.seqs.pop_front();
        }
        let limit = limit.unwrap_or(u64::MAX).min(log.next_seq());
        if self.examined_to >= limit {
            return;
        }
        self.seqs.extend(
            log.iter_from(self.examined_to)
                .take_while(|e| e.seq < limit)
                .filter(|e| self.filter.matches(e))
                .map(|e| e.seq),
        );
        self.examined_to = limit;
    }

    /// Number of visible frames.
    pub fn len(&self) -> usize {
        self.seqs.len()
    }

    /// `true` if no frame is visible.
    pub fn is_empty(&self) -> bool {
        self.seqs.is_empty()
    }

    /// Sequence number of the `row`-th visible frame.
    pub fn seq(&self, row: usize) -> Option<u64> {
        self.seqs.get(row).copied()
    }

    /// The visible frames, oldest first.
    pub fn entries<'a>(&'a self, log: &'a FrameLog) -> impl Iterator<Item = &'a LogEntry> {
        self.seqs.iter().filter_map(|&s| log.get_by_seq(s))
    }
}

#[cfg(test)]
mod tests {
    use mks_protocol::Frame;

    use super::*;

    fn entry(dir: Dir, id: u16, payload: &[u8]) -> LogEntry {
        LogEntry::new(0, 0.0, dir, Frame::with_crc(id, payload).expect("frame"))
    }

    #[test]
    fn default_filter_matches_everything() {
        let f = LogFilter::default();
        assert!(!f.is_active());
        assert!(f.matches(&entry(Dir::Tx, 1, &[0xF3, 0x01])));
        assert!(f.matches(&LogEntry::new(
            0,
            0.0,
            Dir::Rx,
            Frame::new(5, &[]).expect("frame")
        )));
    }

    #[test]
    fn filters_by_direction_id_and_code() {
        let tx = entry(Dir::Tx, 1, &[0xF3, 0x01]);
        let rx = entry(Dir::Rx, 2, &[0x32, 0x00, 0x10]);

        let f = LogFilter {
            direction: DirFilter::Rx,
            ..LogFilter::default()
        };
        assert!(f.is_active());
        assert!(!f.matches(&tx) && f.matches(&rx));

        let f = LogFilter {
            id: Some(1),
            ..LogFilter::default()
        };
        assert!(f.matches(&tx) && !f.matches(&rx));

        let f = LogFilter {
            code: Some(code::READ_SPEED),
            ..LogFilter::default()
        };
        assert!(!f.matches(&tx) && f.matches(&rx));

        let f = LogFilter {
            hide_polling: true,
            ..LogFilter::default()
        };
        assert!(f.matches(&tx) && !f.matches(&rx));
    }

    #[test]
    fn text_search_is_case_insensitive() {
        let e = entry(Dir::Tx, 0x12, &[0xF3, 0x01]);
        for text in ["ENABLE", "motor", "f3 01", "0x012", " enable "] {
            let f = LogFilter {
                text: text.into(),
                ..LogFilter::default()
            };
            assert!(f.matches(&e), "{text}");
        }
        let f = LogFilter {
            text: "speed".into(),
            ..LogFilter::default()
        };
        assert!(!f.matches(&e));
    }

    #[test]
    fn poll_codes() {
        assert!(is_poll_code(code::READ_MOTOR_STATUS));
        assert!(is_poll_code(code::READ_SPEED));
        assert!(!is_poll_code(code::ENABLE));
        assert!(!is_poll_code(code::MOVE_RELATIVE_PULSES));
        let codes: Vec<_> = known_codes().map(|(c, _)| c).collect();
        assert!(codes.contains(&code::ENABLE) && codes.contains(&code::READ_PARAM));
        assert!(codes.windows(2).all(|w| w[0] < w[1]));
    }

    fn log_with(n: u8, capacity: usize) -> FrameLog {
        let mut log = FrameLog::with_capacity(capacity);
        for i in 0..n {
            let dir = if i % 2 == 0 { Dir::Tx } else { Dir::Rx };
            log.push(dir, 0.0, Frame::with_crc(1, &[0xF3, i]).expect("frame"));
        }
        log
    }

    #[test]
    fn view_follows_log_incrementally() {
        let mut log = log_with(4, 100);
        let tx_only = LogFilter {
            direction: DirFilter::Tx,
            ..LogFilter::default()
        };
        let mut view = LogView::default();
        view.update(&log, &tx_only, None);
        assert_eq!(view.len(), 2);
        assert_eq!((view.seq(0), view.seq(1)), (Some(0), Some(2)));

        log.push(Dir::Tx, 0.0, Frame::with_crc(1, &[0xF3]).expect("frame"));
        log.push(Dir::Rx, 0.0, Frame::with_crc(1, &[0xF3]).expect("frame"));
        view.update(&log, &tx_only, None);
        assert_eq!(view.len(), 3);
        assert_eq!(view.seq(2), Some(4));
        assert_eq!(view.entries(&log).count(), 3);

        // Changing the filter rebuilds.
        view.update(&log, &LogFilter::default(), None);
        assert_eq!(view.len(), 6);

        // Clearing the log empties the view.
        log.clear();
        view.update(&log, &LogFilter::default(), None);
        assert!(view.is_empty());
    }

    #[test]
    fn view_drops_evicted_frames() {
        let mut log = log_with(5, 5);
        let mut view = LogView::default();
        view.update(&log, &LogFilter::default(), None);
        assert_eq!(view.len(), 5);
        log.push(Dir::Tx, 0.0, Frame::with_crc(1, &[0xF3]).expect("frame"));
        log.push(Dir::Tx, 0.0, Frame::with_crc(1, &[0xF3]).expect("frame"));
        view.update(&log, &LogFilter::default(), None);
        assert_eq!(view.len(), 5);
        assert_eq!(view.seq(0), Some(2));
        assert_eq!(view.seq(4), Some(6));
    }

    #[test]
    fn paused_view_stops_at_limit() {
        let mut log = log_with(3, 100);
        let mut view = LogView::default();
        let pause_at = log.next_seq();
        view.update(&log, &LogFilter::default(), Some(pause_at));
        log.push(Dir::Tx, 0.0, Frame::with_crc(1, &[0xF3]).expect("frame"));
        view.update(&log, &LogFilter::default(), Some(pause_at));
        assert_eq!(view.len(), 3);
        // Resume: the frame logged while paused appears.
        view.update(&log, &LogFilter::default(), None);
        assert_eq!(view.len(), 4);
    }
}
