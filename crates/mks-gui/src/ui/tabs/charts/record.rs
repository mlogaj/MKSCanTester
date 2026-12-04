//! Recording of position, speed and angle error to a CSV file.
//!
//! # File format
//!
//! RFC 4180 with CRLF line endings, one header line, then **one row per poll round**:
//!
//! ```text
//! time_s,position_counts,position_deg,speed_rpm,angle_error_deg
//! 0.012,16384,360.0000,120,0.0703
//! ```
//!
//! * `time_s` – arrival time of the round's first answer, seconds since recording start.
//! * `position_counts` – accumulated encoder value (0x4000 per revolution).
//! * `position_<unit>` – the same position in the unit chosen when recording started
//!   (`pulses` use the microstep known at that time).
//! * `speed_rpm` – speed, CCW positive.
//! * `angle_error_deg` – angle error in degrees.
//!
//! The poller requests position, speed and angle error in this order every round, and the
//! answers arrive in the same order. A row is complete when all three values are there;
//! a value arriving "out of order" (e.g. a position while the row already has a speed)
//! starts a new row. A field stays empty if its answer was missing in that round.
//!
//! [`CsvFormat::Regional`] writes `;` separators and decimal commas instead, which a
//! spreadsheet using a comma as decimal separator (e.g. German/Czech/Slovak Excel) opens
//! directly by double-click.
//!
//! The sample rate is the poll interval (Settings: 10–500 ms); 100 Hz needs 10 ms.

use std::io::{self, Write};
use std::path::PathBuf;
use std::time::{Duration, Instant};

use mks_protocol::{Microstep, units};

use crate::telemetry::{History, HistorySample, PositionUnit, Signal};

/// How often buffered rows are flushed to the file.
const FLUSH_INTERVAL: Duration = Duration::from_secs(1);

/// Separator and decimal mark of the CSV file.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CsvFormat {
    /// `,` separator, `.` decimal point (RFC 4180).
    #[default]
    Standard,
    /// `;` separator, `,` decimal comma (spreadsheets with a regional decimal comma).
    Regional,
}

impl CsvFormat {
    /// All formats in selector order.
    pub const ALL: [CsvFormat; 2] = [CsvFormat::Standard, CsvFormat::Regional];

    /// Name shown in the selector.
    pub fn name(self) -> &'static str {
        match self {
            CsvFormat::Standard => "Standard (1.5,2.5)",
            CsvFormat::Regional => "Regional (1,5;2,5)",
        }
    }

    fn separator(self) -> char {
        match self {
            CsvFormat::Standard => ',',
            CsvFormat::Regional => ';',
        }
    }
}

/// One poll round: the values received for it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Row {
    /// Arrival time of the first value.
    pub at: Instant,
    /// Encoder counts.
    pub position: Option<i64>,
    /// Speed in rpm.
    pub speed_rpm: Option<i16>,
    /// Angle error in `39H` units.
    pub angle_error: Option<i32>,
}

impl Row {
    fn new(at: Instant) -> Self {
        Self {
            at,
            position: None,
            speed_rpm: None,
            angle_error: None,
        }
    }

    fn is_complete(&self) -> bool {
        self.position.is_some() && self.speed_rpm.is_some() && self.angle_error.is_some()
    }
}

/// Position of a signal in a poll round.
fn order(signal: &Signal) -> u8 {
    match signal {
        Signal::Position(_) => 0,
        Signal::SpeedRpm(_) => 1,
        Signal::AngleError(_) => 2,
    }
}

/// Groups history samples into [`Row`]s (see the module documentation).
#[derive(Debug, Default, Clone)]
pub struct RowBuilder {
    current: Option<(Row, u8)>,
}

impl RowBuilder {
    /// Adds a sample; returns the rows completed by it (zero, one or two).
    pub fn push(&mut self, sample: &HistorySample) -> impl Iterator<Item = Row> + use<> {
        let order = order(&sample.signal);
        let mut done = [None, None];
        if let Some((_, last)) = self.current
            && order <= last
        {
            done[0] = self.current.take().map(|(row, _)| row);
        }
        let (row, last) = self
            .current
            .get_or_insert_with(|| (Row::new(sample.at), order));
        *last = order;
        match sample.signal {
            Signal::Position(v) => row.position = Some(v),
            Signal::SpeedRpm(v) => row.speed_rpm = Some(v),
            Signal::AngleError(v) => row.angle_error = Some(v),
        }
        if row.is_complete() {
            done[1] = self.current.take().map(|(row, _)| row);
        }
        done.into_iter().flatten()
    }

    /// Returns the pending incomplete row, if any.
    pub fn finish(&mut self) -> Option<Row> {
        self.current.take().map(|(row, _)| row)
    }
}

/// The header line (without line ending).
pub fn header(unit: PositionUnit, format: CsvFormat) -> String {
    let sep = format.separator();
    format!(
        "time_s{sep}position_counts{sep}position_{}{sep}speed_rpm{sep}angle_error_deg",
        unit.label()
    )
}

/// One CSV record (without line ending); time relative to `origin`.
pub fn format_row(
    row: &Row,
    origin: Instant,
    unit: PositionUnit,
    microstep: Microstep,
    format: CsvFormat,
) -> String {
    let num = |s: String| match format {
        CsvFormat::Standard => s,
        CsvFormat::Regional => s.replace('.', ","),
    };
    let time = row.at.saturating_duration_since(origin).as_secs_f64();
    let counts = row.position.map(|c| c.to_string()).unwrap_or_default();
    let position = row
        .position
        .map(|c| {
            let v = unit.from_encoder(c, microstep);
            num(match unit {
                PositionUnit::Pulses | PositionUnit::Counts => format!("{v:.0}"),
                PositionUnit::Degrees => format!("{v:.4}"),
                PositionUnit::Revolutions => format!("{v:.6}"),
            })
        })
        .unwrap_or_default();
    let speed = row.speed_rpm.map(|v| v.to_string()).unwrap_or_default();
    let error = row
        .angle_error
        .map(|v| num(format!("{:.4}", units::angle_error_to_degrees(v))))
        .unwrap_or_default();
    let sep = format.separator();
    format!(
        "{}{sep}{counts}{sep}{position}{sep}{speed}{sep}{error}",
        num(format!("{time:.3}"))
    )
}

/// Writes rows to `W` as new history samples arrive.
#[derive(Debug)]
pub struct Recorder<W: Write> {
    out: W,
    origin: Instant,
    unit: PositionUnit,
    microstep: Microstep,
    format: CsvFormat,
    next_seq: u64,
    builder: RowBuilder,
    rows: u64,
    dropped: u64,
    last_flush: Instant,
}

impl<W: Write> Recorder<W> {
    /// Writes the header; only samples with `seq >= first_seq` are recorded.
    pub fn start(
        mut out: W,
        first_seq: u64,
        unit: PositionUnit,
        microstep: Microstep,
        format: CsvFormat,
        now: Instant,
    ) -> io::Result<Self> {
        write!(out, "{}\r\n", header(unit, format))?;
        out.flush()?;
        Ok(Self {
            out,
            origin: now,
            unit,
            microstep,
            format,
            next_seq: first_seq,
            builder: RowBuilder::default(),
            rows: 0,
            dropped: 0,
            last_flush: now,
        })
    }

    /// Writes the rows completed by the history samples not seen yet.
    pub fn ingest(&mut self, history: &History, now: Instant) -> io::Result<()> {
        let mut iter = history.since(self.next_seq).peekable();
        if let Some(first) = iter.peek()
            && first.seq > self.next_seq
        {
            self.dropped += first.seq - self.next_seq;
        }
        for sample in iter {
            for row in self.builder.push(sample) {
                self.write_row(&row)?;
            }
        }
        self.next_seq = self.next_seq.max(history.next_seq());
        if now.saturating_duration_since(self.last_flush) >= FLUSH_INTERVAL {
            self.out.flush()?;
            self.last_flush = now;
        }
        Ok(())
    }

    fn write_row(&mut self, row: &Row) -> io::Result<()> {
        let line = format_row(row, self.origin, self.unit, self.microstep, self.format);
        write!(self.out, "{line}\r\n")?;
        self.rows += 1;
        Ok(())
    }

    /// Writes the pending row, flushes and returns the writer and the number of rows.
    pub fn finish(mut self) -> io::Result<(W, u64)> {
        if let Some(row) = self.builder.finish() {
            self.write_row(&row)?;
        }
        self.out.flush()?;
        Ok((self.out, self.rows))
    }

    /// Rows written so far.
    pub fn rows(&self) -> u64 {
        self.rows
    }

    /// Samples lost because they left the history before they were recorded.
    pub fn dropped(&self) -> u64 {
        self.dropped
    }

    /// Time since the recording started.
    pub fn elapsed(&self, now: Instant) -> Duration {
        now.saturating_duration_since(self.origin)
    }

    /// Position unit of the file.
    pub fn unit(&self) -> PositionUnit {
        self.unit
    }
}

/// A recording to a file.
#[derive(Debug)]
pub struct FileRecording {
    /// The recorder.
    pub recorder: Recorder<io::BufWriter<std::fs::File>>,
    /// The file.
    pub path: PathBuf,
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample(seq: u64, at: Instant, signal: Signal) -> HistorySample {
        HistorySample { seq, at, signal }
    }

    #[test]
    fn rows_group_one_poll_round() {
        let t = Instant::now();
        let mut b = RowBuilder::default();
        assert_eq!(b.push(&sample(0, t, Signal::Position(5))).count(), 0);
        assert_eq!(b.push(&sample(1, t, Signal::SpeedRpm(7))).count(), 0);
        let rows: Vec<_> = b.push(&sample(2, t, Signal::AngleError(9))).collect();
        assert_eq!(
            rows,
            [Row {
                at: t,
                position: Some(5),
                speed_rpm: Some(7),
                angle_error: Some(9)
            }]
        );
        assert!(b.finish().is_none());
    }

    #[test]
    fn missing_answer_leaves_a_gap() {
        let t = Instant::now();
        let mut b = RowBuilder::default();
        // Round 1 lacks the angle error; round 2 starts with a position.
        b.push(&sample(0, t, Signal::Position(1))).for_each(drop);
        b.push(&sample(1, t, Signal::SpeedRpm(2))).for_each(drop);
        let rows: Vec<_> = b.push(&sample(2, t, Signal::Position(3))).collect();
        assert_eq!(rows.len(), 1);
        assert_eq!(rows[0].angle_error, None);
        assert_eq!(rows[0].position, Some(1));
        // Round 2 lacks the speed: the row is complete once round 3 starts.
        assert_eq!(b.push(&sample(3, t, Signal::AngleError(4))).count(), 0);
        let rows: Vec<_> = b.push(&sample(4, t, Signal::Position(5))).collect();
        assert_eq!(rows.len(), 1);
        assert_eq!(
            (rows[0].position, rows[0].speed_rpm, rows[0].angle_error),
            (Some(3), None, Some(4))
        );
        b.push(&sample(5, t, Signal::SpeedRpm(6))).for_each(drop);
        let last = b.finish().expect("pending row");
        assert_eq!((last.position, last.speed_rpm), (Some(5), Some(6)));
    }

    #[test]
    fn formats_rows() {
        let t0 = Instant::now();
        let row = Row {
            at: t0 + Duration::from_millis(1500),
            position: Some(0x4000),
            speed_rpm: Some(-120),
            angle_error: Some(51_200 / 4),
        };
        let ms = Microstep::DEFAULT;
        assert_eq!(
            header(PositionUnit::Degrees, CsvFormat::Standard),
            "time_s,position_counts,position_deg,speed_rpm,angle_error_deg"
        );
        assert_eq!(
            format_row(&row, t0, PositionUnit::Degrees, ms, CsvFormat::Standard),
            "1.500,16384,360.0000,-120,90.0000"
        );
        assert_eq!(
            format_row(&row, t0, PositionUnit::Pulses, ms, CsvFormat::Standard),
            "1.500,16384,3200,-120,90.0000"
        );
        assert_eq!(
            format_row(&row, t0, PositionUnit::Revolutions, ms, CsvFormat::Regional),
            "1,500;16384;1,000000;-120;90,0000"
        );
        let empty = Row {
            speed_rpm: None,
            angle_error: None,
            ..row
        };
        assert_eq!(
            format_row(&empty, t0, PositionUnit::Counts, ms, CsvFormat::Standard),
            "1.500,16384,16384,,"
        );
        assert_eq!(
            header(PositionUnit::Counts, CsvFormat::Regional),
            "time_s;position_counts;position_counts;speed_rpm;angle_error_deg"
        );
    }

    #[test]
    fn recorder_writes_new_samples_only() {
        let t0 = Instant::now();
        let mut h = History::default();
        h.push(t0, Signal::Position(-1)); // before the recording started
        let mut r = Recorder::start(
            Vec::new(),
            h.next_seq(),
            PositionUnit::Counts,
            Microstep::DEFAULT,
            CsvFormat::Standard,
            t0,
        )
        .expect("start");
        for i in 0..3 {
            let at = t0 + Duration::from_millis(10 * i);
            h.push(at, Signal::Position(i as i64 * 100));
            h.push(at, Signal::SpeedRpm(10));
            h.push(at, Signal::AngleError(0));
        }
        r.ingest(&h, t0).expect("ingest");
        r.ingest(&h, t0).expect("ingest again: nothing new");
        h.push(t0 + Duration::from_millis(40), Signal::Position(400));
        r.ingest(&h, t0).expect("ingest");
        assert_eq!(r.rows(), 3);
        assert_eq!(r.dropped(), 0);
        let (out, rows) = r.finish().expect("finish");
        assert_eq!(rows, 4);
        let text = String::from_utf8(out).expect("utf8");
        let lines: Vec<_> = text.split("\r\n").collect();
        assert_eq!(
            lines,
            [
                "time_s,position_counts,position_counts,speed_rpm,angle_error_deg",
                "0.000,0,0,10,0.0000",
                "0.010,100,100,10,0.0000",
                "0.020,200,200,10,0.0000",
                "0.040,400,400,,",
                "",
            ]
        );
    }
}
