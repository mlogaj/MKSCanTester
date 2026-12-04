//! Incremental plot data cache fed from the telemetry [`History`].
//!
//! [`SeriesCache::update`] is called every frame (also while the Charts tab is hidden) and
//! only appends the history samples it has not seen yet (keyed by
//! [`HistorySample::seq`]), so no large vectors are rebuilt per frame. Each signal is kept
//! as a contiguous slice of [`PlotPoint`]s that the plots borrow directly; only windows
//! with more than [`MAX_DRAW_POINTS`] points are decimated (min/max per bucket) into a
//! temporary vector.
//!
//! The cache keeps up to [`CACHE_CAPACITY`] points per signal (5 min at 100 Hz), more than
//! the telemetry history (60 s at 100 Hz), so the "5 min" window works at every poll
//! interval as long as the application runs.

use std::time::Instant;

use egui_plot::PlotPoint;
use mks_protocol::{Microstep, units};

use crate::telemetry::{History, MotorTelemetry, PositionUnit, Signal};

/// Points kept per signal (5 min at 100 Hz).
pub const CACHE_CAPACITY: usize = 30_000;
/// Windows with more points than this are decimated before drawing.
pub const MAX_DRAW_POINTS: usize = 8_000;
/// Number of target segments kept.
const MAX_TARGET_SEGMENTS: usize = 256;

/// A time series with cheap appends and amortized removal of the oldest points.
#[derive(Debug, Clone)]
pub struct Series {
    points: Vec<PlotPoint>,
    /// Index of the oldest live point; everything before it is dropped lazily.
    start: usize,
    capacity: usize,
}

impl Default for Series {
    fn default() -> Self {
        Self::with_capacity(CACHE_CAPACITY)
    }
}

impl Series {
    /// An empty series keeping at most `capacity` points.
    pub fn with_capacity(capacity: usize) -> Self {
        Self {
            points: Vec::new(),
            start: 0,
            capacity: capacity.max(1),
        }
    }

    /// Appends a point (x must not decrease), dropping the oldest one when full.
    pub fn push(&mut self, x: f64, y: f64) {
        self.points.push(PlotPoint::new(x, y));
        if self.points.len() - self.start > self.capacity {
            self.start += 1;
            // Compact once half of the buffer is dead: amortized O(1) per push.
            if self.start >= self.capacity / 2 {
                self.points.drain(..self.start);
                self.start = 0;
            }
        }
    }

    /// All live points, oldest first.
    pub fn as_slice(&self) -> &[PlotPoint] {
        &self.points[self.start..]
    }

    /// Number of live points.
    pub fn len(&self) -> usize {
        self.points.len() - self.start
    }

    /// `true` if the series has no points.
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Removes all points.
    pub fn clear(&mut self) {
        self.points.clear();
        self.start = 0;
    }

    /// The newest point.
    pub fn last(&self) -> Option<PlotPoint> {
        self.as_slice().last().copied()
    }

    /// Points with `min_x <= x <= max_x` (binary search, no copy).
    pub fn window(&self, min_x: f64, max_x: f64) -> &[PlotPoint] {
        let s = self.as_slice();
        let from = s.partition_point(|p| p.x < min_x);
        let to = s.partition_point(|p| p.x <= max_x);
        &s[from..to.max(from)]
    }

    /// The point closest to `x` in time.
    pub fn nearest(&self, x: f64) -> Option<PlotPoint> {
        let s = self.as_slice();
        let i = s.partition_point(|p| p.x < x);
        let after = s.get(i);
        let before = i.checked_sub(1).and_then(|j| s.get(j));
        match (before, after) {
            (Some(b), Some(a)) => Some(if x - b.x <= a.x - x { *b } else { *a }),
            (Some(p), None) | (None, Some(p)) => Some(*p),
            (None, None) => None,
        }
    }
}

/// Min/max of the y values of `points`, `None` if empty or not finite.
pub fn y_range(points: &[PlotPoint]) -> Option<(f64, f64)> {
    let (min, max) = points
        .iter()
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| {
            (lo.min(p.y), hi.max(p.y))
        });
    (min.is_finite() && max.is_finite()).then_some((min, max))
}

/// Reduces `points` to at most about `2 * buckets` points, keeping the minimum and maximum
/// of every bucket (in time order) so that peaks stay visible.
pub fn decimate(points: &[PlotPoint], buckets: usize) -> Vec<PlotPoint> {
    let buckets = buckets.max(1);
    if points.len() <= 2 * buckets {
        return points.to_vec();
    }
    let per_bucket = points.len().div_ceil(buckets);
    let mut out = Vec::with_capacity(2 * buckets + 1);
    for chunk in points.chunks(per_bucket) {
        let mut min = chunk[0];
        let mut max = chunk[0];
        for p in chunk {
            if p.y < min.y {
                min = *p;
            }
            if p.y > max.y {
                max = *p;
            }
        }
        if min.x <= max.x {
            out.push(min);
            if max.x != min.x {
                out.push(max);
            }
        } else {
            out.push(max);
            out.push(min);
        }
    }
    out
}

/// A constant move target over a time span (position tab move, in encoder counts).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TargetSegment {
    /// Start time (chart seconds).
    pub from: f64,
    /// End time (chart seconds); the newest segment grows while the move runs.
    pub to: f64,
    /// Target in encoder counts.
    pub counts: i64,
    /// `false` once the move ended.
    pub open: bool,
}

/// Cached plot data of the three charted signals plus the move target.
#[derive(Debug, Clone)]
pub struct SeriesCache {
    /// Time zero of the chart (first sample after a clear).
    origin: Option<Instant>,
    /// Next history sequence number to consume.
    next_seq: u64,
    motor_id: Option<u16>,
    unit: PositionUnit,
    microstep: Microstep,
    /// Position in encoder counts (exact up to 2^53).
    position_counts: Series,
    /// Position in `unit`.
    position: Series,
    /// Speed in rpm.
    speed: Series,
    /// Angle error in degrees.
    angle_error: Series,
    targets: Vec<TargetSegment>,
    /// Samples that left the telemetry history before they were cached.
    dropped: u64,
}

impl Default for SeriesCache {
    fn default() -> Self {
        Self::with_capacity(CACHE_CAPACITY)
    }
}

impl SeriesCache {
    /// An empty cache keeping `capacity` points per signal.
    pub fn with_capacity(capacity: usize) -> Self {
        Self {
            origin: None,
            next_seq: 0,
            motor_id: None,
            unit: PositionUnit::Degrees,
            microstep: Microstep::DEFAULT,
            position_counts: Series::with_capacity(capacity),
            position: Series::with_capacity(capacity),
            speed: Series::with_capacity(capacity),
            angle_error: Series::with_capacity(capacity),
            targets: Vec::new(),
            dropped: 0,
        }
    }

    /// Consumes the new samples of `telemetry.history` and tracks the move target
    /// (`target` = target in encoder counts of a running move, if any).
    ///
    /// Selecting another motor clears the cache.
    pub fn update(&mut self, telemetry: &MotorTelemetry, target: Option<i64>, now: Instant) {
        if self.motor_id != Some(telemetry.motor_id) {
            if self.motor_id.is_some() {
                self.clear();
            }
            self.motor_id = Some(telemetry.motor_id);
        }
        self.set_microstep(telemetry.microstep);
        self.ingest(&telemetry.history);
        self.track_target(target, now);
    }

    /// Appends the history samples not seen yet.
    pub fn ingest(&mut self, history: &History) {
        let mut iter = history.since(self.next_seq).peekable();
        if let Some(first) = iter.peek()
            && first.seq > self.next_seq
            && self.next_seq > 0
        {
            self.dropped += first.seq - self.next_seq;
        }
        for sample in iter {
            let origin = *self.origin.get_or_insert(sample.at);
            let x = signed_secs(sample.at, origin);
            match sample.signal {
                Signal::Position(c) => {
                    self.position_counts.push(x, c as f64);
                    self.position
                        .push(x, self.unit.from_encoder(c, self.microstep));
                }
                Signal::SpeedRpm(v) => self.speed.push(x, f64::from(v)),
                Signal::AngleError(v) => {
                    self.angle_error.push(x, units::angle_error_to_degrees(v));
                }
            }
        }
        self.next_seq = history.next_seq();
    }

    fn track_target(&mut self, target: Option<i64>, now: Instant) {
        let open = self.targets.last_mut().filter(|s| s.open);
        match (target, open) {
            (None, None) => {}
            (None, Some(seg)) => seg.open = false,
            (Some(counts), Some(seg)) if seg.counts == counts => {
                if let Some(origin) = self.origin {
                    seg.to = now.saturating_duration_since(origin).as_secs_f64();
                }
            }
            (Some(counts), open) => {
                if let Some(seg) = open {
                    seg.open = false;
                }
                let origin = *self.origin.get_or_insert(now);
                let x = now.saturating_duration_since(origin).as_secs_f64();
                self.targets.push(TargetSegment {
                    from: x,
                    to: x,
                    counts,
                    open: true,
                });
                if self.targets.len() > MAX_TARGET_SEGMENTS {
                    self.targets.remove(0);
                }
            }
        }
    }

    /// Changes the position unit; rebuilds the position series (rare).
    pub fn set_unit(&mut self, unit: PositionUnit) {
        if unit != self.unit {
            self.unit = unit;
            self.rebuild_position();
        }
    }

    fn set_microstep(&mut self, microstep: Microstep) {
        if microstep != self.microstep {
            self.microstep = microstep;
            if self.unit == PositionUnit::Pulses {
                self.rebuild_position();
            }
        }
    }

    fn rebuild_position(&mut self) {
        self.position.clear();
        for p in self.position_counts.as_slice() {
            let y = self.unit.from_encoder(p.y as i64, self.microstep);
            self.position.push(p.x, y);
        }
    }

    /// Removes all data; the next sample becomes time zero.
    pub fn clear(&mut self) {
        self.origin = None;
        self.position_counts.clear();
        self.position.clear();
        self.speed.clear();
        self.angle_error.clear();
        self.targets.clear();
    }

    /// Position unit of [`SeriesCache::position`].
    pub fn unit(&self) -> PositionUnit {
        self.unit
    }

    /// Microstep used for the pulses unit.
    pub fn microstep(&self) -> Microstep {
        self.microstep
    }

    /// Position in the selected unit.
    pub fn position(&self) -> &Series {
        &self.position
    }

    /// Speed in rpm.
    pub fn speed(&self) -> &Series {
        &self.speed
    }

    /// Angle error in degrees.
    pub fn angle_error(&self) -> &Series {
        &self.angle_error
    }

    /// Move targets (encoder counts), oldest first.
    pub fn targets(&self) -> &[TargetSegment] {
        &self.targets
    }

    /// Samples lost because the cache was not updated before the history overwrote them.
    pub fn dropped(&self) -> u64 {
        self.dropped
    }

    /// Time of the newest point of any signal (chart seconds).
    pub fn latest_x(&self) -> Option<f64> {
        [&self.position, &self.speed, &self.angle_error]
            .into_iter()
            .filter_map(|s| s.last().map(|p| p.x))
            .chain(self.targets.last().map(|t| t.to))
            .reduce(f64::max)
    }

    /// Time of the oldest cached point (chart seconds).
    pub fn earliest_x(&self) -> Option<f64> {
        [&self.position, &self.speed, &self.angle_error]
            .into_iter()
            .filter_map(|s| s.as_slice().first().map(|p| p.x))
            .reduce(f64::min)
    }

    /// Converts a time to chart seconds (`None` before the first sample).
    pub fn x_of(&self, at: Instant) -> Option<f64> {
        self.origin.map(|o| signed_secs(at, o))
    }

    /// Time zero of the chart, once known.
    pub fn origin(&self) -> Option<Instant> {
        self.origin
    }

    /// Uses `origin` as time zero unless the cache has one already. Several motors
    /// plotted together share one time axis this way (#17); samples older than `origin`
    /// get negative times.
    pub fn adopt_origin(&mut self, origin: Instant) {
        if self.origin.is_none() {
            self.origin = Some(origin);
        }
    }

    /// Time of the oldest sample of `history` this cache has not consumed yet.
    pub fn first_pending(&self, history: &History) -> Option<Instant> {
        history.since(self.next_seq).next().map(|s| s.at)
    }
}

/// `at - origin` in seconds, negative if `at` is earlier.
fn signed_secs(at: Instant, origin: Instant) -> f64 {
    match at.checked_duration_since(origin) {
        Some(d) => d.as_secs_f64(),
        None => -origin.saturating_duration_since(at).as_secs_f64(),
    }
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use super::*;

    fn history_with(samples: &[(u64, Signal)], t0: Instant) -> History {
        let mut h = History::default();
        for (ms, s) in samples {
            h.push(t0 + Duration::from_millis(*ms), *s);
        }
        h
    }

    #[test]
    fn series_trims_to_capacity_and_compacts() {
        let mut s = Series::with_capacity(10);
        for i in 0..100 {
            s.push(f64::from(i), f64::from(i) * 2.0);
            assert!(s.len() <= 10);
            assert!(s.points.len() <= 15, "dead points are compacted");
        }
        assert_eq!(s.len(), 10);
        assert_eq!(s.as_slice()[0].x, 90.0);
        assert_eq!(s.last().map(|p| p.y), Some(198.0));
    }

    #[test]
    fn window_selects_by_time() {
        let mut s = Series::default();
        for i in 0..100 {
            s.push(f64::from(i) * 0.1, f64::from(i));
        }
        let w = s.window(2.0, 3.0);
        assert_eq!(w.first().map(|p| p.y), Some(20.0));
        assert_eq!(w.last().map(|p| p.y), Some(30.0));
        assert_eq!(s.window(50.0, 60.0).len(), 0);
        assert_eq!(s.window(f64::NEG_INFINITY, f64::INFINITY).len(), 100);
        assert_eq!(s.window(5.0, 1.0).len(), 0);
    }

    #[test]
    fn nearest_point() {
        let mut s = Series::default();
        assert!(s.nearest(1.0).is_none());
        s.push(0.0, 1.0);
        s.push(1.0, 2.0);
        s.push(2.0, 3.0);
        assert_eq!(s.nearest(-5.0).map(|p| p.y), Some(1.0));
        assert_eq!(s.nearest(1.4).map(|p| p.y), Some(2.0));
        assert_eq!(s.nearest(1.6).map(|p| p.y), Some(3.0));
        assert_eq!(s.nearest(9.0).map(|p| p.y), Some(3.0));
    }

    #[test]
    fn decimation_keeps_extremes() {
        let points: Vec<_> = (0..10_000)
            .map(|i| PlotPoint::new(f64::from(i), if i == 5_000 { 99.0 } else { 0.0 }))
            .collect();
        let d = decimate(&points, 500);
        assert!(d.len() <= 1_001, "{}", d.len());
        assert!(d.iter().any(|p| p.y == 99.0));
        assert!(d.windows(2).all(|w| w[0].x <= w[1].x), "time order");
        assert_eq!(decimate(&points[..10], 500).len(), 10);
    }

    #[test]
    fn y_range_of_points() {
        assert_eq!(y_range(&[]), None);
        let p = [PlotPoint::new(0.0, 3.0), PlotPoint::new(1.0, -1.0)];
        assert_eq!(y_range(&p), Some((-1.0, 3.0)));
    }

    #[test]
    fn cache_ingests_incrementally() {
        let t0 = Instant::now();
        let mut t = MotorTelemetry::new(1);
        t.history = history_with(
            &[
                (0, Signal::Position(0)),
                (1, Signal::SpeedRpm(10)),
                (2, Signal::AngleError(51_200 / 360)),
                (100, Signal::Position(0x4000)),
            ],
            t0,
        );
        let mut c = SeriesCache::default();
        c.update(&t, None, t0);
        assert_eq!(c.position().len(), 2);
        assert_eq!(c.speed().len(), 1);
        assert_eq!(c.angle_error().len(), 1);
        assert_eq!(c.position().last().map(|p| p.y), Some(360.0));
        assert!((c.angle_error().as_slice()[0].y - 1.0).abs() < 0.01);
        assert_eq!(c.latest_x(), Some(0.1));

        // Nothing new: nothing appended.
        c.update(&t, None, t0);
        assert_eq!(c.position().len(), 2);

        t.history
            .push(t0 + Duration::from_millis(200), Signal::Position(0x8000));
        c.update(&t, None, t0);
        assert_eq!(c.position().len(), 3);
        assert_eq!(c.dropped(), 0);

        // Unit change rebuilds from the exact counts.
        c.set_unit(PositionUnit::Revolutions);
        let ys: Vec<_> = c.position().as_slice().iter().map(|p| p.y).collect();
        assert_eq!(ys, [0.0, 1.0, 2.0]);
    }

    #[test]
    fn cache_counts_samples_lost_from_history() {
        let t0 = Instant::now();
        let mut t = MotorTelemetry::new(1);
        t.history = History::with_capacity(4);
        t.history.push(t0, Signal::SpeedRpm(1));
        let mut c = SeriesCache::default();
        c.update(&t, None, t0);
        for i in 0..10 {
            t.history.push(t0, Signal::SpeedRpm(i));
        }
        c.update(&t, None, t0);
        assert_eq!(c.dropped(), 6);
        assert_eq!(c.speed().len(), 5);
    }

    #[test]
    fn motor_change_clears() {
        let t0 = Instant::now();
        let mut t = MotorTelemetry::new(1);
        t.history.push(t0, Signal::SpeedRpm(1));
        let mut c = SeriesCache::default();
        c.update(&t, None, t0);
        assert_eq!(c.speed().len(), 1);
        let mut t2 = MotorTelemetry::new(2);
        t2.history = t.history.clone();
        t2.history.clear();
        c.update(&t2, None, t0);
        assert!(c.speed().is_empty());
    }

    #[test]
    fn adopted_origin_aligns_motors() {
        let t0 = Instant::now();
        let mut a = MotorTelemetry::new(1);
        a.history
            .push(t0 + Duration::from_secs(2), Signal::SpeedRpm(1));
        let mut b = MotorTelemetry::new(2);
        b.history
            .push(t0 + Duration::from_secs(1), Signal::SpeedRpm(2));
        b.history
            .push(t0 + Duration::from_secs(3), Signal::SpeedRpm(3));
        let mut ca = SeriesCache::default();
        let mut cb = SeriesCache::default();
        assert_eq!(
            cb.first_pending(&b.history),
            Some(t0 + Duration::from_secs(1))
        );
        ca.adopt_origin(t0 + Duration::from_secs(2));
        cb.adopt_origin(t0 + Duration::from_secs(2));
        ca.update(&a, None, t0);
        cb.update(&b, None, t0);
        assert_eq!(ca.speed().as_slice()[0].x, 0.0);
        let xs: Vec<f64> = cb.speed().as_slice().iter().map(|p| p.x).collect();
        assert_eq!(xs, [-1.0, 1.0]);
        assert_eq!(cb.first_pending(&b.history), None);
    }

    #[test]
    fn target_segments_follow_the_move() {
        let t0 = Instant::now();
        let mut t = MotorTelemetry::new(1);
        t.history.push(t0, Signal::Position(0));
        let mut c = SeriesCache::default();
        c.update(&t, Some(100), t0 + Duration::from_secs(1));
        c.update(&t, Some(100), t0 + Duration::from_secs(2));
        c.update(&t, Some(200), t0 + Duration::from_secs(3));
        c.update(&t, None, t0 + Duration::from_secs(4));
        let segs = c.targets();
        assert_eq!(segs.len(), 2);
        assert_eq!((segs[0].from, segs[0].to, segs[0].counts), (1.0, 2.0, 100));
        assert!(!segs[0].open && !segs[1].open);
        assert_eq!(segs[1].from, 3.0);
    }
}
