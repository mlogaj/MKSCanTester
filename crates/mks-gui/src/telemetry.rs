//! Live telemetry of the selected motor and the poller that keeps it up to date (#8).
//!
//! # Model
//!
//! [`MotorTelemetry`] holds the last known value of every polled quantity as a
//! [`Sample`] (value + time of the response), so every field has its own freshness. It also
//! keeps counters (sent requests, missed responses) and a ring buffer of
//! position/speed/angle-error samples ([`History`]) for the charts (#15).
//!
//! Tabs read it through `TabContext::telemetry`; the application owns the [`Poller`]
//! (`App::poller`).
//!
//! # Polling schedule
//!
//! Every poll interval (10–500 ms, `Settings::poll_interval_ms`) the poller requests the
//! *fast* quantities ([`PollKind::FAST`]: position `31H`, speed `32H`, angle error `39H`,
//! motor status `F1H`) plus **one** of the *slow* quantities ([`PollKind::SLOW`]: enable
//! state `3AH`, stall state `3EH`, IO `34H`) in round-robin order. So at most five
//! request frames are sent per interval. A kind whose previous request is still waiting
//! for its answer is skipped (at most one outstanding request per kind), which throttles
//! polling automatically when the bus or the motor is slow. Responses are matched by
//! [`RequestId`]; answers to outdated requests (after a reset) are ignored.
//!
//! Polling pauses while disconnected. Connecting again or giving a [`Poller`] another
//! motor ID resets the telemetry.
//!
//! With several motors (#17) the application uses [`crate::fleet::MultiPoller`]: one
//! `Poller` per watched motor, rounds scheduled under a request budget (the selected
//! motor at the poll interval, the others round-robin at a lower rate). Switching the
//! selected motor does not reset the telemetry of a watched motor.
//!
//! # Communication-timeout safety rule
//!
//! The motor is considered **not responding** when both hold:
//!
//! * at least [`MIN_CONSECUTIVE_FAILURES`] poll requests in a row failed (timeout,
//!   transport error or undecodable answer), and
//! * the last good response (or the start of polling) is older than the communication
//!   timeout (`Settings::comm_timeout_ms`, default 1000 ms).
//!
//! When this state is entered and the motor may be moving – a motion command
//! (`F4H`/`F5H`/`F6H`/`FDH`/`FEH`, see [`mks_protocol::Command::is_motion`]) was sent to it
//! by the application since the last good response, *or* the last known motor status
//! was "running" – the poller requests **one** emergency stop
//! ([`Poller::take_emergency_stop`], executed by `App::emergency_stop`). The state is
//! latched until the next good response; a new episode can trigger a new stop.

use std::collections::VecDeque;
use std::time::{Duration, Instant};

use can_transport::Frame;
use mks_protocol::{Command, IoStatus, Microstep, MotorStatus, Response, units};
use serde::{Deserialize, Serialize};

use crate::worker::{RequestError, RequestId, WorkerEvent, WorkerHandle};

/// Shortest selectable poll interval in milliseconds.
pub const MIN_POLL_INTERVAL_MS: u32 = 10;
/// Longest selectable poll interval in milliseconds.
pub const MAX_POLL_INTERVAL_MS: u32 = 500;
/// Default poll interval in milliseconds.
pub const DEFAULT_POLL_INTERVAL_MS: u32 = 100;
/// Default communication timeout in milliseconds.
pub const DEFAULT_COMM_TIMEOUT_MS: u32 = 1000;
/// Range of the communication timeout in milliseconds.
pub const COMM_TIMEOUT_RANGE_MS: std::ops::RangeInclusive<u32> = 200..=10_000;
/// Minimum number of consecutive failed poll requests before the motor is considered
/// not responding (see the module documentation).
pub const MIN_CONSECUTIVE_FAILURES: u32 = 3;
/// Number of samples kept in [`History`] (60 s at 100 Hz for each of the three signals).
pub const HISTORY_CAPACITY: usize = 18_000;

/// Unit in which positions are displayed (persisted in the settings).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
pub enum PositionUnit {
    /// Step pulses at the motor's microstep setting (200 × microstep per revolution).
    Pulses,
    /// Degrees (360 per revolution).
    #[default]
    Degrees,
    /// Revolutions.
    Revolutions,
    /// Raw encoder counts (0x4000 per revolution).
    Counts,
}

impl PositionUnit {
    /// All units in selector order.
    pub const ALL: [PositionUnit; 4] = [
        PositionUnit::Pulses,
        PositionUnit::Degrees,
        PositionUnit::Revolutions,
        PositionUnit::Counts,
    ];

    /// Short unit label.
    pub fn label(self) -> &'static str {
        match self {
            PositionUnit::Pulses => "pulses",
            PositionUnit::Degrees => "deg",
            PositionUnit::Revolutions => "rev",
            PositionUnit::Counts => "counts",
        }
    }

    /// Name shown in the unit selector.
    pub fn name(self) -> &'static str {
        match self {
            PositionUnit::Pulses => "Pulses",
            PositionUnit::Degrees => "Degrees",
            PositionUnit::Revolutions => "Revolutions",
            PositionUnit::Counts => "Encoder counts",
        }
    }

    /// Converts an encoder position (0x4000 counts per revolution) to this unit.
    pub fn from_encoder(self, counts: i64, microstep: Microstep) -> f64 {
        match self {
            PositionUnit::Pulses => units::encoder_to_pulses(counts, microstep) as f64,
            PositionUnit::Degrees => units::encoder_to_degrees(counts),
            PositionUnit::Revolutions => units::encoder_to_revs(counts),
            PositionUnit::Counts => counts as f64,
        }
    }

    /// Formats an encoder position in this unit (number only).
    pub fn format(self, counts: i64, microstep: Microstep) -> String {
        let v = self.from_encoder(counts, microstep);
        match self {
            PositionUnit::Pulses | PositionUnit::Counts => format!("{v:.0}"),
            PositionUnit::Degrees => format!("{v:.2}"),
            PositionUnit::Revolutions => format!("{v:.4}"),
        }
    }
}

/// A quantity read periodically from the motor.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum PollKind {
    /// Accumulated encoder value `31H`.
    Position,
    /// Speed `32H`.
    Speed,
    /// Angle error `39H`.
    AngleError,
    /// Motor status `F1H`.
    MotorStatus,
    /// Enable state `3AH`.
    Enabled,
    /// Stall protection state `3EH`.
    Stall,
    /// IO port status `34H`.
    Io,
}

impl PollKind {
    /// Requested every interval.
    pub const FAST: [PollKind; 4] = [
        PollKind::Position,
        PollKind::Speed,
        PollKind::AngleError,
        PollKind::MotorStatus,
    ];
    /// Requested round-robin, one per interval.
    pub const SLOW: [PollKind; 3] = [PollKind::Enabled, PollKind::Stall, PollKind::Io];
    /// Number of kinds.
    pub const COUNT: usize = 7;

    /// The read command for this kind.
    pub fn command(self) -> Command {
        match self {
            PollKind::Position => Command::ReadEncoderAddition,
            PollKind::Speed => Command::ReadSpeed,
            PollKind::AngleError => Command::ReadAngleError,
            PollKind::MotorStatus => Command::ReadMotorStatus,
            PollKind::Enabled => Command::ReadEnable,
            PollKind::Stall => Command::ReadStall,
            PollKind::Io => Command::ReadIo,
        }
    }

    fn index(self) -> usize {
        match self {
            PollKind::Position => 0,
            PollKind::Speed => 1,
            PollKind::AngleError => 2,
            PollKind::MotorStatus => 3,
            PollKind::Enabled => 4,
            PollKind::Stall => 5,
            PollKind::Io => 6,
        }
    }
}

/// A value together with the time its response was received.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Sample<T> {
    /// The value.
    pub value: T,
    /// When the response arrived.
    pub at: Instant,
}

impl<T> Sample<T> {
    /// Age of the sample at `now`.
    pub fn age(&self, now: Instant) -> Duration {
        now.saturating_duration_since(self.at)
    }

    /// `true` if the sample is not older than `max_age`.
    pub fn is_fresh(&self, now: Instant, max_age: Duration) -> bool {
        self.age(now) <= max_age
    }
}

/// One entry of the [`History`]: exactly one of the three signals, as received.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct HistorySample {
    /// Sequence number (increments by one per sample, never reset while the app runs).
    pub seq: u64,
    /// When the response arrived.
    pub at: Instant,
    /// The signal.
    pub signal: Signal,
}

/// A charted signal value.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Signal {
    /// Encoder counts (0x4000 per revolution).
    Position(i64),
    /// Speed in rpm (CCW positive).
    SpeedRpm(i16),
    /// Angle error in `39H` units (51200 per revolution).
    AngleError(i32),
}

/// Ring buffer of the most recent position, speed and angle-error samples (for #15).
///
/// Consumers that record continuously (CSV export) remember the last seen
/// [`HistorySample::seq`] and call [`History::since`].
#[derive(Debug, Clone)]
pub struct History {
    samples: VecDeque<HistorySample>,
    capacity: usize,
    next_seq: u64,
}

impl Default for History {
    fn default() -> Self {
        Self::with_capacity(HISTORY_CAPACITY)
    }
}

impl History {
    /// Creates an empty history keeping at most `capacity` samples.
    pub fn with_capacity(capacity: usize) -> Self {
        Self {
            samples: VecDeque::with_capacity(capacity.min(HISTORY_CAPACITY)),
            capacity: capacity.max(1),
            next_seq: 0,
        }
    }

    /// Appends a sample, dropping the oldest one when full.
    pub fn push(&mut self, at: Instant, signal: Signal) {
        if self.samples.len() == self.capacity {
            self.samples.pop_front();
        }
        self.samples.push_back(HistorySample {
            seq: self.next_seq,
            at,
            signal,
        });
        self.next_seq += 1;
    }

    /// All stored samples, oldest first.
    pub fn iter(&self) -> impl DoubleEndedIterator<Item = &HistorySample> + '_ {
        self.samples.iter()
    }

    /// Stored samples with `seq >= seq`, oldest first.
    pub fn since(&self, seq: u64) -> impl Iterator<Item = &HistorySample> + '_ {
        let first = self.samples.front().map_or(0, |s| s.seq);
        let skip = usize::try_from(seq.saturating_sub(first)).unwrap_or(usize::MAX);
        self.samples.iter().skip(skip)
    }

    /// Sequence number the next sample will get.
    pub fn next_seq(&self) -> u64 {
        self.next_seq
    }

    /// Number of stored samples.
    pub fn len(&self) -> usize {
        self.samples.len()
    }

    /// `true` if no samples are stored.
    pub fn is_empty(&self) -> bool {
        self.samples.is_empty()
    }

    /// Removes all samples (sequence numbers keep counting).
    pub fn clear(&mut self) {
        self.samples.clear();
    }
}

/// Last known state of the selected motor.
#[derive(Debug, Clone)]
pub struct MotorTelemetry {
    /// CAN ID of the motor these values belong to.
    pub motor_id: u16,
    /// Accumulated encoder value `31H` in encoder counts (0x4000 per revolution).
    pub position: Option<Sample<i64>>,
    /// Speed `32H` in rpm, CCW positive.
    pub speed_rpm: Option<Sample<i16>>,
    /// Angle error `39H` (51200 per revolution, see `units::angle_error_to_degrees`).
    pub angle_error: Option<Sample<i32>>,
    /// Motor status `F1H`.
    pub motor_status: Option<Sample<MotorStatus>>,
    /// Enable state `3AH`.
    pub enabled: Option<Sample<bool>>,
    /// Stall protection state `3EH` (`true` = protection tripped).
    pub stalled: Option<Sample<bool>>,
    /// IO port status `34H`.
    pub io: Option<Sample<IoStatus>>,
    /// Microstep used to convert positions to pulses. Not polled: assumed to be the
    /// factory default until the Configuration tab (#13) reads it from the motor.
    pub microstep: Microstep,
    /// Time of the last good poll response.
    pub last_response: Option<Instant>,
    /// Poll requests sent since the last reset.
    pub requests_sent: u64,
    /// Poll requests without a usable answer since the last reset.
    pub missed_responses: u64,
    /// Poll requests skipped because the previous one of the same kind was still pending.
    pub skipped_busy: u64,
    /// Failed poll requests since the last good response.
    pub consecutive_failures: u32,
    /// Error of the last failed poll request.
    pub last_failure: Option<String>,
    /// Position, speed and angle-error samples for charts.
    pub history: History,
}

impl MotorTelemetry {
    /// Empty telemetry for motor `motor_id`.
    pub fn new(motor_id: u16) -> Self {
        Self {
            motor_id,
            position: None,
            speed_rpm: None,
            angle_error: None,
            motor_status: None,
            enabled: None,
            stalled: None,
            io: None,
            microstep: Microstep::DEFAULT,
            last_response: None,
            requests_sent: 0,
            missed_responses: 0,
            skipped_busy: 0,
            consecutive_failures: 0,
            last_failure: None,
            history: History::default(),
        }
    }

    /// `true` if the last known motor status is a moving state.
    pub fn is_running(&self) -> bool {
        self.motor_status.is_some_and(|s| s.value.is_running())
    }

    /// Age of the last good response at `now`.
    pub fn response_age(&self, now: Instant) -> Option<Duration> {
        self.last_response.map(|t| now.saturating_duration_since(t))
    }

    /// Stores a decoded response. Returns `false` if it does not belong to `kind`.
    fn apply(&mut self, kind: PollKind, response: Response, at: Instant) -> bool {
        match (kind, response) {
            (PollKind::Position, Response::EncoderAddition(v)) => {
                self.position = Some(Sample { value: v, at });
                self.history.push(at, Signal::Position(v));
            }
            (PollKind::Speed, Response::Speed(v)) => {
                self.speed_rpm = Some(Sample { value: v, at });
                self.history.push(at, Signal::SpeedRpm(v));
            }
            (PollKind::AngleError, Response::AngleError(v)) => {
                self.angle_error = Some(Sample { value: v, at });
                self.history.push(at, Signal::AngleError(v));
            }
            (PollKind::MotorStatus, Response::MotorStatus(v)) => {
                self.motor_status = Some(Sample { value: v, at });
            }
            (PollKind::Enabled, Response::Enabled(v)) => {
                self.enabled = Some(Sample { value: v, at });
            }
            (PollKind::Stall, Response::Stalled(v)) => {
                self.stalled = Some(Sample { value: v, at });
            }
            (PollKind::Io, Response::Io(v)) => {
                self.io = Some(Sample { value: v, at });
            }
            _ => return false,
        }
        true
    }
}

/// Timing parameters of the poller, derived from the settings.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PollConfig {
    /// Interval between poll rounds.
    pub interval: Duration,
    /// No good response for this long (plus [`MIN_CONSECUTIVE_FAILURES`]) means the
    /// motor is not responding.
    pub comm_timeout: Duration,
}

impl Default for PollConfig {
    fn default() -> Self {
        Self::from_millis(DEFAULT_POLL_INTERVAL_MS, DEFAULT_COMM_TIMEOUT_MS)
    }
}

impl PollConfig {
    /// Creates a configuration, clamping both values to their valid ranges.
    pub fn from_millis(interval_ms: u32, comm_timeout_ms: u32) -> Self {
        let interval = interval_ms.clamp(MIN_POLL_INTERVAL_MS, MAX_POLL_INTERVAL_MS);
        let comm =
            comm_timeout_ms.clamp(*COMM_TIMEOUT_RANGE_MS.start(), *COMM_TIMEOUT_RANGE_MS.end());
        Self {
            interval: Duration::from_millis(u64::from(interval)),
            comm_timeout: Duration::from_millis(u64::from(comm)),
        }
    }

    /// How long the worker waits for each poll answer: two intervals, 100–500 ms.
    pub fn request_timeout(&self) -> Duration {
        (self.interval * 2).clamp(Duration::from_millis(100), Duration::from_millis(500))
    }

    /// Values older than this are shown as stale (slow kinds are read every third round).
    pub fn stale_after(&self) -> Duration {
        (self.interval * 5).max(Duration::from_millis(500))
    }
}

/// Something that can send a read request; implemented by [`WorkerHandle`], faked in tests.
pub trait RequestSink {
    /// Sends `command` to motor `id`; the answer arrives as [`WorkerEvent::Response`].
    fn request(&mut self, id: u16, command: Command, timeout: Duration) -> RequestId;
}

impl RequestSink for WorkerHandle {
    fn request(&mut self, id: u16, command: Command, timeout: Duration) -> RequestId {
        WorkerHandle::request(self, id, command, timeout)
    }
}

/// A poll request waiting for its answer.
#[derive(Debug, Clone, Copy)]
struct Outstanding {
    request_id: RequestId,
    sent: Instant,
}

/// Issues the periodic read requests and maintains [`MotorTelemetry`].
///
/// Call [`Poller::on_event`] for every worker event and [`Poller::tick`] once per frame.
#[derive(Debug)]
pub struct Poller {
    telemetry: MotorTelemetry,
    outstanding: [Option<Outstanding>; PollKind::COUNT],
    /// Polling runs (connected); `false` = paused.
    active: bool,
    polling_since: Option<Instant>,
    next_round: Option<Instant>,
    slow_index: usize,
    timeout: Duration,
    /// A motion command was sent to the motor since the last good response.
    motion_since_response: bool,
    comm_lost: bool,
    emergency_stop_pending: bool,
    emergency_stops_sent: u64,
}

impl Default for Poller {
    fn default() -> Self {
        Self::new(1)
    }
}

impl Poller {
    /// Creates a paused poller for motor `motor_id`.
    pub fn new(motor_id: u16) -> Self {
        Self {
            telemetry: MotorTelemetry::new(motor_id),
            outstanding: [None; PollKind::COUNT],
            active: false,
            polling_since: None,
            next_round: None,
            slow_index: 0,
            timeout: PollConfig::default().request_timeout(),
            motion_since_response: false,
            comm_lost: false,
            emergency_stop_pending: false,
            emergency_stops_sent: 0,
        }
    }

    /// The telemetry of the selected motor.
    pub fn telemetry(&self) -> &MotorTelemetry {
        &self.telemetry
    }

    /// Mutable access, e.g. for the Configuration tab to set the microstep.
    pub fn telemetry_mut(&mut self) -> &mut MotorTelemetry {
        &mut self.telemetry
    }

    /// `true` while polling runs (connected).
    pub fn is_active(&self) -> bool {
        self.active
    }

    /// `true` while the motor is considered not responding (see the module docs).
    pub fn is_comm_lost(&self) -> bool {
        self.comm_lost
    }

    /// `true` if a motion command was sent since the last good response.
    pub fn motion_since_response(&self) -> bool {
        self.motion_since_response
    }

    /// Number of emergency stops triggered by the communication-timeout rule.
    pub fn emergency_stops_sent(&self) -> u64 {
        self.emergency_stops_sent
    }

    /// Returns `true` once after the communication-timeout rule demanded an emergency stop.
    pub fn take_emergency_stop(&mut self) -> bool {
        let pending = std::mem::take(&mut self.emergency_stop_pending);
        if pending {
            self.emergency_stops_sent += 1;
        }
        pending
    }

    /// When the next poll round is due (for scheduling a repaint), `None` while paused.
    pub fn next_round(&self) -> Option<Instant> {
        self.next_round.filter(|_| self.active)
    }

    /// Requests a new round at the next tick (e.g. after "Release protection").
    pub fn refresh_now(&mut self, now: Instant) {
        if self.active {
            self.next_round = Some(now);
        }
    }

    /// Resets the telemetry for `motor_id` and forgets outstanding requests.
    pub fn reset(&mut self, motor_id: u16) {
        let history_seq = self.telemetry.history.next_seq;
        *self = Self {
            emergency_stops_sent: self.emergency_stops_sent,
            ..Self::new(motor_id)
        };
        // Keep sequence numbers unique across resets for history consumers.
        self.telemetry.history.next_seq = history_seq;
    }

    /// Advances the poller: pauses/resets on connection or motor changes, sends the
    /// requests of a due round and evaluates the communication-timeout rule.
    pub fn tick(
        &mut self,
        now: Instant,
        connected: bool,
        motor_id: u16,
        config: &PollConfig,
        sink: &mut impl RequestSink,
    ) {
        if self.prepare(now, connected, motor_id, config) && self.is_due(now) {
            self.send_round(now, config.interval, sink);
        }
    }

    /// The bookkeeping part of [`Poller::tick`] without sending a round: pauses while
    /// disconnected, resets on (re)activation or a motor change, expires lost requests
    /// and evaluates the communication-timeout rule. Returns `true` while polling is
    /// active. Used by [`crate::fleet::MultiPoller`], which decides itself when a round
    /// is sent (request budget).
    pub fn prepare(
        &mut self,
        now: Instant,
        connected: bool,
        motor_id: u16,
        config: &PollConfig,
    ) -> bool {
        if !connected {
            self.pause();
            return false;
        }
        if !self.active || motor_id != self.telemetry.motor_id {
            self.reset(motor_id);
            self.active = true;
            self.polling_since = Some(now);
            self.next_round = Some(now);
        }
        self.timeout = config.request_timeout();
        self.expire_lost_requests(now);
        self.evaluate_comm(now, config);
        true
    }

    /// `true` if polling is active and the next round is due at `now`.
    pub fn is_due(&self, now: Instant) -> bool {
        self.active && self.next_round.is_none_or(|t| now >= t)
    }

    /// Sends one poll round (fast kinds plus the next slow kind) and schedules the next
    /// one `interval` later. Call only after [`Poller::prepare`] returned `true`.
    pub fn send_round(&mut self, now: Instant, interval: Duration, sink: &mut impl RequestSink) {
        let motor_id = self.telemetry.motor_id;
        let slow = PollKind::SLOW[self.slow_index % PollKind::SLOW.len()];
        self.slow_index = (self.slow_index + 1) % PollKind::SLOW.len();
        for kind in PollKind::FAST.into_iter().chain([slow]) {
            let slot = &mut self.outstanding[kind.index()];
            if slot.is_some() {
                self.telemetry.skipped_busy += 1;
                continue;
            }
            let request_id = sink.request(motor_id, kind.command(), self.timeout);
            *slot = Some(Outstanding {
                request_id,
                sent: now,
            });
            self.telemetry.requests_sent += 1;
        }
        // Keep the cadence, but never try to catch up with missed rounds.
        let next = self.next_round.unwrap_or(now) + interval;
        self.next_round = Some(if next <= now { now + interval } else { next });
    }

    /// Processes a worker event: poll responses, motion commands sent to the motor and
    /// connection changes.
    pub fn on_event(&mut self, event: &WorkerEvent, now: Instant) {
        match event {
            WorkerEvent::Response { request_id, result } => {
                self.on_response(*request_id, result, now);
            }
            WorkerEvent::FrameTx { frame, .. } => self.on_frame_tx(frame),
            WorkerEvent::Disconnected { .. } => self.pause(),
            WorkerEvent::Connected(_) => self.active = false,
            WorkerEvent::FrameRx { .. } | WorkerEvent::Error { .. } => {}
        }
    }

    fn pause(&mut self) {
        self.active = false;
        self.outstanding = [None; PollKind::COUNT];
        self.next_round = None;
        self.comm_lost = false;
        self.emergency_stop_pending = false;
    }

    fn on_frame_tx(&mut self, frame: &Frame) {
        let id = frame.id();
        if id != self.telemetry.motor_id && id != 0 {
            return;
        }
        if Command::decode(frame).is_ok_and(|c| c.is_motion()) {
            self.motion_since_response = true;
        }
    }

    fn on_response(
        &mut self,
        request_id: RequestId,
        result: &Result<Frame, RequestError>,
        now: Instant,
    ) {
        let Some(kind) = self.take_outstanding(request_id) else {
            return;
        };
        let failure = match result {
            Ok(frame) => match Response::decode(frame) {
                Ok(response) if self.telemetry.apply(kind, response, now) => None,
                Ok(response) => Some(format!("unexpected answer: {response}")),
                Err(e) => Some(format!("cannot decode answer: {e}")),
            },
            // Polling is paused anyway; the connection state is shown elsewhere.
            Err(RequestError::NotConnected) => return,
            Err(e) => Some(e.to_string()),
        };
        match failure {
            None => {
                self.telemetry.last_response = Some(now);
                self.telemetry.consecutive_failures = 0;
                self.motion_since_response = false;
                self.comm_lost = false;
            }
            Some(message) => {
                self.telemetry.missed_responses += 1;
                self.telemetry.consecutive_failures += 1;
                self.telemetry.last_failure = Some(format!("{:?}: {message}", kind));
            }
        }
    }

    fn take_outstanding(&mut self, request_id: RequestId) -> Option<PollKind> {
        let kinds = PollKind::FAST.into_iter().chain(PollKind::SLOW);
        for kind in kinds {
            let slot = &mut self.outstanding[kind.index()];
            if slot.is_some_and(|o| o.request_id == request_id) {
                *slot = None;
                return Some(kind);
            }
        }
        None
    }

    /// Safety net: forgets requests whose answer never arrived (the worker always answers,
    /// so this only matters if an event got lost). Counted as missed.
    fn expire_lost_requests(&mut self, now: Instant) {
        let limit = self.timeout + Duration::from_secs(1);
        for slot in &mut self.outstanding {
            if slot.is_some_and(|o| now.saturating_duration_since(o.sent) > limit) {
                *slot = None;
                self.telemetry.missed_responses += 1;
                self.telemetry.consecutive_failures += 1;
            }
        }
    }

    /// Applies the communication-timeout rule (see the module documentation).
    fn evaluate_comm(&mut self, now: Instant, config: &PollConfig) {
        if self.comm_lost {
            return;
        }
        let Some(reference) = self.telemetry.last_response.or(self.polling_since) else {
            return;
        };
        let silent_for = now.saturating_duration_since(reference);
        if self.telemetry.consecutive_failures >= MIN_CONSECUTIVE_FAILURES
            && silent_for >= config.comm_timeout
        {
            self.comm_lost = true;
            let may_move = self.motion_since_response || self.telemetry.is_running();
            tracing::warn!(
                motor = self.telemetry.motor_id,
                may_move,
                "motor not responding"
            );
            if may_move {
                self.emergency_stop_pending = true;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mks_protocol::Direction;

    /// Records requests instead of sending them.
    #[derive(Debug, Default)]
    struct FakeSink {
        next: RequestId,
        sent: Vec<(RequestId, u16, Command)>,
    }

    impl RequestSink for FakeSink {
        fn request(&mut self, id: u16, command: Command, _timeout: Duration) -> RequestId {
            self.next += 1;
            self.sent.push((self.next, id, command));
            self.next
        }
    }

    impl FakeSink {
        fn take(&mut self) -> Vec<(RequestId, u16, Command)> {
            std::mem::take(&mut self.sent)
        }
    }

    /// Fake clock: milliseconds since a fixed start.
    struct Clock(Instant);

    impl Clock {
        fn new() -> Self {
            Self(Instant::now())
        }
        fn at(&self, ms: u64) -> Instant {
            self.0 + Duration::from_millis(ms)
        }
    }

    fn reply(id: u16, payload: &[u8]) -> Frame {
        Frame::with_crc(id, payload).expect("valid frame")
    }

    /// Simulated motor answer for a read command.
    fn answer(id: u16, command: &Command) -> Frame {
        match command {
            Command::ReadEncoderAddition => reply(id, &[0x31, 0, 0, 0, 0, 0x40, 0x00]),
            Command::ReadSpeed => reply(id, &[0x32, 0x00, 0x78]),
            Command::ReadAngleError => reply(id, &[0x39, 0, 0, 0, 0x8E]),
            Command::ReadMotorStatus => reply(id, &[0xF1, 0x04]),
            Command::ReadEnable => reply(id, &[0x3A, 0x01]),
            Command::ReadStall => reply(id, &[0x3E, 0x01]),
            Command::ReadIo => reply(id, &[0x34, 0x05]),
            other => panic!("unexpected request {other:?}"),
        }
    }

    fn respond_all(poller: &mut Poller, sink: &mut FakeSink, now: Instant) {
        respond_all_with_status(poller, sink, now, MotorStatus::FullSpeed);
    }

    /// Like `respond_all`, but the motor reports `status` for `F1H`.
    fn respond_all_with_status(
        poller: &mut Poller,
        sink: &mut FakeSink,
        now: Instant,
        status: MotorStatus,
    ) {
        for (request_id, id, command) in sink.take() {
            let frame = match command {
                Command::ReadMotorStatus => reply(id, &[0xF1, status.as_byte()]),
                _ => answer(id, &command),
            };
            let event = WorkerEvent::Response {
                request_id,
                result: Ok(frame),
            };
            poller.on_event(&event, now);
        }
    }

    fn time_out_all(poller: &mut Poller, sink: &mut FakeSink, now: Instant) {
        for (request_id, _, _) in sink.take() {
            let event = WorkerEvent::Response {
                request_id,
                result: Err(RequestError::Timeout),
            };
            poller.on_event(&event, now);
        }
    }

    fn cfg() -> PollConfig {
        PollConfig::default()
    }

    #[test]
    fn config_is_clamped() {
        let c = PollConfig::from_millis(1, 5);
        assert_eq!(c.interval, Duration::from_millis(10));
        assert_eq!(c.comm_timeout, Duration::from_millis(200));
        assert_eq!(c.request_timeout(), Duration::from_millis(100));
        let c = PollConfig::from_millis(10_000, 100_000);
        assert_eq!(c.interval, Duration::from_millis(500));
        assert_eq!(c.request_timeout(), Duration::from_millis(500));
        assert_eq!(c.comm_timeout, Duration::from_secs(10));
    }

    #[test]
    fn paused_while_disconnected() {
        let clock = Clock::new();
        let mut poller = Poller::new(1);
        let mut sink = FakeSink::default();
        poller.tick(clock.at(0), false, 1, &cfg(), &mut sink);
        assert!(sink.sent.is_empty());
        assert!(!poller.is_active());
        assert_eq!(poller.next_round(), None);
    }

    #[test]
    fn rounds_follow_the_interval_and_cycle_slow_kinds() {
        let clock = Clock::new();
        let mut poller = Poller::new(1);
        let mut sink = FakeSink::default();
        let mut slow_seen = Vec::new();
        for round in 0..6u64 {
            // Several frames within one interval send only one round.
            for offset in [0, 30, 60, 99] {
                poller.tick(clock.at(round * 100 + offset), true, 1, &cfg(), &mut sink);
            }
            let sent = sink.sent.clone();
            assert_eq!(sent.len(), 5, "round {round}: {sent:?}");
            let codes: Vec<Command> = sent.iter().map(|s| s.2).collect();
            assert_eq!(&codes[..4], &PollKind::FAST.map(PollKind::command));
            slow_seen.push(codes[4]);
            assert!(sent.iter().all(|s| s.1 == 1));
            respond_all(&mut poller, &mut sink, clock.at(round * 100 + 5));
        }
        let slow = PollKind::SLOW.map(PollKind::command);
        assert_eq!(slow_seen, [slow, slow].concat());
        assert_eq!(poller.telemetry().requests_sent, 30);
        assert_eq!(poller.telemetry().missed_responses, 0);
    }

    #[test]
    fn responses_update_the_model() {
        let clock = Clock::new();
        let mut poller = Poller::new(3);
        let mut sink = FakeSink::default();
        for round in 0..3u64 {
            poller.tick(clock.at(round * 100), true, 3, &cfg(), &mut sink);
            respond_all(&mut poller, &mut sink, clock.at(round * 100 + 2));
        }
        let t = poller.telemetry();
        assert_eq!(t.motor_id, 3);
        assert_eq!(t.position.map(|s| s.value), Some(0x4000));
        assert_eq!(t.speed_rpm.map(|s| s.value), Some(120));
        assert_eq!(t.angle_error.map(|s| s.value), Some(142));
        assert_eq!(
            t.motor_status.map(|s| s.value),
            Some(MotorStatus::FullSpeed)
        );
        assert!(t.is_running());
        assert_eq!(t.enabled.map(|s| s.value), Some(true));
        assert_eq!(t.stalled.map(|s| s.value), Some(true));
        assert_eq!(t.io.map(|s| s.value.raw), Some(0x05));
        assert_eq!(t.last_response, Some(clock.at(202)));
        let pos = t.position.expect("position");
        assert!(pos.is_fresh(clock.at(300), cfg().stale_after()));
        assert!(!pos.is_fresh(clock.at(2000), cfg().stale_after()));
        // Three rounds × (position, speed, error).
        assert_eq!(t.history.len(), 9);
        assert_eq!(t.history.since(7).count(), 2);
        assert!(matches!(
            t.history.iter().last().map(|s| s.signal),
            Some(Signal::AngleError(142))
        ));
    }

    #[test]
    fn at_most_one_outstanding_request_per_kind() {
        let clock = Clock::new();
        let mut poller = Poller::new(1);
        let mut sink = FakeSink::default();
        poller.tick(clock.at(0), true, 1, &cfg(), &mut sink);
        let first = sink.take();
        assert_eq!(first.len(), 5);
        // No answers yet: the next round only sends the next slow kind.
        poller.tick(clock.at(100), true, 1, &cfg(), &mut sink);
        let second = sink.take();
        assert_eq!(second.len(), 1);
        assert_eq!(second[0].2, Command::ReadStall);
        assert_eq!(poller.telemetry().skipped_busy, 4);
        // Answering the position request frees its slot.
        let pos = first[0];
        poller.on_event(
            &WorkerEvent::Response {
                request_id: pos.0,
                result: Ok(answer(1, &pos.2)),
            },
            clock.at(150),
        );
        poller.tick(clock.at(200), true, 1, &cfg(), &mut sink);
        let third: Vec<Command> = sink.take().iter().map(|s| s.2).collect();
        assert_eq!(third, [Command::ReadEncoderAddition, Command::ReadIo]);
    }

    #[test]
    fn unknown_and_stale_responses_are_ignored() {
        let clock = Clock::new();
        let mut poller = Poller::new(1);
        let mut sink = FakeSink::default();
        poller.tick(clock.at(0), true, 1, &cfg(), &mut sink);
        let sent = sink.take();
        poller.on_event(
            &WorkerEvent::Response {
                request_id: 9999,
                result: Err(RequestError::Timeout),
            },
            clock.at(10),
        );
        assert_eq!(poller.telemetry().missed_responses, 0);
        // Motor ID change resets; answers to the old requests are ignored.
        poller.tick(clock.at(20), true, 2, &cfg(), &mut sink);
        assert_eq!(poller.telemetry().motor_id, 2);
        let (request_id, id, command) = sent[0];
        poller.on_event(
            &WorkerEvent::Response {
                request_id,
                result: Ok(answer(id, &command)),
            },
            clock.at(30),
        );
        assert_eq!(poller.telemetry().position, None);
        assert_eq!(sink.take().len(), 5, "new motor polled immediately");
    }

    #[test]
    fn wrong_answer_counts_as_missed() {
        let clock = Clock::new();
        let mut poller = Poller::new(1);
        let mut sink = FakeSink::default();
        poller.tick(clock.at(0), true, 1, &cfg(), &mut sink);
        let (request_id, ..) = sink.take()[0];
        poller.on_event(
            &WorkerEvent::Response {
                request_id,
                result: Ok(reply(1, &[0x32, 0x00, 0x01])),
            },
            clock.at(5),
        );
        let t = poller.telemetry();
        assert_eq!(t.missed_responses, 1);
        assert_eq!(t.speed_rpm, None);
        assert!(
            t.last_failure
                .as_deref()
                .is_some_and(|f| f.contains("unexpected"))
        );
    }

    #[test]
    fn reconnect_resets_and_disconnect_pauses() {
        let clock = Clock::new();
        let mut poller = Poller::new(1);
        let mut sink = FakeSink::default();
        poller.tick(clock.at(0), true, 1, &cfg(), &mut sink);
        respond_all(&mut poller, &mut sink, clock.at(5));
        assert!(poller.telemetry().position.is_some());

        poller.on_event(&WorkerEvent::Disconnected { reason: None }, clock.at(50));
        poller.tick(clock.at(100), false, 1, &cfg(), &mut sink);
        assert!(sink.sent.is_empty());
        assert!(poller.telemetry().position.is_some(), "kept, shown stale");

        poller.on_event(&WorkerEvent::Connected("sim".into()), clock.at(200));
        poller.tick(clock.at(200), true, 1, &cfg(), &mut sink);
        assert_eq!(poller.telemetry().position, None);
        assert_eq!(sink.take().len(), 5);
    }

    fn motion_frame(id: u16) -> WorkerEvent {
        let frame = Command::SpeedMode {
            dir: Direction::Cw,
            speed: 100,
            acc: 2,
            run_time: None,
        }
        .encode(id)
        .expect("valid");
        WorkerEvent::FrameTx {
            frame,
            timestamp: Instant::now(),
        }
    }

    /// Runs rounds every 100 ms in which every request times out; returns whether and
    /// when (ms) the poller asked for an emergency stop.
    fn run_silent(
        poller: &mut Poller,
        sink: &mut FakeSink,
        clock: &Clock,
        from: u64,
    ) -> Option<u64> {
        let mut stop_at = None;
        for ms in (from..from + 2000).step_by(100) {
            poller.tick(clock.at(ms), true, 1, &cfg(), sink);
            time_out_all(poller, sink, clock.at(ms + 50));
            poller.tick(clock.at(ms + 50), true, 1, &cfg(), sink);
            if poller.take_emergency_stop() {
                assert!(stop_at.is_none(), "only one stop per episode");
                stop_at = Some(ms + 50);
            }
        }
        stop_at
    }

    #[test]
    fn comm_loss_without_motion_warns_but_does_not_stop() {
        let clock = Clock::new();
        let mut poller = Poller::new(1);
        let mut sink = FakeSink::default();
        poller.tick(clock.at(0), true, 1, &cfg(), &mut sink);
        time_out_all(&mut poller, &mut sink, clock.at(50));
        poller.tick(clock.at(60), true, 1, &cfg(), &mut sink);
        assert!(!poller.is_comm_lost(), "not before the comm timeout");
        assert_eq!(run_silent(&mut poller, &mut sink, &clock, 100), None);
        assert!(poller.is_comm_lost());
        assert!(poller.telemetry().missed_responses >= 20);
    }

    #[test]
    fn comm_loss_after_motion_command_triggers_one_emergency_stop() {
        let clock = Clock::new();
        let mut poller = Poller::new(1);
        let mut sink = FakeSink::default();
        poller.tick(clock.at(0), true, 1, &cfg(), &mut sink);
        respond_all_with_status(&mut poller, &mut sink, clock.at(5), MotorStatus::Stopped);
        assert!(!poller.telemetry().is_running());
        // Motion commands to other motors are irrelevant.
        poller.on_event(&motion_frame(7), clock.at(10));
        assert!(!poller.motion_since_response());
        poller.on_event(&motion_frame(1), clock.at(10));
        assert!(poller.motion_since_response());

        let stop_at = run_silent(&mut poller, &mut sink, &clock, 100).expect("stop requested");
        // Last good response at 5 ms, comm timeout 1000 ms.
        assert!((1005..=1100).contains(&stop_at), "{stop_at}");
        assert!(poller.is_comm_lost());
        assert_eq!(poller.emergency_stops_sent(), 1);

        // Recovery clears the state.
        poller.tick(clock.at(3000), true, 1, &cfg(), &mut sink);
        respond_all(&mut poller, &mut sink, clock.at(3001));
        assert!(!poller.is_comm_lost());
        assert!(!poller.motion_since_response());
    }

    #[test]
    fn comm_loss_while_running_triggers_emergency_stop() {
        let clock = Clock::new();
        let mut poller = Poller::new(1);
        let mut sink = FakeSink::default();
        // The fake motor reports "full speed".
        poller.tick(clock.at(0), true, 1, &cfg(), &mut sink);
        respond_all(&mut poller, &mut sink, clock.at(5));
        assert!(poller.telemetry().is_running());
        assert!(run_silent(&mut poller, &mut sink, &clock, 100).is_some());
    }

    #[test]
    fn position_units() {
        let m = Microstep::DEFAULT;
        assert_eq!(PositionUnit::Pulses.format(0x4000, m), "3200");
        assert_eq!(PositionUnit::Degrees.format(-0x2000, m), "-180.00");
        assert_eq!(PositionUnit::Revolutions.format(0x6000, m), "1.5000");
        assert_eq!(PositionUnit::Counts.format(123, m), "123");
    }

    #[test]
    fn history_ring_buffer() {
        let start = Instant::now();
        let mut h = History::with_capacity(3);
        for i in 0..5 {
            h.push(start, Signal::Position(i));
        }
        assert_eq!(h.len(), 3);
        let seqs: Vec<u64> = h.iter().map(|s| s.seq).collect();
        assert_eq!(seqs, [2, 3, 4]);
        assert_eq!(h.since(0).count(), 3);
        assert_eq!(h.since(4).count(), 1);
        assert_eq!(h.since(5).count(), 0);
        assert_eq!(h.next_seq(), 5);
    }
}
