//! Bus scan (#7): finds the motors on the bus and reads their basic information.
//!
//! # Procedure
//!
//! The [`Scanner`] probes every CAN ID of the configured range with the harmless
//! "read version" request `40H` (the same approach as `mks-cli scan`). The answer carries
//! the hardware/firmware version and the calibration state. Every motor that answers is
//! then asked for its work mode (`00H` read parameter `82H`) and enable state (`3AH`).
//!
//! The requests go through the regular request API of the worker
//! ([`WorkerHandle::request`](crate::worker::WorkerHandle::request)); no dedicated worker
//! command is needed. Probes are sent in **batches** of [`ScanConfig::batch_size`] IDs: the
//! next batch is sent only when every probe of the current one has been answered or has
//! timed out ([`ScanConfig::timeout_ms`]). This bounds the number of frames queued in the
//! adapter at once (an slcan adapter at 125 kbit/s has a small TX queue) while keeping the
//! scan fast: a batch takes about one round trip when all IDs answer and at most one
//! timeout otherwise, so 16 IDs with the defaults (batches of 8, 100 ms) take ≈ 0.2 s.
//!
//! # Interaction with status polling
//!
//! While a scan runs the application does not start new poll rounds (`App` skips
//! [`Poller::tick`](crate::telemetry::Poller::tick)); outstanding poll requests finish
//! normally and polling resumes when the scan ends. Responses are matched by
//! [`RequestId`], so answers to poll requests are never taken for scan results and vice
//! versa.
//!
//! The scanner is a plain state machine driven by [`Scanner::tick`] and
//! [`Scanner::on_event`] and is unit tested with a fake [`RequestSink`].

use std::collections::BTreeMap;
use std::time::{Duration, Instant};

use can_transport::Frame;
use mks_protocol::{Command, ParamValue, Response, VersionInfo, WorkMode, code};
use serde::{Deserialize, Serialize};

use crate::settings::MAX_MOTOR_ID;
use crate::telemetry::RequestSink;
use crate::worker::{RequestError, RequestId, WorkerEvent};

/// Default first ID of the scan range.
pub const DEFAULT_FROM: u16 = 1;
/// Default last ID of the scan range.
pub const DEFAULT_TO: u16 = 16;
/// Default number of IDs probed at the same time.
pub const DEFAULT_BATCH_SIZE: u16 = 8;
/// Default time to wait for the answers of one batch, in milliseconds.
pub const DEFAULT_TIMEOUT_MS: u32 = 100;
/// Selectable batch sizes.
pub const BATCH_SIZE_RANGE: std::ops::RangeInclusive<u16> = 1..=64;
/// Selectable timeouts in milliseconds.
pub const TIMEOUT_RANGE_MS: std::ops::RangeInclusive<u32> = 10..=2000;

/// Things to check when no motor answered, shown in the scan window.
pub const NOTHING_FOUND_HINTS: &[&str] = &[
    "Bitrate: the adapter must use the same CAN bitrate as the motors (menu item CanRate, default 500K).",
    "Termination: the bus needs a 120 Ω resistor at both ends (≈ 60 Ω between CAN H and CAN L with power off).",
    "Power: the motors need their supply voltage; USB power of the adapter is not enough.",
    "Wiring: CAN H and CAN L may be swapped; also check the common ground.",
    "Motor CAN ID: the ID set on the motor (menu item CanID) must be inside the scanned range.",
    "Slave respond: the motor does not answer if responses are disabled (8CH / menu item CanRSP).",
];

/// Scan parameters (persisted with the settings).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct ScanConfig {
    /// First CAN ID, `1..=MAX_MOTOR_ID`.
    pub from: u16,
    /// Last CAN ID, `from..=MAX_MOTOR_ID`.
    pub to: u16,
    /// Number of IDs probed at the same time, see [`BATCH_SIZE_RANGE`].
    pub batch_size: u16,
    /// How long to wait for the answers of one batch in ms, see [`TIMEOUT_RANGE_MS`].
    pub timeout_ms: u32,
}

impl Default for ScanConfig {
    fn default() -> Self {
        Self {
            from: DEFAULT_FROM,
            to: DEFAULT_TO,
            batch_size: DEFAULT_BATCH_SIZE,
            timeout_ms: DEFAULT_TIMEOUT_MS,
        }
    }
}

impl ScanConfig {
    /// Clamps all values into their valid ranges (`to` is raised to `from` if needed).
    pub fn sanitized(mut self) -> Self {
        self.from = self.from.clamp(1, MAX_MOTOR_ID);
        self.to = self.to.clamp(self.from, MAX_MOTOR_ID);
        self.batch_size = self
            .batch_size
            .clamp(*BATCH_SIZE_RANGE.start(), *BATCH_SIZE_RANGE.end());
        self.timeout_ms = self
            .timeout_ms
            .clamp(*TIMEOUT_RANGE_MS.start(), *TIMEOUT_RANGE_MS.end());
        self
    }

    /// Number of IDs in the range.
    pub fn id_count(&self) -> u32 {
        u32::from(self.to.saturating_sub(self.from)) + 1
    }

    /// Timeout of each request.
    pub fn timeout(&self) -> Duration {
        Duration::from_millis(u64::from(self.timeout_ms))
    }

    /// Worst-case duration (no motor answers).
    pub fn worst_case(&self) -> Duration {
        let batches = self.id_count().div_ceil(u32::from(self.batch_size.max(1)));
        self.timeout() * batches
    }
}

/// A detail value of a found motor that is read after the version.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Detail<T> {
    /// The request is still waiting for its answer.
    Pending,
    /// The value.
    Known(T),
    /// The value could not be read.
    Failed(String),
}

impl<T> Detail<T> {
    /// The value, if known.
    pub fn known(&self) -> Option<&T> {
        match self {
            Detail::Known(v) => Some(v),
            _ => None,
        }
    }
}

/// A motor that answered the scan.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct FoundMotor {
    /// CAN ID.
    pub id: u16,
    /// Version information, or why the answer could not be decoded.
    pub version: Result<VersionInfo, String>,
    /// Work mode (`82H`).
    pub work_mode: Detail<WorkMode>,
    /// Enable state (`3AH`).
    pub enabled: Detail<bool>,
}

impl FoundMotor {
    fn new(id: u16, version: Result<VersionInfo, String>) -> Self {
        Self {
            id,
            version,
            work_mode: Detail::Pending,
            enabled: Detail::Pending,
        }
    }

    /// Calibration state from the version answer.
    pub fn calibrated(&self) -> Option<bool> {
        self.version.as_ref().ok().map(VersionInfo::calibrated)
    }

    /// Short description for menus, e.g. `ID 1 – S57D_CAN, SR_vFOC`.
    pub fn summary(&self) -> String {
        let hw = match &self.version {
            Ok(v) => v
                .hardware_name()
                .map_or_else(|| format!("hw {}", v.hardware()), str::to_owned),
            Err(_) => "unknown".to_owned(),
        };
        match self.work_mode.known() {
            Some(mode) => format!("ID {} – {hw}, {mode}", self.id),
            None => format!("ID {} – {hw}", self.id),
        }
    }
}

/// State of the scanner.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub enum ScanState {
    /// No scan was started yet.
    #[default]
    Idle,
    /// A scan is running.
    Running,
    /// The last scan completed.
    Finished,
    /// The last scan was cancelled by the user.
    Cancelled,
    /// The last scan ended because of an error (e.g. connection lost).
    Aborted(String),
}

/// What an outstanding request asks for.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Probe {
    Version(u16),
    WorkMode(u16),
    Enabled(u16),
}

impl Probe {
    fn command(self) -> Command {
        match self {
            Probe::Version(_) => Command::ReadVersion,
            Probe::WorkMode(_) => Command::ReadParam {
                code: code::SET_WORK_MODE,
                sub: None,
            },
            Probe::Enabled(_) => Command::ReadEnable,
        }
    }

    fn id(self) -> u16 {
        match self {
            Probe::Version(id) | Probe::WorkMode(id) | Probe::Enabled(id) => id,
        }
    }
}

#[derive(Debug, Clone, Copy)]
struct Outstanding {
    request_id: RequestId,
    probe: Probe,
    sent: Instant,
}

/// The bus scan state machine (see the module documentation).
#[derive(Debug, Default)]
pub struct Scanner {
    config: ScanConfig,
    state: ScanState,
    /// Next ID to probe (`u32` so that `MAX_MOTOR_ID + 1` is representable).
    next_id: u32,
    /// IDs whose probe has completed (answered or timed out).
    probed: u32,
    outstanding: Vec<Outstanding>,
    /// Found motors whose details still have to be requested.
    detail_queue: Vec<u16>,
    found: BTreeMap<u16, FoundMotor>,
    started: Option<Instant>,
    elapsed: Option<Duration>,
}

impl Scanner {
    /// Starts a new scan with `config` (sanitized), discarding previous results.
    /// The first batch is sent right away.
    pub fn start(&mut self, config: ScanConfig, now: Instant, sink: &mut impl RequestSink) {
        let config = config.sanitized();
        *self = Self {
            config,
            state: ScanState::Running,
            next_id: u32::from(config.from),
            started: Some(now),
            ..Self::default()
        };
        tracing::info!(from = config.from, to = config.to, "bus scan started");
        self.tick(now, sink);
    }

    /// Stops the scan; answers to its requests are ignored from now on. Results found so
    /// far are kept.
    pub fn cancel(&mut self, now: Instant) {
        if self.is_running() {
            self.end(ScanState::Cancelled, now);
        }
    }

    /// Sends the next batch or detail requests and finishes the scan when everything is
    /// done.
    pub fn tick(&mut self, now: Instant, sink: &mut impl RequestSink) {
        if !self.is_running() {
            return;
        }
        self.expire_lost_requests(now);
        for id in std::mem::take(&mut self.detail_queue) {
            self.send(Probe::WorkMode(id), now, sink);
            self.send(Probe::Enabled(id), now, sink);
        }
        let batch_done = !self
            .outstanding
            .iter()
            .any(|o| matches!(o.probe, Probe::Version(_)));
        if batch_done {
            let end = u32::from(self.config.to);
            let mut sent = 0;
            while self.next_id <= end && sent < self.config.batch_size {
                // `next_id <= to <= MAX_MOTOR_ID`, so it fits.
                let id = self.next_id as u16;
                self.send(Probe::Version(id), now, sink);
                self.next_id += 1;
                sent += 1;
            }
        }
        let all_sent = self.next_id > u32::from(self.config.to);
        if all_sent && self.outstanding.is_empty() && self.detail_queue.is_empty() {
            self.end(ScanState::Finished, now);
            tracing::info!(found = self.found.len(), "bus scan finished");
        }
    }

    /// Processes a worker event: answers to scan requests and connection loss.
    pub fn on_event(&mut self, event: &WorkerEvent, now: Instant) {
        if !self.is_running() {
            return;
        }
        match event {
            WorkerEvent::Response { request_id, result } => {
                self.on_response(*request_id, result, now);
            }
            WorkerEvent::Disconnected { .. } => {
                self.end(ScanState::Aborted("connection closed".into()), now);
            }
            _ => {}
        }
    }

    /// `true` while a scan runs.
    pub fn is_running(&self) -> bool {
        self.state == ScanState::Running
    }

    /// State of the current or last scan.
    pub fn state(&self) -> &ScanState {
        &self.state
    }

    /// Parameters of the current or last scan.
    pub fn config(&self) -> &ScanConfig {
        &self.config
    }

    /// Motors found by the current or last scan, ordered by ID.
    pub fn found(&self) -> impl Iterator<Item = &FoundMotor> + '_ {
        self.found.values()
    }

    /// The found motor with CAN ID `id`.
    pub fn motor(&self, id: u16) -> Option<&FoundMotor> {
        self.found.get(&id)
    }

    /// IDs of the found motors, ascending.
    pub fn found_ids(&self) -> Vec<u16> {
        self.found.keys().copied().collect()
    }

    /// Number of probed IDs (answered or timed out) and the size of the range.
    pub fn probed(&self) -> (u32, u32) {
        if self.state == ScanState::Idle {
            return (0, 0);
        }
        (self.probed, self.config.id_count())
    }

    /// Progress `0.0..=1.0`.
    pub fn progress(&self) -> f32 {
        match self.state {
            ScanState::Idle => 0.0,
            ScanState::Finished => 1.0,
            _ => {
                let (done, total) = self.probed();
                if total == 0 {
                    0.0
                } else {
                    done as f32 / total as f32
                }
            }
        }
    }

    /// Duration of the last scan once it ended, or the running time so far.
    pub fn elapsed(&self, now: Instant) -> Option<Duration> {
        self.elapsed
            .or_else(|| self.started.map(|s| now.saturating_duration_since(s)))
    }

    fn end(&mut self, state: ScanState, now: Instant) {
        self.state = state;
        self.outstanding.clear();
        self.detail_queue.clear();
        self.elapsed = self.started.map(|s| now.saturating_duration_since(s));
        // Details that were never answered stay `Pending` otherwise.
        for motor in self.found.values_mut() {
            if motor.work_mode == Detail::Pending {
                motor.work_mode = Detail::Failed("not read".into());
            }
            if motor.enabled == Detail::Pending {
                motor.enabled = Detail::Failed("not read".into());
            }
        }
    }

    fn send(&mut self, probe: Probe, now: Instant, sink: &mut impl RequestSink) {
        let request_id = sink.request(probe.id(), probe.command(), self.config.timeout());
        self.outstanding.push(Outstanding {
            request_id,
            probe,
            sent: now,
        });
    }

    fn on_response(
        &mut self,
        request_id: RequestId,
        result: &Result<Frame, RequestError>,
        now: Instant,
    ) {
        let Some(pos) = self
            .outstanding
            .iter()
            .position(|o| o.request_id == request_id)
        else {
            return;
        };
        let probe = self.outstanding.remove(pos).probe;
        if *result == Err(RequestError::NotConnected) {
            self.end(ScanState::Aborted("not connected".into()), now);
            return;
        }
        match probe {
            Probe::Version(id) => {
                self.probed += 1;
                if let Ok(frame) = result {
                    let version = match Response::decode(frame) {
                        Ok(Response::Version(v)) => Ok(v),
                        Ok(other) => Err(format!("unexpected answer: {other}")),
                        Err(e) => Err(format!("invalid answer {frame}: {e}")),
                    };
                    self.found.insert(id, FoundMotor::new(id, version));
                    self.detail_queue.push(id);
                }
            }
            Probe::WorkMode(id) => {
                let value = match result {
                    Ok(frame) => match Response::decode_param(frame) {
                        Ok(ParamValue::Value(Command::SetWorkMode(mode))) => Detail::Known(mode),
                        Ok(ParamValue::Unsupported(_)) => Detail::Failed("not readable".into()),
                        Ok(other) => Detail::Failed(format!("unexpected answer: {other}")),
                        Err(e) => Detail::Failed(e.to_string()),
                    },
                    Err(e) => Detail::Failed(e.to_string()),
                };
                if let Some(motor) = self.found.get_mut(&id) {
                    motor.work_mode = value;
                }
            }
            Probe::Enabled(id) => {
                let value = match result {
                    Ok(frame) => match Response::decode(frame) {
                        Ok(Response::Enabled(e)) => Detail::Known(e),
                        Ok(other) => Detail::Failed(format!("unexpected answer: {other}")),
                        Err(e) => Detail::Failed(e.to_string()),
                    },
                    Err(e) => Detail::Failed(e.to_string()),
                };
                if let Some(motor) = self.found.get_mut(&id) {
                    motor.enabled = value;
                }
            }
        }
    }

    /// Safety net: the worker always answers a request, so this only matters if an event
    /// got lost. Such probes count as "no answer".
    fn expire_lost_requests(&mut self, now: Instant) {
        let limit = self.config.timeout() + Duration::from_secs(1);
        let (lost, waiting): (Vec<_>, Vec<_>) = std::mem::take(&mut self.outstanding)
            .into_iter()
            .partition(|o| now.saturating_duration_since(o.sent) > limit);
        self.outstanding = waiting;
        for o in lost {
            self.on_lost(o.probe);
        }
    }

    fn on_lost(&mut self, probe: Probe) {
        match probe {
            Probe::Version(_) => self.probed += 1,
            Probe::WorkMode(id) => {
                if let Some(m) = self.found.get_mut(&id) {
                    m.work_mode = Detail::Failed("no answer".into());
                }
            }
            Probe::Enabled(id) => {
                if let Some(m) = self.found.get_mut(&id) {
                    m.enabled = Detail::Failed("no answer".into());
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Default)]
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

    fn config(from: u16, to: u16, batch_size: u16) -> ScanConfig {
        ScanConfig {
            from,
            to,
            batch_size,
            timeout_ms: 100,
        }
    }

    fn version_frame(id: u16, calibrated: bool) -> Frame {
        let cal_hw = (u8::from(calibrated) << 4) | 0x04;
        Frame::with_crc(id, &[0x40, cal_hw, 0x01, 0x02, 0x03, 0x20]).expect("valid frame")
    }

    fn respond(s: &mut Scanner, request_id: RequestId, result: Result<Frame, RequestError>) {
        s.on_event(
            &WorkerEvent::Response { request_id, result },
            Instant::now(),
        );
    }

    /// Answers every request in `sent`: version and details for `present` IDs, timeouts
    /// for the others.
    fn answer(s: &mut Scanner, sent: &[(RequestId, u16, Command)], present: &[u16]) {
        for &(rid, id, cmd) in sent {
            let result = if !present.contains(&id) {
                Err(RequestError::Timeout)
            } else {
                Ok(match cmd {
                    Command::ReadVersion => version_frame(id, id % 2 == 1),
                    Command::ReadParam { .. } => {
                        Frame::with_crc(id, &[0x82, 0x05]).expect("valid frame")
                    }
                    Command::ReadEnable => Frame::with_crc(id, &[0x3A, 0x01]).expect("valid"),
                    other => panic!("unexpected request {other:?}"),
                })
            };
            respond(s, rid, result);
        }
    }

    #[test]
    fn sends_batches_and_finds_motors() {
        let mut s = Scanner::default();
        let mut sink = FakeSink::default();
        let now = Instant::now();
        s.start(config(1, 10, 4), now, &mut sink);
        assert!(s.is_running());

        let batch = sink.take();
        let ids: Vec<u16> = batch.iter().map(|r| r.1).collect();
        assert_eq!(ids, [1, 2, 3, 4]);
        assert!(batch.iter().all(|r| r.2 == Command::ReadVersion));

        // The next batch waits for all answers of the current one.
        answer(&mut s, &batch[..3], &[1, 3]);
        s.tick(now, &mut sink);
        let details = sink.take();
        assert_eq!(details.len(), 4, "work mode + enable for IDs 1 and 3");
        assert_eq!(s.probed(), (3, 10));
        answer(&mut s, &details, &[1, 3]);
        answer(&mut s, &batch[3..], &[]);
        s.tick(now, &mut sink);
        let ids: Vec<u16> = sink.take().iter().map(|r| r.1).collect();
        assert_eq!(ids, [5, 6, 7, 8]);
        assert!((s.progress() - 0.4).abs() < 1e-6);
        assert_eq!(s.found_ids(), [1, 3]);

        let m = s.motor(1).expect("found");
        assert_eq!(m.work_mode, Detail::Known(WorkMode::SrVfoc));
        assert_eq!(m.enabled, Detail::Known(true));
        assert_eq!(m.calibrated(), Some(true));
        assert_eq!(s.motor(3).and_then(FoundMotor::calibrated), Some(true));
    }

    #[test]
    fn finishes_after_last_batch_and_details() {
        let mut s = Scanner::default();
        let mut sink = FakeSink::default();
        let now = Instant::now();
        s.start(config(1, 3, 8), now, &mut sink);
        let batch = sink.take();
        assert_eq!(batch.len(), 3);
        answer(&mut s, &batch, &[2]);
        s.tick(now, &mut sink);
        assert!(s.is_running(), "details of ID 2 are outstanding");
        let details = sink.take();
        answer(&mut s, &details, &[2]);
        s.tick(now, &mut sink);
        assert_eq!(s.state(), &ScanState::Finished);
        assert_eq!(s.progress(), 1.0);
        assert_eq!(s.found_ids(), [2]);
        assert!(sink.take().is_empty());
    }

    #[test]
    fn nothing_found() {
        let mut s = Scanner::default();
        let mut sink = FakeSink::default();
        let now = Instant::now();
        s.start(config(5, 6, 8), now, &mut sink);
        let batch = sink.take();
        answer(&mut s, &batch, &[]);
        s.tick(now, &mut sink);
        assert_eq!(s.state(), &ScanState::Finished);
        assert_eq!(s.found().count(), 0);
    }

    #[test]
    fn cancel_ignores_late_answers_and_keeps_results() {
        let mut s = Scanner::default();
        let mut sink = FakeSink::default();
        let now = Instant::now();
        s.start(config(1, 16, 2), now, &mut sink);
        let batch = sink.take();
        answer(&mut s, &batch[..1], &[1]);
        s.cancel(now);
        assert_eq!(s.state(), &ScanState::Cancelled);
        answer(&mut s, &batch[1..], &[2]);
        s.tick(now, &mut sink);
        assert!(sink.take().is_empty(), "nothing is sent after cancel");
        assert_eq!(s.found_ids(), [1]);
        let m = s.motor(1).expect("found");
        assert!(matches!(m.work_mode, Detail::Failed(_)));
    }

    #[test]
    fn disconnect_aborts() {
        let mut s = Scanner::default();
        let mut sink = FakeSink::default();
        s.start(config(1, 16, 8), Instant::now(), &mut sink);
        s.on_event(&WorkerEvent::Disconnected { reason: None }, Instant::now());
        assert!(matches!(s.state(), ScanState::Aborted(_)));
    }

    #[test]
    fn not_connected_answer_aborts() {
        let mut s = Scanner::default();
        let mut sink = FakeSink::default();
        s.start(config(1, 16, 8), Instant::now(), &mut sink);
        let (rid, ..) = sink.take()[0];
        respond(&mut s, rid, Err(RequestError::NotConnected));
        assert_eq!(s.state(), &ScanState::Aborted("not connected".into()));
    }

    #[test]
    fn invalid_version_answer_still_lists_the_motor() {
        let mut s = Scanner::default();
        let mut sink = FakeSink::default();
        s.start(config(7, 7, 8), Instant::now(), &mut sink);
        let (rid, ..) = sink.take()[0];
        let bad = Frame::new(7, &[0x40, 0x00]).expect("valid frame");
        respond(&mut s, rid, Ok(bad));
        assert!(s.motor(7).is_some_and(|m| m.version.is_err()));
    }

    #[test]
    fn lost_requests_expire() {
        let mut s = Scanner::default();
        let mut sink = FakeSink::default();
        let now = Instant::now();
        s.start(config(1, 2, 8), now, &mut sink);
        s.tick(now + Duration::from_secs(5), &mut sink);
        assert_eq!(s.state(), &ScanState::Finished);
        assert_eq!(s.probed(), (2, 2));
    }

    #[test]
    fn config_is_sanitized() {
        let c = ScanConfig {
            from: 0,
            to: 5000,
            batch_size: 0,
            timeout_ms: 1,
        }
        .sanitized();
        assert_eq!(
            (c.from, c.to, c.batch_size, c.timeout_ms),
            (1, 0x7FF, 1, 10)
        );
        let c = config(20, 10, 8).sanitized();
        assert_eq!((c.from, c.to), (20, 20));
        assert_eq!(ScanConfig::default().id_count(), 16);
        assert_eq!(
            ScanConfig::default().worst_case(),
            Duration::from_millis(200)
        );
    }

    #[test]
    fn full_range_is_probed() {
        let mut s = Scanner::default();
        let mut sink = FakeSink::default();
        let now = Instant::now();
        s.start(config(1, MAX_MOTOR_ID, 64), now, &mut sink);
        let mut total = 0;
        while s.is_running() {
            let batch = sink.take();
            total += batch.len();
            answer(&mut s, &batch, &[]);
            s.tick(now, &mut sink);
        }
        assert_eq!(total, usize::from(MAX_MOTOR_ID));
    }
}
