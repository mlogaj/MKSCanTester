//! Tracking of a go-home run (`91H`, manual 7.3.6).
//!
//! `91H` is answered twice: first `1` (starting) or `0` (failed), then `2` (complete)
//! or `0` (failed). The command is sent with [`crate::worker::WorkerHandle::request`],
//! so the first answer arrives as [`WorkerEvent::Response`]; the final one is a plain
//! [`WorkerEvent::FrameRx`] with the motor's CAN ID and code `91H`.
//!
//! The completion message can be switched off on the driver (`8CH`, "active" = 0), so
//! while a "return to zero" runs the tracker also polls the home status (`3BH`, manual
//! 5.1.8, `status2` = non-single-turn homing). A `3BH` result only counts after the
//! tracker has seen it report "homing" (0) for this run, so a stale "success" of an
//! earlier run cannot complete the new one.
//!
//! The manual defines no dedicated command to abort homing; the only motion-independent
//! stop is the emergency stop `F7H` (9.2.3). Any transmitted `F7H` to this motor (the
//! tab's Stop button, the global STOP / Esc, the communication-timeout stop) or a
//! disable (`F3H 00`) ends the run as "stopped".

use std::time::{Duration, Instant};

use can_transport::Frame;
use mks_protocol::{Command, GoHomeMode, GoHomeStatus, HomeState, Response, code};

use crate::motion::CommandSink;
use crate::worker::{RequestError, RequestId, WorkerEvent};

/// How long to wait for the first answer of `91H`.
pub const REPLY_TIMEOUT: Duration = Duration::from_millis(1000);
/// Interval of the `3BH` home status poll while homing.
pub const STATUS_POLL_INTERVAL: Duration = Duration::from_millis(500);

/// State of a go-home run.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum HomePhase {
    /// `91H` sent, waiting for the first answer.
    Sending,
    /// The motor reported "starting return to zero".
    Homing,
    /// Return to zero complete.
    Completed,
    /// Ended by an emergency stop or by disabling the motor.
    Stopped(String),
    /// Refused or failed.
    Failed(String),
}

impl HomePhase {
    /// `true` while the run is not finished.
    pub fn is_active(&self) -> bool {
        matches!(self, HomePhase::Sending | HomePhase::Homing)
    }

    /// Short label for the status display.
    pub fn label(&self) -> &'static str {
        match self {
            HomePhase::Sending => "started (waiting for reply)",
            HomePhase::Homing => "homing",
            HomePhase::Completed => "success",
            HomePhase::Stopped(_) => "stopped",
            HomePhase::Failed(_) => "failed",
        }
    }
}

/// One go-home run.
#[derive(Debug, Clone, PartialEq)]
pub struct HomeRun {
    /// Target motor.
    pub motor_id: u16,
    /// Execution method.
    pub mode: GoHomeMode,
    /// Current state.
    pub phase: HomePhase,
    /// When `91H` was sent.
    pub started_at: Instant,
    /// When the run reached a final state.
    pub ended_at: Option<Instant>,
    /// Last home status read with `3BH` during this run.
    pub home_status: Option<HomeState>,
    request: RequestId,
    status_request: Option<RequestId>,
    last_poll: Option<Instant>,
    seen_in_progress: bool,
}

impl HomeRun {
    /// Time since sending, frozen when the run ended.
    pub fn elapsed(&self, now: Instant) -> Duration {
        self.ended_at
            .unwrap_or(now)
            .saturating_duration_since(self.started_at)
    }

    fn finish(&mut self, phase: HomePhase, now: Instant) {
        self.phase = phase;
        self.ended_at = Some(now);
        self.status_request = None;
    }
}

/// Follows the most recent go-home run.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct HomeTracker {
    current: Option<HomeRun>,
}

impl HomeTracker {
    /// The tracked run (also when finished).
    pub fn current(&self) -> Option<&HomeRun> {
        self.current.as_ref()
    }

    /// `true` while homing is in progress.
    pub fn is_active(&self) -> bool {
        self.current.as_ref().is_some_and(|r| r.phase.is_active())
    }

    /// Forgets a finished run.
    pub fn clear(&mut self) {
        self.current = None;
    }

    /// Sends `91H` with `mode` to `motor_id` and starts tracking it.
    pub fn start(
        &mut self,
        sink: &mut impl CommandSink,
        motor_id: u16,
        mode: GoHomeMode,
        now: Instant,
    ) {
        let request = sink.request(motor_id, Command::GoHome(mode), REPLY_TIMEOUT);
        self.current = Some(HomeRun {
            motor_id,
            mode,
            phase: HomePhase::Sending,
            started_at: now,
            ended_at: None,
            home_status: None,
            request,
            status_request: None,
            last_poll: None,
            seen_in_progress: false,
        });
    }

    /// While a "return to zero" runs: requests the home status (`3BH`) every
    /// [`STATUS_POLL_INTERVAL`], see the module docs. Call once per frame.
    pub fn poll(&mut self, sink: &mut impl CommandSink, now: Instant) {
        let Some(run) = self.current.as_mut() else {
            return;
        };
        if run.phase != HomePhase::Homing
            || run.mode != GoHomeMode::Home
            || run.status_request.is_some()
            || run
                .last_poll
                .is_some_and(|t| now.saturating_duration_since(t) < STATUS_POLL_INTERVAL)
        {
            return;
        }
        run.last_poll = Some(now);
        run.status_request =
            Some(sink.request(run.motor_id, Command::ReadHomeStatus, REPLY_TIMEOUT));
    }

    /// Processes a worker event.
    pub fn on_event(&mut self, event: &WorkerEvent, now: Instant) {
        let Some(run) = self.current.as_mut().filter(|r| r.phase.is_active()) else {
            return;
        };
        match event {
            WorkerEvent::Response { request_id, result } if *request_id == run.request => {
                on_reply(run, result, now);
            }
            WorkerEvent::Response { request_id, result }
                if Some(*request_id) == run.status_request =>
            {
                run.status_request = None;
                if let Ok(frame) = result {
                    on_home_status(run, frame, now);
                }
            }
            WorkerEvent::FrameRx { frame, .. }
                if run.phase == HomePhase::Homing
                    && frame.id() == run.motor_id
                    && frame.data().first() == Some(&code::GO_HOME) =>
            {
                match Response::decode(frame) {
                    Ok(Response::GoHome(GoHomeStatus::Completed)) => {
                        run.finish(HomePhase::Completed, now)
                    }
                    Ok(Response::GoHome(GoHomeStatus::Failed)) => run.finish(
                        HomePhase::Failed("motor reported: failed to return to zero".into()),
                        now,
                    ),
                    _ => {}
                }
            }
            WorkerEvent::FrameTx { frame, .. } if frame.id() == run.motor_id || frame.id() == 0 => {
                match Command::decode(frame) {
                    Ok(Command::EmergencyStop { .. }) => {
                        run.finish(HomePhase::Stopped("emergency stop (F7H) sent".into()), now)
                    }
                    Ok(Command::Enable(false)) => {
                        run.finish(HomePhase::Stopped("motor disabled".into()), now)
                    }
                    _ => {}
                }
            }
            WorkerEvent::Disconnected { .. } => {
                run.finish(HomePhase::Failed("connection closed".into()), now)
            }
            _ => {}
        }
    }
}

fn on_reply(run: &mut HomeRun, result: &Result<Frame, RequestError>, now: Instant) {
    let frame = match result {
        Ok(frame) => frame,
        Err(e) => return run.finish(HomePhase::Failed(e.to_string()), now),
    };
    match Response::decode(frame) {
        Ok(Response::GoHome(GoHomeStatus::Started)) => run.phase = HomePhase::Homing,
        Ok(Response::GoHome(GoHomeStatus::Completed)) => run.finish(HomePhase::Completed, now),
        Ok(Response::GoHome(GoHomeStatus::Failed)) => run.finish(
            HomePhase::Failed(
                "motor refused (status 0: disabled, not in a bus work mode SR_*, homing speed \
                 0 or already moving)"
                    .into(),
            ),
            now,
        ),
        Ok(Response::GoHome(GoHomeStatus::Unknown(b))) => {
            run.finish(HomePhase::Failed(format!("unknown status {b}")), now)
        }
        Ok(other) => run.finish(
            HomePhase::Failed(format!("unexpected answer: {other}")),
            now,
        ),
        Err(e) => run.finish(HomePhase::Failed(format!("cannot decode answer: {e}")), now),
    }
}

fn on_home_status(run: &mut HomeRun, frame: &Frame, now: Instant) {
    let Ok(Response::HomeStatus {
        homing: Some(state),
        ..
    }) = Response::decode(frame)
    else {
        return;
    };
    run.home_status = Some(state);
    match state {
        HomeState::InProgress => run.seen_in_progress = true,
        HomeState::Success if run.seen_in_progress => run.finish(HomePhase::Completed, now),
        HomeState::Failed if run.seen_in_progress => run.finish(
            HomePhase::Failed("home status (3BH) reports: go back to zero fail".into()),
            now,
        ),
        _ => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::motion::tests::FakeSink;

    fn frame(id: u16, data: &[u8]) -> Frame {
        Frame::with_crc(id, data).expect("valid")
    }

    fn answer(request_id: RequestId, data: &[u8]) -> WorkerEvent {
        WorkerEvent::Response {
            request_id,
            result: Ok(frame(1, data)),
        }
    }

    fn rx(id: u16, data: &[u8]) -> WorkerEvent {
        WorkerEvent::FrameRx {
            frame: frame(id, data),
            timestamp: Instant::now(),
        }
    }

    fn tx(id: u16, command: Command) -> WorkerEvent {
        WorkerEvent::FrameTx {
            frame: command.encode(id).expect("valid"),
            timestamp: Instant::now(),
        }
    }

    fn started() -> (HomeTracker, FakeSink, Instant) {
        let mut sink = FakeSink::default();
        let mut t = HomeTracker::default();
        let now = Instant::now();
        t.start(&mut sink, 1, GoHomeMode::Home, now);
        assert_eq!(sink.requested(), vec![Command::GoHome(GoHomeMode::Home)]);
        let id = sink.requests[0].0;
        // A completion frame before the first answer is not taken for it.
        t.on_event(&rx(1, &[0x91, 0x02]), now);
        assert_eq!(
            t.current().map(|r| r.phase.clone()),
            Some(HomePhase::Sending)
        );
        t.on_event(&answer(id, &[0x91, 0x01]), now);
        assert_eq!(
            t.current().map(|r| r.phase.clone()),
            Some(HomePhase::Homing)
        );
        (t, sink, now)
    }

    fn phase(t: &HomeTracker) -> HomePhase {
        t.current().expect("run").phase.clone()
    }

    #[test]
    fn started_then_completed() {
        let (mut t, _, now) = started();
        assert!(t.is_active());
        // Other motors and codes are ignored.
        t.on_event(&rx(2, &[0x91, 0x02]), now);
        t.on_event(&rx(1, &[0xF5, 0x02]), now);
        assert_eq!(phase(&t), HomePhase::Homing);
        let later = now + Duration::from_secs(2);
        t.on_event(&rx(1, &[0x91, 0x02]), later);
        assert_eq!(phase(&t), HomePhase::Completed);
        assert!(!t.is_active());
        assert_eq!(
            t.current()
                .expect("run")
                .elapsed(later + Duration::from_secs(5)),
            Duration::from_secs(2)
        );
    }

    #[test]
    fn refused_and_failed() {
        let mut sink = FakeSink::default();
        let mut t = HomeTracker::default();
        let now = Instant::now();
        t.start(&mut sink, 1, GoHomeMode::Home, now);
        t.on_event(&answer(sink.requests[0].0, &[0x91, 0x00]), now);
        assert!(matches!(phase(&t), HomePhase::Failed(r) if r.contains("refused")));

        let (mut t, _, now) = started();
        t.on_event(&rx(1, &[0x91, 0x00]), now);
        assert!(matches!(phase(&t), HomePhase::Failed(_)));

        let mut t = HomeTracker::default();
        t.start(&mut sink, 1, GoHomeMode::Home, now);
        let id = sink.requests.last().expect("sent").0;
        t.on_event(
            &WorkerEvent::Response {
                request_id: id,
                result: Err(RequestError::Timeout),
            },
            now,
        );
        assert_eq!(phase(&t), HomePhase::Failed("no reply (timeout)".into()));
    }

    #[test]
    fn emergency_stop_and_disable_stop_the_run() {
        let (mut t, _, now) = started();
        t.on_event(&tx(2, Command::EmergencyStop { priority: false }), now);
        assert_eq!(phase(&t), HomePhase::Homing, "other motor");
        t.on_event(&tx(1, Command::EmergencyStop { priority: false }), now);
        assert!(matches!(phase(&t), HomePhase::Stopped(_)));
        // Later frames do not change a finished run.
        t.on_event(&rx(1, &[0x91, 0x02]), now);
        assert!(matches!(phase(&t), HomePhase::Stopped(_)));

        let (mut t, _, now) = started();
        t.on_event(&tx(0, Command::EmergencyStop { priority: true }), now);
        assert!(matches!(phase(&t), HomePhase::Stopped(_)), "broadcast");

        let (mut t, _, now) = started();
        t.on_event(&tx(1, Command::Enable(false)), now);
        assert_eq!(phase(&t), HomePhase::Stopped("motor disabled".into()));

        let (mut t, _, now) = started();
        t.on_event(&WorkerEvent::Disconnected { reason: None }, now);
        assert!(matches!(phase(&t), HomePhase::Failed(_)));
    }

    #[test]
    fn home_status_poll_completes_without_completion_message() {
        let (mut t, mut sink, now) = started();
        t.poll(&mut sink, now);
        assert_eq!(sink.requested().last(), Some(&Command::ReadHomeStatus));
        let n = sink.requests.len();
        // No second poll while one is outstanding or before the interval.
        t.poll(&mut sink, now + STATUS_POLL_INTERVAL * 2);
        assert_eq!(sink.requests.len(), n);
        let id = sink.requests[n - 1].0;

        // A stale "success" before "homing" was seen does not count.
        t.on_event(&answer(id, &[0x3B, 0x02, 0x01]), now);
        assert_eq!(phase(&t), HomePhase::Homing);
        t.poll(&mut sink, now + Duration::from_millis(100));
        assert_eq!(sink.requests.len(), n, "interval not over");

        let t1 = now + STATUS_POLL_INTERVAL;
        t.poll(&mut sink, t1);
        let id = sink.requests.last().expect("polled").0;
        t.on_event(&answer(id, &[0x3B, 0x02, 0x00]), t1);
        assert_eq!(
            t.current().expect("run").home_status,
            Some(HomeState::InProgress)
        );

        let t2 = t1 + STATUS_POLL_INTERVAL;
        t.poll(&mut sink, t2);
        let id = sink.requests.last().expect("polled").0;
        t.on_event(&answer(id, &[0x3B, 0x02, 0x01]), t2);
        assert_eq!(phase(&t), HomePhase::Completed);
    }

    #[test]
    fn coordinate_zeroing_is_not_polled() {
        let mut sink = FakeSink::default();
        let mut t = HomeTracker::default();
        let now = Instant::now();
        t.start(&mut sink, 1, GoHomeMode::CoordinateZero, now);
        t.on_event(&answer(sink.requests[0].0, &[0x91, 0x01]), now);
        t.poll(&mut sink, now);
        assert_eq!(sink.requests.len(), 1);
        t.on_event(&rx(1, &[0x91, 0x02]), now);
        assert_eq!(phase(&t), HomePhase::Completed);
    }
}
