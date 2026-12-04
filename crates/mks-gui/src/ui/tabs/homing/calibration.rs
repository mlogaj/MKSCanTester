//! Encoder calibration (`80H`, manual 5.2.1).
//!
//! The manual: "The motor must be unloaded. It is recommended to calibrate it before
//! installing it into the machine." The motor turns by itself during calibration. The
//! answer is `0` (calibrating), later `1` (successful) or `2` (failed); the first answer
//! arrives as the request's [`WorkerEvent::Response`], the result as a plain
//! [`WorkerEvent::FrameRx`] with code `80H`. The manual defines no command to abort a
//! calibration.
//!
//! **Calibration can only be started with an explicit confirmation**: the only way to
//! obtain the [`Confirmed`] token that [`CalibrationTracker::start`] requires is
//! [`CalibrationDialog::confirm`], which succeeds only after the user ticked "the motor
//! is unloaded".

use std::time::{Duration, Instant};

use can_transport::Frame;
use mks_protocol::{CalibrationStatus, Command, Response, code};

use crate::motion::CommandSink;
use crate::worker::{RequestError, RequestId, WorkerEvent};

/// How long to wait for the first answer of `80H`.
pub const REPLY_TIMEOUT: Duration = Duration::from_millis(1000);
/// Without a result after this time the calibration is reported as failed.
pub const RESULT_TIMEOUT: Duration = Duration::from_secs(120);

/// Proof that the user confirmed the calibration in the dialog.
#[derive(Debug)]
pub struct Confirmed(());

/// The confirmation dialog's state.
#[derive(Debug, Default, Clone, PartialEq, Eq)]
pub struct CalibrationDialog {
    open: bool,
    /// "The motor is unloaded" check box.
    pub unloaded: bool,
}

impl CalibrationDialog {
    /// Opens the dialog with the check box cleared.
    pub fn open(&mut self) {
        self.open = true;
        self.unloaded = false;
    }

    /// `true` while the dialog is shown.
    pub fn is_open(&self) -> bool {
        self.open
    }

    /// `true` if the "Start calibration" button may be pressed.
    pub fn can_confirm(&self) -> bool {
        self.open && self.unloaded
    }

    /// The "Start calibration" button: closes the dialog and returns the token, but only
    /// when the dialog is open and the check box is ticked.
    pub fn confirm(&mut self) -> Option<Confirmed> {
        if !self.can_confirm() {
            return None;
        }
        self.cancel();
        Some(Confirmed(()))
    }

    /// Closes the dialog without starting.
    pub fn cancel(&mut self) {
        self.open = false;
        self.unloaded = false;
    }
}

/// State of a calibration.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum CalPhase {
    /// `80H` sent, waiting for the first answer.
    Sending,
    /// The motor reported "calibrating".
    Calibrating,
    /// Calibration successful.
    Success,
    /// Calibration failed, refused or no result.
    Failed(String),
}

impl CalPhase {
    /// `true` while the calibration is not finished.
    pub fn is_active(&self) -> bool {
        matches!(self, CalPhase::Sending | CalPhase::Calibrating)
    }

    /// Short label for the status display.
    pub fn label(&self) -> &'static str {
        match self {
            CalPhase::Sending => "sent (waiting for reply)",
            CalPhase::Calibrating => "calibrating",
            CalPhase::Success => "calibration successful",
            CalPhase::Failed(_) => "calibration failed",
        }
    }
}

/// One calibration run.
#[derive(Debug, Clone, PartialEq)]
pub struct CalRun {
    /// Target motor.
    pub motor_id: u16,
    /// Current state.
    pub phase: CalPhase,
    /// When `80H` was sent.
    pub started_at: Instant,
    /// When the run ended.
    pub ended_at: Option<Instant>,
    request: RequestId,
}

impl CalRun {
    /// Time since sending, frozen when the run ended.
    pub fn elapsed(&self, now: Instant) -> Duration {
        self.ended_at
            .unwrap_or(now)
            .saturating_duration_since(self.started_at)
    }

    fn finish(&mut self, phase: CalPhase, now: Instant) {
        self.phase = phase;
        self.ended_at = Some(now);
    }
}

/// Follows the most recent calibration.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct CalibrationTracker {
    current: Option<CalRun>,
}

impl CalibrationTracker {
    /// The tracked run (also when finished).
    pub fn current(&self) -> Option<&CalRun> {
        self.current.as_ref()
    }

    /// `true` while a calibration runs.
    pub fn is_active(&self) -> bool {
        self.current.as_ref().is_some_and(|r| r.phase.is_active())
    }

    /// Sends `80H` to `motor_id`; requires the dialog's confirmation.
    pub fn start(
        &mut self,
        _confirmed: Confirmed,
        sink: &mut impl CommandSink,
        motor_id: u16,
        now: Instant,
    ) {
        let request = sink.request(motor_id, Command::Calibrate, REPLY_TIMEOUT);
        self.current = Some(CalRun {
            motor_id,
            phase: CalPhase::Sending,
            started_at: now,
            ended_at: None,
            request,
        });
    }

    /// Fails the run when no result arrived within [`RESULT_TIMEOUT`]. Call once per frame.
    pub fn tick(&mut self, now: Instant) {
        if let Some(run) = self
            .current
            .as_mut()
            .filter(|r| r.phase.is_active() && r.elapsed(now) > RESULT_TIMEOUT)
        {
            run.finish(
                CalPhase::Failed(format!(
                    "no result within {} s - check the motor (3AH/F1H) and repeat",
                    RESULT_TIMEOUT.as_secs()
                )),
                now,
            );
        }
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
            WorkerEvent::FrameRx { frame, .. }
                if run.phase == CalPhase::Calibrating
                    && frame.id() == run.motor_id
                    && frame.data().first() == Some(&code::CALIBRATE) =>
            {
                apply_status(run, Response::decode(frame), now);
            }
            WorkerEvent::Disconnected { .. } => run.finish(
                CalPhase::Failed("connection closed - result unknown".into()),
                now,
            ),
            _ => {}
        }
    }
}

fn on_reply(run: &mut CalRun, result: &Result<Frame, RequestError>, now: Instant) {
    match result {
        Ok(frame) => apply_status(run, Response::decode(frame), now),
        Err(e) => run.finish(CalPhase::Failed(e.to_string()), now),
    }
}

fn apply_status(
    run: &mut CalRun,
    reply: Result<Response, mks_protocol::DecodeError>,
    now: Instant,
) {
    let first = run.phase == CalPhase::Sending;
    match reply {
        Ok(Response::Calibration(CalibrationStatus::Calibrating)) => {
            run.phase = CalPhase::Calibrating
        }
        Ok(Response::Calibration(CalibrationStatus::Success)) => run.finish(CalPhase::Success, now),
        Ok(Response::Calibration(CalibrationStatus::Failed)) => {
            let reason = if first {
                "motor refused (status 2: e.g. moving or already calibrating)"
            } else {
                "motor reported: calibration failed (is the motor unloaded and the magnet in place?)"
            };
            run.finish(CalPhase::Failed(reason.into()), now)
        }
        Ok(Response::Calibration(CalibrationStatus::Unknown(b))) => {
            run.finish(CalPhase::Failed(format!("unknown status {b}")), now)
        }
        Ok(other) => run.finish(CalPhase::Failed(format!("unexpected answer: {other}")), now),
        Err(e) => run.finish(CalPhase::Failed(format!("cannot decode answer: {e}")), now),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::motion::tests::FakeSink;

    fn answer(request_id: RequestId, data: &[u8]) -> WorkerEvent {
        WorkerEvent::Response {
            request_id,
            result: Ok(Frame::with_crc(1, data).expect("valid")),
        }
    }

    fn rx(data: &[u8]) -> WorkerEvent {
        WorkerEvent::FrameRx {
            frame: Frame::with_crc(1, data).expect("valid"),
            timestamp: Instant::now(),
        }
    }

    fn confirmed() -> Confirmed {
        let mut d = CalibrationDialog::default();
        d.open();
        d.unloaded = true;
        d.confirm().expect("confirmed")
    }

    #[test]
    fn dialog_requires_the_unloaded_check_box() {
        let mut d = CalibrationDialog::default();
        assert!(d.confirm().is_none(), "closed dialog");
        d.unloaded = true;
        assert!(d.confirm().is_none(), "closed dialog, even if ticked");
        d.open();
        assert!(!d.unloaded, "opening clears the check box");
        assert!(!d.can_confirm());
        assert!(d.confirm().is_none());
        assert!(d.is_open());
        d.unloaded = true;
        assert!(d.can_confirm());
        assert!(d.confirm().is_some());
        assert!(!d.is_open());
        assert!(d.confirm().is_none(), "one confirmation per opening");

        d.open();
        d.unloaded = true;
        d.cancel();
        assert!(!d.is_open() && d.confirm().is_none());
    }

    #[test]
    fn calibrating_then_success() {
        let mut sink = FakeSink::default();
        let mut t = CalibrationTracker::default();
        let now = Instant::now();
        t.start(confirmed(), &mut sink, 1, now);
        assert_eq!(sink.requested(), vec![Command::Calibrate]);
        let id = sink.requests[0].0;
        t.on_event(&rx(&[0x80, 0x01]), now);
        assert_eq!(t.current().expect("run").phase, CalPhase::Sending);
        t.on_event(&answer(id, &[0x80, 0x00]), now);
        assert_eq!(t.current().expect("run").phase, CalPhase::Calibrating);
        assert!(t.is_active());
        let later = now + Duration::from_secs(3);
        t.on_event(&rx(&[0x80, 0x01]), later);
        let run = t.current().expect("run");
        assert_eq!(run.phase, CalPhase::Success);
        assert_eq!(
            run.elapsed(later + Duration::from_secs(9)),
            Duration::from_secs(3)
        );
    }

    #[test]
    fn failures_and_timeout() {
        let mut sink = FakeSink::default();
        let mut t = CalibrationTracker::default();
        let now = Instant::now();
        t.start(confirmed(), &mut sink, 1, now);
        t.on_event(&answer(sink.requests[0].0, &[0x80, 0x02]), now);
        assert!(
            matches!(&t.current().expect("run").phase, CalPhase::Failed(r) if r.contains("refused"))
        );

        t.start(confirmed(), &mut sink, 1, now);
        t.on_event(&answer(sink.requests[1].0, &[0x80, 0x00]), now);
        t.on_event(&rx(&[0x80, 0x02]), now);
        assert!(
            matches!(&t.current().expect("run").phase, CalPhase::Failed(r) if r.contains("reported"))
        );

        t.start(confirmed(), &mut sink, 1, now);
        t.on_event(&answer(sink.requests[2].0, &[0x80, 0x00]), now);
        t.tick(now + Duration::from_secs(10));
        assert!(t.is_active());
        t.tick(now + RESULT_TIMEOUT + Duration::from_secs(1));
        assert!(!t.is_active());

        t.start(confirmed(), &mut sink, 1, now);
        t.on_event(
            &WorkerEvent::Response {
                request_id: sink.requests[3].0,
                result: Err(RequestError::Timeout),
            },
            now,
        );
        assert!(!t.is_active());
    }
}
