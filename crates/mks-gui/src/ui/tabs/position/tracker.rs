//! Completion tracking of one position move.
//!
//! A position command (`F4H`/`F5H`/`FDH`/`FEH`) is answered twice (manual 11.x):
//! first `1` (started) or `0` (failed), and when the target is reached `2` (completed)
//! – or `0`/`3` (failed / stopped by the end limit). The move command is sent with
//! [`crate::worker::WorkerHandle::request`], so the first answer arrives as
//! [`WorkerEvent::Response`]; the worker matches only one reply per request, so the
//! final answer is taken from the following [`WorkerEvent::FrameRx`] with the same CAN
//! ID and command code.
//!
//! A stop (same command, speed 0, manual 11.x.2) is answered `1` (decelerating) and
//! later `2`, or `2` at once if the motor was already standing still; the original move
//! gets no own completion then. An emergency stop (`F7H`) or disabling the motor
//! (`F3H 00`) aborts the move without any motion reply, so the tracker watches the
//! transmitted frames for those.
//!
//! The tracker is self-contained (no UI); it can be replaced by the shared motion helper
//! of the Control tab (#9) later.

use std::time::{Duration, Instant};

use can_transport::Frame;
use mks_protocol::{Command, MotionStatus, Response};

use crate::worker::{RequestError, RequestId, WorkerEvent};

/// How long to wait for the first answer ("started") of a move or stop command.
pub const REPLY_TIMEOUT: Duration = Duration::from_millis(1000);

/// State of the tracked move.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum MovePhase {
    /// Command sent, waiting for the first answer.
    Sending,
    /// The motor reported "started" and is moving.
    Running,
    /// A stop was sent; waiting for the motor to report standstill.
    Stopping,
    /// The target was reached.
    Completed,
    /// Stopped before reaching the target (stop command or emergency stop).
    Stopped(String),
    /// The move (or its stop) failed.
    Failed(String),
}

impl MovePhase {
    /// `true` while the move is not finished.
    pub fn is_active(&self) -> bool {
        matches!(
            self,
            MovePhase::Sending | MovePhase::Running | MovePhase::Stopping
        )
    }

    /// Short label for the status display.
    pub fn label(&self) -> &'static str {
        match self {
            MovePhase::Sending => "started (waiting for reply)",
            MovePhase::Running => "running",
            MovePhase::Stopping => "stopping",
            MovePhase::Completed => "completed",
            MovePhase::Stopped(_) => "stopped",
            MovePhase::Failed(_) => "failed",
        }
    }
}

/// One tracked move.
#[derive(Debug, Clone, PartialEq)]
pub struct TrackedMove {
    /// Target motor.
    pub motor_id: u16,
    /// The move command.
    pub command: Command,
    /// Expected final position in encoder counts, if known.
    pub target_counts: Option<i64>,
    /// Current state.
    pub phase: MovePhase,
    /// When the command was sent.
    pub started_at: Instant,
    /// When the move reached a final state.
    pub ended_at: Option<Instant>,
    move_request: RequestId,
    stop_request: Option<RequestId>,
}

impl TrackedMove {
    /// Command code of the move (`F4H`, `F5H`, `FDH` or `FEH`).
    pub fn code(&self) -> u8 {
        self.command.code()
    }

    /// Time since sending, frozen when the move ended.
    pub fn elapsed(&self, now: Instant) -> Duration {
        self.ended_at
            .unwrap_or(now)
            .saturating_duration_since(self.started_at)
    }

    fn finish(&mut self, phase: MovePhase, now: Instant) {
        self.phase = phase;
        self.ended_at = Some(now);
    }

    fn is_own_frame(&self, frame: &Frame) -> bool {
        frame.id() == self.motor_id && frame.data().first() == Some(&self.code())
    }

    /// `true` if a transmitted frame addresses this motor (directly or broadcast).
    fn addresses_motor(&self, frame: &Frame) -> bool {
        frame.id() == self.motor_id || frame.id() == 0
    }
}

/// Follows the most recent move from "sent" to a final state.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct MoveTracker {
    current: Option<TrackedMove>,
}

impl MoveTracker {
    /// The tracked move (the last one, also when finished).
    pub fn current(&self) -> Option<&TrackedMove> {
        self.current.as_ref()
    }

    /// `true` while a move is in progress.
    pub fn is_active(&self) -> bool {
        self.current.as_ref().is_some_and(|m| m.phase.is_active())
    }

    /// Starts tracking `command`, sent to `motor_id` as request `request_id`.
    pub fn start(
        &mut self,
        motor_id: u16,
        command: Command,
        request_id: RequestId,
        target_counts: Option<i64>,
        now: Instant,
    ) {
        self.current = Some(TrackedMove {
            motor_id,
            command,
            target_counts,
            phase: MovePhase::Sending,
            started_at: now,
            ended_at: None,
            move_request: request_id,
            stop_request: None,
        });
    }

    /// Records that the stop command was sent as request `request_id`.
    pub fn stop_sent(&mut self, request_id: RequestId) {
        if let Some(m) = self.current.as_mut().filter(|m| m.phase.is_active()) {
            m.phase = MovePhase::Stopping;
            m.stop_request = Some(request_id);
        }
    }

    /// Forgets the finished move (e.g. when another motor was selected).
    pub fn clear(&mut self) {
        self.current = None;
    }

    /// Processes a worker event.
    pub fn on_event(&mut self, event: &WorkerEvent, now: Instant) {
        let Some(m) = self.current.as_mut().filter(|m| m.phase.is_active()) else {
            return;
        };
        match event {
            WorkerEvent::Response { request_id, result } => {
                if *request_id == m.move_request {
                    on_move_reply(m, result, now);
                } else if Some(*request_id) == m.stop_request {
                    on_stop_reply(m, result, now);
                }
            }
            WorkerEvent::FrameRx { frame, .. } => on_frame_rx(m, frame, now),
            WorkerEvent::FrameTx { frame, .. } => on_frame_tx(m, frame, now),
            WorkerEvent::Disconnected { .. } => {
                m.finish(MovePhase::Failed("connection closed".into()), now);
            }
            WorkerEvent::Connected(_) | WorkerEvent::Error { .. } => {}
        }
    }
}

/// Decodes a motion status reply of `code`; `None` for anything else.
fn motion_status(frame: &Frame, code: u8) -> Option<MotionStatus> {
    match Response::decode(frame) {
        Ok(Response::Motion { code: c, status }) if c == code => Some(status),
        _ => None,
    }
}

fn on_move_reply(m: &mut TrackedMove, result: &Result<Frame, RequestError>, now: Instant) {
    let frame = match result {
        Ok(frame) => frame,
        Err(e) => return m.finish(MovePhase::Failed(e.to_string()), now),
    };
    let stopping = m.phase == MovePhase::Stopping;
    match motion_status(frame, m.code()) {
        Some(MotionStatus::Started) | Some(MotionStatus::SyncReceived) => {
            if !stopping {
                m.phase = MovePhase::Running;
            }
        }
        Some(MotionStatus::Completed) => m.finish(MovePhase::Completed, now),
        Some(MotionStatus::Failed) => m.finish(
            MovePhase::Failed(
                "motor refused the move (status 0: disabled, stalled, limit or not in a bus \
                 work mode)"
                    .into(),
            ),
            now,
        ),
        Some(MotionStatus::EndLimitStopped) => {
            m.finish(MovePhase::Failed("stopped by the end limit".into()), now)
        }
        Some(MotionStatus::Unknown(b)) => {
            m.finish(MovePhase::Failed(format!("unknown status {b}")), now)
        }
        None => m.finish(
            MovePhase::Failed(format!("unexpected reply {:02X?}", frame.data())),
            now,
        ),
    }
}

fn on_stop_reply(m: &mut TrackedMove, result: &Result<Frame, RequestError>, now: Instant) {
    let frame = match result {
        Ok(frame) => frame,
        Err(e) => return m.finish(MovePhase::Failed(format!("stop command: {e}")), now),
    };
    match motion_status(frame, m.code()) {
        Some(MotionStatus::Completed) => {
            m.finish(MovePhase::Stopped("stopped by the Stop button".into()), now)
        }
        Some(MotionStatus::Failed) => m.finish(
            MovePhase::Failed("motor refused the stop command".into()),
            now,
        ),
        // Decelerating; the completion follows as a plain frame.
        _ => {}
    }
}

fn on_frame_rx(m: &mut TrackedMove, frame: &Frame, now: Instant) {
    // While sending, the first reply is handled through the request's response (it is
    // reported as `FrameRx` right before the `Response`).
    if m.phase == MovePhase::Sending || !m.is_own_frame(frame) {
        return;
    }
    let stopping = m.phase == MovePhase::Stopping;
    match motion_status(frame, m.code()) {
        Some(MotionStatus::Completed) if stopping => {
            m.finish(MovePhase::Stopped("stopped by the Stop button".into()), now)
        }
        Some(MotionStatus::Completed) => m.finish(MovePhase::Completed, now),
        Some(MotionStatus::Failed) if stopping => {
            m.finish(MovePhase::Failed("stop failed (status 0)".into()), now)
        }
        Some(MotionStatus::Failed) => m.finish(
            MovePhase::Failed("motor reported a failure during the move (status 0)".into()),
            now,
        ),
        Some(MotionStatus::EndLimitStopped) => {
            m.finish(MovePhase::Failed("stopped by the end limit".into()), now)
        }
        _ => {}
    }
}

fn on_frame_tx(m: &mut TrackedMove, frame: &Frame, now: Instant) {
    if !m.addresses_motor(frame) {
        return;
    }
    match Command::decode(frame) {
        Ok(Command::EmergencyStop { .. }) => {
            m.finish(MovePhase::Stopped("emergency stop (F7) sent".into()), now)
        }
        Ok(Command::Enable(false)) => m.finish(
            MovePhase::Failed("motor disabled during the move".into()),
            now,
        ),
        _ => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const ID: u16 = 1;
    const MOVE: Command = Command::MoveRelativeAxis {
        speed: 600,
        acc: 2,
        delta: 0x4000,
    };

    fn motion(code: u8, status: u8) -> Frame {
        Frame::with_crc(ID, &[code, status]).expect("valid frame")
    }

    fn rx(frame: Frame) -> WorkerEvent {
        WorkerEvent::FrameRx {
            frame,
            timestamp: Instant::now(),
        }
    }

    fn tx(command: Command) -> WorkerEvent {
        WorkerEvent::FrameTx {
            frame: command.encode(ID).expect("valid"),
            timestamp: Instant::now(),
        }
    }

    fn response(request_id: RequestId, result: Result<Frame, RequestError>) -> WorkerEvent {
        WorkerEvent::Response { request_id, result }
    }

    fn started() -> (MoveTracker, Instant) {
        let now = Instant::now();
        let mut t = MoveTracker::default();
        t.start(ID, MOVE, 7, Some(0x4000), now);
        assert_eq!(t.current().map(|m| &m.phase), Some(&MovePhase::Sending));
        assert!(t.is_active());
        (t, now)
    }

    fn phase(t: &MoveTracker) -> MovePhase {
        t.current().expect("tracked").phase.clone()
    }

    /// Feeds the events exactly as the worker reports a reply to a request.
    fn reply(t: &mut MoveTracker, request_id: RequestId, frame: Frame, now: Instant) {
        t.on_event(&rx(frame), now);
        t.on_event(&response(request_id, Ok(frame)), now);
    }

    #[test]
    fn started_then_completed() {
        let (mut t, t0) = started();
        reply(&mut t, 7, motion(0xF4, 1), t0);
        assert_eq!(phase(&t), MovePhase::Running);
        // Replies of other motors or commands are ignored.
        t.on_event(&rx(Frame::with_crc(2, &[0xF4, 2]).expect("frame")), t0);
        t.on_event(&rx(motion(0xFD, 2)), t0);
        t.on_event(&response(99, Ok(motion(0xF4, 2))), t0);
        assert_eq!(phase(&t), MovePhase::Running);

        let t1 = t0 + Duration::from_millis(1500);
        t.on_event(&rx(motion(0xF4, 2)), t1);
        assert_eq!(phase(&t), MovePhase::Completed);
        assert!(!t.is_active());
        let m = t.current().expect("tracked");
        assert_eq!(
            m.elapsed(t1 + Duration::from_secs(9)),
            Duration::from_millis(1500)
        );
        // Later frames do not change a finished move.
        t.on_event(&rx(motion(0xF4, 0)), t1);
        assert_eq!(phase(&t), MovePhase::Completed);
    }

    #[test]
    fn refused_and_timeout() {
        let (mut t, now) = started();
        reply(&mut t, 7, motion(0xF4, 0), now);
        assert!(matches!(phase(&t), MovePhase::Failed(r) if r.contains("refused")));

        let (mut t, now) = started();
        t.on_event(&response(7, Err(RequestError::Timeout)), now);
        assert!(matches!(phase(&t), MovePhase::Failed(r) if r.contains("timeout")));
    }

    #[test]
    fn failure_and_end_limit_during_move() {
        let (mut t, now) = started();
        reply(&mut t, 7, motion(0xF4, 1), now);
        t.on_event(&rx(motion(0xF4, 0)), now);
        assert!(matches!(phase(&t), MovePhase::Failed(_)));

        let (mut t, now) = started();
        reply(&mut t, 7, motion(0xF4, 1), now);
        t.on_event(&rx(motion(0xF4, 3)), now);
        assert!(matches!(phase(&t), MovePhase::Failed(r) if r.contains("end limit")));
    }

    #[test]
    fn stop_with_deceleration() {
        let (mut t, now) = started();
        reply(&mut t, 7, motion(0xF4, 1), now);
        t.stop_sent(8);
        assert_eq!(phase(&t), MovePhase::Stopping);
        reply(&mut t, 8, motion(0xF4, 1), now);
        assert_eq!(phase(&t), MovePhase::Stopping);
        t.on_event(&rx(motion(0xF4, 2)), now);
        assert!(matches!(phase(&t), MovePhase::Stopped(_)));
    }

    #[test]
    fn stop_when_already_standing() {
        let (mut t, now) = started();
        reply(&mut t, 7, motion(0xF4, 1), now);
        t.stop_sent(8);
        reply(&mut t, 8, motion(0xF4, 2), now);
        assert!(matches!(phase(&t), MovePhase::Stopped(_)));
    }

    #[test]
    fn stop_before_the_started_reply() {
        let (mut t, now) = started();
        t.stop_sent(8);
        reply(&mut t, 7, motion(0xF4, 1), now);
        assert_eq!(phase(&t), MovePhase::Stopping);
        reply(&mut t, 8, motion(0xF4, 1), now);
        t.on_event(&rx(motion(0xF4, 2)), now);
        assert!(matches!(phase(&t), MovePhase::Stopped(_)));
    }

    #[test]
    fn stop_refused_or_unanswered() {
        let (mut t, now) = started();
        reply(&mut t, 7, motion(0xF4, 1), now);
        t.stop_sent(8);
        reply(&mut t, 8, motion(0xF4, 0), now);
        assert!(matches!(phase(&t), MovePhase::Failed(_)));

        let (mut t, now) = started();
        reply(&mut t, 7, motion(0xF4, 1), now);
        t.stop_sent(8);
        t.on_event(&response(8, Err(RequestError::Timeout)), now);
        assert!(matches!(phase(&t), MovePhase::Failed(r) if r.starts_with("stop command")));
    }

    #[test]
    fn emergency_stop_disable_and_disconnect_end_the_move() {
        let (mut t, now) = started();
        reply(&mut t, 7, motion(0xF4, 1), now);
        t.on_event(&tx(Command::ReadMotorStatus), now);
        assert_eq!(phase(&t), MovePhase::Running);
        t.on_event(&tx(Command::EmergencyStop { priority: false }), now);
        assert!(matches!(phase(&t), MovePhase::Stopped(r) if r.contains("F7")));

        let (mut t, now) = started();
        reply(&mut t, 7, motion(0xF4, 1), now);
        t.on_event(&tx(Command::Enable(false)), now);
        assert!(matches!(phase(&t), MovePhase::Failed(r) if r.contains("disabled")));

        let (mut t, now) = started();
        t.on_event(&WorkerEvent::Disconnected { reason: None }, now);
        assert!(matches!(phase(&t), MovePhase::Failed(_)));
        assert!(t.current().is_some_and(|m| m.ended_at.is_some()));
    }

    #[test]
    fn new_move_replaces_finished_one() {
        let (mut t, now) = started();
        reply(&mut t, 7, motion(0xF4, 1), now);
        t.on_event(&rx(motion(0xF4, 2)), now);
        t.start(ID, MOVE, 9, None, now);
        assert_eq!(phase(&t), MovePhase::Sending);
        // The old request ID no longer matches.
        t.on_event(&response(7, Ok(motion(0xF4, 0))), now);
        assert_eq!(phase(&t), MovePhase::Sending);
        t.clear();
        assert!(t.current().is_none());
    }
}
