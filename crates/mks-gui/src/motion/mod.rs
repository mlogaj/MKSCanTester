//! Motion commands shared by the motion tabs (Control #9, Position #10).
//!
//! # Building commands
//!
//! [`speed_mode`], [`stop_speed_mode`], [`enable`] build [`Command`]s with the limits of
//! the manual (V1.0.9) applied: speed `0..=MAX_SPEED_RPM`, additionally capped by the
//! user's soft speed limit ([`SpeedLimit`], from [`MotionSettings`]). Note the manual's
//! semantics: a motion command with speed 0 is the *stop* command, decelerating with
//! `acc` (`acc = 0` stops immediately); see [`acc_ramp_rpm_per_s`] for what `acc` means.
//!
//! # Sending and tracking
//!
//! [`MotionTracker::send`] sends a command through a [`CommandSink`] (the
//! [`WorkerHandle`] in the application, a fake in tests) as a request and keeps the
//! state of the **last** command sent through it. Feed every [`WorkerEvent`] to
//! [`MotionTracker::on_event`]: the first reply is matched by request ID, later status
//! frames of a motion command (e.g. "completed" after "started") are picked up from the
//! received frames. [`TrackedCommand::describe`] gives a user-facing text such as
//! "started", "completed" or "failed: motor disabled or not in bus mode (SR_…)".
//!
//! Motion is only accepted in a bus work mode (`SR_OPEN`/`SR_CLOSE`/`SR_vFOC`) with the
//! motor enabled; otherwise the motor answers status 0 (failed), which the tracker
//! reports as [`Outcome::Motion`]`(MotionStatus::Failed)` with that explanation.
//!
//! # Jog
//!
//! [`jog`] holds the press-and-hold jog state machine (see its docs for the stop rules).

use std::time::{Duration, Instant};

use mks_protocol::{
    AckStatus, Command, Direction, MAX_SPEED_RPM, MotionStatus, ParamValue, Response, WorkMode,
    code,
};
use serde::{Deserialize, Serialize};

use crate::worker::{RequestError, RequestId, WorkerEvent, WorkerHandle};

pub mod jog;

/// How long to wait for the first answer to a motion/enable command.
pub const REPLY_TIMEOUT: Duration = Duration::from_millis(500);

/// Default soft speed limit in rpm.
pub const DEFAULT_SOFT_LIMIT_RPM: u16 = 1000;

/// Something that can send commands to motors: the [`WorkerHandle`], or a fake in tests.
pub trait CommandSink {
    /// Sends `command` to motor `id` without waiting for an answer.
    fn send_command(&mut self, id: u16, command: Command);
    /// Sends `command` to motor `id`; the first reply arrives as
    /// [`WorkerEvent::Response`] with the returned ID.
    fn request(&mut self, id: u16, command: Command, timeout: Duration) -> RequestId;
}

impl CommandSink for WorkerHandle {
    fn send_command(&mut self, id: u16, command: Command) {
        self.send(crate::worker::WorkerCommand::Send { id, command });
    }

    fn request(&mut self, id: u16, command: Command, timeout: Duration) -> RequestId {
        WorkerHandle::request(self, id, command, timeout)
    }
}

/// Rotation direction as stored in the settings (serde-friendly [`Direction`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
pub enum Rotation {
    /// Clockwise.
    #[default]
    Cw,
    /// Counter-clockwise.
    Ccw,
}

impl Rotation {
    /// Short label (`CW` / `CCW`).
    pub fn label(self) -> &'static str {
        match self {
            Rotation::Cw => "CW",
            Rotation::Ccw => "CCW",
        }
    }
}

impl From<Rotation> for Direction {
    fn from(r: Rotation) -> Self {
        match r {
            Rotation::Cw => Direction::Cw,
            Rotation::Ccw => Direction::Ccw,
        }
    }
}

impl From<Direction> for Rotation {
    fn from(d: Direction) -> Self {
        match d {
            Direction::Cw => Rotation::Cw,
            Direction::Ccw => Rotation::Ccw,
        }
    }
}

/// Persisted motion parameters (part of [`crate::settings::Settings`]).
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct MotionSettings {
    /// Apply [`MotionSettings::soft_limit_rpm`] to all motion commands.
    pub soft_limit_enabled: bool,
    /// User-defined maximum speed in rpm (`1..=MAX_SPEED_RPM`).
    pub soft_limit_rpm: u16,
    /// Speed-mode speed in rpm.
    pub speed_rpm: u16,
    /// Speed-mode acceleration (0–255, see [`acc_ramp_rpm_per_s`]).
    pub speed_acc: u8,
    /// Speed-mode direction.
    pub speed_dir: Rotation,
    /// Jog speed in rpm.
    pub jog_speed_rpm: u16,
    /// Jog acceleration, also used to decelerate when the jog stops.
    pub jog_acc: u8,
}

impl Default for MotionSettings {
    fn default() -> Self {
        Self {
            soft_limit_enabled: true,
            soft_limit_rpm: DEFAULT_SOFT_LIMIT_RPM,
            speed_rpm: 300,
            speed_acc: 200,
            speed_dir: Rotation::Cw,
            jog_speed_rpm: 60,
            jog_acc: 220,
        }
    }
}

impl MotionSettings {
    /// The speed limit currently in force.
    pub fn limit(&self) -> SpeedLimit {
        if self.soft_limit_enabled {
            SpeedLimit::new(self.soft_limit_rpm)
        } else {
            SpeedLimit::default()
        }
    }

    /// Replaces out-of-range values (after loading older/edited settings).
    pub fn sanitized(mut self) -> Self {
        self.soft_limit_rpm = self.soft_limit_rpm.clamp(1, MAX_SPEED_RPM);
        let limit = self.limit();
        self.speed_rpm = limit.clamp(self.speed_rpm);
        self.jog_speed_rpm = limit.clamp(self.jog_speed_rpm);
        self
    }
}

/// Maximum commanded speed: the manual's [`MAX_SPEED_RPM`] or a lower soft limit.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SpeedLimit {
    max_rpm: u16,
}

impl Default for SpeedLimit {
    /// No soft limit: [`MAX_SPEED_RPM`].
    fn default() -> Self {
        Self {
            max_rpm: MAX_SPEED_RPM,
        }
    }
}

impl SpeedLimit {
    /// A limit of `max_rpm`, itself capped to `1..=MAX_SPEED_RPM`.
    pub fn new(max_rpm: u16) -> Self {
        Self {
            max_rpm: max_rpm.clamp(1, MAX_SPEED_RPM),
        }
    }

    /// The highest allowed speed in rpm.
    pub fn max_rpm(self) -> u16 {
        self.max_rpm
    }

    /// `rpm` limited to `0..=max_rpm`.
    pub fn clamp(self, rpm: u16) -> u16 {
        rpm.min(self.max_rpm)
    }
}

/// Acceleration in rpm/s for the `acc` parameter (manual 9.1): the speed changes by
/// 1 rpm every `(256 - acc) × 50 µs`. `acc = 0` means no ramp (`None`, immediate).
pub fn acc_ramp_rpm_per_s(acc: u8) -> Option<f64> {
    (acc != 0).then(|| 20_000.0 / f64::from(256 - u16::from(acc)))
}

/// Human-readable explanation of `acc`, for tooltips.
pub fn acc_description(acc: u8) -> String {
    match acc_ramp_rpm_per_s(acc) {
        None => "acc 0: no ramp – speed changes immediately (harsh)".into(),
        Some(rate) => format!(
            "acc {acc}: ≈{rate:.0} rpm/s (1 rpm every {} µs)",
            (256 - u32::from(acc)) * 50
        ),
    }
}

/// Speed-mode command (`F6H`) with the speed limited by `limit`.
///
/// A (limited) speed of 0 yields the stop command, as defined by the manual.
pub fn speed_mode(dir: Direction, speed_rpm: u16, acc: u8, limit: SpeedLimit) -> Command {
    Command::SpeedMode {
        dir,
        speed: limit.clamp(speed_rpm),
        acc,
        run_time: None,
    }
}

/// Stops speed mode, decelerating with `acc` (`0` = immediately).
pub fn stop_speed_mode(acc: u8) -> Command {
    Command::stop_speed_mode(acc)
}

/// Enable (`true`) or disable the motor (`F3H`).
pub fn enable(on: bool) -> Command {
    Command::Enable(on)
}

/// Emergency stop (`F7H`, non-priority form, like the global STOP).
pub fn emergency_stop() -> Command {
    Command::EmergencyStop { priority: false }
}

/// `true` for a motion command with speed 0, i.e. the stop command.
pub fn is_stop(command: &Command) -> bool {
    matches!(
        *command,
        Command::SpeedMode { speed: 0, .. }
            | Command::MoveRelativeAxis { speed: 0, .. }
            | Command::MoveAbsoluteAxis { speed: 0, .. }
            | Command::MoveRelativePulses { speed: 0, .. }
            | Command::MoveAbsolutePulses { speed: 0, .. }
    )
}

/// The state of a tracked command.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Outcome {
    /// Sent, waiting for the first answer.
    Pending,
    /// Status of a motion command (`F4H`/`F5H`/`F6H`/`FDH`/`FEH`).
    Motion(MotionStatus),
    /// Answer of an acknowledged command (enable, emergency stop).
    Ack(AckStatus),
    /// No usable answer (timeout, not connected, unexpected reply, …).
    Error(String),
}

impl Outcome {
    /// `true` if the command was refused or produced no answer.
    pub fn is_failure(&self) -> bool {
        matches!(
            self,
            Outcome::Motion(MotionStatus::Failed | MotionStatus::Unknown(_))
                | Outcome::Ack(AckStatus::Failed | AckStatus::Unknown(_))
                | Outcome::Error(_)
        )
    }

    /// `true` if no further status is expected.
    pub fn is_final(&self) -> bool {
        !matches!(
            self,
            Outcome::Pending | Outcome::Motion(MotionStatus::Started | MotionStatus::SyncReceived)
        )
    }
}

/// The last command sent through a [`MotionTracker`].
#[derive(Debug, Clone, PartialEq)]
pub struct TrackedCommand {
    /// Target motor.
    pub motor_id: u16,
    /// The command.
    pub command: Command,
    /// Request ID of the first answer.
    pub request_id: RequestId,
    /// When it was sent.
    pub sent_at: Instant,
    /// Current state.
    pub outcome: Outcome,
    /// When the outcome last changed.
    pub updated_at: Instant,
}

impl TrackedCommand {
    /// User-facing description of the outcome, e.g. `started`, `stopped`,
    /// `failed: motor disabled or not in bus mode (SR_OPEN/SR_CLOSE/SR_vFOC)`.
    pub fn describe(&self) -> String {
        let stop = is_stop(&self.command);
        match &self.outcome {
            Outcome::Pending => "waiting for answer…".into(),
            Outcome::Motion(status) => match status {
                MotionStatus::Started if stop => "stopping".into(),
                MotionStatus::Started => "started".into(),
                MotionStatus::Completed if stop => "stopped".into(),
                MotionStatus::Completed => "completed".into(),
                MotionStatus::EndLimitStopped => "stopped by end limit switch".into(),
                MotionStatus::SyncReceived => "received, waiting for sync execute (4BH)".into(),
                MotionStatus::Failed if stop => {
                    "stop failed: motor not in bus mode (SR_OPEN/SR_CLOSE/SR_vFOC)".into()
                }
                MotionStatus::Failed => {
                    "failed: motor disabled or not in bus mode (SR_OPEN/SR_CLOSE/SR_vFOC)".into()
                }
                MotionStatus::Unknown(b) => format!("failed: unknown status {b:#04x}"),
            },
            Outcome::Ack(AckStatus::Success) => "OK".into(),
            Outcome::Ack(AckStatus::Failed) => match self.command {
                Command::Enable(true) => {
                    "failed: motor not in bus mode or stall protection tripped".into()
                }
                _ => "failed: motor not in bus mode (SR_OPEN/SR_CLOSE/SR_vFOC)".into(),
            },
            Outcome::Ack(AckStatus::Unknown(b)) => format!("failed: unknown status {b:#04x}"),
            Outcome::Error(e) => format!("failed: {e}"),
        }
    }

    /// Short name of the command for status lines, e.g. `Speed mode CW 300 rpm`.
    pub fn label(&self) -> String {
        command_label(&self.command)
    }
}

/// Short user-facing name of a motion-related command.
pub fn command_label(command: &Command) -> String {
    match *command {
        Command::SpeedMode { speed: 0, acc, .. } => format!("Stop (acc {acc})"),
        Command::SpeedMode {
            dir, speed, acc, ..
        } => format!(
            "Speed mode {} {speed} rpm, acc {acc}",
            Rotation::from(dir).label()
        ),
        Command::Enable(true) => "Enable".into(),
        Command::Enable(false) => "Disable".into(),
        Command::EmergencyStop { .. } => "Emergency stop".into(),
        ref other => other.to_string(),
    }
}

/// Sends commands and follows the answers of the last one (see the module docs).
#[derive(Debug, Default)]
pub struct MotionTracker {
    last: Option<TrackedCommand>,
}

impl MotionTracker {
    /// Sends `command` to `motor_id` as a request; it becomes the tracked command.
    pub fn send(
        &mut self,
        sink: &mut impl CommandSink,
        motor_id: u16,
        command: Command,
        now: Instant,
    ) -> RequestId {
        let request_id = sink.request(motor_id, command, REPLY_TIMEOUT);
        self.last = Some(TrackedCommand {
            motor_id,
            command,
            request_id,
            sent_at: now,
            outcome: Outcome::Pending,
            updated_at: now,
        });
        request_id
    }

    /// The last command sent and its state.
    pub fn last(&self) -> Option<&TrackedCommand> {
        self.last.as_ref()
    }

    /// Forgets the last command.
    pub fn clear(&mut self) {
        self.last = None;
    }

    /// Updates the tracked command from a worker event.
    pub fn on_event(&mut self, event: &WorkerEvent, now: Instant) {
        let Some(last) = self.last.as_mut() else {
            return;
        };
        let outcome = match event {
            WorkerEvent::Response { request_id, result } if *request_id == last.request_id => {
                match result {
                    Ok(frame) => outcome_from_reply(&last.command, Response::decode(frame)),
                    Err(e) => Outcome::Error(e.to_string()),
                }
            }
            // Later status frames of a running motion command ("completed" after
            // "started"). Ignored until the first answer arrived, so that a late frame
            // of an earlier command cannot be taken for this command's answer.
            WorkerEvent::FrameRx { frame, .. }
                if last.command.is_motion()
                    && !last.outcome.is_final()
                    && last.outcome != Outcome::Pending
                    && frame.id() == last.motor_id
                    && frame.data().first() == Some(&last.command.code()) =>
            {
                match Response::decode(frame) {
                    Ok(Response::Motion { status, .. }) => Outcome::Motion(status),
                    _ => return,
                }
            }
            WorkerEvent::Disconnected { .. } if last.outcome == Outcome::Pending => {
                Outcome::Error(RequestError::NotConnected.to_string())
            }
            _ => return,
        };
        last.outcome = outcome;
        last.updated_at = now;
    }
}

fn outcome_from_reply(
    command: &Command,
    reply: Result<Response, mks_protocol::DecodeError>,
) -> Outcome {
    match reply {
        Ok(Response::Motion { status, .. }) if command.is_motion() => Outcome::Motion(status),
        Ok(Response::Ack { status, .. }) => Outcome::Ack(status),
        Ok(other) => Outcome::Error(format!("unexpected answer: {other}")),
        Err(e) => Outcome::Error(format!("cannot decode answer: {e}")),
    }
}

/// Reads the work mode (`00H` read parameter `82H`) of a motor once per motor/connection,
/// to warn when it is not a bus mode (motion commands are refused then).
#[derive(Debug, Default)]
pub struct WorkModeProbe {
    motor_id: Option<u16>,
    request: Option<RequestId>,
    result: Option<Result<WorkMode, String>>,
}

impl WorkModeProbe {
    /// Starts a read if none was done for `motor_id` since the last [`Self::reset`].
    pub fn ensure(&mut self, sink: &mut impl CommandSink, motor_id: u16) {
        if self.motor_id != Some(motor_id) {
            self.motor_id = Some(motor_id);
            self.result = None;
            self.request = Some(sink.request(
                motor_id,
                Command::ReadParam {
                    code: code::SET_WORK_MODE,
                    sub: None,
                },
                REPLY_TIMEOUT,
            ));
        }
    }

    /// Forgets the result so that the next [`Self::ensure`] reads again.
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// `true` while the read is in progress.
    pub fn is_pending(&self) -> bool {
        self.request.is_some()
    }

    /// The work mode read, or why it could not be read; `None` before an answer.
    pub fn result(&self) -> Option<&Result<WorkMode, String>> {
        self.result.as_ref()
    }

    /// The known work mode.
    pub fn work_mode(&self) -> Option<WorkMode> {
        self.result.as_ref().and_then(|r| r.as_ref().ok().copied())
    }

    /// Handles the answer.
    pub fn on_event(&mut self, event: &WorkerEvent) {
        let WorkerEvent::Response { request_id, result } = event else {
            return;
        };
        if self.request != Some(*request_id) {
            return;
        }
        self.request = None;
        self.result = Some(match result {
            Ok(frame) => match Response::decode_param(frame) {
                Ok(ParamValue::Value(Command::SetWorkMode(mode))) => Ok(mode),
                Ok(ParamValue::Unsupported(_)) => Err("not readable on this firmware".into()),
                Ok(other) => Err(format!("unexpected answer: {other}")),
                Err(e) => Err(format!("cannot decode answer: {e}")),
            },
            Err(e) => Err(e.to_string()),
        });
    }
}

#[cfg(test)]
pub(crate) mod tests {
    use can_transport::Frame;

    use super::*;

    /// Records commands instead of sending them.
    #[derive(Debug, Default)]
    pub(crate) struct FakeSink {
        pub sent: Vec<(u16, Command)>,
        pub requests: Vec<(RequestId, u16, Command)>,
        next: RequestId,
    }

    impl FakeSink {
        /// The requested commands in order.
        pub fn requested(&self) -> Vec<Command> {
            self.requests.iter().map(|r| r.2).collect()
        }
    }

    impl CommandSink for FakeSink {
        fn send_command(&mut self, id: u16, command: Command) {
            self.sent.push((id, command));
        }

        fn request(&mut self, id: u16, command: Command, _timeout: Duration) -> RequestId {
            self.next += 1;
            self.requests.push((self.next, id, command));
            self.next
        }
    }

    fn reply(id: u16, data: &[u8]) -> Frame {
        Frame::with_crc(id, data).expect("valid frame")
    }

    fn response(request_id: RequestId, frame: Frame) -> WorkerEvent {
        WorkerEvent::Response {
            request_id,
            result: Ok(frame),
        }
    }

    fn rx(frame: Frame) -> WorkerEvent {
        WorkerEvent::FrameRx {
            frame,
            timestamp: Instant::now(),
        }
    }

    #[test]
    fn speed_mode_is_limited() {
        let cmd = speed_mode(Direction::Cw, 2500, 10, SpeedLimit::new(1000));
        assert_eq!(
            cmd,
            Command::SpeedMode {
                dir: Direction::Cw,
                speed: 1000,
                acc: 10,
                run_time: None
            }
        );
        let cmd = speed_mode(Direction::Ccw, 5000, 0, SpeedLimit::default());
        assert!(matches!(cmd, Command::SpeedMode { speed: 3000, .. }));
        assert!(cmd.validate().is_ok());
        assert_eq!(SpeedLimit::new(0).max_rpm(), 1);
        assert_eq!(SpeedLimit::new(9999).max_rpm(), MAX_SPEED_RPM);
        assert!(is_stop(&speed_mode(
            Direction::Cw,
            0,
            5,
            SpeedLimit::default()
        )));
        assert!(is_stop(&stop_speed_mode(5)));
    }

    #[test]
    fn settings_limit_and_sanitize() {
        let s = MotionSettings {
            soft_limit_rpm: 500,
            speed_rpm: 800,
            jog_speed_rpm: 900,
            ..MotionSettings::default()
        }
        .sanitized();
        assert_eq!(s.limit().max_rpm(), 500);
        assert_eq!((s.speed_rpm, s.jog_speed_rpm), (500, 500));
        let s = MotionSettings {
            soft_limit_enabled: false,
            soft_limit_rpm: 0,
            ..MotionSettings::default()
        }
        .sanitized();
        assert_eq!(s.soft_limit_rpm, 1);
        assert_eq!(s.limit().max_rpm(), MAX_SPEED_RPM);
    }

    #[test]
    fn acc_ramp_follows_the_manual() {
        assert_eq!(acc_ramp_rpm_per_s(0), None);
        // 1 rpm every (256 - 255) * 50 µs = 20000 rpm/s.
        assert_eq!(acc_ramp_rpm_per_s(255), Some(20_000.0));
        assert_eq!(acc_ramp_rpm_per_s(56), Some(100.0));
        assert!(acc_description(56).contains("100 rpm/s"));
    }

    #[test]
    fn tracks_started_then_completed() {
        let mut sink = FakeSink::default();
        let mut t = MotionTracker::default();
        let now = Instant::now();
        let cmd = speed_mode(Direction::Cw, 100, 0, SpeedLimit::default());
        let id = t.send(&mut sink, 1, cmd, now);
        assert_eq!(sink.requests, vec![(id, 1, cmd)]);
        assert_eq!(t.last().map(|l| l.outcome.clone()), Some(Outcome::Pending));

        // A status frame before the answer is not taken for it.
        t.on_event(&rx(reply(1, &[0xF6, 0x02])), now);
        assert_eq!(t.last().map(|l| l.outcome.clone()), Some(Outcome::Pending));

        t.on_event(&response(id, reply(1, &[0xF6, 0x01])), now);
        let last = t.last().expect("tracked");
        assert_eq!(last.outcome, Outcome::Motion(MotionStatus::Started));
        assert_eq!(last.describe(), "started");

        // Frames of other motors or codes are ignored.
        t.on_event(&rx(reply(2, &[0xF6, 0x02])), now);
        t.on_event(&rx(reply(1, &[0xF5, 0x02])), now);
        assert_eq!(
            t.last().map(|l| l.outcome.clone()),
            Some(Outcome::Motion(MotionStatus::Started))
        );

        t.on_event(&rx(reply(1, &[0xF6, 0x02])), now);
        let last = t.last().expect("tracked");
        assert_eq!(last.outcome, Outcome::Motion(MotionStatus::Completed));
        assert_eq!(last.describe(), "completed");
        assert!(last.outcome.is_final());
    }

    #[test]
    fn failure_explains_bus_mode_and_enable() {
        let mut sink = FakeSink::default();
        let mut t = MotionTracker::default();
        let now = Instant::now();
        let id = t.send(
            &mut sink,
            1,
            speed_mode(Direction::Ccw, 100, 10, SpeedLimit::default()),
            now,
        );
        t.on_event(&response(id, reply(1, &[0xF6, 0x00])), now);
        let last = t.last().expect("tracked");
        assert!(last.outcome.is_failure());
        assert!(
            last.describe()
                .contains("motor disabled or not in bus mode")
        );

        let id = t.send(&mut sink, 1, enable(true), now);
        t.on_event(&response(id, reply(1, &[0xF3, 0x00])), now);
        assert!(t.last().expect("tracked").describe().contains("bus mode"));

        let id = t.send(&mut sink, 1, enable(false), now);
        t.on_event(&response(id, reply(1, &[0xF3, 0x01])), now);
        let last = t.last().expect("tracked");
        assert_eq!(last.outcome, Outcome::Ack(AckStatus::Success));
        assert_eq!(last.describe(), "OK");
        assert_eq!(last.label(), "Disable");
    }

    #[test]
    fn stop_texts_and_errors() {
        let mut sink = FakeSink::default();
        let mut t = MotionTracker::default();
        let now = Instant::now();
        let id = t.send(&mut sink, 1, stop_speed_mode(50), now);
        t.on_event(&response(id, reply(1, &[0xF6, 0x01])), now);
        assert_eq!(t.last().expect("tracked").describe(), "stopping");
        t.on_event(&rx(reply(1, &[0xF6, 0x02])), now);
        assert_eq!(t.last().expect("tracked").describe(), "stopped");

        let id = t.send(&mut sink, 1, stop_speed_mode(0), now);
        t.on_event(
            &WorkerEvent::Response {
                request_id: id,
                result: Err(RequestError::Timeout),
            },
            now,
        );
        let last = t.last().expect("tracked");
        assert!(last.outcome.is_failure());
        assert_eq!(last.describe(), "failed: no reply (timeout)");

        // Answers to older requests are ignored.
        let old = id;
        let id = t.send(&mut sink, 1, enable(true), now);
        t.on_event(&response(old, reply(1, &[0xF6, 0x02])), now);
        assert_eq!(t.last().expect("tracked").request_id, id);
        assert_eq!(t.last().expect("tracked").outcome, Outcome::Pending);
        t.on_event(&WorkerEvent::Disconnected { reason: None }, now);
        assert!(t.last().expect("tracked").outcome.is_failure());
    }

    #[test]
    fn work_mode_probe_reads_once_per_motor() {
        let mut sink = FakeSink::default();
        let mut p = WorkModeProbe::default();
        p.ensure(&mut sink, 1);
        p.ensure(&mut sink, 1);
        assert_eq!(sink.requests.len(), 1);
        assert!(p.is_pending());
        let (id, ..) = sink.requests[0];
        p.on_event(&response(id, reply(1, &[0x82, 0x02])));
        assert_eq!(p.work_mode(), Some(WorkMode::CrVfoc));
        assert!(!p.is_pending());

        p.ensure(&mut sink, 2);
        let (id, ..) = sink.requests[1];
        p.on_event(&response(id, reply(2, &[0x82, 0xFF, 0xFF])));
        assert_eq!(p.work_mode(), None);
        assert!(p.result().is_some_and(|r| r.is_err()));

        p.reset();
        p.ensure(&mut sink, 2);
        assert_eq!(sink.requests.len(), 3);
    }
}
