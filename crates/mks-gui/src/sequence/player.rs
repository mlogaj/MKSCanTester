//! The sequence player: a state machine that executes a [`Program`].
//!
//! The player does no I/O of its own and reads no clock: the application calls
//! [`Player::tick`] every frame with the current time and a [`CommandSink`], and feeds
//! every [`WorkerEvent`] to [`Player::on_event`]. Tests drive it with a fake sink and
//! a fake clock.
//!
//! # Step semantics
//!
//! * `enable`, `disable`, `set_zero` – done when the motor acknowledged the command.
//! * `speed` – done when the motor reported "started"; the motor keeps running.
//! * `move_rel`, `move_abs`, `home` – done when the motor reported "started"; the
//!   motion continues in the background. Use `wait_complete` to wait for the target.
//! * `wait_complete` – waits until the motion of the motor has finished (move / home
//!   target reached, stop completed). Returns at once if nothing is running or the
//!   motor is in speed mode (which never "completes").
//! * `stop` – stops what is running on the motor (speed mode / move: the same command
//!   with speed 0 and the step's `acc`; homing: emergency stop `F7H`, the manual has no
//!   other way) and waits for the standstill report.
//! * `wait` – fixed delay (multiplied by [`Player::set_time_scale`], for tests).
//! * `wait_complete: { motor: all }` – like `wait_complete` for every motor the sequence
//!   addressed so far; fails as soon as one of the motions fails.
//! * `parallel` (#17) – one step for several motors. Synchronized (`sync: true`): sync
//!   mode on (`4AH 01`) for each motor and wait for the acknowledgements; send every
//!   motion command and wait until each motor reported "sync received" (buffered); send
//!   `4BH` once to the broadcast ID 0 (all buffered motions start together, no answer);
//!   sync mode off (`4AH 00`) and wait for the acknowledgements. Not synchronized: the
//!   motion commands are sent back to back in the same frame and the step is done when
//!   all motors reported "started". In both cases the motions then continue in the
//!   background like a single `move_rel` / `speed` (use `wait_complete: { motor: all }`).
//!   If the sequence ends (Stop button, failure) while sync mode is on, it is switched
//!   off; after an abort the application does that ([`Player::sync_armed_motors`]).
//!
//! A motion running in the background that fails (refused, stall, end limit, emergency
//! stop seen on the bus, disable) fails the sequence, as does any step failure (refused
//! command, no answer, timeout).
//!
//! # Run control
//!
//! * [`Player::pause`] takes effect **between steps**: the current step (including a
//!   `wait`) runs to its end, motion already started continues to its completion. Then
//!   no further step is started until [`Player::resume`].
//! * [`Player::stop`] (the player's Stop button) ends the sequence and sends the proper
//!   stop for everything still running (speed mode / move: same command with speed 0
//!   and the program's default `acc`; homing: `F7H`).
//! * [`Player::fail`] (a failed step) ends the sequence and stops the motors the same
//!   way.
//! * [`Player::abort`] (global STOP / `Esc`, communication-loss stop, disconnect) ends
//!   the sequence immediately **without sending anything**: the application sends the
//!   emergency stop itself.

use std::collections::BTreeMap;
use std::time::{Duration, Instant};

use mks_protocol::{Command, GoHomeMode, MotionStatus};

use super::compile::{Action, Op, Program};
use crate::motion::{self, CommandSink, MotionTracker, Outcome};
use crate::ui::tabs::homing::tracker::{HomePhase, HomeTracker};
use crate::ui::tabs::position::model::stop_command;
use crate::ui::tabs::position::tracker::{MovePhase, MoveTracker, REPLY_TIMEOUT};
use crate::worker::WorkerEvent;

/// Most program entries processed in one [`Player::tick`] (guards against loops of
/// zero-time steps).
const MAX_ENTRIES_PER_TICK: usize = 1000;

/// State of the player.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum PlayerState {
    /// Loaded, not started.
    Idle,
    /// Executing steps.
    Running,
    /// Paused between two steps.
    Paused,
    /// All steps done.
    Finished,
    /// Stopped with the Stop button.
    Stopped(String),
    /// A step or a background motion failed.
    Failed(String),
    /// Ended by the global STOP, communication loss or disconnect.
    Aborted(String),
}

impl PlayerState {
    /// `true` while running or paused.
    pub fn is_active(&self) -> bool {
        matches!(self, PlayerState::Running | PlayerState::Paused)
    }

    /// Short label for the UI.
    pub fn label(&self) -> &'static str {
        match self {
            PlayerState::Idle => "ready",
            PlayerState::Running => "running",
            PlayerState::Paused => "paused",
            PlayerState::Finished => "finished",
            PlayerState::Stopped(_) => "stopped",
            PlayerState::Failed(_) => "failed",
            PlayerState::Aborted(_) => "aborted",
        }
    }
}

/// One executed (or failed) step.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LogEntry {
    /// Elapsed sequence time when the step ended.
    pub at: Duration,
    /// Index of the program step (`None` for run-control entries).
    pub index: Option<usize>,
    /// What was done, with the loop iterations, e.g. `move_rel +90 deg … (loop 2/3)`.
    pub label: String,
    /// Result text; `Err` for failures.
    pub result: Result<String, String>,
}

/// Position in a loop.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LoopFrame {
    /// Index of the [`Op::LoopStart`].
    pub start: usize,
    /// Current iteration, 1-based.
    pub iteration: u32,
    /// Number of iterations.
    pub count: u32,
}

/// What is running on a motor, as far as the player started it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
enum Running {
    #[default]
    Idle,
    Speed,
    SpeedStopping,
    Move,
    Home,
}

/// Trackers of one motor.
#[derive(Debug, Default)]
struct MotorSlot {
    /// Enable, set zero, speed mode, speed stop, emergency stop.
    cmd: MotionTracker,
    moves: MoveTracker,
    home: HomeTracker,
    /// Sync mode on/off (`4AH`) of a synchronized `parallel` step.
    sync: MotionTracker,
    /// Sync mode was switched on and not off again.
    sync_armed: bool,
    running: Running,
}

impl MotorSlot {
    fn on_event(&mut self, event: &WorkerEvent, now: Instant) {
        self.cmd.on_event(event, now);
        self.sync.on_event(event, now);
        self.moves.on_event(event, now);
        self.home.on_event(event, now);
    }

    fn cmd_outcome(&self) -> Option<(&Outcome, String)> {
        self.cmd.last().map(|l| (&l.outcome, l.describe()))
    }

    fn sync_outcome(&self) -> Option<(&Outcome, String)> {
        self.sync.last().map(|l| (&l.outcome, l.describe()))
    }
}

/// Phase of a `parallel` step.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum ParPhase {
    /// Sync mode on was sent; waiting for the acknowledgements.
    Arm,
    /// The motion commands were sent; waiting for "sync received" / "started".
    Load,
    /// `4BH` and sync mode off were sent; waiting for the acknowledgements.
    Release,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum StopVia {
    Speed,
    Move,
    Emergency,
}

/// The step being executed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Active {
    Ack {
        motor: u16,
    },
    /// `prev`: what ran before, restored if the new motion is refused.
    Speed {
        motor: u16,
        prev: Running,
    },
    MoveStart {
        motor: u16,
        prev: Running,
    },
    HomeStart {
        motor: u16,
        prev: Running,
    },
    Wait {
        until: Instant,
    },
    WaitComplete {
        motor: u16,
        deadline: Instant,
        timeout: Duration,
    },
    Stop {
        motor: u16,
        deadline: Instant,
        via: StopVia,
    },
    WaitCompleteAll {
        deadline: Instant,
        timeout: Duration,
    },
    /// Members are the program entries `start + 1 .. end`.
    Parallel {
        start: usize,
        end: usize,
        sync: bool,
        phase: ParPhase,
    },
}

enum Poll {
    Pending,
    Done(String),
    Failed(String),
}

/// Executes a [`Program`] (see the module docs).
#[derive(Debug)]
pub struct Player {
    program: Program,
    state: PlayerState,
    pc: usize,
    loops: Vec<LoopFrame>,
    active: Option<Active>,
    slots: BTreeMap<u16, MotorSlot>,
    log: Vec<LogEntry>,
    started_at: Option<Instant>,
    ended_at: Option<Instant>,
    paused_since: Option<Instant>,
    paused_total: Duration,
    pause_requested: bool,
    time_scale: f64,
}

impl Player {
    /// A player for `program`, not started.
    pub fn new(program: Program) -> Self {
        Self {
            program,
            state: PlayerState::Idle,
            pc: 0,
            loops: Vec::new(),
            active: None,
            slots: BTreeMap::new(),
            log: Vec::new(),
            started_at: None,
            ended_at: None,
            paused_since: None,
            paused_total: Duration::ZERO,
            pause_requested: false,
            time_scale: 1.0,
        }
    }

    /// Multiplies the durations of `wait` steps (tests use e.g. 0.05). Default 1.
    pub fn set_time_scale(&mut self, scale: f64) {
        if scale.is_finite() && scale >= 0.0 {
            self.time_scale = scale;
        }
    }

    /// The program.
    pub fn program(&self) -> &Program {
        &self.program
    }

    /// Current state.
    pub fn state(&self) -> &PlayerState {
        &self.state
    }

    /// `true` while running or paused.
    pub fn is_active(&self) -> bool {
        self.state.is_active()
    }

    /// `true` if a pause was requested and the current step has not ended yet.
    pub fn pause_pending(&self) -> bool {
        self.pause_requested && self.state == PlayerState::Running
    }

    /// Index of the program step being executed (or next to execute while paused).
    pub fn current_step(&self) -> Option<usize> {
        (self.state.is_active() && self.pc < self.program.steps.len()).then_some(self.pc)
    }

    /// The loops the current step is in, outermost first.
    pub fn loops(&self) -> &[LoopFrame] {
        &self.loops
    }

    /// Executed steps.
    pub fn log(&self) -> &[LogEntry] {
        &self.log
    }

    /// Running time without pauses.
    pub fn elapsed(&self, now: Instant) -> Duration {
        let Some(start) = self.started_at else {
            return Duration::ZERO;
        };
        let end = self.ended_at.or(self.paused_since).unwrap_or(now);
        end.saturating_duration_since(start)
            .saturating_sub(self.paused_total)
    }

    /// Starts the program (only from [`PlayerState::Idle`]).
    pub fn start(&mut self, now: Instant) {
        if self.state != PlayerState::Idle {
            return;
        }
        self.state = PlayerState::Running;
        self.started_at = Some(now);
    }

    /// Requests a pause after the current step (see the module docs).
    pub fn pause(&mut self, now: Instant) {
        if self.state != PlayerState::Running {
            return;
        }
        if self.active.is_some() {
            self.pause_requested = true;
        } else {
            self.enter_pause(now);
        }
    }

    /// Continues after a pause (or cancels a pending pause request).
    pub fn resume(&mut self, now: Instant) {
        self.pause_requested = false;
        if self.state == PlayerState::Paused {
            if let Some(since) = self.paused_since.take() {
                self.paused_total += now.saturating_duration_since(since);
            }
            self.state = PlayerState::Running;
            self.note(now, "resumed");
        }
    }

    /// The Stop button: ends the sequence and stops running motion properly.
    pub fn stop(&mut self, sink: &mut impl CommandSink, now: Instant) {
        if !self.state.is_active() {
            return;
        }
        self.send_stops(sink);
        self.end(PlayerState::Stopped("stopped by the user".into()), now);
        self.note(now, "stopped by the user");
    }

    /// Ends the sequence after a failure and stops running motion properly.
    pub fn fail(&mut self, sink: &mut impl CommandSink, message: String, now: Instant) {
        if !self.state.is_active() {
            return;
        }
        self.send_stops(sink);
        self.end(PlayerState::Failed(message), now);
    }

    /// Global STOP, communication loss, disconnect: ends the sequence at once without
    /// sending any command.
    pub fn abort(&mut self, reason: &str, now: Instant) {
        if !self.state.is_active() {
            return;
        }
        self.end(PlayerState::Aborted(reason.to_owned()), now);
        self.log.push(LogEntry {
            at: self.elapsed(now),
            index: None,
            label: "sequence aborted".into(),
            result: Err(reason.to_owned()),
        });
    }

    /// Motors whose sync mode (`4AH 01`) a synchronized `parallel` step switched on and
    /// not off again. After [`Player::abort`] the caller switches it off.
    pub fn sync_armed_motors(&self) -> Vec<u16> {
        self.slots
            .iter()
            .filter(|(_, s)| s.sync_armed)
            .map(|(id, _)| *id)
            .collect()
    }

    /// Processes a worker event.
    pub fn on_event(&mut self, event: &WorkerEvent, now: Instant) {
        for slot in self.slots.values_mut() {
            slot.on_event(event, now);
        }
        if matches!(event, WorkerEvent::Disconnected { .. }) {
            self.abort("connection closed", now);
        }
    }

    /// Advances the program: checks the running step and starts the next ones.
    pub fn tick(&mut self, sink: &mut impl CommandSink, now: Instant) {
        if !self.state.is_active() {
            return;
        }
        for slot in self.slots.values_mut() {
            if slot.running == Running::Home {
                slot.home.poll(sink, now);
            }
        }
        if let Some(message) = self.background_failure() {
            return self.fail(sink, message, now);
        }
        if self.state == PlayerState::Paused {
            return;
        }
        for _ in 0..MAX_ENTRIES_PER_TICK {
            if let Some(active) = self.active {
                match self.poll(active, sink, now) {
                    Poll::Pending => return,
                    Poll::Done(text) => {
                        // `poll` may have moved a parallel step to its next phase.
                        let next = match self.active {
                            Some(Active::Parallel { end, .. }) => end,
                            _ => self.pc + 1,
                        };
                        self.active = None;
                        self.log_step(now, Ok(text));
                        self.pc = next;
                    }
                    Poll::Failed(text) => {
                        self.active = None;
                        self.log_step(now, Err(text.clone()));
                        let label = self.label_with_loops(self.pc);
                        return self.fail(sink, format!("{label}: {text}"), now);
                    }
                }
                if self.pause_requested {
                    self.pause_requested = false;
                    return self.enter_pause(now);
                }
            }
            let Some(step) = self.program.steps.get(self.pc) else {
                self.end(PlayerState::Finished, now);
                return self.note(now, "sequence finished");
            };
            match step.op {
                Op::LoopStart { count, .. } => {
                    self.loops.push(LoopFrame {
                        start: self.pc,
                        iteration: 1,
                        count,
                    });
                    self.pc += 1;
                }
                Op::LoopEnd { start } => match self.loops.last_mut() {
                    Some(frame) if frame.start == start && frame.iteration < frame.count => {
                        frame.iteration += 1;
                        self.pc = start + 1;
                    }
                    _ => {
                        self.loops.pop();
                        self.pc += 1;
                    }
                },
                Op::Action(action) => {
                    let active = self.begin(action, sink, now);
                    self.active = Some(active);
                }
                Op::Parallel { sync, end } => {
                    let active = self.begin_parallel(self.pc, end, sync, sink, now);
                    self.active = Some(active);
                }
            }
        }
    }

    fn enter_pause(&mut self, now: Instant) {
        self.state = PlayerState::Paused;
        self.paused_since = Some(now);
        self.note(now, "paused");
    }

    fn end(&mut self, state: PlayerState, now: Instant) {
        if let Some(since) = self.paused_since.take() {
            self.paused_total += now.saturating_duration_since(since);
        }
        self.state = state;
        self.active = None;
        self.pause_requested = false;
        self.ended_at = Some(now);
    }

    fn note(&mut self, now: Instant, text: &str) {
        self.log.push(LogEntry {
            at: self.elapsed(now),
            index: None,
            label: text.to_owned(),
            result: Ok(String::new()),
        });
    }

    fn label_with_loops(&self, index: usize) -> String {
        let label = self
            .program
            .steps
            .get(index)
            .map(|s| s.label.clone())
            .unwrap_or_default();
        if self.loops.is_empty() {
            return label;
        }
        let iterations: Vec<String> = self
            .loops
            .iter()
            .map(|l| format!("{}/{}", l.iteration, l.count))
            .collect();
        format!("{label} (loop {})", iterations.join(", "))
    }

    fn log_step(&mut self, now: Instant, result: Result<String, String>) {
        self.log.push(LogEntry {
            at: self.elapsed(now),
            index: Some(self.pc),
            label: self.label_with_loops(self.pc),
            result,
        });
    }

    fn slot(&mut self, motor: u16) -> &mut MotorSlot {
        self.slots.entry(motor).or_default()
    }

    /// Sends the command of `action` and returns what to wait for.
    fn begin(&mut self, action: Action, sink: &mut impl CommandSink, now: Instant) -> Active {
        match action {
            Action::Enable { motor, on } => {
                let slot = self.slot(motor);
                if !on {
                    slot.running = Running::Idle;
                }
                slot.cmd.send(sink, motor, motion::enable(on), now);
                Active::Ack { motor }
            }
            Action::SetZero { motor } => {
                self.slot(motor)
                    .cmd
                    .send(sink, motor, Command::SetZero, now);
                Active::Ack { motor }
            }
            Action::Speed { motor, command } => {
                let slot = self.slot(motor);
                let prev = std::mem::replace(&mut slot.running, Running::Speed);
                slot.cmd.send(sink, motor, command, now);
                Active::Speed { motor, prev }
            }
            Action::Move { motor, command } => {
                let slot = self.slot(motor);
                let prev = std::mem::replace(&mut slot.running, Running::Move);
                let request = sink.request(motor, command, REPLY_TIMEOUT);
                slot.moves.start(motor, command, request, None, now);
                Active::MoveStart { motor, prev }
            }
            Action::Home { motor } => {
                let slot = self.slot(motor);
                let prev = std::mem::replace(&mut slot.running, Running::Home);
                slot.home.start(sink, motor, GoHomeMode::Home, now);
                Active::HomeStart { motor, prev }
            }
            Action::Wait { duration } => Active::Wait {
                until: now + duration.mul_f64(self.time_scale),
            },
            Action::WaitCompleteAll { timeout } => Active::WaitCompleteAll {
                deadline: now + timeout,
                timeout,
            },
            Action::WaitComplete { motor, timeout } => {
                self.slot(motor);
                Active::WaitComplete {
                    motor,
                    deadline: now + timeout,
                    timeout,
                }
            }
            Action::Stop {
                motor,
                acc,
                timeout,
            } => {
                let slot = self.slot(motor);
                let via = match slot.running {
                    Running::Move => match slot.moves.current().map(|m| m.command) {
                        Some(cmd) if slot.moves.is_active() => {
                            let stop =
                                stop_command(&cmd, acc).unwrap_or(Command::stop_speed_mode(acc));
                            let request = sink.request(motor, stop, REPLY_TIMEOUT);
                            slot.moves.stop_sent(request);
                            StopVia::Move
                        }
                        _ => {
                            slot.cmd
                                .send(sink, motor, motion::stop_speed_mode(acc), now);
                            slot.running = Running::SpeedStopping;
                            StopVia::Speed
                        }
                    },
                    Running::Home => {
                        slot.cmd.send(sink, motor, motion::emergency_stop(), now);
                        StopVia::Emergency
                    }
                    Running::Idle | Running::Speed | Running::SpeedStopping => {
                        slot.cmd
                            .send(sink, motor, motion::stop_speed_mode(acc), now);
                        slot.running = Running::SpeedStopping;
                        StopVia::Speed
                    }
                };
                Active::Stop {
                    motor,
                    deadline: now + timeout,
                    via,
                }
            }
        }
    }

    /// The member actions of the `parallel` step at `start`.
    fn members(&self, start: usize, end: usize) -> Vec<Action> {
        self.program.steps[start + 1..end]
            .iter()
            .filter_map(|s| match s.op {
                Op::Action(a) => Some(a),
                _ => None,
            })
            .collect()
    }

    fn member_motors(&self, start: usize, end: usize) -> Vec<u16> {
        self.members(start, end)
            .iter()
            .filter_map(Action::motor)
            .collect()
    }

    /// Starts a `parallel` step (see the module docs).
    fn begin_parallel(
        &mut self,
        start: usize,
        end: usize,
        sync: bool,
        sink: &mut impl CommandSink,
        now: Instant,
    ) -> Active {
        if sync {
            for motor in self.member_motors(start, end) {
                self.set_sync_mode(motor, true, sink, now);
            }
            Active::Parallel {
                start,
                end,
                sync,
                phase: ParPhase::Arm,
            }
        } else {
            self.send_members(start, end, sink, now);
            Active::Parallel {
                start,
                end,
                sync,
                phase: ParPhase::Load,
            }
        }
    }

    fn set_sync_mode(&mut self, motor: u16, on: bool, sink: &mut impl CommandSink, now: Instant) {
        let slot = self.slot(motor);
        slot.sync.send(sink, motor, Command::SetSyncMode(on), now);
        slot.sync_armed = on;
    }

    /// Sends the motion commands of the members back to back.
    fn send_members(
        &mut self,
        start: usize,
        end: usize,
        sink: &mut impl CommandSink,
        now: Instant,
    ) {
        for action in self.members(start, end) {
            // Only moves and speed mode are members (checked by the compiler); what to
            // wait for is evaluated by `poll_parallel`.
            let _ = self.begin(action, sink, now);
        }
    }

    /// `Done` when every member motor's `4AH` was acknowledged, `Failed` on the first
    /// refusal.
    fn sync_acks(&mut self, motors: &[u16], on: bool) -> Poll {
        let mut pending = false;
        for &motor in motors {
            match self.slot(motor).sync_outcome() {
                None | Some((Outcome::Pending, _)) => pending = true,
                Some((o, text)) if o.is_failure() => {
                    let what = if on { "on" } else { "off" };
                    return Poll::Failed(format!("motor {motor}: sync mode {what} (4AH): {text}"));
                }
                Some(_) => {}
            }
        }
        if pending {
            Poll::Pending
        } else {
            Poll::Done(String::new())
        }
    }

    /// `Done` when every member reported "sync received" / "started" (or already
    /// completed), `Failed` on the first refusal.
    fn members_started(&mut self, start: usize, end: usize) -> Poll {
        let mut pending = false;
        for action in self.members(start, end) {
            let Some(motor) = action.motor() else {
                continue;
            };
            let slot = self.slot(motor);
            let state = match action {
                Action::Move { .. } => match slot.moves.current().map(|m| m.phase.clone()) {
                    None | Some(MovePhase::Sending) => None,
                    Some(MovePhase::Running | MovePhase::Stopping | MovePhase::Completed) => {
                        Some(Ok(()))
                    }
                    Some(MovePhase::Stopped(r) | MovePhase::Failed(r)) => Some(Err(r)),
                },
                _ => match slot.cmd_outcome() {
                    None | Some((Outcome::Pending, _)) => None,
                    Some((o, text)) if o.is_failure() => Some(Err(text)),
                    Some(_) => Some(Ok(())),
                },
            };
            match state {
                None => pending = true,
                Some(Ok(())) => {}
                Some(Err(r)) => {
                    slot.running = Running::Idle;
                    return Poll::Failed(format!("motor {motor}: {r}"));
                }
            }
        }
        if pending {
            Poll::Pending
        } else {
            Poll::Done(String::new())
        }
    }

    /// Advances a `parallel` step; moves it to its next phase via `self.active`.
    fn poll_parallel(
        &mut self,
        start: usize,
        end: usize,
        sync: bool,
        phase: ParPhase,
        sink: &mut impl CommandSink,
        now: Instant,
    ) -> Poll {
        let motors = self.member_motors(start, end);
        let list: Vec<String> = motors.iter().map(u16::to_string).collect();
        let list = list.join(", ");
        let next = |phase| Active::Parallel {
            start,
            end,
            sync,
            phase,
        };
        match phase {
            ParPhase::Arm => match self.sync_acks(&motors, true) {
                Poll::Done(_) => {
                    self.send_members(start, end, sink, now);
                    self.active = Some(next(ParPhase::Load));
                    Poll::Pending
                }
                other => other,
            },
            ParPhase::Load => match self.members_started(start, end) {
                Poll::Done(_) if sync => {
                    sink.send_command(crate::fleet::BROADCAST_ID, Command::SyncExecute);
                    for &motor in &motors {
                        self.set_sync_mode(motor, false, sink, now);
                    }
                    self.active = Some(next(ParPhase::Release));
                    Poll::Pending
                }
                Poll::Done(_) => Poll::Done(format!("motors {list} started")),
                other => other,
            },
            ParPhase::Release => match self.sync_acks(&motors, false) {
                Poll::Done(_) => Poll::Done(format!(
                    "motors {list} started synchronously (4BH broadcast)"
                )),
                other => other,
            },
        }
    }

    fn poll(&mut self, active: Active, sink: &mut impl CommandSink, now: Instant) -> Poll {
        match active {
            Active::Parallel {
                start,
                end,
                sync,
                phase,
            } => self.poll_parallel(start, end, sync, phase, sink, now),
            Active::WaitCompleteAll { deadline, timeout } => {
                let motors: Vec<u16> = self.slots.keys().copied().collect();
                let mut pending = false;
                for motor in motors {
                    match self.motion_finished(motor) {
                        Poll::Pending => pending = true,
                        Poll::Failed(r) => return Poll::Failed(format!("motor {motor}: {r}")),
                        Poll::Done(_) => {}
                    }
                }
                if !pending {
                    Poll::Done("all motions finished".into())
                } else if now >= deadline {
                    Poll::Failed(format!(
                        "timeout: motions not finished after {:.1} s",
                        timeout.as_secs_f64()
                    ))
                } else {
                    Poll::Pending
                }
            }
            Active::Wait { until } => {
                if now >= until {
                    Poll::Done(String::new())
                } else {
                    Poll::Pending
                }
            }
            Active::Ack { motor } => match self.slot(motor).cmd_outcome() {
                None | Some((Outcome::Pending, _)) => Poll::Pending,
                Some((o, text)) if o.is_failure() => Poll::Failed(text),
                Some((_, text)) => Poll::Done(text),
            },
            Active::Speed { motor, prev } => {
                let slot = self.slot(motor);
                match slot.cmd_outcome() {
                    None | Some((Outcome::Pending, _)) => Poll::Pending,
                    Some((o, text)) if o.is_failure() => {
                        slot.running = prev;
                        Poll::Failed(text)
                    }
                    Some((_, text)) => Poll::Done(text),
                }
            }
            Active::MoveStart { motor, prev } => {
                let slot = self.slot(motor);
                match slot.moves.current().map(|m| m.phase.clone()) {
                    None | Some(MovePhase::Sending) => Poll::Pending,
                    Some(MovePhase::Running | MovePhase::Stopping) => Poll::Done("started".into()),
                    Some(MovePhase::Completed) => {
                        slot.running = Running::Idle;
                        Poll::Done("completed".into())
                    }
                    Some(MovePhase::Stopped(r) | MovePhase::Failed(r)) => {
                        slot.running = prev;
                        Poll::Failed(r)
                    }
                }
            }
            Active::HomeStart { motor, prev } => {
                let slot = self.slot(motor);
                match slot.home.current().map(|r| r.phase.clone()) {
                    None | Some(HomePhase::Sending) => Poll::Pending,
                    Some(HomePhase::Homing) => Poll::Done("homing started".into()),
                    Some(HomePhase::Completed) => {
                        slot.running = Running::Idle;
                        Poll::Done("home reached".into())
                    }
                    Some(HomePhase::Stopped(r) | HomePhase::Failed(r)) => {
                        slot.running = prev;
                        Poll::Failed(r)
                    }
                }
            }
            Active::WaitComplete {
                motor,
                deadline,
                timeout,
            } => {
                let poll = self.motion_finished(motor);
                match poll {
                    Poll::Pending if now >= deadline => Poll::Failed(format!(
                        "timeout: motion of motor {motor} not finished after {:.1} s",
                        timeout.as_secs_f64()
                    )),
                    other => other,
                }
            }
            Active::Stop {
                motor,
                deadline,
                via,
            } => {
                let slot = self.slot(motor);
                let poll = match via {
                    StopVia::Move => match slot.moves.current().map(|m| m.phase.clone()) {
                        Some(MovePhase::Stopped(_) | MovePhase::Completed) | None => {
                            slot.running = Running::Idle;
                            Poll::Done("stopped".into())
                        }
                        Some(MovePhase::Failed(r)) => {
                            slot.running = Running::Idle;
                            Poll::Failed(r)
                        }
                        Some(_) => Poll::Pending,
                    },
                    StopVia::Speed | StopVia::Emergency => match slot.cmd_outcome() {
                        None | Some((Outcome::Pending, _)) => Poll::Pending,
                        Some((o, text)) if o.is_failure() => Poll::Failed(text),
                        Some((o, text)) if o.is_final() => {
                            slot.running = Running::Idle;
                            Poll::Done(text)
                        }
                        Some(_) => Poll::Pending,
                    },
                };
                match poll {
                    Poll::Pending if now >= deadline => {
                        Poll::Failed(format!("timeout: motor {motor} did not report standstill"))
                    }
                    other => other,
                }
            }
        }
    }

    /// For `wait_complete`: has the motion of `motor` finished?
    fn motion_finished(&mut self, motor: u16) -> Poll {
        let slot = self.slot(motor);
        match slot.running {
            Running::Idle => Poll::Done("nothing running".into()),
            Running::Speed => Poll::Done("speed mode keeps running".into()),
            Running::SpeedStopping => match slot.cmd_outcome() {
                Some((o, text)) if o.is_failure() => Poll::Failed(text),
                Some((o, _)) if o.is_final() => {
                    slot.running = Running::Idle;
                    Poll::Done("stopped".into())
                }
                _ => Poll::Pending,
            },
            Running::Move => match slot.moves.current().map(|m| m.phase.clone()) {
                Some(MovePhase::Completed) | None => {
                    slot.running = Running::Idle;
                    Poll::Done("target reached".into())
                }
                Some(MovePhase::Stopped(r) | MovePhase::Failed(r)) => {
                    slot.running = Running::Idle;
                    Poll::Failed(r)
                }
                Some(_) => Poll::Pending,
            },
            Running::Home => match slot.home.current().map(|r| r.phase.clone()) {
                Some(HomePhase::Completed) | None => {
                    slot.running = Running::Idle;
                    Poll::Done("home reached".into())
                }
                Some(HomePhase::Stopped(r) | HomePhase::Failed(r)) => {
                    slot.running = Running::Idle;
                    Poll::Failed(r)
                }
                Some(_) => Poll::Pending,
            },
        }
    }

    /// A motion running in the background (not followed by the current step) that
    /// failed; also marks finished motions as idle.
    fn background_failure(&mut self) -> Option<String> {
        let watched = match self.active {
            Some(
                Active::MoveStart { motor, .. }
                | Active::HomeStart { motor, .. }
                | Active::Speed { motor, .. }
                | Active::WaitComplete { motor, .. }
                | Active::Stop { motor, .. },
            ) => Some(motor),
            _ => None,
        };
        for (&motor, slot) in &mut self.slots {
            if Some(motor) == watched {
                continue;
            }
            match slot.running {
                Running::Idle => {}
                Running::Speed => {
                    if let Some(last) = slot.cmd.last()
                        && matches!(last.command, Command::SpeedMode { .. })
                        && matches!(
                            last.outcome,
                            Outcome::Motion(MotionStatus::Failed | MotionStatus::Unknown(_))
                                | Outcome::Motion(MotionStatus::EndLimitStopped)
                                | Outcome::Error(_)
                        )
                    {
                        slot.running = Running::Idle;
                        return Some(format!("motor {motor}: speed mode {}", last.describe()));
                    }
                }
                Running::SpeedStopping => match slot.cmd_outcome() {
                    Some((o, text)) if o.is_failure() => {
                        slot.running = Running::Idle;
                        return Some(format!("motor {motor}: stop {text}"));
                    }
                    Some((o, _)) if o.is_final() => slot.running = Running::Idle,
                    _ => {}
                },
                Running::Move => match slot.moves.current().map(|m| m.phase.clone()) {
                    Some(MovePhase::Completed) | None => slot.running = Running::Idle,
                    Some(MovePhase::Stopped(r) | MovePhase::Failed(r)) => {
                        slot.running = Running::Idle;
                        return Some(format!("motor {motor}: move ended: {r}"));
                    }
                    Some(_) => {}
                },
                Running::Home => match slot.home.current().map(|r| r.phase.clone()) {
                    Some(HomePhase::Completed) | None => slot.running = Running::Idle,
                    Some(HomePhase::Stopped(r) | HomePhase::Failed(r)) => {
                        slot.running = Running::Idle;
                        return Some(format!("motor {motor}: homing ended: {r}"));
                    }
                    Some(_) => {}
                },
            }
        }
        None
    }

    /// Sends the proper stop for everything the player started that may still run, and
    /// switches sync mode off where a `parallel` step left it on.
    fn send_stops(&mut self, sink: &mut impl CommandSink) {
        let acc = self.program.stop_acc;
        for (&motor, slot) in &mut self.slots {
            if std::mem::take(&mut slot.sync_armed) {
                sink.send_command(motor, Command::SetSyncMode(false));
            }
            match slot.running {
                Running::Idle | Running::SpeedStopping => {}
                Running::Speed => sink.send_command(motor, motion::stop_speed_mode(acc)),
                Running::Move => {
                    let stop = slot
                        .moves
                        .current()
                        .and_then(|m| stop_command(&m.command, acc))
                        .unwrap_or(Command::stop_speed_mode(acc));
                    sink.send_command(motor, stop);
                }
                Running::Home => sink.send_command(motor, motion::emergency_stop()),
            }
            slot.running = Running::Idle;
        }
    }
}

#[cfg(test)]
#[path = "player_tests.rs"]
mod tests;
