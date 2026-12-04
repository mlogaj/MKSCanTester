//! Driver parameters: model, read/write engine and profiles (#13).
//!
//! * [`params`] – descriptor table: name, group, set/read command, fields, help text,
//!   danger level of every parameter.
//! * [`profile`] – JSON profiles with metadata.
//! * [`Configurator`] (this module) – the value state of every parameter and a queue of
//!   read/write operations executed one at a time through the worker.
//!
//! # State machine of a parameter ([`EntryState`])
//!
//! ```text
//! Unknown ──read──▶ Reading ──reply──▶ Read | NotReadable | ReadFailed
//!    any ──write──▶ Writing ──ack────▶ Written | WriteFailed
//! ```
//!
//! Independently of the state an entry keeps the value last confirmed by the motor
//! (`device`, from a read or an acknowledged write) and the editor value (`edit`). The
//! entry is *changed* when both differ (or, for a value never read, when the user edited
//! it).
//!
//! # Sequencing
//!
//! Operations run strictly one after another, so a reply always belongs to the
//! outstanding request (read and write of one parameter share the reply code). A job
//! (read all, write changed, apply profile) is aborted when the motor does not answer,
//! so a missing motor costs one timeout instead of one per parameter. CAN ID and
//! bitrate are always written last; after an acknowledged CAN ID change the remaining
//! operations address the new ID and [`Effect::SelectMotor`] tells the application to
//! follow; after a bitrate change the queue is dropped ([`Effect::BitrateChanged`]).

pub mod params;
pub mod profile;

use std::collections::VecDeque;
use std::time::Duration;

use mks_protocol::{
    AckStatus, CanBitrate, Command, CurrentStatus, Microstep, ParamValue, Response,
};

use self::params::{Danger, ParamId, Values};
use self::profile::Profile;
use crate::telemetry::{MotorTelemetry, RequestSink};
use crate::worker::{RequestError, RequestId, WorkerEvent};

/// Reply timeout of one read or write.
pub const REQUEST_TIMEOUT: Duration = Duration::from_millis(400);

/// Communication state of one parameter.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub enum EntryState {
    /// Never read.
    #[default]
    Unknown,
    /// Read queued or outstanding.
    Reading,
    /// Value read from the motor.
    Read,
    /// The motor answered "not readable" (e.g. group ID never set).
    NotReadable,
    /// Reading failed.
    ReadFailed(String),
    /// Write queued or outstanding.
    Writing,
    /// The motor acknowledged the write.
    Written,
    /// The write failed or was rejected.
    WriteFailed(String),
}

impl EntryState {
    /// `true` while an operation is queued or outstanding.
    pub fn is_busy(&self) -> bool {
        matches!(self, EntryState::Reading | EntryState::Writing)
    }

    /// `true` for the failure states.
    pub fn is_error(&self) -> bool {
        matches!(self, EntryState::ReadFailed(_) | EntryState::WriteFailed(_))
    }

    /// Short text for the UI.
    pub fn label(&self) -> String {
        match self {
            EntryState::Unknown => "not read".into(),
            EntryState::Reading => "reading...".into(),
            EntryState::Read => "read".into(),
            EntryState::NotReadable => "not readable".into(),
            EntryState::ReadFailed(e) => format!("read failed: {e}"),
            EntryState::Writing => "writing...".into(),
            EntryState::Written => "written (ack)".into(),
            EntryState::WriteFailed(e) => format!("write failed: {e}"),
        }
    }
}

/// Value state of one parameter.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Entry {
    /// Value last confirmed by the motor (read or acknowledged write).
    pub device: Option<Values>,
    /// Value in the editor.
    pub edit: Values,
    /// The user edited the value (relevant while `device` is unknown).
    pub touched: bool,
    /// Communication state.
    pub state: EntryState,
}

impl Entry {
    fn new(id: ParamId) -> Self {
        Self {
            device: None,
            edit: id.desc().defaults.to_vec(),
            touched: false,
            state: EntryState::Unknown,
        }
    }

    /// `true` if the editor value differs from the motor's value.
    pub fn is_changed(&self) -> bool {
        match &self.device {
            Some(d) => *d != self.edit,
            None => self.touched,
        }
    }
}

/// Something the application must do after an operation completed.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Effect {
    /// The motor now answers at this CAN ID; select it.
    SelectMotor(u16),
    /// The motor switched to this bitrate; the connection must be re-established.
    BitrateChanged(CanBitrate),
    /// Factory defaults were restored; the motor restarts (CAN ID 1, 500K).
    RestoredDefaults,
}

/// Kind of a multi-operation job (for the progress display).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum JobKind {
    /// Reading all parameters.
    ReadAll,
    /// Reading one parameter.
    Read,
    /// Writing one parameter.
    Write,
    /// Writing all changed parameters.
    WriteChanged,
    /// Applying a profile.
    ApplyProfile,
    /// Restoring factory defaults.
    RestoreDefaults,
}

impl JobKind {
    /// Text for the UI.
    pub fn label(self) -> &'static str {
        match self {
            JobKind::ReadAll => "Reading all parameters",
            JobKind::Read => "Reading",
            JobKind::Write => "Writing",
            JobKind::WriteChanged => "Writing changed parameters",
            JobKind::ApplyProfile => "Applying profile",
            JobKind::RestoreDefaults => "Restoring factory defaults",
        }
    }
}

/// Progress and result of the current or last job.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Job {
    /// What the job does.
    pub kind: JobKind,
    /// Number of operations.
    pub total: usize,
    /// Operations finished (successfully or not).
    pub done: usize,
    /// Operations that failed.
    pub failed: usize,
    /// Operations dropped because the job was aborted.
    pub cancelled: usize,
    /// Why the job was aborted.
    pub aborted: Option<String>,
    /// Extra information (e.g. skipped profile entries).
    pub note: Option<String>,
}

impl Job {
    fn new(kind: JobKind, total: usize) -> Self {
        Self {
            kind,
            total,
            done: 0,
            failed: 0,
            cancelled: 0,
            aborted: None,
            note: None,
        }
    }

    /// `true` once every operation finished or was dropped.
    pub fn is_finished(&self) -> bool {
        self.done + self.cancelled >= self.total
    }

    /// Fraction done, `0.0..=1.0`.
    pub fn progress(&self) -> f32 {
        if self.total == 0 {
            1.0
        } else {
            (self.done + self.cancelled) as f32 / self.total as f32
        }
    }

    /// One-line summary.
    pub fn summary(&self) -> String {
        let mut s = format!("{}: {}/{}", self.kind.label(), self.done, self.total);
        if self.failed > 0 {
            s.push_str(&format!(", {} failed", self.failed));
        }
        if let Some(reason) = &self.aborted {
            s.push_str(&format!(" – aborted: {reason}"));
        } else if self.is_finished() {
            s.push_str(if self.failed == 0 {
                " – done"
            } else {
                " – finished"
            });
        }
        if let Some(note) = &self.note {
            s.push_str(&format!(" ({note})"));
        }
        s
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
enum Op {
    Read(ParamId),
    Write(ParamId, Values),
    RestoreDefaults,
}

#[derive(Debug, Clone)]
struct InFlight {
    request_id: RequestId,
    op: Op,
}

/// Values and read/write queue of the parameters of the selected motor.
#[derive(Debug)]
pub struct Configurator {
    entries: Vec<Entry>,
    motor_id: u16,
    queue: VecDeque<Op>,
    in_flight: Option<InFlight>,
    job: Option<Job>,
    effects: Vec<Effect>,
    /// The motor moved from the first to the second ID by our own write (CAN ID,
    /// restore defaults); until the application follows, its old ID is not a change.
    moved: Option<(u16, u16)>,
    /// Text of the last acknowledgement or error, for the status line.
    last_result: Option<String>,
}

impl Default for Configurator {
    fn default() -> Self {
        Self::new(1)
    }
}

impl Configurator {
    /// Creates the model for motor `motor_id`; all values unknown.
    pub fn new(motor_id: u16) -> Self {
        Self {
            entries: ParamId::ALL.into_iter().map(Entry::new).collect(),
            motor_id,
            queue: VecDeque::new(),
            in_flight: None,
            job: None,
            effects: Vec::new(),
            moved: None,
            last_result: None,
        }
    }

    /// The motor the values belong to and operations are sent to.
    pub fn motor_id(&self) -> u16 {
        self.motor_id
    }

    /// Follows the motor selected in the application: on a change the queue is dropped
    /// and all values become unknown. Returns `true` if the motor changed.
    ///
    /// After [`Effect::SelectMotor`] the old ID is ignored until the application selected
    /// the new one.
    pub fn set_motor(&mut self, motor_id: u16) -> bool {
        if let Some((old, new)) = self.moved {
            if motor_id == old && new == self.motor_id {
                return false;
            }
            self.moved = None;
        }
        if motor_id == self.motor_id {
            return false;
        }
        self.motor_id = motor_id;
        self.cancel("another motor was selected");
        self.forget_values();
        true
    }

    /// Marks every value unknown (keeps the editor values).
    pub fn forget_values(&mut self) {
        for e in &mut self.entries {
            e.device = None;
            e.touched = false;
            e.state = EntryState::Unknown;
        }
    }

    /// The entry of `id`.
    pub fn entry(&self, id: ParamId) -> &Entry {
        &self.entries[id.index()]
    }

    /// Sets the editor value of `id` (marks it touched).
    pub fn set_edit(&mut self, id: ParamId, values: Values) {
        let e = &mut self.entries[id.index()];
        if e.edit != values {
            e.edit = values;
            e.touched = true;
        }
    }

    /// Resets the editor value of `id` to the motor's value.
    pub fn discard(&mut self, id: ParamId) {
        let e = &mut self.entries[id.index()];
        if let Some(d) = &e.device {
            e.edit = d.clone();
        }
        e.touched = false;
    }

    /// Resets all editor values to the motor's values.
    pub fn discard_all(&mut self) {
        for id in ParamId::ALL {
            self.discard(id);
        }
    }

    /// Parameters whose editor value differs from the motor's value.
    pub fn changed(&self) -> Vec<ParamId> {
        ParamId::ALL
            .into_iter()
            .filter(|id| self.entry(*id).is_changed())
            .collect()
    }

    /// The microstep confirmed by the motor, if known.
    pub fn microstep(&self) -> Option<Microstep> {
        let v = self.entry(ParamId::Microstep).device.as_ref()?;
        Microstep::new(u16::try_from(*v.first()?).ok()?).ok()
    }

    /// Copies the known microstep into the telemetry of the same motor, so position
    /// unit conversions (status panel, Position tab) use the real setting.
    pub fn sync_telemetry(&self, telemetry: &mut MotorTelemetry) {
        if telemetry.motor_id == self.motor_id
            && let Some(ms) = self.microstep()
        {
            telemetry.microstep = ms;
        }
    }

    /// `true` while operations are queued or outstanding.
    pub fn is_busy(&self) -> bool {
        self.in_flight.is_some() || !self.queue.is_empty()
    }

    /// The current or last job.
    pub fn job(&self) -> Option<&Job> {
        self.job.as_ref()
    }

    /// Text of the last acknowledgement or error.
    pub fn last_result(&self) -> Option<&str> {
        self.last_result.as_deref()
    }

    /// Returns and clears the effects the application must apply.
    pub fn take_effects(&mut self) -> Vec<Effect> {
        std::mem::take(&mut self.effects)
    }

    /// The values to store in a profile: every parameter that was read or edited.
    pub fn profile_values(&self) -> Vec<(ParamId, &[u32])> {
        ParamId::ALL
            .into_iter()
            .filter(|id| {
                let e = self.entry(*id);
                e.device.is_some() || e.touched
            })
            .map(|id| (id, self.entry(id).edit.as_slice()))
            .collect()
    }

    /// Creates a profile of the current editor values.
    pub fn make_profile(&self, created: std::time::SystemTime) -> Profile {
        Profile::new(self.motor_id, created, self.profile_values())
    }

    /// Queues reading every parameter.
    pub fn read_all(&mut self) -> bool {
        let ops = ParamId::ALL.into_iter().map(Op::Read).collect();
        self.start(JobKind::ReadAll, ops)
    }

    /// Queues reading one parameter.
    pub fn read(&mut self, id: ParamId) -> bool {
        self.start(JobKind::Read, vec![Op::Read(id)])
    }

    /// Queues writing the editor value of one parameter.
    pub fn write(&mut self, id: ParamId) -> Result<(), String> {
        let values = self.entry(id).edit.clone();
        id.to_command(&values)?;
        self.start(JobKind::Write, vec![Op::Write(id, values)])
            .then_some(())
            .ok_or_else(|| "busy".to_owned())
    }

    /// Queues writing every changed parameter (CAN ID and bitrate last). Returns the
    /// number of queued writes or why nothing was queued.
    pub fn write_changed(&mut self) -> Result<usize, String> {
        let mut ops = Vec::new();
        for id in self.changed() {
            let values = self.entry(id).edit.clone();
            id.to_command(&values)?;
            ops.push(Op::Write(id, values));
        }
        let n = ops.len();
        if n == 0 {
            return Err("nothing changed".into());
        }
        self.start(JobKind::WriteChanged, order_writes(ops))
            .then_some(n)
            .ok_or_else(|| "busy".to_owned())
    }

    /// Loads profile values into the editors (nothing is written).
    pub fn load_into_editors(&mut self, values: &[(ParamId, Values)]) {
        for (id, v) in values {
            self.set_edit(*id, v.clone());
        }
    }

    /// Writes all values of a profile. Critical parameters (CAN ID, bitrate) are skipped
    /// unless `include_critical`. The written values also become the editor values.
    /// Returns the number of queued writes.
    pub fn apply_profile(
        &mut self,
        values: &[(ParamId, Values)],
        include_critical: bool,
    ) -> Result<usize, String> {
        if self.is_busy() {
            return Err("busy".into());
        }
        let (apply, skipped): (Vec<_>, Vec<_>) = values
            .iter()
            .cloned()
            .partition(|(id, _)| include_critical || id.desc().danger != Danger::Critical);
        if apply.is_empty() {
            return Err("the profile contains no applicable values".into());
        }
        for (id, v) in &apply {
            id.to_command(v)?;
        }
        self.load_into_editors(&apply);
        let ops: Vec<Op> = apply.into_iter().map(|(id, v)| Op::Write(id, v)).collect();
        let n = ops.len();
        self.start(JobKind::ApplyProfile, order_writes(ops));
        if !skipped.is_empty()
            && let Some(job) = &mut self.job
        {
            let names: Vec<&str> = skipped.iter().map(|(id, _)| id.desc().name).collect();
            job.note = Some(format!("skipped: {}", names.join(", ")));
        }
        Ok(n)
    }

    /// Queues `3FH` (restore factory defaults).
    pub fn restore_defaults(&mut self) -> bool {
        self.start(JobKind::RestoreDefaults, vec![Op::RestoreDefaults])
    }

    /// Drops all queued operations (the outstanding one still completes).
    pub fn cancel(&mut self, reason: &str) {
        let dropped: Vec<Op> = self.queue.drain(..).collect();
        for op in &dropped {
            self.reset_pending_state(op);
        }
        if let Some(job) = &mut self.job
            && !job.is_finished()
        {
            job.cancelled += dropped.len();
            job.aborted = Some(reason.to_owned());
        }
    }

    fn start(&mut self, kind: JobKind, ops: Vec<Op>) -> bool {
        if self.is_busy() {
            return false;
        }
        for op in &ops {
            match op {
                Op::Read(id) => self.entries[id.index()].state = EntryState::Reading,
                Op::Write(id, _) => self.entries[id.index()].state = EntryState::Writing,
                Op::RestoreDefaults => {}
            }
        }
        self.job = Some(Job::new(kind, ops.len()));
        self.queue = ops.into();
        true
    }

    /// Restores the state of an entry whose queued operation was dropped.
    fn reset_pending_state(&mut self, op: &Op) {
        let id = match op {
            Op::Read(id) | Op::Write(id, _) => *id,
            Op::RestoreDefaults => return,
        };
        let e = &mut self.entries[id.index()];
        if e.state.is_busy() {
            e.state = if e.device.is_some() {
                EntryState::Read
            } else {
                EntryState::Unknown
            };
        }
    }

    /// Sends the next queued operation if none is outstanding. Pauses (keeps the queue)
    /// while `ready` is `false` and drops the queue when not connected.
    pub fn tick(&mut self, connected: bool, ready: bool, sink: &mut impl RequestSink) {
        if !connected {
            if let Some(f) = self.in_flight.take() {
                self.finish(&f.op, Err("not connected".into()));
            }
            if self.is_busy() {
                self.cancel("not connected");
            }
            return;
        }
        if self.in_flight.is_some() || !ready {
            return;
        }
        let Some(op) = self.queue.pop_front() else {
            return;
        };
        let command = match &op {
            Op::Read(id) => id.read_command(),
            Op::Write(id, values) => match id.to_command(values) {
                Ok(c) => c,
                Err(e) => {
                    self.finish(&op, Err(e));
                    return;
                }
            },
            Op::RestoreDefaults => Command::RestoreDefaults,
        };
        let request_id = sink.request(self.motor_id, command, REQUEST_TIMEOUT);
        self.in_flight = Some(InFlight { request_id, op });
    }

    /// Processes a worker event (replies, connection changes).
    pub fn on_event(&mut self, event: &WorkerEvent) {
        match event {
            WorkerEvent::Response { request_id, result } => {
                let Some(in_flight) = self.in_flight.take_if(|f| f.request_id == *request_id)
                else {
                    return;
                };
                let outcome = match result {
                    Ok(frame) => Ok(*frame),
                    Err(e) => Err(e.clone()),
                };
                self.complete(in_flight.op, outcome);
            }
            WorkerEvent::Connected(_) => {
                // New session: the bus may carry other motors or settings.
                self.forget_values();
            }
            WorkerEvent::Disconnected { .. } => {
                if let Some(f) = self.in_flight.take() {
                    self.finish(&f.op, Err("not connected".into()));
                }
                self.cancel("disconnected");
            }
            _ => {}
        }
    }

    fn complete(&mut self, op: Op, reply: Result<can_transport::Frame, RequestError>) {
        let frame = match reply {
            Ok(f) => f,
            Err(e) => {
                let timeout = e == RequestError::Timeout;
                self.finish(&op, Err(e.to_string()));
                if timeout {
                    self.cancel("motor does not answer");
                }
                return;
            }
        };
        let result = match &op {
            Op::Read(id) => match Response::decode_param(&frame) {
                Ok(ParamValue::Value(cmd)) => id
                    .from_command(&cmd)
                    .map(Outcome::Value)
                    .ok_or_else(|| format!("unexpected answer {cmd}")),
                Ok(ParamValue::Unsupported(_)) => Ok(Outcome::NotReadable),
                Err(e) => Err(format!("cannot decode answer: {e}")),
            },
            Op::Write(..) | Op::RestoreDefaults => match Response::decode(&frame) {
                Ok(Response::Ack {
                    status: AckStatus::Success,
                    ..
                })
                | Ok(Response::Current(CurrentStatus::Saved | CurrentStatus::NotSaved)) => {
                    Ok(Outcome::Ack)
                }
                Ok(r) => Err(format!("rejected ({r})")),
                Err(e) => Err(format!("cannot decode answer: {e}")),
            },
        };
        self.finish_outcome(&op, result);
    }

    fn finish(&mut self, op: &Op, result: Result<(), String>) {
        self.finish_outcome(op, result.map(|()| Outcome::Ack));
    }

    fn finish_outcome(&mut self, op: &Op, result: Result<Outcome, String>) {
        let ok = result.is_ok();
        if let Some(job) = &mut self.job {
            job.done += 1;
            if !ok {
                job.failed += 1;
            }
        }
        match (op, result) {
            (Op::Read(id), Ok(Outcome::Value(v))) => {
                let e = &mut self.entries[id.index()];
                e.edit = v.clone();
                e.device = Some(v);
                e.touched = false;
                e.state = EntryState::Read;
            }
            (Op::Read(id), Ok(_)) => {
                let e = &mut self.entries[id.index()];
                e.device = None;
                e.state = EntryState::NotReadable;
            }
            (Op::Read(id), Err(err)) => {
                self.last_result = Some(format!("{}: read failed: {err}", id.desc().name));
                self.entries[id.index()].state = EntryState::ReadFailed(err);
            }
            (Op::Write(id, v), Ok(_)) => {
                let desc = id.desc();
                self.last_result =
                    Some(format!("{} = {}: acknowledged", desc.name, desc.format(v)));
                let e = &mut self.entries[id.index()];
                e.device = Some(v.clone());
                if !e.touched || e.edit == *v {
                    e.edit = v.clone();
                    e.touched = false;
                }
                e.state = EntryState::Written;
                self.after_write(*id, v);
            }
            (Op::Write(id, _), Err(err)) => {
                self.last_result = Some(format!("{}: write failed: {err}", id.desc().name));
                self.entries[id.index()].state = EntryState::WriteFailed(err);
            }
            (Op::RestoreDefaults, Ok(_)) => {
                self.last_result =
                    Some("Factory defaults restored; the driver restarts.".to_owned());
                self.forget_values();
                self.effects.push(Effect::RestoredDefaults);
                if self.motor_id != 1 {
                    self.moved = Some((self.motor_id, 1));
                    self.motor_id = 1;
                    self.effects.push(Effect::SelectMotor(1));
                }
            }
            (Op::RestoreDefaults, Err(err)) => {
                self.last_result = Some(format!("Restore defaults failed: {err}"));
            }
        }
    }

    fn after_write(&mut self, id: ParamId, values: &[u32]) {
        let first = values.first().copied().unwrap_or_default();
        match id {
            ParamId::CanId => {
                if let Ok(new_id) = u16::try_from(first) {
                    self.moved = Some((self.motor_id, new_id));
                    self.motor_id = new_id;
                    self.effects.push(Effect::SelectMotor(new_id));
                }
            }
            ParamId::CanBitrate => {
                if let Some(b) = u8::try_from(first).ok().and_then(CanBitrate::from_byte) {
                    self.effects.push(Effect::BitrateChanged(b));
                }
                self.cancel("bitrate changed – reconnect");
            }
            _ => {}
        }
    }
}

enum Outcome {
    Value(Values),
    NotReadable,
    Ack,
}

/// Orders writes so that the CAN ID and then the bitrate come last.
fn order_writes(mut ops: Vec<Op>) -> Vec<Op> {
    let rank = |op: &Op| match op {
        Op::Write(ParamId::CanId, _) => 1,
        Op::Write(ParamId::CanBitrate, _) => 2,
        _ => 0,
    };
    ops.sort_by_key(rank);
    ops
}

#[cfg(test)]
mod tests {
    use can_transport::Frame;

    use super::*;

    /// Records requests instead of sending them.
    #[derive(Default)]
    struct Sink {
        sent: Vec<(RequestId, u16, Command)>,
    }

    impl RequestSink for Sink {
        fn request(&mut self, id: u16, command: Command, _timeout: Duration) -> RequestId {
            let rid = self.sent.len() as RequestId + 1;
            self.sent.push((rid, id, command));
            rid
        }
    }

    fn reply(request_id: RequestId, id: u16, payload: &[u8]) -> WorkerEvent {
        WorkerEvent::Response {
            request_id,
            result: Ok(Frame::with_crc(id, payload).expect("valid frame")),
        }
    }

    fn failure(request_id: RequestId, e: RequestError) -> WorkerEvent {
        WorkerEvent::Response {
            request_id,
            result: Err(e),
        }
    }

    #[test]
    fn read_updates_device_and_editor() {
        let mut c = Configurator::new(1);
        let mut sink = Sink::default();
        assert!(c.read(ParamId::Microstep));
        assert_eq!(c.entry(ParamId::Microstep).state, EntryState::Reading);
        c.tick(true, true, &mut sink);
        assert_eq!(sink.sent[0].2, ParamId::Microstep.read_command());
        // Only one outstanding operation.
        c.tick(true, true, &mut sink);
        assert_eq!(sink.sent.len(), 1);
        c.on_event(&reply(1, 1, &[0x84, 32]));
        let e = c.entry(ParamId::Microstep);
        assert_eq!(e.state, EntryState::Read);
        assert_eq!(e.device, Some(vec![32]));
        assert_eq!(e.edit, vec![32]);
        assert!(!c.is_busy());
        assert_eq!(c.microstep(), Microstep::new(32).ok());

        let mut t = MotorTelemetry::new(1);
        c.sync_telemetry(&mut t);
        assert_eq!(t.microstep.get(), 32);
        let mut other = MotorTelemetry::new(2);
        c.sync_telemetry(&mut other);
        assert_eq!(other.microstep, Microstep::DEFAULT);
    }

    #[test]
    fn edit_write_ack_and_failure() {
        let mut c = Configurator::new(1);
        let mut sink = Sink::default();
        assert!(!c.entry(ParamId::KeyLock).is_changed());
        c.set_edit(ParamId::KeyLock, vec![1]);
        assert!(c.entry(ParamId::KeyLock).is_changed());
        assert_eq!(c.changed(), vec![ParamId::KeyLock]);
        c.write(ParamId::KeyLock).expect("queued");
        assert!(c.write(ParamId::KeyLock).is_err(), "busy");
        c.tick(true, true, &mut sink);
        assert_eq!(sink.sent[0].2, Command::SetKeyLock(true));
        c.on_event(&reply(1, 1, &[0x8F, 1]));
        let e = c.entry(ParamId::KeyLock);
        assert_eq!(e.state, EntryState::Written);
        assert_eq!(e.device, Some(vec![1]));
        assert!(!e.is_changed());
        assert!(c.last_result().is_some_and(|r| r.contains("acknowledged")));

        // Rejected write.
        c.set_edit(ParamId::KeyLock, vec![0]);
        c.write(ParamId::KeyLock).expect("queued");
        c.tick(true, true, &mut sink);
        c.on_event(&reply(2, 1, &[0x8F, 0]));
        let e = c.entry(ParamId::KeyLock);
        assert!(matches!(e.state, EntryState::WriteFailed(_)));
        assert_eq!(e.device, Some(vec![1]));
        assert!(e.is_changed());
    }

    #[test]
    fn timeout_aborts_the_job() {
        let mut c = Configurator::new(1);
        let mut sink = Sink::default();
        c.read_all();
        c.tick(true, true, &mut sink);
        c.on_event(&failure(1, RequestError::Timeout));
        assert!(!c.is_busy());
        let job = c.job().expect("job");
        assert_eq!(job.done, 1);
        assert_eq!(job.failed, 1);
        assert_eq!(job.cancelled, ParamId::ALL.len() - 1);
        assert!(job.is_finished());
        assert!(job.aborted.is_some());
        assert!(matches!(
            c.entry(ParamId::WorkMode).state,
            EntryState::ReadFailed(_)
        ));
        assert_eq!(c.entry(ParamId::Current).state, EntryState::Unknown);
    }

    #[test]
    fn not_readable_and_disconnect() {
        let mut c = Configurator::new(1);
        let mut sink = Sink::default();
        c.read(ParamId::GroupId);
        c.tick(true, true, &mut sink);
        c.on_event(&reply(1, 1, &[0x8D, 0xFF, 0xFF]));
        assert_eq!(c.entry(ParamId::GroupId).state, EntryState::NotReadable);

        c.read_all();
        c.tick(true, true, &mut sink);
        c.on_event(&WorkerEvent::Disconnected { reason: None });
        assert!(!c.is_busy());
        assert!(c.job().is_some_and(|j| j.aborted.is_some()));
        // A tick while disconnected does nothing.
        c.tick(false, true, &mut sink);
        assert_eq!(sink.sent.len(), 2);
    }

    #[test]
    fn paused_while_not_ready() {
        let mut c = Configurator::new(1);
        let mut sink = Sink::default();
        c.read_all();
        c.tick(true, false, &mut sink);
        assert!(sink.sent.is_empty());
        assert!(c.is_busy());
    }

    #[test]
    fn can_id_change_and_ordering() {
        let mut c = Configurator::new(1);
        let mut sink = Sink::default();
        c.set_edit(ParamId::CanId, vec![7]);
        c.set_edit(ParamId::Current, vec![1000]);
        assert_eq!(c.write_changed(), Ok(2));
        c.tick(true, true, &mut sink);
        assert!(matches!(sink.sent[0].2, Command::SetCurrent { .. }));
        c.on_event(&reply(1, 1, &[0x83, 1]));
        c.tick(true, true, &mut sink);
        assert_eq!(sink.sent[1], (2, 1, Command::SetCanId(7)));
        c.on_event(&reply(2, 1, &[0x8B, 1]));
        assert_eq!(c.motor_id(), 7);
        assert_eq!(c.take_effects(), vec![Effect::SelectMotor(7)]);
        // The application follows: no reset because the configurator already moved.
        // The application still reports the old ID for a frame: ignored.
        assert!(!c.set_motor(1));
        assert_eq!(c.motor_id(), 7);
        assert!(!c.set_motor(7));
        // Afterwards a real change of the selection resets again.
        assert!(c.set_motor(3));
        assert!(c.set_motor(7));
        c.read(ParamId::Current);
        c.tick(true, true, &mut sink);
        assert_eq!(sink.sent[2].1, 7);
    }

    #[test]
    fn apply_profile_skips_critical_and_orders() {
        let mut c = Configurator::new(1);
        let mut sink = Sink::default();
        let values = vec![
            (ParamId::CanBitrate, vec![3]),
            (ParamId::CanId, vec![4]),
            (ParamId::Microstep, vec![8]),
        ];
        assert_eq!(c.apply_profile(&values, false), Ok(1));
        assert!(
            c.job()
                .is_some_and(|j| j.note.as_deref() == Some("skipped: CAN bitrate, CAN ID"))
        );
        c.tick(true, true, &mut sink);
        c.on_event(&reply(1, 1, &[0x84, 1]));
        assert!(!c.is_busy());

        assert_eq!(c.apply_profile(&values, true), Ok(3));
        let mut codes = Vec::new();
        for rid in 2..=4 {
            c.tick(true, true, &mut sink);
            let code = sink.sent.last().expect("sent").2.code();
            codes.push(code);
            c.on_event(&reply(rid, 1, &[code, 1]));
        }
        assert_eq!(codes, vec![0x84, 0x8B, 0x8A]);
        assert_eq!(
            c.take_effects(),
            vec![
                Effect::SelectMotor(4),
                Effect::BitrateChanged(CanBitrate::M1)
            ]
        );
    }

    #[test]
    fn motor_change_resets_values() {
        let mut c = Configurator::new(1);
        let mut sink = Sink::default();
        c.read(ParamId::Microstep);
        c.tick(true, true, &mut sink);
        c.on_event(&reply(1, 1, &[0x84, 32]));
        assert!(c.set_motor(2));
        assert_eq!(c.entry(ParamId::Microstep).device, None);
        assert_eq!(c.microstep(), None);
    }

    #[test]
    fn restore_defaults_selects_id_1() {
        let mut c = Configurator::new(5);
        let mut sink = Sink::default();
        assert!(c.restore_defaults());
        c.tick(true, true, &mut sink);
        assert_eq!(sink.sent[0].2, Command::RestoreDefaults);
        c.on_event(&reply(1, 5, &[0x3F, 1]));
        assert_eq!(
            c.take_effects(),
            vec![Effect::RestoredDefaults, Effect::SelectMotor(1)]
        );
        assert_eq!(c.motor_id(), 1);
    }

    #[test]
    fn discard_restores_device_values() {
        let mut c = Configurator::new(1);
        let mut sink = Sink::default();
        c.read(ParamId::Current);
        c.tick(true, true, &mut sink);
        c.on_event(&reply(1, 1, &[0x83, 0x0C, 0x80]));
        c.set_edit(ParamId::Current, vec![1000]);
        assert!(c.entry(ParamId::Current).is_changed());
        c.discard_all();
        assert_eq!(c.entry(ParamId::Current).edit, vec![3200]);
        assert!(c.changed().is_empty());
        assert_eq!(c.write_changed(), Err("nothing changed".into()));
    }
}
