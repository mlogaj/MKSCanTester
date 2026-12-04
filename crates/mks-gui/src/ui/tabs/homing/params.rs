//! The homing parameters edited in the Homing tab and their read/write through the bus.
//!
//! | Group | Write | Manual |
//! |---|---|---|
//! | trigger level, direction, speed, end limit, method | `90H` | 7.3.2 |
//! | origin offset, mechanical-limit homing current | `94H` | 7.3.3 |
//! | single-turn zero return (method, zero point, speed, direction) | `9AH` | 7.3.4 |
//! | limit port remapping to EN/DIR | `9EH` | 7.3.1 |
//!
//! Every group is read with `00H` (read parameter, manual 5.1.10) and written with its
//! set command, which answers 1 (success) / 0 (fail). Writing `90H` requires a go home
//! afterwards (manual 7.3.2 note 1).

use std::time::Duration;

use mks_protocol::{
    AckStatus, Command, Direction, HomeMode, HomeParams, MAX_SPEED_RPM, ParamValue, Response,
    SingleTurnHome, SingleTurnHomeMode, ZeroPointAction, code,
};

use crate::motion::CommandSink;
use crate::worker::{RequestId, WorkerEvent};

/// How long to wait for a read or write answer.
pub const PARAM_TIMEOUT: Duration = Duration::from_millis(1000);
/// Largest mechanical-limit homing current of the SERVO57D in mA (manual 3.16.5).
pub const MAX_HOME_CURRENT_MA: u16 = 5200;
/// Origin offset of one revolution (manual 7.3.3: `0x4000` = 360°).
pub const OFFSET_PER_REV: u32 = 0x4000;

/// One group of parameters written by a single command.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Group {
    /// `90H`.
    Home,
    /// `94H`.
    OffsetCurrent,
    /// `9AH`.
    SingleTurn,
    /// `9EH`.
    LimitRemap,
}

impl Group {
    /// All groups in display order.
    pub const ALL: [Group; 4] = [
        Group::Home,
        Group::OffsetCurrent,
        Group::SingleTurn,
        Group::LimitRemap,
    ];

    /// Code of the set command.
    pub fn code(self) -> u8 {
        match self {
            Group::Home => code::SET_HOME_PARAMS,
            Group::OffsetCurrent => code::SET_HOME_OFFSET_CURRENT,
            Group::SingleTurn => code::SET_SINGLE_TURN_HOME,
            Group::LimitRemap => code::SET_LIMIT_REMAP,
        }
    }

    /// Group title.
    pub fn title(self) -> &'static str {
        match self {
            Group::Home => "Home parameters (90H)",
            Group::OffsetCurrent => "Origin offset / homing current (94H)",
            Group::SingleTurn => "Single-turn zero return (9AH)",
            Group::LimitRemap => "Limit port remapping (9EH)",
        }
    }
}

/// The values shown in the editor (factory defaults until read).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HomeForm {
    /// `90H`.
    pub home: HomeParams,
    /// `94H` origin offset (`0x4000` = 360°).
    pub offset: u32,
    /// `94H` mechanical-limit homing current in mA.
    pub current_ma: u16,
    /// `9AH`.
    pub single_turn: SingleTurnHome,
    /// `9EH`.
    pub limit_remap: bool,
}

impl Default for HomeForm {
    /// Factory defaults of the SERVO57D (manual 3.16, 7.3.3).
    fn default() -> Self {
        Self {
            home: HomeParams {
                trigger_high: false,
                dir: Direction::Cw,
                speed: 60,
                end_limit: false,
                mode: HomeMode::Switch,
            },
            offset: 0x2000,
            current_ma: 800,
            single_turn: SingleTurnHome {
                mode: SingleTurnHomeMode::Disabled,
                zero: ZeroPointAction::Keep,
                speed: 2,
                dir: Direction::Cw,
            },
            limit_remap: false,
        }
    }
}

impl HomeForm {
    /// The set command writing `group`.
    pub fn command(&self, group: Group) -> Command {
        match group {
            Group::Home => Command::SetHomeParams(self.home),
            Group::OffsetCurrent => Command::SetHomeOffsetCurrent {
                offset: self.offset,
                milliamps: self.current_ma,
            },
            Group::SingleTurn => Command::SetSingleTurnHome(self.single_turn),
            Group::LimitRemap => Command::SetLimitRemap(self.limit_remap),
        }
    }

    /// Takes the values of a read-back set command; returns its group.
    pub fn apply(&mut self, command: Command) -> Option<Group> {
        match command {
            Command::SetHomeParams(h) => {
                self.home = h;
                Some(Group::Home)
            }
            Command::SetHomeOffsetCurrent { offset, milliamps } => {
                self.offset = offset;
                self.current_ma = milliamps;
                Some(Group::OffsetCurrent)
            }
            Command::SetSingleTurnHome(s) => {
                self.single_turn = s;
                Some(Group::SingleTurn)
            }
            Command::SetLimitRemap(on) => {
                self.limit_remap = on;
                Some(Group::LimitRemap)
            }
            _ => None,
        }
    }

    /// Why `group` cannot be written as entered, if so.
    pub fn problem(&self, group: Group) -> Option<String> {
        match group {
            Group::Home if self.home.speed == 0 => {
                Some("homing speed 0: the motor refuses go home".into())
            }
            Group::OffsetCurrent if self.current_ma > MAX_HOME_CURRENT_MA => {
                Some(format!("homing current above {MAX_HOME_CURRENT_MA} mA"))
            }
            Group::Home if self.home.speed > MAX_SPEED_RPM => {
                Some(format!("homing speed above {MAX_SPEED_RPM} rpm"))
            }
            _ => self.command(group).validate().err().map(|e| e.to_string()),
        }
    }
}

/// Origin offset in degrees.
pub fn offset_degrees(offset: u32) -> f64 {
    f64::from(offset) * 360.0 / f64::from(OFFSET_PER_REV)
}

/// What happened last to a group.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum GroupState {
    /// Nothing done yet: the editor shows defaults.
    Unknown,
    /// Read in progress.
    Reading,
    /// Values read from the motor.
    Read,
    /// Write in progress.
    Writing,
    /// Written successfully.
    Written,
    /// Read or write failed.
    Error(String),
}

impl GroupState {
    /// `true` while a request is outstanding.
    pub fn is_busy(&self) -> bool {
        matches!(self, GroupState::Reading | GroupState::Writing)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Op {
    Read,
    Write,
}

/// Editor values plus the read/write requests (see the module docs).
#[derive(Debug, Clone)]
pub struct HomeParamsSync {
    /// The edited values.
    pub form: HomeForm,
    states: [GroupState; 4],
    pending: Vec<(RequestId, Group, Op)>,
    /// Motor the values were read from / written to.
    motor_id: Option<u16>,
}

impl Default for HomeParamsSync {
    fn default() -> Self {
        Self {
            form: HomeForm::default(),
            states: std::array::from_fn(|_| GroupState::Unknown),
            pending: Vec::new(),
            motor_id: None,
        }
    }
}

fn index(group: Group) -> usize {
    Group::ALL.iter().position(|g| *g == group).unwrap_or(0)
}

impl HomeParamsSync {
    /// State of `group`.
    pub fn state(&self, group: Group) -> &GroupState {
        &self.states[index(group)]
    }

    /// `true` if `group` was read from or written to the motor.
    pub fn is_known(&self, group: Group) -> bool {
        matches!(self.state(group), GroupState::Read | GroupState::Written)
    }

    /// `true` while any request is outstanding.
    pub fn is_busy(&self) -> bool {
        !self.pending.is_empty()
    }

    /// Motor the values belong to.
    pub fn motor_id(&self) -> Option<u16> {
        self.motor_id
    }

    /// Back to defaults (another motor was selected or the connection was closed).
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// Reads all groups from `motor_id`.
    pub fn read_all(&mut self, sink: &mut impl CommandSink, motor_id: u16) {
        for group in Group::ALL {
            self.read(sink, motor_id, group);
        }
    }

    /// Reads `group` from `motor_id` (`00H`).
    pub fn read(&mut self, sink: &mut impl CommandSink, motor_id: u16, group: Group) {
        self.motor_id = Some(motor_id);
        let id = sink.request(
            motor_id,
            Command::ReadParam {
                code: group.code(),
                sub: None,
            },
            PARAM_TIMEOUT,
        );
        self.pending.push((id, group, Op::Read));
        self.states[index(group)] = GroupState::Reading;
    }

    /// Writes `group` to `motor_id`; refused (state `Error`) if the values are invalid.
    pub fn write(&mut self, sink: &mut impl CommandSink, motor_id: u16, group: Group) {
        if let Some(problem) = self.form.problem(group) {
            self.states[index(group)] = GroupState::Error(problem);
            return;
        }
        self.motor_id = Some(motor_id);
        let id = sink.request(motor_id, self.form.command(group), PARAM_TIMEOUT);
        self.pending.push((id, group, Op::Write));
        self.states[index(group)] = GroupState::Writing;
    }

    /// Handles answers.
    pub fn on_event(&mut self, event: &WorkerEvent) {
        let WorkerEvent::Response { request_id, result } = event else {
            if matches!(event, WorkerEvent::Disconnected { .. }) {
                for (_, group, _) in self.pending.drain(..) {
                    self.states[index(group)] = GroupState::Error("connection closed".into());
                }
            }
            return;
        };
        let Some(pos) = self.pending.iter().position(|p| p.0 == *request_id) else {
            return;
        };
        let (_, group, op) = self.pending.remove(pos);
        let state = match (result, op) {
            (Err(e), _) => GroupState::Error(e.to_string()),
            (Ok(frame), Op::Read) => match Response::decode_param(frame) {
                Ok(ParamValue::Value(cmd)) if self.form.apply(cmd) == Some(group) => {
                    GroupState::Read
                }
                Ok(ParamValue::Value(cmd)) => {
                    GroupState::Error(format!("unexpected answer: {cmd}"))
                }
                Ok(ParamValue::Unsupported(_)) => {
                    GroupState::Error("not readable on this firmware".into())
                }
                Err(e) => GroupState::Error(format!("cannot decode answer: {e}")),
            },
            (Ok(frame), Op::Write) => match Response::decode(frame) {
                Ok(Response::Ack {
                    status: AckStatus::Success,
                    ..
                }) => GroupState::Written,
                Ok(Response::Ack { .. }) => GroupState::Error("motor refused (status 0)".into()),
                Ok(other) => GroupState::Error(format!("unexpected answer: {other}")),
                Err(e) => GroupState::Error(format!("cannot decode answer: {e}")),
            },
        };
        self.states[index(group)] = state;
    }
}

#[cfg(test)]
mod tests {
    use can_transport::Frame;

    use super::*;
    use crate::motion::tests::FakeSink;
    use crate::worker::RequestError;

    fn answer(request_id: RequestId, data: &[u8]) -> WorkerEvent {
        WorkerEvent::Response {
            request_id,
            result: Ok(Frame::with_crc(1, data).expect("valid")),
        }
    }

    #[test]
    fn commands_round_trip_through_apply() {
        let mut form = HomeForm {
            home: HomeParams {
                trigger_high: true,
                dir: Direction::Ccw,
                speed: 120,
                end_limit: true,
                mode: HomeMode::MechanicalLimit,
            },
            offset: 0x4000,
            current_ma: 400,
            single_turn: SingleTurnHome {
                mode: SingleTurnHomeMode::NearMode,
                zero: ZeroPointAction::Set,
                speed: 4,
                dir: Direction::Ccw,
            },
            limit_remap: true,
        };
        let mut copy = HomeForm::default();
        for group in Group::ALL {
            let cmd = form.command(group);
            assert_eq!(cmd.code(), group.code());
            assert!(cmd.validate().is_ok());
            assert_eq!(copy.apply(cmd), Some(group));
        }
        assert_eq!(copy, form);
        assert_eq!(copy.apply(Command::SetZero), None);
        assert_eq!(offset_degrees(0x2000), 180.0);

        form.home.speed = 0;
        assert!(form.problem(Group::Home).is_some());
        form.home.speed = 3001;
        assert!(form.problem(Group::Home).is_some());
        form.single_turn.speed = 5;
        assert!(form.problem(Group::SingleTurn).is_some());
        form.current_ma = 6000;
        assert!(form.problem(Group::OffsetCurrent).is_some());
        assert!(HomeForm::default().problem(Group::Home).is_none());
    }

    #[test]
    fn read_all_and_write() {
        let mut sink = FakeSink::default();
        let mut s = HomeParamsSync::default();
        assert_eq!(s.state(Group::Home), &GroupState::Unknown);
        s.read_all(&mut sink, 1);
        assert_eq!(
            sink.requested(),
            Group::ALL
                .iter()
                .map(|g| Command::ReadParam {
                    code: g.code(),
                    sub: None
                })
                .collect::<Vec<_>>()
        );
        assert!(s.is_busy());
        let ids: Vec<RequestId> = sink.requests.iter().map(|r| r.0).collect();
        // 90H: high, CCW, 0x012C rpm, end limit on, mechanical.
        s.on_event(&answer(ids[0], &[0x90, 0x01, 0x01, 0x01, 0x2C, 0x01, 0x01]));
        assert_eq!(s.state(Group::Home), &GroupState::Read);
        assert_eq!(s.form.home.speed, 300);
        assert!(s.form.home.trigger_high && s.form.home.end_limit);
        assert_eq!(s.form.home.mode, HomeMode::MechanicalLimit);
        s.on_event(&answer(ids[1], &[0x94, 0xFF, 0xFF]));
        assert!(matches!(
            s.state(Group::OffsetCurrent),
            GroupState::Error(_)
        ));
        s.on_event(&answer(ids[2], &[0x9E, 0x01]));
        assert!(
            matches!(s.state(Group::SingleTurn), GroupState::Error(_)),
            "wrong code"
        );
        s.on_event(&WorkerEvent::Response {
            request_id: ids[3],
            result: Err(RequestError::Timeout),
        });
        assert!(matches!(s.state(Group::LimitRemap), GroupState::Error(_)));
        assert!(!s.is_busy());

        s.form.limit_remap = true;
        s.write(&mut sink, 1, Group::LimitRemap);
        assert_eq!(sink.requested().last(), Some(&Command::SetLimitRemap(true)));
        assert_eq!(s.state(Group::LimitRemap), &GroupState::Writing);
        let id = sink.requests.last().expect("sent").0;
        s.on_event(&answer(id, &[0x9E, 0x01]));
        assert_eq!(s.state(Group::LimitRemap), &GroupState::Written);
        assert!(s.is_known(Group::LimitRemap));

        s.write(&mut sink, 1, Group::Home);
        let id = sink.requests.last().expect("sent").0;
        s.on_event(&answer(id, &[0x90, 0x00]));
        assert!(matches!(s.state(Group::Home), GroupState::Error(_)));

        // Invalid values are not sent.
        let n = sink.requests.len();
        s.form.home.speed = 0;
        s.write(&mut sink, 1, Group::Home);
        assert_eq!(sink.requests.len(), n);
        assert!(matches!(s.state(Group::Home), GroupState::Error(_)));

        s.read(&mut sink, 1, Group::Home);
        s.on_event(&WorkerEvent::Disconnected { reason: None });
        assert!(!s.is_busy());
        assert!(matches!(s.state(Group::Home), GroupState::Error(_)));
    }
}
