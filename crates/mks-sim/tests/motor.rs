//! Deterministic tests of the simulated motor: every command's reply and the
//! kinematics, driven through `SimMotor::handle_frame` / `tick` with synthetic time.

use std::time::{Duration, Instant};

use mks_protocol::{
    AckStatus, CalibrationStatus, CanBitrate, ChecksumMode, Command, CurrentStatus, Direction,
    EnLevel, Frame, GoHomeMode, GoHomeStatus, HoldCurrent, HomeMode, HomeParams, HomeState,
    IoStatus, Microstep, MotionStatus, MotorStatus, OutputWrite, ParamValue, PidLoop, PidPair,
    Response, SingleTurnHome, SingleTurnHomeMode, WorkMode, ZeroPointAction, code,
};
use mks_sim::{MotorParams, SimMotor};

const ID: u16 = 1;

/// A motor plus a synthetic clock.
struct Bench {
    motor: SimMotor,
    t0: Instant,
    now: Duration,
}

impl Bench {
    /// Motor 1 in SR_vFOC, enabled.
    fn new() -> Self {
        let mut b = Self::disabled();
        b.motor.set_enabled(true);
        b
    }

    /// Motor 1 in SR_vFOC, disabled.
    fn disabled() -> Self {
        let t0 = Instant::now();
        let mut motor = SimMotor::new(ID);
        assert!(motor.tick(t0).is_empty());
        Bench {
            motor,
            t0,
            now: Duration::ZERO,
        }
    }

    fn at(&self) -> Instant {
        self.t0 + self.now
    }

    fn frame(&mut self, f: &Frame) -> Vec<Frame> {
        let now = self.at();
        self.motor.handle_frame(f, now)
    }

    fn raw(&mut self, cmd: Command) -> Vec<Frame> {
        self.frame(&cmd.encode(ID).expect("encode"))
    }

    fn send(&mut self, cmd: Command) -> Vec<Response> {
        self.raw(cmd).iter().map(decode).collect()
    }

    /// Sends `cmd` and expects exactly one reply.
    fn one(&mut self, cmd: Command) -> Response {
        let r = self.send(cmd);
        assert_eq!(r.len(), 1, "{cmd}: {r:?}");
        r[0]
    }

    fn advance_ms(&mut self, ms: u64) -> Vec<Response> {
        self.now += Duration::from_millis(ms);
        let now = self.at();
        self.motor.tick(now).iter().map(decode).collect()
    }

    /// Advances in 1 ms ticks until a response arrives (max `limit_ms`); returns the
    /// elapsed time and the responses.
    fn run_until_reply(&mut self, limit_ms: u64) -> (u64, Vec<Response>) {
        for ms in 1..=limit_ms {
            let r = self.advance_ms(1);
            if !r.is_empty() {
                return (ms, r);
            }
        }
        panic!("no reply within {limit_ms} ms");
    }

    fn position(&mut self) -> i64 {
        match self.one(Command::ReadEncoderAddition) {
            Response::EncoderAddition(v) => v,
            other => panic!("unexpected {other:?}"),
        }
    }

    fn speed(&mut self) -> i16 {
        match self.one(Command::ReadSpeed) {
            Response::Speed(v) => v,
            other => panic!("unexpected {other:?}"),
        }
    }

    fn status(&mut self) -> MotorStatus {
        match self.one(Command::ReadMotorStatus) {
            Response::MotorStatus(s) => s,
            other => panic!("unexpected {other:?}"),
        }
    }
}

fn decode(f: &Frame) -> Response {
    assert!(f.has_valid_crc(), "bad CRC in {f}");
    Response::decode(f).unwrap_or_else(|e| panic!("cannot decode {f}: {e}"))
}

fn motion(code: u8, status: MotionStatus) -> Response {
    Response::Motion { code, status }
}

fn ack(code: u8) -> Response {
    Response::Ack {
        code,
        status: AckStatus::Success,
    }
}

fn nack(code: u8) -> Response {
    Response::Ack {
        code,
        status: AckStatus::Failed,
    }
}

fn rel_pulses(dir: Direction, speed: u16, acc: u8, pulses: u32) -> Command {
    Command::MoveRelativePulses {
        dir,
        speed,
        acc,
        pulses,
    }
}

fn speed_mode(dir: Direction, speed: u16, acc: u8) -> Command {
    Command::SpeedMode {
        dir,
        speed,
        acc,
        run_time: None,
    }
}

// ----- read-only commands -----------------------------------------------------------

#[test]
fn read_commands_at_rest() {
    let mut b = Bench::disabled();
    assert_eq!(
        b.one(Command::ReadEncoderCarry),
        Response::EncoderCarry { carry: 0, value: 0 }
    );
    assert_eq!(
        b.one(Command::ReadEncoderAddition),
        Response::EncoderAddition(0)
    );
    assert_eq!(b.one(Command::ReadEncoderRaw), Response::EncoderRaw(0));
    assert_eq!(b.one(Command::ReadSpeed), Response::Speed(0));
    assert_eq!(b.one(Command::ReadPulses), Response::Pulses(0));
    assert_eq!(b.one(Command::ReadIo), Response::Io(IoStatus { raw: 0b11 }));
    assert_eq!(
        b.one(Command::ReadVoltageCurrent),
        Response::VoltageCurrent {
            millivolts: 24_000,
            milliamps: 0
        }
    );
    assert_eq!(b.one(Command::ReadAngleError), Response::AngleError(0));
    assert_eq!(b.one(Command::ReadEnable), Response::Enabled(false));
    assert_eq!(
        b.one(Command::ReadHomeStatus),
        Response::HomeStatus {
            single_turn: HomeState::Failed,
            homing: Some(HomeState::Failed)
        }
    );
    assert_eq!(b.one(Command::ReadStall), Response::Stalled(false));
    assert_eq!(
        b.one(Command::ReadMotorStatus),
        Response::MotorStatus(MotorStatus::Stopped)
    );
    assert_eq!(b.one(Command::ReadUserId), Response::UserId(0));
    match b.one(Command::ReadVersion) {
        Response::Version(v) => {
            assert!(v.calibrated());
            assert_eq!(v.hardware_name(), Some("S57D_CAN"));
            assert_eq!(v.firmware(), &[1, 0, 9]);
            assert_eq!(v.boot(), Some(0x20));
        }
        other => panic!("unexpected {other:?}"),
    }
}

#[test]
fn holding_and_running_current() {
    let mut b = Bench::new();
    // Enabled at rest: holding current 50 % of 3200 mA.
    assert_eq!(
        b.one(Command::ReadVoltageCurrent),
        Response::VoltageCurrent {
            millivolts: 24_000,
            milliamps: 1600
        }
    );
    b.send(speed_mode(Direction::Ccw, 100, 0));
    assert_eq!(
        b.one(Command::ReadVoltageCurrent),
        Response::VoltageCurrent {
            millivolts: 24_000,
            milliamps: 3200
        }
    );
}

#[test]
fn encoder_carry_and_negative_positions() {
    let mut b = Bench::new();
    // 1.5 revolutions CW (negative).
    b.send(rel_pulses(Direction::Cw, 600, 0, 4800));
    b.advance_ms(1000);
    assert_eq!(b.position(), -0x6000);
    assert_eq!(
        b.one(Command::ReadEncoderCarry),
        Response::EncoderCarry {
            carry: -2,
            value: 0x2000
        }
    );
    assert_eq!(b.one(Command::ReadPulses), Response::Pulses(-4800));
}

// ----- configuration commands ---------------------------------------------------------

/// Every writable parameter: set it, expect success, read it back with `00H`.
#[test]
fn set_commands_ack_and_read_back() {
    let set_cmds = [
        Command::SetWorkMode(WorkMode::SrClose),
        Command::SetCurrent {
            milliamps: 2400,
            save: true,
        },
        Command::SetMicrostep(Microstep::new(32).expect("valid")),
        Command::SetEnLevel(EnLevel::Hold),
        Command::SetDirection(Direction::Ccw),
        Command::SetAutoScreenOff(true),
        Command::SetStallProtection(true),
        Command::SetInterpolation(false),
        Command::SetCanBitrate(CanBitrate::M1),
        Command::SetSlaveRespond {
            respond: true,
            active: false,
        },
        Command::SetGroupId(0x50),
        Command::SetKeyLock(true),
        Command::SetHomeParams(HomeParams {
            trigger_high: true,
            dir: Direction::Ccw,
            speed: 200,
            end_limit: true,
            mode: HomeMode::MechanicalLimit,
        }),
        Command::SetHomeOffsetCurrent {
            offset: 0x2000,
            milliamps: 600,
        },
        Command::SetPositionThreshold {
            enabled: false,
            threshold: 300,
        },
        Command::SetPid {
            pid_loop: PidLoop::Vfoc,
            pair: PidPair::KpKi,
            first: 100,
            second: 200,
        },
        Command::SetPid {
            pid_loop: PidLoop::Vfoc,
            pair: PidPair::KdKv,
            first: 300,
            second: 400,
        },
        Command::SetPid {
            pid_loop: PidLoop::Close,
            pair: PidPair::KpKi,
            first: 1,
            second: 2,
        },
        Command::SetPid {
            pid_loop: PidLoop::Close,
            pair: PidPair::KdKv,
            first: 3,
            second: 4,
        },
        Command::SetHeartbeat { timeout_ms: 5000 },
        Command::SetPulseDivider {
            high_start: true,
            period: 1000,
        },
        Command::SetSingleTurnHome(SingleTurnHome {
            mode: SingleTurnHomeMode::NearMode,
            zero: ZeroPointAction::Set,
            speed: 3,
            dir: Direction::Ccw,
        }),
        Command::SetHoldCurrent(HoldCurrent::from_percent(70).expect("valid")),
        Command::SetPositionErrorProtection {
            enabled: true,
            time: 100,
            errors: 14000,
        },
        Command::SetLimitRemap(true),
        Command::SetSyncMode(true),
        Command::SetPowerOnAutoRun(true),
    ];
    let mut b = Bench::disabled();
    for cmd in set_cmds {
        let reply = b.one(cmd);
        match cmd {
            Command::SetCurrent { .. } => {
                assert_eq!(reply, Response::Current(CurrentStatus::Saved));
            }
            Command::SetPowerOnAutoRun(_) => {
                assert_eq!(
                    reply,
                    Response::PowerOnAutoRun(mks_protocol::AutoRunStatus::Completed)
                );
            }
            _ => assert_eq!(reply, ack(cmd.code()), "{cmd}"),
        }
        let sub = match cmd {
            Command::SetPid { pair, .. } => Some(pair.as_byte()),
            _ => None,
        };
        let frames = b.raw(Command::ReadParam {
            code: cmd.code(),
            sub,
        });
        assert_eq!(frames.len(), 1);
        assert_eq!(
            Response::decode_param(&frames[0]).expect("decode"),
            ParamValue::Value(cmd),
            "read back {cmd}"
        );
    }
    // Checksum mode last (it changes the frame format) and CAN ID (it changes the ID).
    assert_eq!(b.one(Command::SetCanId(0x22)), ack(code::SET_CAN_ID));
    let f = b.frame(
        &Command::ReadParam {
            code: code::SET_CAN_ID,
            sub: None,
        }
        .encode(0x22)
        .expect("encode"),
    );
    assert_eq!(
        Response::decode_param(&f[0]).expect("decode"),
        ParamValue::Value(Command::SetCanId(0x22))
    );
    let p: &MotorParams = b.motor.params();
    assert_eq!(p.can_id, 0x22);
    assert_eq!(p.pid_vfoc, [100, 200, 300, 400]);
    assert_eq!(p.pid_close, [1, 2, 3, 4]);
}

#[test]
fn unreadable_param_reports_unsupported() {
    let mut b = Bench::disabled();
    for c in [code::CALIBRATE, code::GO_HOME, code::SET_GROUP_ID, 0x55] {
        let f = b.raw(Command::ReadParam { code: c, sub: None });
        assert_eq!(
            Response::decode_param(&f[0]).expect("decode"),
            ParamValue::Unsupported(c)
        );
    }
}

#[test]
fn current_without_saving() {
    let mut b = Bench::disabled();
    assert_eq!(
        b.one(Command::SetCurrent {
            milliamps: 1000,
            save: false
        }),
        Response::Current(CurrentStatus::NotSaved)
    );
    assert_eq!(b.motor.params().current_ma, 1000);
}

#[test]
fn in1_mode_is_rejected_on_57d() {
    let mut b = Bench::disabled();
    assert_eq!(b.one(Command::SetIn1Output(true)), nack(code::SET_IN1_MODE));
}

#[test]
fn user_id_write_and_read() {
    let mut b = Bench::disabled();
    assert_eq!(b.one(Command::WriteUserId(0xDEAD_BEEF)), ack(code::USER_ID));
    assert_eq!(b.one(Command::ReadUserId), Response::UserId(0xDEAD_BEEF));
}

#[test]
fn write_io_sets_outputs() {
    let mut b = Bench::disabled();
    b.motor.set_inputs(true, false);
    let cmd = Command::WriteIo {
        out1: OutputWrite::Set(true),
        out2: OutputWrite::Skip,
    };
    assert_eq!(b.one(cmd), ack(code::WRITE_IO));
    assert_eq!(
        b.one(Command::ReadIo),
        Response::Io(IoStatus { raw: 0b0101 })
    );
    let cmd = Command::WriteIo {
        out1: OutputWrite::Keep,
        out2: OutputWrite::Set(true),
    };
    b.one(cmd);
    assert_eq!(
        b.one(Command::ReadIo),
        Response::Io(IoStatus { raw: 0b1101 })
    );
}

#[test]
fn can_id_change_answers_with_old_id_then_new() {
    let mut b = Bench::disabled();
    let frames = b.raw(Command::SetCanId(5));
    assert_eq!(frames[0].id(), 1);
    assert_eq!(decode(&frames[0]), ack(code::SET_CAN_ID));
    // Old ID is no longer answered.
    assert!(b.raw(Command::ReadEnable).is_empty());
    let f = b.frame(&Command::ReadEnable.encode(5).expect("encode"));
    assert_eq!(f.len(), 1);
    assert_eq!(f[0].id(), 5);
}

#[test]
fn fixed_checksum_mode() {
    let mut b = Bench::disabled();
    assert_eq!(
        b.one(Command::SetChecksumMode(ChecksumMode::Fixed6B)),
        ack(code::SET_CHECKSUM_MODE)
    );
    // Frames with the 8-bit checksum are now ignored.
    assert!(b.raw(Command::ReadEnable).is_empty());
    let req = Command::ReadEnable
        .encode_with(ID, ChecksumMode::Fixed6B)
        .expect("encode");
    let f = b.frame(&req);
    assert_eq!(f.len(), 1);
    assert_eq!(
        Response::decode_with(&f[0], ChecksumMode::Fixed6B).expect("decode"),
        Response::Enabled(false)
    );
}

#[test]
fn restore_defaults_and_restart() {
    let mut b = Bench::new();
    b.one(Command::SetCurrent {
        milliamps: 1000,
        save: true,
    });
    b.send(rel_pulses(Direction::Ccw, 600, 0, 4800)); // 1.5 rev
    b.advance_ms(500);
    assert_eq!(b.one(Command::SetZero), ack(code::SET_ZERO));
    assert_eq!(b.one(Command::Restart), ack(code::RESTART));
    // Restart disables the motor and the accumulated value restarts from the
    // single-turn angle (raw 1.5 rev -> 0.5 rev).
    assert_eq!(b.one(Command::ReadEnable), Response::Enabled(false));
    assert_eq!(b.position(), 0x2000);
    assert_eq!(b.motor.params().current_ma, 1000);

    assert_eq!(b.one(Command::RestoreDefaults), ack(code::RESTORE_DEFAULTS));
    assert_eq!(*b.motor.params(), MotorParams::default());
    assert_eq!(b.motor.params().work_mode, WorkMode::CrVfoc);
}

// ----- addressing and malformed frames --------------------------------------------------

#[test]
fn ignores_bad_crc_unknown_codes_and_other_ids() {
    let mut b = Bench::new();
    let good = Command::ReadEnable.encode(ID).expect("encode");
    let bad = Frame::new(ID, &[good.data()[0], good.data()[1] ^ 0xFF]).expect("frame");
    assert!(b.frame(&bad).is_empty());
    assert!(
        b.frame(&Frame::with_crc(ID, &[0x77]).expect("frame"))
            .is_empty()
    );
    assert!(b.frame(&Frame::new(ID, &[]).expect("frame")).is_empty());
    assert!(
        b.frame(&Command::ReadEnable.encode(2).expect("encode"))
            .is_empty()
    );
    // Invalid parameter (work mode 9) is ignored as well.
    assert!(
        b.frame(&Frame::with_crc(ID, &[0x82, 9]).expect("frame"))
            .is_empty()
    );
    assert_eq!(b.one(Command::ReadEnable), Response::Enabled(true));
}

#[test]
fn broadcast_and_group_are_executed_but_not_answered() {
    let mut b = Bench::disabled();
    assert!(
        b.frame(&Command::Enable(true).encode(0).expect("encode"))
            .is_empty()
    );
    assert_eq!(b.one(Command::ReadEnable), Response::Enabled(true));
    b.one(Command::SetGroupId(0x50));
    let mv = rel_pulses(Direction::Ccw, 600, 0, 3200);
    assert!(b.frame(&mv.encode(0x50).expect("encode")).is_empty());
    // No completion either, but the move happens.
    assert!(b.advance_ms(200).is_empty());
    assert_eq!(b.position(), 0x4000);
}

// ----- enable / emergency stop ---------------------------------------------------------

#[test]
fn enable_and_disable() {
    let mut b = Bench::disabled();
    assert_eq!(b.one(Command::Enable(true)), ack(code::ENABLE));
    assert_eq!(b.one(Command::ReadEnable), Response::Enabled(true));
    b.send(speed_mode(Direction::Ccw, 100, 0));
    assert_eq!(b.one(Command::Enable(false)), ack(code::ENABLE));
    // Disabling stops the motor without a completion message.
    assert!(b.advance_ms(100).is_empty());
    assert_eq!(b.speed(), 0);
}

#[test]
fn pulse_interface_mode_rejects_bus_control() {
    let mut b = Bench::new();
    b.one(Command::SetWorkMode(WorkMode::CrVfoc));
    assert_eq!(b.one(Command::Enable(true)), nack(code::ENABLE));
    assert_eq!(
        b.one(rel_pulses(Direction::Ccw, 100, 2, 100)),
        motion(code::MOVE_RELATIVE_PULSES, MotionStatus::Failed)
    );
    assert_eq!(
        b.one(Command::EmergencyStop { priority: false }),
        nack(code::EMERGENCY_STOP)
    );
    assert_eq!(b.status(), MotorStatus::QueryFailed);
}

#[test]
fn work_mode_cannot_change_while_moving() {
    let mut b = Bench::new();
    b.send(speed_mode(Direction::Ccw, 100, 0));
    assert_eq!(
        b.one(Command::SetWorkMode(WorkMode::SrOpen)),
        nack(code::SET_WORK_MODE)
    );
}

#[test]
fn motion_fails_when_disabled() {
    let mut b = Bench::disabled();
    for cmd in [
        speed_mode(Direction::Ccw, 100, 2),
        rel_pulses(Direction::Ccw, 100, 2, 100),
        Command::MoveAbsolutePulses {
            speed: 100,
            acc: 2,
            position: 100,
        },
        Command::MoveRelativeAxis {
            speed: 100,
            acc: 2,
            delta: 100,
        },
        Command::MoveAbsoluteAxis {
            speed: 100,
            acc: 2,
            position: 100,
        },
    ] {
        assert_eq!(b.one(cmd), motion(cmd.code(), MotionStatus::Failed));
    }
    assert_eq!(
        b.one(Command::GoHome(GoHomeMode::Home)),
        Response::GoHome(GoHomeStatus::Failed)
    );
}

#[test]
fn emergency_stop_stops_immediately() {
    let mut b = Bench::new();
    b.send(speed_mode(Direction::Ccw, 1000, 0));
    b.advance_ms(100);
    assert_eq!(b.speed(), 1000);
    assert_eq!(
        b.one(Command::EmergencyStop { priority: true }),
        ack(code::EMERGENCY_STOP)
    );
    assert_eq!(b.speed(), 0);
    assert_eq!(b.status(), MotorStatus::Stopped);
    assert!(b.advance_ms(100).is_empty());
}

// ----- speed mode -------------------------------------------------------------------------

#[test]
fn speed_mode_ramps_with_acceleration() {
    let mut b = Bench::new();
    // acc 236 = 1000 rpm/s (manual 9.1 example).
    assert_eq!(
        b.one(speed_mode(Direction::Ccw, 1000, 236)),
        motion(code::SPEED_MODE, MotionStatus::Started)
    );
    b.advance_ms(500);
    assert_eq!(b.speed(), 500);
    assert_eq!(b.status(), MotorStatus::Accelerating);
    b.advance_ms(600);
    assert_eq!(b.speed(), 1000);
    assert_eq!(b.status(), MotorStatus::FullSpeed);
    // Ramp 1 s at avg 500 rpm = 8.333 rev, plus 0.1 s at 1000 rpm = 1.667 rev -> 10 rev.
    let pos = b.position();
    assert!((pos - 10 * 0x4000).abs() < 200, "{pos}");

    // Reverse direction: speed ramps through zero.
    b.one(speed_mode(Direction::Cw, 500, 236));
    b.advance_ms(1000);
    assert_eq!(b.speed(), 0);
    b.advance_ms(600);
    assert_eq!(b.speed(), -500);
}

#[test]
fn speed_mode_stop_with_deceleration() {
    let mut b = Bench::new();
    b.send(speed_mode(Direction::Cw, 600, 0));
    b.advance_ms(10);
    assert_eq!(b.speed(), -600);
    let stop = Command::stop_speed_mode(236);
    assert_eq!(b.one(stop), motion(code::SPEED_MODE, MotionStatus::Started));
    b.advance_ms(300);
    assert_eq!(b.speed(), -300);
    assert_eq!(b.status(), MotorStatus::Decelerating);
    let (ms, r) = b.run_until_reply(1000);
    assert!((299..=301).contains(&ms), "{ms}");
    assert_eq!(r, vec![motion(code::SPEED_MODE, MotionStatus::Completed)]);
    assert_eq!(b.speed(), 0);
}

#[test]
fn speed_mode_immediate_stop_and_idle_stop() {
    let mut b = Bench::new();
    b.send(speed_mode(Direction::Ccw, 600, 0));
    b.advance_ms(10);
    assert_eq!(
        b.send(Command::stop_speed_mode(0)),
        vec![
            motion(code::SPEED_MODE, MotionStatus::Started),
            motion(code::SPEED_MODE, MotionStatus::Completed)
        ]
    );
    assert_eq!(b.speed(), 0);
    // Stop while standing still: completed at once.
    assert_eq!(
        b.send(Command::stop_speed_mode(2)),
        vec![motion(code::SPEED_MODE, MotionStatus::Completed)]
    );
}

#[test]
fn speed_mode_with_run_time_completes() {
    let mut b = Bench::new();
    let cmd = Command::SpeedMode {
        dir: Direction::Ccw,
        speed: 300,
        acc: 0,
        run_time: Some(50), // 500 ms
    };
    assert_eq!(b.one(cmd), motion(code::SPEED_MODE, MotionStatus::Started));
    let (ms, r) = b.run_until_reply(2000);
    assert!((499..=501).contains(&ms), "{ms}");
    assert_eq!(r, vec![motion(code::SPEED_MODE, MotionStatus::Completed)]);
    // 300 rpm for 0.5 s = 2.5 rev.
    assert_eq!(b.position(), 0xA000);
}

#[test]
fn speed_is_clamped_to_work_mode_maximum() {
    let mut b = Bench::new();
    b.motor.set_enabled(false);
    b.one(Command::SetWorkMode(WorkMode::SrOpen));
    b.one(Command::Enable(true));
    b.send(speed_mode(Direction::Ccw, 3000, 0));
    b.advance_ms(1);
    assert_eq!(b.speed(), 400);
}

// ----- position modes -------------------------------------------------------------------------

#[test]
fn relative_pulses_one_revolution() {
    let mut b = Bench::new();
    // 3200 pulses = 1 rev at 16 microsteps; 600 rpm without ramp = 100 ms.
    assert_eq!(
        b.one(rel_pulses(Direction::Ccw, 600, 0, 3200)),
        motion(code::MOVE_RELATIVE_PULSES, MotionStatus::Started)
    );
    assert_eq!(b.status(), MotorStatus::Accelerating);
    let (ms, r) = b.run_until_reply(1000);
    assert!((99..=101).contains(&ms), "{ms}");
    assert_eq!(
        r,
        vec![motion(code::MOVE_RELATIVE_PULSES, MotionStatus::Completed)]
    );
    assert_eq!(b.position(), 0x4000);
    assert_eq!(b.one(Command::ReadPulses), Response::Pulses(3200));
    assert_eq!(b.status(), MotorStatus::Stopped);
}

#[test]
fn trapezoidal_profile_timing() {
    let mut b = Bench::new();
    // acc 236 = 1000 rpm/s, 600 rpm: ramps of 0.6 s each covering 3 rev each.
    // 10 rev total -> 4 rev cruise at 10 rev/s = 0.4 s -> 1.6 s total.
    b.send(rel_pulses(Direction::Ccw, 600, 236, 32_000));
    b.advance_ms(300);
    assert_eq!(b.speed(), 300);
    assert_eq!(b.status(), MotorStatus::Accelerating);
    b.advance_ms(500);
    assert_eq!(b.speed(), 600);
    assert_eq!(b.status(), MotorStatus::FullSpeed);
    b.advance_ms(500);
    assert_eq!(b.status(), MotorStatus::Decelerating);
    let (ms, r) = b.run_until_reply(2000);
    let total = 1300 + ms;
    assert!((1560..=1640).contains(&total), "{total}");
    assert_eq!(
        r,
        vec![motion(code::MOVE_RELATIVE_PULSES, MotionStatus::Completed)]
    );
    assert_eq!(b.position(), 10 * 0x4000);
}

#[test]
fn microstep_changes_pulse_scale() {
    let mut b = Bench::new();
    b.one(Command::SetMicrostep(Microstep::new(8).expect("valid")));
    b.send(rel_pulses(Direction::Cw, 100, 0, 1600)); // 1 rev at 8 microsteps
    b.advance_ms(2000);
    assert_eq!(b.position(), -0x4000);
}

#[test]
fn absolute_pulses() {
    let mut b = Bench::new();
    let cmd = Command::MoveAbsolutePulses {
        speed: 600,
        acc: 2,
        position: -1600,
    };
    assert_eq!(
        b.one(cmd),
        motion(code::MOVE_ABSOLUTE_PULSES, MotionStatus::Started)
    );
    let (_, r) = b.run_until_reply(5000);
    assert_eq!(
        r,
        vec![motion(code::MOVE_ABSOLUTE_PULSES, MotionStatus::Completed)]
    );
    assert_eq!(b.position(), -0x2000);
    // Moving to the current position completes at once.
    assert_eq!(b.send(cmd).len(), 1);
    assert_eq!(
        b.advance_ms(1),
        vec![motion(code::MOVE_ABSOLUTE_PULSES, MotionStatus::Completed)]
    );
}

#[test]
fn relative_axis_manual_example() {
    let mut b = Bench::new();
    b.send(Command::MoveAbsoluteAxis {
        speed: 600,
        acc: 0,
        position: 0x8000,
    });
    b.advance_ms(1000);
    assert_eq!(b.position(), 0x8000);
    // Manual 11.3.1: at 0x8000, relative +0x4000 -> 0xC000, then -0x4000 -> 0x8000.
    let cmd = Command::MoveRelativeAxis {
        speed: 600,
        acc: 2,
        delta: 0x4000,
    };
    assert_eq!(
        b.one(cmd),
        motion(code::MOVE_RELATIVE_AXIS, MotionStatus::Started)
    );
    let (_, r) = b.run_until_reply(5000);
    assert_eq!(
        r,
        vec![motion(code::MOVE_RELATIVE_AXIS, MotionStatus::Completed)]
    );
    assert_eq!(b.position(), 0xC000);
    b.send(Command::MoveRelativeAxis {
        speed: 600,
        acc: 2,
        delta: -0x4000,
    });
    b.run_until_reply(5000);
    assert_eq!(b.position(), 0x8000);
}

#[test]
fn absolute_axis_real_time_update() {
    let mut b = Bench::new();
    b.send(Command::MoveAbsoluteAxis {
        speed: 300,
        acc: 2,
        position: 0x7F_8000,
    });
    b.advance_ms(500);
    assert!(b.position() > 0);
    // New target behind the motor: it brakes, reverses and completes only once.
    assert_eq!(
        b.one(Command::MoveAbsoluteAxis {
            speed: 600,
            acc: 2,
            position: -0x4000,
        }),
        motion(code::MOVE_ABSOLUTE_AXIS, MotionStatus::Started)
    );
    let (_, r) = b.run_until_reply(10_000);
    assert_eq!(
        r,
        vec![motion(code::MOVE_ABSOLUTE_AXIS, MotionStatus::Completed)]
    );
    assert_eq!(b.position(), -0x4000);
    assert!(b.advance_ms(1000).is_empty());
}

#[test]
fn position_stop_with_deceleration() {
    let mut b = Bench::new();
    b.send(rel_pulses(Direction::Ccw, 600, 0, 320_000));
    b.advance_ms(100);
    let stop = rel_pulses(Direction::Ccw, 0, 236, 0);
    assert_eq!(
        b.one(stop),
        motion(code::MOVE_RELATIVE_PULSES, MotionStatus::Started)
    );
    let (ms, r) = b.run_until_reply(2000);
    assert!((599..=601).contains(&ms), "{ms}");
    assert_eq!(
        r,
        vec![motion(code::MOVE_RELATIVE_PULSES, MotionStatus::Completed)]
    );
    // 0.1 s at 600 rpm (1 rev) + ramp 0.6 s avg 300 rpm (3 rev).
    let pos = b.position();
    assert!((pos - 4 * 0x4000).abs() < 200, "{pos}");
}

// ----- response configuration (8CH) and sync mode (4AH/4BH) ---------------------------------------

#[test]
fn respond_without_active_suppresses_completion() {
    let mut b = Bench::new();
    b.one(Command::SetSlaveRespond {
        respond: true,
        active: false,
    });
    assert_eq!(
        b.send(rel_pulses(Direction::Ccw, 600, 0, 3200)),
        vec![motion(code::MOVE_RELATIVE_PULSES, MotionStatus::Started)]
    );
    assert!(b.advance_ms(500).is_empty());
    assert_eq!(b.position(), 0x4000);
}

#[test]
fn no_respond_suppresses_motion_replies_only() {
    let mut b = Bench::new();
    b.one(Command::SetSlaveRespond {
        respond: false,
        active: false,
    });
    assert!(b.send(rel_pulses(Direction::Ccw, 600, 0, 3200)).is_empty());
    assert_eq!(b.status(), MotorStatus::Accelerating);
    assert!(b.advance_ms(500).is_empty());
    assert_eq!(b.status(), MotorStatus::Stopped);
    assert_eq!(b.one(Command::ReadEnable), Response::Enabled(true));
}

#[test]
fn sync_mode_waits_for_sync_execute() {
    let mut b = Bench::new();
    b.one(Command::SetSyncMode(true));
    assert_eq!(
        b.one(rel_pulses(Direction::Ccw, 600, 0, 3200)),
        motion(code::MOVE_RELATIVE_PULSES, MotionStatus::SyncReceived)
    );
    assert!(b.advance_ms(200).is_empty());
    assert_eq!(b.position(), 0);
    // 4BH is broadcast and never answered.
    assert!(
        b.frame(&Command::SyncExecute.encode(0).expect("encode"))
            .is_empty()
    );
    let (_, r) = b.run_until_reply(500);
    assert_eq!(
        r,
        vec![motion(code::MOVE_RELATIVE_PULSES, MotionStatus::Completed)]
    );
    assert_eq!(b.position(), 0x4000);
}

// ----- homing, zero, calibration ------------------------------------------------------------

#[test]
fn go_home_sets_zero() {
    let mut b = Bench::new();
    b.motor.set_home_travel(0x4000);
    b.send(rel_pulses(Direction::Ccw, 600, 0, 3200));
    b.advance_ms(200);
    assert_eq!(
        b.one(Command::GoHome(GoHomeMode::Home)),
        Response::GoHome(GoHomeStatus::Started)
    );
    assert_eq!(b.status(), MotorStatus::Homing);
    assert_eq!(
        b.one(Command::ReadHomeStatus),
        Response::HomeStatus {
            single_turn: HomeState::Failed,
            homing: Some(HomeState::InProgress)
        }
    );
    // Motion commands are rejected while homing.
    assert_eq!(
        b.one(rel_pulses(Direction::Ccw, 100, 0, 10)),
        motion(code::MOVE_RELATIVE_PULSES, MotionStatus::Failed)
    );
    // Default home speed 100 rpm, 1 rev CW with ~357 rpm/s ramps -> ~0.88 s.
    let (ms, r) = b.run_until_reply(2000);
    assert!((850..=900).contains(&ms), "{ms}");
    assert_eq!(r, vec![Response::GoHome(GoHomeStatus::Completed)]);
    assert_eq!(b.position(), 0);
    assert_eq!(
        b.one(Command::ReadHomeStatus),
        Response::HomeStatus {
            single_turn: HomeState::Failed,
            homing: Some(HomeState::Success)
        }
    );
    // The raw encoder still reflects the physical travel (1 rev CCW, 1 rev CW).
    assert_eq!(b.one(Command::ReadEncoderRaw), Response::EncoderRaw(0));
}

#[test]
fn coordinate_zeroing_returns_to_zero() {
    let mut b = Bench::new();
    b.send(rel_pulses(Direction::Ccw, 600, 0, 1600));
    b.advance_ms(200);
    assert_eq!(b.position(), 0x2000);
    assert_eq!(
        b.one(Command::GoHome(GoHomeMode::CoordinateZero)),
        Response::GoHome(GoHomeStatus::Started)
    );
    let (_, r) = b.run_until_reply(2000);
    assert_eq!(r, vec![Response::GoHome(GoHomeStatus::Completed)]);
    assert_eq!(b.position(), 0);
}

#[test]
fn set_zero() {
    let mut b = Bench::new();
    b.send(rel_pulses(Direction::Ccw, 600, 0, 1600));
    // Not while moving.
    assert_eq!(b.one(Command::SetZero), nack(code::SET_ZERO));
    b.advance_ms(200);
    assert_eq!(b.one(Command::SetZero), ack(code::SET_ZERO));
    assert_eq!(b.position(), 0);
    assert_eq!(b.one(Command::ReadEncoderRaw), Response::EncoderRaw(0x2000));
}

#[test]
fn calibration_takes_time_then_succeeds() {
    let mut b = Bench::disabled();
    assert_eq!(
        b.one(Command::Calibrate),
        Response::Calibration(CalibrationStatus::Calibrating)
    );
    assert_eq!(b.status(), MotorStatus::Calibrating);
    assert_eq!(
        b.one(Command::Calibrate),
        Response::Calibration(CalibrationStatus::Failed)
    );
    assert!(b.advance_ms(2999).is_empty());
    assert_eq!(
        b.advance_ms(1),
        vec![Response::Calibration(CalibrationStatus::Success)]
    );
    assert_eq!(b.status(), MotorStatus::Stopped);
}

// ----- stall protection ---------------------------------------------------------------------

#[test]
fn locked_rotor_trips_stall_protection() {
    let mut b = Bench::new();
    b.one(Command::SetStallProtection(true));
    b.motor.set_rotor_locked(true);
    b.send(rel_pulses(Direction::Ccw, 600, 0, 32_000));
    // 1/16 rev of error at 600 rpm takes ~6 ms.
    let (_, r) = b.run_until_reply(100);
    assert_eq!(
        r,
        vec![motion(code::MOVE_RELATIVE_PULSES, MotionStatus::Failed)]
    );
    assert_eq!(b.one(Command::ReadStall), Response::Stalled(true));
    assert_eq!(b.one(Command::ReadEnable), Response::Enabled(false));
    assert_eq!(b.position(), 0);
    // Cannot enable or move while stalled.
    assert_eq!(b.one(Command::Enable(true)), nack(code::ENABLE));
    assert_eq!(b.one(Command::ReleaseStall), ack(code::RELEASE_STALL));
    assert_eq!(b.one(Command::ReadStall), Response::Stalled(false));
    assert_eq!(b.one(Command::Enable(true)), ack(code::ENABLE));
}

#[test]
fn locked_rotor_without_protection_builds_angle_error() {
    let mut b = Bench::new();
    b.motor.set_rotor_locked(true);
    b.send(speed_mode(Direction::Ccw, 60, 0)); // 1 rev/s
    b.advance_ms(250);
    assert_eq!(b.speed(), 0);
    assert_eq!(b.position(), 0);
    assert_eq!(b.one(Command::ReadAngleError), Response::AngleError(12_800));
    assert_eq!(b.one(Command::ReadStall), Response::Stalled(false));
    // Freeing the rotor lets the shaft catch up.
    b.motor.set_rotor_locked(false);
    assert_eq!(b.one(Command::ReadAngleError), Response::AngleError(0));
    assert_eq!(b.position(), 0x1000);
}

#[test]
fn position_error_protection() {
    let mut b = Bench::new();
    b.one(Command::SetPositionErrorProtection {
        enabled: true,
        time: 10,
        errors: 7000, // 90°
    });
    b.motor.set_rotor_locked(true);
    b.send(speed_mode(Direction::Ccw, 60, 0));
    b.advance_ms(200);
    assert_eq!(b.one(Command::ReadEnable), Response::Enabled(true));
    b.advance_ms(100);
    assert_eq!(b.one(Command::ReadStall), Response::Stalled(true));
}

#[test]
fn forced_stall_protection() {
    let mut b = Bench::new();
    b.motor.trigger_stall_protection();
    assert_eq!(b.one(Command::ReadStall), Response::Stalled(true));
    assert_eq!(b.one(Command::ReadEnable), Response::Enabled(false));
    assert!(b.motor.state().stalled);
}

// ----- periodic reports and heartbeat ---------------------------------------------------------

#[test]
fn auto_report_sends_periodically() {
    let mut b = Bench::disabled();
    assert_eq!(
        b.one(Command::SetAutoReport {
            code: code::READ_ENABLE,
            interval_ms: 100
        }),
        Response::AutoReport {
            code: code::READ_ENABLE,
            status: AckStatus::Success
        }
    );
    assert!(b.advance_ms(99).is_empty());
    assert_eq!(b.advance_ms(1), vec![Response::Enabled(false)]);
    assert_eq!(b.advance_ms(250).len(), 2);
    b.one(Command::SetAutoReport {
        code: code::READ_ENABLE,
        interval_ms: 0,
    });
    assert!(b.advance_ms(500).is_empty());
    // Not a read-only parameter.
    assert_eq!(
        b.one(Command::SetAutoReport {
            code: code::SET_WORK_MODE,
            interval_ms: 10
        }),
        Response::AutoReport {
            code: code::SET_WORK_MODE,
            status: AckStatus::Failed
        }
    );
}

#[test]
fn heartbeat_timeout_stops_motor() {
    let mut b = Bench::new();
    b.one(Command::SetHeartbeat { timeout_ms: 200 });
    b.send(speed_mode(Direction::Ccw, 100, 0));
    b.advance_ms(150);
    assert_eq!(b.speed(), 100); // this read is a heartbeat
    b.advance_ms(150);
    assert_eq!(b.speed(), 100);
    b.advance_ms(250);
    assert_eq!(b.speed(), 0);
}

#[test]
fn state_snapshot() {
    let mut b = Bench::new();
    b.send(speed_mode(Direction::Cw, 120, 0));
    b.advance_ms(500);
    let s = b.motor.state();
    assert_eq!(s.can_id, ID);
    assert!(s.enabled);
    assert_eq!(s.speed_rpm, -120.0);
    assert_eq!(s.position, -0x4000);
    assert_eq!(s.status, MotorStatus::FullSpeed);
    assert!(!s.homing && !s.calibrating && !s.stalled && s.calibrated);
}
