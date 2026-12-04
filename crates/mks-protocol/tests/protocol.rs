//! Protocol tests: manual examples, round trips for every command, response decoding
//! and property tests.

use mks_protocol::{
    AckStatus, AutoRunStatus, CalibrationStatus, CanBitrate, ChecksumMode, Command, CurrentStatus,
    DecodeError, Direction, EnLevel, EncodeError, Frame, FrameDirection, GoHomeMode, GoHomeStatus,
    HoldCurrent, HomeMode, HomeParams, HomeState, Microstep, MotionStatus, MotorStatus,
    OutputWrite, ParamValue, PidLoop, PidPair, Response, SingleTurnHome, SingleTurnHomeMode,
    WorkMode, ZeroPointAction, describe,
};
use proptest::prelude::*;

/// Parses `"01 F6 01 40 02 3A"` (ID followed by data bytes incl. CRC) into a frame.
fn hex_frame(s: &str) -> Frame {
    let bytes: Vec<u8> = s
        .split_whitespace()
        .map(|b| u8::from_str_radix(b, 16).expect("hex byte"))
        .collect();
    let (id, data) = bytes.split_first().expect("non-empty");
    Frame::new(u16::from(*id), data).expect("valid frame")
}

/// Asserts that `cmd` encodes to the manual example `s` and that `s` decodes to `cmd`.
#[track_caller]
fn assert_manual(s: &str, cmd: Command) {
    let frame = hex_frame(s);
    assert!(frame.has_valid_crc(), "manual example {s} has a bad CRC");
    assert_eq!(cmd.encode(frame.id()), Ok(frame), "encode {cmd:?}");
    assert_eq!(Command::decode(&frame), Ok(cmd), "decode {s}");
}

#[track_caller]
fn assert_response(s: &str, resp: Response) {
    let frame = hex_frame(s);
    assert!(frame.has_valid_crc(), "response {s} has a bad CRC");
    assert_eq!(Response::decode(&frame), Ok(resp), "decode {s}");
}

fn resp_frame(id: u16, payload: &[u8]) -> Frame {
    Frame::with_crc(id, payload).expect("valid frame")
}

// ---------------------------------------------------------------------------
// Manual examples (MKS SERVO42D/57D CAN User Manual V1.0.9)
// ---------------------------------------------------------------------------

#[test]
fn manual_read_commands() {
    // Part 4 / 5.1.1
    assert_manual("01 30 31", Command::ReadEncoderCarry);
    // 11.3.3
    assert_manual("01 31 32", Command::ReadEncoderAddition);
    // 11.2.3
    assert_manual("01 33 34", Command::ReadPulses);
    // 5.1.7
    assert_manual("01 3A 3B", Command::ReadEnable);
    // 5.1.9
    assert_manual(
        "01 01 31 03 E8 1E",
        Command::SetAutoReport {
            code: 0x31,
            interval_ms: 1000,
        },
    );
}

#[test]
fn manual_config_commands() {
    // 1.11.1 CRC example: 01 83 0C 80 10 (3200 mA)
    assert_manual(
        "01 83 0C 80 10",
        Command::SetCurrent {
            milliamps: 3200,
            save: true,
        },
    );
    assert_manual("01 82 05 88", Command::SetWorkMode(WorkMode::SrVfoc));
    // 12.3.3 broadcast
    assert_manual("00 82 05 87", Command::SetWorkMode(WorkMode::SrVfoc));
    assert_manual("00 4A 01 4B", Command::SetSyncMode(true));
    assert_manual("00 4B 4B", Command::SyncExecute);
    // 8.2
    assert_manual("01 9E 00 9F", Command::SetLimitRemap(false));
    // 5.4.2
    assert_manual(
        "01 9D 01 00 14 36 B0 99",
        Command::SetPositionErrorProtection {
            enabled: true,
            time: 0x14,
            errors: 0x36B0,
        },
    );
    // 10.5
    assert_manual("01 FF C8 C8", Command::SetPowerOnAutoRun(true));
    assert_manual("01 FF CA CA", Command::SetPowerOnAutoRun(false));
}

#[test]
fn manual_homing_commands() {
    let home = |end_limit, mode| HomeParams {
        trigger_high: false,
        dir: Direction::Cw,
        speed: 100,
        end_limit,
        mode,
    };
    // 7.4, 7.5, 7.6, 8.2
    assert_manual(
        "01 90 00 00 00 64 00 00 F5",
        Command::SetHomeParams(home(false, HomeMode::Switch)),
    );
    assert_manual(
        "01 90 00 00 00 64 00 01 F6",
        Command::SetHomeParams(home(false, HomeMode::MechanicalLimit)),
    );
    assert_manual(
        "01 90 00 00 00 64 00 02 F7",
        Command::SetHomeParams(home(false, HomeMode::SingleTurn)),
    );
    assert_manual(
        "01 90 00 00 00 64 01 00 F6",
        Command::SetHomeParams(home(true, HomeMode::Switch)),
    );
    // 7.5
    assert_manual(
        "01 94 00 00 20 00 02 58 0F",
        Command::SetHomeOffsetCurrent {
            offset: 0x2000,
            milliamps: 600,
        },
    );
    // 7.6
    assert_manual(
        "01 9A 02 01 02 00 A0",
        Command::SetSingleTurnHome(SingleTurnHome {
            mode: SingleTurnHomeMode::NearMode,
            zero: ZeroPointAction::Set,
            speed: 2,
            dir: Direction::Cw,
        }),
    );
    // 7.3.6: "01 91 92" and "01 91 00 92" are equivalent.
    assert_manual("01 91 00 92", Command::GoHome(GoHomeMode::Home));
    assert_eq!(
        Command::decode(&hex_frame("01 91 92")),
        Ok(Command::GoHome(GoHomeMode::Home))
    );
    assert_manual("01 91 01 93", Command::GoHome(GoHomeMode::CoordinateZero));
    assert_manual("01 92 93", Command::SetZero);
}

#[test]
fn manual_speed_mode() {
    let speed = |dir, speed, acc| Command::SpeedMode {
        dir,
        speed,
        acc,
        run_time: None,
    };
    // 10.1
    assert_manual("01 F6 01 40 02 3A", speed(Direction::Ccw, 320, 2));
    assert_manual("01 F6 81 40 02 BA", speed(Direction::Cw, 320, 2));
    // 10.4
    assert_manual("01 F6 01 2C 02 26", speed(Direction::Ccw, 300, 2));
    // 12.3.3
    assert_manual("01 F6 02 80 02 7B", speed(Direction::Ccw, 640, 2));
    // 10.2 stop
    assert_manual("01 F6 00 00 02 F9", Command::stop_speed_mode(2));
    assert_manual("01 F6 00 00 00 F7", Command::stop_speed_mode(0));
    // Timed run (layout from 10.1, no example in the manual).
    let cmd = Command::SpeedMode {
        dir: Direction::Cw,
        speed: 100,
        acc: 5,
        run_time: Some(500),
    };
    let f = cmd.encode(1).expect("encode");
    assert_eq!(f.payload(), &[0xF6, 0x80, 0x64, 0x05, 0x00, 0x01, 0xF4]);
}

#[test]
fn manual_position_commands() {
    let rel = |dir, speed, acc, pulses| Command::MoveRelativePulses {
        dir,
        speed,
        acc,
        pulses,
    };
    // 11.1.1
    assert_manual(
        "01 FD 01 40 02 00 FA 00 3B",
        rel(Direction::Ccw, 0x140, 2, 0xFA00),
    );
    assert_manual(
        "01 FD 81 40 02 00 FA 00 BB",
        rel(Direction::Cw, 0x140, 2, 0xFA00),
    );
    // 11.1.3
    assert_manual(
        "01 FD 01 2C 02 04 E2 00 13",
        rel(Direction::Ccw, 300, 2, 320_000),
    );
    assert_manual("01 FD 00 00 02 00 00 00 00", rel(Direction::Ccw, 0, 2, 0));
    // 11.1.2
    assert_manual("01 FD 00 00 04 00 00 00 02", rel(Direction::Ccw, 0, 4, 0));
    // 8.3 / 8.4
    assert_manual(
        "01 FD 81 2C 02 7F 00 00 2C",
        rel(Direction::Cw, 300, 2, 0x7F_0000),
    );
    assert_manual(
        "01 FD 01 2C 02 7F 00 00 AC",
        rel(Direction::Ccw, 300, 2, 0x7F_0000),
    );
    // 5.2.15 group / broadcast IDs, 12.1, 12.2, 12.3.3
    assert_manual(
        "51 FD 01 2C 64 00 0C 80 6B",
        rel(Direction::Ccw, 300, 100, 3200),
    );
    assert_manual(
        "00 FD 01 2C 02 00 0C 80 B8",
        rel(Direction::Ccw, 300, 2, 3200),
    );
    assert_manual(
        "02 FD 80 64 02 04 E2 00 CB",
        rel(Direction::Cw, 100, 2, 320_000),
    );

    let abs = |speed, acc, position| Command::MoveAbsolutePulses {
        speed,
        acc,
        position,
    };
    // 11.2.1 – 11.2.3
    assert_manual("01 FE 02 58 02 00 0C 80 E7", abs(600, 2, 0x0C80));
    assert_manual("01 FE 02 58 02 FF F3 80 CD", abs(600, 2, -0x0C80));
    assert_manual("01 FE 00 00 04 00 00 00 03", abs(0, 4, 0));
    assert_manual("01 FE 00 00 00 00 00 00 FF", abs(0, 0, 0));
    assert_manual("01 FE 01 2C 02 01 00 00 2F", abs(300, 2, 0x10000));

    let rel_axis = |speed, acc, delta| Command::MoveRelativeAxis { speed, acc, delta };
    // 11.3
    assert_manual("01 F4 02 58 02 00 40 00 91", rel_axis(600, 2, 0x4000));
    // Manual erratum (11.3.1): the example prints CRC 0x09, but
    // (0x01 + 0xF4 + 0x02 + 0x58 + 0x02 + 0xFF + 0xC0 + 0x00) & 0xFF = 0x10.
    assert!(!hex_frame("01 F4 02 58 02 FF C0 00 09").has_valid_crc());
    assert_manual("01 F4 02 58 02 FF C0 00 10", rel_axis(600, 2, -0x4000));
    assert_manual("01 F4 00 00 04 00 00 00 F9", rel_axis(0, 4, 0));
    assert_manual("01 F4 00 00 00 00 00 00 F5", rel_axis(0, 0, 0));
    assert_manual("01 F4 01 2C 02 02 80 00 A6", rel_axis(300, 2, 0x28000));
    // Manual erratum (11.3.3 step 4): printed CRC 0xF6, correct is 0xF7.
    assert!(!hex_frame("01 F4 00 00 02 00 00 00 F6").has_valid_crc());
    assert_manual("01 F4 00 00 02 00 00 00 F7", rel_axis(0, 2, 0));

    let abs_axis = |speed, acc, position| Command::MoveAbsoluteAxis {
        speed,
        acc,
        position,
    };
    // 11.4
    assert_manual("01 F5 02 58 02 00 40 00 92", abs_axis(600, 2, 0x4000));
    assert_manual("01 F5 02 58 02 FF C0 00 11", abs_axis(600, 2, -0x4000));
    assert_manual("01 F5 00 00 04 00 00 00 FA", abs_axis(0, 4, 0));
    assert_manual("01 F5 00 00 00 00 00 00 F6", abs_axis(0, 0, 0));
    assert_manual("01 F5 01 2C 02 02 80 00 A7", abs_axis(300, 2, 0x28000));
    assert_manual("01 F5 01 2C 02 7F 80 00 24", abs_axis(300, 2, 0x7F8000));
    assert_manual("01 F5 02 58 02 02 80 00 D4", abs_axis(600, 2, 0x28000));
    // Manual erratum (11.4.3 step 5): printed as "01 F5 00 00 02 00 00 00 00 F8" with one
    // zero byte too many; the 8-byte form below has the printed CRC 0xF8.
    assert_manual("01 F5 00 00 02 00 00 00 F8", abs_axis(0, 2, 0));

    // 9.2.3 / 11.1.3
    assert_manual("01 F7 F8", Command::EmergencyStop { priority: false });
    assert_eq!(
        Command::EmergencyStop { priority: true }
            .encode(1)
            .map(|f| f.payload().to_vec()),
        Ok(vec![0xF7, 0x01])
    );
}

#[test]
fn manual_responses() {
    // 5.1.9
    assert_response(
        "01 01 31 01 34",
        Response::AutoReport {
            code: 0x31,
            status: AckStatus::Success,
        },
    );
    // 5.4.2
    assert_response(
        "01 9D 01 9F",
        Response::Ack {
            code: 0x9D,
            status: AckStatus::Success,
        },
    );
}

// ---------------------------------------------------------------------------
// Round trip for every command variant
// ---------------------------------------------------------------------------

/// Index of the variant; the exhaustive match makes this fail to compile when a new
/// variant is added without updating the sample list below.
fn variant_index(c: &Command) -> usize {
    use Command as C;
    match c {
        C::ReadParam { .. } => 0,
        C::SetAutoReport { .. } => 1,
        C::ReadEncoderCarry => 2,
        C::ReadEncoderAddition => 3,
        C::ReadSpeed => 4,
        C::ReadPulses => 5,
        C::ReadIo => 6,
        C::ReadEncoderRaw => 7,
        C::WriteIo { .. } => 8,
        C::ReadVoltageCurrent => 9,
        C::ReadAngleError => 10,
        C::ReadEnable => 11,
        C::ReadHomeStatus => 12,
        C::ReleaseStall => 13,
        C::ReadStall => 14,
        C::RestoreDefaults => 15,
        C::ReadVersion => 16,
        C::Restart => 17,
        C::ReadUserId => 18,
        C::WriteUserId(_) => 19,
        C::SetSyncMode(_) => 20,
        C::SyncExecute => 21,
        C::SetChecksumMode(_) => 22,
        C::Calibrate => 23,
        C::SetWorkMode(_) => 24,
        C::SetCurrent { .. } => 25,
        C::SetMicrostep(_) => 26,
        C::SetEnLevel(_) => 27,
        C::SetDirection(_) => 28,
        C::SetAutoScreenOff(_) => 29,
        C::SetStallProtection(_) => 30,
        C::SetInterpolation(_) => 31,
        C::SetCanBitrate(_) => 32,
        C::SetCanId(_) => 33,
        C::SetSlaveRespond { .. } => 34,
        C::SetGroupId(_) => 35,
        C::SetKeyLock(_) => 36,
        C::SetHomeParams(_) => 37,
        C::GoHome(_) => 38,
        C::SetZero => 39,
        C::SetHomeOffsetCurrent { .. } => 40,
        C::SetPositionThreshold { .. } => 41,
        C::SetPid { .. } => 42,
        C::SetHeartbeat { .. } => 43,
        C::SetPulseDivider { .. } => 44,
        C::SetSingleTurnHome(_) => 45,
        C::SetHoldCurrent(_) => 46,
        C::SetPositionErrorProtection { .. } => 47,
        C::SetLimitRemap(_) => 48,
        C::SetIn1Output(_) => 49,
        C::ReadMotorStatus => 50,
        C::Enable(_) => 51,
        C::MoveRelativeAxis { .. } => 52,
        C::MoveAbsoluteAxis { .. } => 53,
        C::SpeedMode { .. } => 54,
        C::EmergencyStop { .. } => 55,
        C::MoveRelativePulses { .. } => 56,
        C::MoveAbsolutePulses { .. } => 57,
        C::SetPowerOnAutoRun(_) => 58,
    }
}
const VARIANT_COUNT: usize = 59;

fn sample_commands() -> Vec<Command> {
    use Command as C;
    let mut v = vec![
        C::ReadParam {
            code: 0x82,
            sub: None,
        },
        C::ReadParam {
            code: 0x96,
            sub: Some(1),
        },
        C::SetAutoReport {
            code: 0x32,
            interval_ms: 0,
        },
        C::ReadEncoderCarry,
        C::ReadEncoderAddition,
        C::ReadSpeed,
        C::ReadPulses,
        C::ReadIo,
        C::ReadEncoderRaw,
        C::WriteIo {
            out1: OutputWrite::Set(true),
            out2: OutputWrite::Keep,
        },
        C::WriteIo {
            out1: OutputWrite::Skip,
            out2: OutputWrite::Set(false),
        },
        C::ReadVoltageCurrent,
        C::ReadAngleError,
        C::ReadEnable,
        C::ReadHomeStatus,
        C::ReleaseStall,
        C::ReadStall,
        C::RestoreDefaults,
        C::ReadVersion,
        C::Restart,
        C::ReadUserId,
        C::WriteUserId(0xDEAD_BEEF),
        C::SetSyncMode(false),
        C::SyncExecute,
        C::SetChecksumMode(ChecksumMode::Fixed6B),
        C::Calibrate,
        C::SetCurrent {
            milliamps: 5200,
            save: false,
        },
        C::SetMicrostep(Microstep::new(256).expect("valid")),
        C::SetMicrostep(Microstep::new(67).expect("valid")),
        C::SetDirection(Direction::Ccw),
        C::SetAutoScreenOff(true),
        C::SetStallProtection(true),
        C::SetInterpolation(false),
        C::SetCanId(0x7FF),
        C::SetSlaveRespond {
            respond: true,
            active: false,
        },
        C::SetGroupId(0x50),
        C::SetKeyLock(true),
        C::SetHomeParams(HomeParams {
            trigger_high: true,
            dir: Direction::Ccw,
            speed: 3000,
            end_limit: true,
            mode: HomeMode::MechanicalLimit,
        }),
        C::GoHome(GoHomeMode::CoordinateZero),
        C::SetZero,
        C::SetHomeOffsetCurrent {
            offset: 0x4000,
            milliamps: 400,
        },
        C::SetPositionThreshold {
            enabled: true,
            threshold: 200,
        },
        C::SetHeartbeat { timeout_ms: 500 },
        C::SetPulseDivider {
            high_start: true,
            period: 3200,
        },
        C::SetSingleTurnHome(SingleTurnHome {
            mode: SingleTurnHomeMode::DirMode,
            zero: ZeroPointAction::Keep,
            speed: 4,
            dir: Direction::Ccw,
        }),
        C::SetHoldCurrent(HoldCurrent::from_percent(50).expect("valid")),
        C::SetPositionErrorProtection {
            enabled: false,
            time: 0xFFFF,
            errors: 28000,
        },
        C::SetLimitRemap(true),
        C::SetIn1Output(true),
        C::ReadMotorStatus,
        C::Enable(true),
        C::Enable(false),
        C::MoveRelativeAxis {
            speed: 3000,
            acc: 255,
            delta: -8_388_607,
        },
        C::MoveAbsoluteAxis {
            speed: 1,
            acc: 0,
            position: 8_388_607,
        },
        C::SpeedMode {
            dir: Direction::Cw,
            speed: 3000,
            acc: 255,
            run_time: Some(0xFF_FFFF),
        },
        C::EmergencyStop { priority: false },
        C::EmergencyStop { priority: true },
        C::MoveRelativePulses {
            dir: Direction::Cw,
            speed: 1500,
            acc: 10,
            pulses: 0xFF_FFFF,
        },
        C::MoveAbsolutePulses {
            speed: 600,
            acc: 2,
            position: -1,
        },
        C::SetPowerOnAutoRun(true),
    ];
    v.extend(WorkMode::ALL.iter().map(|m| C::SetWorkMode(*m)));
    v.extend(EnLevel::ALL.iter().map(|l| C::SetEnLevel(*l)));
    v.extend(CanBitrate::ALL.iter().map(|b| C::SetCanBitrate(*b)));
    for pid_loop in PidLoop::ALL {
        for pair in PidPair::ALL {
            v.push(C::SetPid {
                pid_loop: *pid_loop,
                pair: *pair,
                first: 1024,
                second: 0,
            });
        }
    }
    v
}

#[test]
fn every_command_round_trips() {
    let samples = sample_commands();
    let mut covered = [false; VARIANT_COUNT];
    for cmd in &samples {
        covered[variant_index(cmd)] = true;
        for id in [0u16, 1, 0x7FF] {
            for mode in ChecksumMode::ALL {
                let frame = cmd.encode_with(id, *mode).expect("encode");
                assert!(frame.has_valid_checksum(*mode));
                assert_eq!(frame.data().first(), Some(&cmd.code()));
                assert_eq!(
                    Command::decode_with(&frame, *mode),
                    Ok(*cmd),
                    "round trip {cmd:?} via {frame}"
                );
            }
        }
        // Every command has a name and a description.
        assert_ne!(cmd.name(), "unknown", "{cmd:?}");
        assert!(!cmd.to_string().is_empty());
        let frame = cmd.encode(1).expect("encode");
        assert!(!describe(&frame, FrameDirection::Request).contains("invalid"));
    }
    let missing: Vec<usize> = (0..VARIANT_COUNT).filter(|i| !covered[*i]).collect();
    assert!(missing.is_empty(), "variants without sample: {missing:?}");
}

#[test]
fn encode_rejects_out_of_range() {
    let too_fast = Command::SpeedMode {
        dir: Direction::Cw,
        speed: 3001,
        acc: 0,
        run_time: None,
    };
    assert!(matches!(
        too_fast.encode(1),
        Err(EncodeError::OutOfRange { field: "speed", .. })
    ));
    let cases = [
        Command::SetCurrent {
            milliamps: 5201,
            save: true,
        },
        Command::SetCanId(0),
        Command::SetCanId(0x800),
        Command::SetGroupId(0),
        Command::MoveRelativePulses {
            dir: Direction::Cw,
            speed: 10,
            acc: 0,
            pulses: 0x100_0000,
        },
        Command::MoveAbsolutePulses {
            speed: 10,
            acc: 0,
            position: -8_388_608,
        },
        Command::MoveAbsoluteAxis {
            speed: 10,
            acc: 0,
            position: 8_388_608,
        },
        Command::MoveRelativeAxis {
            speed: 10,
            acc: 0,
            delta: i32::MIN,
        },
        Command::SetPid {
            pid_loop: PidLoop::Vfoc,
            pair: PidPair::KpKi,
            first: 1025,
            second: 0,
        },
        Command::SetSingleTurnHome(SingleTurnHome {
            mode: SingleTurnHomeMode::NearMode,
            zero: ZeroPointAction::Set,
            speed: 5,
            dir: Direction::Cw,
        }),
        Command::SpeedMode {
            dir: Direction::Cw,
            speed: 10,
            acc: 0,
            run_time: Some(0x100_0000),
        },
    ];
    for c in cases {
        assert!(
            matches!(c.encode(1), Err(EncodeError::OutOfRange { .. })),
            "{c:?} should be rejected"
        );
    }
    assert!(matches!(
        Command::ReadSpeed.encode(0x800),
        Err(EncodeError::Frame(_))
    ));
}

#[test]
fn command_decode_errors() {
    assert_eq!(
        Command::decode(&Frame::new(1, &[]).expect("frame")),
        Err(DecodeError::TooShort)
    );
    assert_eq!(
        Command::decode(&hex_frame("01 82 05 00")),
        Err(DecodeError::BadCrc {
            expected: 0x88,
            found: 0x00
        })
    );
    assert_eq!(
        Command::decode(&resp_frame(1, &[0x77])),
        Err(DecodeError::UnknownCode(0x77))
    );
    assert_eq!(
        Command::decode(&resp_frame(1, &[0x82])),
        Err(DecodeError::BadLength { code: 0x82, len: 0 })
    );
    assert_eq!(
        Command::decode(&resp_frame(1, &[0x82, 0x05, 0x00])),
        Err(DecodeError::BadLength { code: 0x82, len: 2 })
    );
    assert!(matches!(
        Command::decode(&resp_frame(1, &[0x82, 0x06])),
        Err(DecodeError::InvalidValue { code: 0x82, .. })
    ));
    // Speed above 3000 in a decoded frame.
    assert!(matches!(
        Command::decode(&resp_frame(1, &[0xF6, 0x0F, 0xFF, 0x00])),
        Err(DecodeError::InvalidValue { field: "speed", .. })
    ));
    // Reserved bits set in the dir/speed field.
    assert!(matches!(
        Command::decode(&resp_frame(1, &[0xF6, 0x10, 0x00, 0x00])),
        Err(DecodeError::InvalidValue { .. })
    ));
}

// ---------------------------------------------------------------------------
// Responses
// ---------------------------------------------------------------------------

#[test]
fn decode_read_responses() {
    use Response as R;
    let d = |p: &[u8]| Response::decode(&resp_frame(1, p));

    // 5.1.1: carry|value 0x13FF0 → carry 1, value 0x3FF0; CW example carry = -1.
    assert_eq!(
        d(&[0x30, 0, 0, 0, 1, 0x3F, 0xF0]),
        Ok(R::EncoderCarry {
            carry: 1,
            value: 0x3FF0
        })
    );
    assert_eq!(
        d(&[0x30, 0xFF, 0xFF, 0xFF, 0xFF, 0x3F, 0xF0]),
        Ok(R::EncoderCarry {
            carry: -1,
            value: 0x3FF0
        })
    );
    // 5.1.2: 0x7FF0 and 0xFFFFFFFFFFF0 (= -0x10).
    assert_eq!(
        d(&[0x31, 0, 0, 0, 0, 0x7F, 0xF0]),
        Ok(R::EncoderAddition(0x7FF0))
    );
    assert_eq!(
        d(&[0x31, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xF0]),
        Ok(R::EncoderAddition(-0x10))
    );
    assert_eq!(
        d(&[0x31, 0x80, 0, 0, 0, 0, 0]),
        Ok(R::EncoderAddition(-(1 << 47)))
    );
    assert_eq!(
        d(&[0x35, 0x00, 0, 0, 0, 0x40, 0]),
        Ok(R::EncoderRaw(0x4000))
    );
    assert_eq!(d(&[0x32, 0xFF, 0x88]), Ok(R::Speed(-120)));
    assert_eq!(d(&[0x32, 0x01, 0x2C]), Ok(R::Speed(300)));
    assert_eq!(d(&[0x33, 0xFF, 0xFF, 0xF3, 0x80]), Ok(R::Pulses(-0x0C80)));
    assert_eq!(
        d(&[0x34, 0x05]).map(|r| match r {
            R::Io(s) => (s.in1(), s.in2(), s.out1(), s.out2()),
            _ => panic!("wrong variant"),
        }),
        Ok((true, false, true, false))
    );
    assert_eq!(
        d(&[0x38, 0x5D, 0xC0, 0x01, 0xF4]),
        Ok(R::VoltageCurrent {
            millivolts: 24000,
            milliamps: 500
        })
    );
    assert_eq!(d(&[0x39, 0xFF, 0xFF, 0xFF, 0x72]), Ok(R::AngleError(-142)));
    assert_eq!(d(&[0x3A, 1]), Ok(R::Enabled(true)));
    assert_eq!(d(&[0x3E, 0]), Ok(R::Stalled(false)));
    assert_eq!(
        d(&[0x3B, 1, 0]),
        Ok(R::HomeStatus {
            single_turn: HomeState::Success,
            homing: Some(HomeState::InProgress)
        })
    );
    assert_eq!(
        d(&[0x3B, 2]),
        Ok(R::HomeStatus {
            single_turn: HomeState::Failed,
            homing: None
        })
    );
    assert_eq!(
        d(&[0x42, 0xDE, 0xAD, 0xBE, 0xEF]),
        Ok(R::UserId(0xDEAD_BEEF))
    );
    assert_eq!(
        d(&[0x42, 1]),
        Ok(R::Ack {
            code: 0x42,
            status: AckStatus::Success
        })
    );
    assert_eq!(d(&[0xF1, 4]), Ok(R::MotorStatus(MotorStatus::FullSpeed)));
    assert!(matches!(
        d(&[0x3A, 2]),
        Err(DecodeError::InvalidValue { .. })
    ));
}

#[test]
fn decode_version() {
    let r =
        Response::decode(&resp_frame(1, &[0x40, 0x14, 0x01, 0x00, 0x09, 0x20])).expect("decode");
    match r {
        Response::Version(v) => {
            assert!(v.calibrated());
            assert_eq!(v.hardware_name(), Some("S57D_CAN"));
            assert_eq!(v.firmware(), &[1, 0, 9]);
            assert_eq!(v.boot(), Some(0x20));
            assert_eq!(
                v.to_string(),
                "hw S57D_CAN, fw 1.0.9, boot 0x20, calibrated"
            );
        }
        other => panic!("unexpected {other:?}"),
    }
    assert!(Response::decode(&resp_frame(1, &[0x40, 0x14, 0x20])).is_err());
}

#[test]
fn decode_status_responses() {
    use Response as R;
    let d = |p: &[u8]| Response::decode(&resp_frame(1, p));
    assert_eq!(
        d(&[0x80, 1]),
        Ok(R::Calibration(CalibrationStatus::Success))
    );
    assert_eq!(d(&[0x83, 2]), Ok(R::Current(CurrentStatus::NotSaved)));
    assert_eq!(d(&[0x91, 2]), Ok(R::GoHome(GoHomeStatus::Completed)));
    assert_eq!(
        d(&[0xFF, 2]),
        Ok(R::PowerOnAutoRun(AutoRunStatus::Completed))
    );
    for code in [0xF4, 0xF5, 0xF6, 0xFD, 0xFE] {
        let r = d(&[code, 3]).expect("decode");
        assert_eq!(
            r,
            R::Motion {
                code,
                status: MotionStatus::EndLimitStopped
            }
        );
        assert!(r.is_motion_final());
        assert!(!d(&[code, 1]).expect("decode").is_motion_final());
        assert_eq!(
            d(&[code, 5]),
            Ok(R::Motion {
                code,
                status: MotionStatus::SyncReceived
            })
        );
    }
    for code in [
        0x36, 0x3D, 0x3F, 0x41, 0x4A, 0x4C, 0x82, 0x84, 0x85, 0x86, 0x87, 0x88, 0x89, 0x8A, 0x8B,
        0x8C, 0x8D, 0x8F, 0x90, 0x92, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9A, 0x9B, 0x9D, 0x9E,
        0x9F, 0xF3, 0xF7,
    ] {
        let r = d(&[code, 0]).expect("decode");
        assert_eq!(
            r,
            R::Ack {
                code,
                status: AckStatus::Failed
            }
        );
        assert_eq!(r.code(), code);
        assert!(!r.to_string().contains("unknown"), "{r}");
    }
    // Wrong lengths.
    assert!(matches!(
        d(&[0x31, 0, 0]),
        Err(DecodeError::BadLength { code: 0x31, .. })
    ));
    assert!(matches!(
        d(&[0xF3, 1, 1]),
        Err(DecodeError::BadLength { code: 0xF3, .. })
    ));
    assert_eq!(d(&[0x4B]), Err(DecodeError::UnknownCode(0x4B)));
}

#[test]
fn decode_param_read() {
    // Request: 01 00 82 CRC; answer: 82 05 CRC (same layout as the set command).
    assert_eq!(
        Command::ReadParam {
            code: 0x82,
            sub: None
        }
        .encode(1)
        .map(|f| f.data().to_vec()),
        Ok(vec![0x00, 0x82, 0x83])
    );
    assert_eq!(
        Response::decode_param(&resp_frame(1, &[0x82, 0x05])),
        Ok(ParamValue::Value(Command::SetWorkMode(WorkMode::SrVfoc)))
    );
    assert_eq!(
        Response::decode_param(&resp_frame(1, &[0x83, 0x0C, 0x80])),
        Ok(ParamValue::Value(Command::SetCurrent {
            milliamps: 3200,
            save: true
        }))
    );
    assert_eq!(
        Response::decode_param(&resp_frame(1, &[0x87, 0xFF, 0xFF])),
        Ok(ParamValue::Unsupported(0x87))
    );
    assert!(Response::decode_param(&hex_frame("01 82 05 00")).is_err());
}

#[test]
fn fixed_checksum_decoding() {
    let f = Frame::new(1, &[0xF3, 0x01, 0x6B]).expect("frame");
    assert!(Response::decode(&f).is_err());
    assert_eq!(
        Response::decode_with(&f, ChecksumMode::Fixed6B),
        Ok(Response::Ack {
            code: 0xF3,
            status: AckStatus::Success
        })
    );
}

// ---------------------------------------------------------------------------
// Property tests
// ---------------------------------------------------------------------------

proptest! {
    #[test]
    fn decode_never_panics_on_arbitrary_frames(
        id in 0u16..=0x7FF,
        data in proptest::collection::vec(any::<u8>(), 0..=8),
    ) {
        let frame = Frame::new(id, &data).expect("valid frame");
        let _ = Command::decode(&frame);
        let _ = Response::decode(&frame);
        let _ = Response::decode_param(&frame);
        let _ = Command::decode_with(&frame, ChecksumMode::Fixed6B);
        let _ = Response::decode_with(&frame, ChecksumMode::Fixed6B);
        let _ = describe(&frame, FrameDirection::Request);
        let _ = describe(&frame, FrameDirection::Response);
    }

    /// Same as above but with a valid CRC so the parameter parsers are exercised.
    #[test]
    fn decode_never_panics_on_valid_crc_frames(
        id in 0u16..=0x7FF,
        payload in proptest::collection::vec(any::<u8>(), 0..=7),
    ) {
        let frame = Frame::with_crc(id, &payload).expect("valid frame");
        if let Ok(cmd) = Command::decode(&frame) {
            // Whatever decodes must re-encode to a frame that decodes to the same command.
            let again = cmd.encode(id).expect("decoded command is valid");
            prop_assert_eq!(Command::decode(&again), Ok(cmd));
            let _ = cmd.to_string();
        }
        if let Ok(resp) = Response::decode(&frame) {
            prop_assert_eq!(resp.code(), payload[0]);
            let _ = resp.to_string();
        }
        let _ = Response::decode_param(&frame);
        let _ = describe(&frame, FrameDirection::Request);
        let _ = describe(&frame, FrameDirection::Response);
    }

    #[test]
    fn relative_pulse_moves_round_trip(
        id in 1u16..=0x7FF,
        cw in any::<bool>(),
        speed in 0u16..=3000,
        acc in any::<u8>(),
        pulses in 0u32..=0xFF_FFFF,
    ) {
        let cmd = Command::MoveRelativePulses {
            dir: if cw { Direction::Cw } else { Direction::Ccw },
            speed,
            acc,
            pulses,
        };
        let frame = cmd.encode(id).expect("encode");
        prop_assert_eq!(Command::decode(&frame), Ok(cmd));
    }

    #[test]
    fn absolute_moves_round_trip(
        speed in 0u16..=3000,
        acc in any::<u8>(),
        position in -8_388_607i32..=8_388_607,
    ) {
        for cmd in [
            Command::MoveAbsolutePulses { speed, acc, position },
            Command::MoveAbsoluteAxis { speed, acc, position },
            Command::MoveRelativeAxis { speed, acc, delta: position },
        ] {
            let frame = cmd.encode(1).expect("encode");
            prop_assert_eq!(Command::decode(&frame), Ok(cmd));
        }
    }
}
