//! Requests sent from the host to the driver ("downlink" frames).

use std::fmt;

use crate::code;
use crate::codec::{Reader, Writer, split_frame, split_payload};
use crate::error::{DecodeError, EncodeError};
use crate::frame::{Frame, MAX_STANDARD_ID};
use crate::types::{
    CanBitrate, ChecksumMode, Direction, EnLevel, GoHomeMode, HoldCurrent, HomeMode, Microstep,
    OutputWrite, PidLoop, PidPair, SingleTurnHomeMode, WorkMode, ZeroPointAction,
};

/// Maximum speed parameter in rpm (manual 9.1).
pub const MAX_SPEED_RPM: u16 = 3000;
/// Maximum working current of the SERVO57D in mA (manual 5.2.3; SERVO42D: 3000 mA).
pub const MAX_CURRENT_MA: u16 = 5200;
/// Maximum relative pulse count for `FDH` (unsigned 24 bit, manual 11.1.1).
pub const MAX_RELATIVE_PULSES: u32 = 0xFF_FFFF;
/// Largest magnitude of the signed 24-bit position/coordinate values of
/// `F4H`/`F5H`/`FEH` (manual: range −8388607..=+8388607).
pub const MAX_INT24: i32 = 0x7F_FFFF;
/// Maximum run time of a timed speed-mode command in 10 ms units (manual 10.1).
pub const MAX_RUN_TIME: u32 = 0xFF_FFFF;
/// Maximum value of the PID parameters (manual 5.3).
pub const MAX_PID: u16 = 1024;
/// Maximum single-turn homing speed level (manual 7.3.4).
pub const MAX_SINGLE_TURN_SPEED: u8 = 4;

/// Homing parameters (`90H`, manual 7.3.2).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct HomeParams {
    /// Home switch level when closed: `false` = low, `true` = high.
    pub trigger_high: bool,
    /// Homing direction.
    pub dir: Direction,
    /// Homing speed in rpm, 0..=3000.
    pub speed: u16,
    /// Enable the end-limit function.
    pub end_limit: bool,
    /// Homing method.
    pub mode: HomeMode,
}

/// Single-turn homing parameters (`9AH`, manual 7.3.4).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct SingleTurnHome {
    /// Return-to-zero method.
    pub mode: SingleTurnHomeMode,
    /// What to do with the zero point.
    pub zero: ZeroPointAction,
    /// Speed level 0..=4 (higher is faster).
    pub speed: u8,
    /// Return-to-zero direction.
    pub dir: Direction,
}

/// A request frame sent from the host to a SERVO42D/57D.
///
/// Encode with [`Command::encode`]; decode captured traffic with [`Command::decode`].
/// Parameter ranges are checked by [`Command::validate`] (called by `encode` and
/// `decode`), so `Command::decode(&cmd.encode(id)?)? == cmd` for every valid command.
///
/// Section numbers in the variant docs refer to the *MKS SERVO42D/57D CAN User
/// Manual V1.0.9*. Motion commands are only accepted in the bus modes `SR_*`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Command {
    /// `00H` – read back a configuration parameter (5.1.10). `code` is the code of the
    /// corresponding set command (e.g. `0x82` for the work mode); `sub` is the optional
    /// sub-command byte (e.g. `0x00`/`0x01` for the PID commands `96H`/`97H`).
    /// The answer is decoded with [`Response::decode_param`](crate::Response::decode_param).
    ReadParam {
        /// Code of the parameter's set command.
        code: u8,
        /// Optional sub-command byte.
        sub: Option<u8>,
    },
    /// `01H` – make the driver report the read-only parameter `code` every
    /// `interval_ms` milliseconds (0 = off) (5.1.9).
    SetAutoReport {
        /// Code of the read command whose answer is reported periodically.
        code: u8,
        /// Interval in ms; 0 disables the report.
        interval_ms: u16,
    },
    /// `30H` – read encoder value as carry + single-turn value (5.1.1).
    ReadEncoderCarry,
    /// `31H` – read accumulated multi-turn encoder value (int48, 0x4000/rev) (5.1.2).
    ReadEncoderAddition,
    /// `32H` – read real-time speed in rpm (5.1.3).
    ReadSpeed,
    /// `33H` – read number of received pulses (5.1.4).
    ReadPulses,
    /// `34H` – read IO port status (6.1).
    ReadIo,
    /// `35H` – read raw accumulated multi-turn encoder value (5.1.5).
    ReadEncoderRaw,
    /// `36H` – write the OUT_1/OUT_2 outputs (6.3).
    WriteIo {
        /// OUT_1 write request.
        out1: OutputWrite,
        /// OUT_2 write request.
        out2: OutputWrite,
    },
    /// `38H` – read bus voltage (mV) and current (mA) (5.1.13).
    ReadVoltageCurrent,
    /// `39H` – read position angle error (51200 = 360°) (5.1.6).
    ReadAngleError,
    /// `3AH` – read enable state (5.1.7).
    ReadEnable,
    /// `3BH` – read homing status (5.1.8).
    ReadHomeStatus,
    /// `3DH` – release the stall protection (5.4.4).
    ReleaseStall,
    /// `3EH` – read stall state (5.4.3).
    ReadStall,
    /// `3FH` – restore factory defaults; the driver restarts (5.5.1).
    RestoreDefaults,
    /// `40H` – read calibration state, hardware/firmware/boot version (5.1.11).
    ReadVersion,
    /// `41H` – reset and restart the driver (5.5.2).
    Restart,
    /// `42H` without parameters – read the user ID (5.1.12).
    ReadUserId,
    /// `42H` with a 32-bit value – write the user ID (5.1.12).
    WriteUserId(u32),
    /// `4AH` – enable/disable the multi-motor synchronisation flag (12.3.1).
    SetSyncMode(bool),
    /// `4BH` – execute stored motion commands synchronously; usually broadcast to
    /// ID 0. No response (12.3.2).
    SyncExecute,
    /// `4CH` – select the checksum method (5.2.13).
    SetChecksumMode(ChecksumMode),
    /// `80H` – calibrate the encoder; the motor must be unloaded (5.2.1).
    Calibrate,
    /// `82H` – set working mode (5.2.2).
    SetWorkMode(WorkMode),
    /// `83H` – set working current in mA, 0..=5200 (5.2.3). With `save = false` the
    /// current is changed at runtime without saving (extra `00H` byte).
    SetCurrent {
        /// Current in mA.
        milliamps: u16,
        /// Persist the setting.
        save: bool,
    },
    /// `84H` – set microstep (5.2.5).
    SetMicrostep(Microstep),
    /// `85H` – set EN pin active level (5.2.6).
    SetEnLevel(EnLevel),
    /// `86H` – set the positive direction of the pulse interface (5.2.7).
    SetDirection(Direction),
    /// `87H` – enable/disable automatic screen off (5.2.8).
    SetAutoScreenOff(bool),
    /// `88H` – enable/disable (overcurrent) stall protection (5.4.1).
    SetStallProtection(bool),
    /// `89H` – enable/disable microstep interpolation (5.2.9).
    SetInterpolation(bool),
    /// `8AH` – set CAN bit rate (5.2.10).
    SetCanBitrate(CanBitrate),
    /// `8BH` – set slave CAN ID, 1..=0x7FF (5.2.11).
    SetCanId(u16),
    /// `8CH` – configure the response method (5.2.12).
    SetSlaveRespond {
        /// Send responses at all.
        respond: bool,
        /// Actively send completion messages (e.g. "run complete").
        active: bool,
    },
    /// `8DH` – set group CAN ID, 1..=0x7FF (5.2.15).
    SetGroupId(u16),
    /// `8FH` – lock (`true`) or unlock the keys (5.2.14).
    SetKeyLock(bool),
    /// `90H` – set homing parameters (7.3.2).
    SetHomeParams(HomeParams),
    /// `91H` – go home (7.3.6).
    GoHome(GoHomeMode),
    /// `92H` – set the current position as zero (7.3.5).
    SetZero,
    /// `94H` – set origin offset and mechanical-limit homing current (7.3.3).
    SetHomeOffsetCurrent {
        /// Origin offset in encoder units (0x4000 = 360°).
        // TODO(verify): the manual does not say whether the offset is signed.
        offset: u32,
        /// Homing current in mA.
        milliamps: u16,
    },
    /// `95H` – position-reached threshold (5.2.17); 65535 = 360°.
    SetPositionThreshold {
        /// Enable the threshold check.
        enabled: bool,
        /// Threshold value.
        threshold: u16,
    },
    /// `96H`/`97H` – set PID parameters (5.3). `first`/`second` are Kp/Ki or Kd/Kv,
    /// each 0..=1024.
    SetPid {
        /// vFOC (`96H`) or CLOSE (`97H`).
        pid_loop: PidLoop,
        /// Which parameter pair is written.
        pair: PidPair,
        /// Kp or Kd.
        first: u16,
        /// Ki or Kv.
        second: u16,
    },
    /// `98H` – heartbeat protection time in ms, 0 = off (5.2.16).
    SetHeartbeat {
        /// Timeout in milliseconds.
        timeout_ms: u32,
    },
    /// `99H` – OUT_2 pulse divider output, 57D only (6.4). `period < 100` disables it.
    SetPulseDivider {
        /// Start level high (`true`) or low.
        high_start: bool,
        /// Division period in pulses.
        period: u32,
    },
    /// `9AH` – single-turn homing parameters (7.3.4).
    SetSingleTurnHome(SingleTurnHome),
    /// `9BH` – holding current percentage (5.2.4).
    SetHoldCurrent(HoldCurrent),
    /// `9DH` – position out-of-tolerance protection (5.4.2).
    SetPositionErrorProtection {
        /// Enable the protection.
        enabled: bool,
        /// Error statistics time in units of ~15 ms.
        time: u16,
        /// Error threshold (28000 = 360°).
        errors: u16,
    },
    /// `9EH` – remap the limit ports to EN/DIR (7.3.1).
    SetLimitRemap(bool),
    /// `9FH` – use IN_1 as output (`true`) or input; 28D/35D/42D only (6.2).
    SetIn1Output(bool),
    /// `F1H` – read motor running status (9.2.1).
    ReadMotorStatus,
    /// `F3H` – enable (`true`) or disable the motor (9.2.2).
    Enable(bool),
    /// `F4H` – relative move by coordinate (encoder units, 0x4000/rev) (11.3).
    /// `speed = 0` is the stop command (decelerating with `acc`, immediate if `acc = 0`).
    MoveRelativeAxis {
        /// Speed in rpm, 0..=3000.
        speed: u16,
        /// Acceleration 0..=255.
        acc: u8,
        /// Relative coordinate, signed 24 bit.
        delta: i32,
    },
    /// `F5H` – absolute move to a coordinate (encoder units) (11.4).
    /// `speed = 0` is the stop command.
    MoveAbsoluteAxis {
        /// Speed in rpm, 0..=3000.
        speed: u16,
        /// Acceleration 0..=255.
        acc: u8,
        /// Absolute coordinate, signed 24 bit.
        position: i32,
    },
    /// `F6H` – speed mode (10.1). `speed = 0` is the stop command (10.2).
    /// `run_time` (10 ms units, ≤ 0xFFFFFF) stops automatically after that time.
    SpeedMode {
        /// Rotation direction.
        dir: Direction,
        /// Speed in rpm, 0..=3000.
        speed: u16,
        /// Acceleration 0..=255.
        acc: u8,
        /// Optional run time in 10 ms units.
        run_time: Option<u32>,
    },
    /// `F7H` – emergency stop (9.2.3). `priority = true` (`F7 01`) stops immediately
    /// regardless of the current setting.
    EmergencyStop {
        /// Use the priority form.
        priority: bool,
    },
    /// `FDH` – relative move by pulses (11.1). `speed = 0` is the stop command.
    MoveRelativePulses {
        /// Rotation direction.
        dir: Direction,
        /// Speed in rpm, 0..=3000.
        speed: u16,
        /// Acceleration 0..=255.
        acc: u8,
        /// Pulse count, unsigned 24 bit.
        pulses: u32,
    },
    /// `FEH` – absolute move by pulses (11.2). `speed = 0` is the stop command.
    MoveAbsolutePulses {
        /// Speed in rpm, 0..=3000.
        speed: u16,
        /// Acceleration 0..=255.
        acc: u8,
        /// Absolute pulse position, signed 24 bit.
        position: i32,
    },
    /// `FFH` – enable (`C8H`) / disable (`CAH`) automatic speed-mode run at power-on
    /// using the last speed-mode parameters (10.3).
    SetPowerOnAutoRun(bool),
}

const AUTORUN_ON: u8 = 0xC8;
const AUTORUN_OFF: u8 = 0xCA;

fn check_speed(speed: u16) -> Result<(), EncodeError> {
    if speed > MAX_SPEED_RPM {
        Err(EncodeError::out_of_range("speed", speed, 0, MAX_SPEED_RPM))
    } else {
        Ok(())
    }
}

fn check_int24(field: &'static str, v: i32) -> Result<(), EncodeError> {
    if (-MAX_INT24..=MAX_INT24).contains(&v) {
        Ok(())
    } else {
        Err(EncodeError::out_of_range(field, v, -MAX_INT24, MAX_INT24))
    }
}

fn check_max(field: &'static str, v: u32, max: u32) -> Result<(), EncodeError> {
    if v > max {
        Err(EncodeError::out_of_range(field, v, 0, max))
    } else {
        Ok(())
    }
}

fn check_can_id(field: &'static str, id: u16) -> Result<(), EncodeError> {
    if (1..=MAX_STANDARD_ID).contains(&id) {
        Ok(())
    } else {
        Err(EncodeError::out_of_range(field, id, 1, MAX_STANDARD_ID))
    }
}

fn output_mask(o: OutputWrite) -> (u8, bool) {
    match o {
        OutputWrite::Skip => (0, false),
        OutputWrite::Set(v) => (1, v),
        OutputWrite::Keep => (2, false),
    }
}

impl Command {
    /// Command stopping speed mode with deceleration `acc` (`acc = 0`: immediately).
    pub fn stop_speed_mode(acc: u8) -> Self {
        Command::SpeedMode {
            dir: Direction::Cw, // direction bit 0 as in the manual example (10.2)
            speed: 0,
            acc,
            run_time: None,
        }
    }

    /// The command code (`data[0]`).
    pub fn code(&self) -> u8 {
        self.write_payload()
            .as_slice()
            .first()
            .copied()
            .unwrap_or(0)
    }

    /// Short name of the command (see [`code::name`]).
    pub fn name(&self) -> &'static str {
        code::name(self.code()).unwrap_or("unknown")
    }

    /// `false` for commands the driver never answers (`4BH`). Note that commands sent
    /// to the broadcast ID 0 or a group ID are never answered either.
    pub fn expects_response(&self) -> bool {
        !matches!(self, Command::SyncExecute)
    }

    /// `true` for commands that start or stop a motion (`F4H`/`F5H`/`F6H`/`FDH`/`FEH`)
    /// and thus may produce a second, "completed" response.
    pub fn is_motion(&self) -> bool {
        matches!(
            self,
            Command::MoveRelativeAxis { .. }
                | Command::MoveAbsoluteAxis { .. }
                | Command::SpeedMode { .. }
                | Command::MoveRelativePulses { .. }
                | Command::MoveAbsolutePulses { .. }
        )
    }

    /// Checks all parameter ranges against the manual.
    pub fn validate(&self) -> Result<(), EncodeError> {
        match *self {
            Command::SetCurrent { milliamps, .. } => check_max(
                "current mA",
                u32::from(milliamps),
                u32::from(MAX_CURRENT_MA),
            ),
            Command::SetCanId(id) => check_can_id("CAN ID", id),
            Command::SetGroupId(id) => check_can_id("group ID", id),
            Command::SetHomeParams(p) => check_speed(p.speed),
            Command::SetPid { first, second, .. } => {
                check_max("PID parameter", u32::from(first), u32::from(MAX_PID))?;
                check_max("PID parameter", u32::from(second), u32::from(MAX_PID))
            }
            Command::SetSingleTurnHome(h) => check_max(
                "single-turn speed",
                u32::from(h.speed),
                u32::from(MAX_SINGLE_TURN_SPEED),
            ),
            Command::MoveRelativeAxis { speed, delta, .. } => {
                check_speed(speed)?;
                check_int24("relative coordinate", delta)
            }
            Command::MoveAbsoluteAxis {
                speed, position, ..
            }
            | Command::MoveAbsolutePulses {
                speed, position, ..
            } => {
                check_speed(speed)?;
                check_int24("absolute position", position)
            }
            Command::SpeedMode {
                speed, run_time, ..
            } => {
                check_speed(speed)?;
                match run_time {
                    Some(t) => check_max("run time", t, MAX_RUN_TIME),
                    None => Ok(()),
                }
            }
            Command::MoveRelativePulses { speed, pulses, .. } => {
                check_speed(speed)?;
                check_max("pulses", pulses, MAX_RELATIVE_PULSES)
            }
            _ => Ok(()),
        }
    }

    /// Encodes the command for the driver with CAN ID `id` using the default checksum.
    pub fn encode(&self, id: u16) -> Result<Frame, EncodeError> {
        self.encode_with(id, ChecksumMode::Checksum8)
    }

    /// Encodes the command using the given checksum method (see `4CH`).
    pub fn encode_with(&self, id: u16, mode: ChecksumMode) -> Result<Frame, EncodeError> {
        self.validate()?;
        Ok(Frame::with_checksum(
            id,
            self.write_payload().as_slice(),
            mode,
        )?)
    }

    fn write_payload(&self) -> Writer {
        use Command as C;
        let simple = |c: u8| Writer::new(c);
        let byte = |c: u8, b: u8| {
            let mut w = Writer::new(c);
            w.u8(b);
            w
        };
        match *self {
            C::ReadParam { code: c, sub } => {
                let mut w = byte(code::READ_PARAM, c);
                if let Some(s) = sub {
                    w.u8(s);
                }
                w
            }
            C::SetAutoReport {
                code: c,
                interval_ms,
            } => {
                let mut w = byte(code::AUTO_REPORT, c);
                w.u16(interval_ms);
                w
            }
            C::ReadEncoderCarry => simple(code::READ_ENCODER_CARRY),
            C::ReadEncoderAddition => simple(code::READ_ENCODER_ADDITION),
            C::ReadSpeed => simple(code::READ_SPEED),
            C::ReadPulses => simple(code::READ_PULSES),
            C::ReadIo => simple(code::READ_IO),
            C::ReadEncoderRaw => simple(code::READ_ENCODER_RAW),
            C::WriteIo { out1, out2 } => {
                let (m1, v1) = output_mask(out1);
                let (m2, v2) = output_mask(out2);
                byte(
                    code::WRITE_IO,
                    (m2 << 6) | (m1 << 4) | (u8::from(v2) << 3) | (u8::from(v1) << 2),
                )
            }
            C::ReadVoltageCurrent => simple(code::READ_VOLTAGE_CURRENT),
            C::ReadAngleError => simple(code::READ_ANGLE_ERROR),
            C::ReadEnable => simple(code::READ_ENABLE),
            C::ReadHomeStatus => simple(code::READ_HOME_STATUS),
            C::ReleaseStall => simple(code::RELEASE_STALL),
            C::ReadStall => simple(code::READ_STALL),
            C::RestoreDefaults => simple(code::RESTORE_DEFAULTS),
            C::ReadVersion => simple(code::READ_VERSION),
            C::Restart => simple(code::RESTART),
            C::ReadUserId => simple(code::USER_ID),
            C::WriteUserId(id) => {
                let mut w = simple(code::USER_ID);
                w.u32(id);
                w
            }
            C::SetSyncMode(on) => byte(code::SET_SYNC_MODE, on.into()),
            C::SyncExecute => simple(code::SYNC_EXECUTE),
            C::SetChecksumMode(m) => byte(code::SET_CHECKSUM_MODE, m.as_byte()),
            C::Calibrate => byte(code::CALIBRATE, 0x00),
            C::SetWorkMode(m) => byte(code::SET_WORK_MODE, m.as_byte()),
            C::SetCurrent { milliamps, save } => {
                let mut w = simple(code::SET_CURRENT);
                w.u16(milliamps);
                if !save {
                    w.u8(0x00);
                }
                w
            }
            C::SetMicrostep(m) => byte(code::SET_MICROSTEP, m.as_byte()),
            C::SetEnLevel(l) => byte(code::SET_EN_LEVEL, l.as_byte()),
            C::SetDirection(d) => byte(code::SET_DIRECTION, d.config_byte()),
            C::SetAutoScreenOff(on) => byte(code::SET_AUTO_SCREEN_OFF, on.into()),
            C::SetStallProtection(on) => byte(code::SET_STALL_PROTECTION, on.into()),
            C::SetInterpolation(on) => byte(code::SET_INTERPOLATION, on.into()),
            C::SetCanBitrate(b) => byte(code::SET_CAN_BITRATE, b.as_byte()),
            C::SetCanId(id) => {
                let mut w = simple(code::SET_CAN_ID);
                w.u16(id);
                w
            }
            C::SetSlaveRespond { respond, active } => {
                let mut w = byte(code::SET_SLAVE_RESPOND, respond.into());
                w.u8(active.into());
                w
            }
            C::SetGroupId(id) => {
                let mut w = simple(code::SET_GROUP_ID);
                w.u16(id);
                w
            }
            C::SetKeyLock(on) => byte(code::SET_KEY_LOCK, on.into()),
            C::SetHomeParams(p) => {
                let mut w = byte(code::SET_HOME_PARAMS, p.trigger_high.into());
                w.u8(p.dir.config_byte())
                    .u16(p.speed)
                    .u8(p.end_limit.into())
                    .u8(p.mode.as_byte());
                w
            }
            C::GoHome(m) => byte(code::GO_HOME, m.as_byte()),
            C::SetZero => simple(code::SET_ZERO),
            C::SetHomeOffsetCurrent { offset, milliamps } => {
                let mut w = simple(code::SET_HOME_OFFSET_CURRENT);
                w.u32(offset).u16(milliamps);
                w
            }
            C::SetPositionThreshold { enabled, threshold } => {
                let mut w = byte(code::SET_POSITION_THRESHOLD, enabled.into());
                w.u16(threshold);
                w
            }
            C::SetPid {
                pid_loop,
                pair,
                first,
                second,
            } => {
                let mut w = byte(pid_loop.as_byte(), pair.as_byte());
                w.u16(first).u16(second);
                w
            }
            C::SetHeartbeat { timeout_ms } => {
                let mut w = simple(code::SET_HEARTBEAT);
                w.u32(timeout_ms);
                w
            }
            C::SetPulseDivider { high_start, period } => {
                let mut w = byte(code::SET_PULSE_DIVIDER, high_start.into());
                w.u32(period);
                w
            }
            C::SetSingleTurnHome(h) => {
                let mut w = byte(code::SET_SINGLE_TURN_HOME, h.mode.as_byte());
                w.u8(h.zero.as_byte()).u8(h.speed).u8(h.dir.config_byte());
                w
            }
            C::SetHoldCurrent(h) => byte(code::SET_HOLD_CURRENT, h.as_byte()),
            C::SetPositionErrorProtection {
                enabled,
                time,
                errors,
            } => {
                let mut w = byte(code::SET_POSITION_ERROR_PROTECTION, enabled.into());
                w.u16(time).u16(errors);
                w
            }
            C::SetLimitRemap(on) => byte(code::SET_LIMIT_REMAP, on.into()),
            C::SetIn1Output(on) => byte(code::SET_IN1_MODE, on.into()),
            C::ReadMotorStatus => simple(code::READ_MOTOR_STATUS),
            C::Enable(on) => byte(code::ENABLE, on.into()),
            C::MoveRelativeAxis { speed, acc, delta } => {
                let mut w = simple(code::MOVE_RELATIVE_AXIS);
                w.u16(speed).u8(acc).i24(delta);
                w
            }
            C::MoveAbsoluteAxis {
                speed,
                acc,
                position,
            } => {
                let mut w = simple(code::MOVE_ABSOLUTE_AXIS);
                w.u16(speed).u8(acc).i24(position);
                w
            }
            C::SpeedMode {
                dir,
                speed,
                acc,
                run_time,
            } => {
                let mut w = simple(code::SPEED_MODE);
                w.u16(dir_speed(dir, speed)).u8(acc);
                if let Some(t) = run_time {
                    w.u24(t);
                }
                w
            }
            C::EmergencyStop { priority } => {
                let mut w = simple(code::EMERGENCY_STOP);
                if priority {
                    w.u8(0x01);
                }
                w
            }
            C::MoveRelativePulses {
                dir,
                speed,
                acc,
                pulses,
            } => {
                let mut w = simple(code::MOVE_RELATIVE_PULSES);
                w.u16(dir_speed(dir, speed)).u8(acc).u24(pulses);
                w
            }
            C::MoveAbsolutePulses {
                speed,
                acc,
                position,
            } => {
                let mut w = simple(code::MOVE_ABSOLUTE_PULSES);
                w.u16(speed).u8(acc).i24(position);
                w
            }
            C::SetPowerOnAutoRun(on) => byte(
                code::SET_POWER_ON_AUTORUN,
                if on { AUTORUN_ON } else { AUTORUN_OFF },
            ),
        }
    }

    /// Decodes a request frame, verifying the default checksum.
    pub fn decode(frame: &Frame) -> Result<Command, DecodeError> {
        Self::decode_with(frame, ChecksumMode::Checksum8)
    }

    /// Decodes a request frame, verifying the checksum with the given method.
    pub fn decode_with(frame: &Frame, mode: ChecksumMode) -> Result<Command, DecodeError> {
        let (code, params) = split_frame(frame, mode)?;
        Self::decode_params(code, params)
    }

    /// Decodes a payload (command code + parameters, **without** the CRC byte).
    pub fn from_payload(payload: &[u8]) -> Result<Command, DecodeError> {
        let (code, params) = split_payload(payload)?;
        Self::decode_params(code, params)
    }

    fn decode_params(c: u8, params: &[u8]) -> Result<Command, DecodeError> {
        use Command as C;
        let mut r = Reader::new(c, params);
        let cmd = match c {
            code::READ_PARAM => {
                let code = r.u8()?;
                let sub = if r.is_empty() { None } else { Some(r.u8()?) };
                C::ReadParam { code, sub }
            }
            code::AUTO_REPORT => C::SetAutoReport {
                code: r.u8()?,
                interval_ms: r.u16()?,
            },
            code::READ_ENCODER_CARRY => C::ReadEncoderCarry,
            code::READ_ENCODER_ADDITION => C::ReadEncoderAddition,
            code::READ_SPEED => C::ReadSpeed,
            code::READ_PULSES => C::ReadPulses,
            code::READ_IO => C::ReadIo,
            code::READ_ENCODER_RAW => C::ReadEncoderRaw,
            code::WRITE_IO => {
                let b = r.u8()?;
                let out = |mask: u8, val: bool| match mask {
                    0 => Ok(OutputWrite::Skip),
                    1 => Ok(OutputWrite::Set(val)),
                    2 => Ok(OutputWrite::Keep),
                    _ => Err(r.invalid("output mask", mask)),
                };
                let out1 = out((b >> 4) & 0x03, b & 0x04 != 0)?;
                let out2 = out(b >> 6, b & 0x08 != 0)?;
                C::WriteIo { out1, out2 }
            }
            code::READ_VOLTAGE_CURRENT => C::ReadVoltageCurrent,
            code::READ_ANGLE_ERROR => C::ReadAngleError,
            code::READ_ENABLE => C::ReadEnable,
            code::READ_HOME_STATUS => C::ReadHomeStatus,
            code::RELEASE_STALL => C::ReleaseStall,
            code::READ_STALL => C::ReadStall,
            code::RESTORE_DEFAULTS => C::RestoreDefaults,
            code::READ_VERSION => C::ReadVersion,
            code::RESTART => C::Restart,
            code::USER_ID => {
                if r.is_empty() {
                    C::ReadUserId
                } else {
                    C::WriteUserId(r.u32()?)
                }
            }
            code::SET_SYNC_MODE => C::SetSyncMode(r.bool("enable")?),
            code::SYNC_EXECUTE => C::SyncExecute,
            code::SET_CHECKSUM_MODE => {
                let b = r.u8()?;
                C::SetChecksumMode(
                    ChecksumMode::from_byte(b).ok_or_else(|| r.invalid("checksum mode", b))?,
                )
            }
            code::CALIBRATE => {
                // The manual sends `80 00`; accept the bare form too.
                if !r.is_empty() {
                    let b = r.u8()?;
                    if b != 0 {
                        return Err(r.invalid("calibrate parameter", b));
                    }
                }
                C::Calibrate
            }
            code::SET_WORK_MODE => {
                let b = r.u8()?;
                C::SetWorkMode(WorkMode::from_byte(b).ok_or_else(|| r.invalid("work mode", b))?)
            }
            code::SET_CURRENT => {
                let milliamps = r.u16()?;
                let save = if r.is_empty() {
                    true
                } else {
                    let b = r.u8()?;
                    if b != 0 {
                        return Err(r.invalid("current save flag", b));
                    }
                    false
                };
                C::SetCurrent { milliamps, save }
            }
            code::SET_MICROSTEP => C::SetMicrostep(Microstep::from_byte(r.u8()?)),
            code::SET_EN_LEVEL => {
                let b = r.u8()?;
                C::SetEnLevel(EnLevel::from_byte(b).ok_or_else(|| r.invalid("EN level", b))?)
            }
            code::SET_DIRECTION => {
                let b = r.u8()?;
                C::SetDirection(
                    Direction::from_config_byte(b).ok_or_else(|| r.invalid("direction", b))?,
                )
            }
            code::SET_AUTO_SCREEN_OFF => C::SetAutoScreenOff(r.bool("enable")?),
            code::SET_STALL_PROTECTION => C::SetStallProtection(r.bool("enable")?),
            code::SET_INTERPOLATION => C::SetInterpolation(r.bool("enable")?),
            code::SET_CAN_BITRATE => {
                let b = r.u8()?;
                C::SetCanBitrate(
                    CanBitrate::from_byte(b).ok_or_else(|| r.invalid("CAN bitrate", b))?,
                )
            }
            code::SET_CAN_ID => C::SetCanId(r.u16()?),
            code::SET_SLAVE_RESPOND => C::SetSlaveRespond {
                respond: r.bool("respond")?,
                active: r.bool("active")?,
            },
            code::SET_GROUP_ID => C::SetGroupId(r.u16()?),
            code::SET_KEY_LOCK => C::SetKeyLock(r.bool("lock")?),
            code::SET_HOME_PARAMS => {
                let trigger_high = r.bool("home trigger")?;
                let d = r.u8()?;
                let dir = Direction::from_config_byte(d).ok_or_else(|| r.invalid("home dir", d))?;
                let speed = r.u16()?;
                let end_limit = r.bool("end limit")?;
                let m = r.u8()?;
                let mode = HomeMode::from_byte(m).ok_or_else(|| r.invalid("home mode", m))?;
                C::SetHomeParams(HomeParams {
                    trigger_high,
                    dir,
                    speed,
                    end_limit,
                    mode,
                })
            }
            code::GO_HOME => {
                if r.is_empty() {
                    // Manual 7.3.6: `91 CRC` equals `91 00 CRC`.
                    C::GoHome(GoHomeMode::Home)
                } else {
                    let b = r.u8()?;
                    C::GoHome(GoHomeMode::from_byte(b).ok_or_else(|| r.invalid("go home mode", b))?)
                }
            }
            code::SET_ZERO => C::SetZero,
            code::SET_HOME_OFFSET_CURRENT => C::SetHomeOffsetCurrent {
                offset: r.u32()?,
                milliamps: r.u16()?,
            },
            code::SET_POSITION_THRESHOLD => C::SetPositionThreshold {
                enabled: r.bool("enable")?,
                threshold: r.u16()?,
            },
            code::SET_PID_VFOC | code::SET_PID_CLOSE => {
                let pid_loop = if c == code::SET_PID_VFOC {
                    PidLoop::Vfoc
                } else {
                    PidLoop::Close
                };
                let p = r.u8()?;
                let pair = PidPair::from_byte(p).ok_or_else(|| r.invalid("PID pair", p))?;
                C::SetPid {
                    pid_loop,
                    pair,
                    first: r.u16()?,
                    second: r.u16()?,
                }
            }
            code::SET_HEARTBEAT => C::SetHeartbeat {
                timeout_ms: r.u32()?,
            },
            code::SET_PULSE_DIVIDER => C::SetPulseDivider {
                high_start: r.bool("start level")?,
                period: r.u32()?,
            },
            code::SET_SINGLE_TURN_HOME => {
                let m = r.u8()?;
                let mode = SingleTurnHomeMode::from_byte(m)
                    .ok_or_else(|| r.invalid("single-turn mode", m))?;
                let z = r.u8()?;
                let zero =
                    ZeroPointAction::from_byte(z).ok_or_else(|| r.invalid("zero action", z))?;
                let speed = r.u8()?;
                let d = r.u8()?;
                let dir = Direction::from_config_byte(d).ok_or_else(|| r.invalid("dir", d))?;
                C::SetSingleTurnHome(SingleTurnHome {
                    mode,
                    zero,
                    speed,
                    dir,
                })
            }
            code::SET_HOLD_CURRENT => {
                let b = r.u8()?;
                C::SetHoldCurrent(
                    HoldCurrent::from_byte(b).ok_or_else(|| r.invalid("hold current", b))?,
                )
            }
            code::SET_POSITION_ERROR_PROTECTION => C::SetPositionErrorProtection {
                enabled: r.bool("enable")?,
                time: r.u16()?,
                errors: r.u16()?,
            },
            code::SET_LIMIT_REMAP => C::SetLimitRemap(r.bool("enable")?),
            code::SET_IN1_MODE => C::SetIn1Output(r.bool("IN1 mode")?),
            code::READ_MOTOR_STATUS => C::ReadMotorStatus,
            code::ENABLE => C::Enable(r.bool("enable")?),
            code::MOVE_RELATIVE_AXIS => C::MoveRelativeAxis {
                speed: r.u16()?,
                acc: r.u8()?,
                delta: r.i24()?,
            },
            code::MOVE_ABSOLUTE_AXIS => C::MoveAbsoluteAxis {
                speed: r.u16()?,
                acc: r.u8()?,
                position: r.i24()?,
            },
            code::SPEED_MODE => {
                let v = r.u16()?;
                let (dir, speed) = split_dir_speed(&r, v)?;
                let acc = r.u8()?;
                let run_time = if r.is_empty() { None } else { Some(r.u24()?) };
                C::SpeedMode {
                    dir,
                    speed,
                    acc,
                    run_time,
                }
            }
            code::EMERGENCY_STOP => {
                let priority = if r.is_empty() {
                    false
                } else {
                    r.bool("priority")?
                };
                C::EmergencyStop { priority }
            }
            code::MOVE_RELATIVE_PULSES => {
                let v = r.u16()?;
                let (dir, speed) = split_dir_speed(&r, v)?;
                C::MoveRelativePulses {
                    dir,
                    speed,
                    acc: r.u8()?,
                    pulses: r.u24()?,
                }
            }
            code::MOVE_ABSOLUTE_PULSES => C::MoveAbsolutePulses {
                speed: r.u16()?,
                acc: r.u8()?,
                position: r.i24()?,
            },
            code::SET_POWER_ON_AUTORUN => match r.u8()? {
                AUTORUN_ON => C::SetPowerOnAutoRun(true),
                AUTORUN_OFF => C::SetPowerOnAutoRun(false),
                other => return Err(r.invalid("autorun flag", other)),
            },
            other => return Err(DecodeError::UnknownCode(other)),
        };
        r.finish()?;
        cmd.validate().map_err(|e| match e {
            EncodeError::OutOfRange { field, value, .. } => DecodeError::InvalidValue {
                code: c,
                field,
                value,
            },
            // validate() never returns frame errors.
            EncodeError::Frame(_) => DecodeError::BadLength {
                code: c,
                len: params.len(),
            },
        })?;
        Ok(cmd)
    }
}

/// Packs direction (bit 15) and 12-bit speed as used by `F6H`/`FDH`.
fn dir_speed(dir: Direction, speed: u16) -> u16 {
    (u16::from(dir.motion_bit()) << 15) | (speed & 0x0FFF)
}

fn split_dir_speed(r: &Reader<'_>, v: u16) -> Result<(Direction, u16), DecodeError> {
    let reserved = (v >> 12) & 0x07;
    if reserved != 0 {
        return Err(r.invalid("reserved bits", reserved));
    }
    // Bit 15 is the direction bit; `>> 15` leaves a value of 0 or 1.
    Ok((Direction::from_motion_bit((v >> 15) as u8), v & 0x0FFF))
}

fn on_off(b: bool) -> &'static str {
    if b { "on" } else { "off" }
}

impl fmt::Display for Command {
    /// Human-readable description, e.g. `move relative (pulses): CW 3200 pulses @ 300 rpm, acc 2`.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        use Command as C;
        let name = self.name();
        match *self {
            C::ReadParam { code: c, sub } => {
                write!(f, "{name}: {c:#04x}")?;
                if let Some(n) = code::name(c) {
                    write!(f, " ({n})")?;
                }
                if let Some(s) = sub {
                    write!(f, " sub {s:#04x}")?;
                }
                Ok(())
            }
            C::SetAutoReport {
                code: c,
                interval_ms,
            } => {
                write!(f, "{name}: {c:#04x}")?;
                if let Some(n) = code::name(c) {
                    write!(f, " ({n})")?;
                }
                if interval_ms == 0 {
                    write!(f, " off")
                } else {
                    write!(f, " every {interval_ms} ms")
                }
            }
            C::WriteIo { out1, out2 } => write!(f, "{name}: OUT1={out1} OUT2={out2}"),
            C::WriteUserId(id) => write!(f, "write user ID: {id:#010x}"),
            C::SetSyncMode(on)
            | C::SetAutoScreenOff(on)
            | C::SetStallProtection(on)
            | C::SetInterpolation(on)
            | C::SetKeyLock(on)
            | C::SetLimitRemap(on)
            | C::SetPowerOnAutoRun(on) => write!(f, "{name}: {}", on_off(on)),
            C::SetChecksumMode(m) => write!(f, "{name}: {m}"),
            C::SetWorkMode(m) => write!(f, "{name}: {m}"),
            C::SetCurrent { milliamps, save } => {
                write!(f, "{name}: {milliamps} mA")?;
                if !save {
                    write!(f, " (not saved)")?;
                }
                Ok(())
            }
            C::SetMicrostep(m) => write!(f, "{name}: {m}"),
            C::SetEnLevel(l) => write!(f, "{name}: {l}"),
            C::SetDirection(d) => write!(f, "{name}: {d}"),
            C::SetCanBitrate(b) => write!(f, "{name}: {b}"),
            C::SetCanId(id) | C::SetGroupId(id) => write!(f, "{name}: {id:#05x}"),
            C::SetSlaveRespond { respond, active } => write!(
                f,
                "{name}: respond {}, active {}",
                on_off(respond),
                on_off(active)
            ),
            C::SetHomeParams(p) => write!(
                f,
                "{name}: trigger {}, {} @ {} rpm, end limit {}, {}",
                if p.trigger_high { "high" } else { "low" },
                p.dir,
                p.speed,
                on_off(p.end_limit),
                p.mode
            ),
            C::GoHome(m) => write!(f, "{name}: {m}"),
            C::SetHomeOffsetCurrent { offset, milliamps } => {
                write!(f, "{name}: offset {offset:#x}, {milliamps} mA")
            }
            C::SetPositionThreshold { enabled, threshold } => {
                write!(f, "{name}: {}, {threshold}", on_off(enabled))
            }
            C::SetPid {
                pid_loop,
                pair,
                first,
                second,
            } => write!(f, "set PID ({pid_loop}): {pair} = {first}/{second}"),
            C::SetHeartbeat { timeout_ms } => {
                if timeout_ms == 0 {
                    write!(f, "{name}: off")
                } else {
                    write!(f, "{name}: {timeout_ms} ms")
                }
            }
            C::SetPulseDivider { high_start, period } => write!(
                f,
                "{name}: start {}, period {period}",
                if high_start { "high" } else { "low" }
            ),
            C::SetSingleTurnHome(h) => write!(
                f,
                "{name}: {}, {}, speed {}, {}",
                h.mode, h.zero, h.speed, h.dir
            ),
            C::SetHoldCurrent(h) => write!(f, "{name}: {h}"),
            C::SetPositionErrorProtection {
                enabled,
                time,
                errors,
            } => write!(
                f,
                "{name}: {}, time {time} (~{} ms), errors {errors}",
                on_off(enabled),
                u32::from(time) * 15
            ),
            C::SetIn1Output(out) => {
                write!(f, "{name}: IN1 as {}", if out { "output" } else { "input" })
            }
            C::Enable(on) => f.write_str(if on { "enable motor" } else { "disable motor" }),
            C::MoveRelativeAxis { speed, acc, delta } => {
                if speed == 0 {
                    write!(f, "stop (relative axis), acc {acc}")
                } else {
                    write!(f, "{name}: {delta:+} @ {speed} rpm, acc {acc}")
                }
            }
            C::MoveAbsoluteAxis {
                speed,
                acc,
                position,
            } => {
                if speed == 0 {
                    write!(f, "stop (absolute axis), acc {acc}")
                } else {
                    write!(f, "{name}: to {position} @ {speed} rpm, acc {acc}")
                }
            }
            C::SpeedMode {
                dir,
                speed,
                acc,
                run_time,
            } => {
                if speed == 0 {
                    return write!(f, "stop (speed mode), acc {acc}");
                }
                write!(f, "{name}: {dir} {speed} rpm, acc {acc}")?;
                if let Some(t) = run_time {
                    write!(f, ", run time {} ms", u64::from(t) * 10)?;
                }
                Ok(())
            }
            C::EmergencyStop { priority } => {
                write!(f, "{name}")?;
                if priority {
                    write!(f, " (priority)")?;
                }
                Ok(())
            }
            C::MoveRelativePulses {
                dir,
                speed,
                acc,
                pulses,
            } => {
                if speed == 0 {
                    write!(f, "stop (relative pulses), acc {acc}")
                } else {
                    write!(f, "{name}: {dir} {pulses} pulses @ {speed} rpm, acc {acc}")
                }
            }
            C::MoveAbsolutePulses {
                speed,
                acc,
                position,
            } => {
                if speed == 0 {
                    write!(f, "stop (absolute pulses), acc {acc}")
                } else {
                    write!(f, "{name}: to {position} @ {speed} rpm, acc {acc}")
                }
            }
            C::ReadEncoderCarry
            | C::ReadEncoderAddition
            | C::ReadSpeed
            | C::ReadPulses
            | C::ReadIo
            | C::ReadEncoderRaw
            | C::ReadVoltageCurrent
            | C::ReadAngleError
            | C::ReadEnable
            | C::ReadHomeStatus
            | C::ReleaseStall
            | C::ReadStall
            | C::RestoreDefaults
            | C::ReadVersion
            | C::Restart
            | C::ReadUserId
            | C::SyncExecute
            | C::Calibrate
            | C::SetZero
            | C::ReadMotorStatus => f.write_str(if matches!(self, C::ReadUserId) {
                "read user ID"
            } else {
                name
            }),
        }
    }
}
