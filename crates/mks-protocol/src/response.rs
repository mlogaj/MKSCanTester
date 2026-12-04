//! Responses sent from the driver to the host ("uplink" frames).

use std::fmt;

use crate::code;
use crate::codec::{Reader, split_frame};
use crate::command::Command;
use crate::error::DecodeError;
use crate::frame::Frame;
use crate::types::{
    AckStatus, AutoRunStatus, CalibrationStatus, ChecksumMode, CurrentStatus, GoHomeStatus,
    HomeState, IoStatus, MotionStatus, MotorStatus,
};

/// Version information returned by `40H` (manual 5.1.11).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct VersionInfo {
    calibrated: bool,
    hardware: u8,
    firmware: [u8; 3],
    firmware_len: u8,
    boot: Option<u8>,
}

// The layout table of 5.1.11 (manual V1.0.9) is inconsistent: it shows "Bytes 3-4
// firmVer[3]", "Byte5 bootVer" and "DLC 5". Verified on real hardware (SERVO57D_CAN,
// firmware 1.0.6): the reply is `40 14 01 00 06 CRC`, i.e. three firmware bytes and no
// boot-version byte. Decoding: 3 bytes after the cal/hardware byte = firmware only;
// 4 bytes = firmware + boot version; 2 bytes = 1 firmware byte + boot version.
impl VersionInfo {
    /// Creates version info; `firmware` must have 1..=3 bytes and `hardware` fits 4 bits.
    pub fn new(calibrated: bool, hardware: u8, firmware: &[u8], boot: Option<u8>) -> Option<Self> {
        if firmware.is_empty() || firmware.len() > 3 || hardware > 0x0F {
            return None;
        }
        let mut fw = [0u8; 3];
        fw[..firmware.len()].copy_from_slice(firmware);
        Some(VersionInfo {
            calibrated,
            hardware,
            firmware: fw,
            // At most 3, checked above.
            firmware_len: firmware.len() as u8,
            boot,
        })
    }

    /// `true` if the motor has been calibrated.
    pub fn calibrated(&self) -> bool {
        self.calibrated
    }

    /// Hardware (board type) code, see [`VersionInfo::hardware_name`].
    pub fn hardware(&self) -> u8 {
        self.hardware
    }

    /// Board type name for the hardware code (e.g. `S57D_CAN`), if known.
    pub fn hardware_name(&self) -> Option<&'static str> {
        Some(match self.hardware {
            1 => "S42D_485",
            2 => "S42D_CAN",
            3 => "S57D_485",
            4 => "S57D_CAN",
            5 => "S28D_485",
            6 => "S28D_CAN",
            7 => "S35D_485",
            8 => "S35D_CAN",
            _ => return None,
        })
    }

    /// Firmware version bytes as sent by the driver.
    pub fn firmware(&self) -> &[u8] {
        &self.firmware[..usize::from(self.firmware_len).min(3)]
    }

    /// Boot loader version byte (`0x10` = RS485 boot loader, `0x20` = CAN boot loader),
    /// if the firmware sends it (firmware 1.0.6 does not).
    pub fn boot(&self) -> Option<u8> {
        self.boot
    }
}

impl fmt::Display for VersionInfo {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.hardware_name() {
            Some(n) => write!(f, "hw {n}")?,
            None => write!(f, "hw {}", self.hardware)?,
        }
        write!(f, ", fw ")?;
        for (i, b) in self.firmware().iter().enumerate() {
            if i > 0 {
                f.write_str(".")?;
            }
            write!(f, "{b:x}")?;
        }
        if let Some(boot) = self.boot {
            write!(f, ", boot {boot:#04x}")?;
        }
        write!(
            f,
            ", {}",
            if self.calibrated {
                "calibrated"
            } else {
                "not calibrated"
            }
        )
    }
}

/// Result of reading a configuration parameter with
/// [`Command::ReadParam`](crate::Command::ReadParam) (manual 5.1.10).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ParamValue {
    /// The parameter value, expressed as the set command that would write it.
    Value(Command),
    /// The driver does not support reading this parameter (`code FF FF`).
    Unsupported(u8),
}

impl fmt::Display for ParamValue {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ParamValue::Value(cmd) => write!(f, "parameter {cmd}"),
            ParamValue::Unsupported(c) => write!(f, "parameter {c:#04x} not readable"),
        }
    }
}

/// A response frame sent by a SERVO42D/57D.
///
/// The layout depends on the command code in `data[0]`; see [`Response::decode`].
/// Section numbers refer to the *MKS SERVO42D/57D CAN User Manual V1.0.9*.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Response {
    /// `30H` – encoder carry (int32, turns) and single-turn value (0..=0x3FFF) (5.1.1).
    EncoderCarry {
        /// Number of full turns.
        carry: i32,
        /// Position within the turn, 0..=0x3FFF.
        value: u16,
    },
    /// `31H` – accumulated multi-turn encoder value (int48, 0x4000 per turn) (5.1.2).
    EncoderAddition(i64),
    /// `32H` – speed in rpm; CCW positive, CW negative (5.1.3).
    Speed(i16),
    /// `33H` – number of received pulses (int32) (5.1.4).
    Pulses(i32),
    /// `34H` – IO port status (6.1).
    Io(IoStatus),
    /// `35H` – raw accumulated multi-turn encoder value (int48) (5.1.5).
    EncoderRaw(i64),
    /// `38H` – bus voltage and current (5.1.13).
    VoltageCurrent {
        /// Voltage in mV.
        millivolts: u16,
        /// Current in mA.
        milliamps: u16,
    },
    /// `39H` – position angle error (int32, 51200 = 360°) (5.1.6).
    AngleError(i32),
    /// `3AH` – motor enable state (5.1.7).
    Enabled(bool),
    /// `3BH` – homing status (5.1.8). Firmware V1.0.9 sends two states (single-turn
    /// and non-single-turn homing); older firmware only one.
    HomeStatus {
        /// Single-turn zero-return state (`status1`).
        single_turn: HomeState,
        /// Non-single-turn zero-return state (`status2`), if present.
        homing: Option<HomeState>,
    },
    /// `3EH` – stall state (5.4.3).
    Stalled(bool),
    /// `40H` – version information (5.1.11).
    Version(VersionInfo),
    /// `42H` – the user ID (answer to a read) (5.1.12).
    UserId(u32),
    /// `01H` – result of configuring periodic reporting of `code` (5.1.9).
    AutoReport {
        /// The reported parameter's code.
        code: u8,
        /// Set status.
        status: AckStatus,
    },
    /// `80H` – calibration status (5.2.1).
    Calibration(CalibrationStatus),
    /// `83H` – set-current status (5.2.3).
    Current(CurrentStatus),
    /// `91H` – go-home status (7.3.6).
    GoHome(GoHomeStatus),
    /// `F1H` – motor running status (9.2.1).
    MotorStatus(MotorStatus),
    /// `F4H`/`F5H`/`F6H`/`FDH`/`FEH` – motion (or stop) status (10, 11).
    Motion {
        /// The motion command code.
        code: u8,
        /// Run state.
        status: MotionStatus,
    },
    /// `FFH` – power-on auto-run setting status (10.3).
    PowerOnAutoRun(AutoRunStatus),
    /// Generic success/failure answer of a set/write command (e.g. `82H`, `F3H`, `F7H`,
    /// `3DH`, `92H`, …).
    Ack {
        /// The command code being acknowledged.
        code: u8,
        /// Success or failure.
        status: AckStatus,
    },
}

/// Codes whose response is a single generic success/failure byte.
fn is_ack_code(c: u8) -> bool {
    matches!(
        c,
        code::WRITE_IO
            | code::RELEASE_STALL
            | code::RESTORE_DEFAULTS
            | code::RESTART
            | code::USER_ID
            | code::SET_SYNC_MODE
            | code::SET_CHECKSUM_MODE
            | code::SET_WORK_MODE
            | code::SET_MICROSTEP
            | code::SET_EN_LEVEL
            | code::SET_DIRECTION
            | code::SET_AUTO_SCREEN_OFF
            | code::SET_STALL_PROTECTION
            | code::SET_INTERPOLATION
            | code::SET_CAN_BITRATE
            | code::SET_CAN_ID
            | code::SET_SLAVE_RESPOND
            | code::SET_GROUP_ID
            | code::SET_KEY_LOCK
            | code::SET_HOME_PARAMS
            | code::SET_ZERO
            | code::SET_HOME_OFFSET_CURRENT
            | code::SET_POSITION_THRESHOLD
            | code::SET_PID_VFOC
            | code::SET_PID_CLOSE
            | code::SET_HEARTBEAT
            | code::SET_PULSE_DIVIDER
            | code::SET_SINGLE_TURN_HOME
            | code::SET_HOLD_CURRENT
            | code::SET_POSITION_ERROR_PROTECTION
            | code::SET_LIMIT_REMAP
            | code::SET_IN1_MODE
            | code::ENABLE
            | code::EMERGENCY_STOP
    )
}

/// `true` for the motion command codes `F4H`/`F5H`/`F6H`/`FDH`/`FEH`.
fn is_motion_code(c: u8) -> bool {
    matches!(
        c,
        code::MOVE_RELATIVE_AXIS
            | code::MOVE_ABSOLUTE_AXIS
            | code::SPEED_MODE
            | code::MOVE_RELATIVE_PULSES
            | code::MOVE_ABSOLUTE_PULSES
    )
}

impl Response {
    /// The command code (`data[0]`) this response belongs to.
    pub fn code(&self) -> u8 {
        use Response as R;
        match *self {
            R::EncoderCarry { .. } => code::READ_ENCODER_CARRY,
            R::EncoderAddition(_) => code::READ_ENCODER_ADDITION,
            R::Speed(_) => code::READ_SPEED,
            R::Pulses(_) => code::READ_PULSES,
            R::Io(_) => code::READ_IO,
            R::EncoderRaw(_) => code::READ_ENCODER_RAW,
            R::VoltageCurrent { .. } => code::READ_VOLTAGE_CURRENT,
            R::AngleError(_) => code::READ_ANGLE_ERROR,
            R::Enabled(_) => code::READ_ENABLE,
            R::HomeStatus { .. } => code::READ_HOME_STATUS,
            R::Stalled(_) => code::READ_STALL,
            R::Version(_) => code::READ_VERSION,
            R::UserId(_) => code::USER_ID,
            R::AutoReport { .. } => code::AUTO_REPORT,
            R::Calibration(_) => code::CALIBRATE,
            R::Current(_) => code::SET_CURRENT,
            R::GoHome(_) => code::GO_HOME,
            R::MotorStatus(_) => code::READ_MOTOR_STATUS,
            R::Motion { code, .. } | R::Ack { code, .. } => code,
            R::PowerOnAutoRun(_) => code::SET_POWER_ON_AUTORUN,
        }
    }

    /// Decodes a response frame, verifying the default checksum.
    ///
    /// Never panics; malformed, short or CRC-invalid frames yield a [`DecodeError`].
    /// Answers to [`Command::ReadParam`] must be decoded with
    /// [`Response::decode_param`] instead, because they reuse the set-command layout.
    pub fn decode(frame: &Frame) -> Result<Response, DecodeError> {
        Self::decode_with(frame, ChecksumMode::Checksum8)
    }

    /// Like [`Response::decode`] with a selectable checksum method.
    pub fn decode_with(frame: &Frame, mode: ChecksumMode) -> Result<Response, DecodeError> {
        let (c, params) = split_frame(frame, mode)?;
        let mut r = Reader::new(c, params);
        let resp = Self::decode_params(c, &mut r)?;
        r.finish()?;
        Ok(resp)
    }

    fn decode_params(c: u8, r: &mut Reader<'_>) -> Result<Response, DecodeError> {
        use Response as R;
        Ok(match c {
            code::READ_ENCODER_CARRY => R::EncoderCarry {
                carry: r.i32()?,
                value: r.u16()?,
            },
            code::READ_ENCODER_ADDITION => R::EncoderAddition(r.i48()?),
            code::READ_SPEED => R::Speed(r.i16()?),
            code::READ_PULSES => R::Pulses(r.i32()?),
            code::READ_IO => R::Io(IoStatus { raw: r.u8()? }),
            code::READ_ENCODER_RAW => R::EncoderRaw(r.i48()?),
            code::READ_VOLTAGE_CURRENT => R::VoltageCurrent {
                millivolts: r.u16()?,
                milliamps: r.u16()?,
            },
            code::READ_ANGLE_ERROR => R::AngleError(r.i32()?),
            code::READ_ENABLE => R::Enabled(r.bool("enable state")?),
            code::READ_HOME_STATUS => {
                let single_turn = HomeState::from_byte(r.u8()?);
                let homing = if r.is_empty() {
                    None
                } else {
                    Some(HomeState::from_byte(r.u8()?))
                };
                R::HomeStatus {
                    single_turn,
                    homing,
                }
            }
            code::READ_STALL => R::Stalled(r.bool("stall state")?),
            code::READ_VERSION => {
                let b = r.u8()?;
                let n = r.remaining();
                if !(2..=4).contains(&n) {
                    return Err(DecodeError::BadLength {
                        code: c,
                        len: n + 1,
                    });
                }
                // 3 bytes: firmware only (verified on hardware, fw 1.0.6);
                // 2 or 4 bytes: firmware followed by the boot-version byte.
                let fw_len = if n == 3 { 3 } else { n - 1 };
                let mut fw = [0u8; 3];
                for slot in fw.iter_mut().take(fw_len) {
                    *slot = r.u8()?;
                }
                let boot = if n == 3 { None } else { Some(r.u8()?) };
                R::Version(VersionInfo {
                    calibrated: (b >> 4) != 0,
                    hardware: b & 0x0F,
                    firmware: fw,
                    // fw_len is 1..=3.
                    firmware_len: fw_len as u8,
                    boot,
                })
            }
            code::USER_ID if r.remaining() == 4 => R::UserId(r.u32()?),
            code::AUTO_REPORT => R::AutoReport {
                code: r.u8()?,
                status: AckStatus::from_byte(r.u8()?),
            },
            code::CALIBRATE => R::Calibration(CalibrationStatus::from_byte(r.u8()?)),
            code::SET_CURRENT => R::Current(CurrentStatus::from_byte(r.u8()?)),
            code::GO_HOME => R::GoHome(GoHomeStatus::from_byte(r.u8()?)),
            code::READ_MOTOR_STATUS => R::MotorStatus(MotorStatus::from_byte(r.u8()?)),
            code::SET_POWER_ON_AUTORUN => R::PowerOnAutoRun(AutoRunStatus::from_byte(r.u8()?)),
            c if is_motion_code(c) => R::Motion {
                code: c,
                status: MotionStatus::from_byte(r.u8()?),
            },
            c if is_ack_code(c) => R::Ack {
                code: c,
                status: AckStatus::from_byte(r.u8()?),
            },
            other => return Err(DecodeError::UnknownCode(other)),
        })
    }

    /// Decodes the answer to a [`Command::ReadParam`] request (manual 5.1.10), verifying
    /// the default checksum.
    pub fn decode_param(frame: &Frame) -> Result<ParamValue, DecodeError> {
        Self::decode_param_with(frame, ChecksumMode::Checksum8)
    }

    /// Like [`Response::decode_param`] with a selectable checksum method.
    pub fn decode_param_with(frame: &Frame, mode: ChecksumMode) -> Result<ParamValue, DecodeError> {
        let (c, params) = split_frame(frame, mode)?;
        if params == [0xFF, 0xFF] {
            return Ok(ParamValue::Unsupported(c));
        }
        let payload = frame.payload();
        Command::from_payload(payload).map(ParamValue::Value)
    }

    /// For motion responses: `true` when the status is final (completed, failed or
    /// stopped by end limit), i.e. no further status for this motion will follow.
    pub fn is_motion_final(&self) -> bool {
        matches!(
            self,
            Response::Motion {
                status: MotionStatus::Completed
                    | MotionStatus::Failed
                    | MotionStatus::EndLimitStopped,
                ..
            }
        )
    }
}

fn yes_no(b: bool) -> &'static str {
    if b { "yes" } else { "no" }
}

impl fmt::Display for Response {
    /// Human-readable description, e.g. `read speed: -120 rpm`.
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        use Response as R;
        let name = code::name(self.code()).unwrap_or("unknown");
        match *self {
            R::EncoderCarry { carry, value } => {
                write!(f, "{name}: carry {carry}, value {value:#06x}")
            }
            R::EncoderAddition(v) | R::EncoderRaw(v) => write!(f, "{name}: {v}"),
            R::Speed(rpm) => write!(f, "{name}: {rpm} rpm"),
            R::Pulses(p) => write!(f, "{name}: {p}"),
            R::Io(s) => write!(f, "{name}: {s}"),
            R::VoltageCurrent {
                millivolts,
                milliamps,
            } => write!(f, "{name}: {millivolts} mV, {milliamps} mA"),
            R::AngleError(e) => write!(f, "{name}: {e}"),
            R::Enabled(e) => write!(f, "{name}: enabled {}", yes_no(e)),
            R::HomeStatus {
                single_turn,
                homing,
            } => {
                write!(f, "{name}: single-turn {single_turn}")?;
                if let Some(h) = homing {
                    write!(f, ", homing {h}")?;
                }
                Ok(())
            }
            R::Stalled(s) => write!(f, "{name}: stalled {}", yes_no(s)),
            R::Version(v) => write!(f, "{name}: {v}"),
            R::UserId(id) => write!(f, "user ID: {id:#010x}"),
            R::AutoReport { code: c, status } => {
                write!(f, "{name} {c:#04x}")?;
                if let Some(n) = code::name(c) {
                    write!(f, " ({n})")?;
                }
                write!(f, ": {status}")
            }
            R::Calibration(s) => write!(f, "{name}: {s}"),
            R::Current(s) => write!(f, "{name}: {s}"),
            R::GoHome(s) => write!(f, "{name}: {s}"),
            R::MotorStatus(s) => write!(f, "{name}: {s}"),
            R::Motion { status, .. } => write!(f, "{name}: {status}"),
            R::PowerOnAutoRun(s) => write!(f, "{name}: {s}"),
            R::Ack { status, .. } => write!(f, "{name}: {status}"),
        }
    }
}
