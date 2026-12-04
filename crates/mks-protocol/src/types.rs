//! Typed parameter values used by [`Command`](crate::Command) and
//! [`Response`](crate::Response).
//!
//! Every enum maps 1:1 to a byte value documented in the MKS SERVO42D/57D CAN user
//! manual (see the crate documentation for the exact manual version).

use std::fmt;

use crate::error::EncodeError;

/// Rotation direction.
///
/// The wire encoding differs between commands, therefore this type has no single
/// `as u8` value; the encoding is done per command:
///
/// * motion commands `F6H`/`FDH` (bit 7 of byte 2): `0` = CW, `1` = CCW,
/// * `86H` (pulse-interface direction), `90H` (home direction) and `9AH`
///   (single-turn home direction): `0` = CW, `1` = CCW.
///
/// The read-speed command `32H` reports CCW as a positive and CW as a negative rpm.
///
/// The manual is not consistent here: the field definitions in 10.1 / 11.1.1 say
/// *"dir: 0/1 (CCW/CW)"*, while the example in 11.1.3 calls bit 7 = 0 "clockwise".
/// Verified on real hardware (SERVO57D_CAN, firmware 1.0.6): with bit 7 = 1 the encoder
/// value (`31H`) increases and `32H` reports a positive speed, i.e. counter-clockwise by the
/// `32H` definition. So bit 7 = 0 is CW and 1 is CCW – the same as `86H`/`90H`/`9AH`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Direction {
    /// Clockwise.
    Cw,
    /// Counter-clockwise.
    Ccw,
}

impl Direction {
    /// Encoding used by the motion commands `F6H`/`FDH` (value of bit 7): CW = 0, CCW = 1
    /// (verified on hardware, see the type docs).
    pub(crate) fn motion_bit(self) -> u8 {
        match self {
            Direction::Cw => 0,
            Direction::Ccw => 1,
        }
    }

    pub(crate) fn from_motion_bit(bit: u8) -> Self {
        if bit == 0 {
            Direction::Cw
        } else {
            Direction::Ccw
        }
    }

    /// Encoding used by the configuration commands `86H`/`90H`/`9AH`: CW = 0, CCW = 1.
    pub(crate) fn config_byte(self) -> u8 {
        match self {
            Direction::Cw => 0,
            Direction::Ccw => 1,
        }
    }

    pub(crate) fn from_config_byte(b: u8) -> Option<Self> {
        match b {
            0 => Some(Direction::Cw),
            1 => Some(Direction::Ccw),
            _ => None,
        }
    }

    /// The opposite direction.
    pub fn reversed(self) -> Self {
        match self {
            Direction::Cw => Direction::Ccw,
            Direction::Ccw => Direction::Cw,
        }
    }
}

impl fmt::Display for Direction {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Direction::Cw => "CW",
            Direction::Ccw => "CCW",
        })
    }
}

/// Defines a fieldless enum with a byte encoding, `TryFrom<u8>`, `as_byte()`, `ALL` and `Display`.
macro_rules! byte_enum {
    (
        $(#[$meta:meta])*
        $name:ident { $( $(#[$vmeta:meta])* $variant:ident = $value:expr => $text:expr ),+ $(,)? }
    ) => {
        $(#[$meta])*
        #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
        pub enum $name {
            $( $(#[$vmeta])* $variant ),+
        }

        impl $name {
            /// All variants in wire-value order.
            pub const ALL: &'static [$name] = &[$($name::$variant),+];

            /// The byte value sent on the bus.
            pub fn as_byte(self) -> u8 {
                match self {
                    $($name::$variant => $value),+
                }
            }

            /// Parses the byte value sent on the bus.
            pub fn from_byte(b: u8) -> Option<Self> {
                match b {
                    $($value => Some($name::$variant),)+
                    _ => None,
                }
            }
        }

        impl TryFrom<u8> for $name {
            type Error = u8;

            /// Converts a wire byte, returning the byte back if it is not a valid value.
            fn try_from(b: u8) -> Result<Self, u8> {
                Self::from_byte(b).ok_or(b)
            }
        }

        impl fmt::Display for $name {
            fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str(match self {
                    $($name::$variant => $text),+
                })
            }
        }
    };
}

byte_enum! {
    /// Working mode (`82H`, manual 5.2.2).
    WorkMode {
        /// Pulse interface, open loop.
        CrOpen = 0x00 => "CR_OPEN",
        /// Pulse interface, closed loop.
        CrClose = 0x01 => "CR_CLOSE",
        /// Pulse interface, FOC.
        CrVfoc = 0x02 => "CR_vFOC",
        /// Bus (serial/CAN) interface, open loop.
        SrOpen = 0x03 => "SR_OPEN",
        /// Bus (serial/CAN) interface, closed loop.
        SrClose = 0x04 => "SR_CLOSE",
        /// Bus (serial/CAN) interface, FOC.
        SrVfoc = 0x05 => "SR_vFOC",
    }
}

impl WorkMode {
    /// `true` for the bus-control modes (`SR_*`) in which motion commands are accepted.
    pub fn is_bus_mode(self) -> bool {
        matches!(
            self,
            WorkMode::SrOpen | WorkMode::SrClose | WorkMode::SrVfoc
        )
    }

    /// Maximum speed in rpm for this mode (manual 9.1): open 400, close 1500, FOC 3000.
    pub fn max_rpm(self) -> u16 {
        match self {
            WorkMode::CrOpen | WorkMode::SrOpen => 400,
            WorkMode::CrClose | WorkMode::SrClose => 1500,
            WorkMode::CrVfoc | WorkMode::SrVfoc => 3000,
        }
    }
}

byte_enum! {
    /// Active level of the EN pin (`85H`, manual 5.2.6).
    EnLevel {
        /// Enabled while EN is low.
        ActiveLow = 0x00 => "active low",
        /// Enabled while EN is high.
        ActiveHigh = 0x01 => "active high",
        /// Always enabled (Hold).
        Hold = 0x02 => "always (hold)",
    }
}

byte_enum! {
    /// CAN bit rate (`8AH`, manual 5.2.10).
    CanBitrate {
        /// 125 kbit/s.
        K125 = 0x00 => "125K",
        /// 250 kbit/s.
        K250 = 0x01 => "250K",
        /// 500 kbit/s (factory default).
        K500 = 0x02 => "500K",
        /// 1 Mbit/s.
        M1 = 0x03 => "1M",
    }
}

impl CanBitrate {
    /// Bit rate in bit/s.
    pub fn bits_per_second(self) -> u32 {
        match self {
            CanBitrate::K125 => 125_000,
            CanBitrate::K250 => 250_000,
            CanBitrate::K500 => 500_000,
            CanBitrate::M1 => 1_000_000,
        }
    }
}

byte_enum! {
    /// Checksum method (`4CH`, manual 5.2.13 and Part 4).
    ChecksumMode {
        /// `CRC = (ID + sum(bytes)) & 0xFF` (factory default).
        Checksum8 = 0x00 => "CHECKSUM 8bit",
        /// The CRC byte is always `0x6B`.
        Fixed6B = 0x01 => "fixed 0x6B",
    }
}

byte_enum! {
    /// Homing method (`hm_mode` of `90H`, manual 7.3.2).
    HomeMode {
        /// Home on an origin (end-stop) switch.
        Switch = 0x00 => "origin switch",
        /// Home against a mechanical limit (torque based).
        MechanicalLimit = 0x01 => "mechanical limit",
        /// Single-turn zero return.
        SingleTurn = 0x02 => "single turn",
    }
}

byte_enum! {
    /// Execution mode of the go-home command (`91H`, manual 7.3.6).
    GoHomeMode {
        /// "Return to zero" – search the origin using the configured home method.
        Home = 0x00 => "return to zero",
        /// "Coordinate zeroing" – run directly to the known zero coordinate.
        CoordinateZero = 0x01 => "coordinate zeroing",
    }
}

byte_enum! {
    /// Single-turn zero-return method (`mode` of `9AH`, manual 7.3.4).
    SingleTurnHomeMode {
        /// Single-turn zero return disabled.
        Disabled = 0x00 => "disabled",
        /// Return in the configured direction.
        DirMode = 0x01 => "DirMode",
        /// Return along the shortest path.
        NearMode = 0x02 => "NearMode",
    }
}

byte_enum! {
    /// What to do with the single-turn zero point (`enable` of `9AH`, manual 7.3.4).
    ZeroPointAction {
        /// Clear the zero point.
        Clear = 0x00 => "clear zero",
        /// Set the current position as the zero point.
        Set = 0x01 => "set zero",
        /// Keep the existing zero point.
        Keep = 0x02 => "keep zero",
    }
}

byte_enum! {
    /// PID loop selected by `96H` (vFOC) / `97H` (CLOSE), manual 5.3.
    PidLoop {
        /// vFOC mode parameters (`96H`).
        Vfoc = 0x96 => "vFOC",
        /// CLOSE mode parameters (`97H`).
        Close = 0x97 => "CLOSE",
    }
}

byte_enum! {
    /// Parameter pair selected by the `CMD` byte of `96H`/`97H`, manual 5.3.
    PidPair {
        /// Kp and Ki.
        KpKi = 0x00 => "Kp/Ki",
        /// Kd and Kv.
        KdKv = 0x01 => "Kd/Kv",
    }
}

/// Microstep (subdivision) setting (`84H`, manual 5.2.5), 1..=256.
///
/// Encoded as a single byte; 256 is sent as `0x00`.
// TODO(verify): the manual (V1.0.9 5.2.5, V1.0.6 "micstep(00~FF)") supports 1..256 but
// does not state explicitly that 256 is encoded as 0x00. This follows the convention of
// the older MKS SERVO42C/57C manuals.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct Microstep(u16);

impl Microstep {
    /// Factory default: 16 microsteps (3200 pulses per revolution).
    pub const DEFAULT: Microstep = Microstep(16);

    /// Creates a microstep value; valid range is 1..=256.
    pub fn new(value: u16) -> Result<Self, EncodeError> {
        if (1..=256).contains(&value) {
            Ok(Microstep(value))
        } else {
            Err(EncodeError::out_of_range("microstep", value, 1, 256))
        }
    }

    /// Microsteps per full step.
    pub fn get(self) -> u16 {
        self.0
    }

    /// Wire byte (256 → `0x00`).
    pub fn as_byte(self) -> u8 {
        // 1..=255 fit; 256 wraps to 0 by design.
        (self.0 & 0xFF) as u8
    }

    /// Parses the wire byte (`0x00` → 256).
    pub fn from_byte(b: u8) -> Self {
        if b == 0 {
            Microstep(256)
        } else {
            Microstep(u16::from(b))
        }
    }
}

impl Default for Microstep {
    fn default() -> Self {
        Self::DEFAULT
    }
}

impl fmt::Display for Microstep {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}", self.0)
    }
}

/// Holding current as a percentage of the working current (`9BH`, manual 5.2.4).
///
/// Valid values are 10, 20, …, 90 %; on the wire `0x00` = 10 % … `0x08` = 90 %.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct HoldCurrent(u8);

impl HoldCurrent {
    /// Creates a holding current from a percentage (10, 20, …, 90).
    pub fn from_percent(percent: u8) -> Result<Self, EncodeError> {
        if (10..=90).contains(&percent) && percent.is_multiple_of(10) {
            Ok(HoldCurrent(percent / 10 - 1))
        } else {
            Err(EncodeError::out_of_range(
                "hold current percent (multiple of 10)",
                percent,
                10,
                90,
            ))
        }
    }

    /// Parses the wire byte (0..=8).
    pub fn from_byte(b: u8) -> Option<Self> {
        (b <= 8).then_some(HoldCurrent(b))
    }

    /// Wire byte (0..=8).
    pub fn as_byte(self) -> u8 {
        self.0
    }

    /// Percentage of the working current (10..=90).
    pub fn percent(self) -> u8 {
        (self.0 + 1) * 10
    }
}

impl fmt::Display for HoldCurrent {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "{}%", self.percent())
    }
}

/// Write request for one output in [`Command::WriteIo`](crate::Command::WriteIo)
/// (`36H`, manual 6.3).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum OutputWrite {
    /// Mask `0`: do not write this output (default).
    #[default]
    Skip,
    /// Mask `1`: write the given level.
    Set(bool),
    /// Mask `2`: keep the output value unchanged.
    Keep,
}

impl fmt::Display for OutputWrite {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            OutputWrite::Skip => f.write_str("-"),
            OutputWrite::Set(v) => write!(f, "{}", u8::from(*v)),
            OutputWrite::Keep => f.write_str("keep"),
        }
    }
}

/// State of the IO ports as returned by `34H` (manual 6.1).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub struct IoStatus {
    /// The raw status byte.
    pub raw: u8,
}

impl IoStatus {
    /// IN_1 (bit 0). With limit remapping (`9EH`) enabled this is the EN pin state.
    pub fn in1(self) -> bool {
        self.raw & 0x01 != 0
    }
    /// IN_2 (bit 1). With limit remapping (`9EH`) enabled this is the DIR pin state.
    pub fn in2(self) -> bool {
        self.raw & 0x02 != 0
    }
    /// OUT_1 (bit 2).
    pub fn out1(self) -> bool {
        self.raw & 0x04 != 0
    }
    /// OUT_2 (bit 3).
    pub fn out2(self) -> bool {
        self.raw & 0x08 != 0
    }
}

impl fmt::Display for IoStatus {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "IN1={} IN2={} OUT1={} OUT2={}",
            u8::from(self.in1()),
            u8::from(self.in2()),
            u8::from(self.out1()),
            u8::from(self.out2())
        )
    }
}

/// Defines a status enum with known values plus an `Unknown(u8)` fallback.
macro_rules! status_enum {
    (
        $(#[$meta:meta])*
        $name:ident { $( $(#[$vmeta:meta])* $variant:ident = $value:expr => $text:expr ),+ $(,)? }
    ) => {
        $(#[$meta])*
        #[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
        pub enum $name {
            $( $(#[$vmeta])* $variant, )+
            /// A value not documented in the manual.
            Unknown(u8),
        }

        impl $name {
            /// Parses a status byte (never fails; undocumented values map to `Unknown`).
            pub fn from_byte(b: u8) -> Self {
                match b {
                    $($value => $name::$variant,)+
                    other => $name::Unknown(other),
                }
            }

            /// The raw status byte.
            pub fn as_byte(self) -> u8 {
                match self {
                    $($name::$variant => $value,)+
                    $name::Unknown(b) => b,
                }
            }
        }

        impl fmt::Display for $name {
            fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                match self {
                    $($name::$variant => f.write_str($text),)+
                    $name::Unknown(b) => write!(f, "unknown status {b:#04x}"),
                }
            }
        }
    };
}

status_enum! {
    /// Generic "set" status returned by most configuration commands (0 = fail, 1 = success).
    AckStatus {
        /// The command failed.
        Failed = 0 => "failed",
        /// The command succeeded.
        Success = 1 => "success",
    }
}

impl AckStatus {
    /// `true` for [`AckStatus::Success`].
    pub fn is_success(self) -> bool {
        self == AckStatus::Success
    }
}

status_enum! {
    /// Status of the set-current command `83H` (manual 5.2.3).
    CurrentStatus {
        /// Setting failed.
        Failed = 0 => "failed",
        /// Set and saved.
        Saved = 1 => "success (saved)",
        /// Set without saving (runtime only).
        NotSaved = 2 => "success (not saved)",
    }
}

status_enum! {
    /// Status of the calibrate command `80H` (manual 5.2.1).
    CalibrationStatus {
        /// Calibration in progress.
        Calibrating = 0 => "calibrating",
        /// Calibration succeeded.
        Success = 1 => "calibration successful",
        /// Calibration failed.
        Failed = 2 => "calibration failed",
    }
}

status_enum! {
    /// Status of the go-home command `91H` (manual 7.3.6).
    GoHomeStatus {
        /// Homing failed.
        Failed = 0 => "failed",
        /// Homing started.
        Started = 1 => "started",
        /// Homing completed.
        Completed = 2 => "completed",
    }
}

status_enum! {
    /// Homing state reported by `3BH` (manual 5.1.8).
    HomeState {
        /// Homing in progress.
        InProgress = 0 => "homing",
        /// Homing succeeded.
        Success = 1 => "home success",
        /// Homing failed.
        Failed = 2 => "home failed",
    }
}

status_enum! {
    /// Status of the motion commands `F4H`/`F5H`/`F6H`/`FDH`/`FEH` (manual 10, 11).
    ///
    /// For a stop request (speed 0) the same codes mean "stop failed / stopping /
    /// stopped / stopped by end stop".
    MotionStatus {
        /// Run (or stop) failed.
        Failed = 0 => "failed",
        /// Run (or stop) started.
        Started = 1 => "started",
        /// Run (or stop) completed.
        Completed = 2 => "completed",
        /// Stopped by the end-limit switch.
        EndLimitStopped = 3 => "stopped by end limit",
        /// Command stored, waiting for the synchronous execute command `4BH`.
        SyncReceived = 5 => "received (sync mode)",
    }
}

status_enum! {
    /// Motor run state reported by `F1H` (manual 9.2.1).
    MotorStatus {
        /// Query failed.
        QueryFailed = 0 => "query failed",
        /// Motor stopped.
        Stopped = 1 => "stopped",
        /// Accelerating.
        Accelerating = 2 => "speed up",
        /// Decelerating.
        Decelerating = 3 => "speed down",
        /// Running at full (target) speed.
        FullSpeed = 4 => "full speed",
        /// Homing.
        Homing = 5 => "homing",
        /// Calibrating.
        Calibrating = 6 => "calibrating",
    }
}

impl MotorStatus {
    /// `true` while the motor is moving (accelerating, decelerating, full speed or homing).
    pub fn is_running(self) -> bool {
        matches!(
            self,
            MotorStatus::Accelerating
                | MotorStatus::Decelerating
                | MotorStatus::FullSpeed
                | MotorStatus::Homing
        )
    }
}

status_enum! {
    /// Status of the power-on auto-run command `FFH` (manual 10.3).
    AutoRunStatus {
        /// Setting failed.
        Failed = 0 => "failed",
        /// Setting started.
        Started = 1 => "started",
        /// Setting completed.
        Completed = 2 => "completed",
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn microstep_256_is_zero() {
        let m = Microstep::new(256).expect("valid");
        assert_eq!(m.as_byte(), 0);
        assert_eq!(Microstep::from_byte(0), m);
        assert_eq!(Microstep::from_byte(16).get(), 16);
        assert!(Microstep::new(0).is_err());
        assert!(Microstep::new(257).is_err());
    }

    #[test]
    fn hold_current_mapping() {
        let h = HoldCurrent::from_percent(10).expect("valid");
        assert_eq!(h.as_byte(), 0);
        assert_eq!(
            HoldCurrent::from_percent(90).map(HoldCurrent::as_byte),
            Ok(8)
        );
        assert!(HoldCurrent::from_percent(95).is_err());
        assert!(HoldCurrent::from_percent(100).is_err());
        assert_eq!(HoldCurrent::from_byte(4).map(|h| h.percent()), Some(50));
        assert_eq!(HoldCurrent::from_byte(9), None);
    }

    #[test]
    fn byte_enums_round_trip() {
        for m in WorkMode::ALL {
            assert_eq!(WorkMode::from_byte(m.as_byte()), Some(*m));
        }
        assert_eq!(WorkMode::try_from(6), Err(6));
        assert_eq!(WorkMode::SrVfoc.to_string(), "SR_vFOC");
        assert_eq!(CanBitrate::K500.bits_per_second(), 500_000);
    }

    #[test]
    fn io_status_bits() {
        let s = IoStatus { raw: 0b1010 };
        assert!(!s.in1() && s.in2() && !s.out1() && s.out2());
        assert_eq!(s.to_string(), "IN1=0 IN2=1 OUT1=0 OUT2=1");
    }

    #[test]
    fn status_unknown_fallback() {
        assert_eq!(MotionStatus::from_byte(9), MotionStatus::Unknown(9));
        assert_eq!(MotionStatus::Unknown(9).as_byte(), 9);
        assert_eq!(MotionStatus::from_byte(3), MotionStatus::EndLimitStopped);
    }
}
