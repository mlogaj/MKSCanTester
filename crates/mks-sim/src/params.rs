//! Configuration parameters of a simulated motor and their factory defaults.

use mks_protocol::{
    CanBitrate, ChecksumMode, Direction, EnLevel, HoldCurrent, HomeMode, HomeParams, Microstep,
    SingleTurnHome, SingleTurnHomeMode, WorkMode, ZeroPointAction,
};

/// Every parameter the CAN protocol can write (and mostly read back with `00H`).
///
/// [`MotorParams::default`] returns the factory defaults of the SERVO57D from the
/// manual (V1.0.9, Part 3 and Part 5). Note that the factory work mode is `CR_vFOC`
/// (pulse interface), in which bus motion commands are rejected; [`SimMotor::new`]
/// therefore starts in `SR_vFOC`.
///
/// [`SimMotor::new`]: crate::SimMotor::new
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MotorParams {
    /// Slave CAN ID (`8BH`), 1..=0x7FF. Default 1.
    pub can_id: u16,
    /// Group CAN ID (`8DH`); `None` until set.
    pub group_id: Option<u16>,
    /// CAN bit rate (`8AH`). Stored only – the virtual bus is bitrate-agnostic.
    pub bitrate: CanBitrate,
    /// Working mode (`82H`). Default `CR_vFOC`.
    pub work_mode: WorkMode,
    /// Working current in mA (`83H`). Default 3200 mA (57D).
    pub current_ma: u16,
    /// Holding current (`9BH`). Default 50 %.
    pub hold_current: HoldCurrent,
    /// Microstep (`84H`). Default 16.
    pub microstep: Microstep,
    /// EN pin active level (`85H`). Default active low.
    pub en_level: EnLevel,
    /// Pulse-interface direction (`86H`). Default CW.
    pub direction: Direction,
    /// Automatic screen off (`87H`). Default off.
    pub auto_screen_off: bool,
    /// Overcurrent (locked-rotor) stall protection (`88H`). Default off.
    pub stall_protection: bool,
    /// Microstep interpolation (`89H`). Default on.
    pub interpolation: bool,
    /// Respond to motion commands at all (`8CH`). Default on.
    pub respond: bool,
    /// Actively send motion completion messages (`8CH`). Default on.
    pub active: bool,
    /// Key lock (`8FH`). Default off.
    pub key_lock: bool,
    /// Homing parameters (`90H`).
    pub home: HomeParams,
    /// Homing origin offset (`94H`).
    pub home_offset: u32,
    /// Mechanical-limit homing current in mA (`94H`). Default 800 mA.
    pub home_current_ma: u16,
    /// Position-reached threshold check enabled (`95H`). Default on.
    pub position_threshold_enabled: bool,
    /// Position-reached threshold (`95H`). Default 200.
    pub position_threshold: u16,
    /// vFOC PID: `[Kp, Ki, Kd, Kv]` (`96H`).
    pub pid_vfoc: [u16; 4],
    /// CLOSE PID: `[Kp, Ki, Kd, Kv]` (`97H`).
    pub pid_close: [u16; 4],
    /// Heartbeat protection time in ms, 0 = off (`98H`).
    pub heartbeat_ms: u32,
    /// OUT_2 pulse divider start level (`99H`).
    pub pulse_divider_high_start: bool,
    /// OUT_2 pulse divider period (`99H`), 0 = off.
    pub pulse_divider_period: u32,
    /// Single-turn homing parameters (`9AH`).
    pub single_turn_home: SingleTurnHome,
    /// Position-error protection enabled (`9DH`). Default off.
    pub position_error_protection: bool,
    /// Position-error statistics time, ~15 ms units (`9DH`).
    pub position_error_time: u16,
    /// Position-error threshold, 28000 = 360° (`9DH`).
    pub position_error_limit: u16,
    /// Limit port remapping (`9EH`). Default off.
    pub limit_remap: bool,
    /// Checksum method (`4CH`). Default 8-bit checksum.
    pub checksum_mode: ChecksumMode,
    /// Multi-motor synchronisation flag (`4AH`). Default off.
    pub sync_mode: bool,
    /// Power-on auto run of speed mode (`FFH`). Default off.
    pub power_on_autorun: bool,
    /// User ID (`42H`).
    pub user_id: u32,
}

impl Default for MotorParams {
    fn default() -> Self {
        MotorParams {
            can_id: 1,
            group_id: None,
            bitrate: CanBitrate::K500,
            work_mode: WorkMode::CrVfoc,
            current_ma: 3200,
            hold_current: HoldCurrent::from_percent(50).expect("50 % is a valid holding current"),
            microstep: Microstep::DEFAULT,
            en_level: EnLevel::ActiveLow,
            direction: Direction::Cw,
            auto_screen_off: false,
            stall_protection: false,
            interpolation: true,
            respond: true,
            active: true,
            key_lock: false,
            home: HomeParams {
                trigger_high: false,
                dir: Direction::Cw,
                speed: 100,
                end_limit: false,
                mode: HomeMode::Switch,
            },
            home_offset: 0,
            home_current_ma: 800,
            position_threshold_enabled: true,
            position_threshold: 200,
            pid_vfoc: [0xDC, 0x64, 0x10E, 0x140],
            pid_close: [0xC8, 0x50, 0xFA, 0x12C],
            heartbeat_ms: 0,
            pulse_divider_high_start: false,
            pulse_divider_period: 0,
            single_turn_home: SingleTurnHome {
                mode: SingleTurnHomeMode::Disabled,
                zero: ZeroPointAction::Keep,
                speed: 2,
                dir: Direction::Cw,
            },
            position_error_protection: false,
            position_error_time: 0,
            position_error_limit: 28000,
            limit_remap: false,
            checksum_mode: ChecksumMode::Checksum8,
            sync_mode: false,
            power_on_autorun: false,
            user_id: 0,
        }
    }
}
