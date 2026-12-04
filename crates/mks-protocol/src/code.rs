//! Command codes (`data[0]`) of the MKS SERVO42D/57D CAN protocol.
//!
//! Section numbers refer to the *MKS SERVO42D/57D CAN User Manual V1.0.9*.

/// `00H` – read a configuration parameter (5.1.10).
pub const READ_PARAM: u8 = 0x00;
/// `01H` – periodically report a read-only parameter (5.1.9).
pub const AUTO_REPORT: u8 = 0x01;
/// `30H` – read encoder value as carry + value (5.1.1).
pub const READ_ENCODER_CARRY: u8 = 0x30;
/// `31H` – read accumulated multi-turn encoder value, int48 (5.1.2).
pub const READ_ENCODER_ADDITION: u8 = 0x31;
/// `32H` – read real-time speed in rpm (5.1.3).
pub const READ_SPEED: u8 = 0x32;
/// `33H` – read number of received pulses (5.1.4).
pub const READ_PULSES: u8 = 0x33;
/// `34H` – read IO port status (6.1).
pub const READ_IO: u8 = 0x34;
/// `35H` – read raw accumulated multi-turn encoder value, int48 (5.1.5).
pub const READ_ENCODER_RAW: u8 = 0x35;
/// `36H` – write IO outputs (6.3).
pub const WRITE_IO: u8 = 0x36;
/// `38H` – read bus voltage and phase current (5.1.13).
pub const READ_VOLTAGE_CURRENT: u8 = 0x38;
/// `39H` – read position angle error (5.1.6).
pub const READ_ANGLE_ERROR: u8 = 0x39;
/// `3AH` – read enable state (5.1.7).
pub const READ_ENABLE: u8 = 0x3A;
/// `3BH` – read homing status (5.1.8).
pub const READ_HOME_STATUS: u8 = 0x3B;
/// `3DH` – release stall protection (5.4.4).
pub const RELEASE_STALL: u8 = 0x3D;
/// `3EH` – read stall state (5.4.3).
pub const READ_STALL: u8 = 0x3E;
/// `3FH` – restore factory defaults (5.5.1).
pub const RESTORE_DEFAULTS: u8 = 0x3F;
/// `40H` – read version information (5.1.11).
pub const READ_VERSION: u8 = 0x40;
/// `41H` – reset and restart the driver (5.5.2).
pub const RESTART: u8 = 0x41;
/// `42H` – read / write user ID (5.1.12).
pub const USER_ID: u8 = 0x42;
/// `4AH` – enable / disable multi-motor synchronisation (12.3.1).
pub const SET_SYNC_MODE: u8 = 0x4A;
/// `4BH` – synchronous execute (12.3.2), no response.
pub const SYNC_EXECUTE: u8 = 0x4B;
/// `4CH` – set checksum method (5.2.13).
pub const SET_CHECKSUM_MODE: u8 = 0x4C;
/// `80H` – calibrate encoder (5.2.1).
pub const CALIBRATE: u8 = 0x80;
/// `82H` – set working mode (5.2.2).
pub const SET_WORK_MODE: u8 = 0x82;
/// `83H` – set working current (5.2.3).
pub const SET_CURRENT: u8 = 0x83;
/// `84H` – set microstep (5.2.5).
pub const SET_MICROSTEP: u8 = 0x84;
/// `85H` – set EN pin active level (5.2.6).
pub const SET_EN_LEVEL: u8 = 0x85;
/// `86H` – set pulse-interface direction (5.2.7).
pub const SET_DIRECTION: u8 = 0x86;
/// `87H` – set automatic screen off (5.2.8).
pub const SET_AUTO_SCREEN_OFF: u8 = 0x87;
/// `88H` – set (overcurrent) stall protection (5.4.1).
pub const SET_STALL_PROTECTION: u8 = 0x88;
/// `89H` – set microstep interpolation (5.2.9).
pub const SET_INTERPOLATION: u8 = 0x89;
/// `8AH` – set CAN bit rate (5.2.10).
pub const SET_CAN_BITRATE: u8 = 0x8A;
/// `8BH` – set slave CAN ID (5.2.11).
pub const SET_CAN_ID: u8 = 0x8B;
/// `8CH` – set slave response method (5.2.12).
pub const SET_SLAVE_RESPOND: u8 = 0x8C;
/// `8DH` – set group CAN ID (5.2.15).
pub const SET_GROUP_ID: u8 = 0x8D;
/// `8FH` – set key lock (5.2.14).
pub const SET_KEY_LOCK: u8 = 0x8F;
/// `90H` – set homing parameters (7.3.2).
pub const SET_HOME_PARAMS: u8 = 0x90;
/// `91H` – go home (7.3.6).
pub const GO_HOME: u8 = 0x91;
/// `92H` – set current position as zero (7.3.5).
pub const SET_ZERO: u8 = 0x92;
/// `94H` – set homing offset and mechanical-limit homing current (7.3.3).
pub const SET_HOME_OFFSET_CURRENT: u8 = 0x94;
/// `95H` – set position-reached threshold (5.2.17).
pub const SET_POSITION_THRESHOLD: u8 = 0x95;
/// `96H` – set vFOC PID parameters (5.3.1, 5.3.2).
pub const SET_PID_VFOC: u8 = 0x96;
/// `97H` – set CLOSE PID parameters (5.3.3, 5.3.4).
pub const SET_PID_CLOSE: u8 = 0x97;
/// `98H` – set heartbeat protection time (5.2.16).
pub const SET_HEARTBEAT: u8 = 0x98;
/// `99H` – set OUT_2 pulse divider output, 57D only (6.4).
pub const SET_PULSE_DIVIDER: u8 = 0x99;
/// `9AH` – set single-turn homing parameters (7.3.4).
pub const SET_SINGLE_TURN_HOME: u8 = 0x9A;
/// `9BH` – set holding current percentage (5.2.4).
pub const SET_HOLD_CURRENT: u8 = 0x9B;
/// `9DH` – set position-error protection (5.4.2).
pub const SET_POSITION_ERROR_PROTECTION: u8 = 0x9D;
/// `9EH` – set limit port remapping (7.3.1).
pub const SET_LIMIT_REMAP: u8 = 0x9E;
/// `9FH` – set IN_1 port mode, 28D/35D/42D only (6.2).
pub const SET_IN1_MODE: u8 = 0x9F;
/// `F1H` – read motor running status (9.2.1).
pub const READ_MOTOR_STATUS: u8 = 0xF1;
/// `F3H` – enable / disable motor (9.2.2).
pub const ENABLE: u8 = 0xF3;
/// `F4H` – relative move by coordinate (encoder) value (11.3).
pub const MOVE_RELATIVE_AXIS: u8 = 0xF4;
/// `F5H` – absolute move by coordinate (encoder) value (11.4).
pub const MOVE_ABSOLUTE_AXIS: u8 = 0xF5;
/// `F6H` – speed mode (10.1, 10.2).
pub const SPEED_MODE: u8 = 0xF6;
/// `F7H` – emergency stop (9.2.3).
pub const EMERGENCY_STOP: u8 = 0xF7;
/// `FDH` – relative move by pulses (11.1).
pub const MOVE_RELATIVE_PULSES: u8 = 0xFD;
/// `FEH` – absolute move by pulses (11.2).
pub const MOVE_ABSOLUTE_PULSES: u8 = 0xFE;
/// `FFH` – power-on auto-run of speed mode (10.3).
pub const SET_POWER_ON_AUTORUN: u8 = 0xFF;

/// Short human-readable name of a command code, or `None` if the code is unknown.
pub fn name(code: u8) -> Option<&'static str> {
    Some(match code {
        READ_PARAM => "read parameter",
        AUTO_REPORT => "auto report",
        READ_ENCODER_CARRY => "read encoder (carry)",
        READ_ENCODER_ADDITION => "read encoder (addition)",
        READ_SPEED => "read speed",
        READ_PULSES => "read pulses",
        READ_IO => "read IO",
        READ_ENCODER_RAW => "read raw encoder",
        WRITE_IO => "write IO",
        READ_VOLTAGE_CURRENT => "read voltage/current",
        READ_ANGLE_ERROR => "read angle error",
        READ_ENABLE => "read enable",
        READ_HOME_STATUS => "read home status",
        RELEASE_STALL => "release stall",
        READ_STALL => "read stall",
        RESTORE_DEFAULTS => "restore defaults",
        READ_VERSION => "read version",
        RESTART => "restart",
        USER_ID => "user ID",
        SET_SYNC_MODE => "set sync mode",
        SYNC_EXECUTE => "sync execute",
        SET_CHECKSUM_MODE => "set checksum mode",
        CALIBRATE => "calibrate",
        SET_WORK_MODE => "set work mode",
        SET_CURRENT => "set current",
        SET_MICROSTEP => "set microstep",
        SET_EN_LEVEL => "set EN level",
        SET_DIRECTION => "set direction",
        SET_AUTO_SCREEN_OFF => "set auto screen off",
        SET_STALL_PROTECTION => "set stall protection",
        SET_INTERPOLATION => "set interpolation",
        SET_CAN_BITRATE => "set CAN bitrate",
        SET_CAN_ID => "set CAN ID",
        SET_SLAVE_RESPOND => "set slave respond",
        SET_GROUP_ID => "set group ID",
        SET_KEY_LOCK => "set key lock",
        SET_HOME_PARAMS => "set home params",
        GO_HOME => "go home",
        SET_ZERO => "set zero",
        SET_HOME_OFFSET_CURRENT => "set home offset/current",
        SET_POSITION_THRESHOLD => "set position threshold",
        SET_PID_VFOC => "set PID (vFOC)",
        SET_PID_CLOSE => "set PID (CLOSE)",
        SET_HEARTBEAT => "set heartbeat",
        SET_PULSE_DIVIDER => "set pulse divider",
        SET_SINGLE_TURN_HOME => "set single-turn home",
        SET_HOLD_CURRENT => "set hold current",
        SET_POSITION_ERROR_PROTECTION => "set position error protection",
        SET_LIMIT_REMAP => "set limit remap",
        SET_IN1_MODE => "set IN1 mode",
        READ_MOTOR_STATUS => "read motor status",
        ENABLE => "enable",
        MOVE_RELATIVE_AXIS => "move relative (axis)",
        MOVE_ABSOLUTE_AXIS => "move absolute (axis)",
        SPEED_MODE => "speed mode",
        EMERGENCY_STOP => "emergency stop",
        MOVE_RELATIVE_PULSES => "move relative (pulses)",
        MOVE_ABSOLUTE_PULSES => "move absolute (pulses)",
        SET_POWER_ON_AUTORUN => "set power-on autorun",
        _ => return None,
    })
}
