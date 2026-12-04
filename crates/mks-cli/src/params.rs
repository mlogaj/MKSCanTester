//! Names accepted by `mks-cli read <param>`.

use mks_protocol::{Command, code};

/// How a readable value is obtained.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ReadKind {
    /// A dedicated read command (`30H`…`42H`, `F1H`).
    Direct(Command),
    /// Read back a configuration parameter with `00H` (code of its set command + sub byte).
    Param {
        /// Set-command code.
        code: u8,
        /// Optional sub-command byte (PID pairs).
        sub: Option<u8>,
    },
}

/// One entry of the `read` table.
#[derive(Debug, Clone, Copy)]
pub struct ReadDef {
    /// Name used on the command line.
    pub name: &'static str,
    /// How to read it.
    pub kind: ReadKind,
    /// Short description.
    pub help: &'static str,
}

const fn direct(name: &'static str, cmd: Command, help: &'static str) -> ReadDef {
    ReadDef {
        name,
        kind: ReadKind::Direct(cmd),
        help,
    }
}

const fn param(name: &'static str, code: u8, sub: Option<u8>, help: &'static str) -> ReadDef {
    ReadDef {
        name,
        kind: ReadKind::Param { code, sub },
        help,
    }
}

/// All readable values.
pub const READ_DEFS: &[ReadDef] = &[
    direct(
        "encoder",
        Command::ReadEncoderAddition,
        "31H multi-turn encoder (0x4000/rev)",
    ),
    direct(
        "encoder-carry",
        Command::ReadEncoderCarry,
        "30H encoder carry + value",
    ),
    direct(
        "encoder-raw",
        Command::ReadEncoderRaw,
        "35H raw multi-turn encoder",
    ),
    direct("speed", Command::ReadSpeed, "32H speed in rpm"),
    direct("pulses", Command::ReadPulses, "33H received pulses"),
    direct("io", Command::ReadIo, "34H IO port status"),
    direct(
        "voltage",
        Command::ReadVoltageCurrent,
        "38H bus voltage and current",
    ),
    direct(
        "angle-error",
        Command::ReadAngleError,
        "39H position angle error",
    ),
    direct("enable", Command::ReadEnable, "3AH enable state"),
    direct("home-status", Command::ReadHomeStatus, "3BH homing status"),
    direct("stall", Command::ReadStall, "3EH stall state"),
    direct(
        "version",
        Command::ReadVersion,
        "40H hardware/firmware version",
    ),
    direct("user-id", Command::ReadUserId, "42H user ID"),
    direct(
        "motor-status",
        Command::ReadMotorStatus,
        "F1H motor running status",
    ),
    param("sync-mode", code::SET_SYNC_MODE, None, "4AH sync mode"),
    param(
        "checksum-mode",
        code::SET_CHECKSUM_MODE,
        None,
        "4CH checksum method",
    ),
    param("work-mode", code::SET_WORK_MODE, None, "82H working mode"),
    param("current", code::SET_CURRENT, None, "83H working current"),
    param("microstep", code::SET_MICROSTEP, None, "84H microstep"),
    param(
        "en-level",
        code::SET_EN_LEVEL,
        None,
        "85H EN pin active level",
    ),
    param(
        "direction",
        code::SET_DIRECTION,
        None,
        "86H pulse-interface direction",
    ),
    param(
        "auto-screen-off",
        code::SET_AUTO_SCREEN_OFF,
        None,
        "87H automatic screen off",
    ),
    param(
        "stall-protection",
        code::SET_STALL_PROTECTION,
        None,
        "88H stall protection",
    ),
    param(
        "interpolation",
        code::SET_INTERPOLATION,
        None,
        "89H microstep interpolation",
    ),
    param("bitrate", code::SET_CAN_BITRATE, None, "8AH CAN bitrate"),
    param("can-id", code::SET_CAN_ID, None, "8BH CAN ID"),
    param(
        "respond",
        code::SET_SLAVE_RESPOND,
        None,
        "8CH response method",
    ),
    param("group-id", code::SET_GROUP_ID, None, "8DH group ID"),
    param("key-lock", code::SET_KEY_LOCK, None, "8FH key lock"),
    param("home", code::SET_HOME_PARAMS, None, "90H homing parameters"),
    param(
        "home-offset",
        code::SET_HOME_OFFSET_CURRENT,
        None,
        "94H home offset and current",
    ),
    param(
        "position-threshold",
        code::SET_POSITION_THRESHOLD,
        None,
        "95H position-reached threshold",
    ),
    param(
        "pid-vfoc-kpki",
        code::SET_PID_VFOC,
        Some(0),
        "96H vFOC Kp/Ki",
    ),
    param(
        "pid-vfoc-kdkv",
        code::SET_PID_VFOC,
        Some(1),
        "96H vFOC Kd/Kv",
    ),
    param(
        "pid-close-kpki",
        code::SET_PID_CLOSE,
        Some(0),
        "97H CLOSE Kp/Ki",
    ),
    param(
        "pid-close-kdkv",
        code::SET_PID_CLOSE,
        Some(1),
        "97H CLOSE Kd/Kv",
    ),
    param("heartbeat", code::SET_HEARTBEAT, None, "98H heartbeat time"),
    param(
        "pulse-divider",
        code::SET_PULSE_DIVIDER,
        None,
        "99H OUT_2 pulse divider",
    ),
    param(
        "single-turn-home",
        code::SET_SINGLE_TURN_HOME,
        None,
        "9AH single-turn homing",
    ),
    param(
        "hold-current",
        code::SET_HOLD_CURRENT,
        None,
        "9BH holding current",
    ),
    param(
        "position-error-protection",
        code::SET_POSITION_ERROR_PROTECTION,
        None,
        "9DH position error protection",
    ),
    param(
        "limit-remap",
        code::SET_LIMIT_REMAP,
        None,
        "9EH limit remap",
    ),
    param(
        "power-on-autorun",
        code::SET_POWER_ON_AUTORUN,
        None,
        "FFH power-on auto-run",
    ),
];

/// Resolves a name from [`READ_DEFS`] (case-insensitive, `_` = `-`) or a hex code
/// (`0x82`, optionally with a sub byte `0x96:1`) for `00H`.
pub fn lookup(name: &str) -> Option<ReadKind> {
    let norm = name.trim().to_ascii_lowercase().replace('_', "-");
    if let Some(def) = READ_DEFS.iter().find(|d| d.name == norm) {
        return Some(def.kind);
    }
    let hex = norm.strip_prefix("0x")?;
    let (c, sub) = match hex.split_once(':') {
        Some((c, s)) => (c, Some(s)),
        None => (hex, None),
    };
    let code = u8::from_str_radix(c, 16).ok()?;
    let sub = match sub {
        Some(s) => Some(u8::from_str_radix(s.trim_start_matches("0x"), 16).ok()?),
        None => None,
    };
    Some(ReadKind::Param { code, sub })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn names_are_unique_and_resolvable() {
        for (i, d) in READ_DEFS.iter().enumerate() {
            assert!(
                READ_DEFS[..i].iter().all(|o| o.name != d.name),
                "{}",
                d.name
            );
            assert_eq!(lookup(d.name), Some(d.kind));
        }
    }

    #[test]
    fn hex_codes() {
        assert_eq!(
            lookup("0x82"),
            Some(ReadKind::Param {
                code: 0x82,
                sub: None
            })
        );
        assert_eq!(
            lookup("0x96:1"),
            Some(ReadKind::Param {
                code: 0x96,
                sub: Some(1)
            })
        );
        assert_eq!(lookup("WORK_MODE"), lookup("work-mode"));
        assert_eq!(lookup("nonsense"), None);
    }
}
