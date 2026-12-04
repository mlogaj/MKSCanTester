//! Descriptor table of the driver parameters shown in the Configuration tab.
//!
//! Every parameter corresponds to exactly one set command of the *MKS SERVO42D/57D CAN
//! User Manual V1.0.9* and is read back with `00H` ([`Command::ReadParam`]). Its value is
//! a short list of numeric fields ([`Values`]), described by [`FieldDesc`]:
//!
//! * [`FieldKind::Choice`] – an enumeration (combo box); the number is the wire byte
//!   (or the percentage for the holding current),
//! * [`FieldKind::Number`] – an integer in a range (drag value),
//! * [`FieldKind::Toggle`] – a flag (`0`/`1`, check box).
//!
//! [`ParamId::to_command`] / [`ParamId::from_command`] convert between field values and
//! the set command, so a value read with `00H` can be written back unchanged.

use mks_protocol::{
    CanBitrate, Command, Direction, EnLevel, HoldCurrent, MAX_CURRENT_MA, Microstep, WorkMode, code,
};

/// Field values of one parameter (see the module documentation).
pub type Values = Vec<u32>;

/// Section of the Configuration tab a parameter is shown in.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Group {
    /// Work mode, currents, microstep, direction.
    Motor,
    /// EN pin, keys and display.
    Interface,
    /// Stall, position error and heartbeat protection.
    Protection,
    /// CAN ID, bitrate, response method, group ID.
    CanBus,
}

impl Group {
    /// All groups in display order.
    pub const ALL: [Group; 4] = [
        Group::Motor,
        Group::Interface,
        Group::Protection,
        Group::CanBus,
    ];

    /// Section title.
    pub fn title(self) -> &'static str {
        match self {
            Group::Motor => "Motor",
            Group::Interface => "Inputs, keys and display",
            Group::Protection => "Protection",
            Group::CanBus => "CAN bus",
        }
    }
}

/// How risky writing a parameter is.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Danger {
    /// Harmless.
    Normal,
    /// Changes how the motor behaves or answers; some values need a confirmation
    /// (see [`confirmation`]).
    Caution,
    /// Communication with the motor is lost unless the application follows the change
    /// (CAN ID, CAN bitrate). Always confirmed; skipped when applying a profile unless
    /// explicitly included.
    Critical,
}

/// Editor of one field.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FieldKind {
    /// One of a fixed set of `(value, label)` pairs.
    Choice(&'static [(u32, &'static str)]),
    /// An integer in `min..=max`.
    Number {
        /// Smallest value.
        min: u32,
        /// Largest value.
        max: u32,
        /// Unit shown after the value (may be empty).
        unit: &'static str,
        /// Common values offered in a menu next to the editor (may be empty).
        presets: &'static [u32],
    },
    /// A flag: `0` = off, `1` = on.
    Toggle,
}

impl FieldKind {
    /// `true` if `value` is valid for this field.
    pub fn accepts(&self, value: u32) -> bool {
        match *self {
            FieldKind::Choice(options) => options.iter().any(|(v, _)| *v == value),
            FieldKind::Number { min, max, .. } => (min..=max).contains(&value),
            FieldKind::Toggle => value <= 1,
        }
    }

    /// Human readable text of `value`.
    pub fn format(&self, value: u32) -> String {
        match *self {
            FieldKind::Choice(options) => options
                .iter()
                .find(|(v, _)| *v == value)
                .map_or_else(|| format!("? ({value})"), |(_, l)| (*l).to_owned()),
            // Explanations such as "(28000 = 360 deg)" are only shown in the editor.
            FieldKind::Number { unit, .. } if unit.is_empty() || unit.starts_with('(') => {
                value.to_string()
            }
            FieldKind::Number { unit, .. } => format!("{value} {unit}"),
            FieldKind::Toggle => if value != 0 { "on" } else { "off" }.to_owned(),
        }
    }
}

/// One field of a parameter.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FieldDesc {
    /// Key in profile files.
    pub key: &'static str,
    /// Label in the editor (empty for single-field parameters).
    pub label: &'static str,
    /// Editor and valid values.
    pub kind: FieldKind,
}

/// Description of one parameter.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ParamDesc {
    /// The parameter.
    pub id: ParamId,
    /// Key in profile files; same name as `mks-cli read <name>`.
    pub key: &'static str,
    /// Display name.
    pub name: &'static str,
    /// Section of the tab.
    pub group: Group,
    /// Code of the set command (also the argument of `00H`).
    pub code: u8,
    /// Fields of the value.
    pub fields: &'static [FieldDesc],
    /// Factory default (manual, SERVO57D).
    pub defaults: &'static [u32],
    /// Tooltip text (from the manual).
    pub help: &'static str,
    /// Risk of writing it.
    pub danger: Danger,
    /// Must not be written while the motor is running.
    pub stopped_only: bool,
}

impl ParamDesc {
    /// Checks the number of fields and every field's range.
    pub fn validate(&self, values: &[u32]) -> Result<(), String> {
        if values.len() != self.fields.len() {
            return Err(format!(
                "{}: expected {} value(s), got {}",
                self.name,
                self.fields.len(),
                values.len()
            ));
        }
        for (field, &value) in self.fields.iter().zip(values) {
            if !field.kind.accepts(value) {
                let name = if field.label.is_empty() {
                    self.name
                } else {
                    field.label
                };
                return Err(format!("{name}: invalid value {value}"));
            }
        }
        Ok(())
    }

    /// Human readable text of `values`, e.g. `SR_vFOC` or `respond on, active off`.
    pub fn format(&self, values: &[u32]) -> String {
        let parts: Vec<String> = self
            .fields
            .iter()
            .zip(values)
            .map(|(f, &v)| {
                let text = f.kind.format(v);
                if f.label.is_empty() || self.fields.len() == 1 {
                    text
                } else {
                    format!("{} {text}", f.label.to_lowercase())
                }
            })
            .collect();
        parts.join(", ")
    }
}

/// Identifies a parameter of the Configuration tab.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum ParamId {
    /// `82H` working mode.
    WorkMode,
    /// `83H` working current.
    Current,
    /// `9BH` holding current.
    HoldCurrent,
    /// `84H` microstep.
    Microstep,
    /// `89H` microstep interpolation.
    Interpolation,
    /// `86H` pulse-interface direction.
    Direction,
    /// `85H` EN pin active level.
    EnLevel,
    /// `8FH` key lock.
    KeyLock,
    /// `87H` automatic screen off.
    AutoScreenOff,
    /// `88H` (overcurrent) stall protection.
    StallProtection,
    /// `9DH` position-error protection.
    PositionErrorProtection,
    /// `95H` position-reached threshold.
    PositionThreshold,
    /// `98H` heartbeat protection.
    Heartbeat,
    /// `8CH` response method.
    SlaveRespond,
    /// `8DH` group ID.
    GroupId,
    /// `8BH` CAN ID.
    CanId,
    /// `8AH` CAN bitrate.
    CanBitrate,
}

impl ParamId {
    /// All parameters in display order (also the order of [`PARAMS`]).
    pub const ALL: [ParamId; 17] = [
        ParamId::WorkMode,
        ParamId::Current,
        ParamId::HoldCurrent,
        ParamId::Microstep,
        ParamId::Interpolation,
        ParamId::Direction,
        ParamId::EnLevel,
        ParamId::KeyLock,
        ParamId::AutoScreenOff,
        ParamId::StallProtection,
        ParamId::PositionErrorProtection,
        ParamId::PositionThreshold,
        ParamId::Heartbeat,
        ParamId::SlaveRespond,
        ParamId::GroupId,
        ParamId::CanId,
        ParamId::CanBitrate,
    ];

    /// Index into [`ParamId::ALL`] / [`PARAMS`].
    pub fn index(self) -> usize {
        self as usize
    }

    /// The descriptor.
    pub fn desc(self) -> &'static ParamDesc {
        &PARAMS[self.index()]
    }

    /// Looks a parameter up by its profile key.
    pub fn from_key(key: &str) -> Option<ParamId> {
        PARAMS.iter().find(|d| d.key == key).map(|d| d.id)
    }

    /// The `00H` command reading the parameter.
    pub fn read_command(self) -> Command {
        Command::ReadParam {
            code: self.desc().code,
            sub: None,
        }
    }

    /// Builds the set command for `values` (validated against the descriptor).
    pub fn to_command(self, values: &[u32]) -> Result<Command, String> {
        let desc = self.desc();
        desc.validate(values)?;
        let v = |i: usize| values[i];
        let flag = |i: usize| values[i] != 0;
        let narrow = |i: usize| u16::try_from(values[i]).map_err(|_| "value too large".to_owned());
        let byte = |i: usize| u8::try_from(values[i]).map_err(|_| "value too large".to_owned());
        let invalid = || format!("{}: invalid value", desc.name);
        let cmd = match self {
            ParamId::WorkMode => {
                Command::SetWorkMode(WorkMode::from_byte(byte(0)?).ok_or_else(invalid)?)
            }
            ParamId::Current => Command::SetCurrent {
                milliamps: narrow(0)?,
                save: true,
            },
            ParamId::HoldCurrent => Command::SetHoldCurrent(
                HoldCurrent::from_percent(byte(0)?).map_err(|e| e.to_string())?,
            ),
            ParamId::Microstep => {
                Command::SetMicrostep(Microstep::new(narrow(0)?).map_err(|e| e.to_string())?)
            }
            ParamId::Interpolation => Command::SetInterpolation(flag(0)),
            ParamId::Direction => Command::SetDirection(if v(0) == 0 {
                Direction::Cw
            } else {
                Direction::Ccw
            }),
            ParamId::EnLevel => {
                Command::SetEnLevel(EnLevel::from_byte(byte(0)?).ok_or_else(invalid)?)
            }
            ParamId::KeyLock => Command::SetKeyLock(flag(0)),
            ParamId::AutoScreenOff => Command::SetAutoScreenOff(flag(0)),
            ParamId::StallProtection => Command::SetStallProtection(flag(0)),
            ParamId::PositionErrorProtection => Command::SetPositionErrorProtection {
                enabled: flag(0),
                time: narrow(1)?,
                errors: narrow(2)?,
            },
            ParamId::PositionThreshold => Command::SetPositionThreshold {
                enabled: flag(0),
                threshold: narrow(1)?,
            },
            ParamId::Heartbeat => Command::SetHeartbeat { timeout_ms: v(0) },
            ParamId::SlaveRespond => Command::SetSlaveRespond {
                respond: flag(0),
                active: flag(1),
            },
            ParamId::GroupId => Command::SetGroupId(narrow(0)?),
            ParamId::CanId => Command::SetCanId(narrow(0)?),
            ParamId::CanBitrate => {
                Command::SetCanBitrate(CanBitrate::from_byte(byte(0)?).ok_or_else(invalid)?)
            }
        };
        cmd.validate().map_err(|e| e.to_string())?;
        Ok(cmd)
    }

    /// Extracts the field values from a set command (e.g. the answer to `00H`).
    /// Returns `None` if `command` does not belong to this parameter.
    pub fn from_command(self, command: &Command) -> Option<Values> {
        let b = |on: bool| u32::from(on);
        let values = match (self, *command) {
            (ParamId::WorkMode, Command::SetWorkMode(m)) => vec![u32::from(m.as_byte())],
            (ParamId::Current, Command::SetCurrent { milliamps, .. }) => {
                vec![u32::from(milliamps)]
            }
            (ParamId::HoldCurrent, Command::SetHoldCurrent(h)) => vec![u32::from(h.percent())],
            (ParamId::Microstep, Command::SetMicrostep(m)) => vec![u32::from(m.get())],
            (ParamId::Interpolation, Command::SetInterpolation(on))
            | (ParamId::KeyLock, Command::SetKeyLock(on))
            | (ParamId::AutoScreenOff, Command::SetAutoScreenOff(on))
            | (ParamId::StallProtection, Command::SetStallProtection(on)) => vec![b(on)],
            (ParamId::Direction, Command::SetDirection(d)) => {
                vec![u32::from(d == Direction::Ccw)]
            }
            (ParamId::EnLevel, Command::SetEnLevel(l)) => vec![u32::from(l.as_byte())],
            (
                ParamId::PositionErrorProtection,
                Command::SetPositionErrorProtection {
                    enabled,
                    time,
                    errors,
                },
            ) => vec![b(enabled), u32::from(time), u32::from(errors)],
            (ParamId::PositionThreshold, Command::SetPositionThreshold { enabled, threshold }) => {
                vec![b(enabled), u32::from(threshold)]
            }
            (ParamId::Heartbeat, Command::SetHeartbeat { timeout_ms }) => vec![timeout_ms],
            (ParamId::SlaveRespond, Command::SetSlaveRespond { respond, active }) => {
                vec![b(respond), b(active)]
            }
            (ParamId::GroupId, Command::SetGroupId(id))
            | (ParamId::CanId, Command::SetCanId(id)) => {
                vec![u32::from(id)]
            }
            (ParamId::CanBitrate, Command::SetCanBitrate(r)) => vec![u32::from(r.as_byte())],
            _ => return None,
        };
        Some(values)
    }
}

/// Context for [`confirmation`]: what is known about the motor.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct WriteContext {
    /// Selected motor CAN ID.
    pub motor_id: u16,
    /// The motor is enabled (last known state).
    pub enabled: bool,
}

/// Text of the confirmation dialog required before writing `values` to `id`, or `None`
/// if the write needs no confirmation.
pub fn confirmation(id: ParamId, values: &[u32], ctx: WriteContext) -> Option<String> {
    let first = values.first().copied().unwrap_or_default();
    match id {
        ParamId::CanId => Some(format!(
            "The motor stops answering at CAN ID {old} and only answers at {first} \
             (0x{first:03X}) from now on. The setting is saved in the driver.\n\n\
             The application switches the selected motor ID to {first} after the motor \
             acknowledged the change. Other controllers addressing ID {old} lose the motor.",
            old = ctx.motor_id
        )),
        ParamId::CanBitrate => {
            let label = FieldKind::Choice(BITRATES).format(first);
            Some(format!(
                "The motor switches to {label} immediately after acknowledging. Communication \
                 at the current bitrate is lost: you must disconnect and reconnect the adapter \
                 with {label}. All other nodes on the bus must use the same bitrate."
            ))
        }
        ParamId::WorkMode => {
            let mode = WorkMode::from_byte(u8::try_from(first).unwrap_or(u8::MAX));
            let mut text = String::new();
            if ctx.enabled {
                text.push_str(
                    "The motor is enabled. Changing the work mode of an enabled motor can make \
                     the shaft move or release its holding torque – make sure the axis is \
                     safe.\n\n",
                );
            }
            if mode.is_some_and(|m| !m.is_bus_mode()) {
                text.push_str(
                    "The new mode is a pulse-interface mode (CR_*): the motor ignores CAN \
                     motion commands (enable, speed, position) until an SR_* mode is set again.",
                );
            }
            (!text.is_empty()).then(|| text.trim_end().to_owned())
        }
        ParamId::SlaveRespond if first == 0 => Some(
            "With \"respond\" off the motor no longer answers commands: status polling, \
             reading parameters and acknowledgements stop working until it is switched on \
             again (which cannot be confirmed either)."
                .to_owned(),
        ),
        _ => None,
    }
}

/// Work modes (`82H`); labels as `WorkMode`'s `Display`.
pub const WORK_MODES: &[(u32, &str)] = &[
    (0, "CR_OPEN"),
    (1, "CR_CLOSE"),
    (2, "CR_vFOC"),
    (3, "SR_OPEN"),
    (4, "SR_CLOSE"),
    (5, "SR_vFOC"),
];

/// Holding current percentages (`9BH`).
pub const HOLD_CURRENTS: &[(u32, &str)] = &[
    (10, "10%"),
    (20, "20%"),
    (30, "30%"),
    (40, "40%"),
    (50, "50%"),
    (60, "60%"),
    (70, "70%"),
    (80, "80%"),
    (90, "90%"),
];

/// Pulse-interface directions (`86H`): `0` = CW, `1` = CCW.
pub const DIRECTIONS: &[(u32, &str)] = &[(0, "CW"), (1, "CCW")];

/// EN pin active levels (`85H`); labels as `EnLevel`'s `Display`.
pub const EN_LEVELS: &[(u32, &str)] =
    &[(0, "active low"), (1, "active high"), (2, "always (hold)")];

/// CAN bitrates (`8AH`); labels as `CanBitrate`'s `Display`.
pub const BITRATES: &[(u32, &str)] = &[(0, "125K"), (1, "250K"), (2, "500K"), (3, "1M")];

const fn single(key: &'static str, kind: FieldKind) -> [FieldDesc; 1] {
    [FieldDesc {
        key,
        label: "",
        kind,
    }]
}

const fn number(min: u32, max: u32, unit: &'static str) -> FieldKind {
    FieldKind::Number {
        min,
        max,
        unit,
        presets: &[],
    }
}

const MICROSTEP_PRESETS: &[u32] = &[1, 2, 4, 8, 16, 32, 64, 128, 256];
const MAX_CAN_ID: u32 = 0x7FF;

/// The descriptor table, in the order of [`ParamId::ALL`].
pub const PARAMS: [ParamDesc; 17] = [
    ParamDesc {
        id: ParamId::WorkMode,
        key: "work-mode",
        name: "Work mode",
        group: Group::Motor,
        code: code::SET_WORK_MODE,
        fields: &single("mode", FieldKind::Choice(WORK_MODES)),
        defaults: &[2],
        help: "82H – control interface and loop. CR_*: pulse interface (STEP/DIR), \
               SR_*: bus interface (CAN motion commands only work in SR_* modes). \
               OPEN: open loop, max 400 rpm; CLOSE: closed loop, max 1500 rpm; \
               vFOC: field oriented control, max 3000 rpm. Factory default CR_vFOC.",
        danger: Danger::Caution,
        stopped_only: true,
    },
    ParamDesc {
        id: ParamId::Current,
        key: "current",
        name: "Working current",
        group: Group::Motor,
        code: code::SET_CURRENT,
        fields: &single("milliamps", number(0, MAX_CURRENT_MA as u32, "mA")),
        defaults: &[3200],
        help: "83H – working current in mA. SERVO57D: 0..5200 mA (default 3200), \
               SERVO42D: 0..3000 mA (default 1600). In vFOC mode this is the maximum \
               current. Written with \"save\", i.e. kept after power-off.",
        danger: Danger::Normal,
        stopped_only: false,
    },
    ParamDesc {
        id: ParamId::HoldCurrent,
        key: "hold-current",
        name: "Holding current",
        group: Group::Motor,
        code: code::SET_HOLD_CURRENT,
        fields: &single("percent", FieldKind::Choice(HOLD_CURRENTS)),
        defaults: &[50],
        help: "9BH – current while the motor stands still, as a percentage of the \
               working current (10..90 %). Not used in vFOC mode. Default 50 %.",
        danger: Danger::Normal,
        stopped_only: false,
    },
    ParamDesc {
        id: ParamId::Microstep,
        key: "microstep",
        name: "Microstep",
        group: Group::Motor,
        code: code::SET_MICROSTEP,
        fields: &[FieldDesc {
            key: "microstep",
            label: "",
            kind: FieldKind::Number {
                min: 1,
                max: 256,
                unit: "",
                presets: MICROSTEP_PRESETS,
            },
        }],
        defaults: &[16],
        help: "84H – microsteps per full step (1..256), i.e. 200 × microstep pulses per \
               revolution. Scales the pulse interface and the pulse-based CAN moves \
               (FDH/FEH); the Position tab uses it to convert units. Default 16.",
        danger: Danger::Caution,
        stopped_only: true,
    },
    ParamDesc {
        id: ParamId::Interpolation,
        key: "interpolation",
        name: "Microstep interpolation",
        group: Group::Motor,
        code: code::SET_INTERPOLATION,
        fields: &single("enabled", FieldKind::Toggle),
        defaults: &[1],
        help: "89H – internally interpolate to 256 microsteps for smoother, quieter \
               motion at low microstep settings. Default on.",
        danger: Danger::Normal,
        stopped_only: false,
    },
    ParamDesc {
        id: ParamId::Direction,
        key: "direction",
        name: "Pulse direction",
        group: Group::Motor,
        code: code::SET_DIRECTION,
        fields: &single("direction", FieldKind::Choice(DIRECTIONS)),
        defaults: &[0],
        help: "86H – positive rotation direction of the pulse interface (DIR pin). \
               Only affects the pulse interface (CR_* modes), not CAN motion commands. \
               Default CW.",
        danger: Danger::Normal,
        stopped_only: true,
    },
    ParamDesc {
        id: ParamId::EnLevel,
        key: "en-level",
        name: "EN pin active level",
        group: Group::Interface,
        code: code::SET_EN_LEVEL,
        fields: &single("level", FieldKind::Choice(EN_LEVELS)),
        defaults: &[0],
        help: "85H – level of the EN pin that enables the motor in the pulse interface \
               modes: low (L), high (H) or always enabled (Hold). Default active low.",
        danger: Danger::Normal,
        stopped_only: false,
    },
    ParamDesc {
        id: ParamId::KeyLock,
        key: "key-lock",
        name: "Key lock",
        group: Group::Interface,
        code: code::SET_KEY_LOCK,
        fields: &single("locked", FieldKind::Toggle),
        defaults: &[0],
        help: "8FH – lock the keys on the driver so its menu cannot be changed locally. \
               Default unlocked.",
        danger: Danger::Normal,
        stopped_only: false,
    },
    ParamDesc {
        id: ParamId::AutoScreenOff,
        key: "auto-screen-off",
        name: "Auto screen off",
        group: Group::Interface,
        code: code::SET_AUTO_SCREEN_OFF,
        fields: &single("enabled", FieldKind::Toggle),
        defaults: &[0],
        help: "87H – switch the OLED display off automatically after about 15 s without \
               a key press. Default off.",
        danger: Danger::Normal,
        stopped_only: false,
    },
    ParamDesc {
        id: ParamId::StallProtection,
        key: "stall-protection",
        name: "Stall protection",
        group: Group::Protection,
        code: code::SET_STALL_PROTECTION,
        fields: &single("enabled", FieldKind::Toggle),
        defaults: &[0],
        help: "88H – locked-rotor (overcurrent) protection: when the shaft is blocked the \
               driver disables the motor and reports \"stalled\" until it is released \
               (3DH, STATUS panel). Default off.",
        danger: Danger::Normal,
        stopped_only: false,
    },
    ParamDesc {
        id: ParamId::PositionErrorProtection,
        key: "position-error-protection",
        name: "Position error protection",
        group: Group::Protection,
        code: code::SET_POSITION_ERROR_PROTECTION,
        fields: &[
            FieldDesc {
                key: "enabled",
                label: "Enabled",
                kind: FieldKind::Toggle,
            },
            FieldDesc {
                key: "time",
                label: "Time",
                kind: number(0, u16::MAX as u32, "x15 ms"),
            },
            FieldDesc {
                key: "errors",
                label: "Errors",
                kind: number(0, u16::MAX as u32, "(28000 = 360 deg)"),
            },
        ],
        defaults: &[0, 0, 28000],
        help: "9DH – triggers the stall protection when the position error stays above \
               \"errors\" (28000 = one revolution) for \"time\" units of about 15 ms. \
               Default off.",
        danger: Danger::Normal,
        stopped_only: false,
    },
    ParamDesc {
        id: ParamId::PositionThreshold,
        key: "position-threshold",
        name: "Position reached threshold",
        group: Group::Protection,
        code: code::SET_POSITION_THRESHOLD,
        fields: &[
            FieldDesc {
                key: "enabled",
                label: "Enabled",
                kind: FieldKind::Toggle,
            },
            FieldDesc {
                key: "threshold",
                label: "Threshold",
                kind: number(0, u16::MAX as u32, "(65535 = 360 deg)"),
            },
        ],
        defaults: &[1, 200],
        help: "95H – a position move only reports \"completed\" once the position error \
               is below the threshold. Default on, 200.",
        danger: Danger::Normal,
        stopped_only: false,
    },
    ParamDesc {
        id: ParamId::Heartbeat,
        key: "heartbeat",
        name: "Heartbeat timeout",
        group: Group::Protection,
        code: code::SET_HEARTBEAT,
        fields: &single("timeout_ms", number(0, 600_000, "ms")),
        defaults: &[0],
        help: "98H – the motor stops when it receives no CAN frame for this time \
               (0 = off). The status polling of this application keeps it alive while \
               connected. Default off.",
        danger: Danger::Normal,
        stopped_only: false,
    },
    ParamDesc {
        id: ParamId::SlaveRespond,
        key: "respond",
        name: "Response method",
        group: Group::CanBus,
        code: code::SET_SLAVE_RESPOND,
        fields: &[
            FieldDesc {
                key: "respond",
                label: "Respond",
                kind: FieldKind::Toggle,
            },
            FieldDesc {
                key: "active",
                label: "Active",
                kind: FieldKind::Toggle,
            },
        ],
        defaults: &[1, 1],
        help: "8CH – respond: the motor answers commands; active: it also sends the \
               \"completed\" message of motion commands. This application needs both. \
               Default on/on.",
        danger: Danger::Caution,
        stopped_only: true,
    },
    ParamDesc {
        id: ParamId::GroupId,
        key: "group-id",
        name: "Group ID",
        group: Group::CanBus,
        code: code::SET_GROUP_ID,
        fields: &single("id", number(1, MAX_CAN_ID, "")),
        defaults: &[1],
        help: "8DH – additional CAN ID the motor listens to (no answers are sent to \
               group commands). Not readable before it was set once.",
        danger: Danger::Normal,
        stopped_only: false,
    },
    ParamDesc {
        id: ParamId::CanId,
        key: "can-id",
        name: "CAN ID",
        group: Group::CanBus,
        code: code::SET_CAN_ID,
        fields: &single("id", number(1, MAX_CAN_ID, "")),
        defaults: &[1],
        help: "8BH – slave CAN ID, 1..0x7FF. The motor answers at the new ID right after \
               acknowledging; the application then selects the new ID. Default 1.",
        danger: Danger::Critical,
        stopped_only: true,
    },
    ParamDesc {
        id: ParamId::CanBitrate,
        key: "bitrate",
        name: "CAN bitrate",
        group: Group::CanBus,
        code: code::SET_CAN_BITRATE,
        fields: &single("bitrate", FieldKind::Choice(BITRATES)),
        defaults: &[2],
        help: "8AH – CAN bitrate. The motor switches right after acknowledging; reconnect \
               the adapter with the new bitrate. Default 500K.",
        danger: Danger::Critical,
        stopped_only: true,
    },
];

/// Set commands that are deliberately not part of the Configuration tab, with the
/// reason (checked by the completeness test).
pub const NOT_IN_TAB: &[(u8, &str)] = &[
    (code::SET_SYNC_MODE, "multi-motor synchronisation (#17)"),
    (
        code::SET_CHECKSUM_MODE,
        "would break communication of this application",
    ),
    (code::CALIBRATE, "action, Homing/calibration tab (#14)"),
    (code::SET_HOME_PARAMS, "Homing tab (#14)"),
    (code::GO_HOME, "action, Homing tab (#14)"),
    (code::SET_ZERO, "action, Position/Homing tab"),
    (code::SET_HOME_OFFSET_CURRENT, "Homing tab (#14)"),
    (code::SET_PID_VFOC, "PID tuning, out of scope"),
    (code::SET_PID_CLOSE, "PID tuning, out of scope"),
    (code::SET_PULSE_DIVIDER, "IO feature, out of scope"),
    (code::SET_SINGLE_TURN_HOME, "Homing tab (#14)"),
    (code::SET_LIMIT_REMAP, "Homing tab (#14)"),
    (code::SET_IN1_MODE, "SERVO28D/35D/42D only"),
    (code::SET_POWER_ON_AUTORUN, "speed mode feature (#9)"),
];

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn table_order_matches_ids_and_keys_are_unique() {
        for (i, id) in ParamId::ALL.into_iter().enumerate() {
            assert_eq!(PARAMS[i].id, id);
            assert_eq!(id.index(), i);
            assert_eq!(ParamId::from_key(id.desc().key), Some(id));
        }
        for (i, d) in PARAMS.iter().enumerate() {
            assert!(PARAMS[..i].iter().all(|o| o.code != d.code), "{}", d.name);
        }
    }

    /// Every configuration set command (`4xH`, `8xH`, `9xH`, `FFH` with a parameter) is
    /// either in the table or explicitly excluded.
    #[test]
    fn every_set_command_is_covered() {
        let candidates = (0x80..=0x9F_u8)
            .chain([
                code::SET_SYNC_MODE,
                code::SET_CHECKSUM_MODE,
                code::SET_POWER_ON_AUTORUN,
            ])
            .filter(|&c| mks_protocol::code::name(c).is_some());
        for c in candidates {
            let in_table = PARAMS.iter().any(|d| d.code == c);
            let excluded = NOT_IN_TAB.iter().any(|(x, _)| *x == c);
            assert!(
                in_table ^ excluded,
                "code {c:#04x}: in table {in_table}, excluded {excluded}"
            );
        }
    }

    #[test]
    fn defaults_are_valid_and_round_trip() {
        for d in &PARAMS {
            assert_eq!(d.defaults.len(), d.fields.len(), "{}", d.name);
            let cmd = d.id.to_command(d.defaults).expect(d.name);
            assert_eq!(cmd.code(), d.code, "{}", d.name);
            assert_eq!(
                d.id.from_command(&cmd).as_deref(),
                Some(d.defaults),
                "{}",
                d.name
            );
        }
    }

    #[test]
    fn choice_labels_match_protocol_display() {
        for &(v, l) in WORK_MODES {
            let m = WorkMode::from_byte(v as u8).expect("valid");
            assert_eq!(m.to_string(), l);
        }
        for &(v, l) in EN_LEVELS {
            assert_eq!(EnLevel::from_byte(v as u8).expect("valid").to_string(), l);
        }
        for &(v, l) in BITRATES {
            assert_eq!(
                CanBitrate::from_byte(v as u8).expect("valid").to_string(),
                l
            );
        }
        for &(v, l) in HOLD_CURRENTS {
            assert_eq!(
                HoldCurrent::from_percent(v as u8)
                    .expect("valid")
                    .to_string(),
                l
            );
        }
        assert_eq!(WORK_MODES.len(), WorkMode::ALL.len());
        assert_eq!(BITRATES.len(), CanBitrate::ALL.len());
    }

    #[test]
    fn rejects_invalid_values() {
        assert!(ParamId::Microstep.to_command(&[0]).is_err());
        assert!(ParamId::Microstep.to_command(&[257]).is_err());
        assert_eq!(
            ParamId::Microstep.to_command(&[256]),
            Ok(Command::SetMicrostep(Microstep::new(256).expect("valid")))
        );
        assert!(ParamId::HoldCurrent.to_command(&[55]).is_err());
        assert!(ParamId::WorkMode.to_command(&[6]).is_err());
        assert!(ParamId::CanId.to_command(&[0]).is_err());
        assert!(ParamId::CanId.to_command(&[0x800]).is_err());
        assert!(ParamId::SlaveRespond.to_command(&[1]).is_err());
        assert!(ParamId::Interpolation.to_command(&[2]).is_err());
        assert!(ParamId::Current.to_command(&[5201]).is_err());
        assert!(
            ParamId::WorkMode
                .from_command(&Command::SetCanId(3))
                .is_none()
        );
    }

    #[test]
    fn confirmations() {
        let ctx = WriteContext {
            motor_id: 1,
            enabled: false,
        };
        assert!(
            confirmation(ParamId::CanId, &[5], ctx)
                .is_some_and(|t| t.contains("ID 5") || t.contains("at 5"))
        );
        assert!(confirmation(ParamId::CanBitrate, &[3], ctx).is_some_and(|t| t.contains("1M")));
        // Bus mode while disabled: no confirmation; while enabled: confirmation.
        assert_eq!(confirmation(ParamId::WorkMode, &[5], ctx), None);
        let enabled = WriteContext {
            enabled: true,
            ..ctx
        };
        assert!(confirmation(ParamId::WorkMode, &[5], enabled).is_some());
        // Pulse mode: always.
        assert!(confirmation(ParamId::WorkMode, &[2], ctx).is_some());
        assert!(confirmation(ParamId::SlaveRespond, &[0, 1], ctx).is_some());
        assert_eq!(confirmation(ParamId::SlaveRespond, &[1, 0], ctx), None);
        assert_eq!(confirmation(ParamId::Current, &[1000], ctx), None);
    }

    #[test]
    fn formatting() {
        let d = ParamId::SlaveRespond.desc();
        assert_eq!(d.format(&[1, 0]), "respond on, active off");
        assert_eq!(ParamId::WorkMode.desc().format(&[5]), "SR_vFOC");
        assert_eq!(ParamId::Current.desc().format(&[3200]), "3200 mA");
    }
}
