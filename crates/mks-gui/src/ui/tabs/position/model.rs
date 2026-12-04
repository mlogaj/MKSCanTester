//! Pure part of the Position tab: move modes, unit conversion, validation and building
//! of the motion commands (no UI, no I/O).
//!
//! Two command families exist (manual part 11):
//!
//! * **by pulses** – `FDH` relative (11.1) / `FEH` absolute (11.2). Distances are
//!   microstep pulses: `200 × microstep` per revolution (3200 at 16 microsteps).
//! * **by axis** – `F4H` relative (11.3) / `F5H` absolute (11.4). Distances are encoder
//!   coordinates: `0x4000` = 16384 counts per revolution, independent of the microstep.
//!
//! A running move of each type is stopped by sending the **same command type with
//! `speed = 0`** (manual 11.1.2, 11.2.2, 11.3.2, 11.4.2): the motor decelerates with the
//! given `acc`, or stops immediately for `acc = 0`. See [`stop_command`].
//!
//! Positive distances move CCW, which is the direction in which the encoder counts up
//! (with the default direction setting `86H`).

use mks_protocol::{
    Command, Direction, MAX_INT24, MAX_RELATIVE_PULSES, MAX_SPEED_RPM, Microstep, units,
};

use crate::telemetry::PositionUnit;

/// Default speed of a move in rpm.
pub const DEFAULT_SPEED_RPM: u16 = 300;
/// Default acceleration parameter (0..=255, 0 = no ramp).
pub const DEFAULT_ACC: u8 = 2;

/// Which command family carries the move.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum MoveKind {
    /// `FDH`/`FEH`: distances in microstep pulses.
    #[default]
    Pulses,
    /// `F4H`/`F5H`: distances in encoder counts (0x4000 per revolution).
    Axis,
}

impl MoveKind {
    /// Both kinds in selector order.
    pub const ALL: [MoveKind; 2] = [MoveKind::Pulses, MoveKind::Axis];

    /// Name shown in the selector.
    pub fn name(self) -> &'static str {
        match self {
            MoveKind::Pulses => "By pulses (FD/FE)",
            MoveKind::Axis => "By axis (F4/F5)",
        }
    }

    /// Unit of the raw value in the command.
    pub fn native_unit(self) -> PositionUnit {
        match self {
            MoveKind::Pulses => PositionUnit::Pulses,
            MoveKind::Axis => PositionUnit::Counts,
        }
    }
}

/// Relative or absolute target.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default)]
pub enum Reference {
    /// Move by a distance from the current position.
    #[default]
    Relative,
    /// Move to a position relative to the zero point.
    Absolute,
}

impl Reference {
    /// Both references in selector order.
    pub const ALL: [Reference; 2] = [Reference::Relative, Reference::Absolute];

    /// Name shown in the selector.
    pub fn name(self) -> &'static str {
        match self {
            Reference::Relative => "Relative",
            Reference::Absolute => "Absolute",
        }
    }
}

/// Everything needed to build one move command.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MoveSpec {
    /// Command family.
    pub kind: MoveKind,
    /// Relative or absolute.
    pub reference: Reference,
    /// Unit in which `value` is given.
    pub unit: PositionUnit,
    /// Distance (relative) or position (absolute) in `unit`.
    pub value: f64,
    /// Speed in rpm, `1..=MAX_SPEED_RPM` (0 would be the stop command).
    pub speed: u16,
    /// Acceleration parameter.
    pub acc: u8,
}

/// Why a [`MoveSpec`] cannot be sent.
#[derive(Debug, Clone, PartialEq)]
pub enum PlanError {
    /// The target is NaN or infinite.
    NotFinite,
    /// Speed 0 is the stop command; above the maximum is invalid.
    Speed(u16),
    /// A relative move of zero pulses/counts.
    ZeroDistance,
    /// The raw value does not fit the command's field.
    OutOfRange {
        /// Raw value after conversion.
        raw: i64,
        /// Lowest allowed raw value.
        min: i64,
        /// Highest allowed raw value.
        max: i64,
        /// Unit of the raw value.
        unit: &'static str,
    },
}

impl std::fmt::Display for PlanError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            PlanError::NotFinite => write!(f, "target is not a number"),
            PlanError::Speed(s) => write!(f, "speed {s} rpm is invalid (1..={MAX_SPEED_RPM})"),
            PlanError::ZeroDistance => write!(f, "distance rounds to 0 – nothing to move"),
            PlanError::OutOfRange {
                raw,
                min,
                max,
                unit,
            } => write!(f, "{raw} {unit} is out of range ({min}..={max})"),
        }
    }
}

impl std::error::Error for PlanError {}

/// A validated move: the command plus what is needed to follow it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PlannedMove {
    /// The command to send.
    pub command: Command,
    /// Raw value in the command's unit (signed; for `FDH` the sign is the direction).
    pub raw: i64,
    /// Distance (relative) or position (absolute) in encoder counts, for the display of
    /// the target and the remaining distance.
    pub counts: i64,
}

impl PlannedMove {
    /// Target position in encoder counts, given the position at the time of sending.
    /// `None` for relative moves when the start position is unknown.
    pub fn target_counts(&self, reference: Reference, start: Option<i64>) -> Option<i64> {
        match reference {
            Reference::Absolute => Some(self.counts),
            Reference::Relative => start.map(|s| s + self.counts),
        }
    }
}

/// Converts a value in `unit` to revolutions.
pub fn to_revs(unit: PositionUnit, value: f64, microstep: Microstep) -> f64 {
    match unit {
        PositionUnit::Pulses => value / f64::from(units::pulses_per_rev(microstep)),
        PositionUnit::Degrees => value / 360.0,
        PositionUnit::Revolutions => value,
        PositionUnit::Counts => value / units::ENCODER_COUNTS_PER_REV as f64,
    }
}

/// Converts a value in `unit` to the raw unit of `kind` (pulses or encoder counts),
/// rounded to the nearest integer and saturated at the `i64` range.
pub fn to_raw(kind: MoveKind, unit: PositionUnit, value: f64, microstep: Microstep) -> i64 {
    if unit == kind.native_unit() {
        // No detour via revolutions: keeps large integers exact.
        return value.round() as i64;
    }
    let revs = to_revs(unit, value, microstep);
    match kind {
        MoveKind::Pulses => units::revs_to_pulses(revs, microstep),
        MoveKind::Axis => units::revs_to_encoder(revs),
    }
}

/// Converts a raw value of `kind` to encoder counts.
pub fn raw_to_counts(kind: MoveKind, raw: i64, microstep: Microstep) -> i64 {
    match kind {
        MoveKind::Pulses => units::pulses_to_encoder(raw, microstep),
        MoveKind::Axis => raw,
    }
}

/// Allowed raw range of the command selected by `kind` and `reference`.
pub fn raw_range(kind: MoveKind, reference: Reference) -> (i64, i64) {
    match (kind, reference) {
        // FDH: unsigned 24-bit count plus a direction bit.
        (MoveKind::Pulses, Reference::Relative) => {
            let max = i64::from(MAX_RELATIVE_PULSES);
            (-max, max)
        }
        // FEH, F4H, F5H: signed 24 bit.
        _ => (-i64::from(MAX_INT24), i64::from(MAX_INT24)),
    }
}

/// Validates `spec` and builds the move command.
pub fn plan(spec: &MoveSpec, microstep: Microstep) -> Result<PlannedMove, PlanError> {
    if !spec.value.is_finite() {
        return Err(PlanError::NotFinite);
    }
    if spec.speed == 0 || spec.speed > MAX_SPEED_RPM {
        return Err(PlanError::Speed(spec.speed));
    }
    let raw = to_raw(spec.kind, spec.unit, spec.value, microstep);
    let (min, max) = raw_range(spec.kind, spec.reference);
    if !(min..=max).contains(&raw) {
        return Err(PlanError::OutOfRange {
            raw,
            min,
            max,
            unit: spec.kind.native_unit().label(),
        });
    }
    if spec.reference == Reference::Relative && raw == 0 {
        return Err(PlanError::ZeroDistance);
    }
    // In range by the check above.
    let narrow = |v: i64| i32::try_from(v).unwrap_or_default();
    let (speed, acc) = (spec.speed, spec.acc);
    let command = match (spec.kind, spec.reference) {
        (MoveKind::Pulses, Reference::Relative) => Command::MoveRelativePulses {
            dir: if raw >= 0 {
                Direction::Ccw
            } else {
                Direction::Cw
            },
            speed,
            acc,
            pulses: u32::try_from(raw.unsigned_abs()).unwrap_or(MAX_RELATIVE_PULSES),
        },
        (MoveKind::Pulses, Reference::Absolute) => Command::MoveAbsolutePulses {
            speed,
            acc,
            position: narrow(raw),
        },
        (MoveKind::Axis, Reference::Relative) => Command::MoveRelativeAxis {
            speed,
            acc,
            delta: narrow(raw),
        },
        (MoveKind::Axis, Reference::Absolute) => Command::MoveAbsoluteAxis {
            speed,
            acc,
            position: narrow(raw),
        },
    };
    Ok(PlannedMove {
        command,
        raw,
        counts: raw_to_counts(spec.kind, raw, microstep),
    })
}

/// The stop command for a running move sent with `command`: the same command type with
/// `speed = 0` (manual 11.1.2 / 11.2.2 / 11.3.2 / 11.4.2). The motor decelerates with
/// `acc`; `acc = 0` stops immediately. `None` if `command` is not a position move.
pub fn stop_command(command: &Command, acc: u8) -> Option<Command> {
    Some(match command {
        Command::MoveRelativePulses { .. } => Command::MoveRelativePulses {
            dir: Direction::Cw, // direction bit 0 as in the manual example (11.1.2)
            speed: 0,
            acc,
            pulses: 0,
        },
        Command::MoveAbsolutePulses { .. } => Command::MoveAbsolutePulses {
            speed: 0,
            acc,
            position: 0,
        },
        Command::MoveRelativeAxis { .. } => Command::MoveRelativeAxis {
            speed: 0,
            acc,
            delta: 0,
        },
        Command::MoveAbsoluteAxis { .. } => Command::MoveAbsoluteAxis {
            speed: 0,
            acc,
            position: 0,
        },
        _ => return None,
    })
}

/// Formats a raw command value with its unit, e.g. `"CCW 3200 pulses"` or `"-8192 counts"`.
pub fn describe_raw(kind: MoveKind, reference: Reference, raw: i64) -> String {
    let unit = kind.native_unit().label();
    match (kind, reference) {
        (MoveKind::Pulses, Reference::Relative) => {
            let dir = if raw >= 0 { "CCW" } else { "CW" };
            format!("{dir} {} {unit}", raw.unsigned_abs())
        }
        _ => format!("{raw} {unit}"),
    }
}

/// A quick-move button.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct QuickMove {
    /// Button label.
    pub label: &'static str,
    /// Relative or absolute.
    pub reference: Reference,
    /// Distance (relative) or position (absolute) in degrees.
    pub degrees: f64,
}

/// The quick-move buttons: ±90°, ±180°, ±1 rev and "go to 0".
pub const QUICK_MOVES: [QuickMove; 7] = [
    QuickMove {
        label: "−90°",
        reference: Reference::Relative,
        degrees: -90.0,
    },
    QuickMove {
        label: "+90°",
        reference: Reference::Relative,
        degrees: 90.0,
    },
    QuickMove {
        label: "−180°",
        reference: Reference::Relative,
        degrees: -180.0,
    },
    QuickMove {
        label: "+180°",
        reference: Reference::Relative,
        degrees: 180.0,
    },
    QuickMove {
        label: "−1 rev",
        reference: Reference::Relative,
        degrees: -360.0,
    },
    QuickMove {
        label: "+1 rev",
        reference: Reference::Relative,
        degrees: 360.0,
    },
    QuickMove {
        label: "Go to 0",
        reference: Reference::Absolute,
        degrees: 0.0,
    },
];

impl QuickMove {
    /// The move spec of this button in command family `kind`.
    pub fn spec(&self, kind: MoveKind, speed: u16, acc: u8) -> MoveSpec {
        MoveSpec {
            kind,
            reference: self.reference,
            unit: PositionUnit::Degrees,
            value: self.degrees,
            speed,
            acc,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ms(v: u16) -> Microstep {
        Microstep::new(v).expect("valid microstep")
    }

    fn spec(kind: MoveKind, reference: Reference, unit: PositionUnit, value: f64) -> MoveSpec {
        MoveSpec {
            kind,
            reference,
            unit,
            value,
            speed: 600,
            acc: 2,
        }
    }

    #[test]
    fn conversion_to_pulses_uses_microstep() {
        use PositionUnit::*;
        let k = MoveKind::Pulses;
        assert_eq!(to_raw(k, Revolutions, 1.0, ms(16)), 3200);
        assert_eq!(to_raw(k, Revolutions, 1.0, ms(256)), 51_200);
        assert_eq!(to_raw(k, Degrees, 90.0, ms(16)), 800);
        assert_eq!(to_raw(k, Degrees, -180.0, ms(8)), -800);
        assert_eq!(to_raw(k, Counts, 16384.0, ms(16)), 3200);
        assert_eq!(to_raw(k, Counts, 4096.0, ms(32)), 1600);
        assert_eq!(to_raw(k, Pulses, 1234.4, ms(16)), 1234);
    }

    #[test]
    fn conversion_to_counts_ignores_microstep() {
        use PositionUnit::*;
        let k = MoveKind::Axis;
        assert_eq!(to_raw(k, Revolutions, 1.0, ms(16)), 0x4000);
        assert_eq!(to_raw(k, Revolutions, 1.0, ms(256)), 0x4000);
        assert_eq!(to_raw(k, Degrees, 180.0, ms(16)), 0x2000);
        assert_eq!(to_raw(k, Degrees, -90.0, ms(16)), -0x1000);
        assert_eq!(to_raw(k, Pulses, 3200.0, ms(16)), 0x4000);
        assert_eq!(to_raw(k, Pulses, 3200.0, ms(32)), 0x2000);
        assert_eq!(to_raw(k, Counts, -5.0, ms(16)), -5);
        assert_eq!(raw_to_counts(MoveKind::Pulses, 800, ms(16)), 0x1000);
        assert_eq!(raw_to_counts(MoveKind::Axis, 77, ms(16)), 77);
    }

    #[test]
    fn relative_pulses_command() {
        let p = plan(
            &spec(
                MoveKind::Pulses,
                Reference::Relative,
                PositionUnit::Revolutions,
                1.0,
            ),
            ms(16),
        )
        .expect("valid");
        assert_eq!(
            p.command,
            Command::MoveRelativePulses {
                dir: Direction::Ccw,
                speed: 600,
                acc: 2,
                pulses: 3200
            }
        );
        assert_eq!(p.counts, 0x4000);
        assert_eq!(
            p.target_counts(Reference::Relative, Some(100)),
            Some(0x4064)
        );
        assert_eq!(p.target_counts(Reference::Relative, None), None);

        let p = plan(
            &spec(
                MoveKind::Pulses,
                Reference::Relative,
                PositionUnit::Degrees,
                -90.0,
            ),
            ms(16),
        )
        .expect("valid");
        assert_eq!(
            p.command,
            Command::MoveRelativePulses {
                dir: Direction::Cw,
                speed: 600,
                acc: 2,
                pulses: 800
            }
        );
        assert_eq!(p.counts, -0x1000);
        // Manual 11.1.1 example frame.
        let p = plan(
            &MoveSpec {
                speed: 0x140,
                ..spec(
                    MoveKind::Pulses,
                    Reference::Relative,
                    PositionUnit::Revolutions,
                    20.0,
                )
            },
            ms(16),
        )
        .expect("valid");
        assert_eq!(
            p.command.encode(1).map(|f| f.data().to_vec()),
            Ok(vec![0xFD, 0x81, 0x40, 0x02, 0x00, 0xFA, 0x00, 0xBB])
        );
    }

    #[test]
    fn absolute_pulses_command() {
        let p = plan(
            &spec(
                MoveKind::Pulses,
                Reference::Absolute,
                PositionUnit::Pulses,
                -0x0C80 as f64,
            ),
            ms(16),
        )
        .expect("valid");
        assert_eq!(
            p.command,
            Command::MoveAbsolutePulses {
                speed: 600,
                acc: 2,
                position: -0x0C80
            }
        );
        assert_eq!(p.target_counts(Reference::Absolute, None), Some(-0x4000));
    }

    #[test]
    fn axis_commands() {
        let p = plan(
            &spec(
                MoveKind::Axis,
                Reference::Relative,
                PositionUnit::Revolutions,
                -1.0,
            ),
            ms(16),
        )
        .expect("valid");
        assert_eq!(
            p.command,
            Command::MoveRelativeAxis {
                speed: 600,
                acc: 2,
                delta: -0x4000
            }
        );
        // Manual 11.4 example: absolute axis to 0x4000 at 600 rpm, acc 2.
        let p = plan(
            &spec(
                MoveKind::Axis,
                Reference::Absolute,
                PositionUnit::Degrees,
                360.0,
            ),
            ms(16),
        )
        .expect("valid");
        assert_eq!(
            p.command.encode(1).map(|f| f.data().to_vec()),
            Ok(vec![0xF5, 0x02, 0x58, 0x02, 0x00, 0x40, 0x00, 0x92])
        );
    }

    #[test]
    fn validation() {
        let base = spec(
            MoveKind::Pulses,
            Reference::Relative,
            PositionUnit::Pulses,
            100.0,
        );
        assert!(plan(&base, ms(16)).is_ok());
        assert_eq!(
            plan(&MoveSpec { speed: 0, ..base }, ms(16)),
            Err(PlanError::Speed(0))
        );
        assert_eq!(
            plan(
                &MoveSpec {
                    speed: 3001,
                    ..base
                },
                ms(16)
            ),
            Err(PlanError::Speed(3001))
        );
        assert_eq!(
            plan(&MoveSpec { value: 0.2, ..base }, ms(16)),
            Err(PlanError::ZeroDistance)
        );
        assert_eq!(
            plan(
                &MoveSpec {
                    value: f64::NAN,
                    ..base
                },
                ms(16)
            ),
            Err(PlanError::NotFinite)
        );
        // FDH: up to 0xFFFFFF in both directions.
        let max = f64::from(MAX_RELATIVE_PULSES);
        assert!(
            plan(
                &MoveSpec {
                    value: -max,
                    ..base
                },
                ms(16)
            )
            .is_ok()
        );
        assert!(matches!(
            plan(
                &MoveSpec {
                    value: max + 1.0,
                    ..base
                },
                ms(16)
            ),
            Err(PlanError::OutOfRange { .. })
        ));
        // Signed 24 bit for the others: 0x7FFFFF counts = 511.99 revolutions.
        let axis = MoveSpec {
            kind: MoveKind::Axis,
            unit: PositionUnit::Revolutions,
            ..base
        };
        assert!(
            plan(
                &MoveSpec {
                    value: 511.0,
                    ..axis
                },
                ms(16)
            )
            .is_ok()
        );
        assert!(matches!(
            plan(
                &MoveSpec {
                    value: 512.0,
                    ..axis
                },
                ms(16)
            ),
            Err(PlanError::OutOfRange { raw: 0x80_0000, .. })
        ));
        // Absolute zero is a valid target.
        let abs = MoveSpec {
            reference: Reference::Absolute,
            value: 0.0,
            ..axis
        };
        assert!(plan(&abs, ms(16)).is_ok());
        // Every planned command also passes the protocol validation.
        for kind in MoveKind::ALL {
            for reference in Reference::ALL {
                let p = plan(&spec(kind, reference, PositionUnit::Degrees, -45.0), ms(16))
                    .expect("valid");
                assert_eq!(p.command.validate(), Ok(()));
            }
        }
    }

    #[test]
    fn stop_is_the_same_command_with_speed_zero() {
        for kind in MoveKind::ALL {
            for reference in Reference::ALL {
                let p = plan(&spec(kind, reference, PositionUnit::Degrees, 90.0), ms(16))
                    .expect("valid");
                let stop = stop_command(&p.command, 4).expect("position move");
                assert_eq!(stop.code(), p.command.code());
                assert!(stop.is_motion());
            }
        }
        // Manual 11.1.2, 11.2.2, 11.3.2, 11.4.2 example frames (acc 4 / acc 0); the FD
        // example has direction bit 0, which is CW (verified on hardware).
        let frame = |c: Command| c.encode(1).map(|f| f.data().to_vec());
        let fd = Command::MoveRelativePulses {
            dir: Direction::Ccw,
            speed: 1,
            acc: 1,
            pulses: 1,
        };
        let fe = Command::MoveAbsolutePulses {
            speed: 1,
            acc: 1,
            position: 1,
        };
        let f4 = Command::MoveRelativeAxis {
            speed: 1,
            acc: 1,
            delta: 1,
        };
        let f5 = Command::MoveAbsoluteAxis {
            speed: 1,
            acc: 1,
            position: 1,
        };
        let stop = |c: &Command, acc| stop_command(c, acc).expect("position move");
        assert_eq!(frame(stop(&fd, 4)), Ok(vec![0xFD, 0, 0, 4, 0, 0, 0, 0x02]));
        assert_eq!(frame(stop(&fe, 4)), Ok(vec![0xFE, 0, 0, 4, 0, 0, 0, 0x03]));
        assert_eq!(frame(stop(&f4, 0)), Ok(vec![0xF4, 0, 0, 0, 0, 0, 0, 0xF5]));
        assert_eq!(frame(stop(&f5, 0)), Ok(vec![0xF5, 0, 0, 0, 0, 0, 0, 0xF6]));
        assert_eq!(stop_command(&Command::ReadMotorStatus, 0), None);
    }

    #[test]
    fn quick_moves() {
        let plus_rev = QUICK_MOVES[5];
        let p = plan(&plus_rev.spec(MoveKind::Axis, 300, 2), ms(16)).expect("valid");
        assert_eq!(p.raw, 0x4000);
        let p = plan(&plus_rev.spec(MoveKind::Pulses, 300, 2), ms(16)).expect("valid");
        assert_eq!(p.raw, 3200);
        let home = QUICK_MOVES[6];
        assert_eq!(home.reference, Reference::Absolute);
        let p = plan(&home.spec(MoveKind::Pulses, 300, 2), ms(16)).expect("valid");
        assert_eq!(
            p.command,
            Command::MoveAbsolutePulses {
                speed: 300,
                acc: 2,
                position: 0
            }
        );
    }

    #[test]
    fn raw_description() {
        assert_eq!(
            describe_raw(MoveKind::Pulses, Reference::Relative, -800),
            "CW 800 pulses"
        );
        assert_eq!(
            describe_raw(MoveKind::Axis, Reference::Absolute, -8192),
            "-8192 counts"
        );
    }
}
