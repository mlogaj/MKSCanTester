//! The YAML file format of a sequence (serde model, no validation beyond types).
//!
//! ```yaml
//! name: Back and forth
//! description: One revolution forward and back, three times.
//! defaults:            # optional
//!   speed: 300         # rpm for moves
//!   acc: 240           # acceleration parameter 0..=255 (0 = no ramp)
//!   unit: deg          # deg | rev | pulses | counts
//!   mode: axis         # axis (F4/F5, encoder counts) | pulses (FD/FE)
//!   motor: 1           # default motor (otherwise the selected motor)
//! steps:
//!   - enable
//!   - loop:
//!       count: 3
//!       steps:
//!         - move_rel: { distance: 360 }
//!         - wait_complete
//!         - wait: 300          # short for `wait: { ms: 300 }`
//!         - move_rel: { distance: -360, speed: 600 }
//!         - wait_complete: { timeout_ms: 5000 }
//!   - speed: { rpm: 200, dir: ccw, acc: 200, motor: 2 }
//!   - stop: { acc: 200 }
//!   - move_abs: { position: 0, unit: rev }
//!   - home
//!   - set_zero
//!   - disable
//!   - parallel:                # several motors at once (#17)
//!       sync: true             # default: synchronized start with 4AH/4BH
//!       steps:
//!         - move_rel: { distance: 360, motor: 1 }
//!         - move_rel: { distance: -360, motor: 2 }
//!   - wait_complete: { motor: all }
//! ```
//!
//! A step is either a bare name (`- enable`) or a map with the step name as its only key
//! and the parameters as value. Every step that talks to a motor accepts `motor: <id>`,
//! either inside the parameters or as a second key next to the step name
//! (`- home:` with `  motor: 2` on the next line). Unknown keys are errors.
//!
//! Multi-motor additions (#17, older files stay valid):
//!
//! * `parallel` – starts motions of several motors together. Its `steps` may only be
//!   `move_rel`, `move_abs` and `speed`, each for a different motor. With `sync: true`
//!   (default) the motors are switched to sync mode (`4AH 01`), get their motion command
//!   (buffered, answered "sync received"), then one `4BH` broadcast to ID 0 starts all of
//!   them at the same moment, and sync mode is switched off again (`4AH 00`). With
//!   `sync: false` the commands are sent back to back. Short form: `- parallel: [ … ]`.
//! * `wait_complete: { motor: all }` (or `motor: all` next to the step name) waits until
//!   the motions of all motors the sequence started have finished.

use std::fmt;

use serde::de::{self, Deserializer, IgnoredAny, MapAccess, Visitor};
use serde::{Deserialize, Serialize};

use crate::telemetry::PositionUnit;

/// Names of all steps, for error messages.
pub const STEP_NAMES: &[&str] = &[
    "enable",
    "disable",
    "speed",
    "move_rel",
    "move_abs",
    "wait",
    "wait_complete",
    "home",
    "stop",
    "set_zero",
    "loop",
    "parallel",
];

/// A motor reference that may also be `all` (only `wait_complete`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MotorSel {
    /// One motor ID.
    Id(u16),
    /// All motors of the sequence.
    All,
}

impl MotorSel {
    /// The motor ID, `None` for `all`.
    pub fn id(self) -> Option<u16> {
        match self {
            MotorSel::Id(id) => Some(id),
            MotorSel::All => None,
        }
    }
}

impl<'de> Deserialize<'de> for MotorSel {
    fn deserialize<D: Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        struct V;
        impl<'de> Visitor<'de> for V {
            type Value = MotorSel;

            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str("a motor ID (1..=2047) or `all`")
            }

            fn visit_u64<E: de::Error>(self, v: u64) -> Result<MotorSel, E> {
                u16::try_from(v)
                    .map(MotorSel::Id)
                    .map_err(|_| E::custom(format!("motor {v} is invalid (1..=2047)")))
            }

            fn visit_i64<E: de::Error>(self, v: i64) -> Result<MotorSel, E> {
                u16::try_from(v)
                    .map(MotorSel::Id)
                    .map_err(|_| E::custom(format!("motor {v} is invalid (1..=2047)")))
            }

            fn visit_str<E: de::Error>(self, v: &str) -> Result<MotorSel, E> {
                if v.trim().eq_ignore_ascii_case("all") {
                    Ok(MotorSel::All)
                } else {
                    Err(E::custom(format!(
                        "motor `{v}` is invalid: a motor ID or `all`"
                    )))
                }
            }
        }
        d.deserialize_any(V)
    }
}

/// A whole sequence file.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SequenceFile {
    /// Name shown in the player.
    pub name: String,
    /// Free text.
    #[serde(default)]
    pub description: String,
    /// Values used when a step does not give its own.
    #[serde(default)]
    pub defaults: Defaults,
    /// The steps, executed in order.
    pub steps: Vec<Step>,
}

/// Values used when a step does not give its own.
#[derive(Debug, Clone, Copy, PartialEq, Default, Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct Defaults {
    /// Move speed in rpm.
    pub speed: Option<u16>,
    /// Acceleration parameter (moves, speed mode, stop).
    pub acc: Option<u8>,
    /// Distance/position unit of moves.
    pub unit: Option<Unit>,
    /// Command family of moves.
    pub mode: Option<MoveMode>,
    /// Motor of steps without `motor` (otherwise the selected motor).
    pub motor: Option<u16>,
}

/// Distance/position unit in the file.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Unit {
    /// Degrees.
    #[serde(rename = "deg", alias = "degrees", alias = "degree")]
    Degrees,
    /// Revolutions.
    #[serde(rename = "rev", alias = "revs", alias = "revolutions")]
    Revolutions,
    /// Microstep pulses.
    #[serde(rename = "pulses", alias = "pulse")]
    Pulses,
    /// Encoder counts (0x4000 per revolution).
    #[serde(rename = "counts", alias = "count")]
    Counts,
}

impl From<Unit> for PositionUnit {
    fn from(u: Unit) -> Self {
        match u {
            Unit::Degrees => PositionUnit::Degrees,
            Unit::Revolutions => PositionUnit::Revolutions,
            Unit::Pulses => PositionUnit::Pulses,
            Unit::Counts => PositionUnit::Counts,
        }
    }
}

/// Command family of moves.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MoveMode {
    /// `F4H`/`F5H` (encoder counts, independent of the microstep).
    Axis,
    /// `FDH`/`FEH` (microstep pulses).
    Pulses,
}

/// Rotation direction in the file.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Dir {
    /// Clockwise.
    #[default]
    Cw,
    /// Counter-clockwise.
    Ccw,
}

/// Parameters of steps that only address a motor (`enable`, `disable`, `home`,
/// `set_zero`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Target {
    /// Motor ID.
    pub motor: Option<u16>,
}

/// `speed`: speed mode (`F6H`).
#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SpeedStep {
    /// Speed in rpm (`1..=3000`, at most the soft limit).
    pub rpm: u16,
    /// Direction (default `cw`).
    #[serde(default)]
    pub dir: Dir,
    /// Acceleration parameter.
    pub acc: Option<u8>,
    /// Motor ID.
    pub motor: Option<u16>,
}

/// `move_rel` / `move_abs` (the target key is `distance` resp. `position`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MoveStep {
    /// Distance (`move_rel`) or position (`move_abs`) in `unit`.
    pub distance: f64,
    /// Unit of `distance`.
    pub unit: Option<Unit>,
    /// Speed in rpm.
    pub speed: Option<u16>,
    /// Acceleration parameter.
    pub acc: Option<u8>,
    /// Command family.
    pub mode: Option<MoveMode>,
    /// Motor ID.
    pub motor: Option<u16>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct MoveRelRepr {
    distance: f64,
    unit: Option<Unit>,
    speed: Option<u16>,
    acc: Option<u8>,
    mode: Option<MoveMode>,
    motor: Option<u16>,
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct MoveAbsRepr {
    position: f64,
    unit: Option<Unit>,
    speed: Option<u16>,
    acc: Option<u8>,
    mode: Option<MoveMode>,
    motor: Option<u16>,
}

impl From<MoveRelRepr> for MoveStep {
    fn from(r: MoveRelRepr) -> Self {
        Self {
            distance: r.distance,
            unit: r.unit,
            speed: r.speed,
            acc: r.acc,
            mode: r.mode,
            motor: r.motor,
        }
    }
}

impl From<MoveAbsRepr> for MoveStep {
    fn from(r: MoveAbsRepr) -> Self {
        Self {
            distance: r.position,
            unit: r.unit,
            speed: r.speed,
            acc: r.acc,
            mode: r.mode,
            motor: r.motor,
        }
    }
}

/// `wait_complete`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WaitCompleteStep {
    /// Give up (and abort the sequence) after this many milliseconds.
    pub timeout_ms: Option<u64>,
    /// Motor ID or `all`.
    pub motor: Option<MotorSel>,
}

/// `stop`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct StopStep {
    /// Deceleration parameter (0 = immediately).
    pub acc: Option<u8>,
    /// Give up after this many milliseconds waiting for standstill.
    pub timeout_ms: Option<u64>,
    /// Motor ID.
    pub motor: Option<u16>,
}

/// `loop`.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LoopStep {
    /// Number of iterations.
    pub count: u32,
    /// The repeated steps.
    pub steps: Vec<Step>,
}

/// `parallel`: either `parallel: { sync: true, steps: [...] }` or `parallel: [...]`.
#[derive(Debug, Clone, PartialEq)]
pub struct ParallelStep {
    /// Synchronized start with `4AH`/`4BH` (default `true`); `false` sends the commands
    /// back to back.
    pub sync: bool,
    /// The motions (`move_rel`, `move_abs`, `speed`), one per motor.
    pub steps: Vec<Step>,
}

impl<'de> Deserialize<'de> for ParallelStep {
    fn deserialize<D: Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        #[derive(Deserialize)]
        #[serde(deny_unknown_fields)]
        struct Full {
            #[serde(default = "yes")]
            sync: bool,
            steps: Vec<Step>,
        }

        fn yes() -> bool {
            true
        }

        struct V;
        impl<'de> Visitor<'de> for V {
            type Value = ParallelStep;

            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str("`parallel: { sync: true, steps: [...] }` or `parallel: [...]`")
            }

            fn visit_seq<A: de::SeqAccess<'de>>(self, seq: A) -> Result<ParallelStep, A::Error> {
                let steps = Vec::<Step>::deserialize(de::value::SeqAccessDeserializer::new(seq))?;
                Ok(ParallelStep { sync: true, steps })
            }

            fn visit_map<A: MapAccess<'de>>(self, map: A) -> Result<ParallelStep, A::Error> {
                let full = Full::deserialize(de::value::MapAccessDeserializer::new(map))?;
                Ok(ParallelStep {
                    sync: full.sync,
                    steps: full.steps,
                })
            }
        }
        d.deserialize_any(V)
    }
}

/// `wait`: either `wait: 500` or `wait: { ms: 500 }`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct WaitStep {
    /// Milliseconds.
    pub ms: u64,
}

impl<'de> Deserialize<'de> for WaitStep {
    fn deserialize<D: Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        #[derive(Deserialize)]
        #[serde(deny_unknown_fields)]
        struct Full {
            ms: u64,
        }

        struct V;
        impl<'de> Visitor<'de> for V {
            type Value = WaitStep;

            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str("milliseconds (`wait: 500`) or `wait: { ms: 500 }`")
            }

            fn visit_u64<E: de::Error>(self, ms: u64) -> Result<WaitStep, E> {
                Ok(WaitStep { ms })
            }

            fn visit_i64<E: de::Error>(self, v: i64) -> Result<WaitStep, E> {
                u64::try_from(v)
                    .map(|ms| WaitStep { ms })
                    .map_err(|_| E::custom(format!("wait time {v} ms must not be negative")))
            }

            fn visit_map<A: MapAccess<'de>>(self, map: A) -> Result<WaitStep, A::Error> {
                let full = Full::deserialize(de::value::MapAccessDeserializer::new(map))?;
                Ok(WaitStep { ms: full.ms })
            }
        }
        d.deserialize_any(V)
    }
}

/// What a step does.
#[derive(Debug, Clone, PartialEq)]
pub enum StepKind {
    /// Enable the motor (`F3H 01`).
    Enable(Target),
    /// Disable the motor (`F3H 00`).
    Disable(Target),
    /// Speed mode (`F6H`).
    Speed(SpeedStep),
    /// Relative move (`F4H` / `FDH`).
    MoveRel(MoveStep),
    /// Absolute move (`F5H` / `FEH`).
    MoveAbs(MoveStep),
    /// Pause for a fixed time.
    Wait(WaitStep),
    /// Wait until the motion of the motor has finished.
    WaitComplete(WaitCompleteStep),
    /// Go home (`91H`).
    Home(Target),
    /// Stop the running motion and wait for standstill.
    Stop(StopStep),
    /// Set the current position as zero (`92H`).
    SetZero(Target),
    /// Repeat steps.
    Loop(LoopStep),
    /// Start motions of several motors together (#17).
    Parallel(ParallelStep),
}

/// One step: what it does, plus an optional motor given next to the step name.
#[derive(Debug, Clone, PartialEq)]
pub struct Step {
    /// What the step does.
    pub kind: StepKind,
    /// `motor:` given as a sibling key of the step name.
    pub motor: Option<u16>,
    /// `motor: all` given as a sibling key (only `wait_complete`).
    pub all_motors: bool,
}

impl Step {
    /// `true` if the step addresses all motors (`motor: all`).
    pub fn is_all_motors(&self) -> bool {
        self.all_motors
            || matches!(
                self.kind,
                StepKind::WaitComplete(WaitCompleteStep {
                    motor: Some(MotorSel::All),
                    ..
                })
            )
    }
}

impl StepKind {
    /// The step name as written in the file.
    pub fn name(&self) -> &'static str {
        match self {
            StepKind::Enable(_) => "enable",
            StepKind::Disable(_) => "disable",
            StepKind::Speed(_) => "speed",
            StepKind::MoveRel(_) => "move_rel",
            StepKind::MoveAbs(_) => "move_abs",
            StepKind::Wait(_) => "wait",
            StepKind::WaitComplete(_) => "wait_complete",
            StepKind::Home(_) => "home",
            StepKind::Stop(_) => "stop",
            StepKind::SetZero(_) => "set_zero",
            StepKind::Loop(_) => "loop",
            StepKind::Parallel(_) => "parallel",
        }
    }

    /// The motor ID given inside the parameters (`None` for `motor: all`).
    pub fn inner_motor(&self) -> Option<u16> {
        match self {
            StepKind::Enable(t) | StepKind::Disable(t) | StepKind::Home(t) => t.motor,
            StepKind::SetZero(t) => t.motor,
            StepKind::Speed(s) => s.motor,
            StepKind::MoveRel(m) | StepKind::MoveAbs(m) => m.motor,
            StepKind::WaitComplete(w) => w.motor.and_then(MotorSel::id),
            StepKind::Stop(s) => s.motor,
            StepKind::Wait(_) | StepKind::Loop(_) | StepKind::Parallel(_) => None,
        }
    }

    /// `true` if `motor` (an ID or `all`) is given inside the parameters.
    fn has_inner_motor(&self) -> bool {
        match self {
            StepKind::WaitComplete(w) => w.motor.is_some(),
            other => other.inner_motor().is_some(),
        }
    }
}

fn unknown_step<E: de::Error>(name: &str) -> E {
    let hint = if name.contains(char::is_whitespace) {
        " (a step name followed by more text: missing `:` after the name or `-` before          the next step?)"
    } else {
        ""
    };
    E::custom(format!(
        "unknown step `{name}`{hint}, expected one of: {}",
        STEP_NAMES.join(", ")
    ))
}

/// A bare step name (`- enable`).
fn bare_step<E: de::Error>(name: &str) -> Result<StepKind, E> {
    Ok(match name {
        "enable" => StepKind::Enable(Target::default()),
        "disable" => StepKind::Disable(Target::default()),
        "home" => StepKind::Home(Target::default()),
        "set_zero" => StepKind::SetZero(Target::default()),
        "wait_complete" => StepKind::WaitComplete(WaitCompleteStep::default()),
        "stop" => StepKind::Stop(StopStep::default()),
        "speed" => {
            return Err(E::custom(
                "`speed` needs parameters, e.g. `- speed: { rpm: 300, dir: cw }`",
            ));
        }
        "move_rel" => {
            return Err(E::custom(
                "`move_rel` needs parameters, e.g. `- move_rel: { distance: 90 }`",
            ));
        }
        "move_abs" => {
            return Err(E::custom(
                "`move_abs` needs parameters, e.g. `- move_abs: { position: 0 }`",
            ));
        }
        "wait" => return Err(E::custom("`wait` needs a time, e.g. `- wait: 500` (ms)")),
        "loop" => {
            return Err(E::custom(
                "`loop` needs parameters, e.g. `- loop: { count: 3, steps: [...] }`",
            ));
        }
        "parallel" => {
            return Err(E::custom(
                "`parallel` needs steps, e.g. `- parallel: { steps: [...] }`",
            ));
        }
        other => return Err(unknown_step(other)),
    })
}

/// Parameters of a step given as `name: <value>`; `null` (`- enable:`) is allowed for
/// steps without required parameters.
fn step_value<'de, A: MapAccess<'de>>(name: &str, map: &mut A) -> Result<StepKind, A::Error> {
    fn opt<'de, T: Deserialize<'de> + Default, A: MapAccess<'de>>(
        map: &mut A,
    ) -> Result<T, A::Error> {
        Ok(map.next_value::<Option<T>>()?.unwrap_or_default())
    }
    Ok(match name {
        "enable" => StepKind::Enable(opt(map)?),
        "disable" => StepKind::Disable(opt(map)?),
        "home" => StepKind::Home(opt(map)?),
        "set_zero" => StepKind::SetZero(opt(map)?),
        "wait_complete" => StepKind::WaitComplete(opt(map)?),
        "stop" => StepKind::Stop(opt(map)?),
        "speed" => StepKind::Speed(map.next_value()?),
        "move_rel" => StepKind::MoveRel(map.next_value::<MoveRelRepr>()?.into()),
        "move_abs" => StepKind::MoveAbs(map.next_value::<MoveAbsRepr>()?.into()),
        "wait" => StepKind::Wait(map.next_value()?),
        "loop" => StepKind::Loop(map.next_value()?),
        "parallel" => StepKind::Parallel(map.next_value()?),
        other => {
            map.next_value::<IgnoredAny>()?;
            return Err(unknown_step(other));
        }
    })
}

impl<'de> Deserialize<'de> for Step {
    fn deserialize<D: Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        struct V;
        impl<'de> Visitor<'de> for V {
            type Value = Step;

            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str(
                    "a step: a name such as `enable` or a map such as `move_rel: { distance: 90 }`",
                )
            }

            fn visit_str<E: de::Error>(self, name: &str) -> Result<Step, E> {
                Ok(Step {
                    kind: bare_step(name)?,
                    motor: None,
                    all_motors: false,
                })
            }

            fn visit_map<A: MapAccess<'de>>(self, mut map: A) -> Result<Step, A::Error> {
                let mut kind: Option<StepKind> = None;
                let mut motor: Option<MotorSel> = None;
                while let Some(key) = map.next_key::<String>()? {
                    if key == "motor" {
                        if motor.is_some() {
                            return Err(de::Error::custom("duplicate key `motor`"));
                        }
                        motor = Some(map.next_value()?);
                        continue;
                    }
                    if let Some(k) = &kind {
                        return Err(de::Error::custom(format!(
                            "one step per list entry: found `{key}` after `{}` (start a new \
                             entry with `-`)",
                            k.name()
                        )));
                    }
                    kind = Some(step_value(&key, &mut map)?);
                }
                let kind = kind.ok_or_else(|| {
                    de::Error::custom(format!(
                        "missing step name, expected one of: {}",
                        STEP_NAMES.join(", ")
                    ))
                })?;
                if motor.is_some() && kind.has_inner_motor() {
                    return Err(de::Error::custom(format!(
                        "`motor` is given twice for `{}`",
                        kind.name()
                    )));
                }
                if motor.is_some()
                    && matches!(
                        kind,
                        StepKind::Wait(_) | StepKind::Loop(_) | StepKind::Parallel(_)
                    )
                {
                    return Err(de::Error::custom(format!(
                        "`{}` does not address a motor; remove `motor`",
                        kind.name()
                    )));
                }
                let all_motors = motor == Some(MotorSel::All);
                if all_motors && !matches!(kind, StepKind::WaitComplete(_)) {
                    return Err(de::Error::custom(format!(
                        "`motor: all` is only supported by `wait_complete`, not by `{}`",
                        kind.name()
                    )));
                }
                Ok(Step {
                    kind,
                    motor: motor.and_then(MotorSel::id),
                    all_motors,
                })
            }
        }
        d.deserialize_any(V)
    }
}
