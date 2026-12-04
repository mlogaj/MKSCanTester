//! Validation of a parsed sequence and translation into a flat [`Program`].
//!
//! Motion commands are built with the existing helpers: speed mode with
//! [`crate::motion::speed_mode`], moves with the Position tab's
//! [`model::plan`](crate::ui::tabs::position::model::plan) (unit conversion and the
//! raw range checks of the manual). The soft speed limit is a hard error here: a
//! sequence that asks for more than the limit is rejected instead of silently running
//! slower.

use std::fmt;
use std::time::Duration;

use mks_protocol::{Command, Direction, MAX_SPEED_RPM, Microstep};

use super::format::{
    Defaults, MoveMode, MoveStep, ParallelStep, SequenceFile, Step, StepKind, Unit,
};
use super::lines::{LineMap, Seg};
use crate::motion::{self, Rotation, SpeedLimit};
use crate::settings::MAX_MOTOR_ID;
use crate::telemetry::PositionUnit;
use crate::ui::tabs::position::model::{self, MoveKind, MoveSpec, Reference};

/// Move speed when neither the step nor `defaults` give one (rpm).
pub const DEFAULT_SPEED_RPM: u16 = 300;
/// Acceleration when neither the step nor `defaults` give one.
pub const DEFAULT_ACC: u8 = 200;
/// Default timeout of `wait_complete`.
pub const DEFAULT_WAIT_COMPLETE_TIMEOUT: Duration = Duration::from_secs(30);
/// Default timeout of `stop` (waiting for standstill).
pub const DEFAULT_STOP_TIMEOUT: Duration = Duration::from_secs(10);
/// Highest `loop.count`.
pub const MAX_LOOP_COUNT: u32 = 10_000;
/// Longest `wait` and timeout (one hour).
pub const MAX_WAIT_MS: u64 = 3_600_000;
/// Most entries of the flattened program.
pub const MAX_PROGRAM_STEPS: usize = 10_000;

/// A problem found in a sequence file.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Issue {
    /// 1-based line, if known.
    pub line: Option<usize>,
    /// What is wrong.
    pub message: String,
}

impl fmt::Display for Issue {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.line {
            Some(line) => write!(f, "line {line}: {}", self.message),
            None => f.write_str(&self.message),
        }
    }
}

/// What the program needs from the application.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CompileContext {
    /// Motor of steps without `motor` (the selected motor), unless `defaults.motor`.
    pub default_motor: u16,
    /// Microstep for pulse conversions.
    pub microstep: Microstep,
    /// Soft speed limit.
    pub limit: SpeedLimit,
}

/// One executable step with its command already built.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Action {
    /// `F3H`: enable (`true`) or disable.
    Enable {
        /// Target motor.
        motor: u16,
        /// Enable or disable.
        on: bool,
    },
    /// `F6H` speed mode.
    Speed {
        /// Target motor.
        motor: u16,
        /// The command.
        command: Command,
    },
    /// Position move (`F4H`/`F5H`/`FDH`/`FEH`).
    Move {
        /// Target motor.
        motor: u16,
        /// The command.
        command: Command,
    },
    /// Fixed pause.
    Wait {
        /// How long.
        duration: Duration,
    },
    /// Wait for the motion of `motor` to finish.
    WaitComplete {
        /// Target motor.
        motor: u16,
        /// Give up after this time.
        timeout: Duration,
    },
    /// Wait for the motions of all motors the sequence started to finish
    /// (`wait_complete: { motor: all }`, #17).
    WaitCompleteAll {
        /// Give up after this time.
        timeout: Duration,
    },
    /// Go home (`91H`).
    Home {
        /// Target motor.
        motor: u16,
    },
    /// Stop the running motion with `acc` and wait for standstill.
    Stop {
        /// Target motor.
        motor: u16,
        /// Deceleration parameter.
        acc: u8,
        /// Give up after this time.
        timeout: Duration,
    },
    /// Set the current position as zero (`92H`).
    SetZero {
        /// Target motor.
        motor: u16,
    },
}

impl Action {
    /// The motor the action addresses.
    pub fn motor(&self) -> Option<u16> {
        match *self {
            Action::Enable { motor, .. }
            | Action::Speed { motor, .. }
            | Action::Move { motor, .. }
            | Action::WaitComplete { motor, .. }
            | Action::Home { motor }
            | Action::Stop { motor, .. }
            | Action::SetZero { motor } => Some(motor),
            Action::Wait { .. } | Action::WaitCompleteAll { .. } => None,
        }
    }
}

/// An entry of the flattened program.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Op {
    /// Execute an action.
    Action(Action),
    /// Start of a loop; `end` is the index of the matching [`Op::LoopEnd`].
    LoopStart {
        /// Number of iterations.
        count: u32,
        /// Index of the matching end.
        end: usize,
    },
    /// End of a loop; `start` is the index of the matching [`Op::LoopStart`].
    LoopEnd {
        /// Index of the matching start.
        start: usize,
    },
    /// Start of a `parallel` group (#17): the entries up to (excluding) `end` are
    /// [`Action::Move`] / [`Action::Speed`] of different motors, started together. The
    /// player executes them as one step and continues at `end`.
    Parallel {
        /// Synchronized start with `4AH`/`4BH`; otherwise back to back.
        sync: bool,
        /// Index after the last member.
        end: usize,
    },
}

/// An entry of the program with what the UI shows for it.
#[derive(Debug, Clone, PartialEq)]
pub struct ProgramStep {
    /// What to do.
    pub op: Op,
    /// Short description, e.g. `move_rel +90 deg @ 300 rpm, acc 240`.
    pub label: String,
    /// Line in the source.
    pub line: Option<usize>,
    /// Loop nesting depth (for indentation).
    pub depth: usize,
}

/// A validated sequence, ready for the [`super::player::Player`].
#[derive(Debug, Clone, PartialEq)]
pub struct Program {
    /// Name from the file.
    pub name: String,
    /// Description from the file.
    pub description: String,
    /// Flattened steps; loops are [`Op::LoopStart`] … [`Op::LoopEnd`].
    pub steps: Vec<ProgramStep>,
    /// All motors addressed, sorted.
    pub motors: Vec<u16>,
    /// Deceleration used when the player stops the motors (default `acc`).
    pub stop_acc: u8,
}

impl Program {
    /// Number of actions (without loop markers).
    pub fn action_count(&self) -> usize {
        self.steps
            .iter()
            .filter(|s| matches!(s.op, Op::Action(_)))
            .count()
    }
}

/// Parses the YAML text (types and structure only).
pub fn parse(source: &str) -> Result<SequenceFile, Issue> {
    serde_yaml_ng::from_str::<SequenceFile>(source).map_err(|e| {
        let text = e.to_string();
        // The location is reported separately.
        let message = match text.rfind(" at line ") {
            Some(i) if e.location().is_some() => text[..i].to_owned(),
            _ => text,
        };
        Issue {
            line: e.location().map(|l| l.line()),
            message,
        }
    })
}

/// Parses and validates `source` and builds the program.
pub fn compile(source: &str, ctx: &CompileContext) -> Result<Program, Vec<Issue>> {
    let file = parse(source).map_err(|e| vec![e])?;
    let lines = LineMap::scan(source);
    let mut c = Compiler {
        ctx,
        defaults: file.defaults,
        lines: &lines,
        steps: Vec::new(),
        issues: Vec::new(),
        motors: Vec::new(),
    };
    c.check_defaults();
    if file.name.trim().is_empty() {
        c.issue(
            &[Seg::Key("name".into())],
            "`name` must not be empty".into(),
        );
    }
    if file.steps.is_empty() {
        c.issue(
            &[Seg::Key("steps".into())],
            "the sequence has no steps".into(),
        );
    }
    let base = vec![Seg::Key("steps".into())];
    c.steps_list(&file.steps, &base, 0);
    if c.steps.len() > MAX_PROGRAM_STEPS {
        c.issue(
            &base,
            format!(
                "too many steps ({}, at most {MAX_PROGRAM_STEPS})",
                c.steps.len()
            ),
        );
    }
    if !c.issues.is_empty() {
        return Err(c.issues);
    }
    let mut motors = c.motors;
    motors.sort_unstable();
    motors.dedup();
    Ok(Program {
        name: file.name,
        description: file.description.trim().to_owned(),
        steps: c.steps,
        motors,
        stop_acc: file.defaults.acc.unwrap_or(DEFAULT_ACC),
    })
}

struct Compiler<'a> {
    ctx: &'a CompileContext,
    defaults: Defaults,
    lines: &'a LineMap,
    steps: Vec<ProgramStep>,
    issues: Vec<Issue>,
    motors: Vec<u16>,
}

fn with(path: &[Seg], more: &[&str]) -> Vec<Seg> {
    let mut p = path.to_vec();
    p.extend(more.iter().map(|k| Seg::Key((*k).to_owned())));
    p
}

fn signed(v: f64) -> String {
    if v > 0.0 {
        format!("+{v}")
    } else {
        format!("{v}")
    }
}

fn unit_label(u: Unit) -> &'static str {
    PositionUnit::from(u).label()
}

impl Compiler<'_> {
    fn issue(&mut self, path: &[Seg], message: String) {
        self.issues.push(Issue {
            line: self.lines.line(path),
            message,
        });
    }

    fn check_defaults(&mut self) {
        let path = [Seg::Key("defaults".into())];
        if let Some(speed) = self.defaults.speed {
            self.check_speed(speed, &with(&path, &["speed"]), "defaults.speed");
        }
        if let Some(motor) = self.defaults.motor {
            self.check_motor(motor, &with(&path, &["motor"]));
        }
    }

    /// `true` if valid.
    fn check_speed(&mut self, rpm: u16, path: &[Seg], what: &str) -> bool {
        if rpm == 0 || rpm > MAX_SPEED_RPM {
            self.issue(
                path,
                format!(
                    "{what}: {rpm} rpm is out of range (1..={MAX_SPEED_RPM}; use `stop` to stop)"
                ),
            );
            false
        } else if rpm > self.ctx.limit.max_rpm() {
            self.issue(
                path,
                format!(
                    "{what}: {rpm} rpm exceeds the soft speed limit of {} rpm",
                    self.ctx.limit.max_rpm()
                ),
            );
            false
        } else {
            true
        }
    }

    fn check_motor(&mut self, motor: u16, path: &[Seg]) -> bool {
        if (1..=MAX_MOTOR_ID).contains(&motor) {
            true
        } else {
            self.issue(
                path,
                format!("motor {motor} is invalid (1..={MAX_MOTOR_ID})"),
            );
            false
        }
    }

    fn check_ms(&mut self, ms: u64, path: &[Seg], what: &str) -> Duration {
        if ms > MAX_WAIT_MS {
            self.issue(
                path,
                format!("{what}: {ms} ms is too long (at most {MAX_WAIT_MS} ms)"),
            );
        }
        Duration::from_millis(ms)
    }

    fn steps_list(&mut self, steps: &[Step], path: &[Seg], depth: usize) {
        for (i, step) in steps.iter().enumerate() {
            let mut p = path.to_vec();
            p.push(Seg::Index(i));
            self.step(step, &p, depth);
        }
    }

    fn push(&mut self, op: Op, label: String, path: &[Seg], depth: usize) {
        self.steps.push(ProgramStep {
            op,
            label,
            line: self.lines.line(path),
            depth,
        });
    }

    /// Resolves the motor of a step and adds a `[motor N]` suffix for the label when it
    /// is not the selected motor.
    fn motor(&mut self, step: &Step, path: &[Seg]) -> (u16, String) {
        let given = step.motor.or(step.kind.inner_motor());
        let motor = given
            .or(self.defaults.motor)
            .unwrap_or(self.ctx.default_motor);
        let mpath = if step.motor.is_some() {
            with(path, &["motor"])
        } else {
            with(path, &[step.kind.name(), "motor"])
        };
        if given.is_some() {
            self.check_motor(motor, &mpath);
        }
        self.motors.push(motor);
        let suffix = if motor == self.ctx.default_motor {
            String::new()
        } else {
            format!(" [motor {motor}]")
        };
        (motor, suffix)
    }

    fn step(&mut self, step: &Step, path: &[Seg], depth: usize) {
        let name = step.kind.name();
        let field = |f: &str| with(path, &[name, f]);
        let default_acc = self.defaults.acc.unwrap_or(DEFAULT_ACC);
        match &step.kind {
            StepKind::Enable(_) | StepKind::Disable(_) => {
                let (motor, sfx) = self.motor(step, path);
                let on = matches!(step.kind, StepKind::Enable(_));
                let op = Op::Action(Action::Enable { motor, on });
                self.push(op, format!("{name}{sfx}"), path, depth);
            }
            StepKind::Home(_) => {
                let (motor, sfx) = self.motor(step, path);
                self.push(
                    Op::Action(Action::Home { motor }),
                    format!("home{sfx}"),
                    path,
                    depth,
                );
            }
            StepKind::SetZero(_) => {
                let (motor, sfx) = self.motor(step, path);
                self.push(
                    Op::Action(Action::SetZero { motor }),
                    format!("set_zero{sfx}"),
                    path,
                    depth,
                );
            }
            StepKind::Speed(s) => {
                let (motor, sfx) = self.motor(step, path);
                self.check_speed(s.rpm, &field("rpm"), "speed.rpm");
                let acc = s.acc.unwrap_or(default_acc);
                let dir: Direction = match s.dir {
                    super::format::Dir::Cw => Direction::Cw,
                    super::format::Dir::Ccw => Direction::Ccw,
                };
                let command = motion::speed_mode(dir, s.rpm, acc, self.ctx.limit);
                self.push(
                    Op::Action(Action::Speed { motor, command }),
                    format!(
                        "speed {} {} rpm, acc {acc}{sfx}",
                        Rotation::from(dir).label(),
                        s.rpm
                    ),
                    path,
                    depth,
                );
            }
            StepKind::MoveRel(m) | StepKind::MoveAbs(m) => {
                let reference = if matches!(step.kind, StepKind::MoveRel(_)) {
                    Reference::Relative
                } else {
                    Reference::Absolute
                };
                self.move_step(step, m, reference, path, depth);
            }
            StepKind::Wait(w) => {
                let duration = self.check_ms(w.ms, &with(path, &[name]), "wait");
                self.push(
                    Op::Action(Action::Wait { duration }),
                    format!("wait {} ms", w.ms),
                    path,
                    depth,
                );
            }
            StepKind::WaitComplete(w) if step.is_all_motors() => {
                let timeout = self.wait_complete_timeout(w.timeout_ms, &field("timeout_ms"));
                self.push(
                    Op::Action(Action::WaitCompleteAll { timeout }),
                    format!(
                        "wait_complete all motors (timeout {:.1} s)",
                        timeout.as_secs_f64()
                    ),
                    path,
                    depth,
                );
            }
            StepKind::WaitComplete(w) => {
                let (motor, sfx) = self.motor(step, path);
                let timeout = self.wait_complete_timeout(w.timeout_ms, &field("timeout_ms"));
                self.push(
                    Op::Action(Action::WaitComplete { motor, timeout }),
                    format!(
                        "wait_complete (timeout {:.1} s){sfx}",
                        timeout.as_secs_f64()
                    ),
                    path,
                    depth,
                );
            }
            StepKind::Parallel(par) => self.parallel(par, path, depth),
            StepKind::Stop(s) => {
                let (motor, sfx) = self.motor(step, path);
                let acc = s.acc.unwrap_or(default_acc);
                let timeout = match s.timeout_ms {
                    Some(ms) => self.check_ms(ms, &field("timeout_ms"), "stop.timeout_ms"),
                    None => DEFAULT_STOP_TIMEOUT,
                };
                self.push(
                    Op::Action(Action::Stop {
                        motor,
                        acc,
                        timeout,
                    }),
                    format!("stop, acc {acc}{sfx}"),
                    path,
                    depth,
                );
            }
            StepKind::Loop(l) => {
                if l.count == 0 || l.count > MAX_LOOP_COUNT {
                    self.issue(
                        &field("count"),
                        format!(
                            "loop.count {} is out of range (1..={MAX_LOOP_COUNT})",
                            l.count
                        ),
                    );
                }
                if l.steps.is_empty() {
                    self.issue(&field("steps"), "loop has no steps".into());
                }
                let start = self.steps.len();
                self.push(
                    Op::LoopStart {
                        count: l.count,
                        end: 0,
                    },
                    format!("loop {} times", l.count),
                    path,
                    depth,
                );
                self.steps_list(&l.steps, &field("steps"), depth + 1);
                let end = self.steps.len();
                self.push(Op::LoopEnd { start }, "end loop".into(), path, depth);
                self.steps[start].op = Op::LoopStart {
                    count: l.count,
                    end,
                };
            }
        }
    }

    fn wait_complete_timeout(&mut self, timeout_ms: Option<u64>, path: &[Seg]) -> Duration {
        match timeout_ms {
            Some(0) => {
                self.issue(path, "wait_complete.timeout_ms must be > 0".into());
                Duration::ZERO
            }
            Some(ms) => self.check_ms(ms, path, "wait_complete.timeout_ms"),
            None => DEFAULT_WAIT_COMPLETE_TIMEOUT,
        }
    }

    /// `parallel`: an [`Op::Parallel`] followed by its motions (see there).
    fn parallel(&mut self, par: &ParallelStep, path: &[Seg], depth: usize) {
        let steps_path = with(path, &["parallel", "steps"]);
        if par.steps.is_empty() {
            self.issue(&steps_path, "parallel has no steps".into());
        }
        let start = self.steps.len();
        let label = if par.sync {
            "parallel, synchronized start (4AH/4BH)"
        } else {
            "parallel, back to back"
        };
        self.push(
            Op::Parallel {
                sync: par.sync,
                end: 0,
            },
            label.into(),
            path,
            depth,
        );
        let mut motors: Vec<u16> = Vec::new();
        for (i, step) in par.steps.iter().enumerate() {
            let mut p = steps_path.clone();
            p.push(Seg::Index(i));
            if !matches!(
                step.kind,
                StepKind::MoveRel(_) | StepKind::MoveAbs(_) | StepKind::Speed(_)
            ) {
                self.issue(
                    &p,
                    format!(
                        "`{}` is not allowed in `parallel` (only move_rel, move_abs, speed)",
                        step.kind.name()
                    ),
                );
                continue;
            }
            let before = self.steps.len();
            self.step(step, &p, depth + 1);
            // The motor of the member (if it compiled).
            let motor = self.steps[before..].iter().find_map(|s| match s.op {
                Op::Action(a) => a.motor(),
                _ => None,
            });
            if let Some(motor) = motor {
                if motors.contains(&motor) {
                    self.issue(
                        &p,
                        format!("motor {motor} appears twice in `parallel` (one motion per motor)"),
                    );
                }
                motors.push(motor);
            }
        }
        let end = self.steps.len();
        self.steps[start].op = Op::Parallel {
            sync: par.sync,
            end,
        };
    }

    fn move_step(
        &mut self,
        step: &Step,
        m: &MoveStep,
        reference: Reference,
        path: &[Seg],
        depth: usize,
    ) {
        let name = step.kind.name();
        let (motor, sfx) = self.motor(step, path);
        let speed = m.speed.or(self.defaults.speed).unwrap_or(DEFAULT_SPEED_RPM);
        let speed_ok = if m.speed.is_none() && self.defaults.speed.is_some() {
            // `defaults.speed` was checked (and reported) already.
            speed != 0 && speed <= self.ctx.limit.max_rpm()
        } else {
            self.check_speed(speed, &with(path, &[name, "speed"]), name)
        };
        let unit = m.unit.or(self.defaults.unit).unwrap_or(Unit::Degrees);
        let kind = match m.mode.or(self.defaults.mode).unwrap_or(MoveMode::Axis) {
            MoveMode::Axis => MoveKind::Axis,
            MoveMode::Pulses => MoveKind::Pulses,
        };
        let acc = m.acc.or(self.defaults.acc).unwrap_or(DEFAULT_ACC);
        let spec = MoveSpec {
            kind,
            reference,
            unit: unit.into(),
            value: m.distance,
            speed,
            acc,
        };
        let target = if reference == Reference::Relative {
            "distance"
        } else {
            "position"
        };
        let planned = match model::plan(&spec, self.ctx.microstep) {
            Ok(p) => p,
            Err(e) => {
                // Speed errors were reported above.
                if speed_ok && !matches!(e, model::PlanError::Speed(_)) {
                    self.issue(&with(path, &[name, target]), format!("{name}: {e}"));
                }
                return;
            }
        };
        let value = if reference == Reference::Relative {
            signed(m.distance)
        } else {
            format!("{}", m.distance)
        };
        let family = match kind {
            MoveKind::Axis => "",
            MoveKind::Pulses => " (pulses)",
        };
        self.push(
            Op::Action(Action::Move {
                motor,
                command: planned.command,
            }),
            format!(
                "{name} {value} {} @ {speed} rpm, acc {acc}{family}{sfx}",
                unit_label(unit)
            ),
            path,
            depth,
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ctx() -> CompileContext {
        CompileContext {
            default_motor: 1,
            microstep: Microstep::DEFAULT,
            limit: SpeedLimit::new(1000),
        }
    }

    fn errors(src: &str) -> Vec<Issue> {
        compile(src, &ctx()).expect_err("invalid")
    }

    #[test]
    fn full_example_compiles() {
        let src = r#"
name: Demo
description: all steps
defaults:
  speed: 400
  acc: 240
  unit: rev
steps:
  - enable
  - enable: { motor: 2 }
  - set_zero
  - speed: { rpm: 200, dir: ccw }
  - wait: 100
  - wait: { ms: 50 }
  - stop: { acc: 0 }
  - loop:
      count: 3
      steps:
        - move_rel: { distance: 0.25, speed: 600 }
        - wait_complete: { timeout_ms: 2000 }
  - move_abs: { position: 90, unit: deg, mode: pulses }
    motor: 2
  - home
  - wait_complete
  - disable
"#;
        let p = compile(src, &ctx()).expect("valid");
        assert_eq!(p.name, "Demo");
        assert_eq!(p.motors, vec![1, 2]);
        assert_eq!(p.stop_acc, 240);
        assert_eq!(p.steps.len(), 15);
        assert_eq!(p.action_count(), 13);
        assert_eq!(p.steps[0].line, Some(9));
        assert_eq!(p.steps[1].label, "enable [motor 2]");
        assert_eq!(
            p.steps[3].op,
            Op::Action(Action::Speed {
                motor: 1,
                command: Command::SpeedMode {
                    dir: Direction::Ccw,
                    speed: 200,
                    acc: 240,
                    run_time: None
                }
            })
        );
        assert_eq!(p.steps[7].op, Op::LoopStart { count: 3, end: 10 });
        assert_eq!(p.steps[10].op, Op::LoopEnd { start: 7 });
        assert_eq!(p.steps[8].depth, 1);
        assert_eq!(
            p.steps[8].op,
            Op::Action(Action::Move {
                motor: 1,
                command: Command::MoveRelativeAxis {
                    speed: 600,
                    acc: 240,
                    delta: 0x1000
                }
            })
        );
        assert_eq!(p.steps[8].line, Some(19));
        assert_eq!(
            p.steps[11].op,
            Op::Action(Action::Move {
                motor: 2,
                command: Command::MoveAbsolutePulses {
                    speed: 400,
                    acc: 240,
                    position: 800
                }
            })
        );
        assert_eq!(
            p.steps[6].op,
            Op::Action(Action::Stop {
                motor: 1,
                acc: 0,
                timeout: DEFAULT_STOP_TIMEOUT
            })
        );
    }

    #[test]
    fn syntax_and_type_errors_have_lines() {
        let e = errors("name: x\nsteps:\n  - enable\n  - speed: { rpm: 300\n");
        assert_eq!(e.len(), 1);
        assert!(e[0].line.is_some(), "{e:?}");

        let e = errors("name: x\nsteps:\n  - enable\n  - jump: { height: 3 }\n");
        assert_eq!(e[0].line, Some(4), "{e:?}");
        assert!(e[0].message.contains("unknown step `jump`"), "{e:?}");

        let e = errors("name: x\nsteps:\n  - enable\n  - speed:\n      rpm: 300\n      acc: 999\n");
        assert_eq!(e[0].line, Some(6), "{e:?}");

        let e = errors("name: x\nsteps:\n  - move_rel: { distance: 90, sped: 3 }\n");
        assert_eq!(e[0].line, Some(3), "{e:?}");
        assert!(e[0].message.contains("unknown field `sped`"), "{e:?}");

        let e = errors("name: x\nsteps:\n  - speed\n");
        assert!(e[0].message.contains("needs parameters"), "{e:?}");
        assert_eq!(e[0].line, Some(3), "{e:?}");

        let e = errors("name: x\nsteps:\n  - speed: { rpm: 5 }\n    wait: 3\n");
        assert!(e[0].message.contains("one step per list entry"), "{e:?}");
        assert_eq!(e[0].line, Some(3), "{e:?}");
        let e = errors("name: x\nsteps:\n  - enable\n    wait: 3\n");
        assert!(e[0].message.contains("missing `:`"), "{e:?}");

        let e = errors("steps: []\n");
        assert!(e[0].message.contains("missing field `name`"), "{e:?}");
        assert_eq!(e[0].to_string().matches("line").count(), 1, "{}", e[0]);
    }

    #[test]
    fn semantic_errors_have_lines() {
        let src = "name: x\nsteps:\n  - enable\n  - loop:\n      count: 2\n      steps:\n        - wait: 10\n        - speed: { rpm: 1500 }\n  - move_rel: { distance: 0.001, unit: deg }\n  - loop: { count: 0, steps: [] }\n  - home: { motor: 4000 }\n";
        let e = errors(src);
        let texts: Vec<String> = e.iter().map(Issue::to_string).collect();
        assert_eq!(e.len(), 5, "{texts:#?}");
        assert!(texts[0].starts_with("line 8:") && texts[0].contains("soft speed limit of 1000"));
        assert!(texts[1].starts_with("line 9:") && texts[1].contains("rounds to 0"));
        assert!(texts[2].starts_with("line 10:") && texts[2].contains("count 0"));
        assert!(texts[3].starts_with("line 10:") && texts[3].contains("no steps"));
        assert!(texts[4].starts_with("line 11:") && texts[4].contains("motor 4000"));
    }

    #[test]
    fn move_range_uses_the_position_model() {
        let e = errors("name: x\nsteps:\n  - move_abs: { position: 600, unit: rev }\n");
        assert_eq!(e[0].line, Some(3));
        assert!(e[0].message.contains("out of range"), "{e:?}");
        let e = errors("name: x\ndefaults: { speed: 0 }\nsteps:\n  - wait: 1\n");
        assert_eq!(e[0].line, Some(2));
        assert!(e[0].message.contains("out of range"), "{e:?}");
        let e = errors("name: ' '\nsteps:\n  - wait: 1\n  - stop: { motor: 0 }\n");
        assert_eq!(e.len(), 2, "{e:?}");
        assert_eq!(e[1].line, Some(4));
    }

    #[test]
    fn parallel_and_wait_all() {
        let src = "name: x\nsteps:\n  - parallel:\n      steps:\n        - move_rel: { distance: 90, motor: 1 }\n        - speed: { rpm: 100, motor: 2 }\n  - wait_complete: { motor: all }\n  - parallel: [ { move_abs: { position: 0, motor: 2 } } ]\n  - wait_complete:\n    motor: all\n";
        let p = compile(src, &ctx()).expect("valid");
        assert_eq!(p.motors, vec![1, 2]);
        assert_eq!(p.steps[0].op, Op::Parallel { sync: true, end: 3 });
        assert_eq!(p.steps[1].depth, 1);
        assert!(matches!(
            p.steps[2].op,
            Op::Action(Action::Speed { motor: 2, .. })
        ));
        assert_eq!(
            p.steps[3].op,
            Op::Action(Action::WaitCompleteAll {
                timeout: DEFAULT_WAIT_COMPLETE_TIMEOUT
            })
        );
        assert_eq!(p.steps[4].op, Op::Parallel { sync: true, end: 6 });
        assert!(matches!(
            p.steps[6].op,
            Op::Action(Action::WaitCompleteAll { .. })
        ));
        let p = compile(
            "name: x\nsteps:\n  - parallel: { sync: false, steps: [ { speed: { rpm: 5 } } ] }\n",
            &ctx(),
        )
        .expect("valid");
        assert_eq!(
            p.steps[0].op,
            Op::Parallel {
                sync: false,
                end: 2
            }
        );
    }

    #[test]
    fn parallel_errors() {
        let e = errors(
            "name: x\nsteps:\n  - parallel:\n      steps:\n        - move_rel: { distance: 90, motor: 2 }\n        - home\n        - speed: { rpm: 100, motor: 2 }\n",
        );
        assert_eq!(e.len(), 2, "{e:?}");
        assert!(e[0].message.contains("`home` is not allowed"), "{e:?}");
        assert_eq!(e[0].line, Some(6));
        assert!(e[1].message.contains("motor 2 appears twice"), "{e:?}");
        assert_eq!(e[1].line, Some(7));
        let e = errors("name: x\nsteps:\n  - parallel: { steps: [] }\n");
        assert!(e[0].message.contains("no steps"), "{e:?}");
        let e = errors("name: x\nsteps:\n  - home: { motor: all }\n");
        assert!(e[0].message.contains("invalid type"), "{e:?}");
        let e = errors("name: x\nsteps:\n  - home:\n    motor: all\n");
        assert!(
            e[0].message.contains("only supported by `wait_complete`"),
            "{e:?}"
        );
        let e = errors("name: x\nsteps:\n  - wait_complete: { motor: everything }\n");
        assert!(e[0].message.contains("motor ID or `all`"), "{e:?}");
        let e = errors(
            "name: x\nsteps:\n  - parallel: { steps: [ { speed: { rpm: 5 } } ] }\n    motor: 2\n",
        );
        assert!(e[0].message.contains("does not address a motor"), "{e:?}");
    }

    #[test]
    fn sibling_motor_and_defaults() {
        let src = "name: x\ndefaults: { motor: 2 }\nsteps:\n  - enable\n  - home:\n    motor: 3\n  - wait: 5\n";
        let p = compile(src, &ctx()).expect("valid");
        assert_eq!(
            p.steps[0].op,
            Op::Action(Action::Enable { motor: 2, on: true })
        );
        assert_eq!(p.steps[1].op, Op::Action(Action::Home { motor: 3 }));
        assert_eq!(p.motors, vec![2, 3]);
        let e = errors("name: x\nsteps:\n  - home: { motor: 2 }\n    motor: 3\n");
        assert!(e[0].message.contains("twice"), "{e:?}");
        let e = errors("name: x\nsteps:\n  - wait: 5\n    motor: 3\n");
        assert!(e[0].message.contains("does not address a motor"), "{e:?}");
    }
}
