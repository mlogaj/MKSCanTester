//! Demo sequences (#16): YAML file format, validation and the sequence player.
//!
//! No UI here; the Sequences tab (`ui::tabs::sequences`) shows and drives it.
//!
//! * [`format`] – the YAML file format (serde model, documented with an example).
//! * [`compile`] – validation with readable errors (with line numbers) and translation
//!   into a flat [`compile::Program`] with the motor commands already built.
//! * [`player`] – the state machine that runs a program (run / pause / resume / stop /
//!   abort), driven by `tick(now)` and the worker events.
//! * [`BUILTIN`] – the example sequences shipped in `crates/mks-gui/sequences/`.

pub mod compile;
pub mod format;
mod lines;
pub mod player;

pub use compile::{CompileContext, Issue, Program, compile, parse};
pub use player::{Player, PlayerState};

/// A sequence embedded in the binary.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Builtin {
    /// File name, e.g. `back_and_forth.yaml` (also the key for `MKS_GUI_SEQUENCE`).
    pub file: &'static str,
    /// Name shown in the picker.
    pub title: &'static str,
    /// The YAML text.
    pub source: &'static str,
}

/// The built-in example sequences.
pub const BUILTIN: &[Builtin] = &[
    Builtin {
        file: "back_and_forth.yaml",
        title: "Back and forth",
        source: include_str!("../../sequences/back_and_forth.yaml"),
    },
    Builtin {
        file: "stepping_90.yaml",
        title: "90-degree stepping",
        source: include_str!("../../sequences/stepping_90.yaml"),
    },
    Builtin {
        file: "speed_ramp.yaml",
        title: "Speed ramp",
        source: include_str!("../../sequences/speed_ramp.yaml"),
    },
    Builtin {
        file: "sine_speed.yaml",
        title: "Sine speed profile",
        source: include_str!("../../sequences/sine_speed.yaml"),
    },
    Builtin {
        file: "homing_demo.yaml",
        title: "Homing demo",
        source: include_str!("../../sequences/homing_demo.yaml"),
    },
    Builtin {
        file: "two_motors.yaml",
        title: "Two motors",
        source: include_str!("../../sequences/two_motors.yaml"),
    },
];

/// Finds a built-in sequence by file name, with or without `.yaml`.
pub fn builtin(name: &str) -> Option<&'static Builtin> {
    let name = name.trim();
    BUILTIN
        .iter()
        .find(|b| b.file == name || b.file.strip_suffix(".yaml") == Some(name))
}

#[cfg(test)]
mod tests {
    use mks_protocol::Microstep;

    use super::*;
    use crate::motion::SpeedLimit;

    #[test]
    fn all_builtins_are_valid() {
        let ctx = CompileContext {
            default_motor: 1,
            microstep: Microstep::DEFAULT,
            limit: SpeedLimit::new(crate::motion::DEFAULT_SOFT_LIMIT_RPM),
        };
        for b in BUILTIN {
            let p = compile(b.source, &ctx).unwrap_or_else(|e| panic!("{}: {:?}", b.file, e));
            assert_eq!(p.name, b.title, "{}", b.file);
            assert!(!p.description.is_empty());
            let expected: &[u16] = if b.file == "two_motors.yaml" {
                &[1, 2]
            } else {
                &[1]
            };
            assert_eq!(p.motors, expected, "{}", b.file);
        }
        assert_eq!(
            builtin("speed_ramp").map(|b| b.file),
            Some("speed_ramp.yaml")
        );
        assert!(builtin("nope").is_none());
    }
}
