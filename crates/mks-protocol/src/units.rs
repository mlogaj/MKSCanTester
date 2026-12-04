//! Unit conversions between pulses, encoder counts, degrees and revolutions.
//!
//! * Pulses (`33H`, `FDH`, `FEH`) depend on the microstep setting:
//!   `pulses per revolution = 200 full steps × microstep` (3200 at the default 16).
//! * Encoder / coordinate values (`30H`, `31H`, `35H`, `F4H`, `F5H`) use a 14-bit
//!   encoder: `0x4000` = 16384 counts per revolution (manual 1.11.2).
//! * The angle error (`39H`) uses 51200 counts per revolution (manual 5.1.6).
//!
//! Float → integer conversions round to the nearest integer and saturate at the
//! integer range (NaN maps to 0).

use crate::types::Microstep;

/// Full steps per revolution of a 1.8° stepper motor.
pub const FULL_STEPS_PER_REV: u32 = 200;
/// Encoder counts per revolution (`0x4000`, manual 1.11.2).
pub const ENCODER_COUNTS_PER_REV: i64 = 0x4000;
/// Angle-error counts per revolution (manual 5.1.6).
pub const ANGLE_ERROR_COUNTS_PER_REV: i64 = 51_200;

/// Pulses per revolution for the given microstep setting (e.g. 3200 for 16).
pub fn pulses_per_rev(microstep: Microstep) -> u32 {
    FULL_STEPS_PER_REV * u32::from(microstep.get())
}

/// Converts pulses to revolutions.
pub fn pulses_to_revs(pulses: i64, microstep: Microstep) -> f64 {
    pulses as f64 / f64::from(pulses_per_rev(microstep))
}

/// Converts revolutions to pulses (rounded).
pub fn revs_to_pulses(revs: f64, microstep: Microstep) -> i64 {
    (revs * f64::from(pulses_per_rev(microstep))).round() as i64
}

/// Converts pulses to degrees.
pub fn pulses_to_degrees(pulses: i64, microstep: Microstep) -> f64 {
    pulses_to_revs(pulses, microstep) * 360.0
}

/// Converts degrees to pulses (rounded).
pub fn degrees_to_pulses(degrees: f64, microstep: Microstep) -> i64 {
    revs_to_pulses(degrees / 360.0, microstep)
}

/// Converts encoder counts (coordinates) to revolutions.
pub fn encoder_to_revs(counts: i64) -> f64 {
    counts as f64 / ENCODER_COUNTS_PER_REV as f64
}

/// Converts revolutions to encoder counts (rounded).
pub fn revs_to_encoder(revs: f64) -> i64 {
    (revs * ENCODER_COUNTS_PER_REV as f64).round() as i64
}

/// Converts encoder counts (coordinates) to degrees.
pub fn encoder_to_degrees(counts: i64) -> f64 {
    encoder_to_revs(counts) * 360.0
}

/// Converts degrees to encoder counts (rounded).
pub fn degrees_to_encoder(degrees: f64) -> i64 {
    revs_to_encoder(degrees / 360.0)
}

/// Converts pulses to encoder counts (rounded) for the given microstep.
pub fn pulses_to_encoder(pulses: i64, microstep: Microstep) -> i64 {
    revs_to_encoder(pulses_to_revs(pulses, microstep))
}

/// Converts encoder counts to pulses (rounded) for the given microstep.
pub fn encoder_to_pulses(counts: i64, microstep: Microstep) -> i64 {
    revs_to_pulses(encoder_to_revs(counts), microstep)
}

/// Combines the `30H` carry/value pair into a single multi-turn encoder count
/// (`carry * 0x4000 + value`).
pub fn encoder_carry_to_counts(carry: i32, value: u16) -> i64 {
    i64::from(carry) * ENCODER_COUNTS_PER_REV + i64::from(value)
}

/// Converts an angle error (`39H`) to degrees.
pub fn angle_error_to_degrees(error: i32) -> f64 {
    f64::from(error) * 360.0 / ANGLE_ERROR_COUNTS_PER_REV as f64
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ms(v: u16) -> Microstep {
        Microstep::new(v).expect("valid microstep")
    }

    #[test]
    fn manual_examples() {
        // Manual 1.11.2: 3200 pulses/rev at 16 microsteps; 10 revs = 0x7D00 pulses.
        assert_eq!(pulses_per_rev(ms(16)), 3200);
        assert_eq!(revs_to_pulses(10.0, ms(16)), 0x7D00);
        // Manual 11.1.1: 0xFA00 pulses = 20 revolutions at 16 microsteps.
        assert_eq!(pulses_to_revs(0xFA00, ms(16)), 20.0);
        // One revolution = 0x4000 encoder counts.
        assert_eq!(revs_to_encoder(1.0), 0x4000);
        assert_eq!(encoder_to_degrees(0x2000), 180.0);
        // Manual 5.1.6: 1 degree of angle error = 142.22 counts.
        assert!((angle_error_to_degrees(51_200) - 360.0).abs() < 1e-9);
    }

    #[test]
    fn conversions_round_trip() {
        assert_eq!(degrees_to_pulses(90.0, ms(16)), 800);
        assert_eq!(pulses_to_degrees(-800, ms(16)), -90.0);
        assert_eq!(degrees_to_encoder(-360.0), -0x4000);
        assert_eq!(pulses_to_encoder(3200, ms(16)), 0x4000);
        assert_eq!(encoder_to_pulses(0x4000, ms(256)), 51_200);
        assert_eq!(encoder_carry_to_counts(1, 0x3FF0), 0x7FF0);
        assert_eq!(encoder_carry_to_counts(-1, 0x3FF0), -0x10);
    }

    #[test]
    fn non_finite_does_not_panic() {
        assert_eq!(degrees_to_pulses(f64::NAN, ms(16)), 0);
        assert_eq!(degrees_to_pulses(f64::INFINITY, ms(16)), i64::MAX);
    }
}
