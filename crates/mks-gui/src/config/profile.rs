//! Parameter profiles saved as JSON.
//!
//! ```json
//! {
//!   "format": "mks-can-tester-profile",
//!   "format_version": 1,
//!   "app_version": "0.1.0",
//!   "motor_id": 1,
//!   "created": "2026-12-04T10:15:00Z",
//!   "parameters": {
//!     "work-mode": { "mode": "SR_vFOC" },
//!     "current": { "milliamps": 3200 },
//!     "respond": { "respond": true, "active": true }
//!   }
//! }
//! ```
//!
//! Parameter and field keys come from the descriptor table ([`super::params`]); choices
//! are stored by label (a number is accepted as well), flags as booleans and numbers as
//! numbers. Unknown parameters are ignored with a warning, so profiles stay usable when
//! parameters are added or removed.

use std::collections::BTreeMap;
use std::time::{SystemTime, UNIX_EPOCH};

use serde::{Deserialize, Serialize};
use serde_json::Value;

use super::params::{FieldDesc, FieldKind, ParamId, Values};

/// Value of the `format` field.
pub const FORMAT: &str = "mks-can-tester-profile";
/// Current value of `format_version`.
pub const FORMAT_VERSION: u32 = 1;
/// File extension used in the dialogs.
pub const EXTENSION: &str = "json";

/// A saved set of parameter values with metadata.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Profile {
    /// Always [`FORMAT`].
    pub format: String,
    /// [`FORMAT_VERSION`] of the writer.
    pub format_version: u32,
    /// Version of the application that saved the profile.
    pub app_version: String,
    /// CAN ID of the motor the values were taken from.
    pub motor_id: u16,
    /// UTC timestamp (RFC 3339) of saving.
    pub created: String,
    /// Parameter key → field key → value.
    pub parameters: BTreeMap<String, BTreeMap<String, Value>>,
}

impl Profile {
    /// Creates a profile from parameter values (invalid values are skipped).
    pub fn new<'a>(
        motor_id: u16,
        created: SystemTime,
        values: impl IntoIterator<Item = (ParamId, &'a [u32])>,
    ) -> Self {
        let parameters = values
            .into_iter()
            .filter(|(id, v)| id.desc().validate(v).is_ok())
            .map(|(id, v)| {
                let desc = id.desc();
                let fields = desc
                    .fields
                    .iter()
                    .zip(v)
                    .map(|(f, &x)| (f.key.to_owned(), field_to_json(f, x)))
                    .collect();
                (desc.key.to_owned(), fields)
            })
            .collect();
        Self {
            format: FORMAT.into(),
            format_version: FORMAT_VERSION,
            app_version: env!("CARGO_PKG_VERSION").into(),
            motor_id,
            created: rfc3339_utc(created),
            parameters,
        }
    }

    /// Serializes to pretty-printed JSON.
    pub fn to_json(&self) -> String {
        // Serializing maps with string keys and plain values cannot fail.
        serde_json::to_string_pretty(self).unwrap_or_default()
    }

    /// Parses a profile and checks the format marker.
    pub fn from_json(text: &str) -> Result<Self, String> {
        let profile: Profile =
            serde_json::from_str(text).map_err(|e| format!("not a valid profile: {e}"))?;
        if profile.format != FORMAT {
            return Err(format!(
                "not a profile of this application (format \"{}\")",
                profile.format
            ));
        }
        if profile.format_version > FORMAT_VERSION {
            return Err(format!(
                "profile format version {} is newer than supported ({FORMAT_VERSION})",
                profile.format_version
            ));
        }
        Ok(profile)
    }

    /// The parameter values in display order, plus warnings about entries that were
    /// ignored (unknown parameter, missing or invalid field).
    pub fn values(&self) -> (Vec<(ParamId, Values)>, Vec<String>) {
        let mut warnings: Vec<String> = self
            .parameters
            .keys()
            .filter(|k| ParamId::from_key(k).is_none())
            .map(|k| format!("unknown parameter \"{k}\" ignored"))
            .collect();
        let mut values = Vec::new();
        for id in ParamId::ALL {
            let desc = id.desc();
            let Some(fields) = self.parameters.get(desc.key) else {
                continue;
            };
            let parsed: Result<Values, String> = desc
                .fields
                .iter()
                .map(|f| {
                    let v = fields
                        .get(f.key)
                        .ok_or_else(|| format!("{}: field \"{}\" missing", desc.key, f.key))?;
                    field_from_json(f, v)
                        .ok_or_else(|| format!("{}: invalid value {v} for \"{}\"", desc.key, f.key))
                })
                .collect();
            match parsed.and_then(|v| desc.validate(&v).map(|()| v)) {
                Ok(v) => values.push((id, v)),
                Err(e) => warnings.push(format!("{e} – ignored")),
            }
        }
        (values, warnings)
    }
}

fn field_to_json(field: &FieldDesc, value: u32) -> Value {
    match field.kind {
        FieldKind::Choice(options) => options
            .iter()
            .find(|(v, _)| *v == value)
            .map_or(Value::from(value), |(_, l)| Value::from(*l)),
        FieldKind::Number { .. } => Value::from(value),
        FieldKind::Toggle => Value::from(value != 0),
    }
}

fn field_from_json(field: &FieldDesc, value: &Value) -> Option<u32> {
    let number = || value.as_u64().and_then(|n| u32::try_from(n).ok());
    let v = match (field.kind, value) {
        (FieldKind::Choice(options), Value::String(s)) => options
            .iter()
            .find(|(_, l)| l.eq_ignore_ascii_case(s))
            .map(|(v, _)| *v)?,
        (FieldKind::Toggle, Value::Bool(b)) => u32::from(*b),
        _ => number()?,
    };
    field.kind.accepts(v).then_some(v)
}

/// Formats `time` as an RFC 3339 UTC timestamp with second resolution.
pub fn rfc3339_utc(time: SystemTime) -> String {
    let secs = time.duration_since(UNIX_EPOCH).map_or(0, |d| d.as_secs());
    let days = i64::try_from(secs / 86_400).unwrap_or(0);
    let rem = secs % 86_400;
    let (y, m, d) = civil_from_days(days);
    format!(
        "{y:04}-{m:02}-{d:02}T{:02}:{:02}:{:02}Z",
        rem / 3600,
        (rem / 60) % 60,
        rem % 60
    )
}

/// Converts days since 1970-01-01 to a (year, month, day) date (H. Hinnant's algorithm).
fn civil_from_days(z: i64) -> (i64, u32, u32) {
    let z = z + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let m = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    let y = yoe + era * 400 + i64::from(m <= 2);
    (y, m, d)
}

/// Suggested file name for a profile of motor `motor_id`.
pub fn default_file_name(motor_id: u16) -> String {
    format!("motor-{motor_id}-profile.{EXTENSION}")
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use super::*;

    fn sample() -> Vec<(ParamId, Values)> {
        ParamId::ALL
            .into_iter()
            .map(|id| (id, id.desc().defaults.to_vec()))
            .collect()
    }

    #[test]
    fn json_round_trip() {
        let mut values = sample();
        values[0].1 = vec![5]; // SR_vFOC
        let created = UNIX_EPOCH + Duration::from_secs(1_764_843_300);
        let p = Profile::new(3, created, values.iter().map(|(id, v)| (*id, v.as_slice())));
        let json = p.to_json();
        assert!(json.contains("\"SR_vFOC\""), "{json}");
        assert!(
            json.contains("\"created\": \"2025-12-04T10:15:00Z\""),
            "{json}"
        );
        let back = Profile::from_json(&json).expect("valid profile");
        assert_eq!(back, p);
        assert_eq!(back.motor_id, 3);
        let (parsed, warnings) = back.values();
        assert!(warnings.is_empty(), "{warnings:?}");
        assert_eq!(parsed, values);
    }

    #[test]
    fn tolerant_parsing() {
        let json = r#"{
            "format": "mks-can-tester-profile",
            "format_version": 1,
            "app_version": "0.0.1",
            "motor_id": 2,
            "created": "x",
            "parameters": {
                "work-mode": { "mode": "sr_close" },
                "microstep": { "microstep": 32 },
                "hold-current": { "percent": 55 },
                "bitrate": { "bitrate": 3 },
                "respond": { "respond": true },
                "nonsense": { "x": 1 }
            }
        }"#;
        let p = Profile::from_json(json).expect("valid profile");
        let (values, warnings) = p.values();
        assert_eq!(
            values,
            vec![
                (ParamId::WorkMode, vec![4]),
                (ParamId::Microstep, vec![32]),
                (ParamId::CanBitrate, vec![3]),
            ]
        );
        assert_eq!(warnings.len(), 3, "{warnings:?}");
    }

    #[test]
    fn rejects_foreign_files() {
        assert!(Profile::from_json("{}").is_err());
        assert!(Profile::from_json("not json").is_err());
        let p = Profile::new(1, UNIX_EPOCH, []);
        let wrong = p.to_json().replace(FORMAT, "other");
        assert!(Profile::from_json(&wrong).is_err());
        let newer = p
            .to_json()
            .replace("\"format_version\": 1", "\"format_version\": 99");
        assert!(Profile::from_json(&newer).is_err());
    }

    #[test]
    fn timestamps() {
        assert_eq!(rfc3339_utc(UNIX_EPOCH), "1970-01-01T00:00:00Z");
        let leap = UNIX_EPOCH + Duration::from_secs(951_782_400 + 3661); // 2000-02-29
        assert_eq!(rfc3339_utc(leap), "2000-02-29T01:01:01Z");
    }
}
