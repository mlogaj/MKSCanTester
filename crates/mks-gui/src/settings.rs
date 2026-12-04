//! UI settings persisted between sessions with eframe storage.
//!
//! The window size is persisted by eframe itself. New fields must have a sensible default
//! (`#[serde(default)]` on the struct) so that older saved settings still load.

use can_transport::Bitrate;
use serde::{Deserialize, Serialize};

use crate::connection::Interface;
use crate::motion::MotionSettings;
use crate::scan::ScanConfig;
use crate::telemetry::{
    COMM_TIMEOUT_RANGE_MS, DEFAULT_COMM_TIMEOUT_MS, DEFAULT_POLL_INTERVAL_MS, MAX_POLL_INTERVAL_MS,
    MIN_POLL_INTERVAL_MS, PollConfig, PositionUnit,
};
use crate::ui::tabs::Tab;

/// Key under which [`Settings`] are stored.
const STORAGE_KEY: &str = "mks-can-tester/settings";

/// Highest valid motor CAN ID (11-bit identifier, 0 is broadcast).
pub const MAX_MOTOR_ID: u16 = 0x7FF;

/// Persisted user settings.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct Settings {
    /// Selected interface.
    pub interface: Interface,
    /// Last used serial port.
    pub port: Option<String>,
    /// CAN bitrate in bit/s (stored as a number because [`Bitrate`] is not serde-aware).
    pub bitrate_bps: u32,
    /// Selected motor CAN ID, `1..=MAX_MOTOR_ID`.
    pub motor_id: u16,
    /// Further motors in the motor list (polled and charted besides the selected motor,
    /// #17); see [`crate::fleet`].
    pub watched_motors: Vec<u16>,
    /// Selected tab.
    pub selected_tab: Tab,
    /// Status polling interval in ms, `MIN_POLL_INTERVAL_MS..=MAX_POLL_INTERVAL_MS`.
    pub poll_interval_ms: u32,
    /// Communication timeout in ms (see the safety rule in [`crate::telemetry`]).
    pub comm_timeout_ms: u32,
    /// Unit of the position shown in the status panel.
    pub position_unit: PositionUnit,
    /// Parameters of the bus scan (#7).
    pub scan: ScanConfig,
    /// Soft speed limit, speed-mode and jog parameters (#9).
    pub motion: MotionSettings,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            interface: Interface::default(),
            port: None,
            bitrate_bps: Bitrate::K500.bits_per_second(),
            motor_id: 1,
            watched_motors: Vec::new(),
            selected_tab: Tab::default(),
            poll_interval_ms: DEFAULT_POLL_INTERVAL_MS,
            comm_timeout_ms: DEFAULT_COMM_TIMEOUT_MS,
            position_unit: PositionUnit::default(),
            scan: ScanConfig::default(),
            motion: MotionSettings::default(),
        }
    }
}

impl Settings {
    /// Loads the settings, falling back to defaults for missing or invalid values.
    pub fn load(storage: Option<&dyn eframe::Storage>) -> Self {
        storage
            .and_then(|s| eframe::get_value::<Settings>(s, STORAGE_KEY))
            .map(Settings::sanitized)
            .unwrap_or_default()
    }

    /// Stores the settings.
    pub fn save(&self, storage: &mut dyn eframe::Storage) {
        eframe::set_value(storage, STORAGE_KEY, self);
    }

    /// The selected bitrate (500k if the stored value is not supported).
    pub fn bitrate(&self) -> Bitrate {
        Bitrate::MKS_SUPPORTED
            .into_iter()
            .find(|b| b.bits_per_second() == self.bitrate_bps)
            .unwrap_or_default()
    }

    /// Selects a bitrate.
    pub fn set_bitrate(&mut self, bitrate: Bitrate) {
        self.bitrate_bps = bitrate.bits_per_second();
    }

    /// Polling timing for the [`crate::telemetry::Poller`].
    pub fn poll_config(&self) -> PollConfig {
        PollConfig::from_millis(self.poll_interval_ms, self.comm_timeout_ms)
    }

    /// Replaces out-of-range values with defaults.
    fn sanitized(mut self) -> Self {
        if !(1..=MAX_MOTOR_ID).contains(&self.motor_id) {
            self.motor_id = 1;
        }
        self.watched_motors = crate::fleet::watched_ids(self.motor_id, &self.watched_motors)
            .into_iter()
            .filter(|id| *id != self.motor_id)
            .collect();
        let bitrate = self.bitrate();
        self.set_bitrate(bitrate);
        if !self.interface.is_available() {
            self.interface = Interface::default();
        }
        self.poll_interval_ms = self
            .poll_interval_ms
            .clamp(MIN_POLL_INTERVAL_MS, MAX_POLL_INTERVAL_MS);
        self.comm_timeout_ms = self
            .comm_timeout_ms
            .clamp(*COMM_TIMEOUT_RANGE_MS.start(), *COMM_TIMEOUT_RANGE_MS.end());
        self.scan = self.scan.sanitized();
        self.motion = self.motion.sanitized();
        self
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn defaults() {
        let s = Settings::default();
        assert_eq!(s.bitrate(), Bitrate::K500);
        assert_eq!(s.motor_id, 1);
        assert_eq!(s.interface, Interface::Slcan);
        assert_eq!(s.poll_interval_ms, 100);
        assert_eq!(s.poll_config(), PollConfig::default());
    }

    #[test]
    fn sanitizes_invalid_values() {
        let s = Settings {
            bitrate_bps: 12_345,
            motor_id: 0,
            watched_motors: vec![1, 2, 2, 0, 3000],
            poll_interval_ms: 1,
            comm_timeout_ms: 1_000_000,
            ..Settings::default()
        }
        .sanitized();
        assert_eq!(s.poll_interval_ms, MIN_POLL_INTERVAL_MS);
        assert_eq!(s.comm_timeout_ms, 10_000);
        assert_eq!(s.bitrate(), Bitrate::K500);
        assert_eq!(s.bitrate_bps, 500_000);
        assert_eq!(s.motor_id, 1);
        assert_eq!(s.watched_motors, vec![2]);
    }

    #[test]
    fn bitrate_round_trip() {
        let mut s = Settings::default();
        for b in Bitrate::MKS_SUPPORTED {
            s.set_bitrate(b);
            assert_eq!(s.bitrate(), b);
        }
    }
}
