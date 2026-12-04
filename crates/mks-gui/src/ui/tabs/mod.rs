//! The tabs of the central area.
//!
//! Each tab lives in its own module with a state struct offering
//! `fn ui(&mut self, ui: &mut egui::Ui, ctx: &mut TabContext<'_>)`. Tabs that need bus
//! traffic (CAN log, charts, …) get every [`WorkerEvent`] through [`Tabs::on_event`].

use eframe::egui;
use serde::{Deserialize, Serialize};

use crate::motion::MotionSettings;
use crate::telemetry::{MotorTelemetry, RequestSink};
use crate::worker::{WorkerEvent, WorkerHandle};

mod can_log;
pub mod charts;
mod configuration;
mod control;
pub mod homing;
pub mod position;
mod sequences;

/// Identifies a tab; persisted as the selected tab.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Default, Serialize, Deserialize)]
pub enum Tab {
    /// Enable, jog, speed mode (#9).
    #[default]
    Control,
    /// Relative/absolute moves (#10).
    Position,
    /// Driver parameters and profiles (#13).
    Configuration,
    /// Homing, zero, calibration (#14).
    Homing,
    /// Live charts (#15).
    Charts,
    /// Demo sequences (#16).
    Sequences,
    /// CAN traffic log and raw sender (#11).
    CanLog,
}

impl Tab {
    /// All tabs in display order.
    pub const ALL: [Tab; 7] = [
        Tab::Control,
        Tab::Position,
        Tab::Configuration,
        Tab::Homing,
        Tab::Charts,
        Tab::Sequences,
        Tab::CanLog,
    ];

    /// Title shown in the tab bar.
    pub fn title(self) -> &'static str {
        match self {
            Tab::Control => "Control",
            Tab::Position => "Position",
            Tab::Configuration => "Configuration",
            Tab::Homing => "Homing",
            Tab::Charts => "Charts",
            Tab::Sequences => "Sequences",
            Tab::CanLog => "CAN Log",
        }
    }
}

/// What a tab may use from the application while it is shown.
#[derive(Debug)]
pub struct TabContext<'a> {
    /// `true` while a transport is open; motion controls must be disabled otherwise.
    pub connected: bool,
    /// Selected motor CAN ID.
    pub motor_id: u16,
    /// Communication worker for sending commands and requests.
    pub worker: &'a mut WorkerHandle,
    /// Live telemetry of the selected motor (position, speed, status, history), see
    /// [`crate::telemetry`].
    pub telemetry: &'a MotorTelemetry,
    /// Live telemetry of all watched motors, by ascending ID, including the selected one
    /// (#17; may be empty in tests).
    pub fleet: &'a [&'a MotorTelemetry],
    /// Persisted motion settings: soft speed limit, speed-mode and jog parameters (#9).
    pub motion: &'a mut MotionSettings,
    /// Set by a tab (see [`TabContext::request_emergency_stop`]); the application runs
    /// the global emergency stop (`App::emergency_stop`) after the tab was shown.
    pub emergency_stop_requested: bool,
}

impl TabContext<'_> {
    /// `true` while a transport is open; motion controls must be disabled otherwise.
    pub fn is_connected(&self) -> bool {
        self.connected
    }

    /// Requests the global emergency stop (all stop targets), as the STOP button does.
    pub fn request_emergency_stop(&mut self) {
        self.emergency_stop_requested = true;
    }
}

/// Something a tab asks the application to do (applied by `App` once per frame).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AppRequest {
    /// Select another motor CAN ID (after the Configuration tab changed the CAN ID, #13).
    SelectMotor(u16),
    /// Use this bitrate for the next connection (after a CAN bitrate change, #13).
    SetBitrate(can_transport::Bitrate),
    /// Disconnect (stops the motors first).
    Disconnect,
}

/// State of all tabs (kept while another tab is shown).
#[derive(Debug, Default)]
pub struct Tabs {
    control: control::ControlTab,
    position: position::PositionTab,
    configuration: configuration::ConfigurationTab,
    homing: homing::HomingTab,
    charts: charts::ChartsTab,
    sequences: sequences::SequencesTab,
    can_log: can_log::CanLogTab,
}

impl Tabs {
    /// Shows the selected tab.
    ///
    /// Tabs that must react to being hidden get a call every frame they are not shown:
    /// the Control tab stops a running jog there (#9). The Charts tab is fed every frame
    /// (plot cache and CSV recording, #15).
    pub fn show(&mut self, ui: &mut egui::Ui, tab: Tab, ctx: &mut TabContext<'_>) {
        let target = self.position.active_target(ctx.motor_id);
        self.charts.update_fleet(ctx.fleet, ctx.telemetry, target);
        // The sequence player runs whichever tab is shown (#16).
        self.sequences.tick(ui.ctx(), ctx);
        if tab != Tab::Control {
            self.control.on_hidden(ctx);
        }
        match tab {
            Tab::Control => self.control.ui(ui, ctx),
            Tab::Position => self.position.ui(ui, ctx),
            Tab::Configuration => self.configuration.ui(ui, ctx),
            Tab::Homing => self.homing.ui(ui, ctx),
            Tab::Charts => self.charts.ui(ui, ctx),
            Tab::Sequences => self.sequences.ui(ui, ctx),
            Tab::CanLog => self.can_log.ui(ui, ctx),
        }
    }

    /// Forwards a worker event to the tabs that consume bus traffic (all tabs, also hidden
    /// ones). Placeholder tabs ignore it.
    pub fn on_event(&mut self, event: &WorkerEvent) {
        self.control.on_event(event);
        self.can_log.on_event(event);
        self.position.on_event(event);
        self.homing.on_event(event);
        self.configuration.on_event(event);
        self.sequences.on_event(event);
    }

    /// Aborts a running sequence without sending anything (#16); called by the global
    /// STOP, the communication-timeout stop and on disconnect, before the emergency stop.
    pub fn abort_sequence(&mut self, reason: &str) {
        self.sequences.abort(reason);
    }

    /// Motors addressed by the running sequence (they get the emergency stop as well).
    pub fn sequence_motors(&self) -> Vec<u16> {
        self.sequences.active_motors()
    }

    /// Motors a running synchronized sequence step switched to sync mode (`4AH 01`) and
    /// not back yet; the global STOP switches it off after the emergency stop.
    pub fn sequence_sync_armed(&self) -> Vec<u16> {
        self.sequences.sync_armed_motors()
    }

    /// Runs the background work of the Configuration tab (parameter read/write queue,
    /// microstep of `telemetry`) every frame and returns the requests of the tabs.
    /// `ready` is `false` while other request traffic (bus scan) must not be disturbed.
    pub fn tick(
        &mut self,
        connected: bool,
        ready: bool,
        motor_id: u16,
        sink: &mut impl RequestSink,
        telemetry: &mut MotorTelemetry,
    ) -> Vec<AppRequest> {
        self.configuration
            .tick(connected, ready, motor_id, sink, telemetry)
    }
}

/// Draws the tab selector.
pub fn tab_bar(ui: &mut egui::Ui, selected: &mut Tab) {
    ui.horizontal(|ui| {
        for tab in Tab::ALL {
            let text = egui::RichText::new(tab.title()).size(15.0);
            ui.selectable_value(selected, tab, text);
        }
    });
}
