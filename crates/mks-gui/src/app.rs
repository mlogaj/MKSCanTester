//! Application state and top-level layout.
//!
//! # Startup options
//!
//! * `MKS_GUI_AUTOCONNECT=sim` – select the simulator interface and connect at startup
//!   (for screenshots and demos without clicking). Only the simulator can be
//!   auto-connected; other values are ignored with a warning, so no real port is ever
//!   opened this way.
//! * `MKS_GUI_SCAN_ON_START=1` – open the bus scan window at startup and start a scan as
//!   soon as the connection is up (debug aid for screenshots, combine with
//!   `MKS_GUI_AUTOCONNECT=sim`).

use std::time::Instant;

use can_transport::slcan::{PortInfo, list_ports};
use eframe::egui;

use crate::connection::{ConnectionSettings, Interface};
use crate::fleet::{self, MultiPoller};
use crate::scan::Scanner;
use crate::settings::Settings;
use crate::ui;
use crate::ui::tabs::{AppRequest, Tab, TabContext, Tabs};
use crate::worker::{WorkerCommand, WorkerEvent, WorkerHandle};

/// Environment variable for connecting to the simulator at startup (see module docs).
pub const AUTOCONNECT_ENV: &str = "MKS_GUI_AUTOCONNECT";

/// Environment variable for opening the scan window and scanning at startup (see module
/// docs).
pub const SCAN_ON_START_ENV: &str = "MKS_GUI_SCAN_ON_START";

/// State of the connection to the CAN adapter as seen by the GUI.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ConnectionState {
    /// No transport is open.
    Disconnected,
    /// `Connect` was sent; waiting for the worker.
    Connecting,
    /// The transport is open.
    Connected {
        /// Description reported by the transport, e.g. `slcan COM5 @ 500k`.
        description: String,
    },
    /// `Disconnect` was sent; waiting for the worker.
    Disconnecting,
}

/// Bus traffic counters shown in the status bar.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct BusStats {
    /// Frames sent.
    pub tx: u64,
    /// Frames received.
    pub rx: u64,
    /// Errors reported by the worker.
    pub errors: u64,
    /// Most recent error message.
    pub last_error: Option<String>,
}

/// Serial ports found by the last refresh.
#[derive(Debug, Default)]
pub struct PortList {
    /// Ports, likely CANables first.
    pub ports: Vec<PortInfo>,
    /// Error of the last enumeration, if it failed.
    pub error: Option<String>,
}

/// The application.
#[derive(Debug)]
pub struct App {
    /// Persisted settings (interface, port, bitrate, motor ID, tab).
    pub settings: Settings,
    /// Current connection state.
    pub connection: ConnectionState,
    /// Traffic and error counters.
    pub stats: BusStats,
    /// Available serial ports.
    pub ports: PortList,
    /// Why the last connection ended unexpectedly; shown in a banner until dismissed.
    pub connection_lost: Option<String>,
    /// Start of the session; reference point for relative timestamps.
    pub session_start: Instant,
    /// Status polling and the live telemetry of the watched motors (#8, #17).
    pub poller: MultiPoller,
    /// Bus scan (#7); keeps the results of the last scan.
    pub scanner: Scanner,
    /// `true` while the scan window is shown.
    pub scan_window_open: bool,
    /// Start a scan as soon as the connection is up ([`SCAN_ON_START_ENV`]).
    scan_on_connect: bool,
    worker: WorkerHandle,
    tabs: Tabs,
}

impl App {
    /// Creates the application, restoring persisted settings.
    pub fn new(cc: &eframe::CreationContext<'_>) -> Self {
        let settings = Settings::load(cc.storage);
        let mut poller = MultiPoller::new(settings.motor_id);
        poller.set_motors(settings.motor_id, &settings.watched_motors);
        let mut app = Self {
            settings,
            connection: ConnectionState::Disconnected,
            stats: BusStats::default(),
            ports: PortList::default(),
            connection_lost: None,
            session_start: Instant::now(),
            poller,
            scanner: Scanner::default(),
            scan_window_open: false,
            scan_on_connect: false,
            worker: WorkerHandle::spawn(cc.egui_ctx.clone()),
            tabs: Tabs::default(),
        };
        app.refresh_ports();
        app.watch_from_env();
        app.select_tab_from_env();
        app.scan_on_start_from_env();
        app.autoconnect_from_env();
        app
    }

    /// Handles `MKS_GUI_TAB=<tab>` (debug builds only): selects a tab by title,
    /// e.g. `can_log`, `control`. Used for manual testing and headless screenshots.
    fn select_tab_from_env(&mut self) {
        if !cfg!(debug_assertions) {
            return;
        }
        let Ok(wanted) = std::env::var("MKS_GUI_TAB") else {
            return;
        };
        let normalize = |s: &str| s.trim().to_ascii_lowercase().replace([' ', '-'], "_");
        let wanted = normalize(&wanted);
        match Tab::ALL
            .into_iter()
            .find(|t| normalize(t.title()) == wanted)
        {
            Some(tab) => self.settings.selected_tab = tab,
            None => tracing::warn!("MKS_GUI_TAB: unknown tab '{wanted}'"),
        }
    }

    /// Handles `MKS_GUI_WATCH=<id>[,<id>…]` (debug builds only): adds these motors to the
    /// motor list (#17), e.g. `MKS_GUI_WATCH=2` with the simulator for screenshots.
    fn watch_from_env(&mut self) {
        if !cfg!(debug_assertions) {
            return;
        }
        let Ok(list) = std::env::var("MKS_GUI_WATCH") else {
            return;
        };
        for part in list.split(',') {
            match part.trim().parse::<u16>() {
                Ok(id) => self.watch_motor(id),
                Err(_) => tracing::warn!("MKS_GUI_WATCH: invalid motor ID '{part}'"),
            }
        }
    }

    /// Handles [`SCAN_ON_START_ENV`].
    fn scan_on_start_from_env(&mut self) {
        let enabled = std::env::var(SCAN_ON_START_ENV)
            .is_ok_and(|v| matches!(v.trim(), "1" | "true" | "yes"));
        if enabled {
            tracing::info!("{SCAN_ON_START_ENV}: scanning once connected");
            self.scan_window_open = true;
            self.scan_on_connect = true;
        }
    }

    /// Starts a bus scan with the configured parameters (#7).
    pub fn start_scan(&mut self) {
        if !self.is_connected() || self.scanner.is_running() {
            return;
        }
        let config = self.settings.scan.sanitized();
        self.settings.scan = config;
        self.scanner.start(config, Instant::now(), &mut self.worker);
    }

    /// Cancels a running bus scan.
    pub fn cancel_scan(&mut self) {
        self.scanner.cancel(Instant::now());
    }

    /// Makes `id` the active motor. A motor that was watched keeps its telemetry; the
    /// previously selected motor stays in the motor list only if it was added to it.
    pub fn select_motor(&mut self, id: u16) {
        if (1..=crate::settings::MAX_MOTOR_ID).contains(&id) {
            self.settings.motor_id = id;
            self.sync_watch_list();
        }
    }

    /// Adds `id` to the motor list (watched: polled, shown, chartable, stopped by STOP).
    pub fn watch_motor(&mut self, id: u16) {
        if !(1..=crate::settings::MAX_MOTOR_ID).contains(&id)
            || id == self.settings.motor_id
            || self.settings.watched_motors.contains(&id)
            || self.watched_ids().len() >= fleet::MAX_WATCHED
        {
            return;
        }
        self.settings.watched_motors.push(id);
        self.sync_watch_list();
    }

    /// Removes `id` from the motor list (the selected motor cannot be removed).
    pub fn unwatch_motor(&mut self, id: u16) {
        self.settings.watched_motors.retain(|m| *m != id);
        self.sync_watch_list();
    }

    /// The watched motors: the selected one first, then the others of the motor list.
    pub fn watched_ids(&self) -> Vec<u16> {
        fleet::watched_ids(self.settings.motor_id, &self.settings.watched_motors)
    }

    /// Applies the watch list (settings) to the poller.
    fn sync_watch_list(&mut self) {
        self.poller
            .set_motors(self.settings.motor_id, &self.settings.watched_motors);
    }

    /// Advances the bus scan and keeps the GUI repainting while it runs.
    fn update_scan(&mut self, ctx: &egui::Context) {
        if std::mem::take(&mut self.scan_on_connect) {
            if self.is_connected() {
                self.start_scan();
            } else {
                // Not connected yet: try again next frame (only while a connect is pending).
                self.scan_on_connect = self.connection == ConnectionState::Connecting;
            }
        }
        let now = Instant::now();
        self.scanner.tick(now, &mut self.worker);
        if self.scanner.is_running() {
            ctx.request_repaint_after(std::time::Duration::from_millis(50));
        }
    }

    /// Handles [`AUTOCONNECT_ENV`]: connects to the simulator if it is set to `sim`.
    fn autoconnect_from_env(&mut self) {
        let Ok(value) = std::env::var(AUTOCONNECT_ENV) else {
            return;
        };
        if matches!(
            value.trim().to_ascii_lowercase().as_str(),
            "sim" | "simulator"
        ) {
            tracing::info!("{AUTOCONNECT_ENV}: connecting to the simulator");
            self.settings.interface = Interface::Simulator;
            self.connect();
        } else {
            tracing::warn!("{AUTOCONNECT_ENV}={value:?} ignored; only `sim` is supported");
        }
    }

    /// `true` while a transport is open. Motion-related UI must be disabled otherwise.
    pub fn is_connected(&self) -> bool {
        matches!(self.connection, ConnectionState::Connected { .. })
    }

    /// `true` while the connection settings must not be changed.
    pub fn is_busy_or_connected(&self) -> bool {
        self.connection != ConnectionState::Disconnected
    }

    /// Re-enumerates serial ports. Only queries the OS; no port is opened.
    pub fn refresh_ports(&mut self) {
        match list_ports() {
            Ok(ports) => {
                self.ports = PortList { ports, error: None };
                if self.settings.port.is_none() {
                    self.settings.port = self.ports.ports.first().map(|p| p.name.clone());
                }
            }
            Err(e) => {
                self.ports = PortList {
                    ports: Vec::new(),
                    error: Some(e.to_string()),
                };
            }
        }
    }

    /// `true` if the current settings allow a connection attempt.
    pub fn can_connect(&self) -> bool {
        let interface = self.settings.interface;
        self.connection == ConnectionState::Disconnected
            && interface.is_available()
            && (!interface.uses_serial_port() || self.settings.port.is_some())
    }

    /// Asks the worker to open the transport for the current settings.
    pub fn connect(&mut self) {
        if !self.can_connect() {
            return;
        }
        let settings = ConnectionSettings {
            interface: self.settings.interface,
            port: self.settings.port.clone().unwrap_or_default(),
            bitrate: self.settings.bitrate(),
        };
        self.connection_lost = None;
        self.connection = ConnectionState::Connecting;
        self.worker.send(WorkerCommand::Connect(settings));
    }

    /// Stops the motors and closes the transport.
    pub fn disconnect(&mut self) {
        if !self.is_connected() {
            return;
        }
        let emergency_stop_ids = self.stop_targets();
        let sync_armed = self.tabs.sequence_sync_armed();
        self.tabs.abort_sequence("disconnected");
        self.connection = ConnectionState::Disconnecting;
        self.disarm_sync_mode(&sync_armed);
        self.worker
            .send(WorkerCommand::Disconnect { emergency_stop_ids });
    }

    /// Global STOP (button and `Esc`): emergency stop of all watched motors and the
    /// motors of a running sequence, each individually, then once to the broadcast ID 0
    /// (see [`crate::fleet`]).
    ///
    /// A running sequence (#16) is aborted first, so that it sends no further command. A
    /// running jog (#9) notices the emergency stop frame and is cancelled (`motion::jog`).
    /// Motors a synchronized sequence step left in sync mode (`4AH`) get it switched off
    /// after the stop.
    pub fn emergency_stop(&mut self) {
        self.emergency_stop_because("global STOP");
    }

    /// [`Self::emergency_stop`] with the reason shown for an aborted sequence.
    fn emergency_stop_because(&mut self, reason: &str) {
        let targets = self.stop_targets();
        let sync_armed = self.tabs.sequence_sync_armed();
        self.tabs.abort_sequence(reason);
        if !self.is_connected() {
            tracing::info!("STOP ignored: not connected");
            return;
        }
        for id in fleet::emergency_stop_ids(&targets) {
            self.worker.send(WorkerCommand::EmergencyStop { id });
        }
        self.disarm_sync_mode(&sync_armed);
    }

    /// Switches the synchronization mode (`4AH 00`) of `motors` off again.
    fn disarm_sync_mode(&mut self, motors: &[u16]) {
        for &id in motors {
            self.worker.send(WorkerCommand::Send {
                id,
                command: mks_protocol::Command::SetSyncMode(false),
            });
        }
    }

    /// Sends "release stall protection" (`3DH`) to the selected motor and re-reads the
    /// status right away.
    pub fn release_stall_protection(&mut self) {
        if !self.is_connected() {
            return;
        }
        self.worker.send(WorkerCommand::Send {
            id: self.settings.motor_id,
            command: mks_protocol::Command::ReleaseStall,
        });
        self.poller.refresh_now(Instant::now());
    }

    /// Runs the status poller of the watched motors and applies the
    /// communication-timeout rule (see [`crate::telemetry`], [`crate::fleet`]): when a
    /// watched motor stopped responding while it may be moving, all motors get the
    /// emergency stop.
    fn update_polling(&mut self, ctx: &egui::Context) {
        let now = Instant::now();
        let config = self.settings.poll_config();
        self.sync_watch_list();
        // No new poll rounds while the bus scan runs (see `crate::scan`).
        if self.scanner.is_running() {
            return;
        }
        self.poller
            .tick(now, self.is_connected(), &config, &mut self.worker);
        let lost = self.poller.take_emergency_stops();
        if !lost.is_empty() {
            let ids: Vec<String> = lost.iter().map(u16::to_string).collect();
            let ids = ids.join(", ");
            tracing::warn!("motor {ids} not responding after a motion command: emergency stop");
            self.emergency_stop_because(&format!(
                "motor {ids} not responding (communication timeout)"
            ));
        }
        if let Some(next) = self.poller.next_round() {
            ctx.request_repaint_after(next.saturating_duration_since(now));
        }
    }

    /// Runs the background work of the tabs (parameter queue of the Configuration tab,
    /// #13) and applies their requests.
    fn update_tabs(&mut self) {
        let requests = self.tabs.tick(
            self.is_connected(),
            !self.scanner.is_running(),
            self.settings.motor_id,
            &mut self.worker,
            self.poller.telemetry_mut(),
        );
        for request in requests {
            match request {
                AppRequest::SelectMotor(id) => self.select_motor(id),
                AppRequest::SetBitrate(bitrate) => self.settings.set_bitrate(bitrate),
                AppRequest::Disconnect => self.disconnect(),
            }
        }
    }

    /// Motors that receive an individual emergency stop on STOP and on disconnect: the
    /// watched motors (#17) and the motors of a running sequence (#16).
    pub fn stop_targets(&self) -> Vec<u16> {
        let mut ids = self.watched_ids();
        for id in self.tabs.sequence_motors() {
            if !ids.contains(&id) {
                ids.push(id);
            }
        }
        ids
    }

    /// Drains worker events and updates the state.
    fn process_worker_events(&mut self) {
        let events: Vec<WorkerEvent> = self.worker.poll_events().collect();
        let now = Instant::now();
        for event in events {
            self.apply_event(&event);
            self.poller.on_event(&event, now);
            self.scanner.on_event(&event, now);
            self.tabs.on_event(&event);
        }
    }

    /// Updates connection state and counters for one event.
    fn apply_event(&mut self, event: &WorkerEvent) {
        match event {
            WorkerEvent::Connected(description) => {
                self.connection = ConnectionState::Connected {
                    description: description.clone(),
                };
            }
            WorkerEvent::Disconnected { reason } => {
                self.connection = ConnectionState::Disconnected;
                self.connection_lost = reason.clone();
            }
            WorkerEvent::FrameTx { .. } => self.stats.tx += 1,
            WorkerEvent::FrameRx { .. } => self.stats.rx += 1,
            WorkerEvent::Error { message, .. } => {
                self.stats.errors += 1;
                self.stats.last_error = Some(message.clone());
            }
            WorkerEvent::Response { .. } => {}
        }
    }

    /// Handles the global keyboard shortcuts. `Esc` works even while a text field has focus.
    fn handle_shortcuts(&mut self, ui: &egui::Ui) {
        if ui.input(|i| i.key_pressed(egui::Key::Escape)) {
            self.emergency_stop();
        }
    }

    /// Shows the selected tab in the central area.
    fn show_central(&mut self, ui: &mut egui::Ui) {
        egui::CentralPanel::default().show(ui, |ui| {
            ui::tabs::tab_bar(ui, &mut self.settings.selected_tab);
            let fleet: Vec<&crate::telemetry::MotorTelemetry> = self.poller.telemetries().collect();
            ui.separator();
            let mut ctx = TabContext {
                connected: self.is_connected(),
                motor_id: self.settings.motor_id,
                worker: &mut self.worker,
                telemetry: self.poller.telemetry(),
                fleet: &fleet,
                motion: &mut self.settings.motion,
                emergency_stop_requested: false,
            };
            self.tabs.show(ui, self.settings.selected_tab, &mut ctx);
            if ctx.emergency_stop_requested {
                self.emergency_stop();
            }
        });
    }
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        self.process_worker_events();
        self.update_scan(ui.ctx());
        self.update_polling(ui.ctx());
        self.update_tabs();
        self.handle_shortcuts(ui);

        ui::top_bar::show(ui, self);
        ui::top_bar::show_connection_lost_banner(ui, self);
        ui::status_bar::show(ui, self);
        ui::status_panel::show(ui, self);
        self.show_central(ui);
        ui::scan_window::show(ui, self);
    }

    fn save(&mut self, storage: &mut dyn eframe::Storage) {
        self.settings.save(storage);
    }

    fn on_exit(&mut self, _gl: Option<&eframe::glow::Context>) {
        // Safety: stop the motors before the transport is closed with the application.
        self.disconnect();
    }
}
