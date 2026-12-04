//! Application state and top-level layout.
//!
//! # Startup options
//!
//! * `MKS_GUI_AUTOCONNECT=sim` – select the simulator interface and connect at startup
//!   (for screenshots and demos without clicking). Only the simulator can be
//!   auto-connected; other values are ignored with a warning, so no real port is ever
//!   opened this way.

use std::time::Instant;

use can_transport::slcan::{PortInfo, list_ports};
use eframe::egui;

use crate::connection::{ConnectionSettings, Interface};
use crate::settings::Settings;
use crate::telemetry::Poller;
use crate::ui;
use crate::ui::tabs::{Tab, TabContext, Tabs};
use crate::worker::{WorkerCommand, WorkerEvent, WorkerHandle};

/// Environment variable for connecting to the simulator at startup (see module docs).
pub const AUTOCONNECT_ENV: &str = "MKS_GUI_AUTOCONNECT";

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
    /// Status polling and the live telemetry of the selected motor (#8).
    pub poller: Poller,
    worker: WorkerHandle,
    tabs: Tabs,
}

impl App {
    /// Creates the application, restoring persisted settings.
    pub fn new(cc: &eframe::CreationContext<'_>) -> Self {
        let mut app = Self {
            settings: Settings::load(cc.storage),
            connection: ConnectionState::Disconnected,
            stats: BusStats::default(),
            ports: PortList::default(),
            connection_lost: None,
            session_start: Instant::now(),
            poller: Poller::default(),
            worker: WorkerHandle::spawn(cc.egui_ctx.clone()),
            tabs: Tabs::default(),
        };
        app.refresh_ports();
        app.select_tab_from_env();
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
        self.connection = ConnectionState::Disconnecting;
        self.worker.send(WorkerCommand::Disconnect {
            emergency_stop_ids: self.stop_targets(),
        });
    }

    /// Global STOP (button and `Esc`): emergency stop of the motors.
    ///
    /// Later features hook in here as well (abort running sequences #16, stop jogging #9).
    pub fn emergency_stop(&mut self) {
        if !self.is_connected() {
            tracing::info!("STOP ignored: not connected");
            return;
        }
        for id in self.stop_targets() {
            self.worker.send(WorkerCommand::EmergencyStop { id });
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

    /// Runs the status poller and applies the communication-timeout rule (see
    /// [`crate::telemetry`]): an emergency stop when the motor stopped responding while it
    /// may be moving.
    fn update_polling(&mut self, ctx: &egui::Context) {
        let now = Instant::now();
        let config = self.settings.poll_config();
        self.poller.tick(
            now,
            self.is_connected(),
            self.settings.motor_id,
            &config,
            &mut self.worker,
        );
        if self.poller.take_emergency_stop() {
            tracing::warn!("motor not responding after a motion command: emergency stop");
            self.emergency_stop();
        }
        if let Some(next) = self.poller.next_round() {
            ctx.request_repaint_after(next.saturating_duration_since(now));
        }
    }

    /// Motors that receive an emergency stop on STOP and on disconnect.
    ///
    /// Multi-motor support (#17) extends this to all known motors.
    pub fn stop_targets(&self) -> Vec<u16> {
        vec![self.settings.motor_id]
    }

    /// Drains worker events and updates the state.
    fn process_worker_events(&mut self) {
        let events: Vec<WorkerEvent> = self.worker.poll_events().collect();
        let now = Instant::now();
        for event in events {
            self.apply_event(&event);
            self.poller.on_event(&event, now);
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
            ui.separator();
            let mut ctx = TabContext {
                connected: self.is_connected(),
                motor_id: self.settings.motor_id,
                worker: &mut self.worker,
                telemetry: self.poller.telemetry(),
            };
            self.tabs.show(ui, self.settings.selected_tab, &mut ctx);
        });
    }
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        self.process_worker_events();
        self.update_polling(ui.ctx());
        self.handle_shortcuts(ui);

        ui::top_bar::show(ui, self);
        ui::top_bar::show_connection_lost_banner(ui, self);
        ui::status_bar::show(ui, self);
        ui::status_panel::show(ui, self);
        self.show_central(ui);
    }

    fn save(&mut self, storage: &mut dyn eframe::Storage) {
        self.settings.save(storage);
    }

    fn on_exit(&mut self, _gl: Option<&eframe::glow::Context>) {
        // Safety: stop the motors before the transport is closed with the application.
        self.disconnect();
    }
}
