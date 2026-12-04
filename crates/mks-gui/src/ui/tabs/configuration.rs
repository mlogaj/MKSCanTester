//! Configuration tab – driver parameters and profiles (#13).
//!
//! The parameter model and the read/write engine live in [`crate::config`]; this module
//! only draws them, asks for confirmations and turns the engine's effects into
//! [`AppRequest`]s (select another motor ID, disconnect for a bitrate change).
//!
//! All parameters are read automatically after connecting and after another motor was
//! selected, so the microstep used for unit conversions is known without opening the tab.

use std::path::Path;
use std::time::SystemTime;

use can_transport::Bitrate;
use eframe::egui::{self, Color32, RichText};
use mks_protocol::CanBitrate;

use super::{AppRequest, TabContext};
use crate::config::params::{
    self, Danger, FieldKind, Group, PARAMS, ParamDesc, ParamId, Values, WriteContext,
};
use crate::config::profile::{self, Profile};
use crate::config::{Configurator, Effect, EntryState};
use crate::telemetry::{MotorTelemetry, RequestSink};
use crate::ui::{DANGER, OK, PENDING};
use crate::worker::WorkerEvent;

/// What happens after the user confirmed a dialog.
#[derive(Debug, Clone, PartialEq, Eq)]
enum Action {
    Write(ParamId),
    WriteChanged,
    ApplyProfile,
    RestoreDefaults,
}

/// An open confirmation dialog.
#[derive(Debug, Clone)]
struct Confirm {
    title: String,
    text: String,
    button: &'static str,
    action: Action,
}

/// An open information dialog after a completed operation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Notice {
    Bitrate(CanBitrate),
    Restored,
}

/// A profile loaded from a file, waiting to be applied.
#[derive(Debug, Clone)]
struct LoadedProfile {
    file: String,
    profile: Profile,
    values: Vec<(ParamId, Values)>,
    warnings: Vec<String>,
}

impl LoadedProfile {
    fn has_critical(&self) -> bool {
        self.values
            .iter()
            .any(|(id, _)| id.desc().danger == Danger::Critical)
    }

    fn selected(&self, include_critical: bool) -> Vec<(ParamId, Values)> {
        self.values
            .iter()
            .filter(|(id, _)| include_critical || id.desc().danger != Danger::Critical)
            .cloned()
            .collect()
    }
}

/// Result of a file operation, shown below the toolbar.
#[derive(Debug, Clone)]
struct Message {
    text: String,
    is_error: bool,
}

/// State of the Configuration tab.
#[derive(Debug, Default)]
pub struct ConfigurationTab {
    engine: Configurator,
    /// Read all parameters as soon as possible (after connecting or a motor change).
    auto_read: bool,
    /// Requests for the application, collected until the next [`Self::tick`].
    requests: Vec<AppRequest>,
    confirm: Option<Confirm>,
    notice: Option<Notice>,
    loaded: Option<LoadedProfile>,
    include_critical: bool,
    message: Option<Message>,
}

/// Whether writes are possible, and why not.
#[derive(Debug, Clone, Copy)]
struct Gate {
    connected: bool,
    busy: bool,
    running: bool,
    enabled: bool,
}

impl Gate {
    fn new(ctx: &TabContext<'_>, engine: &Configurator) -> Self {
        Self {
            connected: ctx.connected,
            busy: engine.is_busy(),
            running: ctx.telemetry.is_running(),
            enabled: ctx.telemetry.enabled.is_some_and(|s| s.value),
        }
    }

    /// `true` if any operation may be started now.
    fn can_start(self) -> bool {
        self.connected && !self.busy
    }

    /// `true` if `desc` may be written now.
    fn can_write(self, desc: &ParamDesc) -> bool {
        self.can_start() && !(desc.stopped_only && self.running)
    }

    /// Why writing `desc` is not possible.
    fn write_blocker(self, desc: &ParamDesc) -> &'static str {
        if !self.connected {
            "Not connected"
        } else if self.busy {
            "Another read/write is in progress"
        } else if desc.stopped_only && self.running {
            "The motor is running – stop it before changing this parameter"
        } else {
            ""
        }
    }
}

impl ConfigurationTab {
    /// Processes a worker event (also while the tab is hidden).
    pub fn on_event(&mut self, event: &WorkerEvent) {
        self.engine.on_event(event);
        if matches!(event, WorkerEvent::Connected(_)) {
            self.auto_read = true;
        }
    }

    /// Runs the read/write queue every frame (also while the tab is hidden), copies the
    /// known microstep into the telemetry and returns the requests for the application.
    pub fn tick(
        &mut self,
        connected: bool,
        ready: bool,
        motor_id: u16,
        sink: &mut impl RequestSink,
        telemetry: &mut MotorTelemetry,
    ) -> Vec<AppRequest> {
        if self.engine.set_motor(motor_id) {
            self.auto_read = true;
        }
        if connected && ready && self.auto_read && !self.engine.is_busy() {
            self.auto_read = false;
            self.engine.read_all();
        }
        self.engine.tick(connected, ready, sink);
        self.engine.sync_telemetry(telemetry);
        for effect in self.engine.take_effects() {
            match effect {
                Effect::SelectMotor(id) => self.requests.push(AppRequest::SelectMotor(id)),
                Effect::BitrateChanged(b) => self.notice = Some(Notice::Bitrate(b)),
                Effect::RestoredDefaults => self.notice = Some(Notice::Restored),
            }
        }
        std::mem::take(&mut self.requests)
    }

    /// Shows the tab.
    pub fn ui(&mut self, ui: &mut egui::Ui, ctx: &mut TabContext<'_>) {
        let gate = Gate::new(ctx, &self.engine);
        ui.horizontal(|ui| {
            ui.heading("Configuration");
            ui.label(RichText::new(format!("motor {}", self.engine.motor_id())).weak());
        });
        self.hints(ui, gate);
        self.toolbar(ui, ctx, gate);
        self.progress(ui);
        ui.separator();

        egui::ScrollArea::vertical()
            .auto_shrink([false, false])
            .show(ui, |ui| {
                if self.loaded.is_some() {
                    self.profile_panel(ui, gate);
                    ui.add_space(6.0);
                }
                self.parameter_grid(ui, gate);
            });

        self.confirm_dialog(ui);
        self.notice_dialog(ui);
        if gate.busy {
            ui.ctx()
                .request_repaint_after(std::time::Duration::from_millis(50));
        }
    }

    fn hints(&self, ui: &mut egui::Ui, gate: Gate) {
        if !gate.connected {
            ui.colored_label(
                DANGER,
                "Not connected – parameters cannot be read or written.",
            );
        } else if gate.running {
            ui.colored_label(
                PENDING,
                "The motor is running – work mode, microstep, direction, response method, \
                 CAN ID and bitrate can only be written while it stands still.",
            );
        }
    }

    fn toolbar(&mut self, ui: &mut egui::Ui, ctx: &TabContext<'_>, gate: Gate) {
        let changed = self.engine.changed();
        ui.horizontal_wrapped(|ui| {
            if ui
                .add_enabled(gate.can_start(), egui::Button::new("Read all"))
                .on_hover_text("Read every parameter from the motor (00H)")
                .on_disabled_hover_text(gate.write_blocker(&PARAMS[0]))
                .clicked()
            {
                self.engine.read_all();
            }
            let blocked = changed
                .iter()
                .any(|id| id.desc().stopped_only && gate.running);
            let label = format!("Write changed ({})", changed.len());
            let button = egui::Button::new(if changed.is_empty() {
                RichText::new(label)
            } else {
                RichText::new(label).color(PENDING).strong()
            });
            if ui
                .add_enabled(gate.can_start() && !changed.is_empty() && !blocked, button)
                .on_hover_text("Write every highlighted parameter; CAN ID and bitrate last")
                .clicked()
            {
                self.request_write_changed(gate);
            }
            if ui
                .add_enabled(!changed.is_empty(), egui::Button::new("Discard changes"))
                .on_hover_text("Reset the editors to the values of the motor")
                .clicked()
            {
                self.engine.discard_all();
            }
            ui.separator();
            if ui
                .button("Save profile...")
                .on_hover_text("Save the read/edited values to a JSON file")
                .clicked()
            {
                self.save_profile();
            }
            if ui
                .button("Load profile...")
                .on_hover_text("Load a JSON profile to apply it to the motor")
                .clicked()
            {
                self.load_profile();
            }
            ui.separator();
            let restore = egui::Button::new(RichText::new("Restore defaults...").color(DANGER));
            if ui
                .add_enabled(gate.can_start() && !gate.running, restore)
                .on_hover_text("3FH – reset every parameter to the factory default")
                .on_disabled_hover_text("Connect and stop the motor first")
                .clicked()
            {
                self.confirm = Some(Confirm {
                    title: "Restore factory defaults?".into(),
                    text: restore_defaults_text(ctx.motor_id),
                    button: "Restore defaults",
                    action: Action::RestoreDefaults,
                });
            }
        });
        if let Some(m) = &self.message {
            let color = if m.is_error { DANGER } else { OK };
            ui.colored_label(color, &m.text);
        }
    }

    fn progress(&self, ui: &mut egui::Ui) {
        let Some(job) = self.engine.job() else {
            return;
        };
        if self.engine.is_busy() {
            ui.add(
                egui::ProgressBar::new(job.progress())
                    .desired_width(360.0)
                    .text(job.summary()),
            );
        } else {
            let color = if job.failed > 0 || job.aborted.is_some() {
                DANGER
            } else {
                ui.visuals().weak_text_color()
            };
            ui.colored_label(color, job.summary());
        }
        if let Some(r) = self.engine.last_result() {
            ui.label(RichText::new(format!("Last result: {r}")).weak());
        }
    }

    /// All parameters in one grid (aligned columns), with a title row per group.
    fn parameter_grid(&mut self, ui: &mut egui::Ui, gate: Gate) {
        egui::Grid::new("config_grid")
            .num_columns(5)
            .striped(true)
            .spacing([14.0, 6.0])
            .min_col_width(60.0)
            .show(ui, |ui| {
                for group in Group::ALL {
                    ui.label(RichText::new(group.title()).strong().size(15.0));
                    ui.label(RichText::new("Value to write").weak());
                    ui.label(RichText::new("Motor value").weak());
                    ui.label(RichText::new("State").weak());
                    ui.end_row();
                    for desc in PARAMS.iter().filter(|d| d.group == group) {
                        self.param_row(ui, gate, desc);
                        ui.end_row();
                    }
                }
            });
    }

    fn param_row(&mut self, ui: &mut egui::Ui, gate: Gate, desc: &ParamDesc) {
        let id = desc.id;
        let entry = self.engine.entry(id).clone();
        let changed = entry.is_changed();

        // Name (highlighted when changed) with the manual's help text.
        let name_id = ui
            .horizontal(|ui| {
                let mut name = RichText::new(if changed {
                    format!("* {}", desc.name)
                } else {
                    desc.name.to_owned()
                });
                if changed {
                    name = name.color(PENDING).strong();
                }
                let id = ui.label(name).on_hover_text(desc.help).id;
                if desc.danger == Danger::Critical {
                    ui.label(RichText::new("(!)").color(DANGER).strong())
                        .on_hover_text("Communication setting – asks for confirmation");
                }
                id
            })
            .inner;

        // Editor.
        let mut edit = entry.edit.clone();
        ui.horizontal(|ui| {
            for (i, field) in desc.fields.iter().enumerate() {
                let label_id = if desc.fields.len() > 1 && !matches!(field.kind, FieldKind::Toggle)
                {
                    ui.label(field.label).id
                } else {
                    name_id
                };
                field_editor(ui, (id, i), label_id, field, &mut edit[i]);
            }
        });
        if edit != entry.edit {
            self.engine.set_edit(id, edit);
        }

        // Value of the motor.
        let device = entry
            .device
            .as_ref()
            .map_or_else(|| "–".to_owned(), |d| desc.format(d));
        ui.label(RichText::new(device).monospace())
            .on_hover_text("Value of the motor (last read or acknowledged write)");

        // State.
        let (text, color) = state_text(&entry.state, ui.visuals().weak_text_color());
        let short = text.split(':').next().unwrap_or_default().to_owned();
        ui.colored_label(color, short).on_hover_text(text);

        // Buttons.
        ui.horizontal(|ui| {
            let write = egui::Button::new(if changed {
                RichText::new("Write").color(PENDING).strong()
            } else {
                RichText::new("Write")
            });
            if ui
                .add_enabled(gate.can_write(desc), write)
                .on_hover_text(format!("Write the edited value ({:02X}H)", desc.code))
                .on_disabled_hover_text(gate.write_blocker(desc))
                .clicked()
            {
                self.request_write(gate, id);
            }
            if ui
                .add_enabled(gate.can_start(), egui::Button::new("Read"))
                .on_hover_text("Read this parameter from the motor")
                .clicked()
            {
                self.engine.read(id);
            }
            if changed && entry.device.is_some() && ui.small_button("Revert").clicked() {
                self.engine.discard(id);
            }
        });
    }

    fn write_context(&self, gate: Gate) -> WriteContext {
        WriteContext {
            motor_id: self.engine.motor_id(),
            enabled: gate.enabled,
        }
    }

    fn request_write(&mut self, gate: Gate, id: ParamId) {
        let values = self.engine.entry(id).edit.clone();
        match params::confirmation(id, &values, self.write_context(gate)) {
            Some(text) => {
                let desc = id.desc();
                self.confirm = Some(Confirm {
                    title: format!("Write {} = {}?", desc.name, desc.format(&values)),
                    text,
                    button: "Write",
                    action: Action::Write(id),
                });
            }
            None => self.run(Action::Write(id)),
        }
    }

    fn request_write_changed(&mut self, gate: Gate) {
        let values: Vec<(ParamId, Values)> = self
            .engine
            .changed()
            .into_iter()
            .map(|id| (id, self.engine.entry(id).edit.clone()))
            .collect();
        match combined_confirmation(&values, self.write_context(gate)) {
            Some(text) => {
                self.confirm = Some(Confirm {
                    title: format!("Write {} changed parameter(s)?", values.len()),
                    text,
                    button: "Write changed",
                    action: Action::WriteChanged,
                });
            }
            None => self.run(Action::WriteChanged),
        }
    }

    fn request_apply(&mut self, gate: Gate) {
        let Some(loaded) = &self.loaded else {
            return;
        };
        let values = loaded.selected(self.include_critical);
        match combined_confirmation(&values, self.write_context(gate)) {
            Some(text) => {
                self.confirm = Some(Confirm {
                    title: format!("Apply profile ({} values)?", values.len()),
                    text,
                    button: "Apply profile",
                    action: Action::ApplyProfile,
                });
            }
            None => self.run(Action::ApplyProfile),
        }
    }

    /// Executes a (confirmed) action.
    fn run(&mut self, action: Action) {
        let result = match action {
            Action::Write(id) => self.engine.write(id),
            Action::WriteChanged => self.engine.write_changed().map(|_| ()),
            Action::ApplyProfile => match &self.loaded {
                Some(loaded) => {
                    let values = loaded.selected(self.include_critical);
                    self.engine
                        .apply_profile(&values, self.include_critical)
                        .map(|_| ())
                }
                None => Ok(()),
            },
            Action::RestoreDefaults => {
                if self.engine.restore_defaults() {
                    Ok(())
                } else {
                    Err("busy".into())
                }
            }
        };
        self.message = result.err().map(|e| Message {
            text: e,
            is_error: true,
        });
    }

    fn profile_panel(&mut self, ui: &mut egui::Ui, gate: Gate) {
        let Some(loaded) = &self.loaded else {
            return;
        };
        let differing = loaded
            .values
            .iter()
            .filter(|(id, v)| self.engine.entry(*id).device.as_ref() != Some(v))
            .count();
        let has_critical = loaded.has_critical();
        let mut close = false;
        let mut into_editors = false;
        let mut apply = false;
        egui::Frame::group(ui.style()).show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label(RichText::new("Profile").strong());
                ui.label(RichText::new(&loaded.file).monospace());
            });
            ui.label(format!(
                "Saved {} from motor {} (app {}), {} parameter(s), {} differ from the motor",
                loaded.profile.created,
                loaded.profile.motor_id,
                loaded.profile.app_version,
                loaded.values.len(),
                differing
            ));
            for w in &loaded.warnings {
                ui.colored_label(PENDING, w);
            }
            ui.add_enabled_ui(has_critical, |ui| {
                ui.checkbox(
                    &mut self.include_critical,
                    RichText::new("Include CAN ID and bitrate (dangerous)").color(
                        if has_critical {
                            DANGER
                        } else {
                            ui.visuals().weak_text_color()
                        },
                    ),
                )
                .on_hover_text(
                    "Off: the profile's CAN ID and bitrate are skipped, so the motor stays \
                     reachable with the current connection.",
                );
            });
            ui.horizontal(|ui| {
                let can_apply = gate.can_start() && !gate.running;
                apply = ui
                    .add_enabled(can_apply, egui::Button::new("Apply to motor"))
                    .on_hover_text("Write every value of the profile, with progress")
                    .on_disabled_hover_text(
                        "Connect, wait for running operations and stop the motor",
                    )
                    .clicked();
                into_editors = ui
                    .button("Load into editors")
                    .on_hover_text("Only fill the editors; review and use \"Write changed\"")
                    .clicked();
                close = ui.button("Close").clicked();
            });
        });
        if into_editors {
            let values = loaded.selected(self.include_critical);
            self.engine.load_into_editors(&values);
        }
        if apply {
            self.request_apply(gate);
        }
        if close {
            self.loaded = None;
        }
    }

    fn save_profile(&mut self) {
        let profile = self.engine.make_profile(SystemTime::now());
        if profile.parameters.is_empty() {
            self.message = Some(Message {
                text: "Nothing to save – read the parameters first.".into(),
                is_error: true,
            });
            return;
        }
        let Some(path) = rfd::FileDialog::new()
            .set_title("Save parameter profile")
            .add_filter("Profile (JSON)", &[profile::EXTENSION])
            .set_file_name(profile::default_file_name(self.engine.motor_id()))
            .save_file()
        else {
            return;
        };
        self.message = Some(match std::fs::write(&path, profile.to_json()) {
            Ok(()) => Message {
                text: format!(
                    "Saved {} parameter(s) to {}",
                    profile.parameters.len(),
                    path.display()
                ),
                is_error: false,
            },
            Err(e) => Message {
                text: format!("Saving {} failed: {e}", path.display()),
                is_error: true,
            },
        });
    }

    fn load_profile(&mut self) {
        let Some(path) = rfd::FileDialog::new()
            .set_title("Load parameter profile")
            .add_filter("Profile (JSON)", &[profile::EXTENSION])
            .pick_file()
        else {
            return;
        };
        match read_profile(&path) {
            Ok(loaded) => {
                self.message = None;
                self.include_critical = false;
                self.loaded = Some(loaded);
            }
            Err(text) => {
                self.message = Some(Message {
                    text,
                    is_error: true,
                })
            }
        }
    }

    fn confirm_dialog(&mut self, ui: &mut egui::Ui) {
        let Some(confirm) = &self.confirm else {
            return;
        };
        let modal = egui::Modal::new(egui::Id::unique("config_confirm")).show(ui.ctx(), |ui| {
            ui.set_max_width(420.0);
            ui.heading(&confirm.title);
            ui.add_space(4.0);
            ui.label(&confirm.text);
            ui.add_space(8.0);
            let mut decision = None;
            ui.horizontal(|ui| {
                if ui
                    .button(RichText::new(confirm.button).color(DANGER).strong())
                    .clicked()
                {
                    decision = Some(true);
                }
                if ui.button("Cancel").clicked() {
                    decision = Some(false);
                }
            });
            decision
        });
        match modal.inner.or(modal.should_close().then_some(false)) {
            Some(true) => {
                if let Some(c) = self.confirm.take() {
                    self.run(c.action);
                }
            }
            Some(false) => self.confirm = None,
            None => {}
        }
    }

    fn notice_dialog(&mut self, ui: &mut egui::Ui) {
        let Some(notice) = self.notice else {
            return;
        };
        let (title, text, bitrate) = match notice {
            Notice::Bitrate(b) => (
                "Reconnect with the new bitrate",
                format!(
                    "The motor acknowledged the new CAN bitrate {b} and uses it from now on. \
                     Communication at the current bitrate is no longer possible.\n\n\
                     Disconnect, select {b} in the connection bar and connect again."
                ),
                b,
            ),
            Notice::Restored => (
                "Factory defaults restored",
                "The driver restarts with its factory settings: CAN ID 1 (now selected), \
                 bitrate 500K, work mode CR_vFOC (pulse interface – CAN motion commands are \
                 rejected until an SR_* mode is written).\n\n\
                 If you are connected with a bitrate other than 500K, reconnect with 500K. \
                 Read all parameters again once the driver has restarted."
                    .to_owned(),
                CanBitrate::K500,
            ),
        };
        let modal = egui::Modal::new(egui::Id::unique("config_notice")).show(ui.ctx(), |ui| {
            ui.set_max_width(420.0);
            ui.heading(title);
            ui.add_space(4.0);
            ui.label(text);
            ui.add_space(8.0);
            let mut decision = None;
            ui.horizontal(|ui| {
                if ui
                    .button(format!("Disconnect and switch to {bitrate}"))
                    .clicked()
                {
                    decision = Some(true);
                }
                if ui.button("Close").clicked() {
                    decision = Some(false);
                }
            });
            decision
        });
        match modal.inner.or(modal.should_close().then_some(false)) {
            Some(true) => {
                self.notice = None;
                if let Some(b) = transport_bitrate(bitrate) {
                    self.requests.push(AppRequest::SetBitrate(b));
                }
                self.requests.push(AppRequest::Disconnect);
                ui.ctx().request_repaint();
            }
            Some(false) => self.notice = None,
            None => {}
        }
    }
}

/// Editor of one field.
fn field_editor(
    ui: &mut egui::Ui,
    salt: (ParamId, usize),
    label_id: egui::Id,
    field: &params::FieldDesc,
    value: &mut u32,
) {
    match field.kind {
        FieldKind::Choice(options) => {
            let selected = field.kind.format(*value);
            egui::ComboBox::from_id_salt(("config_field", salt))
                .selected_text(selected)
                .width(120.0)
                .show_ui(ui, |ui| {
                    for &(v, label) in options {
                        ui.selectable_value(value, v, label);
                    }
                })
                .response
                .labelled_by(label_id);
        }
        FieldKind::Number {
            min,
            max,
            unit,
            presets,
        } => {
            let mut drag = egui::DragValue::new(value).range(min..=max).speed(1.0);
            let short_unit = !unit.is_empty() && unit.len() <= 6;
            if short_unit {
                drag = drag.suffix(format!(" {unit}"));
            }
            ui.add(drag).labelled_by(label_id);
            if !unit.is_empty() && !short_unit {
                ui.label(RichText::new(unit).weak());
            }
            if !presets.is_empty() {
                ui.menu_button("v", |ui| {
                    for &p in presets {
                        if ui.selectable_label(*value == p, p.to_string()).clicked() {
                            *value = p;
                            ui.close();
                        }
                    }
                })
                .response
                .on_hover_text("Common values");
            }
        }
        FieldKind::Toggle => {
            let mut on = *value != 0;
            let label = if field.label.is_empty() {
                "on"
            } else {
                field.label
            };
            if ui.checkbox(&mut on, label).changed() {
                *value = u32::from(on);
            }
        }
    }
}

/// Text and color of a state.
fn state_text(state: &EntryState, weak: Color32) -> (String, Color32) {
    let color = match state {
        EntryState::Unknown | EntryState::NotReadable | EntryState::Read => weak,
        EntryState::Reading | EntryState::Writing => PENDING,
        EntryState::Written => OK,
        EntryState::ReadFailed(_) | EntryState::WriteFailed(_) => DANGER,
    };
    (state.label(), color)
}

/// Confirmation text for writing several parameters, or `None` if none needs one.
fn combined_confirmation(values: &[(ParamId, Values)], ctx: WriteContext) -> Option<String> {
    let parts: Vec<String> = values
        .iter()
        .filter_map(|(id, v)| {
            params::confirmation(*id, v, ctx).map(|t| {
                let desc = id.desc();
                format!("{} = {}:\n{t}", desc.name, desc.format(v))
            })
        })
        .collect();
    (!parts.is_empty()).then(|| parts.join("\n\n"))
}

fn restore_defaults_text(motor_id: u16) -> String {
    format!(
        "Every parameter of motor {motor_id} is reset to its factory default (3FH) and the \
         driver restarts:\n\n\
         - CAN ID becomes 1 – the application selects ID 1.\n\
         - CAN bitrate becomes 500K – reconnect if you use another bitrate.\n\
         - Work mode becomes CR_vFOC (pulse interface): CAN motion commands are rejected \
           until an SR_* mode is written.\n\
         - Currents, microstep (16), protection and response settings are reset.\n\n\
         Save a profile first if you want to restore the current settings later."
    )
}

/// The transport bitrate matching a motor bitrate setting.
fn transport_bitrate(b: CanBitrate) -> Option<Bitrate> {
    Bitrate::MKS_SUPPORTED
        .into_iter()
        .find(|t| t.bits_per_second() == b.bits_per_second())
}

fn read_profile(path: &Path) -> Result<LoadedProfile, String> {
    let text = std::fs::read_to_string(path)
        .map_err(|e| format!("Reading {} failed: {e}", path.display()))?;
    let profile = Profile::from_json(&text).map_err(|e| format!("{}: {e}", path.display()))?;
    let (values, warnings) = profile.values();
    if values.is_empty() {
        return Err(format!(
            "{}: the profile contains no parameters",
            path.display()
        ));
    }
    Ok(LoadedProfile {
        file: path.file_name().map_or_else(
            || path.display().to_string(),
            |n| n.to_string_lossy().into_owned(),
        ),
        profile,
        values,
        warnings,
    })
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use mks_protocol::Command;

    use super::*;
    use crate::worker::RequestId;

    #[derive(Default)]
    struct Sink(Vec<(u16, Command)>);

    impl RequestSink for Sink {
        fn request(&mut self, id: u16, command: Command, _timeout: Duration) -> RequestId {
            self.0.push((id, command));
            self.0.len() as RequestId
        }
    }

    fn ack(request_id: RequestId, id: u16, code: u8) -> WorkerEvent {
        WorkerEvent::Response {
            request_id,
            result: Ok(can_transport::Frame::with_crc(id, &[code, 1]).expect("valid frame")),
        }
    }

    #[test]
    fn auto_read_after_connect_and_motor_change() {
        let mut tab = ConfigurationTab::default();
        let mut sink = Sink::default();
        let mut telemetry = MotorTelemetry::new(1);
        tab.tick(false, true, 1, &mut sink, &mut telemetry);
        assert!(sink.0.is_empty());
        tab.on_event(&WorkerEvent::Connected("sim".into()));
        tab.tick(true, true, 1, &mut sink, &mut telemetry);
        assert_eq!(sink.0, vec![(1, ParamId::WorkMode.read_command())]);
        assert!(tab.engine.is_busy());

        // Another motor: the queue is dropped and everything is read from motor 2.
        tab.tick(true, true, 2, &mut sink, &mut telemetry);
        tab.on_event(&WorkerEvent::Response {
            request_id: 1,
            result: Err(crate::worker::RequestError::Timeout),
        });
        tab.tick(true, true, 2, &mut sink, &mut telemetry);
        assert_eq!(sink.0.last(), Some(&(2, ParamId::WorkMode.read_command())));
    }

    #[test]
    fn can_id_change_requests_motor_selection() {
        let mut tab = ConfigurationTab::default();
        let mut sink = Sink::default();
        let mut telemetry = MotorTelemetry::new(1);
        tab.engine.set_edit(ParamId::CanId, vec![9]);
        tab.run(Action::Write(ParamId::CanId));
        let requests = tab.tick(true, true, 1, &mut sink, &mut telemetry);
        assert!(requests.is_empty());
        tab.on_event(&ack(1, 1, 0x8B));
        let requests = tab.tick(true, true, 1, &mut sink, &mut telemetry);
        assert_eq!(requests, vec![AppRequest::SelectMotor(9)]);
    }

    #[test]
    fn bitrate_change_opens_reconnect_notice() {
        let mut tab = ConfigurationTab::default();
        let mut sink = Sink::default();
        let mut telemetry = MotorTelemetry::new(1);
        tab.engine.set_edit(ParamId::CanBitrate, vec![1]);
        tab.run(Action::Write(ParamId::CanBitrate));
        tab.tick(true, true, 1, &mut sink, &mut telemetry);
        tab.on_event(&ack(1, 1, 0x8A));
        tab.tick(true, true, 1, &mut sink, &mut telemetry);
        assert_eq!(tab.notice, Some(Notice::Bitrate(CanBitrate::K250)));
        assert_eq!(transport_bitrate(CanBitrate::K250), Some(Bitrate::K250));
    }

    #[test]
    fn combined_confirmation_lists_dangerous_values_only() {
        let ctx = WriteContext {
            motor_id: 1,
            enabled: false,
        };
        let values = vec![(ParamId::Current, vec![1000]), (ParamId::CanId, vec![3])];
        let text = combined_confirmation(&values, ctx).expect("CAN ID needs confirmation");
        assert!(text.starts_with("CAN ID = 3"), "{text}");
        assert_eq!(
            combined_confirmation(&values[..1], ctx),
            None,
            "current needs no confirmation"
        );
    }

    mod ui {
        use egui_kittest::Harness;
        use egui_kittest::kittest::{NodeT, Queryable};

        use super::*;
        use crate::worker::WorkerHandle;

        struct State {
            tab: ConfigurationTab,
            worker: WorkerHandle,
            telemetry: MotorTelemetry,
            motion: crate::motion::MotionSettings,
            connected: bool,
        }

        fn harness(tab: ConfigurationTab, connected: bool) -> Harness<'static, State> {
            let worker = WorkerHandle::spawn_with(
                Box::new(|_| Err(can_transport::TransportError::Disconnected)),
                Box::new(|| {}),
            );
            Harness::builder()
                .with_size(egui::vec2(1200.0, 900.0))
                .build_ui_state(
                    |ui, state: &mut State| {
                        let mut ctx = TabContext {
                            connected: state.connected,
                            motor_id: 1,
                            worker: &mut state.worker,
                            telemetry: &state.telemetry,
                            fleet: &[],
                            motion: &mut state.motion,
                            emergency_stop_requested: false,
                        };
                        state.tab.ui(ui, &mut ctx);
                    },
                    State {
                        tab,
                        worker,
                        telemetry: MotorTelemetry::new(1),
                        motion: crate::motion::MotionSettings::default(),
                        connected,
                    },
                )
        }

        /// A tab whose microstep was read as 16.
        fn tab_with_microstep() -> ConfigurationTab {
            let mut tab = ConfigurationTab::default();
            let mut sink = Sink::default();
            tab.engine.read(ParamId::Microstep);
            tab.engine.tick(true, true, &mut sink);
            tab.engine.on_event(&WorkerEvent::Response {
                request_id: 1,
                result: Ok(can_transport::Frame::with_crc(1, &[0x84, 16]).expect("frame")),
            });
            tab
        }

        #[test]
        fn changed_fields_are_highlighted() {
            let mut tab = tab_with_microstep();
            tab.engine.set_edit(ParamId::Microstep, vec![32]);
            let mut h = harness(tab, true);
            h.run();
            assert!(h.query_by_label("* Microstep").is_some());
            assert!(h.query_by_label("Microstep interpolation").is_some());
            assert!(h.query_by_label("Write changed (1)").is_some());
            assert!(h.query_by_label("Revert").is_some());
            h.get_by_label("Discard changes").click();
            h.run();
            assert!(h.query_by_label("Write changed (0)").is_some());
            assert!(h.query_by_label("* Microstep").is_none());
        }

        #[test]
        fn dangerous_writes_ask_for_confirmation() {
            let mut h = harness(ConfigurationTab::default(), true);
            h.run();
            let gate = Gate {
                connected: true,
                busy: false,
                running: false,
                enabled: false,
            };
            h.state_mut().tab.engine.set_edit(ParamId::CanId, vec![5]);
            h.state_mut().tab.request_write(gate, ParamId::CanId);
            h.run();
            assert!(h.query_by_label("Write CAN ID = 5?").is_some());
            h.get_by_label("Cancel").click();
            h.run();
            assert!(h.state().tab.confirm.is_none());
            assert!(!h.state().tab.engine.is_busy());

            h.get_by_label("Restore defaults...").click();
            h.run();
            assert!(h.query_by_label("Restore factory defaults?").is_some());
            h.get_by_label("Restore defaults").click();
            h.run();
            assert!(h.state().tab.engine.is_busy(), "restore queued");
        }

        #[test]
        fn disconnected_disables_reading_and_writing() {
            let mut h = harness(ConfigurationTab::default(), false);
            h.run();
            assert!(h.query_by_label_contains("Not connected").is_some());
            assert!(h.get_by_label("Read all").accesskit_node().is_disabled());
            assert!(
                h.get_by_label("Restore defaults...")
                    .accesskit_node()
                    .is_disabled()
            );
        }
    }
}
