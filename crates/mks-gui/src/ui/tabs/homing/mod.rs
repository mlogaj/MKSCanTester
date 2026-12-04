//! Homing tab – homing, zero position, limit switches and encoder calibration (#14).
//!
//! * [`params`] – home parameter editor model, read (`00H`) / write (`90H`, `94H`,
//!   `9AH`, `9EH`).
//! * [`tracker`] – follows a go-home run (`91H`) to success / failure / stop.
//! * [`calibration`] – encoder calibration (`80H`) with its mandatory confirmation.
//! * [`zero`] – "set current position as zero" (`92H`), shared with the Position tab.
//!
//! Section numbers refer to the *MKS SERVO42D/57D CAN User Manual V1.0.9*.

pub mod calibration;
pub mod params;
pub mod tracker;
pub mod zero;

use std::time::{Duration, Instant};

use eframe::egui::{self, Color32, RichText};
use mks_protocol::{
    Command, Direction, GoHomeMode, HomeMode, HomeState, MAX_SINGLE_TURN_SPEED, MAX_SPEED_RPM,
    Response, SingleTurnHomeMode, ZeroPointAction,
};

use self::calibration::{CalPhase, CalibrationDialog, CalibrationTracker};
use self::params::{Group, GroupState, HomeParamsSync, MAX_HOME_CURRENT_MA};
use self::tracker::{HomePhase, HomeTracker};
use self::zero::SetZeroControl;
use super::TabContext;
use crate::motion::{Rotation, WorkModeProbe};
use crate::telemetry::PositionUnit;
use crate::ui::{DANGER, OK, PENDING};
use crate::worker::{RequestId, WorkerEvent};

/// State of the Homing tab.
#[derive(Debug)]
pub struct HomingTab {
    params: HomeParamsSync,
    home_mode: GoHomeMode,
    home: HomeTracker,
    zero: SetZeroControl,
    cal_dialog: CalibrationDialog,
    calibration: CalibrationTracker,
    work_mode: WorkModeProbe,
    /// Manual `3BH` read and its result.
    status_request: Option<RequestId>,
    status_result: Option<Result<(HomeState, Option<HomeState>), String>>,
    /// `F7H` sent by the Stop button and its result.
    stop_request: Option<RequestId>,
    stop_result: Option<Result<(), String>>,
}

impl Default for HomingTab {
    fn default() -> Self {
        Self {
            params: HomeParamsSync::default(),
            home_mode: GoHomeMode::Home,
            home: HomeTracker::default(),
            zero: SetZeroControl::default(),
            cal_dialog: CalibrationDialog::default(),
            calibration: CalibrationTracker::default(),
            work_mode: WorkModeProbe::default(),
            status_request: None,
            status_result: None,
            stop_request: None,
            stop_result: None,
        }
    }
}

impl HomingTab {
    /// Processes a worker event (also while the tab is hidden).
    pub fn on_event(&mut self, event: &WorkerEvent) {
        let now = Instant::now();
        self.home.on_event(event, now);
        self.calibration.on_event(event, now);
        self.zero.on_event(event);
        self.params.on_event(event);
        self.work_mode.on_event(event);
        match event {
            WorkerEvent::Response { request_id, result }
                if Some(*request_id) == self.status_request =>
            {
                self.status_request = None;
                self.status_result = Some(match result {
                    Ok(frame) => match Response::decode(frame) {
                        Ok(Response::HomeStatus {
                            single_turn,
                            homing,
                        }) => Ok((single_turn, homing)),
                        Ok(r) => Err(format!("unexpected answer: {r}")),
                        Err(e) => Err(format!("cannot decode answer: {e}")),
                    },
                    Err(e) => Err(e.to_string()),
                });
            }
            WorkerEvent::Response { request_id, result }
                if Some(*request_id) == self.stop_request =>
            {
                self.stop_request = None;
                self.stop_result = Some(match result {
                    Ok(frame) => match Response::decode(frame) {
                        Ok(Response::Ack { status, .. }) if status.is_success() => Ok(()),
                        Ok(r) => Err(format!("motor answered: {r}")),
                        Err(e) => Err(format!("cannot decode answer: {e}")),
                    },
                    Err(e) => Err(e.to_string()),
                });
            }
            WorkerEvent::Connected(_) | WorkerEvent::Disconnected { .. } => {
                self.work_mode.reset();
                self.params.reset();
                self.status_request = None;
                self.stop_request = None;
            }
            _ => {}
        }
    }

    /// Shows the tab.
    pub fn ui(&mut self, ui: &mut egui::Ui, ctx: &mut TabContext<'_>) {
        let now = Instant::now();
        if ctx.connected {
            self.work_mode.ensure(ctx.worker, ctx.motor_id);
            if self.params.motor_id() != Some(ctx.motor_id) && !self.params.is_busy() {
                self.params.reset();
                self.params.read_all(ctx.worker, ctx.motor_id);
            }
            self.home.poll(ctx.worker, now);
        }
        self.calibration.tick(now);
        if self
            .home
            .current()
            .is_some_and(|r| r.motor_id != ctx.motor_id && !r.phase.is_active())
        {
            self.home.clear();
        }

        egui::ScrollArea::vertical().show(ui, |ui| {
            ui.heading("Homing");
            self.hints(ui, ctx);
            ui.add_space(4.0);
            ui.columns(2, |cols| {
                let [left, right] = cols else {
                    return;
                };
                self.switches_section(left, ctx);
                left.add_space(8.0);
                self.go_home_section(left, ctx, now);
                left.add_space(8.0);
                self.calibration_section(left, ctx, now);
                self.params_section(right, ctx);
            });
        });
        let busy = self.home.is_active() || self.calibration.is_active();
        self.zero.dialog(
            ui,
            "homing",
            ctx.connected && !busy,
            ctx.worker,
            ctx.motor_id,
        );
        self.calibration_dialog(ui, ctx, now);

        if busy || self.params.is_busy() {
            ui.ctx().request_repaint_after(Duration::from_millis(100));
        }
    }

    fn hints(&self, ui: &mut egui::Ui, ctx: &TabContext<'_>) {
        if !ctx.connected {
            ui.colored_label(
                DANGER,
                "Not connected - homing and calibration are disabled.",
            );
            return;
        }
        if ctx.telemetry.enabled.is_some_and(|s| !s.value) {
            ui.colored_label(
                PENDING,
                "Motor is disabled - enable it in the Control tab; go home is refused otherwise.",
            );
        }
        if let Some(Ok(mode)) = self.work_mode.result()
            && !mode.is_bus_mode()
        {
            ui.colored_label(
                DANGER,
                format!(
                    "Work mode {mode} is not a bus mode: go home (91H) requires SR_OPEN / \
                     SR_CLOSE / SR_vFOC (manual 7.4)."
                ),
            );
        }
    }

    /// IN_1 / IN_2 from the polled IO status (`34H`, manual 6.1).
    fn switches_section(&self, ui: &mut egui::Ui, ctx: &TabContext<'_>) {
        ui.group(|ui| {
            ui.strong("Limit / home switches");
            let io = ctx.telemetry.io.map(|s| s.value);
            let remap = self.params.form.limit_remap && self.params.is_known(Group::LimitRemap);
            let trigger = self
                .params
                .is_known(Group::Home)
                .then_some(self.params.form.home.trigger_high);
            let (in1, in2) = if remap {
                ("Left limit (EN pin)", "Right limit (DIR pin)")
            } else {
                ("IN_1 (home / left limit)", "IN_2 (right limit)")
            };
            egui::Grid::new("homing_switches")
                .num_columns(3)
                .spacing([12.0, 4.0])
                .show(ui, |ui| {
                    for (name, level) in [(in1, io.map(|v| v.in1())), (in2, io.map(|v| v.in2()))] {
                        ui.label(name);
                        switch_state(ui, level, trigger);
                        ui.end_row();
                    }
                });
            ui.weak(match trigger {
                Some(true) => "Closed = high level (homeTrig 1, 90H).",
                Some(false) => "Closed = low level (homeTrig 0, 90H).",
                None => "Trigger level not read yet: only the raw level is shown.",
            });
            if remap {
                ui.weak("Port remapping (9EH) is on: bit 0 / 1 of 34H are the EN / DIR pins.");
            }
        });
    }

    fn go_home_section(&mut self, ui: &mut egui::Ui, ctx: &mut TabContext<'_>, now: Instant) {
        ui.group(|ui| {
            ui.strong("Go home (91H)");
            let enabled = ctx.telemetry.enabled.map(|s| s.value);
            let bus_mode = self.work_mode.work_mode().map(|m| m.is_bus_mode());
            let can_home = ctx.connected
                && enabled != Some(false)
                && bus_mode != Some(false)
                && !self.home.is_active()
                && !self.calibration.is_active();
            ui.horizontal(|ui| {
                ui.selectable_value(&mut self.home_mode, GoHomeMode::Home, "Return to zero")
                    .on_hover_text(
                        "91H 00: search the origin with the configured method (switch, \
                         mechanical limit or single turn)",
                    );
                ui.selectable_value(
                    &mut self.home_mode,
                    GoHomeMode::CoordinateZero,
                    "Coordinate zeroing",
                )
                .on_hover_text(
                    "91H 01: run straight to the known zero point; requires a previous \
                     return to zero (manual 7.3.6 / 7.7)",
                );
            });
            ui.horizontal(|ui| {
                let go = egui::Button::new(RichText::new("Go home").strong())
                    .min_size([100.0, 28.0].into());
                if ui.add_enabled(can_home, go).clicked() {
                    self.stop_result = None;
                    self.home
                        .start(ctx.worker, ctx.motor_id, self.home_mode, Instant::now());
                }
                let stop =
                    egui::Button::new(RichText::new("Stop (F7H)").color(Color32::WHITE).strong())
                        .fill(DANGER)
                        .min_size([100.0, 28.0].into());
                let stop = ui
                    .add_enabled(ctx.connected && self.home.is_active(), stop)
                    .on_hover_text(
                        "The manual defines no command to abort homing; this sends the \
                         emergency stop F7H (9.2.3) to the motor, like the global STOP (Esc). \
                         Not recommended above 1000 rpm.",
                    );
                if stop.clicked() {
                    self.stop_request = Some(ctx.worker.request(
                        ctx.motor_id,
                        Command::EmergencyStop { priority: false },
                        tracker::REPLY_TIMEOUT,
                    ));
                }
                match &self.stop_result {
                    Some(Ok(())) => {
                        ui.colored_label(OK, "emergency stop OK");
                    }
                    Some(Err(e)) => {
                        ui.colored_label(DANGER, format!("emergency stop: {e}"));
                    }
                    None => {}
                }
            });
            self.home_status_line(ui, now);
            self.home_status_read(ui, ctx);
            let pos = ctx.telemetry.position.map(|s| s.value);
            ui.horizontal(|ui| {
                ui.label("Position:");
                ui.monospace(match pos {
                    Some(c) => format!(
                        "{} deg ({c} counts)",
                        PositionUnit::Degrees.format(c, ctx.telemetry.microstep)
                    ),
                    None => "-".into(),
                });
            });
            ui.add_space(4.0);
            let busy = self.home.is_active() || self.calibration.is_active();
            self.zero.button(ui, ctx.connected && !busy);
        });
    }

    fn home_status_line(&self, ui: &mut egui::Ui, now: Instant) {
        let (label, color, detail) = match self.home.current() {
            None => ("idle", ui.visuals().weak_text_color(), String::new()),
            Some(run) => {
                let color = match run.phase {
                    HomePhase::Completed => OK,
                    HomePhase::Failed(_) => DANGER,
                    HomePhase::Stopped(_) => PENDING,
                    _ => ui.visuals().strong_text_color(),
                };
                let reason = match &run.phase {
                    HomePhase::Failed(r) | HomePhase::Stopped(r) => format!(" - {r}"),
                    _ => String::new(),
                };
                let mode = match run.mode {
                    GoHomeMode::Home => "return to zero",
                    _ => "coordinate zeroing",
                };
                (
                    run.phase.label(),
                    color,
                    format!("{:.1} s - {mode}{reason}", run.elapsed(now).as_secs_f64()),
                )
            }
        };
        ui.horizontal_wrapped(|ui| {
            ui.label("Status:");
            if self.home.is_active() {
                ui.spinner();
            }
            ui.label(RichText::new(label).strong().size(16.0).color(color));
            ui.label(detail);
        });
    }

    fn home_status_read(&mut self, ui: &mut egui::Ui, ctx: &mut TabContext<'_>) {
        ui.horizontal_wrapped(|ui| {
            let read = ui
                .add_enabled(
                    ctx.connected && self.status_request.is_none(),
                    egui::Button::new("Read home status (3BH)"),
                )
                .on_hover_text("status1 = single-turn, status2 = homing (manual 5.1.8)");
            if read.clicked() {
                self.status_request = Some(ctx.worker.request(
                    ctx.motor_id,
                    Command::ReadHomeStatus,
                    tracker::REPLY_TIMEOUT,
                ));
            }
            match &self.status_result {
                Some(Ok((single, homing))) => {
                    let homing = homing.map_or("-".to_string(), |h| h.to_string());
                    ui.label(format!("homing: {homing}, single-turn: {single}"));
                }
                Some(Err(e)) => {
                    ui.colored_label(DANGER, e);
                }
                None => {}
            }
        });
    }

    fn calibration_section(&mut self, ui: &mut egui::Ui, ctx: &mut TabContext<'_>, now: Instant) {
        ui.group(|ui| {
            ui.strong("Encoder calibration (80H)");
            ui.colored_label(
                DANGER,
                RichText::new(
                    "WARNING: the motor must be unloaded - nothing attached to the shaft. \
                     It rotates by itself during calibration.",
                )
                .strong(),
            );
            let running = ctx.telemetry.is_running();
            let can_cal = ctx.connected
                && !running
                && !self.home.is_active()
                && !self.calibration.is_active();
            ui.horizontal(|ui| {
                let response = ui
                    .add_enabled(can_cal, egui::Button::new("Calibrate encoder..."))
                    .on_hover_text(
                        "Opens a confirmation dialog first. Disabled while the motor moves, \
                         homes or calibrates.",
                    );
                if response.clicked() {
                    self.cal_dialog.open();
                }
                if running && ctx.connected {
                    ui.weak("motor is moving");
                }
            });
            let Some(run) = self.calibration.current() else {
                return;
            };
            let color = match run.phase {
                CalPhase::Success => OK,
                CalPhase::Failed(_) => DANGER,
                _ => ui.visuals().strong_text_color(),
            };
            ui.horizontal_wrapped(|ui| {
                if run.phase.is_active() {
                    ui.spinner();
                }
                ui.label(RichText::new(run.phase.label()).strong().color(color));
                ui.label(format!("{:.1} s", run.elapsed(now).as_secs_f64()));
                if let CalPhase::Failed(reason) = &run.phase {
                    ui.label(reason);
                }
            });
            if run.phase.is_active() {
                ui.weak(
                    "Do not touch the shaft or power off. The manual defines no abort command.",
                );
            }
        });
    }

    fn calibration_dialog(&mut self, ui: &mut egui::Ui, ctx: &mut TabContext<'_>, now: Instant) {
        if !self.cal_dialog.is_open() {
            return;
        }
        let motor_id = ctx.motor_id;
        let modal =
            egui::Modal::new(egui::Id::unique("homing_confirm_calibration")).show(ui.ctx(), |ui| {
                ui.set_max_width(400.0);
                ui.heading("Calibrate encoder?");
                ui.colored_label(
                    DANGER,
                    RichText::new("The motor will rotate by itself.").strong(),
                );
                ui.label(format!(
                    "Motor {motor_id} runs its encoder calibration (80H, manual 5.2.1). The \
                     motor must be unloaded: remove belts, couplings and loads from the \
                     shaft. The manual recommends calibrating before installing the motor \
                     into the machine. A failed or disturbed calibration degrades closed-loop \
                     operation until it is repeated."
                ));
                ui.add_space(6.0);
                ui.checkbox(
                    &mut self.cal_dialog.unloaded,
                    "I confirm the motor is unloaded and free to rotate",
                );
                ui.add_space(8.0);
                let mut decision = None;
                ui.horizontal(|ui| {
                    let start =
                        egui::Button::new(RichText::new("Start calibration").color(Color32::WHITE))
                            .fill(DANGER);
                    if ui
                        .add_enabled(self.cal_dialog.can_confirm(), start)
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
                if let Some(token) = self.cal_dialog.confirm()
                    && ctx.connected
                {
                    self.calibration.start(token, ctx.worker, motor_id, now);
                }
            }
            Some(false) => self.cal_dialog.cancel(),
            None => {}
        }
    }

    fn params_section(&mut self, ui: &mut egui::Ui, ctx: &mut TabContext<'_>) {
        ui.group(|ui| {
            ui.horizontal(|ui| {
                ui.strong("Homing parameters");
                let read = ui
                    .add_enabled(
                        ctx.connected && !self.params.is_busy(),
                        egui::Button::new("Read all"),
                    )
                    .on_hover_text("Reads 90H, 94H, 9AH and 9EH with 00H (manual 5.1.10)");
                if read.clicked() {
                    self.params.read_all(ctx.worker, ctx.motor_id);
                }
                if self.params.is_busy() {
                    ui.spinner();
                }
            });
            let editable = !self.home.is_active() && !self.calibration.is_active();
            for group in Group::ALL {
                ui.separator();
                self.group_header(ui, ctx, group, editable);
                ui.add_enabled_ui(editable && !self.params.state(group).is_busy(), |ui| {
                    self.group_fields(ui, group);
                });
            }
        });
    }

    fn group_header(
        &mut self,
        ui: &mut egui::Ui,
        ctx: &mut TabContext<'_>,
        group: Group,
        editable: bool,
    ) {
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new(group.title()).strong());
            let idle = ctx.connected && !self.params.state(group).is_busy();
            if ui
                .add_enabled(idle, egui::Button::new("Read").small())
                .clicked()
            {
                self.params.read(ctx.worker, ctx.motor_id, group);
            }
            let write = ui
                .add_enabled(idle && editable, egui::Button::new("Write").small())
                .on_hover_text(self.params.form.command(group).to_string());
            if write.clicked() {
                self.params.write(ctx.worker, ctx.motor_id, group);
            }
            match self.params.state(group) {
                GroupState::Unknown => {
                    ui.weak("defaults (not read)");
                }
                GroupState::Reading => {
                    ui.weak("reading...");
                }
                GroupState::Writing => {
                    ui.weak("writing...");
                }
                GroupState::Read => {
                    ui.colored_label(OK, "read");
                }
                GroupState::Written => {
                    ui.colored_label(OK, "written");
                }
                GroupState::Error(e) => {
                    ui.colored_label(DANGER, e);
                }
            }
        });
        if group == Group::Home && self.params.state(group) == &GroupState::Written {
            ui.colored_label(
                PENDING,
                "Run \"Go home\" once after changing the limit parameters (manual 7.3.2).",
            );
        }
    }

    fn group_fields(&mut self, ui: &mut egui::Ui, group: Group) {
        let form = &mut self.params.form;
        egui::Grid::new(("homing_params", group.code()))
            .num_columns(2)
            .spacing([12.0, 4.0])
            .show(ui, |ui| match group {
                Group::Home => {
                    let h = &mut form.home;
                    ui.label("Trigger level");
                    ui.horizontal(|ui| {
                        ui.selectable_value(&mut h.trigger_high, false, "Low when closed");
                        ui.selectable_value(&mut h.trigger_high, true, "High when closed");
                    });
                    ui.end_row();
                    ui.label("Direction");
                    direction(ui, &mut h.dir);
                    ui.end_row();
                    ui.label("Speed");
                    ui.add(
                        egui::DragValue::new(&mut h.speed)
                            .range(1..=MAX_SPEED_RPM)
                            .suffix(" rpm"),
                    );
                    ui.end_row();
                    ui.label("End limit");
                    ui.checkbox(&mut h.end_limit, "enabled")
                        .on_hover_text("Limit function (EndLimit, manual 3.17 / 7.3.2)");
                    ui.end_row();
                    ui.label("Method");
                    egui::ComboBox::from_id_salt("homing_mode")
                        .selected_text(h.mode.to_string())
                        .show_ui(ui, |ui| {
                            for m in [
                                HomeMode::Switch,
                                HomeMode::MechanicalLimit,
                                HomeMode::SingleTurn,
                            ] {
                                ui.selectable_value(&mut h.mode, m, m.to_string());
                            }
                        });
                    ui.end_row();
                }
                Group::OffsetCurrent => {
                    ui.label("Origin offset");
                    ui.horizontal(|ui| {
                        ui.add(egui::DragValue::new(&mut form.offset).range(0..=0x00FF_FFFF));
                        ui.weak(format!(
                            "counts = {:.1} deg",
                            params::offset_degrees(form.offset)
                        ));
                    });
                    ui.end_row();
                    ui.label("Homing current");
                    ui.add(
                        egui::DragValue::new(&mut form.current_ma)
                            .range(0..=MAX_HOME_CURRENT_MA)
                            .speed(10)
                            .suffix(" mA"),
                    )
                    .on_hover_text("Keep it as low as possible (manual 3.16.5)");
                    ui.end_row();
                    ui.label("");
                    ui.weak("Only used by mechanical-limit homing.");
                    ui.end_row();
                }
                Group::SingleTurn => {
                    let s = &mut form.single_turn;
                    ui.label("Method");
                    ui.horizontal(|ui| {
                        for m in [
                            SingleTurnHomeMode::Disabled,
                            SingleTurnHomeMode::DirMode,
                            SingleTurnHomeMode::NearMode,
                        ] {
                            ui.selectable_value(&mut s.mode, m, m.to_string());
                        }
                    });
                    ui.end_row();
                    ui.label("Zero point");
                    ui.horizontal(|ui| {
                        for z in [
                            ZeroPointAction::Keep,
                            ZeroPointAction::Set,
                            ZeroPointAction::Clear,
                        ] {
                            ui.selectable_value(&mut s.zero, z, z.to_string());
                        }
                    });
                    ui.end_row();
                    ui.label("Speed level");
                    ui.add(egui::DragValue::new(&mut s.speed).range(0..=MAX_SINGLE_TURN_SPEED))
                        .on_hover_text("0..=4, higher is faster");
                    ui.end_row();
                    ui.label("Direction");
                    direction(ui, &mut s.dir);
                    ui.end_row();
                }
                Group::LimitRemap => {
                    ui.label("Remap");
                    ui.checkbox(
                        &mut form.limit_remap,
                        "Left limit -> EN, right limit -> DIR",
                    )
                    .on_hover_text(
                        "Bus mode only. COM must be connected to the matching high level \
                             (manual 7.3.1).",
                    );
                    ui.end_row();
                }
            });
    }
}

/// CW / CCW selector.
fn direction(ui: &mut egui::Ui, dir: &mut Direction) {
    ui.horizontal(|ui| {
        for d in [Direction::Cw, Direction::Ccw] {
            ui.selectable_value(dir, d, Rotation::from(d).label());
        }
    });
}

/// A painted dot plus the switch state text.
fn switch_state(ui: &mut egui::Ui, level: Option<bool>, trigger_high: Option<bool>) {
    let closed = level.zip(trigger_high).map(|(l, t)| l == t);
    let color = match (level, closed) {
        (None, _) => ui.visuals().weak_text_color(),
        (_, Some(true)) => PENDING,
        (_, Some(false)) => OK,
        (Some(true), None) => ui.visuals().strong_text_color(),
        (Some(false), None) => ui.visuals().weak_text_color(),
    };
    ui.horizontal(|ui| {
        let (rect, _) = ui.allocate_exact_size(egui::vec2(12.0, 12.0), egui::Sense::hover());
        ui.painter().circle_filled(rect.center(), 5.0, color);
        let text = match (level, closed) {
            (None, _) => "-".to_string(),
            (Some(l), None) => format!("level {}", if l { "high" } else { "low" }),
            (Some(l), Some(c)) => format!(
                "{} (level {})",
                if c { "CLOSED" } else { "open" },
                if l { "high" } else { "low" }
            ),
        };
        ui.label(text);
    });
}

#[cfg(test)]
mod tests {
    use egui_kittest::Harness;
    use egui_kittest::kittest::{NodeT, Queryable};

    use super::*;
    use crate::worker::WorkerHandle;

    struct State {
        tab: HomingTab,
        worker: WorkerHandle,
        telemetry: crate::telemetry::MotorTelemetry,
        motion: crate::motion::MotionSettings,
    }

    fn harness() -> Harness<'static, State> {
        let state = State {
            tab: HomingTab::default(),
            // Never connects: every request is answered "not connected".
            worker: WorkerHandle::spawn_with(
                Box::new(|_| Err(can_transport::TransportError::Disconnected)),
                Box::new(|| {}),
            ),
            telemetry: crate::telemetry::MotorTelemetry::new(1),
            motion: crate::motion::MotionSettings::default(),
        };
        Harness::builder()
            .with_size(egui::vec2(1100.0, 800.0))
            .build_ui_state(
                |ui, state: &mut State| {
                    let mut ctx = TabContext {
                        connected: true,
                        motor_id: 1,
                        worker: &mut state.worker,
                        telemetry: &state.telemetry,
                        fleet: &[],
                        motion: &mut state.motion,
                        emergency_stop_requested: false,
                    };
                    state.tab.ui(ui, &mut ctx);
                },
                state,
            )
    }

    #[test]
    fn calibration_needs_the_confirmation_check_box() {
        let mut h = harness();
        h.run_steps(2);
        assert!(
            h.query_by_label_contains("WARNING: the motor must be unloaded")
                .is_some()
        );
        h.get_by_label("Calibrate encoder...").click();
        h.run_steps(2);
        assert!(h.state().tab.cal_dialog.is_open());
        assert!(h.query_by_label("Calibrate encoder?").is_some());

        // Without the check box the start button is disabled and nothing is sent.
        let start = h.get_by_label("Start calibration");
        assert!(start.accesskit_node().is_disabled());
        start.click();
        h.run_steps(2);
        assert!(h.state().tab.calibration.current().is_none());
        assert!(h.state().tab.cal_dialog.is_open());

        h.get_by_label("I confirm the motor is unloaded and free to rotate")
            .click();
        h.run_steps(2);
        assert!(h.state().tab.cal_dialog.unloaded);
        h.get_by_label("Start calibration").click();
        h.run_steps(2);
        assert!(!h.state().tab.cal_dialog.is_open());
        assert!(h.state().tab.calibration.current().is_some());
    }

    #[test]
    fn cancel_closes_the_dialog_without_calibrating() {
        let mut h = harness();
        h.run_steps(2);
        h.get_by_label("Calibrate encoder...").click();
        h.run_steps(2);
        h.get_by_label("I confirm the motor is unloaded and free to rotate")
            .click();
        h.run_steps(2);
        h.get_by_label("Cancel").click();
        h.run_steps(2);
        assert!(!h.state().tab.cal_dialog.is_open());
        assert!(h.state().tab.calibration.current().is_none());
    }
}
