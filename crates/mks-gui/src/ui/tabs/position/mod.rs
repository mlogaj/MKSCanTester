//! Position tab – relative and absolute point-to-point moves (#10).
//!
//! * [`model`] – modes, unit conversion, validation and command building (pure).
//! * [`tracker`] – follows a move from "sent" to completed / stopped / failed.
//!
//! The tab sends its commands directly through the worker and tracks them itself; it is
//! self-contained so it can be moved onto the shared motion helper of #9 later.

pub mod model;
pub mod tracker;

use std::time::{Duration, Instant};

use eframe::egui::{self, Color32, RichText};
use mks_protocol::{AckStatus, Command, MAX_SPEED_RPM, Microstep, Response};

use self::model::{MoveKind, MoveSpec, PlannedMove, QUICK_MOVES, Reference};
use self::tracker::{MovePhase, MoveTracker, REPLY_TIMEOUT};
use super::TabContext;
use crate::telemetry::PositionUnit;
use crate::ui::{DANGER, OK, PENDING};
use crate::worker::{RequestId, WorkerEvent};

/// State of the Position tab.
#[derive(Debug)]
pub struct PositionTab {
    kind: MoveKind,
    reference: Reference,
    unit: PositionUnit,
    value: f64,
    speed: u16,
    acc: u8,
    /// Deceleration used by the Stop button (0 = immediate).
    stop_acc: u8,
    tracker: MoveTracker,
    /// "Set current position as zero" confirmation dialog is open.
    confirm_zero: bool,
    /// Pending `92H` request and the result of the last one.
    zero_request: Option<RequestId>,
    zero_result: Option<Result<(), String>>,
}

impl Default for PositionTab {
    fn default() -> Self {
        Self {
            kind: MoveKind::default(),
            reference: Reference::default(),
            unit: PositionUnit::Degrees,
            value: 90.0,
            speed: model::DEFAULT_SPEED_RPM,
            acc: model::DEFAULT_ACC,
            stop_acc: model::DEFAULT_ACC,
            tracker: MoveTracker::default(),
            confirm_zero: false,
            zero_request: None,
            zero_result: None,
        }
    }
}

impl PositionTab {
    /// Processes a worker event (also while the tab is hidden).
    pub fn on_event(&mut self, event: &WorkerEvent) {
        self.tracker.on_event(event, Instant::now());
        match event {
            WorkerEvent::Response { request_id, result }
                if Some(*request_id) == self.zero_request =>
            {
                self.zero_request = None;
                self.zero_result = Some(match result {
                    Ok(frame) => match Response::decode(frame) {
                        Ok(Response::Ack {
                            status: AckStatus::Success,
                            ..
                        }) => Ok(()),
                        Ok(r) => Err(format!("motor answered: {r}")),
                        Err(e) => Err(format!("cannot decode answer: {e}")),
                    },
                    Err(e) => Err(e.to_string()),
                });
            }
            WorkerEvent::Disconnected { .. } => self.zero_request = None,
            _ => {}
        }
    }

    /// Shows the tab.
    pub fn ui(&mut self, ui: &mut egui::Ui, ctx: &mut TabContext<'_>) {
        if self
            .tracker
            .current()
            .is_some_and(|m| m.motor_id != ctx.motor_id && !m.phase.is_active())
        {
            self.tracker.clear();
        }
        let gate = Gate::new(ctx);
        let microstep = ctx.telemetry.microstep;

        egui::ScrollArea::vertical().show(ui, |ui| {
            ui.heading("Position");
            gate.hint(ui);
            ui.add_space(4.0);

            self.position_section(ui, ctx);
            ui.separator();
            ui.add_enabled_ui(gate.can_move && !self.tracker.is_active(), |ui| {
                self.move_section(ui, ctx, microstep);
                ui.add_space(6.0);
                self.quick_section(ui, ctx, microstep);
            });
            ui.separator();
            self.status_section(ui, ctx, &gate);
            ui.separator();
            ui.add_enabled_ui(gate.can_move && !self.tracker.is_active(), |ui| {
                self.zero_section(ui);
            });
        });
        self.zero_dialog(ui, ctx);

        if self.tracker.is_active() {
            ui.ctx().request_repaint_after(Duration::from_millis(100));
        }
    }

    fn spec(&self) -> MoveSpec {
        MoveSpec {
            kind: self.kind,
            reference: self.reference,
            unit: self.unit,
            value: self.value,
            speed: self.speed,
            acc: self.acc,
        }
    }

    /// Current position, target and remaining distance.
    fn position_section(&self, ui: &mut egui::Ui, ctx: &TabContext<'_>) {
        let telemetry = ctx.telemetry;
        let ms = telemetry.microstep;
        let current = telemetry.position.map(|s| s.value);
        let target = self.tracker.current().and_then(|m| m.target_counts);
        egui::Grid::new("position_values")
            .num_columns(2)
            .spacing([16.0, 4.0])
            .show(ui, |ui| {
                ui.label("Current position");
                ui.monospace(fmt_counts(current, self.unit, ms));
                ui.end_row();
                ui.label("Target");
                ui.monospace(fmt_counts(target, self.unit, ms));
                ui.end_row();
                ui.label("Remaining");
                let remaining = current.zip(target).map(|(c, t)| t - c);
                ui.monospace(fmt_counts(remaining, self.unit, ms));
                ui.end_row();
            });
        ui.weak(format!(
            "Microstep {} ({} pulses/rev), encoder 16384 counts/rev",
            ms.get(),
            mks_protocol::units::pulses_per_rev(ms)
        ));
    }

    /// Mode, target, speed, acceleration and the Move button.
    fn move_section(&mut self, ui: &mut egui::Ui, ctx: &mut TabContext<'_>, ms: Microstep) {
        ui.strong("Move");
        egui::Grid::new("position_move")
            .num_columns(2)
            .spacing([16.0, 6.0])
            .show(ui, |ui| {
                ui.label("Command");
                ui.horizontal(|ui| {
                    for kind in MoveKind::ALL {
                        ui.selectable_value(&mut self.kind, kind, kind.name());
                    }
                });
                ui.end_row();

                ui.label("Mode");
                ui.horizontal(|ui| {
                    for reference in Reference::ALL {
                        ui.selectable_value(&mut self.reference, reference, reference.name());
                    }
                });
                ui.end_row();

                ui.label(match self.reference {
                    Reference::Relative => "Distance",
                    Reference::Absolute => "Position",
                });
                ui.horizontal(|ui| {
                    let decimals = match self.unit {
                        PositionUnit::Pulses | PositionUnit::Counts => 0,
                        PositionUnit::Degrees => 2,
                        PositionUnit::Revolutions => 4,
                    };
                    let speed = match self.unit {
                        PositionUnit::Pulses | PositionUnit::Counts => 10.0,
                        PositionUnit::Degrees => 1.0,
                        PositionUnit::Revolutions => 0.01,
                    };
                    ui.add(
                        egui::DragValue::new(&mut self.value)
                            .speed(speed)
                            .max_decimals(decimals),
                    );
                    egui::ComboBox::from_id_salt("position_target_unit")
                        .selected_text(self.unit.name())
                        .show_ui(ui, |ui| {
                            for unit in PositionUnit::ALL {
                                ui.selectable_value(&mut self.unit, unit, unit.name());
                            }
                        });
                });
                ui.end_row();

                ui.label("Speed");
                ui.add(
                    egui::DragValue::new(&mut self.speed)
                        .range(1..=MAX_SPEED_RPM)
                        .suffix(" rpm"),
                );
                ui.end_row();

                ui.label("Acceleration");
                ui.add(egui::DragValue::new(&mut self.acc).range(0..=255))
                    .on_hover_text("0..=255; 0 = no ramp (manual 9.1)");
                ui.end_row();
            });

        let planned = model::plan(&self.spec(), ms);
        ui.horizontal(|ui| {
            ui.label("Sends:");
            match &planned {
                Ok(p) => {
                    ui.monospace(format!(
                        "{:02X}H  {}  (= {} counts)  @ {} rpm, acc {}",
                        p.command.code(),
                        model::describe_raw(self.kind, self.reference, p.raw),
                        p.counts,
                        self.speed,
                        self.acc
                    ))
                    .on_hover_text(p.command.to_string());
                }
                Err(e) => {
                    ui.colored_label(DANGER, e.to_string());
                }
            }
        });
        let button =
            egui::Button::new(RichText::new("Move").strong()).min_size([90.0, 26.0].into());
        let clicked = ui.add_enabled(planned.is_ok(), button).clicked();
        if let (true, Ok(p)) = (clicked, planned) {
            self.send_move(ctx, p, self.reference);
        }
    }

    fn quick_section(&mut self, ui: &mut egui::Ui, ctx: &mut TabContext<'_>, ms: Microstep) {
        ui.horizontal_wrapped(|ui| {
            ui.label("Quick:");
            for quick in QUICK_MOVES {
                let spec = quick.spec(self.kind, self.speed, self.acc);
                let planned = model::plan(&spec, ms);
                let hover = match &planned {
                    Ok(p) => format!("{}", p.command),
                    Err(e) => e.to_string(),
                };
                let clicked = ui
                    .add_enabled(planned.is_ok(), egui::Button::new(quick.label))
                    .on_hover_text(hover)
                    .clicked();
                if let (true, Ok(p)) = (clicked, planned) {
                    self.send_move(ctx, p, quick.reference);
                }
            }
        });
    }

    fn send_move(&mut self, ctx: &mut TabContext<'_>, planned: PlannedMove, reference: Reference) {
        let start = ctx.telemetry.position.map(|s| s.value);
        let target = planned.target_counts(reference, start);
        let request_id = ctx
            .worker
            .request(ctx.motor_id, planned.command, REPLY_TIMEOUT);
        self.tracker.start(
            ctx.motor_id,
            planned.command,
            request_id,
            target,
            Instant::now(),
        );
    }

    fn status_section(&mut self, ui: &mut egui::Ui, ctx: &mut TabContext<'_>, gate: &Gate) {
        ui.strong("Move status");
        let now = Instant::now();
        let (label, color, detail) = match self.tracker.current() {
            None => ("idle", ui.visuals().weak_text_color(), None),
            Some(m) => {
                let color = match &m.phase {
                    MovePhase::Completed => OK,
                    MovePhase::Failed(_) => DANGER,
                    MovePhase::Stopped(_) => PENDING,
                    _ => ui.visuals().strong_text_color(),
                };
                let reason = match &m.phase {
                    MovePhase::Failed(r) | MovePhase::Stopped(r) => format!(" – {r}"),
                    _ => String::new(),
                };
                let detail = format!(
                    "{:.1} s · {}{reason}",
                    m.elapsed(now).as_secs_f64(),
                    m.command
                );
                (m.phase.label(), color, Some(detail))
            }
        };
        ui.horizontal(|ui| {
            ui.label(RichText::new(label).strong().size(16.0).color(color));
            if let Some(detail) = detail {
                ui.label(detail);
            }
        });

        ui.horizontal(|ui| {
            let can_stop = gate.connected && self.tracker.is_active();
            let stop = egui::Button::new(RichText::new("Stop move").color(Color32::WHITE).strong())
                .fill(DANGER)
                .min_size([110.0, 26.0].into());
            let response = ui.add_enabled(can_stop, stop).on_hover_text(
                "Sends the running command again with speed 0 (manual 11.x.2): the motor \
                 decelerates with the given acceleration (0 = immediately). The global STOP \
                 (Esc) sends an emergency stop instead.",
            );
            if response.clicked() {
                self.send_stop(ctx);
            }
            ui.label("decel. acc");
            ui.add(egui::DragValue::new(&mut self.stop_acc).range(0..=255))
                .on_hover_text("Acceleration used for stopping; 0 = immediate stop");
        });
    }

    fn send_stop(&mut self, ctx: &mut TabContext<'_>) {
        let Some(m) = self.tracker.current() else {
            return;
        };
        let Some(stop) = model::stop_command(&m.command, self.stop_acc) else {
            return;
        };
        let request_id = ctx.worker.request(m.motor_id, stop, REPLY_TIMEOUT);
        self.tracker.stop_sent(request_id);
    }

    fn zero_section(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            if ui
                .button("Set current position as zero…")
                .on_hover_text("Sends 92H (manual 7.3.5); asks for confirmation first")
                .clicked()
            {
                self.confirm_zero = true;
            }
            if self.zero_request.is_some() {
                ui.spinner();
            }
            match &self.zero_result {
                Some(Ok(())) => {
                    ui.colored_label(OK, "zero point set");
                }
                Some(Err(e)) => {
                    ui.colored_label(DANGER, format!("set zero failed: {e}"));
                }
                None => {}
            }
        });
    }

    fn zero_dialog(&mut self, ui: &mut egui::Ui, ctx: &mut TabContext<'_>) {
        if !self.confirm_zero {
            return;
        }
        let modal =
            egui::Modal::new(egui::Id::unique("position_confirm_zero")).show(ui.ctx(), |ui| {
                ui.set_max_width(340.0);
                ui.heading("Set zero point?");
                ui.label(format!(
                    "The current position of motor {} becomes 0. Absolute targets and the \
                 displayed position refer to the new zero.",
                    ctx.motor_id
                ));
                ui.add_space(8.0);
                let mut decision = None;
                ui.horizontal(|ui| {
                    if ui.button("Set zero").clicked() {
                        decision = Some(true);
                    }
                    if ui.button("Cancel").clicked() {
                        decision = Some(false);
                    }
                });
                decision
            });
        let decision = modal.inner.or(modal.should_close().then_some(false));
        match decision {
            Some(true) => {
                self.confirm_zero = false;
                if ctx.connected {
                    self.zero_result = None;
                    self.zero_request = Some(ctx.worker.request(
                        ctx.motor_id,
                        Command::SetZero,
                        REPLY_TIMEOUT,
                    ));
                }
            }
            Some(false) => self.confirm_zero = false,
            None => {}
        }
    }
}

/// Whether moves may be started, and why not.
struct Gate {
    connected: bool,
    can_move: bool,
    hint: Option<&'static str>,
}

impl Gate {
    fn new(ctx: &TabContext<'_>) -> Self {
        let enabled = ctx.telemetry.enabled.map(|s| s.value);
        let (can_move, hint) = if !ctx.connected {
            (false, Some("Not connected – motion controls are disabled."))
        } else if enabled == Some(false) {
            (
                false,
                Some("Motor is disabled – enable it in the Control tab to move."),
            )
        } else if enabled.is_none() {
            (true, Some("Enable state not read yet."))
        } else {
            (true, None)
        };
        Self {
            connected: ctx.connected,
            can_move,
            hint,
        }
    }

    fn hint(&self, ui: &mut egui::Ui) {
        if let Some(hint) = self.hint {
            let color = if self.can_move { PENDING } else { DANGER };
            ui.colored_label(color, hint);
        }
    }
}

/// Formats an encoder value in `unit` with the raw counts, or a dash.
fn fmt_counts(counts: Option<i64>, unit: PositionUnit, ms: Microstep) -> String {
    match counts {
        Some(c) => format!("{} {} ({c} counts)", unit.format(c, ms), unit.label()),
        None => "–".into(),
    }
}
