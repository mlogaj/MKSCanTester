//! Control tab – enable, jog, speed mode, stop (#9).
//!
//! # Safety rules
//!
//! * **Jog** runs only while a jog button is held; it stops (decelerating with the jog
//!   acc) on release, when the pointer leaves the button, when the window loses focus,
//!   when another tab is selected ([`ControlTab::on_hidden`]) and when the selected motor
//!   changes. After such a stop it restarts only on a new press. See
//!   [`crate::motion::jog`].
//! * On **disconnect** the application already sends an emergency stop to the stop
//!   targets; the tab forgets jog/speed-mode state without sending anything.
//! * An **emergency stop** frame sent by anyone (button here, global STOP, `Esc`, the
//!   communication-timeout rule) cancels the jog and the speed-mode run state.
//! * A **speed-mode run** started here keeps running when the tab is switched (it is an
//!   explicit, continuous command – the status panel shows it and STOP/`Esc` stop it), but
//!   it is stopped (decelerating) when the selected motor changes, because STOP only
//!   reaches the selected motor.
//! * All speeds are capped by the soft speed limit (settings, default
//!   [`crate::motion::DEFAULT_SOFT_LIMIT_RPM`] rpm) and the manual's 3000 rpm.

use std::time::{Duration, Instant};

use eframe::egui::{self, Color32, RichText, Sense};
use mks_protocol::{Command, Direction, MAX_SPEED_RPM};

use super::TabContext;
use crate::motion::jog::{Jog, JogInput};
use crate::motion::{
    MotionSettings, MotionTracker, Outcome, Rotation, WorkModeProbe, acc_description, enable,
    speed_mode, stop_speed_mode,
};
use crate::ui::{DANGER, OK, PENDING};
use crate::worker::WorkerEvent;

/// Repaint interval while a jog runs, so that focus/pointer changes are seen promptly.
const JOG_REPAINT: Duration = Duration::from_millis(50);

/// Size of the jog buttons.
const JOG_BUTTON: egui::Vec2 = egui::vec2(130.0, 52.0);

/// State of the Control tab.
#[derive(Debug, Default)]
pub struct ControlTab {
    tracker: MotionTracker,
    jog: Jog,
    /// Motor on which a speed-mode run was started from this tab (until stopped).
    speed_run: Option<u16>,
    work_mode: WorkModeProbe,
}

impl ControlTab {
    /// Handles a worker event (also while the tab is hidden).
    pub fn on_event(&mut self, event: &WorkerEvent) {
        self.tracker.on_event(event, Instant::now());
        self.work_mode.on_event(event);
        match event {
            WorkerEvent::FrameTx { frame, .. } => {
                if matches!(Command::decode(frame), Ok(Command::EmergencyStop { .. })) {
                    self.jog.abort();
                    self.speed_run = None;
                }
            }
            WorkerEvent::Disconnected { .. } | WorkerEvent::Connected(_) => {
                self.jog.abort();
                self.speed_run = None;
                self.work_mode.reset();
            }
            _ => {}
        }
    }

    /// Called every frame while another tab is shown: stops a running jog.
    pub fn on_hidden(&mut self, ctx: &mut TabContext<'_>) {
        if self.jog.running().is_none() {
            return;
        }
        let input = JogInput {
            motor_id: ctx.motor_id,
            pressed: None,
            pointer_inside: false,
            allowed: false,
        };
        self.update_jog(ctx, &input);
    }

    /// Shows the tab.
    pub fn ui(&mut self, ui: &mut egui::Ui, ctx: &mut TabContext<'_>) {
        let now = Instant::now();
        if ctx.connected {
            self.work_mode.ensure(ctx.worker, ctx.motor_id);
        } else {
            self.jog.abort();
            self.speed_run = None;
        }
        self.stop_run_on_other_motor(ctx, now);
        let limit = ctx.motion.limit();
        ctx.motion.speed_rpm = limit.clamp(ctx.motion.speed_rpm).max(1);
        ctx.motion.jog_speed_rpm = limit.clamp(ctx.motion.jog_speed_rpm).max(1);

        egui::ScrollArea::vertical().show(ui, |ui| {
            ui.add_space(4.0);
            ui.horizontal(|ui| {
                ui.heading("Control");
                ui.label(RichText::new(format!("motor ID {}", ctx.motor_id)).weak());
            });
            self.hints(ui, ctx);
            ui.add_space(6.0);
            ui.add_enabled_ui(ctx.connected, |ui| {
                self.enable_section(ui, ctx);
                ui.add_space(6.0);
                self.jog_section(ui, ctx);
                ui.add_space(6.0);
                self.speed_section(ui, ctx);
                ui.add_space(8.0);
                self.emergency_stop_button(ui, ctx);
            });
            ui.add_space(8.0);
            self.status_section(ui, ctx);
            ui.add_space(6.0);
            limits_section(ui, ctx.motion);
        });
    }

    /// Reason texts and warnings above the controls.
    fn hints(&self, ui: &mut egui::Ui, ctx: &TabContext<'_>) {
        if !ctx.connected {
            ui.colored_label(
                PENDING,
                "Not connected – connect to an interface to use the motion controls.",
            );
            return;
        }
        if ctx.telemetry.enabled.is_some_and(|s| !s.value) {
            ui.colored_label(
                PENDING,
                "Motor is disabled – enable it first; motion commands are refused otherwise.",
            );
        }
        match self.work_mode.result() {
            Some(Ok(mode)) if !mode.is_bus_mode() => {
                ui.colored_label(
                    DANGER,
                    format!(
                        "Work mode {mode} is not a bus mode: the motor refuses enable and \
                         motion commands. Switch it to SR_OPEN / SR_CLOSE / SR_vFOC \
                         (menu \"Mode\" on the driver or the Configuration tab)."
                    ),
                );
            }
            Some(Ok(mode)) => {
                let max = mode.max_rpm();
                if ctx.motion.speed_rpm > max || ctx.motion.jog_speed_rpm > max {
                    ui.colored_label(
                        PENDING,
                        format!("Work mode {mode} limits the speed to {max} rpm (manual 9.1)."),
                    );
                }
            }
            _ => {}
        }
    }

    fn enable_section(&mut self, ui: &mut egui::Ui, ctx: &mut TabContext<'_>) {
        ui.group(|ui| {
            ui.horizontal(|ui| {
                // While an enable/disable command is pending, show what was requested.
                let pending = self.tracker.last().and_then(|l| match l.command {
                    Command::Enable(v) if l.outcome == Outcome::Pending => Some(v),
                    _ => None,
                });
                let known = ctx.telemetry.enabled.map(|s| s.value);
                let mut on = pending.or(known).unwrap_or(false);
                let text = match (pending, known) {
                    (Some(true), _) => "Enabling…",
                    (Some(false), _) => "Disabling…",
                    (None, Some(true)) => "Enabled",
                    (None, Some(false)) => "Disabled",
                    (None, None) => "Enable state unknown",
                };
                let response = ui
                    .toggle_value(&mut on, RichText::new(text).size(16.0))
                    .on_hover_text(
                        "Enable (F3H): the driver holds the shaft. Disable releases it \
                         (a running motor coasts). Reflects the polled enable state (3AH).",
                    );
                if response.clicked() {
                    self.tracker
                        .send(ctx.worker, ctx.motor_id, enable(on), Instant::now());
                }
                ui.separator();
                ui.label("Work mode:");
                match self.work_mode.result() {
                    None if self.work_mode.is_pending() => {
                        ui.weak("reading…");
                    }
                    None => {
                        ui.weak("–");
                    }
                    Some(Ok(mode)) if mode.is_bus_mode() => {
                        ui.colored_label(OK, mode.to_string());
                    }
                    Some(Ok(mode)) => {
                        ui.colored_label(DANGER, format!("{mode} (not a bus mode)"));
                    }
                    Some(Err(e)) => {
                        ui.weak(format!("unknown ({e})"));
                    }
                }
                if ui
                    .small_button("Re-read")
                    .on_hover_text("Read the work mode again")
                    .clicked()
                {
                    self.work_mode.reset();
                }
            });
        });
    }

    fn jog_section(&mut self, ui: &mut egui::Ui, ctx: &mut TabContext<'_>) {
        ui.group(|ui| {
            ui.label(RichText::new("Jog").strong());
            let running = self.jog.running().map(|(_, d)| d);
            let mut pressed = None;
            let mut pointer_inside = false;
            ui.horizontal(|ui| {
                let pointer = ui.input(|i| i.pointer.latest_pos());
                for (dir, text) in [(Direction::Ccw, "«  CCW"), (Direction::Cw, "CW  »")] {
                    let button = egui::Button::new(RichText::new(text).size(18.0))
                        .min_size(JOG_BUTTON)
                        .selected(running == Some(dir))
                        .sense(Sense::click_and_drag());
                    let response = ui.add(button).on_hover_text(
                        "Hold to run, release to stop. Also stops when the pointer leaves the \
                         button, the window loses focus or another tab is selected.",
                    );
                    if response.is_pointer_button_down_on() {
                        pressed = Some(dir);
                        pointer_inside = pointer.is_some_and(|p| response.rect.contains(p));
                    }
                }
                ui.add_space(12.0);
                ui.vertical(|ui| {
                    let max = ctx.motion.limit().max_rpm();
                    ui.horizontal(|ui| {
                        ui.label("Jog speed");
                        ui.add(
                            egui::DragValue::new(&mut ctx.motion.jog_speed_rpm)
                                .range(1..=max)
                                .suffix(" rpm"),
                        );
                        ui.label("acc");
                        ui.add(egui::DragValue::new(&mut ctx.motion.jog_acc).range(0..=255))
                            .on_hover_text(acc_help(ctx.motion.jog_acc));
                    });
                    let status = match (self.jog.running(), self.jog.is_latched()) {
                        (Some((_, dir)), _) => {
                            RichText::new(format!("Jogging {}", Rotation::from(dir).label()))
                                .color(OK)
                        }
                        (None, true) if pressed.is_some() => {
                            RichText::new("Stopped – release the button to jog again")
                                .color(PENDING)
                        }
                        _ => RichText::new("Hold a button to jog").weak(),
                    };
                    ui.label(status);
                });
            });
            let focused = ui.input(|i| i.focused);
            let input = JogInput {
                motor_id: ctx.motor_id,
                pressed,
                pointer_inside,
                allowed: ctx.connected && focused && ui.is_enabled(),
            };
            self.update_jog(ctx, &input);
            if self.jog.running().is_some() {
                ui.ctx().request_repaint_after(JOG_REPAINT);
            }
        });
    }

    fn speed_section(&mut self, ui: &mut egui::Ui, ctx: &mut TabContext<'_>) {
        ui.group(|ui| {
            ui.label(RichText::new("Speed mode").strong());
            let max = ctx.motion.limit().max_rpm();
            egui::Grid::new("speed_mode_grid")
                .num_columns(2)
                .spacing([12.0, 6.0])
                .show(ui, |ui| {
                    ui.label("Direction");
                    ui.horizontal(|ui| {
                        ui.radio_value(&mut ctx.motion.speed_dir, Rotation::Cw, "CW");
                        ui.radio_value(&mut ctx.motion.speed_dir, Rotation::Ccw, "CCW");
                    });
                    ui.end_row();

                    ui.label("Speed");
                    ui.add(
                        egui::Slider::new(&mut ctx.motion.speed_rpm, 1..=max)
                            .suffix(" rpm")
                            .clamping(egui::SliderClamping::Always),
                    )
                    .on_hover_text(format!(
                        "1–{max} rpm (manual: 0–{MAX_SPEED_RPM}; the soft limit is set below)"
                    ));
                    ui.end_row();

                    ui.label("Acceleration");
                    ui.horizontal(|ui| {
                        ui.add(egui::Slider::new(&mut ctx.motion.speed_acc, 0..=255))
                            .on_hover_text(acc_help(ctx.motion.speed_acc));
                        ui.weak(acc_description(ctx.motion.speed_acc));
                    });
                    ui.end_row();
                });
            ui.add_space(4.0);
            ui.horizontal(|ui| {
                let start = egui::Button::new(RichText::new("Start").size(16.0))
                    .min_size(egui::vec2(110.0, 34.0));
                if ui
                    .add(start)
                    .on_hover_text("Run continuously in speed mode (F6H) until stopped")
                    .clicked()
                {
                    let m = &*ctx.motion;
                    let command =
                        speed_mode(m.speed_dir.into(), m.speed_rpm, m.speed_acc, m.limit());
                    self.tracker
                        .send(ctx.worker, ctx.motor_id, command, Instant::now());
                    self.speed_run = Some(ctx.motor_id);
                }
                let stop = egui::Button::new(RichText::new("Stop (decelerate)").size(16.0))
                    .min_size(egui::vec2(160.0, 34.0));
                if ui
                    .add(stop)
                    .on_hover_text(
                        "Speed 0 with the acceleration above: decelerates to standstill \
                         (acc 0 stops immediately)",
                    )
                    .clicked()
                {
                    let command = stop_speed_mode(ctx.motion.speed_acc);
                    self.tracker
                        .send(ctx.worker, ctx.motor_id, command, Instant::now());
                    self.speed_run = None;
                }
            });
        });
    }

    fn emergency_stop_button(&mut self, ui: &mut egui::Ui, ctx: &mut TabContext<'_>) {
        let text = RichText::new("EMERGENCY STOP  (Esc)")
            .size(20.0)
            .strong()
            .color(Color32::WHITE);
        let button = egui::Button::new(text)
            .fill(DANGER)
            .min_size(egui::vec2(ui.available_width().min(420.0), 48.0));
        if ui
            .add(button)
            .on_hover_text("F7H to all stop targets, like the STOP button in the top bar")
            .clicked()
        {
            self.jog.abort();
            self.speed_run = None;
            ctx.request_emergency_stop();
        }
    }

    fn status_section(&self, ui: &mut egui::Ui, ctx: &TabContext<'_>) {
        ui.group(|ui| {
            egui::Grid::new("control_status_grid")
                .num_columns(2)
                .spacing([12.0, 4.0])
                .show(ui, |ui| {
                    let t = ctx.telemetry;
                    ui.label("Speed");
                    ui.monospace(
                        t.speed_rpm
                            .map_or("–".into(), |s| format!("{:>6} rpm", s.value)),
                    );
                    ui.end_row();

                    ui.label("State");
                    match t.motor_status {
                        Some(s) if t.is_running() => {
                            ui.colored_label(OK, format!("running ({})", s.value))
                        }
                        Some(s) => ui.label(s.value.to_string()),
                        None => ui.weak("–"),
                    };
                    ui.end_row();

                    ui.label("Last command");
                    match self.tracker.last() {
                        Some(last) => {
                            let color = if last.outcome.is_failure() {
                                DANGER
                            } else if last.outcome == Outcome::Pending {
                                PENDING
                            } else {
                                ui.visuals().strong_text_color()
                            };
                            let other_motor = if last.motor_id == ctx.motor_id {
                                String::new()
                            } else {
                                format!(" (motor {})", last.motor_id)
                            };
                            ui.label(
                                RichText::new(format!(
                                    "{}{other_motor}: {}",
                                    last.label(),
                                    last.describe()
                                ))
                                .color(color),
                            );
                        }
                        None => {
                            ui.weak("–");
                        }
                    }
                    ui.end_row();
                });
        });
    }

    /// Runs the jog state machine and sends its command.
    fn update_jog(&mut self, ctx: &mut TabContext<'_>, input: &JogInput) {
        let Some(action) = self.jog.update(input) else {
            return;
        };
        let (motor_id, command) = action.command(ctx.motion);
        tracing::debug!(motor_id, %command, "jog");
        self.tracker
            .send(ctx.worker, motor_id, command, Instant::now());
    }

    /// Stops a speed-mode run when the selected motor changed (see the module docs).
    fn stop_run_on_other_motor(&mut self, ctx: &mut TabContext<'_>, now: Instant) {
        let Some(motor_id) = self.speed_run else {
            return;
        };
        if motor_id != ctx.motor_id {
            let command = stop_speed_mode(ctx.motion.speed_acc);
            self.tracker.send(ctx.worker, motor_id, command, now);
            self.speed_run = None;
        }
    }
}

/// Tooltip for an `acc` field.
fn acc_help(acc: u8) -> String {
    format!(
        "Acceleration 0–255 (manual 9.1): the speed changes by 1 rpm every \
         (256 - acc) × 50 µs, so higher values ramp faster; 0 = no ramp (immediate).\n\
         Current: {}",
        acc_description(acc)
    )
}

/// Soft speed limit settings.
fn limits_section(ui: &mut egui::Ui, motion: &mut MotionSettings) {
    egui::CollapsingHeader::new("Limits")
        .default_open(false)
        .show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.checkbox(&mut motion.soft_limit_enabled, "Soft speed limit")
                    .on_hover_text(
                        "Caps every speed sent from this application (jog, speed mode, moves)",
                    );
                ui.add_enabled(
                    motion.soft_limit_enabled,
                    egui::DragValue::new(&mut motion.soft_limit_rpm)
                        .range(1..=MAX_SPEED_RPM)
                        .suffix(" rpm"),
                );
            });
            ui.weak(format!(
                "Manual limit: {MAX_SPEED_RPM} rpm; the work mode limits further \
                 (open 400, close 1500, vFOC 3000 rpm)."
            ));
        });
}
