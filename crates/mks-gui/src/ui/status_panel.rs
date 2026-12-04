//! Left side panel with the motor list (#17) and the live status of the selected motor
//! (#8).
//!
//! The motor list shows every watched motor (see [`crate::fleet`]) with enable, running
//! and stall state, position, speed and communication; clicking a motor selects it.
//! Motors are added by ID or from the last bus scan and removed with `x`.
//!
//! Shows the [`MotorTelemetry`] maintained by the [`crate::telemetry::Poller`]: values are
//! greyed when they are older than [`crate::telemetry::PollConfig::stale_after`], missing values show a dash.

use std::time::{Duration, Instant};

use eframe::egui::{self, Align, Color32, Layout, RichText};
use mks_protocol::units;

use super::{DANGER, OK, PENDING};
use crate::app::App;
use crate::connection::{Interface, active_simulator};
use crate::telemetry::{
    COMM_TIMEOUT_RANGE_MS, MAX_POLL_INTERVAL_MS, MIN_POLL_INTERVAL_MS, MotorTelemetry,
    PositionUnit, Sample,
};

/// Width of the right-aligned number column in characters.
const VALUE_WIDTH: usize = 11;

/// Shows the motor status panel.
pub fn show(ui: &mut egui::Ui, app: &mut App) {
    egui::Panel::left("status_panel")
        .default_size(300.0)
        .min_size(240.0)
        .resizable(true)
        .show(ui, |ui| {
            egui::ScrollArea::vertical().show(ui, |ui| contents(ui, app));
        });
}

/// How a value is displayed, derived from its sample.
struct View {
    now: Instant,
    stale_after: Duration,
}

impl View {
    fn fresh<T>(&self, sample: Option<&Sample<T>>) -> bool {
        sample.is_some_and(|s| s.is_fresh(self.now, self.stale_after))
    }

    /// Text color for a value: normal when fresh, weak when stale or missing.
    fn color(&self, ui: &egui::Ui, fresh: bool) -> Color32 {
        if fresh {
            ui.visuals().strong_text_color()
        } else {
            ui.visuals().weak_text_color()
        }
    }
}

fn contents(ui: &mut egui::Ui, app: &mut App) {
    let now = Instant::now();
    let config = app.settings.poll_config();
    let view = View {
        now,
        stale_after: config.stale_after(),
    };

    ui.add_space(4.0);
    ui.horizontal(|ui| {
        ui.heading("Motor status");
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            ui.monospace(format!("ID {}", app.settings.motor_id));
        });
    });
    if !app.is_connected() {
        ui.weak("Not connected – polling paused");
    }
    if app.poller.is_comm_lost() {
        not_responding_warning(ui, app, now);
    }
    ui.separator();
    motor_list(ui, app, &view);
    ui.separator();

    values(ui, app, &view);
    ui.separator();
    indicators(ui, app, &view);
    ui.separator();
    io(ui, app.poller.telemetry(), &view);
    ui.separator();
    polling(ui, app);
    simulator_faults(ui, app);
}

/// What the user did in the motor list (applied after drawing it).
enum ListAction {
    Select(u16),
    Remove(u16),
    Add(u16),
    AddFound,
}

/// The watched motors with a compact status each (#17).
fn motor_list(ui: &mut egui::Ui, app: &mut App, view: &View) {
    let ids = app.watched_ids();
    let connected = app.is_connected();
    let unit = app.settings.position_unit;
    let found: Vec<u16> = app
        .scanner
        .found()
        .map(|m| m.id)
        .filter(|id| !ids.contains(id))
        .collect();
    let mut action = None;
    egui::CollapsingHeader::new(RichText::new(format!("Motors ({})", ids.len())).strong())
        .id_salt("motor_list")
        .default_open(true)
        .show(ui, |ui| {
            egui::Grid::new("motor_list_grid")
                .num_columns(6)
                .spacing([6.0, 3.0])
                .striped(true)
                .show(ui, |ui| {
                    for label in ["ID", "E R S", unit.label(), "rpm", "comm", ""] {
                        ui.label(RichText::new(label).small().weak());
                    }
                    ui.end_row();
                    for &id in &ids {
                        let Some(poller) = app.poller.get(id) else {
                            continue;
                        };
                        let t = poller.telemetry();
                        let selected = id == app.settings.motor_id;
                        let name = RichText::new(format!("M{id}")).monospace().strong();
                        if ui
                            .selectable_label(selected, name)
                            .on_hover_text(format!("Select motor {id}"))
                            .clicked()
                        {
                            action = Some(ListAction::Select(id));
                        }
                        let running = t.motor_status.map(|s| Sample {
                            value: s.value.is_running(),
                            at: s.at,
                        });
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = 2.0;
                            let samples = [
                                (t.enabled.as_ref(), OK),
                                (running.as_ref(), OK),
                                (t.stalled.as_ref(), DANGER),
                            ];
                            for (sample, on) in samples {
                                let color =
                                    sample.map(|s| if s.value { on } else { off_color(ui) });
                                dot(ui, color, view.fresh(sample));
                            }
                        })
                        .response
                        .on_hover_text("Enabled, running, stalled");
                        let pos = t
                            .position
                            .map_or_else(|| "—".to_owned(), |s| unit.format(s.value, t.microstep));
                        compact(ui, view, &pos, view.fresh(t.position.as_ref()));
                        let rpm = t
                            .speed_rpm
                            .map_or_else(|| "—".to_owned(), |s| s.value.to_string());
                        compact(ui, view, &rpm, view.fresh(t.speed_rpm.as_ref()));
                        let (color, text) = comm_state(
                            connected,
                            poller.is_comm_lost(),
                            t.response_age(view.now),
                            view,
                        );
                        ui.label(
                            RichText::new(text)
                                .small()
                                .color(color.unwrap_or_else(|| ui.visuals().weak_text_color())),
                        )
                        .on_hover_text("Age of the last good response");
                        if selected {
                            ui.label("");
                        } else if ui
                            .small_button("x")
                            .on_hover_text(format!("Remove motor {id} from the list"))
                            .clicked()
                        {
                            action = Some(ListAction::Remove(id));
                        }
                        ui.end_row();
                    }
                });
            ui.horizontal(|ui| {
                let memory = egui::Id::unique("motor_list_add_id");
                let mut add_id = ui.data_mut(|d| *d.get_temp_mut_or(memory, 2u16));
                ui.add(
                    egui::DragValue::new(&mut add_id)
                        .range(1..=crate::settings::MAX_MOTOR_ID)
                        .speed(0.1),
                );
                ui.data_mut(|d| d.insert_temp(memory, add_id));
                let full = ids.len() >= crate::fleet::MAX_WATCHED;
                if ui
                    .add_enabled(!full && !ids.contains(&add_id), egui::Button::new("Add"))
                    .on_hover_text(
                        "Watch this motor too: polled, listed, chartable, stopped by STOP",
                    )
                    .clicked()
                {
                    action = Some(ListAction::Add(add_id));
                }
                if !found.is_empty()
                    && ui
                        .add_enabled(
                            !full,
                            egui::Button::new(format!("Add found ({})", found.len())),
                        )
                        .on_hover_text("Watch the motors found by the last bus scan")
                        .clicked()
                {
                    action = Some(ListAction::AddFound);
                }
            });
            let lost = app.poller.lost_motors();
            if !lost.is_empty() && connected {
                let ids: Vec<String> = lost.iter().map(|id| format!("M{id}")).collect();
                ui.colored_label(DANGER, format!("Not responding: {}", ids.join(", ")));
            }
        });
    match action {
        Some(ListAction::Select(id)) => app.select_motor(id),
        Some(ListAction::Remove(id)) => app.unwatch_motor(id),
        Some(ListAction::Add(id)) => app.watch_motor(id),
        Some(ListAction::AddFound) => {
            for id in found {
                app.watch_motor(id);
            }
        }
        None => {}
    }
}

/// A small monospace value of the motor list, weak when stale.
fn compact(ui: &mut egui::Ui, view: &View, text: &str, fresh: bool) {
    ui.label(
        RichText::new(text)
            .monospace()
            .small()
            .color(view.color(ui, fresh)),
    );
}

/// Colour and text of the communication state.
fn comm_state(
    connected: bool,
    comm_lost: bool,
    age: Option<Duration>,
    view: &View,
) -> (Option<Color32>, String) {
    if !connected {
        (None, "—".to_owned())
    } else if comm_lost {
        (Some(DANGER), "lost".to_owned())
    } else {
        match age {
            None => (Some(PENDING), "wait".to_owned()),
            Some(age) if age > view.stale_after => {
                (Some(PENDING), format!("{} ms", age.as_millis()))
            }
            Some(age) => (Some(OK), format!("{} ms", age.as_millis())),
        }
    }
}

/// Prominent red box shown while the motor does not answer.
fn not_responding_warning(ui: &mut egui::Ui, app: &App, now: Instant) {
    let t = app.poller.telemetry();
    let silent = t.response_age(now).map_or_else(
        || "no answer since connecting".to_owned(),
        |age| format!("no answer for {:.1} s", age.as_secs_f32()),
    );
    let stopped = app.poller.motion_since_response() || t.is_running();
    ui.add_space(4.0);
    egui::Frame::default()
        .fill(DANGER)
        .corner_radius(4)
        .inner_margin(egui::Margin::symmetric(8, 6))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            let white = Color32::WHITE;
            ui.label(
                RichText::new("MOTOR NOT RESPONDING")
                    .color(white)
                    .strong()
                    .size(15.0),
            );
            ui.label(RichText::new(silent).color(white));
            let action = if stopped {
                "Emergency stop sent (motion was active)."
            } else {
                "No motion was active – no stop sent."
            };
            ui.label(RichText::new(action).color(white));
        });
}

/// Position, speed, angle error and motor status.
fn values(ui: &mut egui::Ui, app: &mut App, view: &View) {
    let t = app.poller.telemetry();
    let unit = &mut app.settings.position_unit;
    egui::Grid::new("status_values")
        .num_columns(3)
        .spacing([8.0, 6.0])
        .show(ui, |ui| {
            ui.label("Position");
            let pos = t.position.map(|s| (unit.format(s.value, t.microstep), s));
            number(ui, view, pos.as_ref().map(|(text, s)| (text.as_str(), s)));
            egui::ComboBox::from_id_salt("position_unit")
                .selected_text(unit.label())
                .width(64.0)
                .show_ui(ui, |ui| {
                    for u in PositionUnit::ALL {
                        ui.selectable_value(unit, u, u.name());
                    }
                })
                .response
                .on_hover_text(format!(
                    "Position unit. Pulses assume microstep {} (encoder: {} counts/rev).",
                    t.microstep,
                    units::ENCODER_COUNTS_PER_REV
                ));
            ui.end_row();

            ui.label("Speed");
            let speed = t.speed_rpm.map(|s| (s.value.to_string(), s));
            number(ui, view, speed.as_ref().map(|(text, s)| (text.as_str(), s)));
            ui.label("rpm");
            ui.end_row();

            ui.label("Angle error");
            let err = t
                .angle_error
                .map(|s| (format!("{:.3}", units::angle_error_to_degrees(s.value)), s));
            number(ui, view, err.as_ref().map(|(text, s)| (text.as_str(), s)));
            ui.label("deg");
            ui.end_row();

            ui.label("State");
            let fresh = view.fresh(t.motor_status.as_ref());
            let text = t
                .motor_status
                .map_or_else(|| "—".to_owned(), |s| s.value.to_string());
            ui.label(RichText::new(text).color(view.color(ui, fresh)));
            ui.end_row();
        });
}

/// A right-aligned monospace number (padded to [`VALUE_WIDTH`]); a dash if missing.
fn number<T>(ui: &mut egui::Ui, view: &View, value: Option<(&str, &Sample<T>)>) {
    let (text, fresh) = match value {
        Some((text, sample)) => (text, view.fresh(Some(sample))),
        None => ("—", false),
    };
    let padded = format!("{text:>VALUE_WIDTH$}");
    ui.label(
        RichText::new(padded)
            .monospace()
            .size(14.0)
            .color(view.color(ui, fresh)),
    );
}

/// Enabled, running, stalled (+ release) and communication indicators.
fn indicators(ui: &mut egui::Ui, app: &mut App, view: &View) {
    let connected = app.is_connected();
    let comm_lost = app.poller.is_comm_lost();
    let t = app.poller.telemetry();
    let enabled = t.enabled;
    let stalled = t.stalled;
    let running = t.motor_status.map(|s| Sample {
        value: s.value.is_running(),
        at: s.at,
    });
    let age = t.response_age(view.now);
    let mut release = false;

    egui::Grid::new("status_indicators")
        .num_columns(2)
        .spacing([8.0, 6.0])
        .show(ui, |ui| {
            flag(ui, view, "Enabled", enabled.as_ref(), OK);
            flag_value(ui, view, enabled.as_ref());
            ui.end_row();
            flag(ui, view, "Running", running.as_ref(), OK);
            flag_value(ui, view, running.as_ref());
            ui.end_row();
            flag(ui, view, "Stalled", stalled.as_ref(), DANGER);
            ui.horizontal(|ui| {
                flag_value(ui, view, stalled.as_ref());
                let is_stalled = stalled.is_some_and(|s| s.value);
                let text = RichText::new("Release protection");
                let button = egui::Button::new(if is_stalled { text.strong() } else { text });
                release = ui
                    .add_enabled(connected, button)
                    .on_hover_text("Send 3DH: release the stall protection")
                    .clicked();
            });
            ui.end_row();

            let (color, text) = if !connected {
                (None, "—".to_owned())
            } else if comm_lost {
                (Some(DANGER), "not responding".to_owned())
            } else {
                match age {
                    None => (Some(PENDING), "waiting…".to_owned()),
                    Some(age) if age > view.stale_after => {
                        (Some(PENDING), format!("late, {} ms", age.as_millis()))
                    }
                    Some(age) => (Some(OK), format!("OK, {} ms", age.as_millis())),
                }
            };
            ui.horizontal(|ui| {
                dot(ui, color, color.is_some());
                ui.label("Communication");
            });
            ui.monospace(text)
                .on_hover_text("Age of the last good response");
            ui.end_row();
        });
    if release {
        app.release_stall_protection();
    }
}

/// One boolean indicator: dot + name, the dot lit in `on_color` when the value is `true`.
fn flag(
    ui: &mut egui::Ui,
    view: &View,
    name: &str,
    sample: Option<&Sample<bool>>,
    on_color: Color32,
) {
    let fresh = view.fresh(sample);
    let color = sample.map(|s| if s.value { on_color } else { off_color(ui) });
    ui.horizontal(|ui| {
        dot(ui, color, fresh);
        ui.label(name);
    });
}

/// The "yes"/"no" text of a boolean indicator.
fn flag_value(ui: &mut egui::Ui, view: &View, sample: Option<&Sample<bool>>) {
    let text = match sample {
        Some(s) if s.value => "yes",
        Some(_) => "no",
        None => "—",
    };
    let fresh = view.fresh(sample);
    ui.label(RichText::new(text).monospace().color(view.color(ui, fresh)));
}

fn off_color(ui: &egui::Ui) -> Color32 {
    ui.visuals().widgets.inactive.bg_fill
}

/// Status dot: filled with `color`, hollow when unknown, faded when stale.
fn dot(ui: &mut egui::Ui, color: Option<Color32>, fresh: bool) {
    let (rect, _) = ui.allocate_exact_size(egui::vec2(12.0, 12.0), egui::Sense::hover());
    let center = rect.center();
    match color {
        Some(c) => {
            let c = if fresh { c } else { c.gamma_multiply(0.35) };
            ui.painter().circle_filled(center, 5.5, c);
        }
        None => {
            let stroke = egui::Stroke::new(1.0, ui.visuals().weak_text_color());
            ui.painter().circle_stroke(center, 5.0, stroke);
        }
    }
}

/// IO inputs and outputs.
fn io(ui: &mut egui::Ui, t: &MotorTelemetry, view: &View) {
    let fresh = view.fresh(t.io.as_ref());
    ui.label(RichText::new("IO").strong());
    egui::Grid::new("status_io")
        .num_columns(4)
        .spacing([10.0, 4.0])
        .show(ui, |ui| {
            let io = t.io.map(|s| s.value);
            let pins: [(&str, Option<bool>); 4] = [
                ("IN1", io.map(|v| v.in1())),
                ("IN2", io.map(|v| v.in2())),
                ("OUT1", io.map(|v| v.out1())),
                ("OUT2", io.map(|v| v.out2())),
            ];
            for (name, state) in pins {
                ui.horizontal(|ui| {
                    let color = state.map(|on| if on { OK } else { off_color(ui) });
                    dot(ui, color, fresh);
                    ui.label(name);
                });
            }
            ui.end_row();
        });
}

/// Poll interval, communication timeout and counters.
fn polling(ui: &mut egui::Ui, app: &mut App) {
    ui.label(RichText::new("Polling").strong());
    egui::Grid::new("status_polling")
        .num_columns(2)
        .spacing([8.0, 6.0])
        .show(ui, |ui| {
            ui.label("Interval");
            ui.add(
                egui::Slider::new(
                    &mut app.settings.poll_interval_ms,
                    MIN_POLL_INTERVAL_MS..=MAX_POLL_INTERVAL_MS,
                )
                .logarithmic(true)
                .suffix(" ms"),
            )
            .on_hover_text("Interval between status poll rounds (up to 5 request frames each)");
            ui.end_row();

            ui.label("Comm timeout");
            ui.add(
                egui::DragValue::new(&mut app.settings.comm_timeout_ms)
                    .range(COMM_TIMEOUT_RANGE_MS)
                    .speed(10.0)
                    .suffix(" ms"),
            )
            .on_hover_text(
                "No answer for this long (and at least 3 failed requests in a row) shows \
                 \"Motor not responding\"; if a motion command was active, an emergency stop \
                 is sent.",
            );
            ui.end_row();

            let t = app.poller.telemetry();
            ui.label("Requests");
            ui.monospace(format!("{:>VALUE_WIDTH$}", t.requests_sent));
            ui.end_row();

            ui.label("Missed");
            let missed = RichText::new(format!("{:>VALUE_WIDTH$}", t.missed_responses)).monospace();
            let response = if t.missed_responses > 0 {
                ui.label(missed.color(DANGER))
            } else {
                ui.label(missed)
            };
            if let Some(failure) = &t.last_failure {
                response.on_hover_text(format!("Last failure: {failure}"));
            }
            ui.end_row();
        });
    // Keep the "OK, n ms" age readable without repainting every frame.
    if app.is_connected() {
        ui.ctx().request_repaint_after(Duration::from_millis(250));
    }
}

/// Fault injection for the simulated motor (only with the simulator interface).
fn simulator_faults(ui: &mut egui::Ui, app: &mut App) {
    if app.settings.interface != Interface::Simulator || !app.is_connected() {
        return;
    }
    let Some(sim) = active_simulator() else {
        return;
    };
    let id = app.settings.motor_id;
    let Some(mut faults) = sim.faults(id) else {
        ui.separator();
        ui.weak(format!("Simulator: no motor with ID {id}"));
        return;
    };
    ui.separator();
    egui::CollapsingHeader::new("Simulator faults")
        .default_open(false)
        .show(ui, |ui| {
            let before = faults;
            ui.checkbox(&mut faults.stall, "Lock rotor").on_hover_text(
                "Mechanically block the shaft; trips the stall protection when enabled",
            );
            ui.checkbox(&mut faults.mute, "Mute motor")
                .on_hover_text("The motor stops answering (communication timeout test)");
            if faults != before {
                sim.set_faults(id, faults);
            }
            if ui
                .button("Trip stall protection")
                .on_hover_text("Trip the stall protection now (motor disabled, 3EH = stalled)")
                .clicked()
            {
                sim.with_motor(id, |m| m.trigger_stall_protection());
            }
        });
}
