//! Bus scan window (#7): scan parameters, progress, results and motor selection.

use std::time::Instant;

use eframe::egui::{self, RichText};

use super::{DANGER, OK, PENDING};
use crate::app::App;
use crate::scan::{
    BATCH_SIZE_RANGE, Detail, FoundMotor, NOTHING_FOUND_HINTS, ScanState, TIMEOUT_RANGE_MS,
};
use crate::settings::MAX_MOTOR_ID;

/// Shows the scan window while [`App::scan_window_open`] is set.
pub fn show(ui: &mut egui::Ui, app: &mut App) {
    if !app.scan_window_open {
        return;
    }
    let mut open = true;
    egui::Window::new("Bus scan")
        .open(&mut open)
        .default_width(620.0)
        .resizable(true)
        .collapsible(false)
        .show(ui.ctx(), |ui| contents(ui, app));
    app.scan_window_open = open;
}

fn contents(ui: &mut egui::Ui, app: &mut App) {
    parameters(ui, app);
    ui.add_space(4.0);
    progress(ui, app);
    ui.separator();
    results(ui, app);
}

fn parameters(ui: &mut egui::Ui, app: &mut App) {
    let running = app.scanner.is_running();
    ui.add_enabled_ui(!running, |ui| {
        ui.horizontal(|ui| {
            let scan = &mut app.settings.scan;
            ui.label("IDs");
            ui.add(egui::DragValue::new(&mut scan.from).range(1..=MAX_MOTOR_ID))
                .on_hover_text("First CAN ID");
            ui.label("–");
            ui.add(egui::DragValue::new(&mut scan.to).range(scan.from..=MAX_MOTOR_ID))
                .on_hover_text("Last CAN ID (max 0x7FF = 2047)");
            if ui
                .small_button("1–16")
                .on_hover_text("Default range")
                .clicked()
            {
                (scan.from, scan.to) = (1, 16);
            }
            if ui
                .small_button("All")
                .on_hover_text("1–2047 (takes a while)")
                .clicked()
            {
                (scan.from, scan.to) = (1, MAX_MOTOR_ID);
            }
            ui.separator();
            ui.label("Timeout");
            ui.add(
                egui::DragValue::new(&mut scan.timeout_ms)
                    .range(TIMEOUT_RANGE_MS)
                    .suffix(" ms"),
            )
            .on_hover_text("How long to wait for the answers of one batch");
            ui.label("Batch");
            ui.add(egui::DragValue::new(&mut scan.batch_size).range(BATCH_SIZE_RANGE))
                .on_hover_text(
                    "Number of IDs probed at the same time; lower it if the adapter \
                     reports TX overflows (slow bitrates)",
                );
        });
    });
    let scan = app.settings.scan.sanitized();
    ui.horizontal(|ui| {
        if running {
            if ui.button("Cancel").clicked() {
                app.cancel_scan();
            }
        } else {
            let response = ui
                .add_enabled(app.is_connected(), egui::Button::new("Start scan"))
                .on_hover_text("Sends 40H (read version) to every ID of the range")
                .on_disabled_hover_text("Connect first");
            if response.clicked() {
                app.start_scan();
            }
        }
        ui.weak(format!(
            "{} IDs, worst case {:.1} s of timeouts",
            scan.id_count(),
            scan.worst_case().as_secs_f32()
        ));
    });
}

fn progress(ui: &mut egui::Ui, app: &App) {
    let scanner = &app.scanner;
    let (done, total) = scanner.probed();
    let found = scanner.found().count();
    let elapsed = scanner
        .elapsed(Instant::now())
        .map_or(0.0, |d| d.as_secs_f32());
    let (text, color) = match scanner.state() {
        ScanState::Idle => {
            let text = if app.is_connected() {
                "Not scanned yet".to_owned()
            } else {
                "Connect to scan the bus".to_owned()
            };
            (text, None)
        }
        ScanState::Running => (
            format!("Scanning… {done}/{total} IDs, {found} found"),
            Some(PENDING),
        ),
        ScanState::Finished => (
            format!("Done: {found} motor(s) found in {total} IDs ({elapsed:.2} s)"),
            Some(if found > 0 { OK } else { DANGER }),
        ),
        ScanState::Cancelled => (
            format!("Cancelled after {done}/{total} IDs, {found} found"),
            Some(PENDING),
        ),
        ScanState::Aborted(reason) => (
            format!("Aborted ({reason}) after {done}/{total} IDs, {found} found"),
            Some(DANGER),
        ),
    };
    ui.add(
        egui::ProgressBar::new(scanner.progress())
            .animate(scanner.is_running())
            .show_percentage(),
    );
    match color {
        Some(c) => ui.colored_label(c, text),
        None => ui.weak(text),
    };
}

fn results(ui: &mut egui::Ui, app: &mut App) {
    let motors: Vec<FoundMotor> = app.scanner.found().cloned().collect();
    if motors.is_empty() {
        if *app.scanner.state() == ScanState::Finished {
            nothing_found_hints(ui);
        }
        return;
    }
    let mut selected = None;
    egui::ScrollArea::vertical()
        .max_height(320.0)
        .show(ui, |ui| {
            egui::Grid::new("scan_results")
                .num_columns(7)
                .striped(true)
                .spacing([14.0, 6.0])
                .show(ui, |ui| {
                    for header in [
                        "ID",
                        "Hardware",
                        "Firmware",
                        "Work mode",
                        "Enabled",
                        "Calibrated",
                        "",
                    ] {
                        ui.strong(header);
                    }
                    ui.end_row();
                    for motor in &motors {
                        if result_row(ui, motor, app.settings.motor_id) {
                            selected = Some(motor.id);
                        }
                        ui.end_row();
                    }
                });
        });
    ui.weak("Double-click a row's ID or press Select to make it the active motor.");
    if let Some(id) = selected {
        app.select_motor(id);
    }
}

/// One row of the results table; returns `true` if the motor was selected.
fn result_row(ui: &mut egui::Ui, motor: &FoundMotor, active_id: u16) -> bool {
    let active = motor.id == active_id;
    let id_text = RichText::new(format!("{} (0x{:03X})", motor.id, motor.id)).monospace();
    let id_response = ui
        .selectable_label(active, id_text)
        .on_hover_text("Double-click to select");
    let mut selected = id_response.double_clicked();

    match &motor.version {
        Ok(v) => {
            ui.label(
                v.hardware_name()
                    .map_or_else(|| format!("code {}", v.hardware()), str::to_owned),
            );
            let fw: Vec<String> = v.firmware().iter().map(|b| format!("{b:x}")).collect();
            match v.boot() {
                Some(boot) => ui.label(format!("{} (boot {boot:#04x})", fw.join("."))),
                None => ui.label(fw.join(".")),
            };
        }
        Err(e) => {
            ui.colored_label(DANGER, "invalid answer").on_hover_text(e);
            ui.label("–");
        }
    }
    detail(ui, &motor.work_mode, |m| m.to_string());
    detail(ui, &motor.enabled, |&e| {
        if e { "yes" } else { "no" }.to_owned()
    });
    match motor.calibrated() {
        Some(true) => ui.colored_label(OK, "yes"),
        Some(false) => ui.colored_label(DANGER, "no"),
        None => ui.label("?"),
    };
    let button = if active {
        ui.add_enabled(false, egui::Button::new("Active"))
    } else {
        ui.button("Select")
    };
    selected |= button.clicked();
    selected
}

fn detail<T>(ui: &mut egui::Ui, value: &Detail<T>, format: impl Fn(&T) -> String) {
    match value {
        Detail::Pending => ui.weak("…"),
        Detail::Known(v) => ui.label(format(v)),
        Detail::Failed(e) => ui.weak("?").on_hover_text(e),
    };
}

fn nothing_found_hints(ui: &mut egui::Ui) {
    ui.colored_label(DANGER, RichText::new("No motor answered.").strong());
    ui.label("Things to check:");
    for hint in NOTHING_FOUND_HINTS {
        ui.horizontal_wrapped(|ui| {
            ui.label("•");
            ui.label(*hint);
        });
    }
}
