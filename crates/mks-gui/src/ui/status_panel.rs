//! Left side panel with the status of the selected motor (placeholder, filled by #8).

use eframe::egui;

use crate::app::App;

/// Shows the motor status panel.
pub fn show(ui: &mut egui::Ui, app: &mut App) {
    egui::Panel::left("status_panel")
        .default_size(220.0)
        .resizable(true)
        .show(ui, |ui| {
            ui.add_space(4.0);
            ui.heading("Motor status");
            ui.label(format!("Motor ID: {}", app.settings.motor_id));
            ui.separator();
            ui.weak("Live telemetry coming in #8");
            if !app.is_connected() {
                ui.add_space(8.0);
                ui.weak("Not connected");
            }
        });
}
