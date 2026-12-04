//! Bottom status bar: connection state, TX/RX counters, error counter, last error, and
//! the About button.

use eframe::egui::{self, Align, Layout, RichText};

use super::{DANGER, OK, PENDING};
use crate::app::{App, ConnectionState};

/// Shows the status bar.
pub fn show(ui: &mut egui::Ui, app: &App) {
    egui::Panel::bottom("status_bar").show(ui, |ui| {
        ui.horizontal(|ui| {
            connection_state(ui, &app.connection);
            ui.separator();
            counters(ui, app);
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                super::about::button(ui);
                ui.separator();
                ui.weak("Esc = STOP");
            });
        });
    });
    super::about::show(ui.ctx());
}

fn connection_state(ui: &mut egui::Ui, state: &ConnectionState) {
    let (color, text) = match state {
        ConnectionState::Disconnected => (DANGER, "Disconnected".to_owned()),
        ConnectionState::Connecting => (PENDING, "Connecting…".to_owned()),
        ConnectionState::Connected { description } => (OK, format!("Connected – {description}")),
        ConnectionState::Disconnecting => (PENDING, "Disconnecting…".to_owned()),
    };
    status_dot(ui, color);
    ui.label(text);
}

fn counters(ui: &mut egui::Ui, app: &App) {
    let stats = &app.stats;
    ui.monospace(format!("TX {}  RX {}", stats.tx, stats.rx));
    ui.separator();
    let errors = RichText::new(format!("Errors {}", stats.errors)).monospace();
    if stats.errors > 0 {
        ui.label(errors.color(DANGER));
    } else {
        ui.label(errors);
    }
    if let Some(error) = &stats.last_error {
        ui.separator();
        ui.label(format!("Last error: {error}"))
            .on_hover_text(error);
    }
}

/// Small filled circle (drawn, so it does not depend on font glyphs).
fn status_dot(ui: &mut egui::Ui, color: egui::Color32) {
    let size = egui::vec2(10.0, 10.0);
    let (rect, _) = ui.allocate_exact_size(size, egui::Sense::hover());
    ui.painter().circle_filled(rect.center(), 5.0, color);
}
