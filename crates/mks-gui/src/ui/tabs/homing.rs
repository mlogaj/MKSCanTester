//! Homing tab – homing, zero position, limits and calibration (#14).

use eframe::egui;

use super::{TabContext, placeholder};

/// State of the Homing tab.
#[derive(Debug, Default)]
pub struct HomingTab {}

impl HomingTab {
    /// Shows the tab.
    pub fn ui(&mut self, ui: &mut egui::Ui, ctx: &mut TabContext<'_>) {
        placeholder::show(
            ui,
            ctx,
            "Homing",
            14,
            "Go home, set zero, limit switch status and encoder calibration.",
        );
    }
}
