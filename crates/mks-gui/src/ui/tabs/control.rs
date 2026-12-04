//! Control tab – enable, jog, speed mode, stop (#9).

use eframe::egui;

use super::{TabContext, placeholder};

/// State of the Control tab.
#[derive(Debug, Default)]
pub struct ControlTab {}

impl ControlTab {
    /// Shows the tab.
    pub fn ui(&mut self, ui: &mut egui::Ui, ctx: &mut TabContext<'_>) {
        placeholder::show(
            ui,
            ctx,
            "Control",
            9,
            "Enable/disable, jog, speed mode with start/stop.",
        );
    }
}
