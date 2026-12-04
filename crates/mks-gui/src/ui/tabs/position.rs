//! Position tab – relative and absolute moves (#10).

use eframe::egui;

use super::{TabContext, placeholder};

/// State of the Position tab.
#[derive(Debug, Default)]
pub struct PositionTab {}

impl PositionTab {
    /// Shows the tab.
    pub fn ui(&mut self, ui: &mut egui::Ui, ctx: &mut TabContext<'_>) {
        placeholder::show(
            ui,
            ctx,
            "Position",
            10,
            "Relative and absolute moves in pulses, degrees or revolutions.",
        );
    }
}
