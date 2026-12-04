//! Charts tab – live charts and CSV export (#15).

use eframe::egui;

use super::{TabContext, placeholder};

/// State of the Charts tab.
#[derive(Debug, Default)]
pub struct ChartsTab {}

impl ChartsTab {
    /// Shows the tab.
    pub fn ui(&mut self, ui: &mut egui::Ui, ctx: &mut TabContext<'_>) {
        placeholder::show(
            ui,
            ctx,
            "Charts",
            15,
            "Position, speed and angle error over time; CSV recording.",
        );
    }
}
