//! Sequences tab – demo sequences and sequence player (#16).

use eframe::egui;

use super::{TabContext, placeholder};

/// State of the Sequences tab.
#[derive(Debug, Default)]
pub struct SequencesTab {}

impl SequencesTab {
    /// Shows the tab.
    pub fn ui(&mut self, ui: &mut egui::Ui, ctx: &mut TabContext<'_>) {
        placeholder::show(
            ui,
            ctx,
            "Sequences",
            16,
            "Load, validate and run YAML demo sequences.",
        );
    }
}
