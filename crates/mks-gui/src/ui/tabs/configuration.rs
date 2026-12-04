//! Configuration tab – driver parameters and profiles (#13).

use eframe::egui;

use super::{TabContext, placeholder};

/// State of the Configuration tab.
#[derive(Debug, Default)]
pub struct ConfigurationTab {}

impl ConfigurationTab {
    /// Shows the tab.
    pub fn ui(&mut self, ui: &mut egui::Ui, ctx: &mut TabContext<'_>) {
        placeholder::show(
            ui,
            ctx,
            "Configuration",
            13,
            "Read and write driver parameters, save and apply profiles.",
        );
    }
}
