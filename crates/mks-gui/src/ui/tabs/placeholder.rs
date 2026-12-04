//! Shared "coming soon" content for tabs that are not implemented yet.

use eframe::egui;

use super::TabContext;

/// Shows a centered placeholder for a tab implemented in issue `#issue`.
pub fn show(ui: &mut egui::Ui, ctx: &TabContext<'_>, title: &str, issue: u32, summary: &str) {
    ui.vertical_centered(|ui| {
        ui.add_space(ui.available_height() * 0.3);
        ui.heading(title);
        ui.label(egui::RichText::new(format!("Coming in #{issue}")).strong());
        ui.add_space(4.0);
        ui.label(egui::RichText::new(summary).weak());
        if !ctx.is_connected() {
            ui.add_space(12.0);
            ui.label(egui::RichText::new("Not connected – motion controls are disabled.").weak());
        }
    });
}
