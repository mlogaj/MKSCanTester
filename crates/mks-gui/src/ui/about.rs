//! About window: application name, version, commit, license and credits (#18).
//!
//! The open state lives in egui's temporary memory, so the window needs no field in
//! [`crate::App`]: [`button`] toggles it, [`show`] draws it.

use eframe::egui::{self, RichText};

/// Application name.
pub const APP_NAME: &str = "MKS CAN Tester";
/// Version of the application (`Cargo.toml`).
pub const VERSION: &str = env!("CARGO_PKG_VERSION");
/// Short git commit hash of the build, empty if unknown (set by `build.rs`).
pub const GIT_HASH: &str = env!("MKS_GIT_HASH");
/// Project home page.
pub const REPOSITORY: &str = "https://github.com/mlogaj/MKSCanTester";
/// Version of the MKS manual the protocol implementation follows.
pub const MANUAL_VERSION: &str = "V1.0.9";

/// Version with the commit, e.g. `0.1.0 (14cc660)`.
pub fn version_text() -> String {
    if GIT_HASH.is_empty() {
        VERSION.to_owned()
    } else {
        format!("{VERSION} ({GIT_HASH})")
    }
}

fn open_id() -> egui::Id {
    egui::Id::unique("about_window_open")
}

/// A small "About" button that toggles the window.
pub fn button(ui: &mut egui::Ui) {
    let id = open_id();
    let open = ui.ctx().data(|d| d.get_temp::<bool>(id).unwrap_or(false));
    if ui
        .selectable_label(open, "About")
        .on_hover_text("Version, license and credits")
        .clicked()
    {
        ui.ctx().data_mut(|d| d.insert_temp(id, !open));
    }
}

/// Shows the About window while it is open.
pub fn show(ctx: &egui::Context) {
    let id = open_id();
    let mut open = ctx.data(|d| d.get_temp::<bool>(id).unwrap_or(false));
    if !open {
        return;
    }
    egui::Window::new(format!("About {APP_NAME}"))
        .open(&mut open)
        .collapsible(false)
        .resizable(false)
        .anchor(egui::Align2::CENTER_CENTER, egui::Vec2::ZERO)
        .show(ctx, contents);
    ctx.data_mut(|d| d.insert_temp(id, open));
}

fn contents(ui: &mut egui::Ui) {
    ui.vertical_centered(|ui| {
        ui.label(RichText::new(APP_NAME).size(22.0).strong());
        ui.label(format!("Version {}", version_text()));
    });
    ui.add_space(6.0);
    ui.label("Test and demonstration tool for MKS SERVO42D/57D stepper motors on CAN.");
    ui.add_space(6.0);
    egui::Grid::new("about_grid")
        .num_columns(2)
        .spacing([12.0, 4.0])
        .show(ui, |ui| {
            ui.label("License");
            ui.label("MIT");
            ui.end_row();
            ui.label("Source");
            ui.hyperlink(REPOSITORY);
            ui.end_row();
            ui.label("Protocol");
            ui.label(format!(
                "MKS SERVO42D/57D CAN User Manual {MANUAL_VERSION} (Makerbase)"
            ));
            ui.end_row();
            ui.label("Built with");
            ui.label("Rust, egui / eframe, egui_plot, nusb, serialport");
            ui.end_row();
        });
    ui.add_space(6.0);
    ui.weak("MKS, SERVO57D and CANable are names of their respective owners.");
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn version_text_contains_version() {
        assert!(version_text().starts_with(VERSION));
    }
}
