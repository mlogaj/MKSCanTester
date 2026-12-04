//! CAN Log tab – traffic log with decoding and raw frame sender (#11).

use eframe::egui;

use super::{TabContext, placeholder};
use crate::worker::WorkerEvent;

/// State of the CAN Log tab.
#[derive(Debug, Default)]
pub struct CanLogTab {}

impl CanLogTab {
    /// Shows the tab.
    pub fn ui(&mut self, ui: &mut egui::Ui, ctx: &mut TabContext<'_>) {
        placeholder::show(
            ui,
            ctx,
            "CAN Log",
            11,
            "Decoded TX/RX frames, filters, raw sender and CSV export.",
        );
    }

    /// Receives every worker event (also while the tab is hidden) to record frames.
    pub fn on_event(&mut self, _event: &WorkerEvent) {}
}
