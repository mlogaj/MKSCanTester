//! UI areas of the main window, one module each.
//!
//! * [`top_bar`] – connection controls, motor ID and the global STOP button
//! * [`status_panel`] – left side panel with the motor status (#8)
//! * [`status_bar`] – bottom bar with connection state and counters
//! * [`tabs`] – the tabbed central area
//! * [`scan_window`] – the bus scan window (#7)
//! * [`about`] – the About window (#18)

pub mod about;
pub mod scan_window;
pub mod status_bar;
pub mod status_panel;
pub mod tabs;
pub mod top_bar;

use eframe::egui::Color32;

/// Color of the STOP button and of connection loss warnings.
pub const DANGER: Color32 = Color32::from_rgb(200, 30, 30);
/// Color of the "connected" indicator.
pub const OK: Color32 = Color32::from_rgb(40, 170, 60);
/// Color of transitional states (connecting, disconnecting).
pub const PENDING: Color32 = Color32::from_rgb(220, 160, 20);
