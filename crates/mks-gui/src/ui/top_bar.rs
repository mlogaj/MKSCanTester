//! Top bar: interface, port, bitrate, Connect/Disconnect, motor ID (with bus scan and
//! quick pick of found motors) and the global STOP.

use can_transport::Bitrate;
use can_transport::slcan::PortInfo;
use eframe::egui::{self, Align, Layout, RichText};

use super::DANGER;
use crate::app::{App, ConnectionState};
use crate::connection::{GsUsbDeviceList, Interface, list_gs_usb_devices};
use crate::settings::MAX_MOTOR_ID;

/// Shows the top bar.
pub fn show(ui: &mut egui::Ui, app: &mut App) {
    egui::Panel::top("top_bar").show(ui, |ui| {
        ui.add_space(4.0);
        ui.horizontal(|ui| {
            // Lay out from the right first so STOP always stays visible.
            ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                stop_button(ui, app);
                ui.separator();
                ui.with_layout(Layout::left_to_right(Align::Center), |ui| {
                    connection_controls(ui, app);
                    ui.separator();
                    motor_id(ui, app);
                });
            });
        });
        ui.add_space(4.0);
    });
}

/// Shows a red banner while the last connection ended with an error.
pub fn show_connection_lost_banner(ui: &mut egui::Ui, app: &mut App) {
    let Some(reason) = app.connection_lost.clone() else {
        return;
    };
    let frame = egui::Frame::default()
        .fill(DANGER)
        .inner_margin(egui::Margin::symmetric(8, 6));
    egui::Panel::top("connection_lost")
        .frame(frame)
        .show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label(
                    RichText::new(format!("Connection lost / failed: {reason}"))
                        .color(egui::Color32::WHITE)
                        .strong(),
                );
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    if ui.button("Dismiss").clicked() {
                        app.connection_lost = None;
                    }
                });
            });
        });
}

fn connection_controls(ui: &mut egui::Ui, app: &mut App) {
    let editable = !app.is_busy_or_connected();
    ui.add_enabled_ui(editable, |ui| {
        interface_selector(ui, app);
        port_selector(ui, app);
        bitrate_selector(ui, app);
    });
    connect_button(ui, app);
}

fn interface_selector(ui: &mut egui::Ui, app: &mut App) {
    ui.label("Interface");
    let before = app.settings.interface;
    egui::ComboBox::from_id_salt("interface")
        .selected_text(app.settings.interface.label())
        .width(150.0)
        .show_ui(ui, |ui| {
            for interface in Interface::ALL {
                interface_entry(ui, &mut app.settings.interface, interface);
            }
        });
    if app.settings.interface != before {
        preselect_port(ui, app);
    }
}

/// After an interface change, keeps the port setting if it names a device of the new
/// interface, otherwise selects its first device (selection only, nothing is opened).
fn preselect_port(ui: &egui::Ui, app: &mut App) {
    let current = app.settings.port.as_deref();
    match app.settings.interface {
        Interface::Slcan => {
            if !app
                .ports
                .ports
                .iter()
                .any(|p| Some(p.name.as_str()) == current)
            {
                app.settings.port = app.ports.ports.first().map(|p| p.name.clone());
            }
        }
        Interface::GsUsb => {
            let list = refresh_gs_usb(ui);
            if current.is_none_or(|id| list.find(id).is_none()) {
                app.settings.port = list.devices.first().map(|d| d.id());
            }
        }
        Interface::Simulator => {}
    }
}

/// Key of the cached gs_usb device list in egui's temporary memory.
fn gs_usb_cache_id() -> egui::Id {
    egui::Id::unique("gs_usb_devices")
}

/// Re-enumerates gs_usb adapters (no device is opened) and caches the result.
fn refresh_gs_usb(ui: &egui::Ui) -> GsUsbDeviceList {
    let list = list_gs_usb_devices();
    ui.ctx()
        .data_mut(|d| d.insert_temp(gs_usb_cache_id(), list.clone()));
    list
}

/// The cached gs_usb device list, enumerated on first use.
fn gs_usb_devices(ui: &egui::Ui) -> GsUsbDeviceList {
    match ui
        .ctx()
        .data(|d| d.get_temp::<GsUsbDeviceList>(gs_usb_cache_id()))
    {
        Some(list) => list,
        None => refresh_gs_usb(ui),
    }
}

/// One interface entry; unavailable interfaces are shown disabled with the reason.
fn interface_entry(ui: &mut egui::Ui, selected: &mut Interface, interface: Interface) {
    let label = match interface.unavailable_reason() {
        Some(reason) => format!("{} ({reason})", interface.label()),
        None => interface.label().to_owned(),
    };
    let response = ui.add_enabled(
        interface.is_available(),
        egui::Button::selectable(*selected == interface, label),
    );
    if response.clicked() {
        *selected = interface;
    }
}

fn port_selector(ui: &mut egui::Ui, app: &mut App) {
    if app.settings.interface == Interface::GsUsb {
        gs_usb_selector(ui, app);
        return;
    }
    let uses_port = app.settings.interface.uses_serial_port();
    ui.add_enabled_ui(uses_port, |ui| {
        ui.label("Port");
        egui::ComboBox::from_id_salt("port")
            .selected_text(selected_port_text(app))
            .width(220.0)
            .show_ui(ui, |ui| port_entries(ui, app));
        if ui
            .button("Refresh")
            .on_hover_text("Refresh the serial port list")
            .clicked()
        {
            app.refresh_ports();
        }
    });
}

fn selected_port_text(app: &App) -> String {
    let Some(name) = app.settings.port.as_deref() else {
        return "– none –".to_owned();
    };
    match app.ports.ports.iter().find(|p| p.name == name) {
        Some(port) if port.likely_canable => canable_label(port),
        Some(port) => port.label(),
        None => format!("{name} (not found)"),
    }
}

/// Label of a port detected as CANable.
fn canable_label(port: &PortInfo) -> String {
    format!("{} [CANable]", port.label())
}

fn port_entries(ui: &mut egui::Ui, app: &mut App) {
    if let Some(error) = &app.ports.error {
        ui.colored_label(DANGER, error);
    }
    if app.ports.ports.is_empty() {
        ui.weak("No serial ports found");
    }
    for port in &app.ports.ports {
        let text = if port.likely_canable {
            RichText::new(canable_label(port)).strong()
        } else {
            RichText::new(port.label())
        };
        let selected = app.settings.port.as_deref() == Some(port.name.as_str());
        let response = ui.add(egui::Button::selectable(selected, text));
        let response = if port.likely_canable {
            response.on_hover_text("Detected as CANable (slcan firmware)")
        } else {
            response
        };
        if response.clicked() {
            app.settings.port = Some(port.name.clone());
        }
    }
}

/// Adapter selector of the gs_usb interface (adapters listed by serial number).
fn gs_usb_selector(ui: &mut egui::Ui, app: &mut App) {
    let list = gs_usb_devices(ui);
    let selected_text = match app.settings.port.as_deref() {
        None => "– none –".to_owned(),
        Some(id) => list
            .find(id)
            .map_or_else(|| format!("{id} (not found)"), |d| d.label()),
    };
    ui.label("Adapter");
    egui::ComboBox::from_id_salt("gs_usb_device")
        .selected_text(selected_text)
        .width(220.0)
        .show_ui(ui, |ui| {
            if let Some(error) = &list.error {
                ui.colored_label(DANGER, error);
            }
            if list.devices.is_empty() {
                ui.weak("No gs_usb (candleLight) adapters found");
            }
            for device in &list.devices {
                let id = device.id();
                let selected = app.settings.port.as_deref() == Some(id.as_str());
                if ui
                    .add(egui::Button::selectable(selected, device.label()))
                    .clicked()
                {
                    app.settings.port = Some(id);
                }
            }
        });
    if ui
        .button("Refresh")
        .on_hover_text("Refresh the gs_usb adapter list (WinUSB driver required on Windows)")
        .clicked()
    {
        refresh_gs_usb(ui);
    }
}

fn bitrate_selector(ui: &mut egui::Ui, app: &mut App) {
    ui.label("Bitrate");
    let mut bitrate = app.settings.bitrate();
    egui::ComboBox::from_id_salt("bitrate")
        .selected_text(bitrate.to_string())
        .width(60.0)
        .show_ui(ui, |ui| {
            for b in Bitrate::MKS_SUPPORTED {
                ui.selectable_value(&mut bitrate, b, b.to_string());
            }
        });
    app.settings.set_bitrate(bitrate);
}

fn connect_button(ui: &mut egui::Ui, app: &mut App) {
    match app.connection {
        ConnectionState::Disconnected => {
            let response = ui.add_enabled(app.can_connect(), egui::Button::new("Connect"));
            if response.clicked() {
                app.connect();
            }
        }
        ConnectionState::Connected { .. } => {
            let response = ui.button("Disconnect").on_hover_text(
                "Sends an emergency stop to the watched motors, then closes the adapter",
            );
            if response.clicked() {
                app.disconnect();
            }
        }
        ConnectionState::Connecting => {
            ui.add_enabled(false, egui::Button::new("Connecting…"));
        }
        ConnectionState::Disconnecting => {
            ui.add_enabled(false, egui::Button::new("Disconnecting…"));
        }
    }
}

fn motor_id(ui: &mut egui::Ui, app: &mut App) {
    ui.label("Motor ID");
    ui.add(
        egui::DragValue::new(&mut app.settings.motor_id)
            .range(1..=MAX_MOTOR_ID)
            .speed(0.1),
    )
    .on_hover_text("CAN ID of the selected motor (1–2047); more motors in the motor list");
    found_motor_picker(ui, app);
    let scan_text = if app.scanner.is_running() {
        "Scanning…"
    } else {
        "Scan…"
    };
    if ui
        .selectable_label(app.scan_window_open, scan_text)
        .on_hover_text("Find the motors on the bus (#7)")
        .clicked()
    {
        app.scan_window_open = !app.scan_window_open;
    }
}

/// Quick pick of the motors found by the last bus scan (hidden if none were found).
fn found_motor_picker(ui: &mut egui::Ui, app: &mut App) {
    let motors: Vec<(u16, String)> = app.scanner.found().map(|m| (m.id, m.summary())).collect();
    if motors.is_empty() {
        return;
    }
    let mut selected = app.settings.motor_id;
    egui::ComboBox::from_id_salt("found_motors")
        .selected_text(format!("{} found", motors.len()))
        .width(70.0)
        .show_ui(ui, |ui| {
            for (id, summary) in &motors {
                ui.selectable_value(&mut selected, *id, summary);
            }
        })
        .response
        .on_hover_text("Motors found by the last bus scan");
    if selected != app.settings.motor_id {
        app.select_motor(selected);
    }
}

fn stop_button(ui: &mut egui::Ui, app: &mut App) {
    let text = RichText::new("STOP")
        .size(22.0)
        .strong()
        .color(egui::Color32::WHITE);
    let button = egui::Button::new(text)
        .fill(DANGER)
        .min_size(egui::vec2(120.0, 40.0));
    let response = ui.add(button).on_hover_text(
        "Emergency stop (F7H, Esc) of all motors in the motor list and of a running \
             sequence, each individually, then once to the broadcast ID 0",
    );
    if response.clicked() {
        app.emergency_stop();
    }
}
