//! CAN Log tab – traffic log with decoding and raw frame sender (#11).
//!
//! * [`buffer`] – ring buffer of decoded frames (description computed once per frame)
//! * [`filter`] – filters and the incrementally maintained list of visible rows
//! * [`sender`] – raw frame sender input, validation and history
//! * [`hex`] – tolerant hex / CAN ID parsing
//! * [`csv`] – CSV export
//!
//! Every TX/RX frame reported by the worker is logged, also while the tab is hidden.
//! **Pause** freezes the table only: frames keep being recorded into the ring buffer
//! (and are counted in the toolbar) and appear when the log is resumed, so nothing is lost
//! up to the buffer capacity. CSV export always works on the buffer.
//!
//! The table is virtualised (only visible rows are laid out), and filtering is incremental,
//! so 10 000+ frames and polling traffic of ~100 frames/s stay cheap.

mod buffer;
mod csv;
mod filter;
mod hex;
mod sender;

use std::fs::File;
use std::io::BufWriter;
use std::time::Instant;

use eframe::egui::{
    self, Align, Button, Color32, ComboBox, DragValue, Key, Label, Layout, RichText, Sense,
    TextEdit, TextStyle,
};
use egui_extras::{Column, TableBuilder};
use mks_protocol::{Frame, FrameDirection, describe};

use self::buffer::{Dir, FrameLog, MAX_CAPACITY, MIN_CAPACITY};
use self::filter::{DirFilter, LogFilter, LogView, known_codes};
use self::hex::{format_hex, format_id, parse_can_id};
use self::sender::RawSender;
use super::TabContext;
use crate::ui::{DANGER, OK};
use crate::worker::{WorkerCommand, WorkerEvent};

/// Colour of TX frames.
const TX_COLOR: Color32 = Color32::from_rgb(90, 150, 240);
/// Colour of RX frames.
const RX_COLOR: Color32 = Color32::from_rgb(60, 175, 95);

/// A message shown below the toolbar (export result).
#[derive(Debug, Clone)]
struct StatusMessage {
    text: String,
    is_error: bool,
}

/// Something the user did with a table row.
#[derive(Debug, Clone, Copy)]
enum RowAction {
    Select(u64),
    LoadIntoSender(Frame),
}

/// State of the CAN Log tab.
#[derive(Debug)]
pub struct CanLogTab {
    log: FrameLog,
    view: LogView,
    filter: LogFilter,
    /// Text of the CAN ID filter (parsed into `filter.id`).
    id_filter_text: String,
    /// `Some(seq)` while paused: frames from `seq` on are recorded but not shown yet.
    paused_at: Option<u64>,
    auto_scroll: bool,
    /// Sequence number of the last row the table was scrolled to.
    last_scrolled_seq: Option<u64>,
    selected: Option<u64>,
    sender: RawSender,
    /// Reference for relative timestamps. Created together with `App::session_start`
    /// (both in `App::new`), so the times match the rest of the application.
    epoch: Instant,
    status: Option<StatusMessage>,
    /// The sender's CAN ID was initialised from the selected motor.
    sender_initialized: bool,
    /// Debug builds: send demo traffic once connected (`MKS_GUI_CAN_LOG_DEMO`).
    demo_pending: bool,
}

impl Default for CanLogTab {
    fn default() -> Self {
        Self {
            log: FrameLog::default(),
            view: LogView::default(),
            filter: LogFilter::default(),
            id_filter_text: String::new(),
            paused_at: None,
            auto_scroll: true,
            last_scrolled_seq: None,
            selected: None,
            sender: RawSender::default(),
            epoch: Instant::now(),
            status: None,
            sender_initialized: false,
            demo_pending: cfg!(debug_assertions)
                && std::env::var_os("MKS_GUI_CAN_LOG_DEMO").is_some(),
        }
    }
}

impl CanLogTab {
    /// Shows the tab.
    pub fn ui(&mut self, ui: &mut egui::Ui, ctx: &mut TabContext<'_>) {
        if !self.sender_initialized {
            self.sender.id_text = ctx.motor_id.to_string();
            self.sender_initialized = true;
        }
        self.send_demo_traffic(ctx);

        self.toolbar(ui);
        self.filter_bar(ui);
        if let Some(status) = &self.status {
            let mut dismiss = false;
            ui.horizontal(|ui| {
                let color = if status.is_error { DANGER } else { OK };
                ui.label(RichText::new(&status.text).color(color));
                dismiss = ui.small_button("×").on_hover_text("Dismiss").clicked();
            });
            if dismiss {
                self.status = None;
            }
        }
        egui::Panel::bottom("can_log_sender")
            .resizable(false)
            .show(ui, |ui| self.sender_ui(ui, ctx));
        self.table(ui);
    }

    /// Receives every worker event (also while the tab is hidden) to record frames.
    pub fn on_event(&mut self, event: &WorkerEvent) {
        let (dir, frame, timestamp) = match event {
            WorkerEvent::FrameTx { frame, timestamp } => (Dir::Tx, frame, timestamp),
            WorkerEvent::FrameRx { frame, timestamp } => (Dir::Rx, frame, timestamp),
            _ => return,
        };
        let time_ms = timestamp
            .saturating_duration_since(self.epoch)
            .as_secs_f64()
            * 1000.0;
        self.log.push(dir, time_ms, *frame);
    }

    fn toolbar(&mut self, ui: &mut egui::Ui) {
        ui.horizontal_wrapped(|ui| {
            let paused = self.paused_at.is_some();
            let (text, tip) = if paused {
                (
                    "Resume",
                    "Show the frames recorded while paused and follow new ones",
                )
            } else {
                (
                    "Pause",
                    "Freeze the table. New frames are still recorded in the buffer and \
                     appear on resume.",
                )
            };
            if ui
                .add(Button::new(text).selected(paused))
                .on_hover_text(tip)
                .clicked()
            {
                self.paused_at = if paused {
                    None
                } else {
                    Some(self.log.next_seq())
                };
            }
            if ui
                .button("Clear")
                .on_hover_text("Remove all frames from the buffer")
                .clicked()
            {
                self.log.clear();
                self.selected = None;
                self.last_scrolled_seq = None;
                if paused {
                    self.paused_at = Some(self.log.next_seq());
                }
            }
            if ui
                .checkbox(&mut self.auto_scroll, "Auto-scroll")
                .on_hover_text("Keep the newest frame in view")
                .changed()
            {
                self.last_scrolled_seq = None;
            }
            ui.separator();
            ui.menu_button("Export CSV…", |ui| {
                if ui.button("All buffered frames…").clicked() {
                    ui.close();
                    self.export_csv(false);
                }
                if ui.button("Shown (filtered) frames…").clicked() {
                    ui.close();
                    self.export_csv(true);
                }
            });
            ui.separator();
            ui.label("Buffer:");
            let mut capacity = self.log.capacity();
            if ui
                .add(
                    DragValue::new(&mut capacity)
                        .range(MIN_CAPACITY..=MAX_CAPACITY)
                        .speed(100)
                        .suffix(" frames"),
                )
                .on_hover_text("Ring buffer size; the oldest frames are dropped when full")
                .changed()
            {
                self.log.set_capacity(capacity);
            }
            ui.separator();
            let mut stats = format!("{} shown / {} buffered", self.view.len(), self.log.len());
            if self.log.dropped() > 0 {
                stats.push_str(&format!(", {} dropped", self.log.dropped()));
            }
            ui.label(stats);
            if let Some(at) = self.paused_at {
                let new = self.log.next_seq().saturating_sub(at);
                ui.label(
                    RichText::new(format!("PAUSED – {new} new frames recorded"))
                        .color(crate::ui::PENDING)
                        .strong(),
                );
            }
        });
    }

    fn filter_bar(&mut self, ui: &mut egui::Ui) {
        ui.horizontal_wrapped(|ui| {
            let label = ui.label("Direction:");
            ComboBox::from_id_salt("can_log_dir_filter")
                .selected_text(self.filter.direction.label())
                .show_ui(ui, |ui| {
                    for d in DirFilter::ALL {
                        ui.selectable_value(&mut self.filter.direction, d, d.label());
                    }
                })
                .response
                .labelled_by(label.id);

            let label = ui.label("ID:");
            let id_input = ui
                .add(
                    TextEdit::singleline(&mut self.id_filter_text)
                        .desired_width(56.0)
                        .hint_text("any"),
                )
                .labelled_by(label.id);
            let id_text = self.id_filter_text.trim();
            if id_text.is_empty() {
                self.filter.id = None;
            } else {
                match parse_can_id(id_text) {
                    Ok(id) => self.filter.id = Some(id),
                    Err(e) => {
                        self.filter.id = None;
                        ui.painter().rect_stroke(
                            id_input.rect,
                            2.0,
                            egui::Stroke::new(1.0, DANGER),
                            egui::StrokeKind::Outside,
                        );
                        id_input.on_hover_text(e);
                    }
                }
            }

            let label = ui.label("Command:");
            let selected = match self.filter.code {
                None => "any".to_owned(),
                Some(c) => code_label(c),
            };
            ComboBox::from_id_salt("can_log_code_filter")
                .selected_text(selected)
                .width(190.0)
                .height(400.0)
                .show_ui(ui, |ui| {
                    ui.selectable_value(&mut self.filter.code, None, "any");
                    for (c, _) in known_codes() {
                        ui.selectable_value(&mut self.filter.code, Some(c), code_label(c));
                    }
                })
                .response
                .labelled_by(label.id);

            let label = ui.label("Search:");
            ui.add(
                TextEdit::singleline(&mut self.filter.text)
                    .desired_width(140.0)
                    .hint_text("text, data, ID"),
            )
            .labelled_by(label.id);
            ui.checkbox(&mut self.filter.hide_polling, "Hide polling")
                .on_hover_text("Hide read-only queries (status polling) and their answers");
            let active = self.filter.is_active() || !self.id_filter_text.is_empty();
            if ui.add_enabled(active, Button::new("Reset")).clicked() {
                self.filter = LogFilter::default();
                self.id_filter_text.clear();
            }
        });
    }

    fn table(&mut self, ui: &mut egui::Ui) {
        self.view.update(&self.log, &self.filter, self.paused_at);
        let rows = self.view.len();
        if self.view.is_empty() {
            let text = if self.log.is_empty() {
                "No frames yet. Connect and send something (e.g. with the raw sender below)."
            } else {
                "No frame matches the filter."
            };
            ui.label(RichText::new(text).weak());
        }

        let row_height = ui
            .text_style_height(&TextStyle::Monospace)
            .max(ui.text_style_height(&TextStyle::Body))
            + 2.0;
        let mut builder = TableBuilder::new(ui)
            .id_salt("can_log_table")
            .striped(true)
            .resizable(true)
            .sense(Sense::click())
            .animate_scrolling(false)
            .stick_to_bottom(self.auto_scroll)
            .auto_shrink(false)
            .cell_layout(Layout::left_to_right(Align::Center))
            .column(Column::initial(82.0).at_least(60.0))
            .column(Column::initial(30.0).at_least(26.0))
            .column(Column::initial(48.0).at_least(40.0))
            .column(Column::initial(30.0).at_least(26.0))
            .column(Column::initial(190.0).at_least(80.0))
            .column(Column::initial(36.0).at_least(30.0))
            .column(Column::remainder().at_least(120.0).clip(true));
        let newest = rows.checked_sub(1).and_then(|r| self.view.seq(r));
        if self.auto_scroll && newest.is_some() && newest != self.last_scrolled_seq {
            builder = builder.scroll_to_row(rows - 1, Some(Align::BOTTOM));
            self.last_scrolled_seq = newest;
        }

        let log = &self.log;
        let view = &self.view;
        let selected = self.selected;
        let mut action = None;
        builder
            .header(20.0, |mut header| {
                for title in ["Time [ms]", "Dir", "ID", "DLC", "Data", "CRC", "Decoded"] {
                    header.col(|ui| {
                        ui.strong(title);
                    });
                }
            })
            .body(|body| {
                body.rows(row_height, rows, |mut row| {
                    let Some(e) = view.seq(row.index()).and_then(|s| log.get_by_seq(s)) else {
                        return;
                    };
                    row.set_selected(selected == Some(e.seq));
                    let dir_color = match e.dir {
                        Dir::Tx => TX_COLOR,
                        Dir::Rx => RX_COLOR,
                    };
                    row.col(|ui| cell(ui, mono(format!("{:.1}", e.time_ms))));
                    row.col(|ui| cell(ui, mono(e.dir.label()).color(dir_color).strong()));
                    row.col(|ui| cell(ui, mono(format_id(e.frame.id()))));
                    row.col(|ui| cell(ui, mono(e.frame.len().to_string())));
                    row.col(|ui| cell(ui, mono(&e.data_hex).color(dir_color)));
                    row.col(|ui| {
                        if e.crc_ok {
                            cell(ui, mono("OK").color(OK));
                        } else {
                            cell(ui, mono("FAIL").color(DANGER).strong());
                        }
                    });
                    row.col(|ui| {
                        let text = RichText::new(&e.description);
                        cell(ui, if e.crc_ok { text } else { text.color(DANGER) });
                    });

                    let response = row.response();
                    if response.clicked() {
                        action = Some(RowAction::Select(e.seq));
                    }
                    if response.double_clicked() {
                        action = Some(RowAction::LoadIntoSender(e.frame));
                    }
                    response.context_menu(|ui| {
                        if ui.button("Load into raw sender").clicked() {
                            action = Some(RowAction::LoadIntoSender(e.frame));
                            ui.close();
                        }
                        if ui.button("Copy as CSV").clicked() {
                            ui.ctx().copy_text(csv::record(e));
                            ui.close();
                        }
                        if ui.button("Copy data hex").clicked() {
                            ui.ctx().copy_text(e.data_hex.clone());
                            ui.close();
                        }
                    });
                });
            });

        match action {
            Some(RowAction::Select(seq)) => {
                self.selected = (self.selected != Some(seq)).then_some(seq);
            }
            Some(RowAction::LoadIntoSender(frame)) => self.sender.load_frame(&frame),
            None => {}
        }
    }

    fn sender_ui(&mut self, ui: &mut egui::Ui, ctx: &mut TabContext<'_>) {
        ui.add_space(4.0);
        ui.horizontal(|ui| {
            ui.strong("Raw sender");
            ui.label(
                RichText::new("sends the bytes as entered – no range or safety checks").weak(),
            );
        });
        let built = self.sender.build();
        let connected = ctx.is_connected();
        let can_send = connected && built.is_ok();
        let mut send = false;
        ui.horizontal_wrapped(|ui| {
            let label = ui.label("CAN ID:");
            ui.add(
                TextEdit::singleline(&mut self.sender.id_text)
                    .desired_width(56.0)
                    .hint_text("1 / 0x01"),
            )
            .labelled_by(label.id)
            .on_hover_text("Decimal, 0x.. or ..h (0 = broadcast)");
            let label = ui.label("Data (hex):");
            let data = ui
                .add(
                    TextEdit::singleline(&mut self.sender.data_text)
                        .desired_width(220.0)
                        .font(TextStyle::Monospace)
                        .hint_text("F3 01"),
                )
                .labelled_by(label.id)
                .on_hover_text("Bytes as hex: F3 01, F3,01, 0xF3 0x01 or F301");
            let enter = data.lost_focus() && ui.input(|i| i.key_pressed(Key::Enter));
            ui.checkbox(&mut self.sender.append_crc, "Append CRC automatically")
                .on_hover_text("Append the MKS checksum (ID + sum of bytes) & 0xFF");
            let reason = if connected {
                "Invalid input"
            } else {
                "Not connected"
            };
            let clicked = ui
                .add_enabled(can_send, Button::new("Send"))
                .on_disabled_hover_text(reason)
                .clicked();
            send = can_send && (clicked || enter);

            let history = self.sender.history.clone();
            ui.add_enabled_ui(!history.is_empty(), |ui| {
                ui.menu_button(format!("History ({})", history.len()), |ui| {
                    for h in &history {
                        if ui.button(mono(h.label())).clicked() {
                            self.sender.load(h);
                            ui.close();
                        }
                    }
                })
                .response
                .on_hover_text("Recently sent raw frames – click one to reuse it");
            });
        });

        ui.horizontal_wrapped(|ui| {
            ui.label("Preview:");
            match &built {
                Ok(frame) => {
                    ui.label(
                        mono(format!(
                            "{} [{}] {}",
                            format_id(frame.id()),
                            frame.len(),
                            format_hex(frame.data())
                        ))
                        .strong(),
                    );
                    ui.label("=");
                    let text = RichText::new(describe(frame, FrameDirection::Request));
                    ui.label(if frame.has_valid_crc() {
                        text
                    } else {
                        text.color(DANGER)
                    });
                }
                Err(e) => {
                    ui.label(RichText::new(e).color(DANGER));
                }
            }
        });
        ui.add_space(2.0);

        if send && let Ok(frame) = built {
            ctx.worker.send(WorkerCommand::SendRaw(frame));
            self.sender.record_sent();
        }
    }

    /// Asks for a path and writes the buffer (or the shown rows) as CSV.
    fn export_csv(&mut self, filtered_only: bool) {
        let Some(path) = rfd::FileDialog::new()
            .set_title("Export CAN log")
            .add_filter("CSV", &["csv"])
            .set_file_name("can-log.csv")
            .save_file()
        else {
            return;
        };
        let result = File::create(&path).and_then(|file| {
            let out = BufWriter::new(file);
            if filtered_only {
                csv::write_csv(out, self.view.entries(&self.log))
            } else {
                csv::write_csv(out, self.log.iter())
            }
        });
        self.status = Some(match result {
            Ok(n) => StatusMessage {
                text: format!("Exported {n} frames to {}", path.display()),
                is_error: false,
            },
            Err(e) => StatusMessage {
                text: format!("Export to {} failed: {e}", path.display()),
                is_error: true,
            },
        });
    }

    /// Debug builds with `MKS_GUI_CAN_LOG_DEMO` set: sends a few frames once connected so
    /// the log can be inspected (and screenshotted) without user input. Use only with the
    /// simulator (`MKS_GUI_AUTOCONNECT=sim`).
    fn send_demo_traffic(&mut self, ctx: &mut TabContext<'_>) {
        if !self.demo_pending || !ctx.is_connected() {
            return;
        }
        self.demo_pending = false;
        const DEMO: &[(u16, &[u8], bool)] = &[
            (1, &[0xF3, 0x01], true),
            (1, &[0x30], true),
            (1, &[0x31], true),
            (1, &[0x32], true),
            (1, &[0x39], true),
            (1, &[0xF1], true),
            (1, &[0xFD, 0x01, 0x40, 0x02, 0x00, 0x0C, 0x80], true),
            (2, &[0x3A], true),
            (2, &[0x40], true),
            (1, &[0x82, 0x05, 0x00], false),
            (0, &[0x4B], true),
        ];
        for &(id, bytes, crc) in DEMO {
            let frame = if crc {
                Frame::with_crc(id, bytes)
            } else {
                Frame::new(id, bytes)
            };
            if let Ok(frame) = frame {
                ctx.worker.send(WorkerCommand::SendRaw(frame));
            }
        }
        self.sender.data_text = "F6 81 2C 02".into();
    }
}

/// `F3 enable motor`.
fn code_label(c: u8) -> String {
    match mks_protocol::code::name(c) {
        Some(name) => format!("{c:02X} {name}"),
        None => format!("{c:02X}"),
    }
}

fn mono(text: impl Into<String>) -> RichText {
    RichText::new(text).monospace()
}

/// A non-selectable, truncated label (so clicks reach the table row).
fn cell(ui: &mut egui::Ui, text: RichText) {
    ui.add(Label::new(text).selectable(false).truncate());
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use egui_kittest::Harness;
    use egui_kittest::kittest::{NodeT, Queryable};

    use super::*;
    use crate::worker::WorkerHandle;

    fn idle_worker() -> WorkerHandle {
        WorkerHandle::spawn_with(
            Box::new(|_| Err(can_transport::TransportError::Disconnected)),
            Box::new(|| {}),
        )
    }

    struct State {
        tab: CanLogTab,
        worker: WorkerHandle,
        telemetry: crate::telemetry::MotorTelemetry,
        motion: crate::motion::MotionSettings,
    }

    fn harness(state: State) -> Harness<'static, State> {
        Harness::builder()
            .with_size(egui::vec2(1100.0, 600.0))
            .build_ui_state(
                |ui, state: &mut State| {
                    let mut ctx = TabContext {
                        connected: false,
                        motor_id: 1,
                        worker: &mut state.worker,
                        telemetry: &state.telemetry,
                        fleet: &[],
                        motion: &mut state.motion,
                        emergency_stop_requested: false,
                    };
                    state.tab.ui(ui, &mut ctx);
                },
                state,
            )
    }

    #[test]
    fn logs_frames_from_worker_events() {
        let mut tab = CanLogTab::default();
        let t = tab.epoch + Duration::from_millis(250);
        let frame = Frame::with_crc(1, &[0xF3, 0x01]).expect("frame");
        tab.on_event(&WorkerEvent::FrameTx {
            frame,
            timestamp: t,
        });
        tab.on_event(&WorkerEvent::FrameRx {
            frame: Frame::with_crc(1, &[0xF3, 0x01]).expect("frame"),
            timestamp: t,
        });
        tab.on_event(&WorkerEvent::Connected("x".into()));
        assert_eq!(tab.log.len(), 2);
        let e: Vec<_> = tab.log.iter().collect();
        assert_eq!(e[0].dir, Dir::Tx);
        assert_eq!(e[0].time_ms, 250.0);
        assert_eq!(e[0].description, "enable motor");
        assert_eq!(e[1].dir, Dir::Rx);
        assert_eq!(e[1].description, "enable: success");
    }

    #[test]
    fn typing_a_raw_frame_shows_the_preview() {
        let mut h = harness(State {
            tab: CanLogTab::default(),
            worker: idle_worker(),
            telemetry: crate::telemetry::MotorTelemetry::new(1),
            motion: crate::motion::MotionSettings::default(),
        });
        h.run();
        // The CAN ID is initialised from the selected motor.
        assert_eq!(h.state().tab.sender.id_text, "1");
        assert!(h.query_by_label_contains("enter data bytes").is_some());

        h.get_by_role_and_label(egui::accesskit::Role::TextInput, "Data (hex):")
            .focus();
        h.run();
        h.get_by_role_and_label(egui::accesskit::Role::TextInput, "Data (hex):")
            .type_text("f3,0x01");
        h.run();
        assert_eq!(h.state().tab.sender.data_text, "f3,0x01");
        assert!(h.query_by_label("0x001 [3] F3 01 F5").is_some());
        assert!(h.query_by_label("enable motor").is_some());
        // Not connected: the Send button is disabled.
        let send = h.get_by_label("Send");
        assert!(send.accesskit_node().is_disabled());
    }

    #[test]
    fn table_shows_logged_frames() {
        let mut tab = CanLogTab::default();
        for i in 0..50u8 {
            tab.on_event(&WorkerEvent::FrameRx {
                frame: Frame::with_crc(2, &[0x32, 0x00, i]).expect("frame"),
                timestamp: tab.epoch,
            });
        }
        tab.on_event(&WorkerEvent::FrameTx {
            frame: Frame::new(1, &[0x82, 0x05, 0x00]).expect("frame"),
            timestamp: tab.epoch,
        });
        let mut h = harness(State {
            tab,
            worker: idle_worker(),
            telemetry: crate::telemetry::MotorTelemetry::new(1),
            motion: crate::motion::MotionSettings::default(),
        });
        h.run();
        assert!(h.query_by_label("51 shown / 51 buffered").is_some());
        // Auto-scroll keeps the newest frame (with a CRC failure) visible.
        assert!(h.query_by_label("FAIL").is_some());

        h.state_mut().tab.filter.direction = DirFilter::Rx;
        h.run();
        assert!(h.query_by_label("50 shown / 51 buffered").is_some());

        // Pause and status message render (all glyphs available in the default fonts).
        h.state_mut().tab.paused_at = Some(51);
        h.state_mut().tab.status = Some(StatusMessage {
            text: "Exported 51 frames to x.csv".into(),
            is_error: false,
        });
        h.run();
        assert!(h.query_by_label("PAUSED – 0 new frames recorded").is_some());
        assert!(h.query_by_label("Exported 51 frames to x.csv").is_some());
    }
}
