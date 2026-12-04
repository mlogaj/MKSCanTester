//! Charts tab – live charts and CSV recording (#15).
//!
//! * [`series`] – incremental plot data cache fed from the telemetry history.
//! * [`record`] – CSV recording (file format documented there).
//!
//! Three stacked plots share the time axis (seconds since the first sample, linked x axis
//! and cursor): position (own unit selector), speed in rpm and angle error in degrees.
//! During a move started on the Position tab, the move target is drawn as a dashed line
//! in the position plot.
//!
//! [`ChartsTab::update`] runs every frame, also while the tab is hidden (called from
//! `Tabs::show`), so the plot cache and a running recording never miss samples.
//!
//! The sample rate equals the status poll interval (Settings, 10–500 ms): 100 Hz needs
//! 10 ms. The telemetry history buffers 60 s at 100 Hz, so a frame that is late (window
//! minimized, …) does not lose samples.
//!
//! While **live**, the plots follow the newest sample and scale y automatically; zoom and
//! pan are disabled. **Pause** freezes the view (data keeps being collected and recorded)
//! and enables zoom (wheel, right-drag box) and pan (drag); **Reset view** restores the
//! frozen window with automatic y scaling.
//!
//! # Several motors (#17)
//!
//! Every watched motor has its own plot cache (fed every frame, kept while another motor
//! is selected); all caches share one time axis. With more than one watched motor the
//! toolbar offers a checkbox per motor: the plotted motors are overlaid, one colour per
//! motor (legend), the selected motor always included. The readout shows the selected
//! motor in full and position/speed of the other plotted motors. The move target and the
//! CSV recording belong to the selected motor only.

pub mod record;
pub mod series;

use std::collections::{BTreeMap, BTreeSet};
use std::fs::File;
use std::io::BufWriter;
use std::path::PathBuf;
use std::time::Instant;

use eframe::egui::{self, Color32, RichText};
use egui_plot::{Legend, Line, LineStyle, Plot, PlotBounds, PlotPoint, PlotPoints};

use self::record::{CsvFormat, FileRecording, Recorder};
use self::series::{MAX_DRAW_POINTS, Series, SeriesCache, decimate, y_range};
use super::TabContext;
use crate::telemetry::{MotorTelemetry, PositionUnit};
use crate::ui::DANGER;

/// Color of the position line.
const POSITION_COLOR: Color32 = Color32::from_rgb(70, 140, 230);
/// Color of the move target.
const TARGET_COLOR: Color32 = Color32::from_rgb(150, 150, 150);
/// Color of the speed line.
const SPEED_COLOR: Color32 = Color32::from_rgb(230, 140, 40);
/// Color of the angle error line.
const ERROR_COLOR: Color32 = Color32::from_rgb(210, 70, 90);

/// Visible time span.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum TimeWindow {
    /// Last 10 s.
    S10,
    /// Last 30 s.
    #[default]
    S30,
    /// Last 60 s.
    S60,
    /// Last 5 min.
    M5,
    /// Everything cached.
    All,
}

impl TimeWindow {
    /// All windows in selector order.
    pub const ALL: [TimeWindow; 5] = [
        TimeWindow::S10,
        TimeWindow::S30,
        TimeWindow::S60,
        TimeWindow::M5,
        TimeWindow::All,
    ];

    /// Label in the selector.
    pub fn label(self) -> &'static str {
        match self {
            TimeWindow::S10 => "10 s",
            TimeWindow::S30 => "30 s",
            TimeWindow::S60 => "60 s",
            TimeWindow::M5 => "5 min",
            TimeWindow::All => "All",
        }
    }

    /// Length in seconds (`None` = all).
    pub fn seconds(self) -> Option<f64> {
        match self {
            TimeWindow::S10 => Some(10.0),
            TimeWindow::S30 => Some(30.0),
            TimeWindow::S60 => Some(60.0),
            TimeWindow::M5 => Some(300.0),
            TimeWindow::All => None,
        }
    }

    /// The x range ending at `latest` (chart seconds); `earliest` is used for "All".
    pub fn range(self, earliest: Option<f64>, latest: Option<f64>) -> (f64, f64) {
        let span = self.seconds();
        match latest {
            None => (0.0, span.unwrap_or(10.0)),
            Some(end) => {
                let start = match span {
                    Some(s) => end - s,
                    None => earliest.unwrap_or(end).min(end - 1.0),
                };
                (start, end)
            }
        }
    }
}

/// Which signals are shown.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Visible {
    position: bool,
    target: bool,
    speed: bool,
    angle_error: bool,
}

impl Default for Visible {
    fn default() -> Self {
        Self {
            position: true,
            target: true,
            speed: true,
            angle_error: true,
        }
    }
}

/// A message below the recording controls.
#[derive(Debug, Clone, PartialEq, Eq)]
struct Status {
    text: String,
    is_error: bool,
}

/// Line colours of the motors when several motors are plotted (by position of the motor
/// ID among the watched motors).
const MOTOR_COLORS: [Color32; 8] = [
    Color32::from_rgb(70, 140, 230),
    Color32::from_rgb(230, 140, 40),
    Color32::from_rgb(60, 170, 90),
    Color32::from_rgb(170, 100, 210),
    Color32::from_rgb(210, 70, 90),
    Color32::from_rgb(40, 170, 170),
    Color32::from_rgb(170, 120, 60),
    Color32::from_rgb(130, 130, 130),
];

/// State of the Charts tab.
#[derive(Debug, Default)]
pub struct ChartsTab {
    /// Plot data per watched motor (#17), kept while another motor is selected.
    caches: BTreeMap<u16, SeriesCache>,
    /// The selected motor (its cache feeds the readout, target and recording).
    selected: u16,
    /// Common time zero of all caches.
    origin: Option<Instant>,
    /// Position unit of all caches.
    unit: PositionUnit,
    /// Watched motors the user excluded from the plots.
    hidden: BTreeSet<u16>,
    /// Shown while the selected motor has no cache yet.
    empty: SeriesCache,
    window: TimeWindow,
    visible: Visible,
    /// Frozen right edge of the view (chart seconds) while paused.
    paused_at: Option<f64>,
    /// Apply the default bounds on the next frame (after pause / reset view).
    reset_view: bool,
    /// X range shown in the last frame (for windowing the data while paused).
    view_x: Option<(f64, f64)>,
    /// Time under the mouse pointer in the last frame.
    hover_x: Option<f64>,
    recording: Option<FileRecording>,
    csv_format: CsvFormat,
    status: Option<Status>,
}

impl ChartsTab {
    /// Feeds new telemetry into the plot cache and a running recording. Called every
    /// frame, also while the tab is hidden; `target` is the target (encoder counts) of a
    /// move running on the Position tab.
    pub fn update(&mut self, telemetry: &MotorTelemetry, target: Option<i64>) {
        self.update_fleet(&[telemetry], telemetry, target);
    }

    /// Like [`ChartsTab::update`] for all watched motors (#17): `fleet` holds the
    /// telemetry of every watched motor, `selected` the one of the selected motor (it may
    /// be part of `fleet`). Each motor has its own cache; all share one time axis. Caches
    /// of motors no longer watched are dropped.
    pub fn update_fleet(
        &mut self,
        fleet: &[&MotorTelemetry],
        selected: &MotorTelemetry,
        target: Option<i64>,
    ) {
        let now = Instant::now();
        let mut all: Vec<&MotorTelemetry> = fleet.to_vec();
        if !all.iter().any(|t| t.motor_id == selected.motor_id) {
            all.push(selected);
        }
        self.selected = selected.motor_id;
        self.caches
            .retain(|id, _| all.iter().any(|t| t.motor_id == *id));
        let unit = self.unit;
        for t in &all {
            self.caches.entry(t.motor_id).or_insert_with(|| {
                let mut c = SeriesCache::default();
                c.set_unit(unit);
                c
            });
        }
        if self.origin.is_none() {
            // Time zero: the oldest sample not plotted yet of any motor.
            self.origin = all
                .iter()
                .filter_map(|t| self.caches.get(&t.motor_id)?.first_pending(&t.history))
                .min();
        }
        for t in &all {
            if let Some(cache) = self.caches.get_mut(&t.motor_id) {
                if let Some(origin) = self.origin {
                    cache.adopt_origin(origin);
                }
                let target = target.filter(|_| t.motor_id == selected.motor_id);
                cache.update(t, target, now);
            }
        }
        if self.origin.is_none() {
            self.origin = self.caches.values().filter_map(SeriesCache::origin).min();
        }
        let telemetry = selected;
        if let Some(rec) = &mut self.recording
            && let Err(e) = rec.recorder.ingest(&telemetry.history, now)
        {
            let path = rec.path.display().to_string();
            self.recording = None;
            self.status = Some(Status {
                text: format!("Recording to {path} failed: {e}"),
                is_error: true,
            });
        }
    }

    /// `true` while a CSV recording runs.
    pub fn is_recording(&self) -> bool {
        self.recording.is_some()
    }

    /// The plot data of the selected motor.
    fn cache(&self) -> &SeriesCache {
        self.caches.get(&self.selected).unwrap_or(&self.empty)
    }

    /// The plot data of `motor`, if it is watched.
    pub fn motor_cache(&self, motor: u16) -> Option<&SeriesCache> {
        self.caches.get(&motor)
    }

    /// The plotted motors: the selected one first, then the other watched motors that
    /// are not hidden.
    pub fn plotted(&self) -> Vec<u16> {
        let mut ids = vec![self.selected];
        ids.extend(
            self.caches
                .keys()
                .copied()
                .filter(|id| *id != self.selected && !self.hidden.contains(id)),
        );
        ids
    }

    /// Line colour of `motor` when several motors are plotted.
    fn motor_color(&self, motor: u16) -> Color32 {
        let index = self.caches.keys().position(|id| *id == motor).unwrap_or(0);
        MOTOR_COLORS[index % MOTOR_COLORS.len()]
    }

    /// Newest time of the plotted motors (chart seconds).
    fn latest_x(&self) -> Option<f64> {
        self.plotted()
            .into_iter()
            .filter_map(|id| self.caches.get(&id)?.latest_x())
            .reduce(f64::max)
    }

    /// Oldest time of the plotted motors (chart seconds).
    fn earliest_x(&self) -> Option<f64> {
        self.plotted()
            .into_iter()
            .filter_map(|id| self.caches.get(&id)?.earliest_x())
            .reduce(f64::min)
    }

    fn set_unit(&mut self, unit: PositionUnit) {
        self.unit = unit;
        for c in self.caches.values_mut() {
            c.set_unit(unit);
        }
    }

    fn clear(&mut self) {
        for c in self.caches.values_mut() {
            c.clear();
        }
        self.origin = None;
    }

    /// Starts recording to `path` (only samples arriving from now on).
    pub fn start_recording(&mut self, path: PathBuf, telemetry: &MotorTelemetry) {
        let result = File::create(&path).and_then(|file| {
            Recorder::start(
                BufWriter::new(file),
                telemetry.history.next_seq(),
                self.unit,
                telemetry.microstep,
                self.csv_format,
                Instant::now(),
            )
        });
        match result {
            Ok(recorder) => {
                self.recording = Some(FileRecording { recorder, path });
                self.status = None;
            }
            Err(e) => {
                self.status = Some(Status {
                    text: format!("Cannot record to {}: {e}", path.display()),
                    is_error: true,
                });
            }
        }
    }

    /// Stops the recording and closes the file.
    pub fn stop_recording(&mut self) {
        let Some(FileRecording { recorder, path }) = self.recording.take() else {
            return;
        };
        let dropped = recorder.dropped();
        self.status = Some(match recorder.finish() {
            Ok((_, rows)) => Status {
                text: format!(
                    "Saved {rows} rows to {}{}",
                    path.display(),
                    if dropped > 0 {
                        format!(" ({dropped} samples lost)")
                    } else {
                        String::new()
                    }
                ),
                is_error: false,
            },
            Err(e) => Status {
                text: format!("Writing {} failed: {e}", path.display()),
                is_error: true,
            },
        });
    }

    fn choose_file_and_record(&mut self, telemetry: &MotorTelemetry) {
        if let Some(path) = rfd::FileDialog::new()
            .set_title("Record charts to CSV")
            .add_filter("CSV", &["csv"])
            .set_file_name("mks-recording.csv")
            .save_file()
        {
            self.start_recording(path, telemetry);
        }
    }

    /// Shows the tab.
    pub fn ui(&mut self, ui: &mut egui::Ui, ctx: &mut TabContext<'_>) {
        self.toolbar(ui);
        self.recording_bar(ui, ctx.telemetry);
        self.readout(ui, ctx);
        ui.add_space(2.0);
        self.plots(ui);
    }

    fn toolbar(&mut self, ui: &mut egui::Ui) {
        ui.horizontal_wrapped(|ui| {
            let label = ui.label("Window:");
            egui::ComboBox::from_id_salt("charts_window")
                .selected_text(self.window.label())
                .width(70.0)
                .show_ui(ui, |ui| {
                    for w in TimeWindow::ALL {
                        if ui
                            .selectable_value(&mut self.window, w, w.label())
                            .changed()
                        {
                            self.reset_view = true;
                        }
                    }
                })
                .response
                .labelled_by(label.id);
            let paused = self.paused_at.is_some();
            let pause_text = if paused { "Resume" } else { "Pause" };
            if ui
                .selectable_label(paused, pause_text)
                .on_hover_text("Freeze the view; data keeps being collected and recorded")
                .clicked()
            {
                self.paused_at = if paused {
                    None
                } else {
                    Some(self.latest_x().unwrap_or(0.0))
                };
                self.reset_view = true;
            }
            if ui
                .add_enabled(paused, egui::Button::new("Reset view"))
                .on_hover_text("Show the paused window again with automatic y scaling")
                .clicked()
            {
                self.reset_view = true;
            }
            if ui
                .button("Clear")
                .on_hover_text("Remove the plotted data (does not affect a recording)")
                .clicked()
            {
                self.clear();
                self.paused_at = None;
                self.reset_view = true;
            }
            ui.separator();
            ui.checkbox(&mut self.visible.position, "Position");
            ui.add_enabled(
                self.visible.position,
                egui::Checkbox::new(&mut self.visible.target, "Target"),
            )
            .on_hover_text("Target of a move started on the Position tab");
            ui.checkbox(&mut self.visible.speed, "Speed");
            ui.checkbox(&mut self.visible.angle_error, "Angle error");
            ui.separator();
            let label = ui.label("Unit:");
            let mut unit = self.unit;
            egui::ComboBox::from_id_salt("charts_unit")
                .selected_text(unit.label())
                .width(70.0)
                .show_ui(ui, |ui| {
                    for u in PositionUnit::ALL {
                        ui.selectable_value(&mut unit, u, u.name());
                    }
                })
                .response
                .labelled_by(label.id);
            if unit != self.unit {
                self.set_unit(unit);
                self.reset_view = true;
            }
            self.motor_picker(ui);
        });
    }

    /// One checkbox per watched motor (only with more than one watched motor).
    fn motor_picker(&mut self, ui: &mut egui::Ui) {
        if self.caches.len() < 2 {
            return;
        }
        ui.separator();
        ui.label("Motors:");
        let ids: Vec<u16> = self.caches.keys().copied().collect();
        for id in ids {
            let selected = id == self.selected;
            let mut shown = selected || !self.hidden.contains(&id);
            let text = RichText::new(format!("M{id}"))
                .strong()
                .color(self.motor_color(id));
            let response = ui
                .add_enabled(!selected, egui::Checkbox::new(&mut shown, text))
                .on_hover_text(format!("Plot motor {id} (overlay)"))
                .on_disabled_hover_text("The selected motor is always plotted");
            if response.changed() {
                if shown {
                    self.hidden.remove(&id);
                } else {
                    self.hidden.insert(id);
                }
                self.reset_view = true;
            }
        }
    }

    fn recording_bar(&mut self, ui: &mut egui::Ui, telemetry: &MotorTelemetry) {
        ui.horizontal_wrapped(|ui| {
            if let Some(rec) = &self.recording {
                if ui
                    .button(RichText::new("Stop recording").color(DANGER))
                    .clicked()
                {
                    self.stop_recording();
                } else {
                    let r = &rec.recorder;
                    let mut text = format!(
                        "REC {:.1} s, {} rows to {}",
                        r.elapsed(Instant::now()).as_secs_f64(),
                        r.rows(),
                        rec.path.display()
                    );
                    if r.dropped() > 0 {
                        text.push_str(&format!(" ({} samples lost)", r.dropped()));
                    }
                    ui.label(RichText::new(text).color(DANGER));
                }
            } else {
                if ui
                    .button("Start recording...")
                    .on_hover_text(
                        "Choose a CSV file and record position, speed and angle error \
                         (one row per poll round; continues while other tabs are shown)",
                    )
                    .clicked()
                {
                    self.choose_file_and_record(telemetry);
                }
                let label = ui.label("Format:");
                egui::ComboBox::from_id_salt("charts_csv_format")
                    .selected_text(self.csv_format.name())
                    .show_ui(ui, |ui| {
                        for f in CsvFormat::ALL {
                            ui.selectable_value(&mut self.csv_format, f, f.name());
                        }
                    })
                    .response
                    .labelled_by(label.id)
                    .on_hover_text(
                        "Standard: comma separator, decimal point. Regional: semicolon \
                         separator, decimal comma (spreadsheets with a decimal comma).",
                    );
                if let Some(status) = &self.status {
                    let color = if status.is_error {
                        DANGER
                    } else {
                        ui.visuals().text_color()
                    };
                    ui.label(RichText::new(&status.text).color(color));
                }
            }
        });
    }

    /// Values at the hovered time (or the newest values) and hints.
    fn readout(&self, ui: &mut egui::Ui, ctx: &TabContext<'_>) {
        let unit = self.unit;
        let latest = self.latest_x();
        let plotted = self.plotted();
        let overlay = plotted.len() > 1;
        // Values only where data exists (not when hovering empty parts of the time axis).
        let hover = self.hover_x.filter(|x| {
            self.earliest_x().is_some_and(|e| *x >= e) && latest.is_some_and(|l| *x <= l + 0.5)
        });
        let at = hover.or(latest);
        let mut parts = Vec::new();
        if let Some(x) = at {
            let prefix = if hover.is_some() { "Cursor" } else { "Latest" };
            parts.push(format!("{prefix}: t = {x:.3} s"));
            if overlay {
                parts.push(format!("M{}:", self.selected));
            }
            let value = |s: &Series| s.nearest(x).map(|p| p.y);
            if self.visible.position
                && let Some(v) = value(self.cache().position())
            {
                parts.push(format!(
                    "position {} {}",
                    format_value(v, unit),
                    unit.label()
                ));
            }
            if self.visible.position
                && self.visible.target
                && let Some(t) = self
                    .cache()
                    .targets()
                    .iter()
                    .find(|t| (t.from..=t.to).contains(&x))
            {
                let v = unit.from_encoder(t.counts, self.cache().microstep());
                parts.push(format!("target {} {}", format_value(v, unit), unit.label()));
            }
            if self.visible.speed
                && let Some(v) = value(self.cache().speed())
            {
                parts.push(format!("speed {v:.0} rpm"));
            }
            if self.visible.angle_error
                && let Some(v) = value(self.cache().angle_error())
            {
                parts.push(format!("angle error {v:.3} deg"));
            }
            for &id in plotted.iter().skip(1) {
                let Some(cache) = self.caches.get(&id) else {
                    continue;
                };
                let mut motor = Vec::new();
                if let Some(v) = value(cache.position()) {
                    motor.push(format!("{} {}", format_value(v, unit), unit.label()));
                }
                if let Some(v) = value(cache.speed()) {
                    motor.push(format!("{v:.0} rpm"));
                }
                if !motor.is_empty() {
                    parts.push(format!("M{id}: {}", motor.join(", ")));
                }
            }
        } else if ctx.connected {
            parts.push("Waiting for data...".to_owned());
        } else {
            parts.push("Not connected - no data.".to_owned());
        }
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new(parts.join("   |   ")).monospace());
        });
        let mode = if self.paused_at.is_some() {
            "PAUSED - drag to pan, wheel to zoom, right-drag to zoom a box."
        } else {
            "Live - pause to zoom and pan."
        };
        let mut hint =
            format!("{mode} Sample rate = poll interval (Settings); 10 ms gives 100 Hz.");
        let dropped: u64 = self.caches.values().map(SeriesCache::dropped).sum();
        if dropped > 0 {
            hint.push_str(&format!(" {dropped} samples missed."));
        }
        ui.label(RichText::new(hint).weak().small());
    }

    fn plots(&mut self, ui: &mut egui::Ui) {
        let live = self.paused_at.is_none();
        let latest = self.paused_at.or_else(|| self.latest_x());
        let default_x = self.window.range(self.earliest_x(), latest);
        // Data range handed to the plots: the window while live; around the last view
        // while paused (so zooming out and panning show data).
        let data_x = if live || self.reset_view {
            default_x
        } else {
            let (a, b) = self.view_x.unwrap_or(default_x);
            let w = (b - a).max(1e-3);
            (a - w, b + w)
        };
        let apply_bounds = live || std::mem::take(&mut self.reset_view);

        let count = [
            self.visible.position,
            self.visible.speed,
            self.visible.angle_error,
        ]
        .into_iter()
        .filter(|v| *v)
        .count();
        if count == 0 {
            ui.label("Select at least one signal.");
            return;
        }
        let spacing = ui.spacing().item_spacing.y;
        let height =
            ((ui.available_height() - spacing * (count as f32 - 1.0)) / count as f32).max(80.0);
        let buckets = (ui.available_width() as usize).max(100);
        let group = egui::Id::unique("charts_x_link");
        let unit = self.unit;
        // (motor, cache, colour of the motor when overlaid)
        let motors: Vec<(u16, &SeriesCache, Color32)> = self
            .plotted()
            .into_iter()
            .filter_map(|id| Some((id, self.caches.get(&id)?, self.motor_color(id))))
            .collect();
        let overlay = motors.len() > 1;
        let selected = self.cache();

        // One line per plotted motor: the signal's own colour for a single motor, the
        // motor colours (with legend) when several motors are overlaid.
        let signal_lines = |name: &str,
                            color: Color32,
                            series: fn(&SeriesCache) -> &Series,
                            extent: &mut Extent|
         -> Vec<Line<'_>> {
            motors
                .iter()
                .map(|(id, cache, motor_color)| {
                    let slice = series(cache).window(data_x.0, data_x.1);
                    extent.add(y_range(slice));
                    if overlay {
                        Line::new(format!("M{id}"), points(slice, buckets)).color(*motor_color)
                    } else {
                        Line::new(name, points(slice, buckets)).color(color)
                    }
                    .width(1.5)
                })
                .collect()
        };

        let mut specs: Vec<PlotSpec<'_>> = Vec::new();
        if self.visible.position {
            let mut extent = Extent::default();
            let mut lines = signal_lines(
                "Position",
                POSITION_COLOR,
                SeriesCache::position,
                &mut extent,
            );
            if self.visible.target {
                for (i, t) in selected.targets().iter().enumerate() {
                    if t.to < data_x.0 || t.from > data_x.1 {
                        continue;
                    }
                    let y = unit.from_encoder(t.counts, selected.microstep());
                    extent.add(Some((y, y)));
                    let name = if overlay {
                        format!("Target M{}", self.selected)
                    } else {
                        "Target".to_owned()
                    };
                    lines.push(
                        Line::new(name, vec![[t.from, y], [t.to.max(t.from), y]])
                            .id(("charts_target", i))
                            .color(TARGET_COLOR)
                            .style(LineStyle::dashed_dense())
                            .width(1.5),
                    );
                }
            }
            specs.push(PlotSpec {
                id: "charts_position",
                y_label: format!("position [{}]", unit.label()),
                lines,
                extent,
                legend: overlay || (self.visible.target && !selected.targets().is_empty()),
            });
        }
        if self.visible.speed {
            let mut extent = Extent::default();
            let lines = signal_lines("Speed", SPEED_COLOR, SeriesCache::speed, &mut extent);
            specs.push(PlotSpec {
                id: "charts_speed",
                y_label: "speed [rpm]".to_owned(),
                lines,
                extent,
                legend: overlay,
            });
        }
        if self.visible.angle_error {
            let mut extent = Extent::default();
            let lines = signal_lines(
                "Angle error",
                ERROR_COLOR,
                SeriesCache::angle_error,
                &mut extent,
            );
            specs.push(PlotSpec {
                id: "charts_angle_error",
                y_label: "angle error [deg]".to_owned(),
                lines,
                extent,
                legend: overlay,
            });
        }
        let last = specs.len() - 1;
        let mut hover_x = None;
        let mut view_x = None;
        for (i, spec) in specs.into_iter().enumerate() {
            let bounds = apply_bounds.then(|| {
                let (y0, y1) = spec.extent.padded();
                PlotBounds::from_min_max([default_x.0, y0], [default_x.1, y1])
            });
            let mut plot = Plot::new(spec.id)
                .height(height)
                .link_axis(group, [true, false])
                .link_cursor(group, [true, false])
                .y_axis_label(spec.y_label)
                .y_axis_min_width(64.0)
                .show_x(true)
                .show_y(true)
                .allow_drag(!live)
                .allow_zoom(!live)
                .allow_scroll(!live)
                .allow_boxed_zoom(!live)
                .allow_double_click_reset(false)
                .label_formatter(|pos| {
                    let p = match pos {
                        egui_plot::HoverPosition::NearDataPoint { position, .. }
                        | egui_plot::HoverPosition::Elsewhere { position } => position,
                    };
                    Some(format!("t = {:.3} s\n{:.3}", p.x, p.y))
                });
            if i == last {
                plot = plot.x_axis_label("time [s]");
            }
            if spec.legend {
                plot = plot.legend(Legend::default());
            }
            let lines = spec.lines;
            let response = plot.show(ui, |plot_ui| {
                if let Some(b) = bounds {
                    plot_ui.set_plot_bounds(b);
                }
                for line in lines {
                    plot_ui.line(line);
                }
                plot_ui
                    .response()
                    .hovered()
                    .then(|| plot_ui.pointer_coordinate().map(|p| p.x))
                    .flatten()
            });
            hover_x = hover_x.or(response.inner);
            let b = response.transform.bounds();
            view_x = Some((b.min()[0], b.max()[0]));
        }
        self.hover_x = hover_x;
        self.view_x = view_x;
    }
}

/// Number formatting for position readouts.
fn format_value(v: f64, unit: PositionUnit) -> String {
    match unit {
        PositionUnit::Pulses | PositionUnit::Counts => format!("{v:.0}"),
        PositionUnit::Degrees => format!("{v:.2}"),
        PositionUnit::Revolutions => format!("{v:.4}"),
    }
}

/// Borrows the points, or decimates them when there are too many to draw smoothly.
fn points(slice: &[PlotPoint], buckets: usize) -> PlotPoints<'_> {
    if slice.len() > MAX_DRAW_POINTS {
        PlotPoints::Owned(decimate(slice, buckets))
    } else {
        PlotPoints::Borrowed(slice)
    }
}

/// One of the stacked plots.
struct PlotSpec<'a> {
    id: &'static str,
    y_label: String,
    lines: Vec<Line<'a>>,
    extent: Extent,
    legend: bool,
}

/// Y range of the data of one plot.
#[derive(Debug, Default, Clone, Copy)]
struct Extent(Option<(f64, f64)>);

impl Extent {
    fn add(&mut self, range: Option<(f64, f64)>) {
        self.0 = match (self.0, range) {
            (Some((a, b)), Some((c, d))) => Some((a.min(c), b.max(d))),
            (a, b) => a.or(b),
        };
    }

    /// The range with 5 % margin; at least 1 unit high.
    fn padded(self) -> (f64, f64) {
        let (lo, hi) = self.0.unwrap_or((-1.0, 1.0));
        let span = (hi - lo).max(1.0);
        let mid = (lo + hi) / 2.0;
        let half = span * 0.55;
        (mid - half, mid + half)
    }
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use egui_kittest::Harness;
    use egui_kittest::kittest::Queryable;

    use super::*;
    use crate::telemetry::Signal;
    use crate::worker::WorkerHandle;

    #[test]
    fn window_ranges() {
        assert_eq!(TimeWindow::S10.range(None, None), (0.0, 10.0));
        assert_eq!(TimeWindow::S10.range(Some(0.0), Some(25.0)), (15.0, 25.0));
        assert_eq!(TimeWindow::M5.range(Some(0.0), Some(25.0)), (-275.0, 25.0));
        assert_eq!(TimeWindow::All.range(Some(3.0), Some(25.0)), (3.0, 25.0));
        assert_eq!(TimeWindow::All.range(Some(3.0), Some(3.0)), (2.0, 3.0));
    }

    #[test]
    fn extent_padding() {
        let mut e = Extent::default();
        assert_eq!(e.padded(), (-1.1, 1.1));
        e.add(Some((0.0, 10.0)));
        e.add(Some((5.0, 20.0)));
        assert_eq!(e.0, Some((0.0, 20.0)));
        let (lo, hi) = e.padded();
        assert!(lo < 0.0 && hi > 20.0);
        let flat = Extent(Some((5.0, 5.0))).padded();
        assert!(flat.0 < 5.0 && flat.1 > 5.0);
    }

    struct State {
        tab: ChartsTab,
        worker: WorkerHandle,
        telemetry: MotorTelemetry,
        motion: crate::motion::MotionSettings,
    }

    #[test]
    fn renders_live_and_paused_with_60s_at_100hz() {
        let t0 = Instant::now();
        let mut telemetry = MotorTelemetry::new(1);
        for i in 0..6_000u32 {
            let at = t0 + Duration::from_millis(u64::from(i) * 10);
            telemetry
                .history
                .push(at, Signal::Position(i64::from(i) * 50));
            telemetry.history.push(at, Signal::SpeedRpm(300));
            telemetry
                .history
                .push(at, Signal::AngleError((i % 100) as i32));
        }
        let mut tab = ChartsTab::default();
        tab.update(&telemetry, Some(400_000));
        assert_eq!(tab.cache().position().len(), 6_000);
        tab.window = TimeWindow::S60;
        let worker = WorkerHandle::spawn_with(
            Box::new(|_| Err(can_transport::TransportError::Disconnected)),
            Box::new(|| {}),
        );
        let mut h = Harness::builder()
            .with_size(egui::vec2(1100.0, 700.0))
            .build_ui_state(
                |ui, state: &mut State| {
                    let mut ctx = TabContext {
                        connected: true,
                        motor_id: 1,
                        worker: &mut state.worker,
                        telemetry: &state.telemetry,
                        fleet: &[],
                        motion: &mut state.motion,
                        emergency_stop_requested: false,
                    };
                    state.tab.ui(ui, &mut ctx);
                },
                State {
                    tab,
                    worker,
                    telemetry,
                    motion: crate::motion::MotionSettings::default(),
                },
            );
        h.run();
        assert!(h.query_by_label_contains("Latest: t = 59.990 s").is_some());
        assert!(h.query_by_label_contains("speed 300 rpm").is_some());
        assert!(h.query_by_label("Start recording...").is_some());
        let view = h.state().tab.view_x.expect("plots shown");
        assert!(
            (view.1 - 59.99).abs() < 0.01 && (view.0 + 0.01).abs() < 0.01,
            "{view:?}"
        );

        h.get_by_label("Pause").click();
        h.run();
        assert!(h.state().tab.paused_at.is_some());
        assert!(h.query_by_label_contains("PAUSED").is_some());
        assert!(h.query_by_label("Resume").is_some());
    }
}
