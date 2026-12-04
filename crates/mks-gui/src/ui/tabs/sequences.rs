//! Sequences tab – demo sequences and sequence player (#16).
//!
//! The left column holds the YAML text (built-in example, loaded from a file or edited
//! in place) with its validation result; the right column the player (run / pause /
//! stop, step list with the current step highlighted, loop iteration, elapsed time) and
//! the log of executed steps. The format, validation and player live in
//! [`crate::sequence`].
//!
//! The player is ticked every frame by [`super::Tabs::show`], also while another tab is
//! shown. The global STOP / `Esc`, the communication-timeout stop and a disconnect
//! abort it through [`SequencesTab::abort`] before the emergency stop is sent.
//!
//! Debug builds: `MKS_GUI_SEQUENCE=<built-in file name>` loads that example and runs it
//! once the connection is up (screenshots; combine with `MKS_GUI_AUTOCONNECT=sim` and
//! `MKS_GUI_TAB=sequences`).

use std::path::PathBuf;
use std::time::{Duration, Instant};

use eframe::egui::{self, Color32, RichText};
use mks_protocol::Microstep;

use super::TabContext;
use crate::motion::SpeedLimit;
use crate::sequence::compile::{Issue, Op, Program};
use crate::sequence::{self, BUILTIN, CompileContext, Player, PlayerState};
use crate::ui::{DANGER, OK, PENDING};
use crate::worker::WorkerEvent;

/// Environment variable for loading and running a built-in sequence at startup (debug
/// builds, see the module docs).
pub const SEQUENCE_ENV: &str = "MKS_GUI_SEQUENCE";

/// Largest sequence file that is loaded.
const MAX_FILE_BYTES: u64 = 1024 * 1024;

/// Where the text came from.
#[derive(Debug, Clone, PartialEq)]
enum Origin {
    Builtin(&'static str),
    File(PathBuf),
}

/// Inputs the validation result depends on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct CompileKey {
    generation: u64,
    motor: u16,
    microstep: Microstep,
    limit: SpeedLimit,
}

/// State of the Sequences tab.
#[derive(Debug)]
pub struct SequencesTab {
    source: String,
    origin: Origin,
    modified: bool,
    /// Incremented on every change of `source`.
    generation: u64,
    compiled: Option<(CompileKey, Result<Program, Vec<Issue>>)>,
    player: Option<Player>,
    /// Result of the last load / save.
    file_status: Option<(String, bool)>,
    /// Run once connected ([`SEQUENCE_ENV`]).
    autorun: bool,
}

impl Default for SequencesTab {
    fn default() -> Self {
        let first = &BUILTIN[0];
        let mut tab = Self {
            source: first.source.to_owned(),
            origin: Origin::Builtin(first.title),
            modified: false,
            generation: 0,
            compiled: None,
            player: None,
            file_status: None,
            autorun: false,
        };
        if cfg!(debug_assertions)
            && let Ok(name) = std::env::var(SEQUENCE_ENV)
        {
            match sequence::builtin(&name) {
                Some(b) => {
                    tab.load_builtin(b);
                    tab.autorun = true;
                }
                None => tracing::warn!("{SEQUENCE_ENV}: unknown built-in sequence '{name}'"),
            }
        }
        tab
    }
}

fn format_elapsed(d: Duration) -> String {
    let tenths = d.as_millis() / 100;
    format!(
        "{:02}:{:02}.{}",
        tenths / 600,
        (tenths % 600) / 10,
        tenths % 10
    )
}

impl SequencesTab {
    /// Processes a worker event (also while the tab is hidden).
    pub fn on_event(&mut self, event: &WorkerEvent) {
        if let Some(p) = self.player.as_mut() {
            p.on_event(event, Instant::now());
        }
    }

    /// Aborts a running sequence without sending anything (global STOP, communication
    /// loss, disconnect: the caller sends the emergency stop).
    pub fn abort(&mut self, reason: &str) {
        if let Some(p) = self.player.as_mut() {
            p.abort(reason, Instant::now());
        }
    }

    /// Motors addressed by the running sequence.
    pub fn active_motors(&self) -> Vec<u16> {
        match &self.player {
            Some(p) if p.is_active() => p.program().motors.clone(),
            _ => Vec::new(),
        }
    }

    /// Motors left in sync mode by a running synchronized `parallel` step (#17).
    pub fn sync_armed_motors(&self) -> Vec<u16> {
        match &self.player {
            Some(p) if p.is_active() => p.sync_armed_motors(),
            _ => Vec::new(),
        }
    }

    /// `true` while a sequence runs or is paused.
    pub fn is_running(&self) -> bool {
        self.player.as_ref().is_some_and(Player::is_active)
    }

    /// Advances the player; called every frame, whichever tab is shown.
    pub fn tick(&mut self, egui_ctx: &egui::Context, ctx: &mut TabContext<'_>) {
        if self.autorun && ctx.connected {
            self.autorun = false;
            self.run(ctx);
        }
        let Some(p) = self.player.as_mut() else {
            return;
        };
        if !p.is_active() {
            return;
        }
        let now = Instant::now();
        if ctx.connected {
            p.tick(ctx.worker, now);
        } else {
            p.abort("not connected", now);
        }
        if p.is_active() {
            egui_ctx.request_repaint_after(Duration::from_millis(50));
        }
    }

    fn set_source(&mut self, source: String, origin: Origin) {
        self.source = source;
        self.origin = origin;
        self.modified = false;
        self.generation += 1;
    }

    fn load_builtin(&mut self, b: &sequence::Builtin) {
        self.set_source(b.source.to_owned(), Origin::Builtin(b.title));
        self.file_status = None;
    }

    fn open_file(&mut self) {
        let Some(path) = rfd::FileDialog::new()
            .set_title("Open sequence")
            .add_filter("YAML sequence", &["yaml", "yml"])
            .pick_file()
        else {
            return;
        };
        let result = std::fs::metadata(&path).and_then(|m| {
            if m.len() > MAX_FILE_BYTES {
                Err(std::io::Error::other(format!(
                    "file is larger than {} KiB",
                    MAX_FILE_BYTES / 1024
                )))
            } else {
                std::fs::read_to_string(&path)
            }
        });
        match result {
            Ok(text) => {
                self.file_status = Some((format!("Loaded {}", path.display()), false));
                self.set_source(text, Origin::File(path));
            }
            Err(e) => {
                self.file_status = Some((format!("Cannot open {}: {e}", path.display()), true));
            }
        }
    }

    fn save_as(&mut self) {
        let name = match &self.origin {
            Origin::File(p) => p
                .file_name()
                .map(|n| n.to_string_lossy().into_owned())
                .unwrap_or_else(|| "sequence.yaml".into()),
            Origin::Builtin(title) => BUILTIN
                .iter()
                .find(|b| b.title == *title)
                .map_or("sequence.yaml", |b| b.file)
                .to_owned(),
        };
        let Some(path) = rfd::FileDialog::new()
            .set_title("Save sequence as")
            .add_filter("YAML sequence", &["yaml", "yml"])
            .set_file_name(name)
            .save_file()
        else {
            return;
        };
        match std::fs::write(&path, &self.source) {
            Ok(()) => {
                self.file_status = Some((format!("Saved {}", path.display()), false));
                self.origin = Origin::File(path);
                self.modified = false;
            }
            Err(e) => {
                self.file_status = Some((format!("Cannot save {}: {e}", path.display()), true));
            }
        }
    }

    fn compile_context(ctx: &TabContext<'_>) -> CompileContext {
        CompileContext {
            default_motor: ctx.motor_id,
            microstep: ctx.telemetry.microstep,
            limit: ctx.motion.limit(),
        }
    }

    /// The validation result for the current text and context (cached).
    fn compiled(&mut self, ctx: &TabContext<'_>) -> &Result<Program, Vec<Issue>> {
        let cc = Self::compile_context(ctx);
        let key = CompileKey {
            generation: self.generation,
            motor: cc.default_motor,
            microstep: cc.microstep,
            limit: cc.limit,
        };
        if self.compiled.as_ref().is_none_or(|(k, _)| *k != key) {
            self.compiled = Some((key, sequence::compile(&self.source, &cc)));
        }
        &self.compiled.as_ref().expect("just compiled").1
    }

    fn run(&mut self, ctx: &mut TabContext<'_>) {
        if !ctx.connected || self.is_running() {
            return;
        }
        let Ok(program) = self.compiled(ctx).clone() else {
            return;
        };
        let now = Instant::now();
        let mut player = Player::new(program);
        player.start(now);
        player.tick(ctx.worker, now);
        self.player = Some(player);
    }

    /// Shows the tab.
    pub fn ui(&mut self, ui: &mut egui::Ui, ctx: &mut TabContext<'_>) {
        ui.heading("Sequences");
        if !ctx.connected {
            ui.colored_label(DANGER, "Not connected - sequences cannot be run.");
        }
        self.source_bar(ui);
        ui.separator();
        ui.columns(2, |cols| {
            let [left, right] = cols else {
                return;
            };
            self.editor(left, ctx);
            self.player_section(right, ctx);
        });
    }

    fn source_bar(&mut self, ui: &mut egui::Ui) {
        let running = self.is_running();
        ui.horizontal_wrapped(|ui| {
            ui.add_enabled_ui(!running, |ui| {
                ui.label("Built-in:");
                let current = match &self.origin {
                    Origin::Builtin(t) => *t,
                    Origin::File(_) => "(file)",
                };
                let mut chosen = None;
                egui::ComboBox::from_id_salt("sequence_builtin")
                    .selected_text(current)
                    .width(170.0)
                    .show_ui(ui, |ui| {
                        for b in BUILTIN {
                            if ui
                                .selectable_label(
                                    self.origin == Origin::Builtin(b.title) && !self.modified,
                                    b.title,
                                )
                                .clicked()
                            {
                                chosen = Some(b);
                            }
                        }
                    });
                if let Some(b) = chosen {
                    self.load_builtin(b);
                }
                if ui.button("Open file...").clicked() {
                    self.open_file();
                }
                if ui.button("Save as...").clicked() {
                    self.save_as();
                }
            });
            let mut origin = match &self.origin {
                Origin::Builtin(t) => format!("built-in: {t}"),
                Origin::File(p) => p.display().to_string(),
            };
            if self.modified {
                origin.push_str(" (modified)");
            }
            ui.label(RichText::new(origin).weak());
        });
        if let Some((text, is_error)) = &self.file_status {
            let color = if *is_error { DANGER } else { OK };
            ui.colored_label(color, text);
        }
    }

    fn editor(&mut self, ui: &mut egui::Ui, ctx: &TabContext<'_>) {
        ui.strong("Sequence (YAML)");
        let running = self.is_running();
        match self.compiled(ctx) {
            Ok(p) => {
                let motors: Vec<String> = p.motors.iter().map(u16::to_string).collect();
                ui.colored_label(
                    OK,
                    format!(
                        "Valid: \"{}\", {} steps, motor {}",
                        p.name,
                        p.action_count(),
                        motors.join(", ")
                    ),
                );
            }
            Err(issues) => {
                ui.colored_label(
                    DANGER,
                    format!(
                        "{} problem{}:",
                        issues.len(),
                        if issues.len() == 1 { "" } else { "s" }
                    ),
                );
                for issue in issues.iter().take(8) {
                    ui.colored_label(DANGER, issue.to_string());
                }
                if issues.len() > 8 {
                    ui.colored_label(DANGER, format!("... and {} more", issues.len() - 8));
                }
            }
        }
        if running {
            ui.label(RichText::new("Read-only while the sequence runs.").weak());
        }
        ui.add_space(4.0);
        egui::ScrollArea::both()
            .id_salt("sequence_source")
            .auto_shrink([false, false])
            .show(ui, |ui| {
                let edit = egui::TextEdit::multiline(&mut self.source)
                    .code_editor()
                    .interactive(!running)
                    .desired_width(f32::INFINITY)
                    .desired_rows(30);
                if ui.add(edit).changed() {
                    self.modified = true;
                    self.generation += 1;
                }
            });
    }

    fn player_section(&mut self, ui: &mut egui::Ui, ctx: &mut TabContext<'_>) {
        let now = Instant::now();
        let valid = self.compiled(ctx).is_ok();
        let running = self.is_running();
        let paused = self
            .player
            .as_ref()
            .is_some_and(|p| *p.state() == PlayerState::Paused);
        let pause_pending = self.player.as_ref().is_some_and(Player::pause_pending);

        ui.strong("Player");
        ui.horizontal(|ui| {
            let run = ui
                .add_enabled(
                    ctx.connected && valid && !running,
                    egui::Button::new(RichText::new("Run").strong()),
                )
                .on_hover_text("Run the sequence from the first step")
                .on_disabled_hover_text(if !ctx.connected {
                    "Not connected"
                } else if !valid {
                    "The sequence has errors"
                } else {
                    "Already running"
                });
            if run.clicked() {
                self.run(ctx);
            }
            if paused {
                if ui.button("Resume").clicked()
                    && let Some(p) = self.player.as_mut()
                {
                    p.resume(now);
                }
            } else if ui
                .add_enabled(running && !pause_pending, egui::Button::new("Pause"))
                .on_hover_text(
                    "Pause after the current step; motion already started runs to its end",
                )
                .clicked()
                && let Some(p) = self.player.as_mut()
            {
                p.pause(now);
            }
            let stop = ui
                .add_enabled(
                    running,
                    egui::Button::new(RichText::new("Stop").color(Color32::WHITE)).fill(DANGER),
                )
                .on_hover_text(
                    "End the sequence and stop the running motion (decelerating). \
                     The global STOP / Esc stops immediately.",
                );
            if stop.clicked()
                && let Some(p) = self.player.as_mut()
            {
                p.stop(ctx.worker, now);
            }
        });

        if let Some(p) = &self.player {
            Self::status(ui, p, now, pause_pending);
        } else {
            ui.label(RichText::new("Not started.").weak());
        }
        ui.add_space(4.0);

        // Step list: of the running program, else of the current text.
        let (steps, current) = match (&self.player, &self.compiled) {
            (Some(p), _) if p.is_active() => (Some(p.program().steps.clone()), p.current_step()),
            (_, Some((_, Ok(prog)))) => (Some(prog.steps.clone()), None),
            _ => (None, None),
        };
        let avail = ui.available_height();
        ui.strong("Steps");
        egui::ScrollArea::vertical()
            .id_salt("sequence_steps")
            .auto_shrink([false, false])
            .max_height((avail * 0.5).max(120.0))
            .show(ui, |ui| match &steps {
                Some(steps) => {
                    for (i, step) in steps.iter().enumerate() {
                        let is_current = current == Some(i);
                        let indent = "    ".repeat(step.depth);
                        let line = step.line.map_or(String::new(), |l| format!("{l:>3}  "));
                        let marker = if is_current { "> " } else { "  " };
                        let mut text =
                            RichText::new(format!("{marker}{line}{indent}{}", step.label))
                                .monospace();
                        if matches!(step.op, Op::LoopEnd { .. }) {
                            text = text.weak();
                        }
                        if is_current {
                            text = text.strong().background_color(PENDING.gamma_multiply(0.35));
                        }
                        let r = ui.label(text);
                        if is_current {
                            r.scroll_to_me(None);
                        }
                    }
                }
                None => {
                    ui.label(RichText::new("Fix the errors to see the steps.").weak());
                }
            });

        ui.add_space(4.0);
        ui.strong("Log");
        egui::ScrollArea::vertical()
            .id_salt("sequence_log")
            .auto_shrink([false, false])
            .stick_to_bottom(true)
            .show(ui, |ui| {
                let Some(p) = &self.player else {
                    ui.label(RichText::new("No sequence run yet.").weak());
                    return;
                };
                for e in p.log() {
                    let time = format_elapsed(e.at);
                    match &e.result {
                        Ok(r) if r.is_empty() => {
                            ui.label(RichText::new(format!("{time}  {}", e.label)).monospace());
                        }
                        Ok(r) => {
                            ui.label(
                                RichText::new(format!("{time}  {}: {r}", e.label)).monospace(),
                            );
                        }
                        Err(r) => {
                            ui.label(
                                RichText::new(format!("{time}  {}: {r}", e.label))
                                    .monospace()
                                    .color(DANGER),
                            );
                        }
                    }
                }
            });
    }

    fn status(ui: &mut egui::Ui, p: &Player, now: Instant, pause_pending: bool) {
        let state = p.state();
        let color = match state {
            PlayerState::Running => OK,
            PlayerState::Paused => PENDING,
            PlayerState::Finished | PlayerState::Idle => ui.visuals().text_color(),
            PlayerState::Stopped(_) => PENDING,
            PlayerState::Failed(_) | PlayerState::Aborted(_) => DANGER,
        };
        let mut parts = vec![format!("\"{}\"", p.program().name)];
        if let Some(i) = p.current_step() {
            // Number of the action among all actions.
            let n = p.program().steps[..=i]
                .iter()
                .filter(|s| matches!(s.op, Op::Action(_)))
                .count();
            parts.push(format!("step {n}/{}", p.program().action_count()));
        }
        for l in p.loops() {
            parts.push(format!("loop {}/{}", l.iteration, l.count));
        }
        parts.push(format_elapsed(p.elapsed(now)));
        ui.horizontal_wrapped(|ui| {
            let label = if pause_pending {
                "pausing after this step".to_owned()
            } else {
                state.label().to_owned()
            };
            ui.label(RichText::new(label.to_uppercase()).strong().color(color));
            ui.label(parts.join("  |  "));
        });
        match state {
            PlayerState::Failed(m) | PlayerState::Aborted(m) => {
                ui.colored_label(DANGER, m);
            }
            PlayerState::Stopped(m) => {
                ui.colored_label(PENDING, m);
            }
            _ => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn elapsed_format() {
        assert_eq!(format_elapsed(Duration::from_millis(4200)), "00:04.2");
        assert_eq!(format_elapsed(Duration::from_millis(83_150)), "01:23.1");
        assert_eq!(format_elapsed(Duration::from_millis(59_990)), "00:59.9");
    }

    #[test]
    fn default_loads_the_first_builtin() {
        let tab = SequencesTab::default();
        assert!(!tab.is_running());
        assert!(tab.active_motors().is_empty());
        assert!(tab.source.contains("name:"));
    }
}
