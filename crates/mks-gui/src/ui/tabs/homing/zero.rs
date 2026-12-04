//! "Set current position as zero" (`92H`, manual 7.3.5), shared by the Position and
//! Homing tabs.
//!
//! The command is only sent after a confirmation dialog. The answer is a generic status
//! byte (1 = success, 0 = fail).

use std::time::Duration;

use eframe::egui;
use mks_protocol::{AckStatus, Command, Response};

use crate::motion::CommandSink;
use crate::ui::{DANGER, OK};
use crate::worker::{RequestId, WorkerEvent};

/// How long to wait for the answer to `92H`.
pub const ZERO_TIMEOUT: Duration = Duration::from_millis(1000);

/// State of the set-zero button, its confirmation dialog and the last result.
#[derive(Debug, Default)]
pub struct SetZeroControl {
    /// The confirmation dialog is open.
    confirm: bool,
    request: Option<RequestId>,
    result: Option<Result<(), String>>,
}

impl SetZeroControl {
    /// Opens the confirmation dialog.
    pub fn ask(&mut self) {
        self.confirm = true;
    }

    /// `true` while the confirmation dialog is open.
    pub fn is_asking(&self) -> bool {
        self.confirm
    }

    /// `true` while the `92H` answer is outstanding.
    pub fn is_pending(&self) -> bool {
        self.request.is_some()
    }

    /// Result of the last `92H` (`None` before the first answer).
    pub fn result(&self) -> Option<&Result<(), String>> {
        self.result.as_ref()
    }

    /// Sends `92H` to `motor_id` (what the dialog's "Set zero" button does).
    pub fn send(&mut self, sink: &mut impl CommandSink, motor_id: u16) {
        self.confirm = false;
        self.result = None;
        self.request = Some(sink.request(motor_id, Command::SetZero, ZERO_TIMEOUT));
    }

    /// Handles the answer.
    pub fn on_event(&mut self, event: &WorkerEvent) {
        match event {
            WorkerEvent::Response { request_id, result } if Some(*request_id) == self.request => {
                self.request = None;
                self.result = Some(match result {
                    Ok(frame) => match Response::decode(frame) {
                        Ok(Response::Ack {
                            status: AckStatus::Success,
                            ..
                        }) => Ok(()),
                        Ok(Response::Ack {
                            status: AckStatus::Failed,
                            ..
                        }) => Err("motor refused (status 0, e.g. while moving)".into()),
                        Ok(r) => Err(format!("motor answered: {r}")),
                        Err(e) => Err(format!("cannot decode answer: {e}")),
                    },
                    Err(e) => Err(e.to_string()),
                });
            }
            WorkerEvent::Disconnected { .. } => self.request = None,
            _ => {}
        }
    }

    /// The button (opens the dialog) followed by a spinner / the last result.
    pub fn button(&mut self, ui: &mut egui::Ui, enabled: bool) {
        ui.horizontal(|ui| {
            if ui
                .add_enabled(
                    enabled,
                    egui::Button::new("Set current position as zero..."),
                )
                .on_hover_text("Sends 92H (manual 7.3.5); asks for confirmation first")
                .clicked()
            {
                self.ask();
            }
            if self.is_pending() {
                ui.spinner();
            }
            match &self.result {
                Some(Ok(())) => {
                    ui.colored_label(OK, "zero point set");
                }
                Some(Err(e)) => {
                    ui.colored_label(DANGER, format!("set zero failed: {e}"));
                }
                None => {}
            }
        });
    }

    /// Shows the confirmation dialog while it is open; sends `92H` on confirmation if
    /// `connected`. `salt` keeps the dialogs of different tabs apart.
    pub fn dialog(
        &mut self,
        ui: &mut egui::Ui,
        salt: &str,
        connected: bool,
        sink: &mut impl CommandSink,
        motor_id: u16,
    ) {
        if !self.confirm {
            return;
        }
        let modal =
            egui::Modal::new(egui::Id::unique(("confirm_zero", salt))).show(ui.ctx(), |ui| {
                ui.set_max_width(340.0);
                ui.heading("Set zero point?");
                ui.label(format!(
                    "The current position of motor {motor_id} becomes 0. Absolute targets and \
                 the displayed position refer to the new zero."
                ));
                ui.add_space(8.0);
                let mut decision = None;
                ui.horizontal(|ui| {
                    if ui.button("Set zero").clicked() {
                        decision = Some(true);
                    }
                    if ui.button("Cancel").clicked() {
                        decision = Some(false);
                    }
                });
                decision
            });
        match modal.inner.or(modal.should_close().then_some(false)) {
            Some(true) if connected => self.send(sink, motor_id),
            Some(_) => self.confirm = false,
            None => {}
        }
    }
}

#[cfg(test)]
mod tests {
    use can_transport::Frame;

    use super::*;
    use crate::motion::tests::FakeSink;
    use crate::worker::RequestError;

    fn answer(request_id: RequestId, data: &[u8]) -> WorkerEvent {
        WorkerEvent::Response {
            request_id,
            result: Ok(Frame::with_crc(1, data).expect("valid")),
        }
    }

    #[test]
    fn sends_set_zero_and_reports_the_answer() {
        let mut sink = FakeSink::default();
        let mut z = SetZeroControl::default();
        z.ask();
        assert!(z.is_asking());
        assert!(sink.requests.is_empty(), "nothing sent before confirmation");
        z.send(&mut sink, 1);
        assert!(!z.is_asking());
        assert_eq!(sink.requested(), vec![Command::SetZero]);
        assert!(z.is_pending());
        let id = sink.requests[0].0;
        z.on_event(&answer(id + 1, &[0x92, 0x01]));
        assert!(z.is_pending(), "other answers are ignored");
        z.on_event(&answer(id, &[0x92, 0x01]));
        assert_eq!(z.result(), Some(&Ok(())));

        z.send(&mut sink, 1);
        let id = sink.requests[1].0;
        z.on_event(&answer(id, &[0x92, 0x00]));
        assert!(z.result().is_some_and(|r| r.is_err()));

        z.send(&mut sink, 1);
        let id = sink.requests[2].0;
        z.on_event(&WorkerEvent::Response {
            request_id: id,
            result: Err(RequestError::Timeout),
        });
        assert!(z.result().is_some_and(|r| r.is_err()));
        assert!(!z.is_pending());
    }
}
