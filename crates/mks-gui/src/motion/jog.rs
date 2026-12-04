//! Press-and-hold jog: the motor runs in speed mode only while a jog button is held.
//!
//! [`Jog`] is a small level-triggered state machine. Each frame the UI describes the
//! current situation in a [`JogInput`]; [`Jog::update`] returns the command to send, if
//! any (start speed mode / decelerating stop).
//!
//! # Stop rules
//!
//! The motor runs only while **all** of these hold:
//!
//! * a jog button is pressed (the press started on it) and the pointer is still over it,
//! * jogging is allowed: connected, the window has keyboard focus, the Control tab is
//!   shown (and not disabled),
//! * the selected motor is the one the jog was started on.
//!
//! As soon as one of them fails, a stop is sent (to the motor the jog runs on). After a
//! stop that was *not* caused by releasing the button, the jog is **latched**: it does not
//! restart until the button is released and pressed again (no surprise restart when the
//! pointer comes back or focus returns). [`Jog::abort`] forgets a running jog without
//! sending anything – for an emergency stop that was already sent and for a lost
//! connection – and latches as well.

use mks_protocol::{Command, Direction};

use super::{MotionSettings, speed_mode, stop_speed_mode};

/// What the UI observed this frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct JogInput {
    /// Selected motor.
    pub motor_id: u16,
    /// Direction of the jog button that is held down, if any.
    pub pressed: Option<Direction>,
    /// The pointer is over the held button.
    pub pointer_inside: bool,
    /// Connected, window focused, tab visible.
    pub allowed: bool,
}

/// Command requested by [`Jog::update`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum JogAction {
    /// Start speed mode on `motor_id` in direction `dir` (with the jog speed/acc).
    Start {
        /// Target motor.
        motor_id: u16,
        /// Direction.
        dir: Direction,
    },
    /// Stop speed mode on `motor_id` (decelerating with the jog acc).
    Stop {
        /// Target motor.
        motor_id: u16,
    },
}

impl JogAction {
    /// The target motor and command for this action: speed mode with the jog speed
    /// (soft-limited) and acc, or a stop decelerating with the jog acc.
    pub fn command(self, settings: &MotionSettings) -> (u16, Command) {
        match self {
            JogAction::Start { motor_id, dir } => (
                motor_id,
                speed_mode(
                    dir,
                    settings.jog_speed_rpm,
                    settings.jog_acc,
                    settings.limit(),
                ),
            ),
            JogAction::Stop { motor_id } => (motor_id, stop_speed_mode(settings.jog_acc)),
        }
    }
}

/// Jog state machine (see the module docs).
#[derive(Debug, Default, Clone, PartialEq, Eq)]
pub struct Jog {
    running: Option<(u16, Direction)>,
    latched: bool,
}

impl Jog {
    /// Processes one frame's input; returns the command to send.
    pub fn update(&mut self, input: &JogInput) -> Option<JogAction> {
        if input.pressed.is_none() {
            self.latched = false;
        }
        let want = match input.pressed {
            Some(dir) if input.pointer_inside && input.allowed && !self.latched => {
                Some((input.motor_id, dir))
            }
            _ => None,
        };
        if input.pressed.is_some() && want.is_none() {
            // Held but not allowed to run: require a new press.
            self.latched = true;
        }
        match (self.running, want) {
            (Some(running), Some(want)) if running == want => None,
            (Some((motor_id, _)), _) => {
                self.running = None;
                if input.pressed.is_some() {
                    self.latched = true;
                }
                Some(JogAction::Stop { motor_id })
            }
            (None, Some((motor_id, dir))) => {
                self.running = Some((motor_id, dir));
                Some(JogAction::Start { motor_id, dir })
            }
            (None, None) => None,
        }
    }

    /// Forgets a running jog without a command (stop already sent or impossible) and
    /// latches until the button is released.
    pub fn abort(&mut self) {
        self.running = None;
        self.latched = true;
    }

    /// The motor and direction of the running jog.
    pub fn running(&self) -> Option<(u16, Direction)> {
        self.running
    }

    /// `true` while waiting for the button to be released before a new jog may start.
    pub fn is_latched(&self) -> bool {
        self.latched
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const CW: Direction = Direction::Cw;
    const CCW: Direction = Direction::Ccw;

    fn input(pressed: Option<Direction>) -> JogInput {
        JogInput {
            motor_id: 1,
            pressed,
            pointer_inside: true,
            allowed: true,
        }
    }

    fn start(dir: Direction) -> Option<JogAction> {
        Some(JogAction::Start { motor_id: 1, dir })
    }

    const STOP: Option<JogAction> = Some(JogAction::Stop { motor_id: 1 });

    #[test]
    fn press_starts_release_stops() {
        let mut jog = Jog::default();
        assert_eq!(jog.update(&input(None)), None);
        assert_eq!(jog.update(&input(Some(CW))), start(CW));
        assert_eq!(jog.update(&input(Some(CW))), None, "no repeated start");
        assert_eq!(jog.running(), Some((1, CW)));
        assert_eq!(jog.update(&input(None)), STOP);
        assert_eq!(jog.update(&input(None)), None);
        assert!(!jog.is_latched());
        assert_eq!(jog.update(&input(Some(CCW))), start(CCW));
    }

    #[test]
    fn focus_loss_stops_and_latches_until_release() {
        let mut jog = Jog::default();
        jog.update(&input(Some(CW)));
        let unfocused = JogInput {
            allowed: false,
            ..input(Some(CW))
        };
        assert_eq!(jog.update(&unfocused), STOP);
        assert!(jog.is_latched());
        // Focus returns while still held: no restart.
        assert_eq!(jog.update(&input(Some(CW))), None);
        assert_eq!(jog.update(&input(None)), None);
        assert_eq!(jog.update(&input(Some(CW))), start(CW));
    }

    #[test]
    fn pointer_leaving_stops_without_restart_on_return() {
        let mut jog = Jog::default();
        jog.update(&input(Some(CCW)));
        let outside = JogInput {
            pointer_inside: false,
            ..input(Some(CCW))
        };
        assert_eq!(jog.update(&outside), STOP);
        assert_eq!(jog.update(&input(Some(CCW))), None);
        assert_eq!(jog.running(), None);
    }

    #[test]
    fn tab_hidden_or_disconnect_stops() {
        let mut jog = Jog::default();
        jog.update(&input(Some(CW)));
        // The tab is hidden: no button can be held any more.
        let hidden = JogInput {
            allowed: false,
            ..input(None)
        };
        assert_eq!(jog.update(&hidden), STOP);
        assert_eq!(jog.update(&hidden), None);

        // Disconnect: the jog is forgotten without a command.
        jog.update(&input(Some(CW)));
        jog.abort();
        assert_eq!(jog.running(), None);
        assert_eq!(jog.update(&input(Some(CW))), None, "latched after abort");
        assert_eq!(jog.update(&input(None)), None);
        assert_eq!(jog.update(&input(Some(CW))), start(CW));
    }

    #[test]
    fn motor_change_stops_the_old_motor() {
        let mut jog = Jog::default();
        jog.update(&input(Some(CW)));
        let other = JogInput {
            motor_id: 2,
            ..input(Some(CW))
        };
        assert_eq!(jog.update(&other), STOP);
        assert_eq!(jog.update(&other), None);
    }

    /// Press → release → press → focus loss, executed through the tracker into a fake
    /// sink: the exact command sequence on the bus.
    #[test]
    fn commands_sent_for_press_release_and_focus_loss() {
        use std::time::Instant;

        use crate::motion::MotionTracker;
        use crate::motion::tests::FakeSink;

        let settings = MotionSettings {
            soft_limit_rpm: 100,
            jog_speed_rpm: 250,
            jog_acc: 30,
            ..MotionSettings::default()
        };
        let mut sink = FakeSink::default();
        let mut tracker = MotionTracker::default();
        let mut jog = Jog::default();
        let frames = [
            input(Some(CW)),
            input(Some(CW)),
            input(None),
            input(Some(CCW)),
            JogInput {
                allowed: false,
                ..input(Some(CCW))
            },
            input(Some(CCW)),
            input(None),
        ];
        for frame in &frames {
            if let Some(action) = jog.update(frame) {
                let (id, command) = action.command(&settings);
                tracker.send(&mut sink, id, command, Instant::now());
            }
        }
        let run = |dir| Command::SpeedMode {
            dir,
            speed: 100,
            acc: 30,
            run_time: None,
        };
        let stop = Command::stop_speed_mode(30);
        assert_eq!(sink.requested(), vec![run(CW), stop, run(CCW), stop]);
        assert!(sink.requests.iter().all(|r| r.1 == 1));
    }

    #[test]
    fn press_while_not_allowed_never_starts() {
        let mut jog = Jog::default();
        let blocked = JogInput {
            allowed: false,
            ..input(Some(CW))
        };
        assert_eq!(jog.update(&blocked), None);
        assert_eq!(jog.update(&input(Some(CW))), None);
        assert_eq!(jog.update(&input(None)), None);
        assert_eq!(jog.update(&input(Some(CW))), start(CW));
    }
}
