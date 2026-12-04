//! State-machine tests of the player with a fake sink and a fake clock.

use can_transport::Frame;
use mks_protocol::{Direction, Microstep, code};

use super::*;
use crate::motion::SpeedLimit;
use crate::motion::tests::FakeSink;
use crate::sequence::compile::{CompileContext, compile};
use crate::worker::{RequestError, RequestId};

fn program(steps: &str) -> Program {
    let src = format!("name: test\ndefaults: {{ acc: 10 }}\nsteps:\n{steps}");
    compile(
        &src,
        &CompileContext {
            default_motor: 1,
            microstep: Microstep::DEFAULT,
            limit: SpeedLimit::default(),
        },
    )
    .expect("valid program")
}

/// Player, sink and a fake clock.
struct T {
    p: Player,
    sink: FakeSink,
    now: Instant,
}

impl T {
    fn new(steps: &str) -> Self {
        let now = Instant::now();
        let mut p = Player::new(program(steps));
        p.start(now);
        Self {
            p,
            sink: FakeSink::default(),
            now,
        }
    }

    fn tick(&mut self) {
        self.p.tick(&mut self.sink, self.now);
    }

    fn advance(&mut self, ms: u64) {
        self.now += Duration::from_millis(ms);
        self.tick();
    }

    fn last_request(&self) -> (RequestId, u16, Command) {
        *self.sink.requests.last().expect("a request")
    }

    /// The motor answers the last request with `data`.
    fn reply(&mut self, data: &[u8]) {
        let (id, motor, _) = self.last_request();
        let frame = Frame::with_crc(motor, data).expect("frame");
        self.p.on_event(
            &WorkerEvent::FrameRx {
                frame,
                timestamp: self.now,
            },
            self.now,
        );
        self.p.on_event(
            &WorkerEvent::Response {
                request_id: id,
                result: Ok(frame),
            },
            self.now,
        );
        self.tick();
    }

    /// A later status frame of motor 1.
    fn frame(&mut self, data: &[u8]) {
        let frame = Frame::with_crc(1, data).expect("frame");
        self.p.on_event(
            &WorkerEvent::FrameRx {
                frame,
                timestamp: self.now,
            },
            self.now,
        );
        self.tick();
    }

    fn requested(&self) -> Vec<Command> {
        self.sink.requested()
    }
}

const MOVE_90: Command = Command::MoveRelativeAxis {
    speed: 300,
    acc: 10,
    delta: 0x1000,
};

#[test]
fn runs_steps_and_loops_in_order() {
    let mut t = T::new(
        "  - enable\n  - loop:\n      count: 2\n      steps:\n        - move_rel: { distance: 90 }\n        - wait_complete\n        - wait: 100\n",
    );
    assert_eq!(t.p.state(), &PlayerState::Running);
    t.tick();
    assert_eq!(t.requested(), vec![Command::Enable(true)]);
    assert_eq!(t.p.current_step(), Some(0));
    t.tick();
    assert_eq!(t.sink.requests.len(), 1, "waits for the answer");
    t.reply(&[0xF3, 1]);
    assert_eq!(t.requested()[1], MOVE_90);
    assert_eq!(t.p.current_step(), Some(2));
    assert_eq!(
        t.p.loops(),
        &[LoopFrame {
            start: 1,
            iteration: 1,
            count: 2
        }]
    );
    t.reply(&[0xF4, 1]);
    // wait_complete: pending until the motor reports completion.
    assert_eq!(t.p.current_step(), Some(3));
    t.advance(500);
    assert_eq!(t.p.current_step(), Some(3));
    t.frame(&[0xF4, 2]);
    assert_eq!(t.p.current_step(), Some(4));
    t.advance(99);
    assert_eq!(t.p.current_step(), Some(4));
    t.advance(1);
    // Second iteration.
    assert_eq!(t.requested().len(), 3);
    assert_eq!(t.p.loops()[0].iteration, 2);
    t.reply(&[0xF4, 2]); // completed at once
    t.advance(100);
    assert_eq!(t.p.state(), &PlayerState::Finished);
    assert_eq!(t.p.current_step(), None);
    assert_eq!(t.requested().len(), 3);

    let labels: Vec<&str> = t.p.log().iter().map(|e| e.label.as_str()).collect();
    assert_eq!(labels[0], "enable");
    assert!(
        labels[1].starts_with("move_rel +90 deg") && labels[1].ends_with("(loop 1/2)"),
        "{labels:?}"
    );
    assert!(labels[4].ends_with("(loop 2/2)"), "{labels:?}");
    assert_eq!(labels.last(), Some(&"sequence finished"));
    assert!(t.p.log().iter().all(|e| e.result.is_ok()));
    assert_eq!(
        t.p.elapsed(t.now + Duration::from_secs(5)),
        Duration::from_millis(700)
    );
}

#[test]
fn pause_waits_for_the_step_and_excludes_the_paused_time() {
    let mut t = T::new("  - move_rel: { distance: 90 }\n  - wait_complete\n  - enable\n");
    t.tick();
    t.p.pause(t.now);
    assert!(t.p.pause_pending());
    t.reply(&[0xF4, 1]);
    assert_eq!(t.p.state(), &PlayerState::Paused);
    assert_eq!(t.p.current_step(), Some(1));
    // The motion continues while paused; nothing new is started.
    t.frame(&[0xF4, 2]);
    t.advance(10_000);
    assert_eq!(t.requested(), vec![MOVE_90]);
    t.p.resume(t.now);
    t.tick();
    assert_eq!(t.requested(), vec![MOVE_90, Command::Enable(true)]);
    assert_eq!(t.p.elapsed(t.now), Duration::ZERO);
    t.advance(20);
    t.reply(&[0xF3, 1]);
    assert_eq!(t.p.state(), &PlayerState::Finished);
    assert_eq!(t.p.elapsed(t.now), Duration::from_millis(20));
    assert!(t.p.log().iter().any(|e| e.label == "paused"));
}

#[test]
fn stop_button_sends_the_proper_stops() {
    let mut t = T::new("  - speed: { rpm: 100, dir: ccw }\n  - wait: 5000\n");
    t.tick();
    t.reply(&[0xF6, 1]);
    t.advance(100);
    t.p.stop(&mut t.sink, t.now);
    assert_eq!(t.sink.sent, vec![(1, Command::stop_speed_mode(10))]);
    assert!(matches!(t.p.state(), PlayerState::Stopped(_)));
    t.advance(10_000);
    assert_eq!(t.sink.requests.len(), 1);

    let mut t = T::new("  - move_abs: { position: 3600 }\n  - wait_complete\n");
    t.tick();
    t.reply(&[0xF5, 1]);
    t.p.stop(&mut t.sink, t.now);
    assert_eq!(
        t.sink.sent,
        vec![(
            1,
            Command::MoveAbsoluteAxis {
                speed: 0,
                acc: 10,
                position: 0
            }
        )]
    );

    let mut t = T::new("  - home\n  - wait_complete\n");
    t.tick();
    t.reply(&[code::GO_HOME, 1]);
    t.p.stop(&mut t.sink, t.now);
    assert_eq!(t.sink.sent, vec![(1, motion::emergency_stop())]);
}

#[test]
fn abort_sends_nothing_and_ends_at_once() {
    let mut t = T::new("  - speed: { rpm: 100 }\n  - wait: 50\n  - enable\n");
    t.tick();
    t.reply(&[0xF6, 1]);
    t.p.abort("global STOP", t.now);
    assert_eq!(t.p.state(), &PlayerState::Aborted("global STOP".into()));
    t.advance(1000);
    assert!(t.sink.sent.is_empty());
    assert_eq!(t.sink.requests.len(), 1);
    assert_eq!(
        t.p.log().last().map(|e| e.result.clone()),
        Some(Err("global STOP".into()))
    );

    // A disconnect aborts as well.
    let mut t = T::new("  - wait: 50\n  - enable\n");
    t.tick();
    t.p.on_event(&WorkerEvent::Disconnected { reason: None }, t.now);
    assert!(matches!(t.p.state(), PlayerState::Aborted(r) if r.contains("connection")));
    t.advance(100);
    assert!(t.sink.requests.is_empty());
}

#[test]
fn refused_command_fails_and_stops_running_motion() {
    let mut t = T::new("  - speed: { rpm: 100 }\n  - move_rel: { distance: 90 }\n");
    t.tick();
    t.reply(&[0xF6, 1]);
    t.reply(&[0xF4, 0]);
    let PlayerState::Failed(msg) = t.p.state().clone() else {
        panic!("{:?}", t.p.state());
    };
    assert!(msg.starts_with("move_rel +90 deg"), "{msg}");
    assert!(msg.contains("refused"), "{msg}");
    // The speed mode started before is stopped.
    assert_eq!(t.sink.sent, vec![(1, Command::stop_speed_mode(10))]);
    assert!(matches!(t.p.log().last().map(|e| &e.result), Some(Err(_))));
}

#[test]
fn no_answer_and_wait_complete_timeout_fail() {
    let mut t = T::new("  - enable\n");
    t.tick();
    let (id, ..) = t.last_request();
    t.p.on_event(
        &WorkerEvent::Response {
            request_id: id,
            result: Err(RequestError::Timeout),
        },
        t.now,
    );
    t.tick();
    assert!(matches!(t.p.state(), PlayerState::Failed(m) if m.contains("timeout")));

    let mut t = T::new("  - move_rel: { distance: 90 }\n  - wait_complete: { timeout_ms: 300 }\n");
    t.tick();
    t.reply(&[0xF4, 1]);
    t.advance(299);
    assert!(t.p.is_active());
    t.advance(1);
    assert!(
        matches!(t.p.state(), PlayerState::Failed(m) if m.contains("not finished after 0.3 s")),
        "{:?}",
        t.p.state()
    );
    // The move is stopped.
    assert_eq!(t.sink.sent.len(), 1);
    assert!(motion::is_stop(&t.sink.sent[0].1));
}

#[test]
fn background_motion_failure_fails_the_sequence() {
    let mut t = T::new("  - move_rel: { distance: 90 }\n  - wait: 1000\n");
    t.tick();
    t.reply(&[0xF4, 1]);
    t.advance(100);
    assert!(t.p.is_active());
    t.frame(&[0xF4, 3]); // end limit
    assert!(
        matches!(t.p.state(), PlayerState::Failed(m) if m.contains("end limit")),
        "{:?}",
        t.p.state()
    );
}

#[test]
fn stop_step_waits_for_standstill() {
    let mut t =
        T::new("  - move_rel: { distance: 90 }\n  - stop: { acc: 50 }\n  - wait_complete\n");
    t.tick();
    t.reply(&[0xF4, 1]);
    assert_eq!(
        t.requested()[1],
        Command::MoveRelativeAxis {
            speed: 0,
            acc: 50,
            delta: 0
        }
    );
    t.reply(&[0xF4, 1]); // decelerating
    assert_eq!(t.p.current_step(), Some(1));
    t.frame(&[0xF4, 2]);
    assert_eq!(t.p.state(), &PlayerState::Finished);

    // Speed mode: stop with F6 speed 0; nothing running: answered "completed".
    let mut t = T::new("  - speed: { rpm: 100, dir: cw }\n  - stop\n  - stop\n");
    t.tick();
    t.reply(&[0xF6, 1]);
    assert_eq!(t.requested()[1], Command::stop_speed_mode(10));
    t.reply(&[0xF6, 1]);
    t.frame(&[0xF6, 2]);
    assert_eq!(t.p.current_step(), Some(2));
    t.reply(&[0xF6, 2]);
    assert_eq!(t.p.state(), &PlayerState::Finished);
    let speed = Command::SpeedMode {
        dir: Direction::Cw,
        speed: 100,
        acc: 10,
        run_time: None,
    };
    assert_eq!(t.requested()[0], speed);
}

#[test]
fn home_and_set_zero() {
    let mut t = T::new("  - home\n  - wait_complete\n  - set_zero\n");
    t.tick();
    assert_eq!(t.requested(), vec![Command::GoHome(GoHomeMode::Home)]);
    t.reply(&[code::GO_HOME, 1]);
    t.frame(&[code::GO_HOME, 2]);
    assert_eq!(t.requested().last(), Some(&Command::SetZero));
    t.reply(&[code::SET_ZERO, 1]);
    assert_eq!(t.p.state(), &PlayerState::Finished);

    let mut t = T::new("  - set_zero\n");
    t.tick();
    t.reply(&[code::SET_ZERO, 0]);
    assert!(matches!(t.p.state(), PlayerState::Failed(_)));
}

#[test]
fn time_scale_shortens_waits() {
    let mut t = T::new("  - wait: 1000\n");
    t.p.set_time_scale(0.1);
    t.tick();
    t.advance(99);
    assert!(t.p.is_active());
    t.advance(1);
    assert_eq!(t.p.state(), &PlayerState::Finished);
}
