//! Sequences (#16) end to end: compiled built-in examples executed by the player through
//! the real worker thread against the simulated SERVO57D (no egui involved).
//!
//! `wait` steps run with a time factor of 0.05 to keep the tests short; motion runs in
//! real time.

use std::time::{Duration, Instant};

use can_transport::{Bitrate, CanTransport, TransportError};
use mks_gui::connection::{ConnectionSettings, Interface};
use mks_gui::motion::SpeedLimit;
use mks_gui::sequence::{self, BUILTIN, CompileContext, Player, PlayerState};
use mks_gui::worker::{TransportOpener, WorkerCommand, WorkerEvent, WorkerHandle};
use mks_protocol::{Command, Microstep, code};
use mks_sim::{MotorState, SimHandle, Simulator};

const MOTOR: u16 = 1;
const TIME_SCALE: f64 = 0.05;

/// Plays the role of `App` + Sequences tab.
struct Harness {
    worker: WorkerHandle,
    player: Option<Player>,
    connected: bool,
    /// Commands seen on the bus (transmitted frames), with the time they were seen.
    tx: Vec<(Instant, Command)>,
    sim: SimHandle,
    _simulator: Simulator,
}

impl Harness {
    fn connect() -> Self {
        let (simulator, endpoint) = mks_sim::connect([MOTOR]);
        let sim = simulator.handle();
        let mut endpoint = Some(endpoint);
        let opener: TransportOpener = Box::new(move |_: &ConnectionSettings| {
            endpoint
                .take()
                .map(|e| Box::new(e) as Box<dyn CanTransport>)
                .ok_or_else(|| TransportError::Open("already used".into()))
        });
        let worker = WorkerHandle::spawn_with(opener, Box::new(|| {}));
        worker.send(WorkerCommand::Connect(ConnectionSettings {
            interface: Interface::Simulator,
            port: String::new(),
            bitrate: Bitrate::K500,
        }));
        let mut h = Self {
            worker,
            player: None,
            connected: false,
            tx: Vec::new(),
            sim,
            _simulator: simulator,
        };
        assert!(h.run_until(Duration::from_secs(2), |h| h.connected));
        h
    }

    fn state(&self) -> MotorState {
        self.sim.state(MOTOR).expect("motor exists")
    }

    fn player(&self) -> &Player {
        self.player.as_ref().expect("player")
    }

    fn load(&mut self, source: &str) {
        let program = sequence::compile(
            source,
            &CompileContext {
                default_motor: MOTOR,
                microstep: Microstep::DEFAULT,
                limit: SpeedLimit::new(1000),
            },
        )
        .expect("valid sequence");
        let mut player = Player::new(program);
        player.set_time_scale(TIME_SCALE);
        player.start(Instant::now());
        self.player = Some(player);
    }

    /// One GUI frame: events first, then the player tick.
    fn step(&mut self) {
        let events: Vec<WorkerEvent> = self.worker.poll_events().collect();
        let now = Instant::now();
        for event in &events {
            match event {
                WorkerEvent::Connected(_) => self.connected = true,
                WorkerEvent::Disconnected { .. } => self.connected = false,
                WorkerEvent::FrameTx { frame, .. } => {
                    if let Ok(c) = Command::decode(frame) {
                        self.tx.push((now, c));
                    }
                }
                _ => {}
            }
            if let Some(p) = self.player.as_mut() {
                p.on_event(event, now);
            }
        }
        if let Some(p) = self.player.as_mut() {
            p.tick(&mut self.worker, now);
        }
    }

    fn run_until(&mut self, timeout: Duration, pred: impl Fn(&Self) -> bool) -> bool {
        let deadline = Instant::now() + timeout;
        while Instant::now() < deadline {
            self.step();
            if pred(self) {
                return true;
            }
            std::thread::sleep(Duration::from_millis(2));
        }
        false
    }

    fn run_to_end(&mut self, timeout: Duration) -> PlayerState {
        let done = self.run_until(timeout, |h| !h.player().is_active());
        assert!(
            done,
            "still {:?} at step {:?}",
            self.player().state(),
            self.player().current_step()
        );
        self.player().state().clone()
    }

    fn assert_finished(&mut self, file: &str) {
        let source = sequence::builtin(file).expect("built-in").source;
        self.load(source);
        let state = self.run_to_end(Duration::from_secs(30));
        let log: Vec<String> = self
            .player()
            .log()
            .iter()
            .map(|e| format!("{} -> {:?}", e.label, e.result))
            .collect();
        assert_eq!(state, PlayerState::Finished, "{file}: {log:#?}");
        assert!(self.player().log().iter().all(|e| e.result.is_ok()));
    }
}

#[test]
fn back_and_forth_returns_to_the_start() {
    let mut h = Harness::connect();
    let start = h.state().position;
    h.assert_finished("back_and_forth");
    let s = h.state();
    assert!(s.enabled);
    assert_eq!(s.position, start);
    assert_eq!(s.speed_rpm, 0.0);
    let moves =
        h.tx.iter()
            .filter(|(_, c)| matches!(c, Command::MoveRelativeAxis { .. }))
            .count();
    assert_eq!(moves, 6);
}

#[test]
fn stepping_90_ends_at_zero() {
    let mut h = Harness::connect();
    h.assert_finished("stepping_90");
    assert_eq!(h.state().position, 0);
    assert!(h.tx.iter().any(|(_, c)| *c == Command::SetZero));
}

#[test]
fn speed_ramp_stops_at_the_end() {
    let mut h = Harness::connect();
    h.assert_finished("speed_ramp");
    let s = h.state();
    assert_eq!(s.speed_rpm, 0.0);
    // The highest commanded speed was 600 rpm.
    let max =
        h.tx.iter()
            .filter_map(|(_, c)| match c {
                Command::SpeedMode { speed, .. } => Some(*speed),
                _ => None,
            })
            .max();
    assert_eq!(max, Some(600));
}

#[test]
fn sine_profile_changes_direction_and_stops() {
    let mut h = Harness::connect();
    h.assert_finished("sine_speed");
    assert_eq!(h.state().speed_rpm, 0.0);
    let speeds =
        h.tx.iter()
            .filter(|(_, c)| matches!(c, Command::SpeedMode { speed, .. } if *speed > 0))
            .count();
    assert_eq!(speeds, 44);
}

#[test]
fn homing_demo_finds_home_and_returns_to_zero() {
    let mut h = Harness::connect();
    h.sim.with_motor(MOTOR, |m| m.set_home_travel(4000));
    h.assert_finished("homing_demo");
    let s = h.state();
    assert!(!s.homing);
    assert_eq!(s.position, 0);
    assert!(h.tx.iter().any(|(_, c)| c.code() == code::GO_HOME));
}

#[test]
fn every_builtin_runs_against_the_simulator() {
    // The examples above check the details; this makes sure none is forgotten.
    let checked = [
        "back_and_forth.yaml",
        "stepping_90.yaml",
        "speed_ramp.yaml",
        "sine_speed.yaml",
        "homing_demo.yaml",
        // Two motors: tests/multi_motor_sim.rs.
        "two_motors.yaml",
    ];
    for b in BUILTIN {
        assert!(
            checked.contains(&b.file),
            "{} has no simulator test",
            b.file
        );
    }
}

#[test]
fn global_stop_aborts_without_further_commands() {
    let mut h = Harness::connect();
    h.load(sequence::builtin("speed_ramp").expect("built-in").source);
    // Run until the motor turns at the third speed step.
    assert!(h.run_until(Duration::from_secs(5), |h| {
        h.player().current_step().is_some_and(|i| i >= 5) && h.state().speed_rpm.abs() > 50.0
    }));
    // What `App::emergency_stop` does: abort the sequence, then F7.
    let now = Instant::now();
    h.player.as_mut().expect("player").abort("global STOP", now);
    h.worker.send(WorkerCommand::EmergencyStop { id: MOTOR });
    let stopped_at = Instant::now();
    assert!(h.run_until(Duration::from_secs(2), |h| h.state().speed_rpm == 0.0));
    // Watch the bus for a while: nothing but the emergency stop is sent.
    h.run_until(Duration::from_millis(500), |_| false);
    let after: Vec<Command> =
        h.tx.iter()
            .filter(|(t, _)| *t >= stopped_at)
            .map(|(_, c)| *c)
            .collect();
    assert_eq!(after, vec![Command::EmergencyStop { priority: false }]);
    assert_eq!(
        h.player().state(),
        &PlayerState::Aborted("global STOP".into())
    );
    assert_eq!(h.state().speed_rpm, 0.0);
}

#[test]
fn stop_button_stops_a_running_move() {
    let mut h = Harness::connect();
    let src = "name: long move\ndefaults: { acc: 240 }\nsteps:\n  - enable\n  - move_rel: { distance: 50, unit: rev, speed: 300 }\n  - wait_complete\n";
    h.load(src);
    assert!(h.run_until(Duration::from_secs(3), |h| h.state().speed_rpm > 100.0));
    let now = Instant::now();
    let mut player = h.player.take().expect("player");
    player.stop(&mut h.worker, now);
    h.player = Some(player);
    assert!(matches!(h.player().state(), PlayerState::Stopped(_)));
    assert!(h.run_until(Duration::from_secs(5), |h| h.state().speed_rpm == 0.0));
    assert!(
        h.tx.iter()
            .any(|(_, c)| matches!(c, Command::MoveRelativeAxis { speed: 0, .. }))
    );
    assert!(h.state().position < 50 * 0x4000);
}

#[test]
fn refused_move_fails_with_a_clear_message() {
    let mut h = Harness::connect();
    // Not enabled: the motor refuses the move.
    h.load("name: refused\nsteps:\n  - disable\n  - move_rel: { distance: 90 }\n  - wait: 100\n");
    let state = h.run_to_end(Duration::from_secs(5));
    let PlayerState::Failed(message) = state else {
        panic!("{state:?}");
    };
    assert!(message.starts_with("move_rel +90 deg"), "{message}");
    assert!(message.contains("refused"), "{message}");
}

#[test]
fn disconnect_aborts_the_sequence() {
    let mut h = Harness::connect();
    h.load("name: long wait\nsteps:\n  - enable\n  - wait: 100000\n");
    assert!(
        h.run_until(Duration::from_secs(2), |h| h.player().current_step()
            == Some(1))
    );
    h.worker.send(WorkerCommand::Disconnect {
        emergency_stop_ids: vec![MOTOR],
    });
    let state = h.run_to_end(Duration::from_secs(2));
    assert!(
        matches!(state, PlayerState::Aborted(ref r) if r.contains("connection")),
        "{state:?}"
    );
}
