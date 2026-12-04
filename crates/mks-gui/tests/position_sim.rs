//! Position moves (#10) end to end: the real worker thread, the Position tab's model and
//! move tracker, and the simulated SERVO57D on a virtual bus (no egui involved).

use std::time::{Duration, Instant};

use can_transport::{Bitrate, CanTransport, TransportError};
use mks_gui::connection::{ConnectionSettings, Interface};
use mks_gui::telemetry::PositionUnit;
use mks_gui::ui::tabs::position::model::{self, MoveKind, MoveSpec, Reference};
use mks_gui::ui::tabs::position::tracker::{MovePhase, MoveTracker, REPLY_TIMEOUT};
use mks_gui::worker::{TransportOpener, WorkerCommand, WorkerEvent, WorkerHandle};
use mks_protocol::{Command, Microstep};
use mks_sim::{MotorState, SimHandle, Simulator};

const MOTOR: u16 = 1;
const COUNTS_PER_REV: i64 = 0x4000;

/// Plays the role of `App` + Position tab: forwards worker events to the tracker.
struct Harness {
    worker: WorkerHandle,
    tracker: MoveTracker,
    connected: bool,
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
            tracker: MoveTracker::default(),
            connected: false,
            sim,
            _simulator: simulator,
        };
        assert!(h.run_until(Duration::from_secs(2), |h| h.connected));
        h
    }

    fn enabled() -> Self {
        let mut h = Self::connect();
        h.worker.send(WorkerCommand::Send {
            id: MOTOR,
            command: Command::Enable(true),
        });
        assert!(h.run_until(Duration::from_secs(2), |h| h.state().enabled));
        h
    }

    fn state(&self) -> MotorState {
        self.sim.state(MOTOR).expect("motor exists")
    }

    fn step(&mut self) {
        let events: Vec<WorkerEvent> = self.worker.poll_events().collect();
        let now = Instant::now();
        for event in &events {
            match event {
                WorkerEvent::Connected(_) => self.connected = true,
                WorkerEvent::Disconnected { .. } => self.connected = false,
                _ => {}
            }
            self.tracker.on_event(event, now);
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

    fn phase(&self) -> MovePhase {
        self.tracker.current().expect("tracked move").phase.clone()
    }

    /// What the Move button does.
    fn start_move(&mut self, spec: MoveSpec) -> Option<i64> {
        let start = Some(self.state().position);
        let planned = model::plan(&spec, Microstep::DEFAULT).expect("valid move");
        let target = planned.target_counts(spec.reference, start);
        let request_id = self.worker.request(MOTOR, planned.command, REPLY_TIMEOUT);
        self.tracker
            .start(MOTOR, planned.command, request_id, target, Instant::now());
        target
    }

    /// What the Stop button does.
    fn stop(&mut self, acc: u8) {
        let command = self.tracker.current().expect("tracked").command;
        let stop = model::stop_command(&command, acc).expect("position move");
        let request_id = self.worker.request(MOTOR, stop, REPLY_TIMEOUT);
        self.tracker.stop_sent(request_id);
    }

    fn wait_running(&mut self) {
        assert!(
            self.run_until(Duration::from_secs(1), |h| h.phase() == MovePhase::Running),
            "move is {:?}",
            self.phase()
        );
    }

    fn wait_finished(&mut self, timeout: Duration) -> MovePhase {
        let finished = self.run_until(timeout, |h| !h.tracker.is_active());
        assert!(finished, "move still {:?}", self.phase());
        self.phase()
    }
}

fn spec(kind: MoveKind, reference: Reference, unit: PositionUnit, value: f64) -> MoveSpec {
    MoveSpec {
        kind,
        reference,
        unit,
        value,
        speed: 600,
        acc: 0,
    }
}

#[test]
fn relative_one_revolution_ends_at_plus_16384_counts() {
    for kind in MoveKind::ALL {
        let mut h = Harness::enabled();
        let start = h.state().position;
        let target = h.start_move(spec(
            kind,
            Reference::Relative,
            PositionUnit::Revolutions,
            1.0,
        ));
        assert_eq!(target, Some(start + COUNTS_PER_REV));
        h.wait_running();
        let phase = h.wait_finished(Duration::from_secs(3));
        assert_eq!(phase, MovePhase::Completed, "{kind:?}");
        assert_eq!(h.state().position, start + COUNTS_PER_REV, "{kind:?}");
        let m = h.tracker.current().expect("tracked");
        assert!(m.elapsed(Instant::now()) >= Duration::from_millis(50));
    }
}

#[test]
fn absolute_moves_by_axis_and_by_pulses() {
    let mut h = Harness::enabled();
    h.start_move(spec(
        MoveKind::Axis,
        Reference::Absolute,
        PositionUnit::Degrees,
        -180.0,
    ));
    let phase = h.wait_finished(Duration::from_secs(3));
    assert_eq!(phase, MovePhase::Completed);
    assert_eq!(h.state().position, -0x2000);

    // FEH: 1600 pulses at 16 microsteps = half a turn = +8192 counts.
    let target = h.start_move(spec(
        MoveKind::Pulses,
        Reference::Absolute,
        PositionUnit::Pulses,
        1600.0,
    ));
    assert_eq!(target, Some(0x2000));
    let phase = h.wait_finished(Duration::from_secs(3));
    assert_eq!(phase, MovePhase::Completed);
    assert_eq!(h.state().position, 0x2000);
}

#[test]
fn stop_during_move_decelerates() {
    let mut h = Harness::enabled();
    // 20 revolutions at 60 rpm would take 20 s.
    h.start_move(MoveSpec {
        speed: 60,
        acc: 200,
        ..spec(
            MoveKind::Pulses,
            Reference::Relative,
            PositionUnit::Revolutions,
            20.0,
        )
    });
    h.wait_running();
    assert!(h.run_until(Duration::from_secs(2), |h| h.state().position > 2000));
    h.stop(200);
    let phase = h.wait_finished(Duration::from_secs(3));
    assert!(matches!(phase, MovePhase::Stopped(_)), "{phase:?}");
    let stopped_at = h.state().position;
    assert!((2000..20 * COUNTS_PER_REV).contains(&stopped_at));
    assert_eq!(h.state().speed_rpm, 0.0);
    std::thread::sleep(Duration::from_millis(100));
    assert_eq!(h.state().position, stopped_at, "motor stays stopped");
}

#[test]
fn stop_by_axis_immediately() {
    let mut h = Harness::enabled();
    h.start_move(MoveSpec {
        speed: 60,
        ..spec(
            MoveKind::Axis,
            Reference::Absolute,
            PositionUnit::Revolutions,
            -10.0,
        )
    });
    h.wait_running();
    h.stop(0);
    let phase = h.wait_finished(Duration::from_secs(1));
    assert!(matches!(phase, MovePhase::Stopped(_)), "{phase:?}");
    assert!(h.state().position > -10 * COUNTS_PER_REV);
}

#[test]
fn global_emergency_stop_ends_the_move() {
    let mut h = Harness::enabled();
    h.start_move(MoveSpec {
        speed: 60,
        ..spec(
            MoveKind::Axis,
            Reference::Relative,
            PositionUnit::Revolutions,
            10.0,
        )
    });
    h.wait_running();
    h.worker.send(WorkerCommand::EmergencyStop { id: MOTOR });
    let phase = h.wait_finished(Duration::from_secs(1));
    assert!(
        matches!(&phase, MovePhase::Stopped(r) if r.contains("F7")),
        "{phase:?}"
    );
    assert_eq!(h.state().speed_rpm, 0.0);
}

#[test]
fn move_fails_when_motor_disabled() {
    let mut h = Harness::connect();
    assert!(!h.state().enabled);
    let start = h.state().position;
    h.start_move(spec(
        MoveKind::Axis,
        Reference::Relative,
        PositionUnit::Degrees,
        90.0,
    ));
    let phase = h.wait_finished(Duration::from_secs(2));
    assert!(
        matches!(&phase, MovePhase::Failed(r) if r.contains("refused")),
        "{phase:?}"
    );
    assert_eq!(h.state().position, start);
}
