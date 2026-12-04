//! Homing, set zero, parameters and calibration (#14) end to end: the real worker thread,
//! the Homing tab's trackers and the simulated SERVO57D on a virtual bus (no egui).

use std::time::{Duration, Instant};

use can_transport::{Bitrate, CanTransport, TransportError};
use mks_gui::connection::{ConnectionSettings, Interface};
use mks_gui::ui::tabs::homing::calibration::{CalPhase, CalibrationDialog, CalibrationTracker};
use mks_gui::ui::tabs::homing::params::{Group, GroupState, HomeParamsSync};
use mks_gui::ui::tabs::homing::tracker::{HomePhase, HomeTracker};
use mks_gui::ui::tabs::homing::zero::SetZeroControl;
use mks_gui::worker::{TransportOpener, WorkerCommand, WorkerEvent, WorkerHandle};
use mks_protocol::{
    Command, Direction, GoHomeMode, HomeMode, HomeState, SingleTurnHomeMode, ZeroPointAction,
};
use mks_sim::{MotorState, SimHandle, Simulator};

const MOTOR: u16 = 1;
const COUNTS_PER_REV: i64 = 0x4000;

/// Plays the role of `App` + Homing tab: forwards worker events to the trackers.
struct Harness {
    worker: WorkerHandle,
    home: HomeTracker,
    calibration: CalibrationTracker,
    params: HomeParamsSync,
    zero: SetZeroControl,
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
            home: HomeTracker::default(),
            calibration: CalibrationTracker::default(),
            params: HomeParamsSync::default(),
            zero: SetZeroControl::default(),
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
            self.home.on_event(event, now);
            self.calibration.on_event(event, now);
            self.params.on_event(event);
            self.zero.on_event(event);
        }
        // What the tab does every frame.
        self.home.poll(&mut self.worker, now);
        self.calibration.tick(now);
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

    fn home_phase(&self) -> HomePhase {
        self.home.current().expect("home run").phase.clone()
    }

    fn write_home_speed(&mut self, speed: u16) {
        self.params.form.home.speed = speed;
        self.params.write(&mut self.worker, MOTOR, Group::Home);
        assert!(self.run_until(Duration::from_secs(1), |h| !h.params.is_busy()));
        assert_eq!(self.params.state(Group::Home), &GroupState::Written);
    }

    fn go_home(&mut self, mode: GoHomeMode) {
        self.home
            .start(&mut self.worker, MOTOR, mode, Instant::now());
    }

    fn wait_home_finished(&mut self, timeout: Duration) -> HomePhase {
        let done = self.run_until(timeout, |h| !h.home.is_active());
        assert!(done, "homing still {:?}", self.home_phase());
        self.home_phase()
    }

    /// What the dialog's "Start calibration" button does, after ticking the check box.
    fn calibrate(&mut self) {
        let mut dialog = CalibrationDialog::default();
        dialog.open();
        dialog.unloaded = true;
        let token = dialog.confirm().expect("confirmed");
        self.calibration
            .start(token, &mut self.worker, MOTOR, Instant::now());
    }
}

#[test]
fn go_home_succeeds_and_sets_position_zero() {
    let mut h = Harness::enabled();
    // Start away from the switch: +1/4 turn.
    h.worker.send(WorkerCommand::Send {
        id: MOTOR,
        command: Command::MoveRelativeAxis {
            speed: 600,
            acc: 0,
            delta: 0x1000,
        },
    });
    assert!(h.run_until(Duration::from_secs(2), |h| h.state().position == 0x1000));

    h.write_home_speed(600);
    h.go_home(GoHomeMode::Home);
    assert!(h.run_until(Duration::from_secs(1), |h| h.home_phase()
        == HomePhase::Homing));
    assert!(h.state().homing);
    let phase = h.wait_home_finished(Duration::from_secs(5));
    assert_eq!(phase, HomePhase::Completed);
    let state = h.state();
    assert_eq!(
        state.position, 0,
        "the home switch position is the new zero"
    );
    assert!(!state.homing);
}

#[test]
fn go_home_completes_from_home_status_without_completion_message() {
    let mut h = Harness::enabled();
    // 8CH: respond, but no active completion messages.
    h.worker.send(WorkerCommand::Send {
        id: MOTOR,
        command: Command::SetSlaveRespond {
            respond: true,
            active: false,
        },
    });
    h.write_home_speed(300);
    h.go_home(GoHomeMode::Home);
    let phase = h.wait_home_finished(Duration::from_secs(5));
    assert_eq!(phase, HomePhase::Completed);
    let run = h.home.current().expect("run");
    assert_eq!(run.home_status, Some(HomeState::Success));
    assert_eq!(h.state().position, 0);
}

#[test]
fn coordinate_zeroing_returns_to_zero() {
    let mut h = Harness::enabled();
    h.write_home_speed(600);
    h.worker.send(WorkerCommand::Send {
        id: MOTOR,
        command: Command::MoveRelativeAxis {
            speed: 600,
            acc: 0,
            delta: -0x3000,
        },
    });
    assert!(h.run_until(Duration::from_secs(2), |h| h.state().position == -0x3000));
    h.go_home(GoHomeMode::CoordinateZero);
    assert_eq!(
        h.wait_home_finished(Duration::from_secs(5)),
        HomePhase::Completed
    );
    assert_eq!(h.state().position, 0);
}

#[test]
fn stop_aborts_homing() {
    let mut h = Harness::enabled();
    h.sim
        .with_motor(MOTOR, |m| m.set_home_travel(20 * 0x4000))
        .expect("motor");
    h.write_home_speed(60);
    h.go_home(GoHomeMode::Home);
    assert!(h.run_until(Duration::from_secs(1), |h| h.home_phase()
        == HomePhase::Homing));
    assert!(h.run_until(Duration::from_secs(2), |h| h.state().position.abs() > 500));
    // The tab's Stop button: F7H to the motor.
    let _ = h.worker.request(
        MOTOR,
        Command::EmergencyStop { priority: false },
        Duration::from_secs(1),
    );
    let phase = h.wait_home_finished(Duration::from_secs(1));
    assert!(
        matches!(&phase, HomePhase::Stopped(r) if r.contains("F7H")),
        "{phase:?}"
    );
    assert!(h.run_until(Duration::from_secs(1), |h| !h.state().homing));
    let stopped_at = h.state().position;
    assert!(stopped_at.abs() < 20 * COUNTS_PER_REV);
    std::thread::sleep(Duration::from_millis(100));
    assert_eq!(h.state().position, stopped_at, "motor stays stopped");
}

#[test]
fn global_stop_aborts_homing() {
    let mut h = Harness::enabled();
    h.sim
        .with_motor(MOTOR, |m| m.set_home_travel(20 * 0x4000))
        .expect("motor");
    h.write_home_speed(60);
    h.go_home(GoHomeMode::Home);
    assert!(h.run_until(Duration::from_secs(1), |h| h.home_phase()
        == HomePhase::Homing));
    // What App::emergency_stop (STOP button / Esc) sends.
    h.worker.send(WorkerCommand::EmergencyStop { id: MOTOR });
    let phase = h.wait_home_finished(Duration::from_secs(1));
    assert!(matches!(phase, HomePhase::Stopped(_)), "{phase:?}");
    assert!(!h.state().homing);
}

#[test]
fn go_home_refused_when_disabled() {
    let mut h = Harness::connect();
    h.go_home(GoHomeMode::Home);
    let phase = h.wait_home_finished(Duration::from_secs(2));
    assert!(
        matches!(&phase, HomePhase::Failed(r) if r.contains("refused")),
        "{phase:?}"
    );
}

#[test]
fn set_zero_makes_the_current_position_zero() {
    let mut h = Harness::enabled();
    h.worker.send(WorkerCommand::Send {
        id: MOTOR,
        command: Command::MoveRelativeAxis {
            speed: 600,
            acc: 0,
            delta: 0x2000,
        },
    });
    assert!(h.run_until(Duration::from_secs(2), |h| h.state().position == 0x2000));
    h.zero.ask();
    h.zero.send(&mut h.worker, MOTOR);
    assert!(h.run_until(Duration::from_secs(1), |h| h.zero.result().is_some()));
    assert_eq!(h.zero.result(), Some(&Ok(())));
    assert_eq!(h.state().position, 0);
}

#[test]
fn parameters_write_and_read_back() {
    let mut h = Harness::connect();
    let form = &mut h.params.form;
    form.home.trigger_high = true;
    form.home.dir = Direction::Ccw;
    form.home.speed = 250;
    form.home.end_limit = true;
    form.home.mode = HomeMode::MechanicalLimit;
    form.offset = 0x4000;
    form.current_ma = 1200;
    form.single_turn.mode = SingleTurnHomeMode::NearMode;
    form.single_turn.zero = ZeroPointAction::Set;
    form.single_turn.speed = 3;
    form.limit_remap = true;
    let written = h.params.form;
    for group in Group::ALL {
        h.params.write(&mut h.worker, MOTOR, group);
    }
    assert!(h.run_until(Duration::from_secs(2), |h| !h.params.is_busy()));
    for group in Group::ALL {
        assert_eq!(h.params.state(group), &GroupState::Written, "{group:?}");
    }

    h.params.reset();
    assert_ne!(h.params.form, written);
    h.params.read_all(&mut h.worker, MOTOR);
    assert!(h.run_until(Duration::from_secs(2), |h| !h.params.is_busy()));
    for group in Group::ALL {
        assert_eq!(h.params.state(group), &GroupState::Read, "{group:?}");
    }
    assert_eq!(h.params.form, written);
}

#[test]
fn calibration_succeeds_after_the_simulated_time() {
    let mut h = Harness::connect();
    h.sim
        .with_motor(MOTOR, |m| {
            m.set_calibration_time(Duration::from_millis(300))
        })
        .expect("motor");
    h.calibrate();
    assert!(h.run_until(Duration::from_secs(1), |h| {
        h.calibration
            .current()
            .is_some_and(|r| r.phase == CalPhase::Calibrating)
    }));
    assert!(h.state().calibrating);
    assert!(h.run_until(Duration::from_secs(3), |h| !h.calibration.is_active()));
    let run = h.calibration.current().expect("run");
    assert_eq!(run.phase, CalPhase::Success);
    assert!(run.elapsed(Instant::now()) >= Duration::from_millis(250));
    let state = h.state();
    assert!(state.calibrated && !state.calibrating);
}

#[test]
fn calibration_refused_while_moving() {
    let mut h = Harness::enabled();
    h.worker.send(WorkerCommand::Send {
        id: MOTOR,
        command: Command::SpeedMode {
            dir: Direction::Cw,
            speed: 100,
            acc: 0,
            run_time: None,
        },
    });
    assert!(h.run_until(Duration::from_secs(1), |h| h.state().speed_rpm != 0.0));
    h.calibrate();
    assert!(h.run_until(Duration::from_secs(1), |h| !h.calibration.is_active()));
    let phase = &h.calibration.current().expect("run").phase;
    assert!(
        matches!(phase, CalPhase::Failed(r) if r.contains("refused")),
        "{phase:?}"
    );
    assert!(!h.state().calibrating);
}
