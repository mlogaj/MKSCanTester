//! Motion control (#9) end to end: the motion helper sends through the real worker thread
//! to the simulated SERVO57D; the poller reads back the telemetry (no egui involved).

use std::time::{Duration, Instant};

use can_transport::{Bitrate, CanTransport, TransportError};
use mks_gui::connection::{ConnectionSettings, Interface};
use mks_gui::motion::{
    MotionTracker, Outcome, SpeedLimit, WorkModeProbe, enable, speed_mode, stop_speed_mode,
};
use mks_gui::telemetry::{PollConfig, Poller};
use mks_gui::worker::{TransportOpener, WorkerCommand, WorkerEvent, WorkerHandle};
use mks_protocol::{Command, Direction, MotionStatus, MotorStatus, WorkMode};
use mks_sim::{SimHandle, Simulator};

const MOTOR: u16 = 1;

/// Plays the role of `App` + Control tab: forwards worker events to the poller, the
/// tracker and the work-mode probe.
struct Harness {
    worker: WorkerHandle,
    poller: Poller,
    tracker: MotionTracker,
    probe: WorkModeProbe,
    config: PollConfig,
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
            poller: Poller::new(MOTOR),
            tracker: MotionTracker::default(),
            probe: WorkModeProbe::default(),
            config: PollConfig::from_millis(20, 1000),
            connected: false,
            sim,
            _simulator: simulator,
        };
        assert!(h.run_until(Duration::from_secs(2), |h| h.connected));
        h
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
            self.poller.on_event(event, now);
            self.tracker.on_event(event, now);
            self.probe.on_event(event);
        }
        self.poller
            .tick(now, self.connected, MOTOR, &self.config, &mut self.worker);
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

    fn send(&mut self, command: Command) {
        self.tracker
            .send(&mut self.worker, MOTOR, command, Instant::now());
    }

    fn outcome(&self) -> Outcome {
        self.tracker
            .last()
            .map(|l| l.outcome.clone())
            .expect("a command was sent")
    }

    /// Sends `command` and waits until its outcome satisfies `pred`.
    fn send_and_wait(&mut self, command: Command, pred: impl Fn(&Outcome) -> bool) -> Outcome {
        self.send(command);
        let ok = self.run_until(Duration::from_secs(3), |h| pred(&h.outcome()));
        let outcome = self.outcome();
        assert!(ok, "unexpected outcome for {command}: {outcome:?}");
        outcome
    }
}

#[test]
fn enable_run_speed_mode_and_stop() {
    let mut h = Harness::connect();

    h.probe.ensure(&mut h.worker, MOTOR);
    assert!(h.run_until(Duration::from_secs(2), |h| h.probe.result().is_some()));
    assert_eq!(h.probe.work_mode(), Some(WorkMode::SrVfoc));

    h.send_and_wait(enable(true), Outcome::is_final);
    assert!(!h.outcome().is_failure(), "{:?}", h.outcome());
    assert!(h.run_until(Duration::from_secs(2), |h| {
        h.poller.telemetry().enabled.is_some_and(|s| s.value)
    }));

    // Speed mode, limited by the soft limit to 200 rpm, CCW = positive speed.
    let cmd = speed_mode(Direction::Ccw, 900, 250, SpeedLimit::new(200));
    h.send_and_wait(cmd, |o| *o != Outcome::Pending);
    assert_eq!(h.outcome(), Outcome::Motion(MotionStatus::Started));
    assert_eq!(
        h.tracker.last().map(|l| l.describe()),
        Some("started".into())
    );
    assert!(h.run_until(Duration::from_secs(3), |h| {
        let t = h.poller.telemetry();
        t.speed_rpm.is_some_and(|s| s.value == 200) && t.is_running()
    }));

    // Decelerating stop: "stopping", then "stopped" once the speed reached 0.
    h.send_and_wait(stop_speed_mode(250), Outcome::is_final);
    assert_eq!(h.outcome(), Outcome::Motion(MotionStatus::Completed));
    assert_eq!(
        h.tracker.last().map(|l| l.describe()),
        Some("stopped".into())
    );
    assert!(h.run_until(Duration::from_secs(2), |h| {
        let t = h.poller.telemetry();
        t.speed_rpm.is_some_and(|s| s.value == 0)
            && t.motor_status
                .is_some_and(|s| s.value == MotorStatus::Stopped)
    }));
    assert_eq!(h.sim.state(MOTOR).map(|s| s.speed_rpm), Some(0.0));
}

#[test]
fn disabled_motor_reports_failure() {
    let mut h = Harness::connect();
    let cmd = speed_mode(Direction::Cw, 100, 100, SpeedLimit::default());
    h.send_and_wait(cmd, Outcome::is_final);
    let last = h.tracker.last().expect("tracked");
    assert_eq!(last.outcome, Outcome::Motion(MotionStatus::Failed));
    assert!(last.outcome.is_failure());
    assert!(
        last.describe()
            .contains("motor disabled or not in bus mode"),
        "{}",
        last.describe()
    );
    assert_eq!(h.sim.state(MOTOR).map(|s| s.speed_rpm), Some(0.0));
}

#[test]
fn pulse_mode_is_detected_and_enable_fails() {
    let mut h = Harness::connect();
    h.sim
        .with_motor(MOTOR, |m| m.params_mut().work_mode = WorkMode::CrVfoc)
        .expect("motor exists");

    h.probe.ensure(&mut h.worker, MOTOR);
    assert!(h.run_until(Duration::from_secs(2), |h| h.probe.result().is_some()));
    assert_eq!(h.probe.work_mode(), Some(WorkMode::CrVfoc));

    h.send_and_wait(enable(true), Outcome::is_final);
    let last = h.tracker.last().expect("tracked");
    assert!(last.outcome.is_failure());
    assert!(last.describe().contains("bus mode"), "{}", last.describe());
}
