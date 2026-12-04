//! Status polling (#8) end to end: the real worker thread, the [`Poller`] and the
//! simulated SERVO57D on a virtual bus (no egui involved).

use std::time::{Duration, Instant};

use can_transport::{Bitrate, CanTransport, TransportError};
use mks_gui::connection::{ConnectionSettings, Interface};
use mks_gui::telemetry::{PollConfig, Poller, Signal};
use mks_gui::worker::{TransportOpener, WorkerCommand, WorkerEvent, WorkerHandle};
use mks_protocol::{Command, Direction};
use mks_sim::{SimHandle, Simulator};

const MOTOR: u16 = 1;

/// Plays the role of `App`: forwards worker events to the poller, ticks it and executes
/// requested emergency stops.
struct Harness {
    worker: WorkerHandle,
    poller: Poller,
    config: PollConfig,
    connected: bool,
    emergency_stops: u32,
    sim: SimHandle,
    _simulator: Simulator,
}

impl Harness {
    fn connect(config: PollConfig) -> Self {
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
            config,
            connected: false,
            emergency_stops: 0,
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
        }
        self.poller
            .tick(now, self.connected, MOTOR, &self.config, &mut self.worker);
        if self.poller.take_emergency_stop() {
            self.emergency_stops += 1;
            self.worker.send(WorkerCommand::EmergencyStop { id: MOTOR });
        }
    }

    /// Steps until `pred` holds or `timeout` elapsed; returns whether it held.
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

    fn run_for(&mut self, duration: Duration) {
        let _ = self.run_until(duration, |_| false);
    }

    fn send(&self, command: Command) {
        self.worker.send(WorkerCommand::Send { id: MOTOR, command });
    }

    /// `true` once the stall state read after `since` equals `value`.
    fn stalled_after(&self, since: Instant, value: bool) -> bool {
        self.poller
            .telemetry()
            .stalled
            .is_some_and(|s| s.at > since && s.value == value)
    }
}

#[test]
fn values_update_at_the_configured_rate() {
    let mut h = Harness::connect(PollConfig::from_millis(20, 1000));
    assert!(h.run_until(Duration::from_secs(2), |h| {
        let t = h.poller.telemetry();
        t.position.is_some()
            && t.speed_rpm.is_some()
            && t.angle_error.is_some()
            && t.motor_status.is_some()
            && t.enabled.is_some()
            && t.stalled.is_some()
            && t.io.is_some()
    }));

    let seq = h.poller.telemetry().history.next_seq();
    h.run_for(Duration::from_millis(500));
    let t = h.poller.telemetry();
    let positions = t
        .history
        .since(seq)
        .filter(|s| matches!(s.signal, Signal::Position(_)))
        .count();
    // 500 ms at 20 ms = 25 rounds; allow for scheduling jitter on CI machines.
    assert!(
        (15..=27).contains(&positions),
        "{positions} position samples"
    );
    assert_eq!(t.missed_responses, 0, "{:?}", t.last_failure);
    assert!(!h.poller.is_comm_lost());
    assert_eq!(t.enabled.map(|s| s.value), Some(false));
}

#[test]
fn stall_from_fault_injection_is_shown_and_released() {
    let mut h = Harness::connect(PollConfig::from_millis(20, 1000));
    assert!(h.run_until(Duration::from_secs(2), |h| {
        h.poller.telemetry().stalled.is_some_and(|s| !s.value)
    }));

    let tripped = Instant::now();
    h.sim
        .with_motor(MOTOR, |m| m.trigger_stall_protection())
        .expect("motor exists");
    assert!(h.run_until(Duration::from_secs(2), |h| h.stalled_after(tripped, true)));

    // What the "Release protection" button does.
    let released = Instant::now();
    h.send(Command::ReleaseStall);
    h.poller.refresh_now(released);
    assert!(h.run_until(Duration::from_secs(2), |h| h.stalled_after(released, false)));
    assert!(!h.sim.state(MOTOR).expect("motor").stalled);
}

#[test]
fn muted_motor_after_motion_command_gets_emergency_stop() {
    let mut h = Harness::connect(PollConfig::from_millis(20, 300));
    h.send(Command::Enable(true));
    h.send(Command::SpeedMode {
        dir: Direction::Ccw,
        speed: 300,
        acc: 0,
        run_time: None,
    });
    assert!(h.run_until(Duration::from_secs(2), |h| {
        h.poller.telemetry().speed_rpm.is_some_and(|s| s.value > 0)
    }));
    assert!(h.poller.telemetry().is_running());
    assert_eq!(h.emergency_stops, 0);

    h.sim.set_mute(MOTOR, true);
    assert!(h.run_until(Duration::from_secs(3), |h| h.poller.is_comm_lost()));
    assert_eq!(h.emergency_stops, 1);
    // The stop reached the motor (only its answers are muted).
    assert!(h.run_until(Duration::from_secs(1), |h| {
        h.sim.state(MOTOR).is_some_and(|s| s.speed_rpm == 0.0)
    }));
    h.run_for(Duration::from_millis(500));
    assert_eq!(h.emergency_stops, 1, "one stop per episode");
    assert!(h.poller.telemetry().missed_responses > 0);

    h.sim.set_mute(MOTOR, false);
    assert!(h.run_until(Duration::from_secs(2), |h| !h.poller.is_comm_lost()));
    assert!(!h.poller.motion_since_response());
}
