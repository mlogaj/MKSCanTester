//! Multi-motor support (#17) end to end against two simulated motors (IDs 1 and 2): the
//! real worker thread, the [`MultiPoller`], the Charts tab caches (never shown, only
//! updated as for a hidden tab), the global STOP targets and a synchronized two-motor
//! sequence.
//!
//! Acceptance criterion of #17: two simulated motors can be controlled and charted
//! simultaneously.

use std::time::{Duration, Instant};

use can_transport::{Bitrate, CanTransport, TransportError};
use mks_gui::connection::{ConnectionSettings, Interface};
use mks_gui::fleet::{self, MultiPoller};
use mks_gui::motion::SpeedLimit;
use mks_gui::sequence::{self, CompileContext, Player, PlayerState};
use mks_gui::telemetry::PollConfig;
use mks_gui::ui::tabs::charts::ChartsTab;
use mks_gui::worker::{TransportOpener, WorkerCommand, WorkerEvent, WorkerHandle};
use mks_protocol::{Command, Direction, Microstep};
use mks_sim::{MotorState, SimHandle, Simulator};

const SELECTED: u16 = 1;
const OTHER: u16 = 2;
const TIME_SCALE: f64 = 0.05;

/// Plays the role of `App`: poller of both motors, charts, sequence player.
struct Harness {
    worker: WorkerHandle,
    poller: MultiPoller,
    config: PollConfig,
    charts: ChartsTab,
    player: Option<Player>,
    connected: bool,
    /// Transmitted frames: (time, CAN ID, command).
    tx: Vec<(Instant, u16, Command)>,
    sim: SimHandle,
    _simulator: Simulator,
}

impl Harness {
    fn connect() -> Self {
        let (simulator, endpoint) = mks_sim::connect([SELECTED, OTHER]);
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
        let mut poller = MultiPoller::new(SELECTED);
        poller.set_motors(SELECTED, &[OTHER]);
        let mut h = Self {
            worker,
            poller,
            config: PollConfig::default(),
            charts: ChartsTab::default(),
            player: None,
            connected: false,
            tx: Vec::new(),
            sim,
            _simulator: simulator,
        };
        assert!(h.run_until(Duration::from_secs(2), |h| h.connected));
        h
    }

    fn state(&self, id: u16) -> MotorState {
        self.sim.state(id).expect("motor exists")
    }

    /// One application frame: events, poller, charts, player.
    fn step(&mut self) {
        let events: Vec<WorkerEvent> = self.worker.poll_events().collect();
        let now = Instant::now();
        for event in &events {
            match event {
                WorkerEvent::Connected(_) => self.connected = true,
                WorkerEvent::Disconnected { .. } => self.connected = false,
                WorkerEvent::FrameTx { frame, .. } => {
                    if let Ok(c) = Command::decode(frame) {
                        self.tx.push((now, frame.id(), c));
                    }
                }
                _ => {}
            }
            self.poller.on_event(event, now);
            if let Some(p) = self.player.as_mut() {
                p.on_event(event, now);
            }
        }
        self.poller
            .tick(now, self.connected, &self.config, &mut self.worker);
        assert!(
            self.poller.take_emergency_stops().is_empty(),
            "no motor may be lost"
        );
        let fleet: Vec<_> = self.poller.telemetries().collect();
        self.charts
            .update_fleet(&fleet, self.poller.telemetry(), None);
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

    fn send(&self, id: u16, command: Command) {
        self.worker.send(WorkerCommand::Send { id, command });
    }

    /// Both motors enabled and in speed mode (opposite directions).
    fn run_both(&mut self) {
        for (id, dir) in [(SELECTED, Direction::Cw), (OTHER, Direction::Ccw)] {
            self.send(id, Command::Enable(true));
            self.send(
                id,
                Command::SpeedMode {
                    dir,
                    speed: 120 * id,
                    acc: 240,
                    run_time: None,
                },
            );
        }
        assert!(self.run_until(Duration::from_secs(3), |h| {
            [SELECTED, OTHER].iter().all(|&id| {
                h.poller
                    .get(id)
                    .and_then(|p| p.telemetry().speed_rpm)
                    .is_some_and(|s| s.value.abs() > 100)
            })
        }));
    }
}

#[test]
fn two_motors_are_polled_and_charted_simultaneously() {
    let mut h = Harness::connect();
    h.run_both();
    // Keep collecting for a while.
    h.run_until(Duration::from_millis(600), |_| false);
    for id in [SELECTED, OTHER] {
        let t = h.poller.get(id).expect("watched").telemetry();
        assert!(t.position.is_some(), "motor {id}");
        assert!(
            t.missed_responses * 10 <= t.requests_sent,
            "motor {id}: {:?}",
            t.last_failure
        );
        let cache = h.charts.motor_cache(id).expect("charted");
        assert!(
            cache.speed().len() >= 3,
            "motor {id}: {}",
            cache.speed().len()
        );
        assert!(cache.position().len() >= 3);
    }
    // Opposite directions show up in the charts of the two motors.
    let last = |id| {
        h.charts
            .motor_cache(id)
            .and_then(|c| c.speed().last())
            .map(|p| p.y)
            .expect("speed")
    };
    assert!(last(SELECTED) * last(OTHER) < 0.0);
    assert_eq!(h.charts.plotted(), vec![SELECTED, OTHER]);
    // The selected motor is polled more often than the background motor.
    let sel = h.poller.telemetry().requests_sent;
    let other = h
        .poller
        .get(OTHER)
        .expect("watched")
        .telemetry()
        .requests_sent;
    assert!(sel > other, "{sel} vs {other}");

    // Switching the selection keeps both telemetries and both chart caches.
    let before = h.charts.motor_cache(OTHER).map(|c| c.speed().len());
    h.poller.set_motors(OTHER, &[SELECTED]);
    h.step();
    assert_eq!(h.poller.telemetry().motor_id, OTHER);
    assert!(h.poller.telemetry().speed_rpm.is_some(), "not reset");
    assert!(h.charts.motor_cache(OTHER).map(|c| c.speed().len()) >= before);
    assert!(h.charts.motor_cache(SELECTED).is_some());
}

#[test]
fn global_stop_stops_both_motors() {
    let mut h = Harness::connect();
    h.run_both();
    let stopped_at = Instant::now();
    // What `App::emergency_stop` does.
    for id in fleet::emergency_stop_ids(&[SELECTED, OTHER]) {
        h.worker.send(WorkerCommand::EmergencyStop { id });
    }
    assert!(h.run_until(Duration::from_secs(2), |h| {
        h.state(SELECTED).speed_rpm == 0.0 && h.state(OTHER).speed_rpm == 0.0
    }));
    let stops: Vec<u16> =
        h.tx.iter()
            .filter(|(t, _, c)| *t >= stopped_at && matches!(c, Command::EmergencyStop { .. }))
            .map(|(_, id, _)| *id)
            .collect();
    assert_eq!(stops, vec![SELECTED, OTHER, fleet::BROADCAST_ID]);
}

#[test]
fn broadcast_stop_alone_stops_both_motors() {
    let mut h = Harness::connect();
    h.run_both();
    h.worker.send(WorkerCommand::EmergencyStop {
        id: fleet::BROADCAST_ID,
    });
    assert!(h.run_until(Duration::from_secs(2), |h| {
        h.state(SELECTED).speed_rpm == 0.0 && h.state(OTHER).speed_rpm == 0.0
    }));
}

#[test]
fn synchronized_two_motor_sequence_runs() {
    let mut h = Harness::connect();
    let start = [h.state(SELECTED).position, h.state(OTHER).position];
    let program = sequence::compile(
        sequence::builtin("two_motors").expect("built-in").source,
        &CompileContext {
            default_motor: SELECTED,
            microstep: Microstep::DEFAULT,
            limit: SpeedLimit::new(1000),
        },
    )
    .expect("valid");
    assert_eq!(program.motors, vec![SELECTED, OTHER]);
    let mut player = Player::new(program);
    player.set_time_scale(TIME_SCALE);
    player.start(Instant::now());
    h.player = Some(player);

    // During the first synchronized move both motors run at the same time, mirrored.
    assert!(h.run_until(Duration::from_secs(5), |h| {
        h.state(SELECTED).speed_rpm > 100.0 && h.state(OTHER).speed_rpm < -100.0
    }));
    let done = h.run_until(Duration::from_secs(40), |h| {
        !h.player.as_ref().expect("player").is_active()
    });
    let p = h.player.as_ref().expect("player");
    let log: Vec<String> = p
        .log()
        .iter()
        .map(|e| format!("{} -> {:?}", e.label, e.result))
        .collect();
    assert!(done, "{log:#?}");
    assert_eq!(p.state(), &PlayerState::Finished, "{log:#?}");
    assert!(p.sync_armed_motors().is_empty());

    // Six synchronized starts: one 4BH broadcast each, sync mode on/off per motor.
    let count =
        |f: &dyn Fn(u16, &Command) -> bool| h.tx.iter().filter(|(_, id, c)| f(*id, c)).count();
    assert_eq!(count(&|id, c| id == 0 && *c == Command::SyncExecute), 6);
    for motor in [SELECTED, OTHER] {
        assert_eq!(
            count(&|id, c| id == motor && *c == Command::SetSyncMode(true)),
            6
        );
        assert_eq!(
            count(&|id, c| id == motor && *c == Command::SetSyncMode(false)),
            6
        );
    }
    // The 4BH broadcast comes after both moves were buffered.
    let first_sync =
        h.tx.iter()
            .position(|(_, id, c)| *id == 0 && *c == Command::SyncExecute)
            .expect("4BH");
    let moves_before = h.tx[..first_sync]
        .iter()
        .filter(|(_, _, c)| matches!(c, Command::MoveRelativeAxis { .. }))
        .count();
    assert_eq!(moves_before, 2);

    // Mirrored moves cancel out; the speed phase ran in opposite directions and stopped.
    for (i, id) in [SELECTED, OTHER].into_iter().enumerate() {
        let s = h.state(id);
        assert_eq!(s.speed_rpm, 0.0, "motor {id}");
        assert_ne!(s.position, start[i], "speed phase moved motor {id}");
    }
    let moved = [
        h.state(SELECTED).position - start[0],
        h.state(OTHER).position - start[1],
    ];
    assert!(
        moved[0].signum() * moved[1].signum() < 0,
        "opposite directions: {moved:?}"
    );
}
