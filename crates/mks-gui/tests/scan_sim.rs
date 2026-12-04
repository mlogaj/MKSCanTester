//! Bus scan (#7) end to end: the real worker thread, the [`Scanner`] and simulated
//! SERVO57D motors on a virtual bus (no egui involved).

use std::time::{Duration, Instant};

use can_transport::{Bitrate, CanTransport, TransportError};
use mks_gui::connection::{ConnectionSettings, Interface};
use mks_gui::scan::{Detail, ScanConfig, ScanState, Scanner};
use mks_gui::worker::{TransportOpener, WorkerCommand, WorkerEvent, WorkerHandle};
use mks_protocol::WorkMode;
use mks_sim::{SimHandle, Simulator};

/// Plays the role of `App`: forwards worker events to the scanner and ticks it.
struct Harness {
    worker: WorkerHandle,
    scanner: Scanner,
    connected: bool,
    sim: SimHandle,
    _simulator: Simulator,
}

impl Harness {
    fn connect(ids: &[u16]) -> Self {
        let (simulator, endpoint) = mks_sim::connect(ids.iter().copied());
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
            scanner: Scanner::default(),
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
            self.scanner.on_event(event, now);
        }
        self.scanner.tick(now, &mut self.worker);
    }

    fn run_until(&mut self, timeout: Duration, pred: impl Fn(&Self) -> bool) -> bool {
        let deadline = Instant::now() + timeout;
        while Instant::now() < deadline {
            self.step();
            if pred(self) {
                return true;
            }
            std::thread::sleep(Duration::from_millis(1));
        }
        false
    }

    fn start(&mut self, config: ScanConfig) {
        self.scanner.start(config, Instant::now(), &mut self.worker);
    }

    /// Runs the scan to its end and returns how long it took.
    fn scan(&mut self, config: ScanConfig) -> Duration {
        let started = Instant::now();
        self.start(config);
        assert!(
            self.run_until(Duration::from_secs(10), |h| !h.scanner.is_running()),
            "scan did not finish"
        );
        started.elapsed()
    }
}

fn range(from: u16, to: u16) -> ScanConfig {
    ScanConfig {
        from,
        to,
        ..ScanConfig::default()
    }
}

#[test]
fn finds_motors_1_and_2_within_two_seconds() {
    let mut h = Harness::connect(&[1, 2]);
    let elapsed = h.scan(ScanConfig::default());
    assert_eq!(h.scanner.state(), &ScanState::Finished);
    assert_eq!(h.scanner.found_ids(), [1, 2]);
    assert!(elapsed < Duration::from_secs(2), "scan took {elapsed:?}");
    assert_eq!(h.scanner.probed(), (16, 16));

    for motor in h.scanner.found() {
        let version = motor.version.as_ref().expect("valid version");
        assert_eq!(version.hardware_name(), Some("S57D_CAN"));
        assert!(matches!(motor.work_mode, Detail::Known(_)), "{motor:?}");
        assert_eq!(motor.enabled, Detail::Known(false));
        assert!(motor.calibrated().is_some());
    }
    let expected_mode = h.sim.with_motor(1, |m| m.params().work_mode);
    assert_eq!(
        h.scanner
            .motor(1)
            .and_then(|m| m.work_mode.known().copied()),
        expected_mode
    );
}

#[test]
fn finds_motors_1_and_3() {
    let mut h = Harness::connect(&[1, 3]);
    h.scan(range(1, 16));
    assert_eq!(h.scanner.found_ids(), [1, 3]);
}

#[test]
fn muted_motor_is_not_listed() {
    let mut h = Harness::connect(&[1, 2, 5]);
    assert!(h.sim.set_mute(2, true));
    h.scan(range(1, 16));
    assert_eq!(h.scanner.found_ids(), [1, 5]);
}

#[test]
fn nothing_found_on_empty_range() {
    let mut h = Harness::connect(&[1, 2]);
    h.scan(range(100, 120));
    assert_eq!(h.scanner.state(), &ScanState::Finished);
    assert_eq!(h.scanner.found().count(), 0);
}

#[test]
fn cancel_stops_the_scan() {
    let mut h = Harness::connect(&[1, 2]);
    // Whole range: would take tens of seconds.
    h.start(ScanConfig {
        from: 1,
        to: 0x7FF,
        batch_size: 4,
        timeout_ms: 200,
    });
    assert!(h.run_until(Duration::from_secs(2), |h| h.scanner.found().count() == 2));
    h.scanner.cancel(Instant::now());
    assert_eq!(h.scanner.state(), &ScanState::Cancelled);
    let (done, total) = h.scanner.probed();
    assert!(done < total);
    // Late answers are ignored and nothing more is sent.
    h.run_until(Duration::from_millis(300), |_| false);
    assert_eq!(h.scanner.state(), &ScanState::Cancelled);
    assert_eq!(h.scanner.probed().0, done);
    assert_eq!(h.scanner.found_ids(), [1, 2]);
}

#[test]
fn work_mode_is_read() {
    let mut h = Harness::connect(&[4]);
    h.sim
        .with_motor(4, |m| m.params_mut().work_mode = WorkMode::CrClose)
        .expect("motor 4");
    h.scan(range(1, 8));
    let motor = h.scanner.motor(4).expect("found");
    assert_eq!(motor.work_mode, Detail::Known(WorkMode::CrClose));
}
