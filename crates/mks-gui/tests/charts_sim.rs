//! CSV recording of the Charts tab (#15) end to end: the real worker thread, the
//! [`Poller`] and the simulated SERVO57D. The tab is never shown – only `update` runs, as
//! for a hidden tab – so this also checks that recording does not depend on the tab's UI.

use std::time::{Duration, Instant};

use can_transport::{Bitrate, CanTransport, TransportError};
use mks_gui::connection::{ConnectionSettings, Interface};
use mks_gui::telemetry::{PollConfig, Poller};
use mks_gui::ui::tabs::charts::ChartsTab;
use mks_gui::worker::{TransportOpener, WorkerCommand, WorkerEvent, WorkerHandle};
use mks_protocol::{Command, Direction};

const MOTOR: u16 = 1;

struct Harness {
    worker: WorkerHandle,
    poller: Poller,
    config: PollConfig,
    connected: bool,
    charts: ChartsTab,
    _simulator: mks_sim::Simulator,
}

impl Harness {
    fn connect(config: PollConfig) -> Self {
        let (simulator, endpoint) = mks_sim::connect([MOTOR]);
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
            charts: ChartsTab::default(),
            _simulator: simulator,
        };
        assert!(h.run_until(Duration::from_secs(2), |h| h.connected));
        h
    }

    /// One application frame: events, poller tick, charts update.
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
        self.charts.update(self.poller.telemetry(), None);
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
}

#[test]
fn speed_mode_run_is_recorded_with_increasing_positions() {
    let mut h = Harness::connect(PollConfig::from_millis(10, 1000));
    h.worker.send(WorkerCommand::Send {
        id: MOTOR,
        command: Command::Enable(true),
    });
    h.worker.send(WorkerCommand::Send {
        id: MOTOR,
        command: Command::SpeedMode {
            dir: Direction::Ccw,
            speed: 300,
            acc: 0,
            run_time: None,
        },
    });
    assert!(h.run_until(Duration::from_secs(2), |h| {
        h.poller.telemetry().speed_rpm.is_some_and(|s| s.value > 0)
    }));

    let stamp = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0, |d| d.as_nanos());
    let path =
        std::env::temp_dir().join(format!("mks-charts-sim-{}-{stamp}.csv", std::process::id()));
    let telemetry = h.poller.telemetry().clone();
    h.charts.start_recording(path.clone(), &telemetry);
    assert!(h.charts.is_recording());
    let _ = h.run_until(Duration::from_millis(1000), |_| false);
    h.charts.stop_recording();
    assert!(!h.charts.is_recording());

    let text = std::fs::read_to_string(&path).expect("recording written");
    let _ = std::fs::remove_file(&path);
    let mut lines = text.split("\r\n");
    assert_eq!(
        lines.next(),
        Some("time_s,position_counts,position_deg,speed_rpm,angle_error_deg")
    );
    let rows: Vec<Vec<&str>> = lines
        .filter(|l| !l.is_empty())
        .map(|l| l.split(',').collect())
        .collect();
    // 1 s at 10 ms; generous bounds for scheduling jitter.
    assert!((40..=110).contains(&rows.len()), "{} rows", rows.len());
    assert!(rows.iter().all(|r| r.len() == 5), "5 columns per row");

    let times: Vec<f64> = rows.iter().map(|r| r[0].parse().expect("time")).collect();
    assert!(times.windows(2).all(|w| w[0] <= w[1]), "time increases");
    let positions: Vec<i64> = rows.iter().filter_map(|r| r[1].parse().ok()).collect();
    assert!(positions.len() >= rows.len() - 2, "positions present");
    assert!(
        positions.windows(2).all(|w| w[0] <= w[1]),
        "positions increase: {positions:?}"
    );
    assert!(positions.last() > positions.first(), "{positions:?}");
    // 300 rpm for about 1 s = 5 revolutions = 1800 deg.
    let deg = |r: &Vec<&str>| r[2].parse::<f64>().ok();
    let travelled =
        rows.last().and_then(deg).unwrap_or(0.0) - rows[0..].iter().find_map(deg).unwrap_or(0.0);
    assert!((900.0..2700.0).contains(&travelled), "{travelled} deg");
    assert!(
        rows.iter()
            .filter_map(|r| r[3].parse::<i32>().ok())
            .all(|s| s > 0),
        "CCW speed is positive"
    );
}
