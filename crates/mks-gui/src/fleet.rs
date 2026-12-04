//! Multi-motor support (#17): the watched motors, their polling under a request budget
//! and the targets of the global emergency stop.
//!
//! # Watched motors
//!
//! The *watched* motors are the selected motor (`Settings::motor_id`) plus the motors the
//! user added to the motor list (`Settings::watched_motors`, persisted; at most
//! [`MAX_WATCHED`]). Every watched motor is polled and shown in the motor list of the
//! status panel and can be plotted on the Charts tab. Selecting another motor does not
//! reset the telemetry of a watched motor.
//!
//! # Polling budget
//!
//! [`MultiPoller`] keeps one [`Poller`] per watched motor. A *round* is the same set of
//! up to five read requests the single-motor poller sends (see [`crate::telemetry`]).
//!
//! * The **selected** motor gets a round every poll interval (as before, 10–500 ms).
//! * The **other** watched motors share one *background slot*: at most one background
//!   round per poll interval, given round-robin to the next motor that is due. Each of
//!   them is polled at most every [`background_interval`] (4 × the poll interval, at
//!   least 200 ms).
//!
//! So at most two rounds (10 request frames) are sent per poll interval, however many
//! motors are watched. A background motor is polled every
//! `max(background_interval, (number of background motors) × poll interval)`; e.g. with a
//! 100 ms interval and three other motors, each of them every 400 ms.
//!
//! # Communication loss
//!
//! Every motor has its own communication-timeout rule (see [`crate::telemetry`]). When a
//! watched motor that may be moving stops responding, [`MultiPoller::take_emergency_stops`]
//! reports it and the application stops **all** watched motors (and the motors of a
//! running sequence), not only the silent one: in a multi-axis setup the other axes
//! usually must not keep moving on their own. Background motors are polled less often,
//! so their loss is detected later (at least three failed rounds, i.e. up to
//! `comm timeout + 3 × background period`).
//!
//! # Global STOP
//!
//! [`emergency_stop_ids`]: the global STOP / `Esc` (and the communication-loss stop) send
//! the emergency stop `F7H` to every target **individually** (each motor answers, so a
//! motor that did not stop shows up in the CAN log), followed by one `F7H` to the
//! **broadcast ID 0**. The manual defines ID 0 as broadcast: every motor executes the
//! command but none answers. The broadcast also stops motors that are on the bus but not
//! watched (e.g. started by an earlier session). Disconnecting only stops the targets
//! individually (no broadcast).

use std::collections::BTreeMap;
use std::time::{Duration, Instant};

use crate::settings::MAX_MOTOR_ID;
use crate::telemetry::{MotorTelemetry, PollConfig, Poller, RequestSink};
use crate::worker::WorkerEvent;

/// CAN ID 0: commands are executed by every motor and never answered (manual).
pub const BROADCAST_ID: u16 = 0;
/// Most motors in the watch list (including the selected motor).
pub const MAX_WATCHED: usize = 16;
/// A background motor is polled at most every `BACKGROUND_FACTOR` poll intervals.
pub const BACKGROUND_FACTOR: u32 = 4;
/// … and at most every this long.
pub const MIN_BACKGROUND_INTERVAL: Duration = Duration::from_millis(200);

/// Shortest period between two rounds of one background motor.
pub fn background_interval(config: &PollConfig) -> Duration {
    (config.interval * BACKGROUND_FACTOR).max(MIN_BACKGROUND_INTERVAL)
}

/// The watched motors: `selected` first, then `others` in their order, without
/// duplicates and invalid IDs, at most [`MAX_WATCHED`].
pub fn watched_ids(selected: u16, others: &[u16]) -> Vec<u16> {
    let mut ids = vec![selected];
    for &id in others {
        if ids.len() >= MAX_WATCHED {
            break;
        }
        if (1..=MAX_MOTOR_ID).contains(&id) && !ids.contains(&id) {
            ids.push(id);
        }
    }
    ids
}

/// Motor IDs that receive `F7H` on the global STOP: each target once, then the broadcast
/// ID 0 (see the module docs).
pub fn emergency_stop_ids(targets: &[u16]) -> Vec<u16> {
    let mut ids: Vec<u16> = Vec::with_capacity(targets.len() + 1);
    for &id in targets {
        if id != BROADCAST_ID && !ids.contains(&id) {
            ids.push(id);
        }
    }
    ids.push(BROADCAST_ID);
    ids
}

/// Polls all watched motors under a request budget (see the module docs).
///
/// Call [`MultiPoller::set_motors`] when the watch list may have changed,
/// [`MultiPoller::on_event`] for every worker event and [`MultiPoller::tick`] once per
/// frame.
#[derive(Debug)]
pub struct MultiPoller {
    selected: u16,
    pollers: BTreeMap<u16, Poller>,
    /// When the shared background slot is free again.
    next_background: Option<Instant>,
    /// The background motor served last (round-robin cursor).
    last_background: Option<u16>,
    /// Background rounds sent (for tests and the status panel).
    background_rounds: u64,
    /// The selection changed: poll the newly selected motor at the next tick.
    refresh_selected: bool,
}

impl Default for MultiPoller {
    fn default() -> Self {
        Self::new(1)
    }
}

impl MultiPoller {
    /// A paused poller watching only `selected`.
    pub fn new(selected: u16) -> Self {
        let mut pollers = BTreeMap::new();
        pollers.insert(selected, Poller::new(selected));
        Self {
            selected,
            pollers,
            next_background: None,
            last_background: None,
            background_rounds: 0,
            refresh_selected: false,
        }
    }

    /// Sets the selected motor and the other watched motors. Pollers of new motors are
    /// created (they start on the next tick), those of motors no longer watched are
    /// dropped; the others keep their telemetry.
    pub fn set_motors(&mut self, selected: u16, others: &[u16]) {
        let ids = watched_ids(selected, others);
        if selected != self.selected {
            self.selected = selected;
            self.refresh_selected = true;
        }
        self.pollers.retain(|id, _| ids.contains(id));
        for id in ids {
            self.pollers.entry(id).or_insert_with(|| Poller::new(id));
        }
    }

    /// The selected motor.
    pub fn selected(&self) -> u16 {
        self.selected
    }

    /// The watched motor IDs, ascending.
    pub fn ids(&self) -> impl Iterator<Item = u16> + '_ {
        self.pollers.keys().copied()
    }

    /// The poller of a watched motor.
    pub fn get(&self, id: u16) -> Option<&Poller> {
        self.pollers.get(&id)
    }

    /// All pollers, by ascending motor ID.
    pub fn iter(&self) -> impl Iterator<Item = &Poller> + '_ {
        self.pollers.values()
    }

    /// The telemetry of all watched motors, by ascending motor ID.
    pub fn telemetries(&self) -> impl Iterator<Item = &MotorTelemetry> + '_ {
        self.pollers.values().map(Poller::telemetry)
    }

    fn selected_poller(&self) -> &Poller {
        self.pollers
            .get(&self.selected)
            .expect("the selected motor always has a poller")
    }

    /// The telemetry of the selected motor.
    pub fn telemetry(&self) -> &MotorTelemetry {
        self.selected_poller().telemetry()
    }

    /// Mutable telemetry of the selected motor (Configuration tab: microstep).
    pub fn telemetry_mut(&mut self) -> &mut MotorTelemetry {
        self.pollers
            .get_mut(&self.selected)
            .expect("the selected motor always has a poller")
            .telemetry_mut()
    }

    /// `true` while the selected motor is considered not responding.
    pub fn is_comm_lost(&self) -> bool {
        self.selected_poller().is_comm_lost()
    }

    /// `true` if a motion command was sent to the selected motor since its last good
    /// response.
    pub fn motion_since_response(&self) -> bool {
        self.selected_poller().motion_since_response()
    }

    /// Watched motors currently considered not responding.
    pub fn lost_motors(&self) -> Vec<u16> {
        self.pollers
            .iter()
            .filter(|(_, p)| p.is_comm_lost())
            .map(|(id, _)| *id)
            .collect()
    }

    /// Number of background rounds sent so far.
    pub fn background_rounds(&self) -> u64 {
        self.background_rounds
    }

    /// Requests a round of the selected motor at the next tick.
    pub fn refresh_now(&mut self, now: Instant) {
        if let Some(p) = self.pollers.get_mut(&self.selected) {
            p.refresh_now(now);
        }
    }

    /// Motors whose communication-timeout rule demanded an emergency stop since the last
    /// call (each episode is reported once).
    pub fn take_emergency_stops(&mut self) -> Vec<u16> {
        self.pollers
            .iter_mut()
            .filter_map(|(id, p)| p.take_emergency_stop().then_some(*id))
            .collect()
    }

    /// When the next round may be due (for scheduling a repaint), `None` while paused.
    pub fn next_round(&self) -> Option<Instant> {
        let selected = self.selected_poller().next_round();
        let background = self
            .pollers
            .iter()
            .filter(|(id, _)| **id != self.selected)
            .filter_map(|(_, p)| p.next_round())
            .min()
            .map(|t| self.next_background.map_or(t, |slot| t.max(slot)));
        match (selected, background) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        }
    }

    /// Forwards a worker event to every poller (responses are matched by request ID).
    pub fn on_event(&mut self, event: &WorkerEvent, now: Instant) {
        for p in self.pollers.values_mut() {
            p.on_event(event, now);
        }
    }

    /// Advances all pollers and sends the rounds that are due within the budget.
    pub fn tick(
        &mut self,
        now: Instant,
        connected: bool,
        config: &PollConfig,
        sink: &mut impl RequestSink,
    ) {
        for (&id, p) in &mut self.pollers {
            p.prepare(now, connected, id, config);
        }
        if !connected {
            self.next_background = None;
            return;
        }
        if let Some(p) = self.pollers.get_mut(&self.selected) {
            if std::mem::take(&mut self.refresh_selected) {
                p.refresh_now(now);
            }
            if p.is_due(now) {
                p.send_round(now, config.interval, sink);
            }
        }
        if self.next_background.is_some_and(|t| now < t) {
            return;
        }
        let Some(id) = self.next_background_motor(now) else {
            return;
        };
        if let Some(p) = self.pollers.get_mut(&id) {
            p.send_round(now, background_interval(config), sink);
            self.last_background = Some(id);
            self.background_rounds += 1;
            self.next_background = Some(now + config.interval);
        }
    }

    /// The next due background motor after the round-robin cursor.
    fn next_background_motor(&self, now: Instant) -> Option<u16> {
        let due =
            |id: &u16| *id != self.selected && self.pollers.get(id).is_some_and(|p| p.is_due(now));
        let after = self.last_background.unwrap_or(0);
        self.pollers
            .keys()
            .copied()
            .filter(|id| *id > after)
            .find(|id| due(id))
            .or_else(|| self.pollers.keys().copied().find(|id| due(id)))
    }
}

#[cfg(test)]
mod tests {
    use can_transport::Frame;
    use mks_protocol::{Command, Direction, MotorStatus};

    use super::*;
    use crate::worker::{RequestError, RequestId};

    /// Records requests instead of sending them.
    #[derive(Debug, Default)]
    struct FakeSink {
        next: RequestId,
        sent: Vec<(RequestId, u16, Command)>,
    }

    impl RequestSink for FakeSink {
        fn request(&mut self, id: u16, command: Command, _timeout: Duration) -> RequestId {
            self.next += 1;
            self.sent.push((self.next, id, command));
            self.next
        }
    }

    fn at(t0: Instant, ms: u64) -> Instant {
        t0 + Duration::from_millis(ms)
    }

    /// Answer of a healthy motor reporting `status`.
    fn answer(id: u16, command: &Command, status: MotorStatus) -> Frame {
        let data: &[u8] = match command {
            Command::ReadEncoderAddition => &[0x31, 0, 0, 0, 0, 0x40, 0x00],
            Command::ReadSpeed => &[0x32, 0x00, 0x78],
            Command::ReadAngleError => &[0x39, 0, 0, 0, 0x8E],
            Command::ReadMotorStatus => &[0xF1, status.as_byte()],
            Command::ReadEnable => &[0x3A, 0x01],
            Command::ReadStall => &[0x3E, 0x00],
            Command::ReadIo => &[0x34, 0x00],
            other => panic!("unexpected request {other:?}"),
        };
        Frame::with_crc(id, data).expect("frame")
    }

    /// Answers every request sent so far, except those to motors in `silent` (they time
    /// out).
    fn respond(mp: &mut MultiPoller, sink: &mut FakeSink, now: Instant, silent: &[u16]) {
        for (request_id, id, command) in std::mem::take(&mut sink.sent) {
            let result = if silent.contains(&id) {
                Err(RequestError::Timeout)
            } else {
                Ok(answer(id, &command, MotorStatus::FullSpeed))
            };
            mp.on_event(&WorkerEvent::Response { request_id, result }, now);
        }
    }

    /// Rounds (counted by their position request) per motor while ticking every 10 ms
    /// for `ms` and answering everything at once.
    fn run(mp: &mut MultiPoller, config: &PollConfig, t0: Instant, ms: u64) -> Vec<(u16, u32)> {
        let mut sink = FakeSink::default();
        let mut rounds: BTreeMap<u16, u32> = BTreeMap::new();
        let mut per_interval: BTreeMap<u64, u32> = BTreeMap::new();
        let interval = config.interval.as_millis() as u64;
        for t in (0..ms).step_by(10) {
            mp.tick(at(t0, t), true, config, &mut sink);
            for (_, id, command) in &sink.sent {
                if *command == Command::ReadEncoderAddition {
                    *rounds.entry(*id).or_default() += 1;
                    *per_interval.entry(t / interval).or_default() += 1;
                }
            }
            respond(mp, &mut sink, at(t0, t + 1), &[]);
        }
        assert!(
            per_interval.values().all(|n| *n <= 2),
            "at most two rounds per interval: {per_interval:?}"
        );
        rounds.into_iter().collect()
    }

    #[test]
    fn watched_ids_put_the_selected_motor_first() {
        assert_eq!(watched_ids(3, &[1, 3, 0, 2, 1, 5000]), vec![3, 1, 2]);
        let many: Vec<u16> = (1..=40).collect();
        assert_eq!(watched_ids(1, &many).len(), MAX_WATCHED);
    }

    #[test]
    fn stop_ids_are_individual_then_broadcast() {
        assert_eq!(emergency_stop_ids(&[2, 1, 2, 0]), vec![2, 1, 0]);
        assert_eq!(emergency_stop_ids(&[]), vec![0]);
    }

    #[test]
    fn single_motor_is_polled_like_before() {
        let t0 = Instant::now();
        let mut mp = MultiPoller::new(1);
        let config = PollConfig::default();
        let rounds = run(&mut mp, &config, t0, 1000);
        assert_eq!(rounds, vec![(1, 10)]);
        assert_eq!(mp.background_rounds(), 0);
    }

    #[test]
    fn background_motors_share_one_slot_round_robin() {
        let t0 = Instant::now();
        let mut mp = MultiPoller::new(1);
        mp.set_motors(1, &[2, 3, 4, 5, 6]);
        let config = PollConfig::default(); // 100 ms
        let rounds = run(&mut mp, &config, t0, 2000);
        let get = |id| rounds.iter().find(|r| r.0 == id).map_or(0, |r| r.1);
        // Selected: every 100 ms.
        assert_eq!(get(1), 20);
        // Five background motors share one round per 100 ms: each every 500 ms.
        for id in 2..=6 {
            assert_eq!(get(id), 4, "motor {id}: {rounds:?}");
        }
        assert_eq!(mp.background_rounds(), 20);
    }

    #[test]
    fn background_rate_is_capped_with_few_motors() {
        let t0 = Instant::now();
        let mut mp = MultiPoller::new(1);
        mp.set_motors(1, &[2]);
        let config = PollConfig::default();
        assert_eq!(background_interval(&config), Duration::from_millis(400));
        let rounds = run(&mut mp, &config, t0, 2000);
        assert_eq!(rounds, vec![(1, 20), (2, 5)]);
        // Fast polling: still at least 200 ms between background rounds.
        let fast = PollConfig::from_millis(10, 1000);
        assert_eq!(background_interval(&fast), MIN_BACKGROUND_INTERVAL);
    }

    #[test]
    fn switching_the_selected_motor_keeps_telemetry() {
        let t0 = Instant::now();
        let mut mp = MultiPoller::new(1);
        mp.set_motors(1, &[2]);
        let config = PollConfig::default();
        run(&mut mp, &config, t0, 1000);
        let before = mp.get(2).expect("watched").telemetry().requests_sent;
        assert!(before > 0);
        assert!(mp.get(2).expect("watched").telemetry().position.is_some());
        mp.set_motors(2, &[1]);
        assert_eq!(mp.telemetry().motor_id, 2);
        assert_eq!(mp.telemetry().requests_sent, before, "not reset");
        // Now motor 2 is polled every interval and motor 1 in the background.
        let rounds = run(&mut mp, &config, at(t0, 1000), 1000);
        assert_eq!(rounds, vec![(1, 3), (2, 10)]);
        // Unwatching drops the poller.
        mp.set_motors(2, &[]);
        assert_eq!(mp.ids().collect::<Vec<_>>(), vec![2]);
    }

    fn motion_frame(id: u16) -> WorkerEvent {
        let frame = Command::SpeedMode {
            dir: Direction::Cw,
            speed: 100,
            acc: 2,
            run_time: None,
        }
        .encode(id)
        .expect("valid");
        WorkerEvent::FrameTx {
            frame,
            timestamp: Instant::now(),
        }
    }

    #[test]
    fn comm_loss_is_per_motor() {
        let t0 = Instant::now();
        let mut mp = MultiPoller::new(1);
        mp.set_motors(1, &[2]);
        let config = PollConfig::default();
        let mut sink = FakeSink::default();
        // Both answer once; motor 2 then receives a motion command and falls silent.
        mp.tick(t0, true, &config, &mut sink);
        respond(&mut mp, &mut sink, at(t0, 1), &[]);
        mp.on_event(&motion_frame(2), at(t0, 2));
        let mut stops = Vec::new();
        let mut lost_at = None;
        for t in (10..4000).step_by(10) {
            mp.tick(at(t0, t), true, &config, &mut sink);
            respond(&mut mp, &mut sink, at(t0, t + 1), &[2]);
            let s = mp.take_emergency_stops();
            if !s.is_empty() && lost_at.is_none() {
                lost_at = Some(t);
            }
            stops.extend(s);
        }
        assert_eq!(stops, vec![2], "one stop, for motor 2 only");
        assert_eq!(mp.lost_motors(), vec![2]);
        assert!(!mp.is_comm_lost(), "the selected motor is fine");
        // Comm timeout 1000 ms, three failed background rounds 400 ms apart.
        let lost_at = lost_at.expect("lost");
        assert!((1000..=2000).contains(&lost_at), "{lost_at}");
    }

    #[test]
    fn silent_idle_background_motor_does_not_stop() {
        let t0 = Instant::now();
        let mut mp = MultiPoller::new(1);
        mp.set_motors(1, &[2]);
        let config = PollConfig::default();
        let mut sink = FakeSink::default();
        for t in (0..4000).step_by(10) {
            mp.tick(at(t0, t), true, &config, &mut sink);
            respond(&mut mp, &mut sink, at(t0, t + 1), &[2]);
            assert!(mp.take_emergency_stops().is_empty());
        }
        assert_eq!(mp.lost_motors(), vec![2]);
    }

    #[test]
    fn paused_while_disconnected() {
        let t0 = Instant::now();
        let mut mp = MultiPoller::new(1);
        mp.set_motors(1, &[2, 3]);
        let mut sink = FakeSink::default();
        mp.tick(t0, false, &PollConfig::default(), &mut sink);
        assert!(sink.sent.is_empty());
        assert_eq!(mp.next_round(), None);
        mp.tick(t0, true, &PollConfig::default(), &mut sink);
        assert!(mp.next_round().is_some());
    }
}
