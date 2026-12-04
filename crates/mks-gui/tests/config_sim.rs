//! Configuration tab engine (#13) end to end: descriptors against the simulated driver,
//! and the real worker thread + [`Configurator`] + simulated SERVO57D motors.

use std::time::{Duration, Instant, SystemTime};

use can_transport::{Bitrate, CanTransport, Frame, TransportError};
use mks_gui::config::params::{FieldKind, PARAMS, ParamId, Values};
use mks_gui::config::profile::Profile;
use mks_gui::config::{Configurator, Effect, EntryState};
use mks_gui::connection::{ConnectionSettings, Interface};
use mks_gui::telemetry::MotorTelemetry;
use mks_gui::worker::{TransportOpener, WorkerCommand, WorkerEvent, WorkerHandle};
use mks_protocol::{
    AckStatus, CanBitrate, Command, CurrentStatus, Microstep, ParamValue, Response, WorkMode,
};
use mks_sim::{MotorParams, SimHandle, SimMotor, Simulator};

// ----- descriptors against the simulated driver (no threads) ------------------------

/// Sends `cmd` to `motor` and returns the single reply.
fn exchange(motor: &mut SimMotor, cmd: Command) -> Frame {
    let frame = cmd.encode(motor.id()).expect("valid command");
    let mut replies = motor.handle_frame(&frame, Instant::now());
    assert_eq!(replies.len(), 1, "{cmd:?}: {replies:?}");
    replies.remove(0)
}

fn read(motor: &mut SimMotor, id: ParamId) -> ParamValue {
    Response::decode_param(&exchange(motor, id.read_command())).expect("decodable answer")
}

/// A different valid value: the last field is changed (keeps "respond" on).
fn other_value(id: ParamId, values: &[u32]) -> Values {
    let desc = id.desc();
    let mut v = values.to_vec();
    let last = desc.fields.len() - 1;
    let x = v[last];
    v[last] = match desc.fields[last].kind {
        FieldKind::Choice(options) => {
            let i = options.iter().position(|(o, _)| *o == x).unwrap_or(0);
            options[(i + 1) % options.len()].0
        }
        FieldKind::Number { max, .. } if x < max => x + 1,
        FieldKind::Number { .. } => x - 1,
        FieldKind::Toggle => 1 - x,
    };
    v
}

fn assert_ack(frame: &Frame, what: &str) {
    match Response::decode(frame).expect("decodable ack") {
        Response::Ack {
            status: AckStatus::Success,
            ..
        }
        | Response::Current(CurrentStatus::Saved) => {}
        other => panic!("{what}: {other}"),
    }
}

/// Every descriptor reads its value with `00H`, converts it to a set command that
/// encodes the same value, and a written value is read back unchanged.
#[test]
fn every_descriptor_round_trips_through_the_simulator() {
    for desc in &PARAMS {
        let id = desc.id;
        let mut motor = SimMotor::new(1);
        let current = match read(&mut motor, id) {
            ParamValue::Value(cmd) => {
                let values = id
                    .from_command(&cmd)
                    .unwrap_or_else(|| panic!("{}: unexpected {cmd:?}", desc.name));
                assert_eq!(id.to_command(&values), Ok(cmd), "{}", desc.name);
                values
            }
            ParamValue::Unsupported(code) => {
                // Only the group ID is unreadable before it was set.
                assert_eq!(id, ParamId::GroupId, "{} not readable", desc.name);
                assert_eq!(code, desc.code);
                desc.defaults.to_vec()
            }
        };
        let new = other_value(id, &current);
        assert_ne!(new, current);
        let cmd = id.to_command(&new).expect("valid value");
        assert_ack(&exchange(&mut motor, cmd), desc.name);
        match read(&mut motor, id) {
            ParamValue::Value(back) => {
                assert_eq!(id.from_command(&back), Some(new), "{}", desc.name);
            }
            other => panic!("{}: {other}", desc.name),
        }
    }
}

// ----- worker + configurator + simulator ---------------------------------------------

/// Plays the role of `App` + Configuration tab: forwards worker events, ticks the
/// configurator, follows motor ID changes and copies the microstep into the telemetry.
struct Harness {
    worker: WorkerHandle,
    config: Configurator,
    telemetry: MotorTelemetry,
    selected: u16,
    connected: bool,
    effects: Vec<Effect>,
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
        let selected = ids[0];
        let mut h = Self {
            worker,
            config: Configurator::new(selected),
            telemetry: MotorTelemetry::new(selected),
            selected,
            connected: false,
            effects: Vec::new(),
            sim,
            _simulator: simulator,
        };
        assert!(h.run_until(|h| h.connected));
        h
    }

    fn step(&mut self) {
        let events: Vec<WorkerEvent> = self.worker.poll_events().collect();
        for event in &events {
            match event {
                WorkerEvent::Connected(_) => self.connected = true,
                WorkerEvent::Disconnected { .. } => self.connected = false,
                _ => {}
            }
            self.config.on_event(event);
        }
        self.config.set_motor(self.selected);
        if self.telemetry.motor_id != self.selected {
            // Like the poller: new telemetry for another motor.
            self.telemetry = MotorTelemetry::new(self.selected);
        }
        self.config.tick(self.connected, true, &mut self.worker);
        for effect in self.config.take_effects() {
            if let Effect::SelectMotor(id) = effect {
                self.selected = id;
                self.telemetry = MotorTelemetry::new(id);
            }
            self.effects.push(effect);
        }
        self.config.sync_telemetry(&mut self.telemetry);
    }

    fn run_until(&mut self, pred: impl Fn(&Self) -> bool) -> bool {
        let deadline = Instant::now() + Duration::from_secs(5);
        while Instant::now() < deadline {
            self.step();
            if pred(self) {
                return true;
            }
            std::thread::sleep(Duration::from_millis(1));
        }
        false
    }

    /// Runs until the queue is empty.
    fn settle(&mut self) {
        self.step();
        assert!(
            self.run_until(|h| !h.config.is_busy()),
            "queue not finished"
        );
    }

    fn params(&self, id: u16) -> MotorParams {
        self.sim
            .with_motor(id, |m| *m.params())
            .expect("simulated motor")
    }

    fn device(&self, id: ParamId) -> Option<Values> {
        self.config.entry(id).device.clone()
    }
}

#[test]
fn read_all_reads_every_parameter() {
    let mut h = Harness::connect(&[1, 2]);
    h.sim.with_motor(2, |m| {
        m.params_mut().microstep = Microstep::new(64).expect("valid")
    });
    h.selected = 2;
    h.step();
    assert_eq!(h.config.motor_id(), 2);
    h.config.read_all();
    h.settle();

    let job = h.config.job().expect("job");
    assert_eq!(job.done, ParamId::ALL.len());
    assert_eq!(job.failed, 0, "{}", job.summary());
    for id in ParamId::ALL {
        let expected = if id == ParamId::GroupId {
            EntryState::NotReadable
        } else {
            EntryState::Read
        };
        assert_eq!(h.config.entry(id).state, expected, "{id:?}");
    }
    assert_eq!(h.device(ParamId::WorkMode), Some(vec![5])); // SR_vFOC
    assert_eq!(h.device(ParamId::Current), Some(vec![3200]));
    assert_eq!(h.device(ParamId::Microstep), Some(vec![64]));
    assert_eq!(h.device(ParamId::CanId), Some(vec![2]));
    assert_eq!(h.telemetry.microstep.get(), 64);
    assert!(h.config.changed().is_empty());
}

#[test]
fn writing_the_microstep_updates_motor_and_telemetry() {
    let mut h = Harness::connect(&[1]);
    assert_eq!(h.telemetry.microstep, Microstep::DEFAULT);
    h.config.set_edit(ParamId::Microstep, vec![32]);
    assert_eq!(h.config.changed(), vec![ParamId::Microstep]);
    h.config.write(ParamId::Microstep).expect("queued");
    h.settle();

    assert_eq!(
        h.config.entry(ParamId::Microstep).state,
        EntryState::Written
    );
    assert_eq!(h.params(1).microstep.get(), 32);
    assert_eq!(h.telemetry.microstep.get(), 32);
    assert!(h.config.changed().is_empty());
    assert!(
        h.config
            .last_result()
            .is_some_and(|r| r.contains("acknowledged"))
    );
}

#[test]
fn profile_save_change_apply_restores_values() {
    let mut h = Harness::connect(&[1]);
    h.config.read_all();
    h.settle();
    let original = h.params(1);

    // Save.
    let json = h.config.make_profile(SystemTime::now()).to_json();

    // Change several parameters through the configurator.
    h.config.set_edit(ParamId::Current, vec![1500]);
    h.config.set_edit(ParamId::Microstep, vec![8]);
    h.config.set_edit(ParamId::WorkMode, vec![4]); // SR_CLOSE
    h.config.set_edit(ParamId::StallProtection, vec![1]);
    h.config.set_edit(ParamId::SlaveRespond, vec![1, 0]);
    h.config
        .set_edit(ParamId::PositionErrorProtection, vec![1, 100, 5000]);
    assert_eq!(h.config.write_changed(), Ok(6));
    h.settle();
    let changed = h.params(1);
    assert_eq!(changed.current_ma, 1500);
    assert_eq!(changed.microstep.get(), 8);
    assert_eq!(changed.work_mode, WorkMode::SrClose);
    assert!(changed.stall_protection);
    assert!(!changed.active);
    assert!(changed.position_error_protection);
    assert_eq!(h.telemetry.microstep.get(), 8);

    // Load and apply.
    let profile = Profile::from_json(&json).expect("valid profile");
    assert_eq!(profile.motor_id, 1);
    let (values, warnings) = profile.values();
    assert!(warnings.is_empty(), "{warnings:?}");
    let n = h.config.apply_profile(&values, false).expect("queued");
    // CAN ID and bitrate skipped; the group ID was not readable.
    assert_eq!(n, ParamId::ALL.len() - 3);
    h.settle();
    let job = h.config.job().expect("job");
    assert_eq!((job.done, job.failed), (n, 0), "{}", job.summary());

    assert_eq!(h.params(1), original);
    assert_eq!(h.telemetry.microstep, original.microstep);
    assert!(h.config.changed().is_empty());
}

#[test]
fn can_id_change_selects_the_new_id() {
    let mut h = Harness::connect(&[1]);
    h.config.set_edit(ParamId::CanId, vec![5]);
    h.config.write(ParamId::CanId).expect("queued");
    h.settle();

    assert_eq!(h.effects, vec![Effect::SelectMotor(5)]);
    assert_eq!(h.selected, 5);
    assert_eq!(h.config.motor_id(), 5);
    assert_eq!(h.sim.ids(), vec![5]);
    // The motor answers at the new ID.
    h.config.read(ParamId::CanId);
    h.settle();
    assert_eq!(h.config.entry(ParamId::CanId).state, EntryState::Read);
    assert_eq!(h.device(ParamId::CanId), Some(vec![5]));
}

#[test]
fn bitrate_change_asks_for_reconnect_and_missing_motor_aborts() {
    let mut h = Harness::connect(&[1]);
    h.config.set_edit(ParamId::CanBitrate, vec![3]);
    h.config.write(ParamId::CanBitrate).expect("queued");
    h.settle();
    assert_eq!(h.effects, vec![Effect::BitrateChanged(CanBitrate::M1)]);
    assert_eq!(h.params(1).bitrate, CanBitrate::M1);

    // A motor that does not exist: one timeout aborts "read all".
    h.selected = 9;
    h.step();
    h.config.read_all();
    h.settle();
    let job = h.config.job().expect("job");
    assert_eq!(job.done, 1);
    assert!(job.aborted.is_some());
}
