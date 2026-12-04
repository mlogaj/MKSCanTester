//! Integration tests driving the threaded simulator through a `VirtualEndpoint`,
//! i.e. the same `CanTransport` code path the CLI and GUI use with real hardware.

use std::time::{Duration, Instant};

use can_transport::virtual_bus::VirtualBus;
use can_transport::{CanTransport, Frame, TransportError};
use mks_protocol::{Command, Direction, MotionStatus, MotorStatus, Response, code};
use mks_sim::{FaultConfig, SimMotor, Simulator};

/// Generous upper bound for replies that should arrive almost immediately.
const REPLY: Duration = Duration::from_millis(500);
/// How long to wait to conclude that no reply comes.
const SILENCE: Duration = Duration::from_millis(50);

fn request(bus: &mut impl CanTransport, id: u16, cmd: Command) -> Frame {
    bus.send(&cmd.encode(id).expect("encode")).expect("send");
    bus.recv(REPLY).expect("recv").expect("reply in time")
}

fn ask(bus: &mut impl CanTransport, id: u16, cmd: Command) -> Response {
    let f = request(bus, id, cmd);
    assert_eq!(f.id(), id);
    Response::decode(&f).expect("decode")
}

#[test]
fn two_motors_answer_on_their_ids_only() {
    let (_sim, mut bus) = mks_sim::connect([1, 3]);
    assert_eq!(
        ask(&mut bus, 1, Command::ReadEnable),
        Response::Enabled(false)
    );
    assert_eq!(
        ask(&mut bus, 3, Command::ReadEnable),
        Response::Enabled(false)
    );
    bus.send(&Command::ReadEnable.encode(2).expect("encode"))
        .expect("send");
    assert_eq!(bus.recv(SILENCE).expect("recv"), None);
}

#[test]
fn scan_sixteen_ids_quickly() {
    let (_sim, mut bus) = mks_sim::connect([1, 3]);
    let start = Instant::now();
    let mut found = Vec::new();
    for id in 1..=16u16 {
        bus.send(&Command::ReadEnable.encode(id).expect("encode"))
            .expect("send");
        if let Some(f) = bus.recv(Duration::from_millis(40)).expect("recv") {
            found.push(f.id());
        }
    }
    assert_eq!(found, vec![1, 3]);
    assert!(start.elapsed() < Duration::from_secs(2));
}

#[test]
fn relative_move_completes_over_the_bus() {
    let (sim, mut bus) = mks_sim::connect([1]);
    assert_eq!(
        ask(&mut bus, 1, Command::Enable(true)),
        Response::Ack {
            code: code::ENABLE,
            status: mks_protocol::AckStatus::Success
        }
    );
    // 1 rev at 3000 rpm without ramp: 20 ms.
    let mv = Command::MoveRelativePulses {
        dir: Direction::Ccw,
        speed: 3000,
        acc: 0,
        pulses: 3200,
    };
    assert_eq!(
        ask(&mut bus, 1, mv),
        Response::Motion {
            code: code::MOVE_RELATIVE_PULSES,
            status: MotionStatus::Started
        }
    );
    let done = bus.recv(REPLY).expect("recv").expect("completion");
    assert_eq!(
        Response::decode(&done).expect("decode"),
        Response::Motion {
            code: code::MOVE_RELATIVE_PULSES,
            status: MotionStatus::Completed
        }
    );
    assert_eq!(
        ask(&mut bus, 1, Command::ReadEncoderAddition),
        Response::EncoderAddition(0x4000)
    );
    assert_eq!(sim.handle().state(1).expect("motor").position, 0x4000);
}

#[test]
fn speed_mode_runs_and_stops_in_real_time() {
    let (_sim, mut bus) = mks_sim::connect([1]);
    ask(&mut bus, 1, Command::Enable(true));
    let run = Command::SpeedMode {
        dir: Direction::Cw,
        speed: 600,
        acc: 0,
        run_time: None,
    };
    ask(&mut bus, 1, run);
    std::thread::sleep(Duration::from_millis(30));
    assert_eq!(ask(&mut bus, 1, Command::ReadSpeed), Response::Speed(-600));
    assert_eq!(
        ask(&mut bus, 1, Command::ReadMotorStatus),
        Response::MotorStatus(MotorStatus::FullSpeed)
    );
    match ask(&mut bus, 1, Command::ReadEncoderAddition) {
        Response::EncoderAddition(v) => assert!(v < 0, "{v}"),
        other => panic!("unexpected {other:?}"),
    }
    // Stop with acc 255 (20000 rpm/s): ~30 ms.
    assert_eq!(
        ask(&mut bus, 1, Command::stop_speed_mode(255)),
        Response::Motion {
            code: code::SPEED_MODE,
            status: MotionStatus::Started
        }
    );
    let done = bus.recv(REPLY).expect("recv").expect("completion");
    assert!(Response::decode(&done).expect("decode").is_motion_final());
    assert_eq!(ask(&mut bus, 1, Command::ReadSpeed), Response::Speed(0));
}

#[test]
fn mute_and_drop_faults() {
    let (sim, mut bus) = mks_sim::connect([1]);
    let h = sim.handle();
    assert!(h.set_mute(1, true));
    bus.send(&Command::ReadEnable.encode(1).expect("encode"))
        .expect("send");
    assert_eq!(bus.recv(SILENCE).expect("recv"), None);
    h.set_faults(
        1,
        FaultConfig {
            drop_probability: 1.0,
            ..FaultConfig::default()
        },
    );
    bus.send(&Command::ReadEnable.encode(1).expect("encode"))
        .expect("send");
    assert_eq!(bus.recv(SILENCE).expect("recv"), None);
    h.set_faults(1, FaultConfig::default());
    assert_eq!(
        ask(&mut bus, 1, Command::ReadEnable),
        Response::Enabled(false)
    );
    assert!(!h.set_mute(9, true), "unknown motor");
}

#[test]
fn corrupted_crc_fault() {
    let (sim, mut bus) = mks_sim::connect([1]);
    sim.handle()
        .update_faults(1, |f| f.corrupt_crc_probability = 1.0);
    let f = request(&mut bus, 1, Command::ReadEnable);
    assert!(!f.has_valid_crc());
    assert!(Response::decode(&f).is_err());
}

#[test]
fn response_delay_fault() {
    let (sim, mut bus) = mks_sim::connect([1]);
    sim.handle()
        .update_faults(1, |f| f.response_delay = Duration::from_millis(80));
    let start = Instant::now();
    bus.send(&Command::ReadEnable.encode(1).expect("encode"))
        .expect("send");
    assert_eq!(bus.recv(Duration::from_millis(40)).expect("recv"), None);
    let f = bus.recv(REPLY).expect("recv").expect("delayed reply");
    assert!(start.elapsed() >= Duration::from_millis(80));
    assert_eq!(
        Response::decode(&f).expect("decode"),
        Response::Enabled(false)
    );
}

#[test]
fn stall_fault_trips_protection_and_can_be_released() {
    let (sim, mut bus) = mks_sim::connect([1]);
    let h = sim.handle();
    ask(&mut bus, 1, Command::SetStallProtection(true));
    ask(&mut bus, 1, Command::Enable(true));
    assert!(h.set_stall(1, true));
    assert!(h.faults(1).expect("motor").stall);
    let run = Command::SpeedMode {
        dir: Direction::Ccw,
        speed: 600,
        acc: 0,
        run_time: None,
    };
    ask(&mut bus, 1, run);
    // The protection trips within a few ms and reports the failed motion.
    let fail = bus.recv(REPLY).expect("recv").expect("failure report");
    assert_eq!(
        Response::decode(&fail).expect("decode"),
        Response::Motion {
            code: code::SPEED_MODE,
            status: MotionStatus::Failed
        }
    );
    assert_eq!(
        ask(&mut bus, 1, Command::ReadStall),
        Response::Stalled(true)
    );
    assert_eq!(
        ask(&mut bus, 1, Command::ReadEnable),
        Response::Enabled(false)
    );
    h.set_stall(1, false);
    ask(&mut bus, 1, Command::ReleaseStall);
    assert_eq!(
        ask(&mut bus, 1, Command::ReadStall),
        Response::Stalled(false)
    );
}

#[test]
fn handle_can_force_protection_and_add_motors() {
    let bus = VirtualBus::new();
    let mut app = bus.endpoint();
    let mut m = SimMotor::new(7);
    m.set_enabled(true);
    let sim = Simulator::spawn_motors(&bus, [m]);
    let h = sim.handle();
    assert_eq!(h.ids(), vec![7]);
    assert_eq!(
        ask(&mut app, 7, Command::ReadEnable),
        Response::Enabled(true)
    );
    h.with_motor(7, SimMotor::trigger_stall_protection)
        .expect("motor 7");
    assert_eq!(
        ask(&mut app, 7, Command::ReadStall),
        Response::Stalled(true)
    );
    h.add_motor(SimMotor::new(8));
    assert_eq!(
        ask(&mut app, 8, Command::ReadEnable),
        Response::Enabled(false)
    );
}

#[test]
fn broadcast_reaches_all_motors_without_replies() {
    let (sim, mut bus) = mks_sim::connect([1, 2]);
    bus.send(&Command::Enable(true).encode(0).expect("encode"))
        .expect("send");
    assert_eq!(bus.recv(SILENCE).expect("recv"), None);
    let h = sim.handle();
    assert!(h.state(1).expect("motor 1").enabled);
    assert!(h.state(2).expect("motor 2").enabled);
}

#[test]
fn drop_stops_thread_and_bus_close_ends_it() {
    let bus = VirtualBus::new();
    let mut app = bus.endpoint();
    let sim = Simulator::spawn(&bus, [1]);
    assert!(sim.is_running());
    assert_eq!(bus.endpoint_count(), 2);
    drop(sim);
    assert_eq!(bus.endpoint_count(), 1);
    app.send(&Command::ReadEnable.encode(1).expect("encode"))
        .expect("send");
    assert_eq!(app.recv(SILENCE).expect("recv"), None);

    let sim = Simulator::spawn(&bus, [1]);
    bus.close();
    let deadline = Instant::now() + Duration::from_secs(1);
    while sim.is_running() && Instant::now() < deadline {
        std::thread::sleep(Duration::from_millis(1));
    }
    assert!(!sim.is_running());
    assert!(matches!(
        app.send(&Command::ReadEnable.encode(1).expect("encode")),
        Err(TransportError::Disconnected)
    ));
    sim.stop();
}
