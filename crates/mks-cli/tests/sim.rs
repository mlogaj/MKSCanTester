//! Runs the CLI commands in-process against the simulator.

use std::process::Command as Process;
use std::thread;
use std::time::Duration;

use can_transport::CanTransport;
use can_transport::virtual_bus::VirtualEndpoint;
use clap::Parser;
use mks_cli::{Cli, EXIT_ERROR, EXIT_TIMEOUT, Signals, exit_code};
use mks_protocol::Command;
use mks_sim::Simulator;

fn sim() -> (Simulator, VirtualEndpoint) {
    mks_sim::connect([1, 2])
}

/// Parses `args` (after the program name and `-i sim`) and executes them on `ep`.
fn run_with(
    ep: &mut VirtualEndpoint,
    signals: &Signals,
    args: &[&str],
) -> (anyhow::Result<()>, String) {
    let argv = ["mks-cli", "-i", "sim"].iter().chain(args).copied();
    let cli = Cli::try_parse_from(argv).expect("valid arguments");
    let mut out = Vec::new();
    let result = mks_cli::execute(&cli, ep, &mut out, signals);
    (result, String::from_utf8(out).expect("utf-8 output"))
}

fn run(ep: &mut VirtualEndpoint, args: &[&str]) -> (anyhow::Result<()>, String) {
    run_with(ep, &Signals::new(), args)
}

fn ok(ep: &mut VirtualEndpoint, args: &[&str]) -> String {
    let (result, out) = run(ep, args);
    if let Err(e) = result {
        panic!("{args:?} failed: {e:#}\noutput:\n{out}");
    }
    out
}

#[test]
fn scan_finds_simulated_motors() {
    let (_sim, mut ep) = sim();
    let out = ok(&mut ep, &["scan", "--from", "1", "--to", "5"]);
    assert!(out.contains("ID    1: hw S57D_CAN"), "{out}");
    assert!(out.contains("ID    2: hw S57D_CAN"), "{out}");
    assert!(!out.contains("ID    3"), "{out}");
    assert!(out.contains("2 motor(s) found."), "{out}");
}

#[test]
fn scan_without_answers_is_a_timeout() {
    let (_sim, mut ep) = sim();
    let (result, _) = run(
        &mut ep,
        &["--timeout-ms", "100", "scan", "--from", "5", "--to", "8"],
    );
    let err = result.expect_err("nothing answers");
    assert_eq!(exit_code(&err), EXIT_TIMEOUT);
}

#[test]
fn status_shows_all_values() {
    let (_sim, mut ep) = sim();
    let out = ok(&mut ep, &["--id", "2", "status"]);
    for key in [
        "Motor 2",
        "Enabled:      no",
        "Motor status: stopped",
        "Stalled:      no",
        "Speed:        0 rpm",
        "Encoder:      0 counts (0.0000 rev, 0.00°)",
        "Angle error:",
        "IO:           IN1=1 IN2=1",
        "Bus power:",
    ] {
        assert!(out.contains(key), "missing {key:?} in\n{out}");
    }
}

#[test]
fn enable_on_and_off() {
    let (sim, mut ep) = sim();
    let out = ok(&mut ep, &["enable", "on"]);
    assert_eq!(out.trim(), "Motor 1 enabled.");
    assert!(sim.handle().state(1).expect("motor 1").enabled);
    assert!(!sim.handle().state(2).expect("motor 2").enabled);
    ok(&mut ep, &["enable", "off"]);
    assert!(!sim.handle().state(1).expect("motor 1").enabled);
}

#[test]
fn move_relative_and_absolute_wait_for_completion() {
    let (sim, mut ep) = sim();
    // One revolution at 16 microsteps = 3200 pulses = 0x4000 encoder counts.
    let out = ok(
        &mut ep,
        &[
            "move", "rel", "3200", "--speed", "600", "--acc", "0", "--enable",
        ],
    );
    assert!(out.contains("Motor 1 enabled."), "{out}");
    assert!(out.contains("relative move by 3200 pulses"), "{out}");
    assert!(out.contains("Completed in"), "{out}");
    assert!(out.contains("encoder 16384 counts (1.0000 rev)"), "{out}");
    assert_eq!(sim.handle().state(1).expect("motor").position, 0x4000);

    let out = ok(&mut ep, &["move", "rel", "-1600", "--speed", "600"]);
    assert!(out.contains("Completed"), "{out}");
    assert_eq!(sim.handle().state(1).expect("motor").position, 0x2000);

    let out = ok(&mut ep, &["move", "abs", "0", "--speed", "600"]);
    assert!(out.contains("absolute move to 0 pulses"), "{out}");
    assert_eq!(sim.handle().state(1).expect("motor").position, 0);
}

#[test]
fn move_on_disabled_motor_is_refused() {
    let (_sim, mut ep) = sim();
    let (result, _) = run(&mut ep, &["move", "rel", "100"]);
    let err = result.expect_err("disabled motor refuses moves");
    assert!(format!("{err:#}").contains("refused"), "{err:#}");
    assert_eq!(exit_code(&err), EXIT_ERROR);
}

#[test]
fn speed_with_duration_stops_normally() {
    let (sim, mut ep) = sim();
    let out = ok(
        &mut ep,
        &[
            "speed",
            "120",
            "--acc",
            "0",
            "--duration",
            "0.4",
            "--enable",
        ],
    );
    assert!(out.contains("running CW at 120 rpm"), "{out}");
    assert!(out.contains("Motor 1 stopped."), "{out}");
    let state = sim.handle().state(1).expect("motor");
    assert_eq!(state.speed_rpm, 0.0);
    assert!(state.position < 0, "CW moves to negative positions");
}

#[test]
fn speed_then_stop_command() {
    let (sim, mut ep) = sim();
    ok(&mut ep, &["enable", "on"]);
    // Start speed mode directly (the CLI `speed` command blocks until stopped).
    ep.send(
        &Command::SpeedMode {
            dir: mks_protocol::Direction::Ccw,
            speed: 300,
            acc: 0,
            run_time: None,
        }
        .encode(1)
        .expect("frame"),
    )
    .expect("send");
    thread::sleep(Duration::from_millis(200));
    assert!(sim.handle().state(1).expect("motor").speed_rpm > 0.0);

    let out = ok(&mut ep, &["stop", "--acc", "0"]);
    assert!(out.contains("Motor 1 stopped."), "{out}");
    assert_eq!(sim.handle().state(1).expect("motor").speed_rpm, 0.0);

    // Stopping an idle motor is fine too.
    ok(&mut ep, &["stop"]);
}

#[test]
fn ctrl_c_during_speed_sends_emergency_stop() {
    let (sim, mut ep) = sim();
    let signals = Signals::new();
    let trigger = signals.clone();
    let handle = sim.handle();
    let watcher = thread::spawn(move || {
        // Wait until the motor turns, then "press Ctrl+C".
        for _ in 0..100 {
            if handle.state(1).is_some_and(|s| s.speed_rpm != 0.0) {
                break;
            }
            thread::sleep(Duration::from_millis(20));
        }
        assert!(trigger.is_motion_active());
        thread::sleep(Duration::from_millis(100));
        trigger.interrupt();
    });
    let (result, out) = run_with(
        &mut ep,
        &signals,
        &["speed", "200", "--acc", "0", "--enable"],
    );
    watcher.join().expect("watcher");
    result.expect("Ctrl+C ends speed mode successfully");
    assert!(out.contains("emergency stop sent"), "{out}");
    assert!(!signals.is_motion_active());
    assert_eq!(sim.handle().state(1).expect("motor").speed_rpm, 0.0);
}

#[test]
fn ctrl_c_during_move_sends_emergency_stop_and_fails() {
    let (sim, mut ep) = sim();
    let signals = Signals::new();
    let trigger = signals.clone();
    let watcher = thread::spawn(move || {
        thread::sleep(Duration::from_millis(300));
        trigger.interrupt();
    });
    // 100 revolutions at 60 rpm would take 100 s.
    let (result, _) = run_with(
        &mut ep,
        &signals,
        &["move", "rel", "320000", "--speed", "60", "--enable"],
    );
    watcher.join().expect("watcher");
    let err = result.expect_err("interrupted move is an error");
    assert!(mks_cli::error::is_interrupted(&err));
    assert_eq!(exit_code(&err), EXIT_ERROR);
    let state = sim.handle().state(1).expect("motor");
    assert_eq!(state.speed_rpm, 0.0);
    assert!(state.position > 0 && state.position < 0x4000 * 100);
}

#[test]
fn estop_is_acknowledged() {
    let (_sim, mut ep) = sim();
    let out = ok(&mut ep, &["estop"]);
    assert!(out.contains("emergency stop acknowledged"), "{out}");
    ok(&mut ep, &["estop", "--priority"]);
}

#[test]
fn raw_prints_decoded_replies() {
    let (sim, mut ep) = sim();
    let out = ok(&mut ep, &["raw", "F3", "01", "--crc"]);
    assert!(out.contains("TX 001#F301F5"), "{out}");
    assert!(out.contains("RX 001#F301F5"), "{out}");
    assert!(out.contains("enable: success"), "{out}");
    assert!(sim.handle().state(1).expect("motor").enabled);

    // Explicit CRC, read parameter 00H 82H (work mode).
    let out = ok(&mut ep, &["raw", "0x00,0x82,0x83"]);
    assert!(out.contains("SR_vFOC"), "{out}");
}

#[test]
fn raw_with_bad_crc_gets_no_reply() {
    let (_sim, mut ep) = sim();
    let (result, out) = run(&mut ep, &["--timeout-ms", "150", "raw", "F30100"]);
    assert!(out.contains("invalid"), "{out}");
    assert_eq!(exit_code(&result.expect_err("no reply")), EXIT_TIMEOUT);
}

#[test]
fn read_values_and_parameters() {
    let (_sim, mut ep) = sim();
    let out = ok(&mut ep, &["read", "speed"]);
    assert_eq!(out.trim(), "read speed: 0 rpm");
    let out = ok(&mut ep, &["read", "work-mode"]);
    assert!(out.contains("SR_vFOC"), "{out}");
    let out = ok(&mut ep, &["read", "microstep"]);
    assert!(out.contains("16"), "{out}");
    let out = ok(&mut ep, &["read", "0x96:1"]);
    assert!(out.contains("Kd/Kv"), "{out}");
    let out = ok(&mut ep, &["read", "encoder"]);
    assert!(out.contains("rev"), "{out}");
    let out = ok(&mut ep, &["read", "list"]);
    assert!(
        out.contains("work-mode") && out.contains("angle-error"),
        "{out}"
    );

    let (result, _) = run(&mut ep, &["read", "bogus"]);
    let err = result.expect_err("unknown name");
    assert!(format!("{err}").contains("read list"));
    assert_eq!(exit_code(&err), EXIT_ERROR);

    // Group ID is not set by default: the simulator answers "not readable".
    let (result, _) = run(&mut ep, &["read", "group-id"]);
    assert!(format!("{:#}", result.expect_err("unreadable")).contains("not readable"));
}

#[test]
fn muted_motor_times_out_with_exit_code_2() {
    let (sim, mut ep) = sim();
    sim.handle().set_mute(1, true);
    let (result, _) = run(&mut ep, &["--timeout-ms", "150", "status"]);
    let err = result.expect_err("muted motor");
    assert!(format!("{err}").contains("no reply from motor 1"), "{err}");
    assert_eq!(exit_code(&err), EXIT_TIMEOUT);

    // The other motor still answers.
    ok(&mut ep, &["--id", "2", "read", "enable"]);
}

#[test]
fn monitor_prints_bus_traffic() {
    let (_sim, mut ep) = sim();
    let mut other = ep.bus().endpoint();
    let sender = thread::spawn(move || {
        thread::sleep(Duration::from_millis(100));
        let frame = Command::ReadEnable.encode(2).expect("frame");
        other.send(&frame).expect("send");
        // Keep the endpoint attached until the reply was delivered.
        thread::sleep(Duration::from_millis(300));
    });
    let out = ok(&mut ep, &["monitor", "--count", "2", "--duration", "5"]);
    sender.join().expect("sender");
    assert!(out.contains("002#3A3C"), "{out}");
    assert!(out.contains("read enable"), "{out}");
    assert!(out.contains("enabled no"), "{out}");
    assert!(out.contains("2 frame(s)."), "{out}");
}

#[test]
fn monitor_with_duration_ends_quietly() {
    let (_sim, mut ep) = sim();
    let out = ok(&mut ep, &["monitor", "--duration", "0.2"]);
    assert!(out.contains("0 frame(s)."), "{out}");
}

fn bin() -> Process {
    Process::new(env!("CARGO_BIN_EXE_mks-cli"))
}

#[test]
fn binary_exit_codes() {
    let o = bin()
        .args(["-i", "sim", "scan", "--to", "4"])
        .output()
        .expect("run");
    assert_eq!(o.status.code(), Some(0));
    assert!(String::from_utf8_lossy(&o.stdout).contains("2 motor(s) found."));

    let o = bin()
        .args(["-i", "sim", "--id", "9", "--timeout-ms", "100", "status"])
        .output()
        .expect("run");
    assert_eq!(o.status.code(), Some(2));
    assert!(String::from_utf8_lossy(&o.stderr).contains("no reply from motor 9"));

    // gsusb without --port fails before touching any USB device.
    let o = bin().args(["-i", "gsusb", "status"]).output().expect("run");
    assert_eq!(o.status.code(), Some(1));
    assert!(String::from_utf8_lossy(&o.stderr).contains("--port is required for the gsusb"));

    // slcan without --port fails before touching any serial port.
    let o = bin().args(["status"]).output().expect("run");
    assert_eq!(o.status.code(), Some(1));
    assert!(String::from_utf8_lossy(&o.stderr).contains("--port is required"));

    let o = bin()
        .args(["-i", "sim", "--bitrate", "800k", "status"])
        .output()
        .expect("run");
    assert_eq!(o.status.code(), Some(1), "usage errors exit with 1");
}
