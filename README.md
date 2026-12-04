# MKS CAN Tester

Desktop application for testing and demonstrating stepper motor control with the
**MKS SERVO57D_CAN** driver connected to a PC via **MKS CANable Pro** (slcan or candleLight firmware).

Written in Rust with an [egui](https://github.com/emilk/egui) GUI.

## Workspace

| Crate | Purpose |
|---|---|
| `crates/mks-protocol` | Pure encoding/decoding of MKS CAN frames, CRC, commands and responses |
| `crates/can-transport` | `CanTransport` trait and adapters (slcan, gs_usb, virtual bus) |
| `crates/mks-sim` | SERVO57D simulator for development without hardware |
| `crates/mks-cli` | Command-line tool for hardware smoke tests (`mks-cli`) |
| `crates/mks-gui` | Desktop application (`mks-can-tester`) |

## Simulator

`crates/mks-sim` simulates one or more SERVO57D drivers on an in-process virtual CAN bus
(`can_transport::virtual_bus`), so the CLI, the GUI and tests can run without hardware.
The application gets a `VirtualEndpoint`, which implements the same `CanTransport` trait
as the real adapters:

```rust
use std::time::Duration;
use can_transport::CanTransport;
use mks_protocol::{Command, Response};

let (sim, mut bus) = mks_sim::connect([1, 3]);   // motors on CAN IDs 1 and 3
bus.send(&Command::Enable(true).encode(1)?)?;
let reply = bus.recv(Duration::from_millis(100))?;

// Inject faults at runtime: locked rotor, muted/dropped replies, bad CRC, delay.
sim.handle().set_stall(1, true);
sim.handle().update_faults(3, |f| f.response_delay = Duration::from_millis(50));
```

Simulated motors start in `SR_vFOC` (bus control), disabled, at position 0. They answer
every command of `mks-protocol` as described in the MKS CAN manual V1.0.9 (motion status
started → completed, acceleration ramps, homing, calibration, stall protection, `8CH`
response modes, sync mode, broadcast/group IDs never answered). For deterministic tests,
drive a `mks_sim::SimMotor` directly with `handle_frame(frame, now)` and `tick(now)`.

## Command-line tool (`mks-cli`)

`mks-cli` checks hardware and protocol from a terminal. Global options (valid before or
after the subcommand):

| Option | Meaning |
|---|---|
| `-i, --interface slcan\|gsusb\|sim` | CAN interface (default `slcan`; `gsusb` comes with #12, `sim` = simulated motors with IDs 1 and 2) |
| `-p, --port COM5` | Serial port of the slcan adapter (`mks-cli ports` lists them) |
| `-b, --bitrate 500k` | `125k`, `250k`, `500k` (default) or `1M` |
| `--id 1` | CAN ID of the motor (default 1) |
| `--timeout-ms 500` | How long to wait for a reply |
| `-v` / `-vv` | Log to stderr; `-vv` shows every TX/RX frame |

| Subcommand | What it does |
|---|---|
| `ports` | List serial ports (likely CANables first); no port is opened |
| `scan [--from 1 --to 16]` | Send "read version" (`40H`) to every ID and list the answers |
| `status` | Version, enable, motor status, stall, speed, encoder, pulses, angle error, IO, bus power |
| `enable on\|off` | Enable / disable the motor (`F3H`) |
| `speed <rpm> [--acc 2] [--ccw] [--duration s] [--enable]` | Speed mode (`F6H`) until Ctrl+C or `--duration` |
| `move rel <pulses> \| abs <position> [--speed 300 --acc 2 --max-wait 60 --enable]` | Position move (`FDH`/`FEH`), waits for "completed"; `rel` sign = direction (+ CCW, − CW) |
| `stop [--acc 2]` | Decelerating stop (`F6H` with speed 0), waits until stopped |
| `estop [--priority]` | Emergency stop (`F7H`) |
| `read <name>` | Read a value (`speed`, `encoder`, `io`, …) or a parameter via `00H` (`work-mode`, `microstep`, `0x96:1`, …); `read list` shows all names |
| `raw <hex…> [--crc]` | Send raw bytes to `--id` and print every decoded reply |
| `monitor [--count n] [--duration s]` | Print every received frame with timestamp and decoded meaning |

**Ctrl+C** during `speed`, `move` or `stop` sends an emergency stop (`F7H`) before the tool
exits; for `speed` this is the normal way to end the run. A second Ctrl+C aborts at once.
Exit codes: `0` success, `1` error (refused command, bad arguments, adapter problem),
`2` no reply / timeout.

```console
$ mks-cli ports
COM5 – CANable 2.0 (16D0:117E)  <- CANable

$ mks-cli -p COM5 scan
Scanning CAN IDs 1..=16 on slcan COM5 @ 500k …
  ID    1: hw S57D_CAN, fw 1.0.9, boot 0x20, calibrated
1 motor(s) found.

$ mks-cli -p COM5 status
Motor 1 (slcan COM5 @ 500k)
  Version:      hw S57D_CAN, fw 1.0.9, boot 0x20, calibrated
  Enabled:      no
  Motor status: stopped
  Stalled:      no
  Speed:        0 rpm
  Encoder:      0 counts (0.0000 rev, 0.00°)
  Pulses:       0
  Angle error:  0 (0.000°)
  IO:           IN1=0 IN2=0 OUT1=0 OUT2=0
  Bus power:    24.00 V, 0 mA

$ mks-cli -p COM5 move rel 3200 --speed 600 --enable     # one revolution at 16 microsteps
Motor 1 enabled.
Motor 1: relative move by 3200 pulses @ 600 rpm, acc 2 – started
Completed in 1.71 s, encoder 16384 counts (1.0000 rev).

$ mks-cli -p COM5 speed 120 --ccw --duration 1.2
Motor 1 running CCW at 120 rpm (acc 2). Stopping after 1.2 s, Ctrl+C = emergency stop.
      1.0 s     79 rpm
      1.2 s     95 rpm
Motor 1 stopped.

$ mks-cli -p COM5 read work-mode
set work mode: SR_vFOC

$ mks-cli -p COM5 raw F3 01 --crc
TX 001#F301F5 enable motor
RX 001#F301F5 enable: success

$ mks-cli -p COM5 --id 7 status
error: no reply from motor 7 to "read version" within 500 ms     # exit code 2
```

Every command also works without hardware: add `-i sim` (e.g. `mks-cli -i sim status`).
Each invocation starts a fresh simulator, so motors are disabled at the start; use
`--enable` on `move`/`speed`.

## Building

Requires [rustup](https://rustup.rs). The toolchain is pinned in `rust-toolchain.toml`
and installed automatically on the first build.

```sh
cargo build --workspace            # debug build
cargo test --workspace             # run tests
cargo run -p mks-gui               # start the GUI
cargo run -p mks-cli -- --help     # CLI help
cargo build --workspace --release  # release binaries in target/release
```

Before pushing, run the same checks as CI:

```sh
cargo fmt --all --check
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
```

Set `RUST_LOG=debug` to enable verbose logging.

## Development

Work is tracked in [GitHub issues](https://github.com/mlogaj/MKSCanTester/issues) grouped into milestones M0–M3.

## License

MIT – see [LICENSE](LICENSE).
