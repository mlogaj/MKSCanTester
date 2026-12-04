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
