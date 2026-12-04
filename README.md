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
