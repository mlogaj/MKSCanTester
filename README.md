# MKS CAN Tester

Desktop application for testing and demonstrating stepper motor control with the
**MKS SERVO57D_CAN** driver (also SERVO42D_CAN) connected to a PC via an **MKS CANable Pro**
USB–CAN adapter (slcan or candleLight firmware). Includes a command-line tool and a
simulator, so everything can be tried without hardware.

Written in Rust with an [egui](https://github.com/emilk/egui) GUI. Runs on Windows and Linux.

![MKS CAN Tester running a demo sequence](docs/images/sequences.png)

## Features

- **Connect** through slcan (virtual COM port) or candleLight / gs_usb (WinUSB, no extra
  driver) – or the built-in **simulator** with two motors.
- **Bus scan** – find motors and read version, work mode, enable and calibration state.
- **Live status** – position, speed, angle error, state, IO; polling up to 100 Hz.
- **Control** – enable, press-and-hold jog, speed mode, decelerating and emergency stop.
- **Position** – relative / absolute moves in degrees, revolutions, pulses or encoder counts.
- **Configuration** – every driver parameter of the manual, read/write with change tracking,
  JSON profiles, factory reset.
- **Homing** – go home, zero point, limit switches, homing parameters, encoder calibration.
- **Charts** – live position / speed / angle-error plots, CSV recording.
- **Sequences** – scripted demos in YAML with a player; built-in examples, synchronised
  multi-motor starts.
- **Multiple motors** – watch several motors at once, chart overlay, STOP for all of them.
- **CAN log** – decoded traffic, filters, CSV export, raw frame sender.
- **Safety** – global **STOP** button and `Esc`, emergency stop on communication loss and on
  disconnect, soft speed limit, confirmations for risky operations.
- **`mks-cli`** – command-line smoke tests (scan, status, move, speed, raw frames, monitor).
- **Verified on hardware** – SERVO57D_CAN (firmware 1.0.6) with an MKS CANable Pro
  (candleLight), see the [changelog](CHANGELOG.md).

## Quick start

### 1. Get the application

**Download** the latest release from
[GitHub Releases](https://github.com/mlogaj/MKSCanTester/releases):

- Windows: `mks-can-tester-<version>-windows-x86_64.zip` – unzip and run
  `mks-can-tester.exe` (no installation; Windows may ask to confirm an unsigned app).
- Linux: `mks-can-tester-<version>-linux-x86_64.tar.gz` – unpack and run `./mks-can-tester`
  (needs a desktop session; see [Linux notes](docs/hardware.md#linux-notes) for adapter
  permissions).

Each archive contains both binaries, the documentation and the example sequences;
`SHA256SUMS.txt` on the release page lists the checksums.

**Or build from source** – requires [rustup](https://rustup.rs); the toolchain pinned in
`rust-toolchain.toml` is installed automatically:

```sh
git clone https://github.com/mlogaj/MKSCanTester.git
cd MKSCanTester
cargo build --release              # binaries in target/release
cargo run --release -p mks-gui     # start the GUI
```

On Linux install the GUI build dependencies first:
`sudo apt-get install libxkbcommon-dev libgtk-3-dev libudev-dev`.

### 2. Try it with the simulator

No hardware needed: start the app, choose **Interface → Simulator**, press **Connect**, then
**Scan…** – two simulated motors (IDs 1 and 2) appear. Enable the motor on the **Control**
tab and hold a jog button, or run a demo on the **Sequences** tab.

Shortcut: start with the environment variable `MKS_GUI_AUTOCONNECT=sim` to connect to the
simulator automatically.

### 3. Connect a real motor

1. **Wire** the CANable Pro to the driver: CAN_H ↔ CANH, CAN_L ↔ CANL, GND ↔ GND, 120 Ω
   termination at both ends of the bus; power the driver with 12–24 V.
   → [Hardware guide](docs/hardware.md#wiring)
2. **Prepare the driver** on its display menu: `Mode` = **`SR_vFOC`** (bus control – the factory
   default `CR_vFOC` refuses CAN motion commands), `CanRate` = `500K`, `CanID` = `01`.
   → [Preparing the driver](docs/hardware.md#preparing-the-driver-can-id-bitrate-work-mode)
3. **Plug in** the adapter. slcan firmware shows up as a COM port; candleLight needs WinUSB,
   which Windows normally binds automatically.
   → [Firmware and drivers](docs/hardware.md#adapter-firmware-slcan-vs-candlelight)
4. In the app select the **interface** (*slcan (CANable)* or *gs_usb (candleLight)*), the
   **port / adapter** (CANables are marked `[CANable]`) and bitrate **500k**, then
   **Connect**.
5. Press **Scan…** – your motor appears; double-click it to select it.
6. **Control** tab: switch **Enable** on, then hold **CW »** to jog – the motor turns while
   the button is held. Or enter 90° on the **Position** tab and press **Move**.
7. **STOP** (top right) or **Esc** stops the motor at any time.

Nothing found? See [Troubleshooting](docs/user-guide.md#troubleshooting).

### CLI quick start

```console
$ mks-cli ports                              # list adapters (nothing is opened)
$ mks-cli -p COM5 scan                       # find motors (slcan on COM5, 500k)
$ mks-cli -p COM5 status                     # status of motor 1
$ mks-cli -p COM5 move rel 3200 --enable     # one revolution at 16 microsteps
$ mks-cli -i gsusb -p 0 status               # candleLight adapter #0
$ mks-cli -i sim status                      # simulator, no hardware
```

Ctrl+C during a motion sends an emergency stop. → [CLI reference](docs/cli.md)

## Documentation

| Document | Content |
|---|---|
| [Hardware guide](docs/hardware.md) | Wiring, termination, power, driver menu (CAN ID, bitrate, work mode), slcan vs. candleLight, Windows drivers, Linux udev/dialout |
| [User guide](docs/user-guide.md) | Every tab with screenshots, safety rules, sequence format, CSV and profile formats, environment variables, troubleshooting |
| [CLI reference](docs/cli.md) | `mks-cli` options and subcommands with examples |
| [Architecture](docs/architecture.md) | Crates, threading model, protocol reference, adding a transport, testing, release process |
| [Changelog](CHANGELOG.md) | Changes per version |

The protocol follows the *MKS SERVO42D/57D CAN User Manual V1.0.9* (Makerbase).

## Development

| Crate | Purpose |
|---|---|
| `crates/mks-protocol` | Pure encoding/decoding of MKS CAN frames, CRC, commands and responses |
| `crates/can-transport` | `CanTransport` trait and adapters (slcan, gs_usb, virtual bus) |
| `crates/mks-sim` | SERVO57D simulator for development without hardware |
| `crates/mks-cli` | Command-line tool for hardware smoke tests (`mks-cli`) |
| `crates/mks-gui` | Desktop application (`mks-can-tester`) |

```sh
cargo build --workspace            # debug build
cargo test --workspace             # run tests (all against the simulator)
cargo run -p mks-gui               # start the GUI
cargo run -p mks-cli -- --help     # CLI help
```

Before pushing, run the same checks as CI:

```sh
cargo fmt --all --check
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
```

Set `RUST_LOG=debug` to enable verbose logging. Work is tracked in
[GitHub issues](https://github.com/mlogaj/MKSCanTester/issues) grouped into milestones M0–M3.
Releases are built by `.github/workflows/release.yml` when a `v*` tag is pushed – see
[Architecture → Release](docs/architecture.md#release).

## License

MIT – see [LICENSE](LICENSE).
