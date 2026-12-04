# Changelog

All notable changes to this project are documented in this file.
The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and the
project uses [Semantic Versioning](https://semver.org/).

## [0.1.0] – not yet released

First release: a desktop application and a command-line tool for testing and demonstrating
MKS SERVO57D_CAN stepper motors through an MKS CANable Pro (slcan or candleLight firmware),
with a built-in simulator.

### Added

- **Workspace and CI** (#1) – Cargo workspace with five crates, pinned stable toolchain
  (Rust 1.95), CI on Windows and Linux (`fmt`, `clippy -D warnings`, tests).
- **`mks-protocol`** (#2) – frames, checksum, typed commands and responses of the *MKS
  SERVO42D/57D CAN User Manual V1.0.9*, human-readable frame descriptions, unit conversions;
  pure and panic-free.
- **`CanTransport` trait and slcan transport** (#3) – Lawicel ASCII over a serial port with
  background reader/writer threads, CANable port detection.
- **Virtual CAN bus and SERVO57D simulator** (#4) – deterministic motor model (speed mode,
  moves, homing, calibration, stall protection, response modes) and fault injection (locked
  rotor, mute/drop replies, bad checksum, delay).
- **CLI `mks-cli`** (#5) – `ports`, `scan`, `status`, `enable`, `speed`, `move`, `stop`,
  `estop`, `read`, `raw`, `monitor`; emergency stop on Ctrl+C; works with `-i sim`.
- **Main window** (#6) – connection panel (interface, port, bitrate), status bar, global
  **STOP** button and `Esc` shortcut, emergency stop on disconnect and exit, persisted
  settings.
- **Bus scan** (#7) – batched `40H` probing of an ID range, version/work mode/enable/
  calibration of every motor, motor selection.
- **Status panel** (#8) – live position, speed, angle error, state, enable/stall, IO,
  configurable polling (10–500 ms) and the communication-timeout safety stop.
- **Motion control** (#9) – enable/disable, press-and-hold jog with stop rules, speed mode,
  decelerating and emergency stop, soft speed limit, work-mode check.
- **Position control** (#10) – relative/absolute moves by pulses (`FD/FE`) or axis
  (`F4/F5`) in degrees, revolutions, pulses or counts, quick moves, move tracking, set zero.
- **CAN log** (#11) – decoded TX/RX log with filters, pause, 10 000-frame ring buffer, CSV
  export, raw frame sender with automatic checksum.
- **gs_usb (candleLight) transport** (#12) – pure-Rust USB access (`nusb`, WinUSB on
  Windows), bit timing from the adapter's constants, bus error and TX echo reporting.
- **Configuration tab** (#13) – every driver parameter with read/write, change tracking,
  confirmations for CAN ID/bitrate, JSON parameter profiles, factory reset.
- **Homing** (#14) – go home and coordinate zeroing, homing/limit/single-turn parameters,
  limit switch state, set zero, encoder calibration behind a mandatory confirmation.
- **Charts** (#15) – live position, speed and angle-error plots up to 100 Hz, pause with
  zoom/pan, CSV recording (standard or regional format).
- **Sequences** (#16) – YAML sequence format with validation and line-numbered errors,
  player with run/pause/resume/stop, five built-in demo sequences.
- **Multi-motor support** (#17) – watched-motor list with per-motor telemetry and a bounded
  polling budget, STOP / comm-loss stop for all watched motors plus broadcast `F7H`, chart
  overlay of several motors, `parallel` sequence steps with sync mode (`4AH`/`4BH`) and
  `wait_complete: { motor: all }`, built-in *Two motors* sequence.
- **Release pipeline and documentation** (#18) – GitHub Actions release workflow (Windows
  zip and Linux tar.gz with checksums), application icon, About window with version and
  commit, README, hardware guide, user guide, CLI reference and architecture notes.

### Verified on hardware

SERVO57D_CAN with firmware 1.0.6 via MKS CANable Pro (candleLight / gs_usb firmware,
WinUSB on Windows 11): adapter open and bit timing (48 MHz, 500 kbit/s, sample point
87.5 %), bus scan, all read commands, speed mode start/stop, relative moves and stopping a
running move. Findings fixed during the test:

- The direction bit of `F6H`/`FDH` is `0` = CW, `1` = CCW (the manual's field definition
  says the opposite; its example 11.1.3 is right). CCW increases the encoder value.
- `40H` (read version) on firmware 1.0.6 answers with three firmware bytes and no
  boot-version byte.
- `38H` (bus voltage/current) is not answered by firmware 1.0.6; `mks-cli status` shows
  "n/a" for such values.

[0.1.0]: https://github.com/mlogaj/MKSCanTester/releases/tag/v0.1.0
