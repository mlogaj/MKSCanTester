# Architecture

MKS CAN Tester is a Cargo workspace of five crates. Everything that touches the protocol or
the bus is a library with its own tests; the two binaries are thin.

```text
                 ┌──────────────┐     ┌──────────────┐
                 │   mks-gui    │     │   mks-cli    │      binaries
                 │ (egui app)   │     │ (clap)       │
                 └──────┬───────┘     └──────┬───────┘
          ┌─────────────┼────────────────────┼──────────────┐
          ▼             ▼                    ▼              ▼
   ┌──────────────┐ ┌────────────────────────────┐   ┌──────────────┐
   │   mks-sim    │ │       can-transport        │   │ mks-protocol │
   │ (simulator)  │ │ slcan · gs_usb · virtual   │   │ (pure codec) │
   └──────┬───────┘ └─────────────┬──────────────┘   └──────────────┘
          └── uses ──► virtual_bus ┘  (both use mks-protocol's Frame)
```

| Crate | Purpose |
|---|---|
| [`mks-protocol`](../crates/mks-protocol) | Pure encoding/decoding of MKS CAN frames: `Frame`, checksum, typed `Command` / `Response`, `describe()` for logs, unit conversions. No I/O, never panics on bad input |
| [`can-transport`](../crates/can-transport) | The `CanTransport` trait and its implementations: `slcan` (serial, `serialport`), `gs_usb` (candleLight over USB, `nusb`), `virtual_bus` (in-process) |
| [`mks-sim`](../crates/mks-sim) | SERVO57D simulator: deterministic `SimMotor` model plus a `Simulator` that runs motors on a virtual bus, with fault injection |
| [`mks-cli`](../crates/mks-cli) | `mks-cli`, command-line smoke tests ([cli.md](cli.md)) |
| [`mks-gui`](../crates/mks-gui) | `mks-can-tester`, the egui desktop application |

## Protocol reference

The protocol follows the **MKS SERVO42D/57D CAN User Manual V1.0.9** (Makerbase,
[MKS-SERVO42D-57D / User Manual / V1.0.9](https://github.com/makerbase-motor/MKS-SERVO42D-57D/tree/master/User%20Manual/V1.0.9)).
Section numbers in the source code refer to that manual.

* CAN 2.0A standard frames, CAN ID = motor address (1–2047; 0 = broadcast, never answered).
* `data[0]` = command code, then the parameters (big-endian), last byte = checksum
  `(CAN_ID + sum(data)) & 0xFF` (or the constant `0x6B` if selected with `4CH`).
* Bitrates 125k / 250k / 500k (default) / 1M.
* Motion commands answer "started" (1) and later "completed" (2) or "failed" (0) unless the
  response mode (`8CH`) disables it.

Ambiguities of the manual are marked `TODO(verify)` in `mks-protocol`.

## The `CanTransport` trait

```rust
pub trait CanTransport: Send {
    /// Queues a frame for transmission.
    fn send(&mut self, frame: &Frame) -> Result<(), TransportError>;
    /// Waits up to `timeout` for a received frame (`Ok(None)` on timeout; 0 = poll).
    fn recv(&mut self, timeout: Duration) -> Result<Option<Frame>, TransportError>;
    /// Human-readable description, e.g. "slcan COM5 @ 500k".
    fn describe(&self) -> String;
}
```

`TransportError` distinguishes `Open`, `Disconnected`, `Bus` (bus-off, error passive …),
`Protocol` and `Io`; `is_fatal()` tells whether the transport must be reopened.

## Threading model

```text
 GUI thread (egui)                 worker thread "can-worker"           transport threads
 ─────────────────                 ──────────────────────────           ─────────────────
 App::ui() every frame             owns Box<dyn CanTransport>
   │ WorkerCommand ──────────────► Connect / Disconnect / Send /  ───►  slcan-tx / gs_usb-tx
   │  (crossbeam channel)          SendRaw / Request / EmergencyStop     (write queue)
   │                               recv(5 ms) loop, matches replies  ◄── slcan-rx / gs_usb-rx
   ◄────────────── WorkerEvent ─── Connected, FrameTx/Rx, Response,       (read + decode)
     drained once per frame        Error, Disconnected
                                   + ctx.request_repaint()
```

* **GUI thread** – egui's update loop. It never blocks on I/O: it sends `WorkerCommand`s and
  drains `WorkerEvent`s once per frame. The poller (#8), scanner (#7), parameter engine (#13),
  motion trackers (#9, #10, #14) and the sequence player (#16) are plain state machines driven
  by `tick(now)` and `on_event(&event)` on this thread.
* **Worker thread** (`mks_gui::worker`) – owns the transport. It sends commands, receives
  frames (5 ms receive slices bound the latency of an emergency stop), matches replies to
  outstanding requests by CAN ID and command code (`WorkerHandle::request` →
  exactly one `WorkerEvent::Response`, with timeout), reports every frame for the CAN log and
  wakes the GUI with `request_repaint`. Disconnect sends `F7H` to the given motors before
  closing.
* **Transport threads** – `SlcanTransport` and `GsUsbTransport` each run a reader thread
  (`*-rx`: reads the serial port / bulk IN endpoint, decodes frames into a bounded queue) and
  a writer thread (`*-tx`: encodes and writes queued frames, for gs_usb also tracks TX echoes).
  `send` and `recv` only touch the queues. Fatal errors are passed to the caller through the
  queues; dropping the transport stops and joins both threads.
* **Simulator** – `mks_sim::Simulator` runs its motors on one background thread attached to a
  `VirtualBus` endpoint; the application gets another endpoint, so the simulator uses the same
  worker code path as real hardware.
* The CLI is single-threaded on top of the transport (`client::Client` matches replies the
  same way), plus the Ctrl+C handler.

## Adding a transport

1. Implement `CanTransport` in a new module of `can-transport` (keep the pure codec separate
   from I/O so it can be unit-tested; run blocking I/O on background threads like
   `slcan` / `gs_usb`, and map errors to `TransportError`, fatal ones to `Disconnected` /
   `Open`).
2. Optionally provide device enumeration that does **not** open the device (the GUI calls it on
   *Refresh*).
3. GUI: add a variant to `connection::Interface` (label, `is_available`, whether it uses the
   port field) and one match arm in `connection::open_transport` – that is the only factory.
4. CLI: add the value to `--interface` in `mks-cli/src/args.rs` and open it in
   `mks-cli/src/transport.rs`.
5. Test it against `mks-sim` where possible (e.g. a loopback/mock device as in
   `gs_usb::device`), and document drivers/permissions in [hardware.md](hardware.md).

## Testing strategy

The hardware is optional for development: almost everything is tested against the simulator.

| Level | Where | What |
|---|---|---|
| Unit | `#[cfg(test)]` in every crate | Codecs (slcan ASCII, gs_usb structs, MKS frames incl. the manual's examples), unit conversion, state machines with fake sinks and fake clocks (poller, scanner, jog, trackers, player), YAML parsing/validation, CSV writers |
| Protocol | `crates/mks-protocol/tests` | Round trips of every command/response, malformed input never panics |
| Simulator | `crates/mks-sim/tests` | Kinematics, replies, faults (stall, mute, bad CRC, delay) – deterministic via `SimMotor::tick(now)` |
| CLI | `crates/mks-cli/tests/sim.rs` | Every subcommand in-process against the simulator, exit codes |
| GUI end to end | `crates/mks-gui/tests/*_sim.rs` | The real worker thread + the tab logic + simulated motors on a virtual bus (scan, telemetry, motion, position, config, homing, charts, sequences) |
| GUI rendering | `egui_kittest` tests in the tab modules | Widgets present and reacting (e.g. Charts, Configuration dialogs) |
| Hardware | manual | `mks-cli` smoke tests against a real motor ([cli.md](cli.md)) |

`mks_sim::FaultConfig` injects locked rotor / stall, muted or dropped replies, corrupted
checksums and response delays, so the safety rules (communication timeout, stall handling,
sequence failure) are covered by automated tests. The GUI exposes some of them under
*Simulator faults* in the status panel.

CI (`.github/workflows/ci.yml`) runs `cargo fmt --check`, `cargo clippy -D warnings` and
`cargo test` on Windows and Linux; the release workflow (`release.yml`) builds and packages
the binaries on a `v*` tag.

### Simulator in your own code

```rust
use std::time::Duration;
use can_transport::CanTransport;
use mks_protocol::Command;

let (sim, mut bus) = mks_sim::connect([1, 3]);   // motors on CAN IDs 1 and 3
bus.send(&Command::Enable(true).encode(1)?)?;
let reply = bus.recv(Duration::from_millis(100))?;

// Inject faults at runtime: locked rotor, muted/dropped replies, bad CRC, delay.
sim.handle().set_stall(1, true);
sim.handle().update_faults(3, |f| f.response_delay = Duration::from_millis(50));
```

Simulated motors start in `SR_vFOC`, disabled, at position 0, and answer every command of
`mks-protocol` as the manual describes (motion started → completed, acceleration ramps,
homing, calibration, stall protection, `8CH` response modes, sync mode).

## Release

`.github/workflows/release.yml` runs on a pushed tag `v*` (and manually):

1. builds `mks-can-tester` and `mks-cli` in release mode on `windows-latest` and
   `ubuntu-22.04` and runs the tests,
2. checks that the tag matches the crate version,
3. packages `mks-can-tester-<version>-windows-x86_64.zip` / `…-linux-x86_64.tar.gz` with the
   binaries, README, LICENSE, CHANGELOG, `docs/` and the example `sequences/`, plus a `.sha256`
   per archive,
4. on a tag, creates a GitHub Release with generated notes, the archives and `SHA256SUMS.txt`
   (tags with a `-`, e.g. `v0.2.0-rc1`, become pre-releases). A manual run only uploads the
   archives as workflow artifacts.

To release: bump `version` in the root `Cargo.toml`, update `CHANGELOG.md`, commit, then
`git tag v0.1.0 && git push origin v0.1.0`.

The Windows executable gets its icon and version info from `crates/mks-gui/build.rs`
(`winresource`, `assets/icon.ico`); the commit hash shown in the About window comes from
`git rev-parse --short HEAD` at build time (empty if git is unavailable; override with
`MKS_GIT_HASH`). `assets/make_icon.py` regenerates the icon files.
