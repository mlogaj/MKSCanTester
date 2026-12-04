# User guide

How to use **MKS CAN Tester** (`mks-can-tester`) to connect to MKS SERVO57D motors over CAN,
move them, change their parameters, record data and run demo sequences.

For wiring and adapter setup see [hardware.md](hardware.md); for the command-line tool see
[cli.md](cli.md).

Contents:

* [Main window](#main-window)
* [Connecting](#connecting) · [Bus scan](#bus-scan)
* [Status panel](#status-panel)
* Tabs: [Control](#control) · [Position](#position) · [Configuration](#configuration) ·
  [Homing](#homing) · [Charts](#charts) · [Sequences](#sequences) · [CAN Log](#can-log)
* [Multiple motors](#multiple-motors)
* [Safety](#safety)
* [Sequence file format](#sequence-file-format)
* [File formats](#file-formats): chart CSV, CAN log CSV, parameter profiles
* [Settings and environment variables](#settings-and-environment-variables)
* [Troubleshooting](#troubleshooting)

## Main window

![Main window with the Control tab](images/control.png)

| Area | Content |
|---|---|
| Top bar | Interface, port/adapter, bitrate, **Connect / Disconnect**, motor ID with the list of found motors, **Scan…**, and the red **STOP** button |
| Left panel | Live status of the selected motor, IO, polling settings ([Status panel](#status-panel)) |
| Tabs | Control, Position, Configuration, Homing, Charts, Sequences, CAN Log |
| Bottom bar | Connection state, TX/RX/error counters, last error, `Esc = STOP` reminder, **About** (version, commit, license) |

All controls that send motion commands are disabled while not connected. Settings (interface,
port, bitrate, motor ID, tab, polling and motion settings, window size) are remembered
between sessions.

## Connecting

1. **Interface:**
   * *slcan (CANable)* – adapter with slcan firmware (a COM port / `/dev/ttyACM*`),
   * *gs_usb (candleLight)* – adapter with candleLight firmware (listed by serial number),
   * *Simulator* – two simulated SERVO57D motors with CAN IDs 1 and 2, no hardware needed.
2. **Port / Adapter:** pick the adapter; CANables are marked `[CANable]`. **Refresh**
   re-lists the devices without opening anything.
3. **Bitrate:** the same as on the motors (driver menu `CanRate`, default 500k).
4. **Connect.** The bottom bar turns green and shows e.g. `Connected – slcan COM5 @ 500k`.
   Status polling of the selected motor starts immediately.

**Disconnect** first sends an emergency stop (`F7H`) to the motors the app controls and then
closes the adapter; closing the window does the same. If the adapter is unplugged or fails,
a red banner shows the reason.

## Bus scan

![Bus scan window](images/scan.png)

**Scan…** opens the scan window. It sends the harmless *read version* request (`40H`) to
every CAN ID in the range (default 1–16, *All* = 1–2047) and lists the motors that answer
with hardware/firmware version, work mode, enable and calibration state. Batches of IDs are
probed in parallel, so 1–16 takes about 0.2 s.

Double-click an ID or press **Select** to make it the active motor; the *N found* drop-down
in the top bar offers the found motors later on. If nothing is found, the window lists the
usual causes – see also [Troubleshooting](#troubleshooting).

## Status panel

The left panel shows the live state of the selected motor:

* **Position** (unit selectable: deg, rev, pulses, encoder counts), **speed** (rpm, CCW
  positive), **angle error**, **state** (stopped, accelerating, full speed, homing, …).
* **Enabled, Running, Stalled** – with **Release protection** (`3DH`) after a stall.
* **Communication** – OK with the response time, or *not responding*.
* **IO** – IN1, IN2, OUT1, OUT2.
* **Polling** – *Interval* (10–500 ms; also the chart sample rate, 10 ms = 100 Hz),
  *Comm timeout* (see [Safety](#safety)), request and missed-response counters.
* **Simulator faults** (only with the simulator): *Lock rotor*, *Mute motor*, *Trip stall
  protection* – to try out the safety functions without hardware.

Values older than a few poll intervals are greyed out; a dash means "not read yet".

## Control

Enable / disable, jog, continuous speed mode and stop (the screenshot above).

* **Enable toggle** (`F3H`) – an enabled driver holds the shaft; motion commands are refused
  while disabled. The tab also shows the **work mode** read from the motor and warns in red
  if it is not a bus mode (`SR_OPEN` / `SR_CLOSE` / `SR_vFOC`), and in orange if the selected
  speed exceeds the mode's limit.
* **Jog** – hold **« CCW** or **CW »** to run at *Jog speed* with acceleration *acc*. The motor
  stops as soon as you release the button (see [jog rules](#safety)).
* **Speed mode** – direction, speed (rpm) and acceleration; **Start** runs continuously
  (`F6H`), **Stop (decelerate)** ramps down. *acc* is the driver's acceleration parameter
  0–255: the speed changes by 1 rpm every (256 − acc) × 50 µs, shown next to the slider
  (e.g. acc 200 ≈ 357 rpm/s); 0 means no ramp.
* **EMERGENCY STOP (Esc)** – `F7H`, stops immediately without a ramp.
* **Limits** – the **soft speed limit** (default on, 1000 rpm) caps every speed sent by the app
  (jog, speed mode, moves, sequences). The manual's absolute maximum is 3000 rpm.

## Position

![Position tab](images/position.png)

Point-to-point moves with unit conversion.

* **Command:** *By pulses (FD/FE)* – distance in microstep pulses (depends on the microstep
  setting), or *By axis (F4/F5)* – encoder counts (16384 per revolution, independent of the
  microstep).
* **Mode:** *Relative* (distance) or *Absolute* (target position).
* **Distance / Position** in degrees, revolutions, pulses or counts; **Speed**,
  **Acceleration**. The *Sends* line previews the exact command (direction, raw value, speed,
  acc). Positive distances turn **CCW**.
* **Move**, or one of the **Quick** buttons (±90°, ±180°, ±1 rev, Go to 0).
* **Move status** follows the move (started → completed / stopped / failed) with target and
  remaining distance; **Stop move** decelerates with *decel. acc* (0 = immediately).
* **Set current position as zero…** (`92H`, asks for confirmation).

The microstep used for the conversions is read from the motor after connecting.

## Configuration

![Configuration tab](images/configuration.png)

All driver parameters of the manual, grouped into *Motor*, *Inputs, keys and display*,
*Protection* and *CAN bus*. They are read automatically after connecting and after selecting
another motor.

* Each row shows the editor (**Value to write**), the **Motor value** last read or
  acknowledged, the state and per-row **Write** / **Read** buttons. Edited rows are
  highlighted.
* **Read all**, **Write changed (n)** (confirmation lists the changes), **Discard changes**.
* **CAN ID** and **CAN bitrate** (marked `(!)`) ask for confirmation and are always written
  last. After a CAN ID change the app follows the motor to its new ID. After a bitrate change
  the app disconnects and selects the new bitrate – reconnect to continue.
* Parameters that must not change while the motor moves are locked while it runs.
* **Save profile…** stores the read/edited values in a JSON file
  ([format](#parameter-profile-json)). **Load profile…** shows the file's metadata and how
  many values differ from the motor; then **Apply to motor** (writes every value, with
  progress) or **Load into editors** (review, then *Write changed*). CAN ID and bitrate of a
  profile are skipped unless you tick *Include CAN ID and bitrate (dangerous)*, so the motor
  stays reachable.
* **Restore defaults…** – factory reset of the driver (`3FH`), with confirmation. The
  driver restarts; CAN ID and bitrate return to 1 / 500K (the app selects ID 1), and the
  work mode to `CR_vFOC` (pulse mode) – write a bus mode (`SR_vFOC`) afterwards. Save a
  profile first if you want to go back.

## Homing

![Homing tab](images/homing.png)

* **Limit / home switches** – live state of IN_1 (home / left limit) and IN_2 (right limit).
* **Go home (91H)** – *Return to zero* searches the origin with the configured method (home
  switch, mechanical limit or single turn); *Coordinate zeroing* runs straight to the known zero
  point (needs a previous return to zero). **Stop (F7H)** aborts – the manual has no other stop
  for homing. **Read home status (3BH)**, **Set current position as zero…**
* **Homing parameters** (right) – trigger level, direction, speed, end limit and method
  (`90H`), origin offset and homing current (`94H`), single-turn zero return (`9AH`), limit
  port remapping (`9EH`). Each group has its own **Read** / **Write**. After writing `90H`
  run a go home once (manual 7.3.2).
* **Encoder calibration (80H)** – see the [warning](#safety). The button opens a dialog that
  only starts after you confirm that the motor is unloaded.

## Charts

![Charts tab](images/charts.png)

Three stacked plots with a shared time axis: **position** (own unit), **speed** (rpm) and
**angle error** (deg). During a move from the Position tab the target is drawn as a dashed
line.

* **Window:** 10 s, 30 s, 60 s, 5 min, All. The plots follow the newest data while live.
* **Pause** freezes the view (data keeps being collected and recorded) and enables zoom
  (mouse wheel, right-drag a box) and pan (drag). **Reset view** restores the window.
  **Clear** removes the plotted data.
* **Start recording…** writes a CSV file while running ([format](#chart-recording-csv));
  *Format* selects Standard (`,` and decimal point) or Regional (`;` and decimal comma, for
  spreadsheets with a comma decimal separator).
* The sample rate equals the poll interval in the status panel (10 ms = 100 Hz).

## Sequences

![Sequences tab running a sequence](images/sequences.png)

Scripted demos written in YAML.

* **Built-in:** five examples – *Back and forth*, *90-degree stepping*, *Speed ramp*, *Sine
  speed profile*, *Homing demo* (the files are also in the `sequences/` folder of the release).
* **Open file… / Save as…** – load or save your own `.yaml` file. The editor validates while
  you type and shows errors with line numbers; the right side lists the compiled steps.
* **Player:** **Run**, **Pause** (takes effect after the current step; motion already started
  runs to its end), **Resume**, **Stop** (stops the sequence and decelerates the motors). The
  current step is highlighted and the log lists every step with timestamps.
* Speeds above the soft speed limit are rejected when the sequence is compiled, not silently
  reduced.
* Global **STOP / Esc**, the communication-timeout stop and disconnecting abort a running
  sequence immediately.

The format is described in [Sequence file format](#sequence-file-format).

## CAN Log

![CAN Log tab](images/can_log.png)

Every frame sent and received, decoded.

* Columns: time (ms since the app started), direction, CAN ID, DLC, data (hex), CRC check, decoded
  meaning.
* **Pause** freezes the table only – frames keep being recorded. **Clear**, **Auto-scroll**,
  **Buffer** size (ring buffer, default 10 000 frames).
* Filters: direction, ID, command, free-text **Search**, and **Hide polling** (hides the
  status queries of the poller and their answers).
* **Export CSV…** – all buffered or only the shown frames ([format](#can-log-csv)). Right-click
  a row to copy it or load it into the raw sender.
* **Raw sender** – CAN ID and data bytes in hex; **Append CRC automatically** adds the
  checksum byte. The preview decodes what will be sent. Raw frames bypass all range and
  safety checks of the app – use with care. **History** recalls earlier frames.

## Multiple motors

The tabs and the status panel always address the **selected motor** (Motor ID in the top
bar). Additional motors can be **watched** at the same time:

* **Motor list** – the collapsible *Motors (N)* section at the top of the status panel.
  Add motors by ID or with **Add found (k)** after a bus scan; click a row to select that
  motor, `x` removes it. Each row shows enabled / running / stalled, position, speed and
  the age of the last answer (or *lost*). The selected motor is always watched; the list is
  saved (max. 16 motors).
* **Polling budget** – the selected motor is polled every *Interval*; all other watched
  motors share one background round per interval and are polled in turn, each at most every
  max(4 × interval, 200 ms). The bus load therefore stays bounded (at most two poll rounds
  per interval) however many motors are watched. Switching the selection keeps the data of
  the other motors.
* **Charts** – with two or more watched motors a *Motors:* row appears; tick motors to
  overlay them (one colour per motor, legend). CSV recording and the target line cover the
  selected motor only.
* **Sequences** – `motor: <id>` per step, `parallel:` steps for (synchronised) multi-motor
  starts and `wait_complete: { motor: all }`; see the [format](#sequence-file-format) and
  the built-in *Two motors* example.

## Safety

The app follows these rules – know them before moving a real motor.

* **STOP / Esc.** The red **STOP** button and the **Esc** key (works even while a text field
  has focus) abort a running sequence and send an emergency stop `F7H` to the selected motor,
  every watched motor and every motor of the sequence (each individually, so a missing
  answer shows in the CAN log), followed by one `F7H` to broadcast ID 0 – executed by every
  motor on the bus, so unwatched motors stop too. Motors left in sync mode by a `parallel`
  step get `4AH 00`. `F7H` stops without a ramp – at high speed with a large load this is a
  hard stop.
* **Communication loss.** If the motor stops answering (at least 3 polls in a row fail
  **and** nothing was received for the *Comm timeout*, default 1000 ms) while it may be moving
  – a motion command was sent since the last good answer, or it last reported "running" – the
  app sends **one emergency stop** (to all watched and sequence motors, as STOP does) and
  aborts a running sequence. Background motors are polled less often, so their loss is
  detected later (about comm timeout + 3 background poll periods). If the bus itself is broken
  this frame may not arrive; the driver's own protections (stall protection, heartbeat
  timeout) are the second line of defence.
* **Jog** runs only while a jog button is held. It stops (decelerating) when you release
  the button, move the pointer off it, the window loses focus, you switch to another tab, or
  you select another motor. After such a stop it restarts only on a new press.
* **Speed mode** started on the Control tab keeps running when you switch tabs (it is an
  explicit continuous command); it is stopped when you select another motor.
* **Disconnect / close** send an emergency stop before the adapter is closed.
* **Soft speed limit** caps all speeds (default 1000 rpm); the work mode limits the speed
  further (`SR_OPEN` 400 rpm, `SR_CLOSE` 1500 rpm).
* **Encoder calibration** (`80H`) turns the motor by itself, and there is no command to abort
  it. **The motor must be unloaded** (nothing attached to the shaft). The app starts it only
  after you tick the confirmation box. A wrong calibration makes the motor misbehave in
  closed-loop modes – re-run it unloaded.
* **Factory reset, set zero, CAN ID and bitrate changes** ask for confirmation.
* The **raw sender** in the CAN Log bypasses all of the above checks.

## Sequence file format

A sequence is a YAML file:

```yaml
name: Back and forth                 # required, shown in the player
description: One revolution forward and back, three times.   # optional
defaults:                            # optional, used when a step does not say otherwise
  speed: 600                         # rpm for moves (default 300)
  acc: 240                           # acceleration 0..=255 (default 200, 0 = no ramp)
  unit: rev                          # deg (default) | rev | pulses | counts
  mode: axis                         # axis (F4/F5, default) | pulses (FD/FE)
  motor: 1                           # default motor (otherwise the selected motor)
steps:
  - enable
  - loop:
      count: 3
      steps:
        - move_rel: { distance: 1 }
        - wait_complete: { timeout_ms: 10000 }
        - wait: 300
        - move_rel: { distance: -1, speed: 300 }
        - wait_complete
```

A step is either a bare name (`- enable`) or a map with the step name as its only key and
the parameters as value. Unknown keys are errors.

| Step | Parameters | What it does |
|---|---|---|
| `enable` / `disable` | `motor` | `F3H`; done when acknowledged |
| `speed` | `rpm` (1–3000, ≤ soft limit), `dir` (`cw` default / `ccw`), `acc`, `motor` | Speed mode `F6H`; done when the motor reports "started" – it keeps running |
| `move_rel` | `distance`, `unit`, `speed`, `acc`, `mode`, `motor` | Relative move (`F4H`/`FDH`); positive = CCW; done when "started" |
| `move_abs` | `position`, `unit`, `speed`, `acc`, `mode`, `motor` | Absolute move (`F5H`/`FEH`); done when "started" |
| `wait_complete` | `timeout_ms` (default 30000), `motor` | Waits until the running move / homing / stop of the motor has finished; returns at once in speed mode |
| `wait` | `ms` – or the short form `wait: 500` | Fixed delay (max. 1 hour) |
| `stop` | `acc` (0 = immediately), `timeout_ms` (default 10000), `motor` | Stops what runs (speed mode / move: speed 0 with `acc`; homing: `F7H`) and waits for standstill |
| `home` | `motor` | Go home `91H` with the parameters set on the driver (Homing tab); done when started |
| `set_zero` | `motor` | Sets the current position as zero (`92H`) |
| `loop` | `count` (≤ 10000), `steps` | Repeats the nested steps |
| `parallel` | `sync` (default `true`), `steps` – or the short form `parallel: [...]` | Starts one `move_rel` / `move_abs` / `speed` per motor together. `sync: true` uses sync mode: `4AH 01` to each motor, the motion commands (answered "sync received"), one `4BH` to ID 0 starts all, then `4AH 00`. `sync: false` sends the commands back to back. Motions continue in the background |

* `wait_complete: { motor: all }` (or `motor: all` next to it) waits for every motor the
  sequence has addressed and fails as soon as one motion fails. `motor: all` is not allowed
  on other steps.

* `motor: <id>` may also be written as a second key next to the step name:

  ```yaml
  - home:
    motor: 2
  ```

* A motion that fails in the background (refused, stall, end limit, emergency stop seen on the
  bus, disabled) fails the sequence, as does any failed step or timeout. When a sequence fails
  or is stopped, the player stops every motor it was moving.
* Limits: at most 10 000 compiled steps; distances are checked against the raw ranges of the
  manual.
* The five built-in sequences in
  [`crates/mks-gui/sequences/`](../crates/mks-gui/sequences) are good starting points.

## File formats

### Chart recording (CSV)

RFC 4180, CRLF line endings, one header line, then one row per poll round:

```text
time_s,position_counts,position_deg,speed_rpm,angle_error_deg
0.012,16384,360.0000,120,0.0703
```

* `time_s` – seconds since the recording started.
* `position_counts` – accumulated encoder value (16384 per revolution).
* `position_<unit>` – the same position in the unit selected when the recording started
  (`deg`, `rev`, `pulses`, `counts`).
* `speed_rpm` – CCW positive. `angle_error_deg` – angle error in degrees.
* A field is empty if its answer was missing in that round.
* *Regional* format: `;` as separator and decimal commas.

### CAN log (CSV)

RFC 4180, CRLF line endings:

```text
time_ms,dir,id,dlc,data_hex,crc_ok,description
1520.412,TX,0x001,3,F3 01 F5,true,enable motor
1521.020,RX,0x001,3,F3 01 F5,true,enable: success
```

`time_ms` – milliseconds since the app started; `dir` – `TX`/`RX`; `crc_ok` – the checksum byte of the
MKS protocol is correct.

### Parameter profile (JSON)

```json
{
  "format": "mks-can-tester-profile",
  "format_version": 1,
  "app_version": "0.1.0",
  "motor_id": 1,
  "created": "2026-12-04T10:15:00Z",
  "parameters": {
    "work-mode": { "mode": "SR_vFOC" },
    "current": { "milliamps": 3200 },
    "respond": { "respond": true, "active": true }
  }
}
```

Parameter and field keys are those of the Configuration tab; choices are stored by label (a
number is accepted too), flags as booleans. Unknown parameters are ignored with a warning, so
profiles stay usable across app versions. Only the parameters present in the file are
applied.

## Settings and environment variables

Settings are stored by the app (Windows: `%APPDATA%\MKS CAN Tester\data\app.ron`; Linux:
the application data directory under `~/.local/share`). Delete the file to reset everything.

| Variable | Builds | Effect |
|---|---|---|
| `RUST_LOG=debug` (or `info`, `mks_gui=trace`, …) | all | Log output to the console (start the app from a terminal) |
| `MKS_GUI_AUTOCONNECT=sim` | all | Select the simulator and connect at startup. Only `sim` is accepted – a real adapter is never opened automatically |
| `MKS_GUI_SCAN_ON_START=1` | all | Open the scan window and scan once connected |
| `MKS_GUI_TAB=<tab>` | debug | Start on a tab: `control`, `position`, `configuration`, `homing`, `charts`, `sequences`, `can_log` |
| `MKS_GUI_SEQUENCE=<name>` | debug | Load a built-in sequence (e.g. `back_and_forth`) and run it once connected |
| `MKS_GUI_CAN_LOG_DEMO=1` | debug | Send a few demo frames after connecting |
| `MKS_GUI_WATCH=2[,3]` | debug | Add motors to the watch list at startup |

Example (PowerShell): `$env:MKS_GUI_AUTOCONNECT='sim'; .\mks-can-tester.exe`

## Troubleshooting

### Nothing found on scan / "no response"

* **Bitrate:** adapter and motors must use the same bitrate (driver menu `CanRate`).
* **Power:** the motor needs its 12–24 V supply; USB power of the adapter is not enough.
* **Wiring:** CAN_H and CAN_L swapped? Common ground connected? Measure ≈ 60 Ω between CAN_H and
  CAN_L with power off ([termination](hardware.md#termination-120-ω)).
* **CAN ID:** the motor's ID (menu `CanID`) must be inside the scanned range – try *All*.
* **Responses disabled:** with `CanRSP` = Disable (`8CH`) the motor does not answer. Enable
  it on the driver.
* **Wrong adapter / firmware:** a candleLight adapter has no COM port and an slcan adapter is
  not listed under gs_usb – see [Which firmware do I have?](hardware.md#which-firmware-do-i-have).
* **Adapter busy:** another program (Cangaroo, python-can, a serial terminal) holds the port.
* With candleLight, an error *no ACK* means that no other node acknowledged the frames –
  nothing listening, wrong bitrate, or broken wiring.

### Motor answers but does not move

* Work mode is `CR_…` (pulse mode) – the Control tab shows it in red. Set `SR_vFOC`.
* Motor disabled – enable it on the Control tab.
* Stall protection tripped (*Stalled = yes*) – remove the cause, then **Release protection**.
* End limit or homing parameters block the motion – check the Homing tab.
* The speed is capped by the soft speed limit or the work mode.

### CRC errors (CAN Log column CRC = FAIL)

The last byte of every MKS frame is a checksum. Occasional failures point to electrical
problems (missing termination, long unshielded stubs, missing ground). A motor that always
answers with a bad checksum may use a different check mode (driver menu `CanCRC`) – set it
back to the default checksum.

### Bus-off / error passive (candleLight)

The adapter's CAN controller stopped transmitting after too many errors. Typical causes: wrong
bitrate, missing termination, CAN_H/CAN_L swapped, no other node powered. Fix the cause, then
**Disconnect** and **Connect** again (reconnecting resets the controller). The slcan firmware
does not report these errors – frames are silently not delivered.

### "Not responding" / emergency stop during a move

The communication-timeout rule fired (see [Safety](#safety)). Check the cabling, the motor
supply (brown-out under load), and that the poll interval is not set lower than the bus can
handle (many motors at 125k). Increase *Comm timeout* only if the bus is known to be slow.

### Wrong direction

In bus modes the driver's `Dir` setting has no effect (it applies to the pulse interface
only); the direction comes from each command. If the motor turns the "wrong" way for your
mechanics, swap the wires of **one** motor phase (A+ ↔ A−) with the power off, or use the
opposite direction / sign in the app. Re-run the encoder calibration after rewiring the motor.

### The app cannot open the adapter

* Windows + candleLight: WinUSB driver missing – see [Windows drivers](hardware.md#windows-drivers).
* Linux: permissions – `dialout` group (slcan) or the udev rule (candleLight), see
  [Linux notes](hardware.md#linux-notes).
* Unplug and replug the adapter, then **Refresh**.
