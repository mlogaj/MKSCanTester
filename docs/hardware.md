# Hardware setup

This guide covers wiring an **MKS CANable Pro** USB–CAN adapter to one or more
**MKS SERVO57D_CAN** drivers (the SERVO42D_CAN is wired the same way), powering the
motor, preparing the driver for bus control, and installing the adapter on Windows or Linux.

> **Safety first.** A SERVO57D can produce a lot of torque. Clamp the motor, keep fingers and
> cables away from the shaft, and run the first tests without a load. Know where the **STOP**
> button is (or press **Esc**) before you move anything – see
> [Safety](user-guide.md#safety).

Contents:

1. [What you need](#what-you-need)
2. [Wiring](#wiring)
3. [Power supply](#power-supply)
4. [Preparing the driver](#preparing-the-driver-can-id-bitrate-work-mode)
5. [Adapter firmware: slcan vs. candleLight](#adapter-firmware-slcan-vs-candlelight)
6. [Windows drivers](#windows-drivers)
7. [Linux notes](#linux-notes)
8. [First connection checklist](#first-connection-checklist)

## What you need

| Item | Notes |
|---|---|
| MKS SERVO57D_CAN (or SERVO42D_CAN) with stepper motor | Firmware V1.0.9 protocol (the app talks the protocol of the *MKS SERVO42D/57D CAN User Manual V1.0.9*) |
| MKS CANable Pro (or another CANable / CANable 2.0) | Running **slcan** or **candleLight** firmware – both are supported |
| DC power supply 12–24 V | Sized for the motor; see [Power supply](#power-supply) |
| Twisted-pair cable for CAN_H / CAN_L, plus a ground wire | Shielded twisted pair recommended by MKS |
| 120 Ω resistors (if your boards do not have switchable termination) | One at each end of the bus |
| USB cable | Data cable, not a charge-only cable |

## Wiring

```text
  PC ──USB── CANable Pro                          SERVO57D #1            SERVO57D #2 (last)
            ┌────────────┐                       ┌────────────┐          ┌────────────┐
            │ CAN_H  ────┼───────────────────────┼─ CANH ─────┼──────────┼─ CANH      │
            │ CAN_L  ────┼───────────────────────┼─ CANL ─────┼──────────┼─ CANL      │
            │ GND    ────┼───────────────────────┼─ GND  ─────┼──────────┼─ GND       │
            │ [120 Ω ON] │                       │ [120 Ω OFF]│          │ [120 Ω ON] │
            └────────────┘                       └─────┬──────┘          └─────┬──────┘
                                                  V+ / GND                V+ / GND
                                                 12–24 V supply          12–24 V supply
```

* **CAN_H ↔ CANH, CAN_L ↔ CANL.** Never cross them. Use a twisted pair for the two signals.
* **GND ↔ GND.** The CANable Pro is *galvanically isolated* (ADM3053 isolated transceiver);
  its CAN-side ground (`GND` on the CAN terminal, `GNDA` in the schematic) is not connected
  to USB ground. Connect it to the driver's ground (the `GND` of its CAN terminal or the
  power supply ground), otherwise the transceivers have no common reference. MKS: *"the
  host controller and the motor must share a common ground"*.
* **One line, no star.** With several motors, daisy-chain them along one cable (short stubs
  only) and keep the adapter at one end.
* The CANable Pro CAN terminal is a 3-pin screw terminal; on the MKS CANable Pro V1.0
  schematic it is `J3` with pin 1 = CAN_L, pin 2 = CAN_H, pin 3 = GND (isolated). Always go by
  the labels printed on your board.
* The SERVO57D CAN signals (CANH, CANL, GND) are on the driver's screw terminal block;
  see *Part 1.4 Interface Description* and *Part 2.3 CAN wiring method* of the MKS manual.

### Termination (120 Ω)

A CAN bus needs one 120 Ω resistor **at each of its two ends** – here: at the adapter and at
the last motor. Motors in the middle must have their termination off.

* **SERVO57D:** DIP switch **SW1, pin 1 = "CAN 120 Ω terminating resistor"** (ON = resistor
  connected; the switches are OFF by default). The SERVO42D uses a jumper (shorting cap).
* **MKS CANable Pro:** the board has a 120 Ω resistor between CAN_H and CAN_L that is
  connected with a jumper (shorting cap) – fit the cap to enable termination (on the
  MKS CANable Pro V1.0 schematic: `R1` 120 Ω in series with jumper `J4`; MKS describes it as
  *"enable/disable the terminal resistance through the short-circuit cap"*). On some boards
  the jumper header is not populated; then add an external 120 Ω resistor across CAN_H and
  CAN_L at the adapter terminal.
* MKS notes that for a *single* motor on a short cable the bus also works without
  termination. Terminate anyway – it costs nothing and avoids hard-to-find errors.

**Check:** with all devices **powered off**, measure the resistance between CAN_H and CAN_L.

| Reading | Meaning |
|---|---|
| ≈ 60 Ω | Correct: two 120 Ω in parallel |
| ≈ 120 Ω | Only one terminator |
| ≈ 40 Ω or less | Too many terminators (three or more) |
| open / very high | No termination, or a broken wire |

## Power supply

* The SERVO57D runs from **12–24 V DC** (connect to the driver's `V+` / `GND` power
  terminal, observe polarity). 24 V gives the best high-speed torque.
* The working current is set on the driver (menu `Ma`, or the Configuration tab: *Working
  current*); the SERVO57D default is 3200 mA, max. 5200 mA. Size the supply for the sum of
  all motors (a 24 V / 5 A supply is comfortable for one SERVO57D), and prefer one supply with a
  short, thick ground connection for all drivers.
* **USB power is not enough** – the adapter is powered from USB, the motor is not. A motor
  without supply does not answer on the bus.
* Switch the supply off before (dis)connecting the motor phase wires. Never unplug the motor
  while the driver is powered.

## Preparing the driver (CAN ID, bitrate, work mode)

All of these can be set on the driver's OLED display with its three keys, or – once the
motor answers on the bus – in the app's **Configuration** tab.

Keys: **Menu** enters / leaves the menu, **Next** moves to the next item, **Enter** opens an
item and confirms a value.

| Menu item | Set to | Why |
|---|---|---|
| `Mode` | **`SR_vFOC`** (or `SR_CLOSE` / `SR_OPEN`) | Bus control. The factory default `CR_vFOC` is *pulse* control; in a `CR_…` mode the driver answers on the bus but **refuses enable and motion commands** |
| `CanRate` | `500K` (default) | Must equal the bitrate selected in the app. 125K / 250K / 500K / 1M are supported |
| `CanID` | `01`, `02`, … | Unique per motor on the bus. The menu offers 1–16; larger IDs (up to 2047) only via the bus (Configuration tab) |
| `CanRSP` | `Enable` (default) | With responses disabled, the driver does not answer motion commands and the app cannot track them |
| `CAL` | run once, motor **unloaded** | Encoder calibration; required once after assembly. The motor turns by itself |

Work modes and their limits (manual, part 3.2):

| Mode | Control | Max. speed | Current |
|---|---|---|---|
| `SR_OPEN` | Bus, open loop (no encoder) | 400 rpm | fixed (`Ma`) |
| `SR_CLOSE` | Bus, closed loop | 1500 rpm | fixed (`Ma`) |
| `SR_vFOC` | Bus, FOC closed loop | 3000 rpm | self-adapting, max. `Ma` |

In the app, the Control tab shows the work mode read from the motor and warns if it is not
a bus mode.

**Changing CAN ID or bitrate from the app:** in the Configuration tab, *CAN ID* and *CAN
bitrate* are written last and ask for confirmation. After a CAN ID change the app follows
the motor to its new ID; after a bitrate change the app disconnects and selects the new
bitrate in the top bar – reconnect to continue. If the bus has several motors, all of them
must use the same bitrate.

## Adapter firmware: slcan vs. candleLight

The CANable / CANable Pro can run one of two firmwares; the application supports both.

| | slcan | candleLight (gs_usb) |
|---|---|---|
| USB device | Virtual COM port (CDC ACM), `16D0:117E` | Vendor-specific USB device, `1D50:606F` |
| Protocol | ASCII (Lawicel) over the serial port | Binary `gs_host_frame`s on bulk endpoints, setup via control requests |
| App interface | "slcan (CANable)" / `mks-cli -i slcan -p COM5` | "gs_usb (candleLight)" / `mks-cli -i gsusb -p <serial or index>` |
| Windows driver | Built-in `usbser` | WinUSB (see below) |
| Linux | `/dev/ttyACM*` | Kernel `gs_usb` driver (detached automatically while the app uses the adapter) |
| Bus errors | Only via the adapter's status command | Error frames (bus off, error passive, no ACK) reported as they happen |
| TX confirmation | None | Each sent frame is echoed by the adapter; missing echoes are reported |

candleLight gives better diagnostics; slcan is the most common factory firmware.

With candleLight the bit timing is computed from the CAN clock and register limits the
adapter reports (`BT_CONST`), with an 87.5 % sample point – e.g. 48 MHz (STM32F042, CANable /
CANable Pro V1.0): 500 kbit/s = prescaler 6, 16 tq, 1+13+2.

### Which firmware do I have?

* **Windows:** open the Device Manager. slcan appears under *Ports (COM & LPT)* as a *USB
  Serial Device (COMx)*; candleLight appears under *Universal Serial Bus devices* as e.g.
  *canable gs_usb* (or as an unknown device without a driver). *Properties → Details →
  Hardware Ids* shows the VID/PID from the table above.
* **Linux:** `lsusb` shows `16d0:117e` (slcan) or `1d50:606f` (candleLight).
* **Either:** `mks-cli ports` lists serial ports (CANables marked) and gs_usb adapters;
  in the app the port list marks CANables with `[CANable]`, and the *gs_usb (candleLight)*
  interface lists candleLight adapters.

### Changing the firmware

Both firmwares can be flashed with the [CANable updater](https://canable.io/updater/)
(Chrome/Edge, WebUSB) or with `dfu-util`; the adapter must be put into DFU (bootloader) mode
first – see your adapter's manual (MKS: [CANable-MKS](https://github.com/makerbase-mks/CANable-MKS)).
candleLight sources: [candleLight_fw](https://github.com/candle-usb/candleLight_fw) (board
`canable` for the CANable / CANable Pro V1.0).

## Windows drivers

* **slcan:** no driver installation – Windows 10/11 binds its built-in `usbser` driver and
  the adapter gets a COM port.
* **candleLight:** the app accesses the adapter through **WinUSB** (via the pure-Rust `nusb`
  crate; no libusb or extra DLL).
  * candleLight firmware contains Microsoft OS descriptors (compatible ID `WINUSB`), so
    Windows binds WinUSB automatically on first plug-in – no installation needed.
  * Windows reads these descriptors only the first time it sees a VID/PID/revision. If the
    adapter was plugged in before with another firmware or driver, uninstall the device in the
    Device Manager (tick *delete the driver*) and replug it – or use Zadig.
  * Old firmware builds without the descriptors show up as an unknown device. Install WinUSB
    with [Zadig](https://zadig.akeo.ie/): *Options → List All Devices*, select the adapter
    (`1D50:606F`, interface 0 on composite devices), choose **WinUSB**, *Replace Driver*.
    Updating the firmware is the better fix.
  * "WinUSB driver not installed" or "in use by another program" when connecting: check the
    driver as above and close other CAN tools (Cangaroo, python-can, …) that hold the adapter.
* Only one program can use the adapter at a time – this applies to both firmwares.

## Linux notes

* **slcan** adapters appear as `/dev/ttyACM0`, `/dev/ttyACM1`, …. Your user needs access to
  serial ports – on Debian/Ubuntu/Fedora join the `dialout` group (Arch: `uucp`), then log
  out and in again:

  ```sh
  sudo usermod -aG dialout "$USER"
  ```

  If `ModemManager` is installed it may probe new ttyACM devices for a few seconds after
  plug-in; wait or disable it for the adapter.
  (Alternatively use the kernel's SocketCAN with `slcand` – the app talks slcan directly and
  does not need it.)
* **candleLight** adapters are accessed directly over USB. Allow your user to open the
  device with a udev rule, e.g. `/etc/udev/rules.d/70-candlelight.rules`:

  ```text
  # CANable / CANable Pro with candleLight firmware (gs_usb)
  SUBSYSTEM=="usb", ATTRS{idVendor}=="1d50", ATTRS{idProduct}=="606f", MODE="0660", GROUP="plugdev", TAG+="uaccess"
  ```

  ```sh
  sudo udevadm control --reload-rules && sudo udevadm trigger
  ```

  then replug the adapter (and make sure you are in the `plugdev` group, or rely on `uaccess`
  for the logged-in desktop user). While the app uses the adapter it detaches the kernel
  `gs_usb` driver; the `can0` SocketCAN interface disappears and comes back when the app
  closes the adapter (or after replugging).
* The GUI needs a desktop session (X11 or Wayland). The CLI works over SSH.

## Tested configuration

The app was verified with a SERVO57D_CAN (firmware 1.0.6, `Mode` SR_vFOC, microstep 32,
500 kbit/s, CAN ID 1) and an MKS CANable Pro that shipped with **candleLight** firmware
(appears as *candleLight USB to CAN adapter*, 1D50:606F; Windows 11 bound WinUSB
automatically, no Zadig needed). Firmware 1.0.6 does not answer `38H` (bus voltage /
current) – the app shows "n/a" for it.

## First connection checklist

1. Motor power on, display shows the angle; `Mode` = `SR_vFOC`, `CanRate` = `500K`,
   `CanID` = 1.
2. CAN_H / CAN_L / GND wired, ≈ 60 Ω between CAN_H and CAN_L (power off).
3. Adapter plugged in; in the app choose the interface and port/adapter, bitrate 500k,
   **Connect**.
4. **Scan…** → the motor appears with its firmware version and work mode.
5. Continue with the [user guide](user-guide.md). If nothing is found, see
   [Troubleshooting](user-guide.md#troubleshooting).
