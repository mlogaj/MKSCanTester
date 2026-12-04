//! Implementation of the subcommands. Output goes to a `Write` so tests can capture it.

use std::collections::BTreeMap;
use std::io::Write;
use std::time::{Duration, Instant};

use anyhow::{Context, Result, anyhow, bail, ensure};
use can_transport::Frame;
use mks_protocol::{
    Command, Direction, FrameDirection, MAX_SPEED_RPM, MotionStatus, ParamValue, Response, code,
    describe, units,
};

use crate::args::{MoveOpts, MoveTarget, OnOff};
use crate::client::Client;
use crate::error::{CliError, is_interrupted};
use crate::params::{READ_DEFS, ReadKind, lookup};

/// `ports`: lists serial ports and gs_usb (candleLight) adapters without opening them.
pub fn ports(out: &mut dyn Write) -> Result<()> {
    let ports = can_transport::slcan::list_ports().context("cannot list serial ports")?;
    if ports.is_empty() {
        writeln!(out, "No serial ports found.")?;
    }
    for p in ports {
        let mark = if p.likely_canable { "  <- CANable" } else { "" };
        writeln!(out, "{}{mark}", p.label())?;
    }
    // A failing USB enumeration must not hide the serial ports listed above.
    match can_transport::gs_usb::list_devices() {
        Ok(devices) if devices.is_empty() => {}
        Ok(devices) => {
            writeln!(
                out,
                "gs_usb (candleLight) adapters – use `-i gsusb -p <serial or index>`:"
            )?;
            for (i, d) in devices.iter().enumerate() {
                writeln!(out, "  [{i}] {}", d.label())?;
            }
        }
        Err(e) => writeln!(out, "Cannot list gs_usb adapters: {e}")?,
    }
    Ok(())
}

/// `scan`: sends `40H` (read version) to every ID in `from..=to` and lists the answers.
pub fn scan(c: &mut Client<'_>, out: &mut dyn Write, from: u16, to: u16) -> Result<()> {
    ensure!(
        from <= to,
        "--from ({from}) must not be greater than --to ({to})"
    );
    writeln!(
        out,
        "Scanning CAN IDs {from}..={to} on {} …",
        c.describe_transport()
    )?;
    for id in from..=to {
        let frame = Command::ReadVersion.encode(id)?;
        c.send_frame(&frame)?;
    }
    let mut found: BTreeMap<u16, String> = BTreeMap::new();
    let deadline = Instant::now() + c.timeout();
    let expected = usize::from(to - from) + 1;
    while found.len() < expected {
        let left = deadline.saturating_duration_since(Instant::now());
        let Some(frame) = c.recv(left)? else { break };
        if !(from..=to).contains(&frame.id()) || frame.data().first() != Some(&code::READ_VERSION) {
            continue;
        }
        let text = match Response::decode(&frame) {
            Ok(Response::Version(v)) => v.to_string(),
            Ok(other) => other.to_string(),
            Err(e) => format!("invalid reply {frame}: {e}"),
        };
        found.insert(frame.id(), text);
    }
    if found.is_empty() {
        return Err(anyhow!(CliError::NoReply {
            id: from,
            what: format!("scan of IDs {from}..={to}"),
            timeout_ms: c.timeout().as_millis(),
        }))
        .context("no motor answered");
    }
    for (id, text) in &found {
        writeln!(out, "  ID {id:>4}: {text}")?;
    }
    writeln!(out, "{} motor(s) found.", found.len())?;
    Ok(())
}

fn yes_no(b: bool) -> &'static str {
    if b { "yes" } else { "no" }
}

/// `status`: reads the most important live values of the motor.
pub fn status(c: &mut Client<'_>, out: &mut dyn Write) -> Result<()> {
    let version = match c.request(&Command::ReadVersion)? {
        Response::Version(v) => v.to_string(),
        other => other.to_string(),
    };
    let enabled = match optional(c, &Command::ReadEnable)? {
        Some(Response::Enabled(e)) => yes_no(e).to_owned(),
        Some(other) => other.to_string(),
        None => NOT_SUPPORTED.to_owned(),
    };
    let motor = match optional(c, &Command::ReadMotorStatus)? {
        Some(Response::MotorStatus(s)) => s.to_string(),
        Some(other) => other.to_string(),
        None => NOT_SUPPORTED.to_owned(),
    };
    let stalled = match optional(c, &Command::ReadStall)? {
        Some(Response::Stalled(s)) => yes_no(s).to_owned(),
        Some(other) => other.to_string(),
        None => NOT_SUPPORTED.to_owned(),
    };
    let speed = match optional(c, &Command::ReadSpeed)? {
        Some(Response::Speed(rpm)) => format!("{rpm} rpm"),
        Some(other) => other.to_string(),
        None => NOT_SUPPORTED.to_owned(),
    };
    let encoder = match optional(c, &Command::ReadEncoderAddition)? {
        Some(Response::EncoderAddition(v)) => format!(
            "{v} counts ({:.4} rev, {:.2}°)",
            units::encoder_to_revs(v),
            units::encoder_to_degrees(v)
        ),
        Some(other) => other.to_string(),
        None => NOT_SUPPORTED.to_owned(),
    };
    let pulses = match optional(c, &Command::ReadPulses)? {
        Some(Response::Pulses(p)) => p.to_string(),
        Some(other) => other.to_string(),
        None => NOT_SUPPORTED.to_owned(),
    };
    let angle = match optional(c, &Command::ReadAngleError)? {
        Some(Response::AngleError(e)) => format!("{e} ({:.3}°)", units::angle_error_to_degrees(e)),
        Some(other) => other.to_string(),
        None => NOT_SUPPORTED.to_owned(),
    };
    let io = match optional(c, &Command::ReadIo)? {
        Some(Response::Io(s)) => s.to_string(),
        Some(other) => other.to_string(),
        None => NOT_SUPPORTED.to_owned(),
    };
    let power = match optional(c, &Command::ReadVoltageCurrent)? {
        Some(Response::VoltageCurrent {
            millivolts,
            milliamps,
        }) => format!("{:.2} V, {milliamps} mA", f64::from(millivolts) / 1000.0),
        Some(other) => other.to_string(),
        None => NOT_SUPPORTED.to_owned(),
    };

    writeln!(out, "Motor {} ({})", c.id(), c.describe_transport())?;
    let rows = [
        ("Version", version),
        ("Enabled", enabled),
        ("Motor status", motor),
        ("Stalled", stalled),
        ("Speed", speed),
        ("Encoder", encoder),
        ("Pulses", pulses),
        ("Angle error", angle),
        ("IO", io),
        ("Bus power", power),
    ];
    for (k, v) in rows {
        writeln!(out, "  {:<14}{v}", format!("{k}:"))?;
    }
    Ok(())
}

/// The stop form of a position move: the same command with speed 0 (manual 11.1.2, 11.2.2).
fn position_stop(cmd: &Command, acc: u8) -> Command {
    match *cmd {
        Command::MoveRelativePulses { dir, .. } => Command::MoveRelativePulses {
            dir,
            speed: 0,
            acc,
            pulses: 0,
        },
        _ => Command::MoveAbsolutePulses {
            speed: 0,
            acc,
            position: 0,
        },
    }
}

/// Shown for values the firmware does not answer.
const NOT_SUPPORTED: &str = "n/a (no reply – not supported by this firmware?)";

/// Reads an optional status value: a missing reply (command not supported by this
/// firmware, e.g. `38H` on firmware 1.0.6) yields `Ok(None)` instead of an error.
fn optional(c: &mut Client<'_>, cmd: &Command) -> Result<Option<Response>> {
    match c.request(cmd) {
        Ok(r) => Ok(Some(r)),
        Err(e) if matches!(e.downcast_ref::<CliError>(), Some(CliError::NoReply { .. })) => {
            tracing::debug!(
                "no reply to {} – not supported by this firmware?",
                cmd.name()
            );
            Ok(None)
        }
        Err(e) => Err(e),
    }
}

/// `enable on|off`.
pub fn enable(c: &mut Client<'_>, out: &mut dyn Write, state: OnOff) -> Result<()> {
    let on = state == OnOff::On;
    c.request_ack(&Command::Enable(on))
        .context("is the motor in a bus mode (SR_OPEN/SR_CLOSE/SR_vFOC) and not stalled?")?;
    writeln!(
        out,
        "Motor {} {}.",
        c.id(),
        if on { "enabled" } else { "disabled" }
    )?;
    Ok(())
}

fn check_speed(rpm: u16) -> Result<()> {
    ensure!(
        (1..=MAX_SPEED_RPM).contains(&rpm),
        "speed must be 1..={MAX_SPEED_RPM} rpm (got {rpm}); use `stop` to stop"
    );
    Ok(())
}

/// Sends a motion command and checks the first status.
///
/// Returns the first status (`Started`, `Completed` or `SyncReceived`); a refused command is
/// an error.
fn start_motion(c: &mut Client<'_>, cmd: &Command) -> Result<MotionStatus> {
    match c.request(cmd)? {
        Response::Motion {
            status: MotionStatus::Failed,
            ..
        } => bail!(
            "motor {} refused {} (enabled? bus work mode? stalled?)",
            c.id(),
            cmd.name()
        ),
        Response::Motion { status, .. } => Ok(status),
        other => bail!("unexpected reply to {}: {other}", cmd.name()),
    }
}

fn duration_secs(name: &str, secs: f64) -> Result<Duration> {
    Duration::try_from_secs_f64(secs).map_err(|_| anyhow!("invalid {name} {secs} s"))
}

/// Arguments of [`speed`].
#[derive(Debug, Clone, Copy)]
pub struct SpeedArgs {
    /// Speed in rpm.
    pub rpm: u16,
    /// Acceleration.
    pub acc: u8,
    /// Counter-clockwise instead of clockwise.
    pub ccw: bool,
    /// Run time in seconds (`None` = until Ctrl+C).
    pub duration: Option<f64>,
    /// Enable the motor first.
    pub enable: bool,
}

fn enable_first(c: &mut Client<'_>, out: &mut dyn Write) -> Result<()> {
    enable(c, out, OnOff::On)
}

/// `speed <rpm>`: runs until `duration` elapses (normal stop) or Ctrl+C (emergency stop).
pub fn speed(c: &mut Client<'_>, out: &mut dyn Write, args: &SpeedArgs) -> Result<()> {
    let SpeedArgs {
        rpm,
        acc,
        ccw,
        duration,
        enable,
    } = *args;
    check_speed(rpm)?;
    let duration = duration
        .map(|d| duration_secs("--duration", d))
        .transpose()?;
    if enable {
        enable_first(c, out)?;
    }
    let dir = if ccw { Direction::Ccw } else { Direction::Cw };
    let cmd = Command::SpeedMode {
        dir,
        speed: rpm,
        acc,
        run_time: None,
    };
    let result = c.run_motion(|c| {
        start_motion(c, &cmd)?;
        writeln!(
            out,
            "Motor {} running {} at {rpm} rpm (acc {acc}). {}",
            c.id(),
            if ccw { "CCW" } else { "CW" },
            match duration {
                Some(d) => format!(
                    "Stopping after {:.1} s, Ctrl+C = emergency stop.",
                    d.as_secs_f64()
                ),
                None => "Press Ctrl+C for emergency stop.".to_owned(),
            }
        )?;
        let start = Instant::now();
        loop {
            let elapsed = start.elapsed();
            if duration.is_some_and(|d| elapsed >= d) {
                break;
            }
            let slice = Duration::from_secs(1).min(duration.map_or(Duration::MAX, |d| d - elapsed));
            c.idle(slice)?;
            if let Response::Speed(actual) = c.request(&Command::ReadSpeed)? {
                writeln!(
                    out,
                    "  {:>7.1} s  {actual:>5} rpm",
                    start.elapsed().as_secs_f64()
                )?;
            }
        }
        stop_and_wait(c, out, acc)
    });
    match result {
        Err(e) if is_interrupted(&e) => {
            writeln!(out, "Interrupted – emergency stop sent.")?;
            Ok(())
        }
        other => other,
    }
}

/// Sends the speed-mode stop and waits until the motor reports it stopped.
fn stop_and_wait(c: &mut Client<'_>, out: &mut dyn Write, acc: u8) -> Result<()> {
    let cmd = Command::stop_speed_mode(acc);
    match start_motion(c, &cmd)? {
        MotionStatus::Completed => {}
        _ => {
            let max_wait = Duration::from_secs(30).max(c.timeout());
            let status = c.wait_motion_final(cmd.code(), max_wait)?;
            ensure!(
                status == MotionStatus::Completed,
                "stop finished with status: {status}"
            );
        }
    }
    writeln!(out, "Motor {} stopped.", c.id())?;
    Ok(())
}

/// `move rel|abs`: position move by pulses, waiting for completion.
pub fn move_to(c: &mut Client<'_>, out: &mut dyn Write, target: &MoveTarget) -> Result<()> {
    let (cmd, opts, what): (Command, &MoveOpts, String) = match target {
        MoveTarget::Rel { pulses, opts } => {
            let dir = if *pulses < 0 {
                Direction::Cw
            } else {
                Direction::Ccw
            };
            (
                Command::MoveRelativePulses {
                    dir,
                    speed: opts.speed,
                    acc: opts.acc,
                    pulses: pulses.unsigned_abs(),
                },
                opts,
                format!("relative move by {pulses} pulses"),
            )
        }
        MoveTarget::Abs { position, opts } => (
            Command::MoveAbsolutePulses {
                speed: opts.speed,
                acc: opts.acc,
                position: *position,
            },
            opts,
            format!("absolute move to {position} pulses"),
        ),
    };
    check_speed(opts.speed)?;
    let max_wait = duration_secs("--max-wait", opts.max_wait)?;
    cmd.validate().context("invalid move")?;
    if opts.enable {
        enable_first(c, out)?;
    }

    let started = Instant::now();
    c.run_motion(|c| {
        let first = start_motion(c, &cmd)?;
        writeln!(
            out,
            "Motor {}: {what} @ {} rpm, acc {} – {first}",
            c.id(),
            opts.speed,
            opts.acc
        )?;
        let status = match first {
            MotionStatus::Started => match opts.stop_after {
                None => c.wait_motion_final(cmd.code(), max_wait)?,
                Some(secs) => {
                    let after = duration_secs("--stop-after", secs)?;
                    match c.wait_motion_final(cmd.code(), after) {
                        Ok(status) => status,
                        Err(e)
                            if matches!(
                                e.downcast_ref::<CliError>(),
                                Some(CliError::NoReply { .. })
                            ) =>
                        {
                            let stop = position_stop(&cmd, opts.acc);
                            writeln!(out, "Stopping after {secs} s ({}) …", stop.name())?;
                            c.send(&stop)?;
                            c.wait_motion_final(cmd.code(), max_wait)?
                        }
                        Err(e) => return Err(e),
                    }
                }
            },
            MotionStatus::SyncReceived => {
                writeln!(out, "Stored in sync mode; waiting for sync execute (4BH).")?;
                return Ok(());
            }
            other => other,
        };
        ensure!(
            status == MotionStatus::Completed,
            "{what} ended with status: {status}"
        );
        Ok(())
    })?;
    let position = match c.request(&Command::ReadEncoderAddition)? {
        Response::EncoderAddition(v) => {
            format!("encoder {v} counts ({:.4} rev)", units::encoder_to_revs(v))
        }
        other => other.to_string(),
    };
    writeln!(
        out,
        "Completed in {:.2} s, {position}.",
        started.elapsed().as_secs_f64()
    )?;
    Ok(())
}

/// `stop`: decelerating stop.
pub fn stop(c: &mut Client<'_>, out: &mut dyn Write, acc: u8) -> Result<()> {
    c.run_motion(|c| stop_and_wait(c, out, acc))
}

/// `estop`: emergency stop `F7`.
pub fn estop(c: &mut Client<'_>, out: &mut dyn Write, priority: bool) -> Result<()> {
    c.request_ack(&Command::EmergencyStop { priority })?;
    writeln!(out, "Motor {}: emergency stop acknowledged.", c.id())?;
    Ok(())
}

/// `read <param>`.
pub fn read(c: &mut Client<'_>, out: &mut dyn Write, name: &str) -> Result<()> {
    if name.eq_ignore_ascii_case("list") {
        writeln!(out, "Readable values (`mks-cli read <name>`):")?;
        for d in READ_DEFS {
            writeln!(out, "  {:<27}{}", d.name, d.help)?;
        }
        writeln!(
            out,
            "  {:<27}read parameter by set-command code with 00H (sub byte: 0x96:1)",
            "0x<code>"
        )?;
        return Ok(());
    }
    let kind = lookup(name).ok_or_else(|| {
        anyhow!("unknown parameter '{name}' – run `mks-cli read list` for all names")
    })?;
    match kind {
        ReadKind::Direct(cmd) => {
            let resp = c.request(&cmd)?;
            let extra = match resp {
                Response::EncoderAddition(v) | Response::EncoderRaw(v) => format!(
                    " ({:.4} rev, {:.2}°)",
                    units::encoder_to_revs(v),
                    units::encoder_to_degrees(v)
                ),
                Response::EncoderCarry { carry, value } => {
                    let v = units::encoder_carry_to_counts(carry, value);
                    format!(" (= {v} counts, {:.4} rev)", units::encoder_to_revs(v))
                }
                Response::AngleError(e) => {
                    format!(" ({:.3}°)", units::angle_error_to_degrees(e))
                }
                _ => String::new(),
            };
            writeln!(out, "{resp}{extra}")?;
        }
        ReadKind::Param { code: pc, sub } => match c.read_param(pc, sub)? {
            ParamValue::Value(cmd) => writeln!(out, "{cmd}")?,
            ParamValue::Unsupported(pc) => {
                bail!("parameter {pc:#04x} is not readable on this motor")
            }
        },
    }
    Ok(())
}

/// Parses hex bytes given as one or more arguments (`F3 01`, `F301`, `0xF3,0x01`).
pub fn parse_hex(args: &[String]) -> Result<Vec<u8>> {
    let mut bytes = Vec::new();
    for token in args
        .iter()
        .flat_map(|a| a.split([' ', ',', ':', '-']))
        .filter(|t| !t.is_empty())
    {
        let t = token
            .strip_prefix("0x")
            .or_else(|| token.strip_prefix("0X"))
            .unwrap_or(token);
        ensure!(
            !t.is_empty() && t.len() % 2 == 0 && t.is_ascii(),
            "invalid hex '{token}' (use pairs of hex digits, e.g. F3 01)"
        );
        for i in (0..t.len()).step_by(2) {
            let pair = &t[i..i + 2];
            bytes.push(
                u8::from_str_radix(pair, 16)
                    .map_err(|_| anyhow!("invalid hex byte '{pair}' in '{token}'"))?,
            );
        }
    }
    Ok(bytes)
}

/// `raw <hex>`: sends bytes and prints every reply from the motor until it is quiet.
pub fn raw(c: &mut Client<'_>, out: &mut dyn Write, hex: &[String], crc: bool) -> Result<()> {
    let bytes = parse_hex(hex)?;
    ensure!(!bytes.is_empty(), "no bytes given");
    let frame = if crc {
        Frame::with_crc(c.id(), &bytes)
    } else {
        Frame::new(c.id(), &bytes)
    }
    .context("invalid frame")?;
    writeln!(
        out,
        "TX {frame:<24} {}",
        describe(&frame, FrameDirection::Request)
    )?;
    c.send_frame(&frame)?;
    let is_read_param = bytes.first() == Some(&code::READ_PARAM);
    let mut replies = 0usize;
    loop {
        let Some(f) = c.recv(c.timeout())? else { break };
        if f.id() != c.id() {
            continue;
        }
        replies += 1;
        let text = if is_read_param {
            match Response::decode_param(&f) {
                Ok(v) => v.to_string(),
                Err(e) => format!("invalid: {e}"),
            }
        } else {
            describe(&f, FrameDirection::Response)
        };
        writeln!(out, "RX {f:<24} {text}")?;
    }
    if replies == 0 {
        return Err(CliError::NoReply {
            id: c.id(),
            what: format!("raw frame {frame}"),
            timeout_ms: c.timeout().as_millis(),
        }
        .into());
    }
    Ok(())
}

/// Describes a received frame for `monitor`: as a reply if it decodes as one, otherwise as
/// a request (another host on the bus).
fn describe_any(frame: &Frame) -> String {
    if Response::decode(frame).is_ok() {
        describe(frame, FrameDirection::Response)
    } else if Command::decode(frame).is_ok() {
        format!("(request) {}", describe(frame, FrameDirection::Request))
    } else {
        describe(frame, FrameDirection::Response)
    }
}

/// `monitor`: prints every received frame until Ctrl+C, `count` frames or `duration`.
pub fn monitor(
    c: &mut Client<'_>,
    out: &mut dyn Write,
    count: Option<usize>,
    duration: Option<f64>,
) -> Result<()> {
    let duration = duration
        .map(|d| duration_secs("--duration", d))
        .transpose()?;
    writeln!(
        out,
        "Monitoring {} – press Ctrl+C to stop.",
        c.describe_transport()
    )?;
    out.flush()?;
    let start = Instant::now();
    let mut n = 0usize;
    while count.is_none_or(|max| n < max) {
        let wait = match duration {
            Some(d) => match d.checked_sub(start.elapsed()) {
                Some(left) if !left.is_zero() => left,
                _ => break,
            },
            None => Duration::from_secs(3600),
        };
        let frame = match c.recv(wait) {
            Ok(Some(f)) => f,
            Ok(None) => continue,
            Err(e) if is_interrupted(&e) => break,
            Err(e) => return Err(e),
        };
        n += 1;
        writeln!(
            out,
            "{:>10.3}  {:<24} {}",
            start.elapsed().as_secs_f64(),
            frame.to_string(),
            describe_any(&frame)
        )?;
        out.flush()?;
    }
    writeln!(out, "{n} frame(s).")?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn s(v: &[&str]) -> Vec<String> {
        v.iter().map(|x| (*x).to_owned()).collect()
    }

    #[test]
    fn hex_parsing() {
        assert_eq!(parse_hex(&s(&["F3", "01"])).ok(), Some(vec![0xF3, 0x01]));
        assert_eq!(parse_hex(&s(&["F301"])).ok(), Some(vec![0xF3, 0x01]));
        assert_eq!(parse_hex(&s(&["0xF3,0x01"])).ok(), Some(vec![0xF3, 0x01]));
        assert_eq!(
            parse_hex(&s(&["f3 01 f5"])).ok(),
            Some(vec![0xF3, 0x01, 0xF5])
        );
        assert!(parse_hex(&s(&["F"])).is_err());
        assert!(parse_hex(&s(&["ZZ"])).is_err());
    }
}
