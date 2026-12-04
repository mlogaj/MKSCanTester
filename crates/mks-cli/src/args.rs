//! Command-line arguments (`clap` derive).

use can_transport::Bitrate;
use clap::{Args, Parser, Subcommand, ValueEnum};
use mks_protocol::MAX_STANDARD_ID;

/// MKS SERVO57D CAN command-line tool for hardware smoke tests.
///
/// Exit codes: 0 = success, 1 = error, 2 = no reply / timeout.
#[derive(Debug, Clone, Parser)]
#[command(name = "mks-cli", version, about, long_about = None)]
pub struct Cli {
    /// CAN interface to use.
    #[arg(long, short = 'i', value_enum, default_value_t = Interface::Slcan, global = true)]
    pub interface: Interface,

    /// Adapter to use, see `mks-cli ports`: serial port for slcan (e.g. COM5 or /dev/ttyACM0),
    /// serial number or index for gsusb.
    #[arg(long, short = 'p', global = true)]
    pub port: Option<String>,

    /// CAN bitrate: 125k, 250k, 500k or 1M.
    #[arg(long, short = 'b', default_value = "500k", value_parser = parse_bitrate, global = true)]
    pub bitrate: Bitrate,

    /// CAN ID of the motor (1..=2047).
    #[arg(long, default_value_t = 1, value_parser = parse_can_id, global = true)]
    pub id: u16,

    /// How long to wait for a reply, in milliseconds.
    #[arg(long, default_value_t = 500, global = true)]
    pub timeout_ms: u64,

    /// More log output on stderr (-v info, -vv every frame, -vvv trace).
    #[arg(short, long, action = clap::ArgAction::Count, global = true)]
    pub verbose: u8,

    /// The command to run.
    #[command(subcommand)]
    pub command: Cmd,
}

/// CAN interface kind.
#[derive(Debug, Clone, Copy, PartialEq, Eq, ValueEnum)]
pub enum Interface {
    /// CANable (or compatible) with slcan firmware on a serial port.
    Slcan,
    /// CANable with candleLight (gs_usb) firmware, accessed over USB.
    Gsusb,
    /// In-process simulated motors with CAN IDs 1 and 2.
    Sim,
}

/// Subcommands.
#[derive(Debug, Clone, Subcommand)]
pub enum Cmd {
    /// List serial ports (likely CANable adapters first) and gs_usb adapters. Opens nothing.
    Ports,
    /// Find motors by sending "read version" to a range of CAN IDs.
    Scan {
        /// First CAN ID to probe.
        #[arg(long, default_value_t = 1, value_parser = parse_can_id)]
        from: u16,
        /// Last CAN ID to probe.
        #[arg(long, default_value_t = 16, value_parser = parse_can_id)]
        to: u16,
    },
    /// Show encoder, speed, angle error, motor status, enable, stall and IO state.
    Status,
    /// Enable or disable the motor.
    Enable {
        /// `on` or `off`.
        state: OnOff,
    },
    /// Run in speed mode until Ctrl+C (emergency stop) or `--duration` (normal stop).
    Speed {
        /// Speed in rpm (1..=3000).
        rpm: u16,
        /// Acceleration 0..=255 (0 = no ramp).
        #[arg(long, default_value_t = 2)]
        acc: u8,
        /// Rotate counter-clockwise (default clockwise).
        #[arg(long)]
        ccw: bool,
        /// Stop after this many seconds (with deceleration `--acc`).
        #[arg(long)]
        duration: Option<f64>,
        /// Enable the motor (`F3 01`) before starting.
        #[arg(long)]
        enable: bool,
    },
    /// Position move by pulses; waits for the "completed" status.
    Move {
        /// Relative or absolute move.
        #[command(subcommand)]
        target: MoveTarget,
    },
    /// Stop the current motion with deceleration (speed-mode stop, `F6` speed 0).
    Stop {
        /// Deceleration 0..=255 (0 = stop immediately).
        #[arg(long, default_value_t = 2)]
        acc: u8,
    },
    /// Emergency stop (`F7`).
    Estop {
        /// Use the priority form `F7 01` (stops regardless of the current setting).
        #[arg(long)]
        priority: bool,
    },
    /// Read a value or configuration parameter (`read list` shows all names).
    Read {
        /// Parameter name (see `read list`) or a set-command code like `0x82` for `00H`.
        param: String,
    },
    /// Send raw bytes to the motor and print the decoded replies.
    Raw {
        /// Data bytes in hex, e.g. `F3 01`, `F301` or `0xF3,0x01`.
        #[arg(required = true, num_args = 1..)]
        bytes: Vec<String>,
        /// Append the MKS CRC byte.
        #[arg(long)]
        crc: bool,
    },
    /// Print every received frame with a timestamp and its decoded meaning.
    Monitor {
        /// Stop after this many frames.
        #[arg(long)]
        count: Option<usize>,
        /// Stop after this many seconds.
        #[arg(long)]
        duration: Option<f64>,
    },
}

/// `on` / `off`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, ValueEnum)]
pub enum OnOff {
    /// Enable.
    On,
    /// Disable.
    Off,
}

/// Target of a position move.
#[derive(Debug, Clone, Subcommand)]
pub enum MoveTarget {
    /// Relative move (`FD`); positive = CCW, negative = CW.
    Rel {
        /// Number of pulses (signed; 3200 = one revolution at 16 microsteps).
        #[arg(allow_negative_numbers = true)]
        pulses: i32,
        #[command(flatten)]
        opts: MoveOpts,
    },
    /// Absolute move to a pulse position (`FE`).
    Abs {
        /// Target position in pulses (signed 24 bit).
        #[arg(allow_negative_numbers = true)]
        position: i32,
        #[command(flatten)]
        opts: MoveOpts,
    },
}

/// Options shared by `move rel` and `move abs`.
#[derive(Debug, Clone, Copy, Args)]
pub struct MoveOpts {
    /// Speed in rpm (1..=3000).
    #[arg(long, default_value_t = 300)]
    pub speed: u16,
    /// Acceleration 0..=255 (0 = no ramp).
    #[arg(long, default_value_t = 2)]
    pub acc: u8,
    /// Maximum time to wait for the "completed" status, in seconds.
    #[arg(long, default_value_t = 60.0)]
    pub max_wait: f64,
    /// Enable the motor (`F3 01`) before starting.
    #[arg(long)]
    pub enable: bool,
    /// Stop the move after this many seconds by sending the same command with speed 0
    /// (decelerates with `--acc`; manual 11.1.2 / 11.2.2). For verifying stop behaviour.
    #[arg(long, value_name = "SECONDS")]
    pub stop_after: Option<f64>,
}

/// Parses `125k`, `250k`, `500k`, `1M` (also `1000k`, `500000`).
pub fn parse_bitrate(s: &str) -> Result<Bitrate, String> {
    let t = s.trim().to_ascii_lowercase();
    let bps: u32 = if let Some(k) = t.strip_suffix('k') {
        k.parse::<u32>().ok().and_then(|v| v.checked_mul(1_000))
    } else if let Some(m) = t.strip_suffix('m') {
        m.parse::<u32>().ok().and_then(|v| v.checked_mul(1_000_000))
    } else {
        t.parse().ok()
    }
    .ok_or_else(|| format!("invalid bitrate '{s}' (expected 125k, 250k, 500k or 1M)"))?;
    Bitrate::MKS_SUPPORTED
        .into_iter()
        .find(|b| b.bits_per_second() == bps)
        .ok_or_else(|| format!("unsupported bitrate '{s}' (expected 125k, 250k, 500k or 1M)"))
}

/// Parses a CAN ID (decimal or `0x` hex), 1..=0x7FF.
pub fn parse_can_id(s: &str) -> Result<u16, String> {
    let v = match s.strip_prefix("0x").or_else(|| s.strip_prefix("0X")) {
        Some(hex) => u16::from_str_radix(hex, 16),
        None => s.parse(),
    }
    .map_err(|_| format!("invalid CAN ID '{s}'"))?;
    if (1..=MAX_STANDARD_ID).contains(&v) {
        Ok(v)
    } else {
        Err(format!("CAN ID {v} out of range 1..={MAX_STANDARD_ID}"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bitrates() {
        assert_eq!(parse_bitrate("500k"), Ok(Bitrate::K500));
        assert_eq!(parse_bitrate("1M"), Ok(Bitrate::M1));
        assert_eq!(parse_bitrate("1000k"), Ok(Bitrate::M1));
        assert_eq!(parse_bitrate("125000"), Ok(Bitrate::K125));
        assert!(parse_bitrate("800k").is_err());
        assert!(parse_bitrate("fast").is_err());
    }

    #[test]
    fn can_ids() {
        assert_eq!(parse_can_id("5"), Ok(5));
        assert_eq!(parse_can_id("0x7FF"), Ok(0x7FF));
        assert!(parse_can_id("0").is_err());
        assert!(parse_can_id("2048").is_err());
    }

    #[test]
    fn cli_is_consistent() {
        use clap::CommandFactory;
        Cli::command().debug_assert();
    }

    #[test]
    fn negative_relative_move_parses() {
        let cli =
            Cli::try_parse_from(["mks-cli", "-i", "sim", "move", "rel", "-3200"]).expect("parses");
        assert!(matches!(
            cli.command,
            Cmd::Move {
                target: MoveTarget::Rel { pulses: -3200, .. }
            }
        ));
    }
}
