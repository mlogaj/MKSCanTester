//! Command-line tool for MKS SERVO57D hardware smoke tests.
//!
//! The binary (`src/main.rs`) only parses arguments, installs the Ctrl+C handler and maps
//! errors to exit codes; everything else lives here so the integration tests can run the
//! commands in-process against the simulator:
//!
//! * [`args`] – `clap` definitions of the global options and subcommands
//! * [`transport`] – opens slcan / gs_usb / simulator transports
//! * [`client`] – request/response helper (match replies by CAN ID + command code)
//! * [`commands`] – the subcommands
//! * [`params`] – names accepted by `read`
//! * [`error`] – exit codes and the Ctrl+C state

pub mod args;
pub mod client;
pub mod commands;
pub mod error;
pub mod params;
pub mod transport;

use std::io::Write;
use std::time::Duration;

use anyhow::Result;
use can_transport::CanTransport;

pub use args::{Cli, Cmd};
pub use client::Client;
pub use error::{CliError, EXIT_ERROR, EXIT_OK, EXIT_TIMEOUT, Signals, exit_code};

/// Runs the parsed command line: opens the selected transport and executes the command.
pub fn run(cli: &Cli, out: &mut dyn Write, signals: &Signals) -> Result<()> {
    if let Cmd::Ports = cli.command {
        return commands::ports(out);
    }
    let mut transport = transport::open_transport(cli)?;
    tracing::info!("connected: {}", transport.describe());
    execute(cli, &mut *transport, out, signals)
}

/// Executes the command of `cli` on an already opened transport.
pub fn execute(
    cli: &Cli,
    transport: &mut dyn CanTransport,
    out: &mut dyn Write,
    signals: &Signals,
) -> Result<()> {
    let mut c = Client::new(
        transport,
        cli.id,
        Duration::from_millis(cli.timeout_ms),
        signals.clone(),
    );
    match &cli.command {
        Cmd::Ports => commands::ports(out),
        Cmd::Scan { from, to } => commands::scan(&mut c, out, *from, *to),
        Cmd::Status => commands::status(&mut c, out),
        Cmd::Enable { state } => commands::enable(&mut c, out, *state),
        Cmd::Speed {
            rpm,
            acc,
            ccw,
            duration,
            enable,
        } => commands::speed(
            &mut c,
            out,
            &commands::SpeedArgs {
                rpm: *rpm,
                acc: *acc,
                ccw: *ccw,
                duration: *duration,
                enable: *enable,
            },
        ),
        Cmd::Move { target } => commands::move_to(&mut c, out, target),
        Cmd::Stop { acc } => commands::stop(&mut c, out, *acc),
        Cmd::Estop { priority } => commands::estop(&mut c, out, *priority),
        Cmd::Read { param } => commands::read(&mut c, out, param),
        Cmd::Raw { bytes, crc } => commands::raw(&mut c, out, bytes, *crc),
        Cmd::Monitor { count, duration } => commands::monitor(&mut c, out, *count, *duration),
    }
}
