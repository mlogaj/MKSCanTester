//! `mks-cli` – command-line tool for MKS SERVO57D hardware smoke tests.

use std::process::ExitCode;

use clap::Parser;
use mks_cli::{Cli, Signals, exit_code};
use tracing_subscriber::EnvFilter;

fn main() -> ExitCode {
    let cli = match Cli::try_parse() {
        Ok(cli) => cli,
        Err(e) => {
            let _ = e.print();
            // `--help`/`--version` are not errors; usage errors exit with 1 (2 = timeout).
            return if e.use_stderr() {
                ExitCode::from(1)
            } else {
                ExitCode::SUCCESS
            };
        }
    };

    let default_level = match cli.verbose {
        0 => "warn",
        1 => "info",
        2 => "debug",
        _ => "trace",
    };
    let filter =
        EnvFilter::try_from_default_env().unwrap_or_else(|_| EnvFilter::new(default_level));
    tracing_subscriber::fmt()
        .with_env_filter(filter)
        .with_writer(std::io::stderr)
        .init();

    let signals = Signals::new();
    let handler_signals = signals.clone();
    if let Err(e) = ctrlc::set_handler(move || {
        if handler_signals.interrupt() {
            // Second Ctrl+C: give up immediately.
            eprintln!("aborted");
            std::process::exit(130);
        }
    }) {
        eprintln!("warning: cannot install Ctrl+C handler: {e}");
    }

    let mut stdout = std::io::stdout().lock();
    let result = mks_cli::run(&cli, &mut stdout, &signals);
    drop(stdout);
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(err) => {
            eprintln!("error: {err:#}");
            ExitCode::from(u8::try_from(exit_code(&err)).unwrap_or(1))
        }
    }
}
