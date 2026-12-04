//! Command-line tool for MKS SERVO57D hardware smoke tests.
//!
//! Subcommands are implemented in issue #5.

use clap::Parser;

/// MKS SERVO57D CAN command-line tool.
#[derive(Debug, Parser)]
#[command(version, about)]
struct Cli {}

fn main() {
    tracing_subscriber::fmt()
        .with_env_filter(tracing_subscriber::EnvFilter::from_default_env())
        .init();
    let _cli = Cli::parse();
    println!(
        "mks-cli {} – no commands implemented yet",
        env!("CARGO_PKG_VERSION")
    );
}
