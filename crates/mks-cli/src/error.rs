//! Error kinds that map to specific exit codes, and the Ctrl+C state shared with the handler.

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};

/// Exit code: success.
pub const EXIT_OK: i32 = 0;
/// Exit code: any error (refused command, invalid arguments, transport failure, …).
pub const EXIT_ERROR: i32 = 1;
/// Exit code: the motor did not answer in time.
pub const EXIT_TIMEOUT: i32 = 2;

/// Errors with a special meaning for the exit code or for the control flow.
#[derive(Debug, thiserror::Error)]
pub enum CliError {
    /// No (matching) reply arrived before the timeout.
    #[error("no reply from motor {id} to \"{what}\" within {timeout_ms} ms")]
    NoReply {
        /// CAN ID of the motor.
        id: u16,
        /// What was requested.
        what: String,
        /// The timeout that elapsed.
        timeout_ms: u128,
    },
    /// The user pressed Ctrl+C.
    #[error("interrupted by Ctrl+C")]
    Interrupted,
}

/// Maps an error returned by [`crate::run`] to the process exit code.
pub fn exit_code(err: &anyhow::Error) -> i32 {
    match err.downcast_ref::<CliError>() {
        Some(CliError::NoReply { .. }) => EXIT_TIMEOUT,
        _ => EXIT_ERROR,
    }
}

/// `true` if `err` is (or wraps) [`CliError::Interrupted`].
pub fn is_interrupted(err: &anyhow::Error) -> bool {
    matches!(err.downcast_ref::<CliError>(), Some(CliError::Interrupted))
}

/// State shared between the Ctrl+C handler and the running command.
///
/// The handler only sets [`Signals::interrupt`]; the command notices it while waiting for
/// frames and – if a motion is active – sends an emergency stop before returning.
#[derive(Debug, Clone, Default)]
pub struct Signals {
    interrupted: Arc<AtomicBool>,
    motion_active: Arc<AtomicBool>,
}

impl Signals {
    /// Creates a fresh, non-interrupted state.
    pub fn new() -> Self {
        Self::default()
    }

    /// Requests the running command to stop. Returns `true` if it was already requested.
    pub fn interrupt(&self) -> bool {
        self.interrupted.swap(true, Ordering::SeqCst)
    }

    /// `true` once [`Signals::interrupt`] has been called.
    pub fn is_interrupted(&self) -> bool {
        self.interrupted.load(Ordering::SeqCst)
    }

    /// `true` while a motion command is running (Ctrl+C then triggers an emergency stop).
    pub fn is_motion_active(&self) -> bool {
        self.motion_active.load(Ordering::SeqCst)
    }

    pub(crate) fn set_motion_active(&self, active: bool) {
        self.motion_active.store(active, Ordering::SeqCst);
    }
}
