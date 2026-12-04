//! Request/response helper on top of a [`CanTransport`].
//!
//! [`Client::request`] sends a command and waits for the reply with the motor's CAN ID and
//! the command's code, ignoring every unrelated frame. Waiting is done in short slices so
//! that Ctrl+C ([`Signals`]) is noticed quickly.

use std::time::{Duration, Instant};

use anyhow::{Context, Result, anyhow, bail};
use can_transport::{CanTransport, Frame};
use mks_protocol::{Command, FrameDirection, MotionStatus, ParamValue, Response, describe};
use tracing::{debug, warn};

use crate::error::{CliError, Signals};

/// Longest single blocking `recv` call, so Ctrl+C is handled promptly.
const POLL_SLICE: Duration = Duration::from_millis(50);

/// How long to wait for the acknowledgement of the emergency stop sent on Ctrl+C.
const ESTOP_ACK_TIMEOUT: Duration = Duration::from_millis(300);

/// Talks to one motor (CAN ID) over a transport.
pub struct Client<'a> {
    transport: &'a mut dyn CanTransport,
    id: u16,
    timeout: Duration,
    signals: Signals,
}

impl std::fmt::Debug for Client<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Client")
            .field("transport", &self.transport.describe())
            .field("id", &self.id)
            .field("timeout", &self.timeout)
            .finish()
    }
}

/// The code of the reply frame expected for `cmd`.
///
/// Replies to `00H` (read parameter) start with the parameter's set-command code.
pub fn reply_code(cmd: &Command) -> u8 {
    match *cmd {
        Command::ReadParam { code, .. } => code,
        _ => cmd.code(),
    }
}

impl<'a> Client<'a> {
    /// Creates a client for motor `id` with the default reply `timeout`.
    pub fn new(
        transport: &'a mut dyn CanTransport,
        id: u16,
        timeout: Duration,
        signals: Signals,
    ) -> Self {
        Self {
            transport,
            id,
            timeout,
            signals,
        }
    }

    /// The motor's CAN ID.
    pub fn id(&self) -> u16 {
        self.id
    }

    /// The default reply timeout.
    pub fn timeout(&self) -> Duration {
        self.timeout
    }

    /// Description of the underlying transport.
    pub fn describe_transport(&self) -> String {
        self.transport.describe()
    }

    /// The shared Ctrl+C state.
    pub fn signals(&self) -> &Signals {
        &self.signals
    }

    /// Encodes `cmd` for this motor and sends it.
    pub fn send(&mut self, cmd: &Command) -> Result<()> {
        let frame = cmd
            .encode(self.id)
            .with_context(|| format!("invalid {} command", cmd.name()))?;
        self.send_frame(&frame)
    }

    /// Sends a raw frame.
    pub fn send_frame(&mut self, frame: &Frame) -> Result<()> {
        debug!(
            "TX {frame:<24} {}",
            describe(frame, FrameDirection::Request)
        );
        self.transport
            .send(frame)
            .with_context(|| format!("sending {frame} failed"))
    }

    /// Receives one frame (any ID), waiting at most `timeout`.
    ///
    /// Returns [`CliError::Interrupted`] once Ctrl+C was pressed. Non-fatal transport errors
    /// are logged and skipped.
    pub fn recv(&mut self, timeout: Duration) -> Result<Option<Frame>> {
        let deadline = Instant::now() + timeout;
        loop {
            if self.signals.is_interrupted() {
                return Err(CliError::Interrupted.into());
            }
            let left = deadline.saturating_duration_since(Instant::now());
            match self.recv_slice(left.min(POLL_SLICE))? {
                Some(frame) => return Ok(Some(frame)),
                None if left.is_zero() => return Ok(None),
                None => {}
            }
        }
    }

    fn recv_slice(&mut self, timeout: Duration) -> Result<Option<Frame>> {
        match self.transport.recv(timeout) {
            Ok(Some(frame)) => {
                debug!(
                    "RX {frame:<24} {}",
                    describe(&frame, FrameDirection::Response)
                );
                Ok(Some(frame))
            }
            Ok(None) => Ok(None),
            Err(e) if e.is_fatal() => Err(anyhow!(e).context("CAN transport failed")),
            Err(e) => {
                warn!("{e}");
                Ok(None)
            }
        }
    }

    /// Waits up to `timeout` for a frame from this motor whose first byte is `code`.
    ///
    /// Returns `Ok(None)` on timeout; frames from other IDs or with other codes are ignored.
    pub fn wait_code(&mut self, code: u8, timeout: Duration) -> Result<Option<Frame>> {
        let deadline = Instant::now() + timeout;
        loop {
            let left = deadline.saturating_duration_since(Instant::now());
            match self.recv(left)? {
                Some(f) if f.id() == self.id && f.data().first() == Some(&code) => {
                    return Ok(Some(f));
                }
                Some(f) => debug!("ignoring unrelated frame {f}"),
                None => return Ok(None),
            }
        }
    }

    /// Like [`Client::wait_code`], but a timeout is a [`CliError::NoReply`] error.
    pub fn expect_code(&mut self, code: u8, timeout: Duration, what: &str) -> Result<Frame> {
        self.wait_code(code, timeout)?.ok_or_else(|| {
            CliError::NoReply {
                id: self.id,
                what: what.to_owned(),
                timeout_ms: timeout.as_millis(),
            }
            .into()
        })
    }

    /// Sends `cmd` and returns the raw matching reply frame.
    pub fn request_frame(&mut self, cmd: &Command) -> Result<Frame> {
        self.send(cmd)?;
        self.expect_code(reply_code(cmd), self.timeout, cmd.name())
    }

    /// Sends `cmd` and returns the decoded matching reply.
    pub fn request(&mut self, cmd: &Command) -> Result<Response> {
        let frame = self.request_frame(cmd)?;
        Response::decode(&frame).with_context(|| format!("invalid reply {frame} to {}", cmd.name()))
    }

    /// Reads a configuration parameter with `00H`.
    pub fn read_param(&mut self, code: u8, sub: Option<u8>) -> Result<ParamValue> {
        let cmd = Command::ReadParam { code, sub };
        let frame = self.request_frame(&cmd)?;
        Response::decode_param(&frame)
            .with_context(|| format!("invalid reply {frame} to read parameter {code:#04x}"))
    }

    /// Sends a command answered by a success/failure byte and fails if it was refused.
    pub fn request_ack(&mut self, cmd: &Command) -> Result<()> {
        match self.request(cmd)? {
            Response::Ack { status, .. } if status.is_success() => Ok(()),
            Response::Ack { status, .. } => {
                bail!("motor {} refused {}: {status}", self.id, cmd.name())
            }
            other => bail!("unexpected reply to {}: {other}", cmd.name()),
        }
    }

    /// Sends the emergency stop `F7` without honouring Ctrl+C (used *because* of Ctrl+C).
    ///
    /// Returns `true` if the motor acknowledged it.
    pub fn emergency_stop_now(&mut self) -> Result<bool> {
        let cmd = Command::EmergencyStop { priority: false };
        self.send(&cmd)?;
        let deadline = Instant::now() + ESTOP_ACK_TIMEOUT;
        loop {
            let left = deadline.saturating_duration_since(Instant::now());
            if left.is_zero() {
                return Ok(false);
            }
            match self.recv_slice(left.min(POLL_SLICE))? {
                Some(f) if f.id() == self.id && f.data().first() == Some(&cmd.code()) => {
                    return Ok(matches!(
                        Response::decode(&f),
                        Ok(Response::Ack { status, .. }) if status.is_success()
                    ));
                }
                _ => {}
            }
        }
    }

    /// Runs a motion: while `f` runs, Ctrl+C sends an emergency stop before returning
    /// [`CliError::Interrupted`].
    pub fn run_motion<T>(&mut self, f: impl FnOnce(&mut Self) -> Result<T>) -> Result<T> {
        self.signals.set_motion_active(true);
        let result = f(self);
        self.signals.set_motion_active(false);
        match result {
            Err(e) if crate::error::is_interrupted(&e) => {
                eprintln!("Ctrl+C: sending emergency stop to motor {} …", self.id);
                match self.emergency_stop_now() {
                    Ok(true) => eprintln!("emergency stop acknowledged"),
                    Ok(false) => eprintln!("warning: emergency stop NOT acknowledged"),
                    Err(err) => eprintln!("warning: emergency stop failed: {err:#}"),
                }
                Err(e)
            }
            other => other,
        }
    }

    /// Waits for the final status of a motion command (`code`) after it was started.
    ///
    /// Returns the final [`MotionStatus`] (completed, failed or end-limit stop).
    pub fn wait_motion_final(&mut self, code: u8, max_wait: Duration) -> Result<MotionStatus> {
        let deadline = Instant::now() + max_wait;
        loop {
            let left = deadline.saturating_duration_since(Instant::now());
            let frame = self.expect_code(code, left, "motion completion")?;
            let resp = Response::decode(&frame)
                .with_context(|| format!("invalid motion status frame {frame}"))?;
            match resp {
                Response::Motion { status, .. } if resp.is_motion_final() => return Ok(status),
                _ => debug!("intermediate motion status: {resp}"),
            }
        }
    }

    /// Drains frames for `duration` (keeps the bus buffer empty, honours Ctrl+C).
    pub fn idle(&mut self, duration: Duration) -> Result<()> {
        let deadline = Instant::now() + duration;
        loop {
            let left = deadline.saturating_duration_since(Instant::now());
            if left.is_zero() {
                return Ok(());
            }
            self.recv(left)?;
        }
    }
}
