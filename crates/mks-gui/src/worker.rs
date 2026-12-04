//! Communication worker: a dedicated thread that owns the CAN transport.
//!
//! The GUI never touches the transport. It sends [`WorkerCommand`]s through a
//! [`WorkerHandle`] and drains [`WorkerEvent`]s once per frame. The worker wakes the GUI
//! (`request_repaint`) whenever it has pushed events, so the GUI never blocks on I/O.
//!
//! # Extension points
//!
//! * Fire-and-forget commands: [`WorkerCommand::Send`] / [`WorkerCommand::SendRaw`].
//! * Request/response (bus scan #7, status polling #8, reading parameters #13):
//!   [`WorkerHandle::request`] sends a command and the worker answers with exactly one
//!   [`WorkerEvent::Response`] carrying the first matching reply (same CAN ID and command
//!   code; for [`Command::ReadParam`] the code of the parameter, see [`reply_code`]) or a
//!   [`RequestError`] (timeout, not connected, …). Any number of requests may be
//!   outstanding at the same time; the bus scan (#7, [`crate::scan`]) sends them in
//!   batches so the adapter's TX queue is not flooded. All frames are additionally
//!   reported as [`WorkerEvent::FrameTx`] / [`WorkerEvent::FrameRx`] for the CAN log.

use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use can_transport::{CanTransport, Frame, TransportError};
use crossbeam_channel::{Receiver, Sender, TryRecvError};
use mks_protocol::Command;

use crate::connection::{ConnectionSettings, open_transport};

/// Point in time at which a frame was sent or received.
pub type Timestamp = Instant;

/// Identifies a request started with [`WorkerHandle::request`].
pub type RequestId = u64;

/// How long the worker waits for a received frame before checking for new commands.
///
/// This bounds the latency of commands such as emergency stop while connected.
const RX_POLL_TIMEOUT: Duration = Duration::from_millis(5);

/// Maximum number of frames read in one batch before commands are checked again.
const MAX_RX_BATCH: usize = 256;

/// Commands from the GUI to the worker.
#[derive(Debug, Clone)]
pub enum WorkerCommand {
    /// Open a transport. Answered by [`WorkerEvent::Connected`] or a fatal
    /// [`WorkerEvent::Error`] followed by [`WorkerEvent::Disconnected`].
    Connect(ConnectionSettings),
    /// Send an emergency stop to each of the given motors, then close the transport.
    Disconnect {
        /// Motors that receive `F7` (emergency stop) before the transport is closed.
        emergency_stop_ids: Vec<u16>,
    },
    /// Encode and send a typed command to motor `id`.
    Send {
        /// Target CAN ID.
        id: u16,
        /// Command to send.
        command: Command,
    },
    /// Send a raw frame as is (CAN log raw sender, #11).
    SendRaw(Frame),
    /// Send `F7` (emergency stop, non-priority form) to motor `id`.
    EmergencyStop {
        /// Target CAN ID.
        id: u16,
    },
    /// Send a command and report the first matching reply as [`WorkerEvent::Response`].
    /// Use [`WorkerHandle::request`] instead of building this directly.
    Request {
        /// Caller-chosen identifier echoed in the response.
        request_id: RequestId,
        /// Target CAN ID.
        id: u16,
        /// Command to send.
        command: Command,
        /// How long to wait for the reply.
        timeout: Duration,
    },
}

/// Why a request did not produce a reply.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum RequestError {
    /// No matching reply arrived within the timeout.
    Timeout,
    /// The worker is not connected (or the connection was lost while waiting).
    NotConnected,
    /// The command could not be encoded (parameter out of range, invalid ID).
    Encode(String),
    /// The transport refused the frame.
    Transport(String),
}

impl std::fmt::Display for RequestError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            RequestError::Timeout => write!(f, "no reply (timeout)"),
            RequestError::NotConnected => write!(f, "not connected"),
            RequestError::Encode(e) => write!(f, "cannot encode command: {e}"),
            RequestError::Transport(e) => write!(f, "transport error: {e}"),
        }
    }
}

/// Events from the worker to the GUI.
#[derive(Debug, Clone)]
pub enum WorkerEvent {
    /// The transport is open; carries its description (e.g. `slcan COM5 @ 500k`).
    Connected(String),
    /// The transport was closed. `reason` is `None` for a user-requested disconnect and
    /// describes the failure otherwise.
    Disconnected {
        /// Failure reason, `None` if the user disconnected.
        reason: Option<String>,
    },
    /// A frame was handed to the transport.
    FrameTx {
        /// The frame.
        frame: Frame,
        /// When it was sent.
        timestamp: Timestamp,
    },
    /// A frame was received.
    FrameRx {
        /// The frame.
        frame: Frame,
        /// When it was received.
        timestamp: Timestamp,
    },
    /// Something went wrong. Fatal errors are followed by [`WorkerEvent::Disconnected`].
    Error {
        /// Human readable message.
        message: String,
        /// `true` if the connection was lost because of this error.
        fatal: bool,
    },
    /// Result of a [`WorkerCommand::Request`].
    Response {
        /// The identifier given in the request.
        request_id: RequestId,
        /// The reply frame or why there is none.
        result: Result<Frame, RequestError>,
    },
}

/// Function that opens a transport; [`open_transport`] in the application, a mock in tests.
pub type TransportOpener =
    Box<dyn FnMut(&ConnectionSettings) -> Result<Box<dyn CanTransport>, TransportError> + Send>;

/// Function called after events were pushed, to wake up the GUI.
pub type Notifier = Box<dyn Fn() + Send>;

/// GUI-side handle of the worker thread. Dropping it stops the thread.
#[derive(Debug)]
pub struct WorkerHandle {
    commands: Option<Sender<WorkerCommand>>,
    events: Receiver<WorkerEvent>,
    thread: Option<JoinHandle<()>>,
    next_request_id: RequestId,
}

impl WorkerHandle {
    /// Starts the worker for the application: real transports, repaints `ctx` on events.
    pub fn spawn(ctx: eframe::egui::Context) -> Self {
        Self::spawn_with(
            Box::new(open_transport),
            Box::new(move || ctx.request_repaint()),
        )
    }

    /// Starts the worker with a custom transport opener and wake-up function.
    pub fn spawn_with(opener: TransportOpener, notify: Notifier) -> Self {
        let (cmd_tx, cmd_rx) = crossbeam_channel::unbounded();
        let (event_tx, event_rx) = crossbeam_channel::unbounded();
        let worker = Worker {
            commands: cmd_rx,
            events: event_tx,
            notify,
            opener,
            transport: None,
            pending: Vec::new(),
            dirty: false,
        };
        let thread = std::thread::Builder::new()
            .name("can-worker".into())
            .spawn(move || worker.run())
            .map_err(|e| tracing::error!("cannot start CAN worker thread: {e}"))
            .ok();
        Self {
            commands: Some(cmd_tx),
            events: event_rx,
            thread,
            next_request_id: 1,
        }
    }

    /// Queues a command for the worker.
    pub fn send(&self, command: WorkerCommand) {
        let delivered = self
            .commands
            .as_ref()
            .is_some_and(|tx| tx.send(command).is_ok());
        if !delivered {
            tracing::error!("CAN worker is not running; command dropped");
        }
    }

    /// Sends `command` to motor `id` and returns the identifier of the eventual
    /// [`WorkerEvent::Response`].
    pub fn request(&mut self, id: u16, command: Command, timeout: Duration) -> RequestId {
        let request_id = self.next_request_id;
        self.next_request_id += 1;
        self.send(WorkerCommand::Request {
            request_id,
            id,
            command,
            timeout,
        });
        request_id
    }

    /// Returns the events received so far without blocking.
    pub fn poll_events(&self) -> impl Iterator<Item = WorkerEvent> + '_ {
        self.events.try_iter()
    }
}

impl Drop for WorkerHandle {
    fn drop(&mut self) {
        // Closing the command channel ends the worker loop.
        self.commands = None;
        let panicked = self.thread.take().is_some_and(|t| t.join().is_err());
        if panicked {
            tracing::error!("CAN worker thread panicked");
        }
    }
}

/// Command code of the reply that answers `command` sent as `frame`.
///
/// Usually the code of the request itself; the answer to [`Command::ReadParam`] (`00H`)
/// carries the code of the parameter's set command instead (manual 5.1.10).
pub fn reply_code(command: &Command, frame: &Frame) -> Option<u8> {
    match command {
        Command::ReadParam { code, .. } => Some(*code),
        _ => frame.data().first().copied(),
    }
}

/// A request waiting for its reply.
#[derive(Debug)]
struct PendingRequest {
    request_id: RequestId,
    id: u16,
    code: u8,
    deadline: Instant,
}

/// State owned by the worker thread.
struct Worker {
    commands: Receiver<WorkerCommand>,
    events: Sender<WorkerEvent>,
    notify: Notifier,
    opener: TransportOpener,
    transport: Option<Box<dyn CanTransport>>,
    pending: Vec<PendingRequest>,
    /// Events were pushed since the GUI was last notified.
    dirty: bool,
}

impl Worker {
    fn run(mut self) {
        loop {
            let keep_running = if self.transport.is_some() {
                self.run_connected_step()
            } else {
                // Idle: block until the next command.
                match self.commands.recv() {
                    Ok(cmd) => {
                        self.handle_command(cmd);
                        true
                    }
                    Err(_) => false,
                }
            };
            self.flush_notify();
            if !keep_running {
                break;
            }
        }
        self.transport = None;
    }

    /// Handles queued commands, reads frames and expires requests. Returns `false` when the
    /// GUI has gone away.
    fn run_connected_step(&mut self) -> bool {
        loop {
            match self.commands.try_recv() {
                Ok(cmd) => self.handle_command(cmd),
                Err(TryRecvError::Empty) => break,
                Err(TryRecvError::Disconnected) => return false,
            }
        }
        self.poll_rx();
        self.expire_requests();
        true
    }

    fn handle_command(&mut self, cmd: WorkerCommand) {
        match cmd {
            WorkerCommand::Connect(settings) => self.connect(&settings),
            WorkerCommand::Disconnect { emergency_stop_ids } => {
                self.disconnect(&emergency_stop_ids)
            }
            WorkerCommand::Send { id, command } => {
                if let Some(frame) = self.encode(id, &command) {
                    let _ = self.transmit(frame);
                }
            }
            WorkerCommand::SendRaw(frame) => {
                let _ = self.transmit(frame);
            }
            WorkerCommand::EmergencyStop { id } => self.emergency_stop(id),
            WorkerCommand::Request {
                request_id,
                id,
                command,
                timeout,
            } => self.start_request(request_id, id, &command, timeout),
        }
    }

    fn connect(&mut self, settings: &ConnectionSettings) {
        if self.transport.is_some() {
            self.error("already connected; disconnect first".into(), false);
            return;
        }
        match (self.opener)(settings) {
            Ok(transport) => {
                let description = transport.describe();
                tracing::info!("connected: {description}");
                self.transport = Some(transport);
                self.push(WorkerEvent::Connected(description));
            }
            Err(e) => {
                let message = e.to_string();
                tracing::warn!("connect failed: {message}");
                self.error(message.clone(), true);
                self.push(WorkerEvent::Disconnected {
                    reason: Some(message),
                });
            }
        }
    }

    fn disconnect(&mut self, emergency_stop_ids: &[u16]) {
        if self.transport.is_none() {
            return;
        }
        for &id in emergency_stop_ids {
            self.emergency_stop(id);
            if self.transport.is_none() {
                // The stop itself failed fatally; `Disconnected` was already reported.
                return;
            }
        }
        self.close(None);
    }

    fn emergency_stop(&mut self, id: u16) {
        tracing::info!(id, "emergency stop");
        if let Some(frame) = self.encode(id, &Command::EmergencyStop { priority: false }) {
            let _ = self.transmit(frame);
        }
    }

    fn start_request(
        &mut self,
        request_id: RequestId,
        id: u16,
        command: &Command,
        timeout: Duration,
    ) {
        let frame = match command.encode(id) {
            Ok(frame) => frame,
            Err(e) => {
                return self.respond(request_id, Err(RequestError::Encode(e.to_string())));
            }
        };
        if let Err(e) = self.transmit(frame) {
            return self.respond(request_id, Err(e));
        }
        if let Some(code) = reply_code(command, &frame) {
            self.pending.push(PendingRequest {
                request_id,
                id,
                code,
                deadline: Instant::now() + timeout,
            });
        }
    }

    fn encode(&mut self, id: u16, command: &Command) -> Option<Frame> {
        match command.encode(id) {
            Ok(frame) => Some(frame),
            Err(e) => {
                self.error(format!("cannot encode {}: {e}", command.name()), false);
                None
            }
        }
    }

    /// Sends a frame and reports it; transport errors are reported and returned.
    fn transmit(&mut self, frame: Frame) -> Result<(), RequestError> {
        let Some(transport) = self.transport.as_mut() else {
            self.error("not connected".into(), false);
            return Err(RequestError::NotConnected);
        };
        match transport.send(&frame) {
            Ok(()) => {
                self.push(WorkerEvent::FrameTx {
                    frame,
                    timestamp: Instant::now(),
                });
                Ok(())
            }
            Err(e) => {
                let message = e.to_string();
                self.transport_error(e);
                Err(RequestError::Transport(message))
            }
        }
    }

    /// Reads all available frames (bounded by [`MAX_RX_BATCH`]).
    fn poll_rx(&mut self) {
        let mut timeout = RX_POLL_TIMEOUT;
        for _ in 0..MAX_RX_BATCH {
            let Some(transport) = self.transport.as_mut() else {
                return;
            };
            match transport.recv(timeout) {
                Ok(Some(frame)) => self.on_frame(frame),
                Ok(None) => return,
                Err(e) => return self.transport_error(e),
            }
            timeout = Duration::ZERO;
        }
    }

    fn on_frame(&mut self, frame: Frame) {
        self.push(WorkerEvent::FrameRx {
            frame,
            timestamp: Instant::now(),
        });
        let code = frame.data().first().copied();
        if let Some(pos) = self
            .pending
            .iter()
            .position(|p| p.id == frame.id() && Some(p.code) == code)
        {
            let pending = self.pending.remove(pos);
            self.respond(pending.request_id, Ok(frame));
        }
    }

    fn expire_requests(&mut self) {
        let now = Instant::now();
        let (expired, waiting): (Vec<_>, Vec<_>) = std::mem::take(&mut self.pending)
            .into_iter()
            .partition(|p| p.deadline <= now);
        self.pending = waiting;
        for p in expired {
            self.respond(p.request_id, Err(RequestError::Timeout));
        }
    }

    fn transport_error(&mut self, e: TransportError) {
        let message = e.to_string();
        if e.is_fatal() {
            tracing::error!("fatal transport error: {message}");
            self.error(message.clone(), true);
            self.close(Some(message));
        } else {
            tracing::warn!("transport error: {message}");
            self.error(message, false);
        }
    }

    /// Drops the transport, fails pending requests and reports the disconnect.
    fn close(&mut self, reason: Option<String>) {
        self.transport = None;
        for p in std::mem::take(&mut self.pending) {
            self.respond(p.request_id, Err(RequestError::NotConnected));
        }
        self.push(WorkerEvent::Disconnected { reason });
    }

    fn respond(&mut self, request_id: RequestId, result: Result<Frame, RequestError>) {
        self.push(WorkerEvent::Response { request_id, result });
    }

    fn error(&mut self, message: String, fatal: bool) {
        self.push(WorkerEvent::Error { message, fatal });
    }

    fn push(&mut self, event: WorkerEvent) {
        // If the GUI is gone the event is irrelevant; the loop ends on the next command poll.
        let _ = self.events.send(event);
        self.dirty = true;
    }

    fn flush_notify(&mut self) {
        if std::mem::take(&mut self.dirty) {
            (self.notify)();
        }
    }
}

#[cfg(test)]
mod tests {
    use std::collections::VecDeque;
    use std::sync::{Arc, Mutex};

    use can_transport::Bitrate;

    use super::*;
    use crate::connection::Interface;

    /// Shared state of a [`MockTransport`], inspected by the tests.
    #[derive(Debug, Default)]
    struct MockBus {
        sent: Vec<Frame>,
        /// Items returned by `recv`, in order.
        incoming: VecDeque<Result<Frame, TransportError>>,
        /// Error returned by the next `send`.
        send_error: Option<TransportError>,
        dropped: bool,
    }

    #[derive(Debug)]
    struct MockTransport(Arc<Mutex<MockBus>>);

    impl MockTransport {
        fn bus(&self) -> std::sync::MutexGuard<'_, MockBus> {
            self.0.lock().expect("mock bus poisoned")
        }
    }

    impl CanTransport for MockTransport {
        fn send(&mut self, frame: &Frame) -> Result<(), TransportError> {
            let mut bus = self.bus();
            if let Some(e) = bus.send_error.take() {
                return Err(e);
            }
            bus.sent.push(*frame);
            Ok(())
        }

        fn recv(&mut self, timeout: Duration) -> Result<Option<Frame>, TransportError> {
            if let Some(item) = self.bus().incoming.pop_front() {
                return item.map(Some);
            }
            std::thread::sleep(timeout.min(Duration::from_millis(1)));
            Ok(None)
        }

        fn describe(&self) -> String {
            "mock".into()
        }
    }

    impl Drop for MockTransport {
        fn drop(&mut self) {
            self.bus().dropped = true;
        }
    }

    struct Fixture {
        handle: WorkerHandle,
        bus: Arc<Mutex<MockBus>>,
    }

    impl Fixture {
        fn new() -> Self {
            let bus = Arc::new(Mutex::new(MockBus::default()));
            let shared = Arc::clone(&bus);
            let opener: TransportOpener = Box::new(move |s: &ConnectionSettings| {
                if s.port == "missing" {
                    return Err(TransportError::Open("port not found".into()));
                }
                Ok(Box::new(MockTransport(Arc::clone(&shared))) as Box<dyn CanTransport>)
            });
            Self {
                handle: WorkerHandle::spawn_with(opener, Box::new(|| {})),
                bus,
            }
        }

        fn bus(&self) -> std::sync::MutexGuard<'_, MockBus> {
            self.bus.lock().expect("mock bus poisoned")
        }

        fn connect(&self, port: &str) {
            self.handle.send(WorkerCommand::Connect(ConnectionSettings {
                interface: Interface::Slcan,
                port: port.into(),
                bitrate: Bitrate::K500,
            }));
        }

        /// Waits for the next event that is not a frame report.
        fn next_event(&self) -> WorkerEvent {
            self.handle
                .events
                .recv_timeout(Duration::from_secs(2))
                .expect("no event from worker")
        }

        /// Waits for the next event matching `pred`, skipping others.
        fn wait_for(&self, mut pred: impl FnMut(&WorkerEvent) -> bool) -> WorkerEvent {
            loop {
                let event = self.next_event();
                if pred(&event) {
                    return event;
                }
            }
        }

        fn connected(port: &str) -> Self {
            let f = Self::new();
            f.connect(port);
            match f.next_event() {
                WorkerEvent::Connected(description) => assert_eq!(description, "mock"),
                other => panic!("expected Connected, got {other:?}"),
            }
            f
        }
    }

    fn estop_frame(id: u16) -> Frame {
        Command::EmergencyStop { priority: false }
            .encode(id)
            .expect("valid frame")
    }

    #[test]
    fn connect_send_and_receive() {
        let f = Fixture::connected("COM1");

        f.handle.send(WorkerCommand::Send {
            id: 1,
            command: Command::Enable(true),
        });
        let expected = Command::Enable(true).encode(1).expect("valid frame");
        match f.next_event() {
            WorkerEvent::FrameTx { frame, .. } => assert_eq!(frame, expected),
            other => panic!("expected FrameTx, got {other:?}"),
        }
        assert_eq!(f.bus().sent, vec![expected]);

        let reply = Frame::with_crc(1, &[0xF3, 0x01]).expect("valid frame");
        f.bus().incoming.push_back(Ok(reply));
        match f.next_event() {
            WorkerEvent::FrameRx { frame, .. } => assert_eq!(frame, reply),
            other => panic!("expected FrameRx, got {other:?}"),
        }
    }

    #[test]
    fn connect_failure_reports_fatal_error_and_disconnected() {
        let f = Fixture::new();
        f.connect("missing");
        assert!(matches!(
            f.next_event(),
            WorkerEvent::Error { fatal: true, .. }
        ));
        match f.next_event() {
            WorkerEvent::Disconnected { reason } => {
                assert!(reason.is_some_and(|r| r.contains("port not found")));
            }
            other => panic!("expected Disconnected, got {other:?}"),
        }
    }

    #[test]
    fn emergency_stop_command() {
        let f = Fixture::connected("COM1");
        f.handle.send(WorkerCommand::EmergencyStop { id: 5 });
        f.wait_for(|e| matches!(e, WorkerEvent::FrameTx { .. }));
        assert_eq!(f.bus().sent, vec![estop_frame(5)]);
        assert_eq!(estop_frame(5).payload(), &[0xF7]);
    }

    #[test]
    fn disconnect_sends_emergency_stop_before_closing() {
        let f = Fixture::connected("COM1");
        f.handle.send(WorkerCommand::Disconnect {
            emergency_stop_ids: vec![1, 3],
        });
        match f.wait_for(|e| matches!(e, WorkerEvent::Disconnected { .. })) {
            WorkerEvent::Disconnected { reason } => assert_eq!(reason, None),
            _ => unreachable!(),
        }
        let bus = f.bus();
        assert_eq!(bus.sent, vec![estop_frame(1), estop_frame(3)]);
        assert!(bus.dropped, "transport must be closed");
    }

    #[test]
    fn fatal_receive_error_disconnects() {
        let f = Fixture::connected("COM1");
        f.bus()
            .incoming
            .push_back(Err(TransportError::Disconnected));
        match f.next_event() {
            WorkerEvent::Error { fatal, message } => {
                assert!(fatal);
                assert_eq!(message, "CAN adapter disconnected");
            }
            other => panic!("expected Error, got {other:?}"),
        }
        match f.next_event() {
            WorkerEvent::Disconnected { reason } => {
                assert_eq!(reason.as_deref(), Some("CAN adapter disconnected"));
            }
            other => panic!("expected Disconnected, got {other:?}"),
        }
        assert!(f.bus().dropped);

        // Commands after the loss are rejected without panicking.
        f.handle.send(WorkerCommand::EmergencyStop { id: 1 });
        assert!(matches!(
            f.next_event(),
            WorkerEvent::Error { fatal: false, .. }
        ));
    }

    #[test]
    fn non_fatal_error_keeps_connection() {
        let f = Fixture::connected("COM1");
        f.bus().send_error = Some(TransportError::Bus("error passive".into()));
        f.handle.send(WorkerCommand::EmergencyStop { id: 1 });
        assert!(matches!(
            f.next_event(),
            WorkerEvent::Error { fatal: false, .. }
        ));
        f.handle.send(WorkerCommand::EmergencyStop { id: 1 });
        assert!(matches!(f.next_event(), WorkerEvent::FrameTx { .. }));
    }

    #[test]
    fn send_while_disconnected_is_an_error() {
        let f = Fixture::new();
        f.handle.send(WorkerCommand::SendRaw(estop_frame(1)));
        assert!(matches!(
            f.next_event(),
            WorkerEvent::Error { fatal: false, .. }
        ));
    }

    #[test]
    fn request_matches_reply_by_id_and_code() {
        let mut f = Fixture::connected("COM1");
        let request_id = f
            .handle
            .request(2, Command::Enable(true), Duration::from_secs(5));
        f.wait_for(|e| matches!(e, WorkerEvent::FrameTx { .. }));

        // A reply from another motor and an unrelated reply do not match.
        let other_motor = Frame::with_crc(3, &[0xF3, 0x01]).expect("valid frame");
        let other_code = Frame::with_crc(2, &[0x30, 0x01]).expect("valid frame");
        let reply = Frame::with_crc(2, &[0xF3, 0x01]).expect("valid frame");
        f.bus()
            .incoming
            .extend([Ok(other_motor), Ok(other_code), Ok(reply)]);

        match f.wait_for(|e| matches!(e, WorkerEvent::Response { .. })) {
            WorkerEvent::Response {
                request_id: got,
                result,
            } => {
                assert_eq!(got, request_id);
                assert_eq!(result, Ok(reply));
            }
            _ => unreachable!(),
        }
    }

    #[test]
    fn read_param_request_matches_reply_with_parameter_code() {
        let mut f = Fixture::connected("COM1");
        let command = Command::ReadParam {
            code: 0x82,
            sub: None,
        };
        let request_id = f.handle.request(1, command, Duration::from_secs(5));
        f.wait_for(|e| matches!(e, WorkerEvent::FrameTx { .. }));
        let reply = Frame::with_crc(1, &[0x82, 0x05]).expect("valid frame");
        f.bus().incoming.push_back(Ok(reply));
        match f.wait_for(|e| matches!(e, WorkerEvent::Response { .. })) {
            WorkerEvent::Response {
                request_id: got,
                result,
            } => {
                assert_eq!(got, request_id);
                assert_eq!(result, Ok(reply));
            }
            _ => unreachable!(),
        }
    }

    #[test]
    fn request_times_out() {
        let mut f = Fixture::connected("COM1");
        let request_id = f
            .handle
            .request(1, Command::Enable(true), Duration::from_millis(20));
        match f.wait_for(|e| matches!(e, WorkerEvent::Response { .. })) {
            WorkerEvent::Response {
                request_id: got,
                result,
            } => {
                assert_eq!(got, request_id);
                assert_eq!(result, Err(RequestError::Timeout));
            }
            _ => unreachable!(),
        }
    }

    #[test]
    fn request_while_disconnected_fails_immediately() {
        let mut f = Fixture::new();
        let request_id = f
            .handle
            .request(1, Command::Enable(true), Duration::from_secs(5));
        match f.wait_for(|e| matches!(e, WorkerEvent::Response { .. })) {
            WorkerEvent::Response {
                request_id: got,
                result,
            } => {
                assert_eq!(got, request_id);
                assert_eq!(result, Err(RequestError::NotConnected));
            }
            _ => unreachable!(),
        }
    }

    #[test]
    fn dropping_the_handle_stops_the_thread() {
        let f = Fixture::connected("COM1");
        let bus = Arc::clone(&f.bus);
        drop(f);
        assert!(bus.lock().expect("mock bus poisoned").dropped);
    }
}
