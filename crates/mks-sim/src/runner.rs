//! Threaded runner connecting simulated motors to a virtual CAN bus.

use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use can_transport::virtual_bus::{VirtualBus, VirtualEndpoint};
use can_transport::{CanTransport, Frame};

use crate::motor::{MotorState, SimMotor};

/// Fault injection settings of one simulated motor; change them at runtime with
/// [`SimHandle::set_faults`] / [`SimHandle::update_faults`].
///
/// All faults are off by default.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct FaultConfig {
    /// Mechanically lock the rotor (see [`SimMotor::set_rotor_locked`]); trips the
    /// stall protection when it is enabled (`88H`/`9DH`).
    pub stall: bool,
    /// Drop every frame the motor sends.
    pub mute: bool,
    /// Probability (0.0..=1.0) that a sent frame is dropped.
    pub drop_probability: f64,
    /// Probability (0.0..=1.0) that a sent frame carries a corrupted CRC byte.
    pub corrupt_crc_probability: f64,
    /// Delay added to every frame the motor sends.
    pub response_delay: Duration,
}

/// Small deterministic xorshift generator for the probabilistic faults.
#[derive(Debug, Clone, Copy)]
struct Rng(u64);

impl Rng {
    fn new(seed: u64) -> Self {
        Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1)
    }

    /// Uniform value in `[0, 1)`.
    fn next_f64(&mut self) -> f64 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.0 = x;
        (x >> 11) as f64 / (1u64 << 53) as f64
    }
}

#[derive(Debug)]
struct Slot {
    motor: SimMotor,
    faults: FaultConfig,
    rng: Rng,
}

impl Slot {
    fn new(motor: SimMotor) -> Self {
        let rng = Rng::new(u64::from(motor.id()) + 1);
        Slot {
            motor,
            faults: FaultConfig::default(),
            rng,
        }
    }

    /// Applies the output faults and queues the frames for sending at their due time.
    fn enqueue(
        &mut self,
        frames: Vec<Frame>,
        now: Instant,
        queue: &mut VecDeque<(Instant, Frame)>,
    ) {
        for frame in frames {
            let f = self.faults;
            if f.mute || (f.drop_probability > 0.0 && self.rng.next_f64() < f.drop_probability) {
                continue;
            }
            let frame = if f.corrupt_crc_probability > 0.0
                && self.rng.next_f64() < f.corrupt_crc_probability
            {
                corrupt_crc(&frame)
            } else {
                frame
            };
            let due = now + f.response_delay;
            // Keep the queue sorted by due time (stable for equal times).
            let pos = queue.partition_point(|(t, _)| *t <= due);
            queue.insert(pos, (due, frame));
        }
    }
}

/// Returns `frame` with its last (CRC) byte inverted.
fn corrupt_crc(frame: &Frame) -> Frame {
    let mut data = [0u8; 8];
    let len = frame.len();
    data[..len].copy_from_slice(frame.data());
    if let Some(last) = data[..len].last_mut() {
        *last = !*last;
    }
    Frame::new(frame.id(), &data[..len]).unwrap_or(*frame)
}

#[derive(Debug, Default)]
struct State {
    slots: Vec<Slot>,
    outgoing: VecDeque<(Instant, Frame)>,
}

impl State {
    fn slot_mut(&mut self, id: u16) -> Option<&mut Slot> {
        self.slots.iter_mut().find(|s| s.motor.id() == id)
    }
}

/// Cloneable, thread-safe handle to the motors of a running [`Simulator`].
///
/// Motors are addressed by their **current** CAN ID (which changes with `8BH`).
#[derive(Debug, Clone, Default)]
pub struct SimHandle {
    state: Arc<Mutex<State>>,
}

impl SimHandle {
    fn lock(&self) -> MutexGuard<'_, State> {
        self.state.lock().unwrap_or_else(PoisonError::into_inner)
    }

    /// CAN IDs of all simulated motors.
    pub fn ids(&self) -> Vec<u16> {
        self.lock().slots.iter().map(|s| s.motor.id()).collect()
    }

    /// Adds another motor to the running simulation.
    pub fn add_motor(&self, motor: SimMotor) {
        self.lock().slots.push(Slot::new(motor));
    }

    /// State snapshot of the motor with CAN ID `id`.
    pub fn state(&self, id: u16) -> Option<MotorState> {
        self.lock().slot_mut(id).map(|s| s.motor.state())
    }

    /// Runs `f` with exclusive access to the motor with CAN ID `id` (e.g. to change its
    /// parameters or call [`SimMotor::trigger_stall_protection`]). Frames the motor
    /// produces as a result are sent with the next tick.
    pub fn with_motor<R>(&self, id: u16, f: impl FnOnce(&mut SimMotor) -> R) -> Option<R> {
        self.lock().slot_mut(id).map(|s| f(&mut s.motor))
    }

    /// Current fault settings of motor `id`.
    pub fn faults(&self, id: u16) -> Option<FaultConfig> {
        self.lock().slot_mut(id).map(|s| s.faults)
    }

    /// Replaces the fault settings of motor `id`. Returns `false` if there is no such
    /// motor.
    pub fn set_faults(&self, id: u16, faults: FaultConfig) -> bool {
        self.update_faults(id, |f| *f = faults)
    }

    /// Modifies the fault settings of motor `id`. Returns `false` if there is no such
    /// motor.
    pub fn update_faults(&self, id: u16, f: impl FnOnce(&mut FaultConfig)) -> bool {
        let mut state = self.lock();
        let Some(slot) = state.slot_mut(id) else {
            return false;
        };
        f(&mut slot.faults);
        let stall = slot.faults.stall;
        if slot.motor.state().rotor_locked != stall {
            slot.motor.set_rotor_locked(stall);
        }
        true
    }

    /// Applies the same fault settings to every motor.
    pub fn set_all_faults(&self, faults: FaultConfig) {
        for id in self.ids() {
            self.set_faults(id, faults);
        }
    }

    /// Shortcut: lock (`true`) or free the rotor of motor `id`.
    pub fn set_stall(&self, id: u16, stall: bool) -> bool {
        self.update_faults(id, |f| f.stall = stall)
    }

    /// Shortcut: silence (`true`) or un-silence motor `id`.
    pub fn set_mute(&self, id: u16, mute: bool) -> bool {
        self.update_faults(id, |f| f.mute = mute)
    }

    /// Feeds a received frame to all motors; queues their output.
    fn receive(&self, frame: &Frame, now: Instant) {
        let mut guard = self.lock();
        let State { slots, outgoing } = &mut *guard;
        for slot in slots.iter_mut() {
            let out = slot.motor.handle_frame(frame, now);
            slot.enqueue(out, now, outgoing);
        }
    }

    /// Advances all motors and returns the frames due for sending.
    fn tick(&self, now: Instant) -> Vec<Frame> {
        let mut guard = self.lock();
        let State { slots, outgoing } = &mut *guard;
        for slot in slots.iter_mut() {
            let out = slot.motor.tick(now);
            slot.enqueue(out, now, outgoing);
        }
        let mut due = Vec::new();
        while outgoing.front().is_some_and(|(t, _)| *t <= now) {
            if let Some((_, f)) = outgoing.pop_front() {
                due.push(f);
            }
        }
        due
    }
}

/// Simulated motors running on a background thread, attached to a [`VirtualBus`].
///
/// The thread answers frames as soon as they arrive and advances the motors about
/// every millisecond (the kinematics are integrated in 1 ms steps regardless of the
/// actual tick rate). It stops when the `Simulator` is dropped (which joins the
/// thread), on [`Simulator::stop`], or when the bus is closed.
#[derive(Debug)]
pub struct Simulator {
    handle: SimHandle,
    stop: Arc<AtomicBool>,
    thread: Option<JoinHandle<()>>,
}

/// Interval of the simulation loop.
const TICK: Duration = Duration::from_millis(1);

impl Simulator {
    /// Spawns default motors ([`SimMotor::new`]) with the given CAN IDs on `bus`.
    pub fn spawn(bus: &VirtualBus, ids: impl IntoIterator<Item = u16>) -> Simulator {
        Self::spawn_motors(bus, ids.into_iter().map(SimMotor::new))
    }

    /// Spawns preconfigured motors on `bus`.
    pub fn spawn_motors(bus: &VirtualBus, motors: impl IntoIterator<Item = SimMotor>) -> Simulator {
        let handle = SimHandle::default();
        for m in motors {
            handle.add_motor(m);
        }
        let endpoint = bus.endpoint();
        let stop = Arc::new(AtomicBool::new(false));
        let thread = {
            let handle = handle.clone();
            let stop = Arc::clone(&stop);
            std::thread::Builder::new()
                .name("mks-sim".into())
                .spawn(move || run(endpoint, &handle, &stop))
                .ok()
        };
        if thread.is_none() {
            tracing::error!("cannot spawn the simulator thread");
        }
        Simulator {
            handle,
            stop,
            thread,
        }
    }

    /// Handle for inspecting motors and injecting faults.
    pub fn handle(&self) -> SimHandle {
        self.handle.clone()
    }

    /// `true` while the simulation thread is running.
    pub fn is_running(&self) -> bool {
        self.thread.as_ref().is_some_and(|t| !t.is_finished())
    }

    /// Stops the simulation thread and waits for it to finish.
    pub fn stop(mut self) {
        self.shutdown();
    }

    fn shutdown(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(t) = self.thread.take() {
            if t.join().is_err() {
                tracing::error!("simulator thread panicked");
            }
        }
    }
}

impl Drop for Simulator {
    fn drop(&mut self) {
        self.shutdown();
    }
}

fn run(mut endpoint: VirtualEndpoint, handle: &SimHandle, stop: &AtomicBool) {
    tracing::debug!("simulator started on {}", endpoint.describe());
    while !stop.load(Ordering::Relaxed) {
        match endpoint.recv(TICK) {
            Ok(Some(frame)) => handle.receive(&frame, Instant::now()),
            Ok(None) => {}
            Err(e) if e.is_fatal() => break,
            Err(e) => tracing::warn!("simulator receive error: {e}"),
        }
        for frame in handle.tick(Instant::now()) {
            match endpoint.send(&frame) {
                Ok(()) => {}
                Err(e) if e.is_fatal() => return,
                Err(e) => tracing::warn!("simulator send error: {e}"),
            }
        }
    }
    tracing::debug!("simulator stopped");
}

/// Creates a new [`VirtualBus`] with simulated motors on the given CAN IDs and returns
/// the running simulator plus an endpoint for the application.
///
/// ```
/// use std::time::Duration;
/// use can_transport::CanTransport;
/// use mks_protocol::{Command, Response};
///
/// let (_sim, mut bus) = mks_sim::connect([1]);
/// bus.send(&Command::ReadEnable.encode(1)?)?;
/// let reply = bus.recv(Duration::from_secs(1))?.expect("reply");
/// assert_eq!(Response::decode(&reply)?, Response::Enabled(false));
/// # Ok::<(), Box<dyn std::error::Error>>(())
/// ```
pub fn connect(ids: impl IntoIterator<Item = u16>) -> (Simulator, VirtualEndpoint) {
    let bus = VirtualBus::new();
    // Attach the application endpoint first so no frame can be missed.
    let endpoint = bus.endpoint();
    let sim = Simulator::spawn(&bus, ids);
    (sim, endpoint)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rng_is_uniform_enough() {
        let mut r = Rng::new(1);
        let n = 10_000;
        let below = (0..n).filter(|_| r.next_f64() < 0.25).count();
        assert!((2000..3000).contains(&below), "{below}");
    }

    #[test]
    fn corrupt_crc_inverts_last_byte() {
        let f = Frame::with_crc(1, &[0xF3, 1]).expect("frame");
        let c = corrupt_crc(&f);
        assert!(!c.has_valid_crc());
        assert_eq!(c.payload(), f.payload());
    }

    #[test]
    fn delayed_frames_are_released_in_order() {
        let handle = SimHandle::default();
        handle.add_motor(SimMotor::new(1));
        handle.update_faults(1, |f| f.response_delay = Duration::from_millis(50));
        let t0 = Instant::now();
        let read = Frame::with_crc(1, &[0x3A]).expect("frame");
        handle.receive(&read, t0);
        assert!(handle.tick(t0 + Duration::from_millis(49)).is_empty());
        assert_eq!(handle.tick(t0 + Duration::from_millis(50)).len(), 1);
    }
}
