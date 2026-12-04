//! In-process virtual CAN bus used by the simulator and by tests.
//!
//! A [`VirtualBus`] is a cheap, cloneable handle to a shared bus. Every call to
//! [`VirtualBus::endpoint`] attaches a new [`VirtualEndpoint`], which implements
//! [`CanTransport`]. Like on a real CAN bus, a frame sent by one endpoint is delivered to
//! **all other** endpoints (never echoed back to the sender). The bus is bitrate-agnostic
//! and lossless; delivery order between two endpoints is preserved.
//!
//! [`VirtualBus::close`] simulates unplugging the adapter: all endpoints first drain the
//! frames already queued for them and then report [`TransportError::Disconnected`].
//!
//! ```
//! use std::time::Duration;
//! use can_transport::{CanTransport, Frame};
//! use can_transport::virtual_bus::VirtualBus;
//!
//! # fn main() -> Result<(), Box<dyn std::error::Error>> {
//! let bus = VirtualBus::new();
//! let mut host = bus.endpoint();
//! let mut device = bus.endpoint();
//! host.send(&Frame::with_crc(1, &[0x30])?)?;
//! let got = device.recv(Duration::from_millis(100))?;
//! assert_eq!(got, Some(Frame::with_crc(1, &[0x30])?));
//! // The sender does not receive its own frame.
//! assert_eq!(host.recv(Duration::ZERO)?, None);
//! # Ok(())
//! # }
//! ```

use std::fmt;
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::time::Duration;

use crossbeam_channel::{Receiver, RecvTimeoutError, Sender, TryRecvError};

use crate::{CanTransport, Frame, TransportError};

#[derive(Debug, Default)]
struct BusInner {
    /// Attached endpoints: `(endpoint id, sender into its receive queue)`.
    endpoints: Vec<(u64, Sender<Frame>)>,
    next_id: u64,
    closed: bool,
}

#[derive(Debug, Default)]
struct Shared {
    inner: Mutex<BusInner>,
}

impl Shared {
    fn lock(&self) -> MutexGuard<'_, BusInner> {
        // The bus state stays consistent even if a holder panicked.
        self.inner.lock().unwrap_or_else(PoisonError::into_inner)
    }
}

/// Handle to an in-process CAN bus. Clones refer to the same bus.
#[derive(Clone, Default)]
pub struct VirtualBus {
    shared: Arc<Shared>,
}

impl fmt::Debug for VirtualBus {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let inner = self.shared.lock();
        f.debug_struct("VirtualBus")
            .field("endpoints", &inner.endpoints.len())
            .field("closed", &inner.closed)
            .finish()
    }
}

impl VirtualBus {
    /// Creates a new, empty bus.
    pub fn new() -> Self {
        Self::default()
    }

    /// Attaches a new endpoint to the bus.
    ///
    /// The endpoint receives every frame sent by any other endpoint from now on.
    /// An endpoint attached to a closed bus is immediately disconnected.
    pub fn endpoint(&self) -> VirtualEndpoint {
        let (tx, rx) = crossbeam_channel::unbounded();
        let mut inner = self.shared.lock();
        let id = inner.next_id;
        inner.next_id += 1;
        if !inner.closed {
            inner.endpoints.push((id, tx));
        }
        // On a closed bus `tx` is dropped here, so `rx` reports disconnection.
        drop(inner);
        VirtualEndpoint {
            id,
            rx,
            shared: Arc::clone(&self.shared),
        }
    }

    /// Number of endpoints currently attached.
    pub fn endpoint_count(&self) -> usize {
        self.shared.lock().endpoints.len()
    }

    /// Closes the bus, simulating a disconnected adapter.
    ///
    /// Afterwards [`CanTransport::send`] fails with [`TransportError::Disconnected`] on
    /// every endpoint and [`CanTransport::recv`] does so once the already queued frames
    /// have been received. Blocked receivers wake up immediately.
    pub fn close(&self) {
        let mut inner = self.shared.lock();
        inner.closed = true;
        // Dropping the senders wakes every receiver blocked in `recv_timeout`.
        inner.endpoints.clear();
    }

    /// `true` after [`VirtualBus::close`].
    pub fn is_closed(&self) -> bool {
        self.shared.lock().closed
    }
}

/// One node attached to a [`VirtualBus`]; implements [`CanTransport`].
///
/// Dropping the endpoint detaches it from the bus.
pub struct VirtualEndpoint {
    id: u64,
    rx: Receiver<Frame>,
    shared: Arc<Shared>,
}

impl fmt::Debug for VirtualEndpoint {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("VirtualEndpoint")
            .field("id", &self.id)
            .field("queued", &self.rx.len())
            .finish()
    }
}

impl VirtualEndpoint {
    /// A handle to the bus this endpoint is attached to.
    pub fn bus(&self) -> VirtualBus {
        VirtualBus {
            shared: Arc::clone(&self.shared),
        }
    }

    /// Number of received frames waiting in this endpoint's queue.
    pub fn pending(&self) -> usize {
        self.rx.len()
    }
}

impl CanTransport for VirtualEndpoint {
    fn send(&mut self, frame: &Frame) -> Result<(), TransportError> {
        let mut inner = self.shared.lock();
        if inner.closed {
            return Err(TransportError::Disconnected);
        }
        // Deliver to everybody else; forget endpoints whose receiver is gone.
        inner
            .endpoints
            .retain(|(id, tx)| *id == self.id || tx.send(*frame).is_ok());
        Ok(())
    }

    fn recv(&mut self, timeout: Duration) -> Result<Option<Frame>, TransportError> {
        if timeout.is_zero() {
            return match self.rx.try_recv() {
                Ok(f) => Ok(Some(f)),
                Err(TryRecvError::Empty) => Ok(None),
                Err(TryRecvError::Disconnected) => Err(TransportError::Disconnected),
            };
        }
        match self.rx.recv_timeout(timeout) {
            Ok(f) => Ok(Some(f)),
            Err(RecvTimeoutError::Timeout) => Ok(None),
            Err(RecvTimeoutError::Disconnected) => Err(TransportError::Disconnected),
        }
    }

    fn describe(&self) -> String {
        format!("virtual CAN bus (endpoint {})", self.id)
    }
}

impl Drop for VirtualEndpoint {
    fn drop(&mut self) {
        let id = self.id;
        self.shared.lock().endpoints.retain(|(e, _)| *e != id);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Instant;

    fn frame(id: u16, b: u8) -> Frame {
        Frame::with_crc(id, &[b]).expect("valid frame")
    }

    #[test]
    fn delivers_to_all_others_but_not_sender() {
        let bus = VirtualBus::new();
        let mut a = bus.endpoint();
        let mut b = bus.endpoint();
        let mut c = bus.endpoint();
        a.send(&frame(1, 0x30)).expect("send");
        assert_eq!(b.recv(Duration::ZERO).expect("recv"), Some(frame(1, 0x30)));
        assert_eq!(c.recv(Duration::ZERO).expect("recv"), Some(frame(1, 0x30)));
        assert_eq!(a.recv(Duration::ZERO).expect("recv"), None);
        assert_eq!(bus.endpoint_count(), 3);
    }

    #[test]
    fn preserves_order() {
        let bus = VirtualBus::new();
        let mut a = bus.endpoint();
        let mut b = bus.endpoint();
        for i in 0..100u8 {
            a.send(&frame(2, i)).expect("send");
        }
        assert_eq!(b.pending(), 100);
        for i in 0..100u8 {
            assert_eq!(b.recv(Duration::ZERO).expect("recv"), Some(frame(2, i)));
        }
    }

    #[test]
    fn recv_times_out_with_none() {
        let bus = VirtualBus::new();
        let mut a = bus.endpoint();
        let start = Instant::now();
        assert_eq!(a.recv(Duration::from_millis(20)).expect("recv"), None);
        assert!(start.elapsed() >= Duration::from_millis(15));
    }

    #[test]
    fn dropped_endpoint_is_detached() {
        let bus = VirtualBus::new();
        let mut a = bus.endpoint();
        let b = bus.endpoint();
        drop(b);
        assert_eq!(bus.endpoint_count(), 1);
        a.send(&frame(1, 1)).expect("send to empty bus is fine");
    }

    #[test]
    fn close_disconnects_after_draining() {
        let bus = VirtualBus::new();
        let mut a = bus.endpoint();
        let mut b = bus.endpoint();
        a.send(&frame(1, 7)).expect("send");
        bus.close();
        assert!(bus.is_closed());
        assert!(matches!(
            a.send(&frame(1, 8)),
            Err(TransportError::Disconnected)
        ));
        assert_eq!(b.recv(Duration::ZERO).expect("queued"), Some(frame(1, 7)));
        let err = b.recv(Duration::from_secs(5)).expect_err("disconnected");
        assert!(err.is_fatal());
        let mut late = bus.endpoint();
        assert!(matches!(
            late.recv(Duration::ZERO),
            Err(TransportError::Disconnected)
        ));
    }

    #[test]
    fn close_wakes_blocked_receiver() {
        let bus = VirtualBus::new();
        let mut a = bus.endpoint();
        let closer = bus.clone();
        let t = std::thread::spawn(move || {
            std::thread::sleep(Duration::from_millis(20));
            closer.close();
        });
        let start = Instant::now();
        assert!(a.recv(Duration::from_secs(10)).is_err());
        assert!(start.elapsed() < Duration::from_secs(5));
        t.join().expect("join");
    }

    #[test]
    fn works_across_threads_as_trait_object() {
        let bus = VirtualBus::new();
        let mut host: Box<dyn CanTransport> = Box::new(bus.endpoint());
        let mut dev = bus.endpoint();
        let t = std::thread::spawn(move || {
            let f = dev
                .recv(Duration::from_secs(5))
                .expect("recv")
                .expect("frame");
            dev.send(&frame(f.id(), 0x99)).expect("send");
        });
        host.send(&frame(5, 0x30)).expect("send");
        let reply = host.recv(Duration::from_secs(5)).expect("recv");
        assert_eq!(reply, Some(frame(5, 0x99)));
        assert!(host.describe().contains("virtual"));
        t.join().expect("join");
    }
}
