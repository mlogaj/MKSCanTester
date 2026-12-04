//! Simulator of the MKS SERVO57D on a virtual CAN bus.
//!
//! * [`SimMotor`] – deterministic model of one driver: parameters, enable state,
//!   kinematics (speed mode with acceleration ramp, trapezoidal position moves, stop,
//!   emergency stop, homing, calibration) and the replies defined by the
//!   *MKS SERVO42D/57D CAN User Manual V1.0.9*. Drive it with
//!   [`SimMotor::handle_frame`] and [`SimMotor::tick`] – no threads, no sleeps.
//! * [`Simulator`] – runs one or more motors on a background thread attached to a
//!   [`VirtualBus`](can_transport::virtual_bus::VirtualBus).
//! * [`SimHandle`] / [`FaultConfig`] – inspect motors and inject faults at runtime
//!   (locked rotor / stall, muted or dropped responses, corrupted CRC, delay).
//!
//! The application talks to the simulator through a
//! [`VirtualEndpoint`](can_transport::virtual_bus::VirtualEndpoint), which implements
//! [`CanTransport`](can_transport::CanTransport) – the same code path as real hardware:
//!
//! ```
//! use std::time::Duration;
//! use can_transport::CanTransport;
//! use mks_protocol::{Command, Direction, MotionStatus, Response};
//!
//! let (sim, mut bus) = mks_sim::connect([1, 3]);
//! bus.send(&Command::Enable(true).encode(1)?)?;
//! bus.recv(Duration::from_secs(1))?.expect("enable ack");
//!
//! let mv = Command::MoveRelativePulses { dir: Direction::Ccw, speed: 600, acc: 0, pulses: 320 };
//! bus.send(&mv.encode(1)?)?;
//! let started = Response::decode(&bus.recv(Duration::from_secs(1))?.expect("reply"))?;
//! assert_eq!(started, Response::Motion { code: 0xFD, status: MotionStatus::Started });
//! let done = Response::decode(&bus.recv(Duration::from_secs(1))?.expect("reply"))?;
//! assert_eq!(done, Response::Motion { code: 0xFD, status: MotionStatus::Completed });
//!
//! // 320 pulses at 16 microsteps = 1/10 revolution = 1638.4 encoder counts.
//! assert_eq!(sim.handle().state(1).expect("motor 1").position, 1638);
//! # Ok::<(), Box<dyn std::error::Error>>(())
//! ```

#![warn(missing_docs)]

mod motor;
mod params;
mod runner;

pub use motor::{MotorState, SimMotor, acc_rpm_per_s};
pub use params::MotorParams;
pub use runner::{FaultConfig, SimHandle, Simulator, connect};
