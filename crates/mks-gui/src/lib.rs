//! MKS CAN Tester GUI.
//!
//! * [`app`] – application state and top-level layout
//! * [`config`] – driver parameters, read/write engine and profiles (#13)
//! * [`worker`] – communication thread that owns the CAN transport
//! * [`connection`] – interface selection and the transport factory
//! * [`settings`] – persisted UI settings
//! * [`scan`] – bus scan and motor discovery (#7)
//! * [`telemetry`] – live motor telemetry and the status poller (#8)
//! * [`fleet`] – multi-motor support: watched motors, polling budget, global stop (#17)
//! * [`motion`] – motion commands, result tracking and jog (#9, shared with #10)
//! * [`sequence`] – demo sequences: YAML format, validation and player (#16)
//! * [`ui`] – the areas of the main window

pub mod app;
pub mod config;
pub mod connection;
pub mod fleet;
pub mod motion;
pub mod scan;
pub mod sequence;
pub mod settings;
pub mod telemetry;
pub mod ui;
pub mod worker;

pub use app::App;
