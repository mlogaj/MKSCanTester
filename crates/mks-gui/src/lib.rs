//! MKS CAN Tester GUI.
//!
//! * [`app`] – application state and top-level layout
//! * [`worker`] – communication thread that owns the CAN transport
//! * [`connection`] – interface selection and the transport factory
//! * [`settings`] – persisted UI settings
//! * [`ui`] – the areas of the main window

pub mod app;
pub mod connection;
pub mod settings;
pub mod ui;
pub mod worker;

pub use app::App;
