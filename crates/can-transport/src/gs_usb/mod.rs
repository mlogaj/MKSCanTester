//! gs_usb transport for CANable adapters with candleLight firmware.
//!
//! * [`codec`] – pure encoding/decoding of the gs_usb protocol and the bit timing calculation
//! * [`GsUsbTransport`] – [`CanTransport`](crate::CanTransport) over USB (`nusb`)
//! * [`list_devices`] – enumeration of gs_usb adapters by VID/PID (does not open them)
//!
//! The protocol follows the Linux driver (`drivers/net/can/usb/gs_usb.c`) and candleLight_fw
//! (`include/gs_usb.h`): vendor control requests to the interface for setup, `gs_host_frame`
//! structures on the bulk IN/OUT endpoints for frames.
//!
//! On Windows the adapter must use the WinUSB driver. candleLight firmware announces it with
//! Microsoft OS 1.0 descriptors (compatible ID `WINUSB`), so Windows normally binds WinUSB
//! automatically; otherwise install it with Zadig (see the README).
//!
//! ```no_run
//! use std::time::Duration;
//! use can_transport::{Bitrate, CanTransport, Frame};
//! use can_transport::gs_usb::{GsUsbTransport, list_devices};
//!
//! # fn main() -> Result<(), Box<dyn std::error::Error>> {
//! for d in list_devices()? {
//!     println!("{} → select with \"{}\"", d.label(), d.id());
//! }
//! let mut bus = GsUsbTransport::open("", Bitrate::K500)?; // first adapter
//! bus.send(&Frame::with_crc(1, &[0x30])?)?;
//! if let Some(reply) = bus.recv(Duration::from_millis(100))? {
//!     println!("{reply}");
//! }
//! # Ok(())
//! # }
//! ```

pub mod codec;
mod device;
mod transport;

pub use device::{
    CANDLELIGHT_PID, CANDLELIGHT_VID, GsUsbBulkIn, GsUsbBulkOut, GsUsbControl, GsUsbDeviceInfo,
    GsUsbParts, KNOWN_DEVICES, KnownDevice, UsbError, is_gs_usb, known_device, list_devices,
    select_device,
};
pub use transport::{GsUsbOptions, GsUsbSetup, GsUsbStats, GsUsbTransport};
