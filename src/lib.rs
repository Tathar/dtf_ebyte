//! # dtf-ebyte
//!
//! Async, generic driver for **Ebyte ME31** industrial I/O modules over
//! Modbus TCP / RTU / RTU-over-TCP, in `#![no_std]` with zero dynamic
//! allocation.
//!
//! - [`EbyteDevice`] centralizes the common operations (register and
//!   coil reads/writes, reset, factory restore, unit conversions) as default
//!   trait methods, so devices never duplicate Modbus logic;
//! - [`AsyncTransport`] provides the async transport abstraction and the frame
//!   exchange with fixed-size buffers;
//! - [`devices`] holds one type alias per hardware reference, all built on the
//!   generic `Me31` core (crate-internal, not nameable as public API).
//!
//! ## Supported models
//!
//! `ME31-AAAX2240`, `ME31-AXAX4040`, `ME31-XAAX0440`, `ME31-XAXA0404`,
//! `ME31-AAAX4220`, `ME31-AXXX8000`, `ME31-XXAX0060`, `ME31-XAXX0600`,
//! `ME31-XDXX0400`, `ME31-XEXX0600`.
//!
//! ## Example
//!
//! Embassy example: `embassy-net`, `embassy-time`, and
//! `embedded-io-async` must be declared in your firmware, not in `dtf-ebyte`.
//!
//! ```rust,ignore
//! use dtf_ebyte::{AsyncTransport, EbyteDevice, Me31Aaax2240};
//! use embassy_net::tcp::TcpSocket;
//! use embassy_time::{Duration, with_timeout};
//! use embedded_io_async::{Read as _, Write as _};
//!
//! /// TCP link or timeout error.
//! #[derive(Debug)]
//! enum LinkError {
//!     /// Embassy socket error.
//!     Tcp(embassy_net::tcp::Error),
//!     /// Deadline exceeded during a read or write.
//!     Timeout,
//! }
//!
//! /// Adapter between an Embassy socket and the driver.
//! struct TcpStream {
//!     socket: TcpSocket<'static>,
//! }
//!
//! // For efficient operation, apply a timeout to reads and writes
//! // (read_chunk and write_frame) in the AsyncTransport implementation.
//! impl AsyncTransport for TcpStream {
//!     type Error = LinkError;
//!
//!     /// Writes a frame with a one-second timeout.
//!     async fn write_frame<'a>(&'a mut self, frame: &'a [u8]) -> Result<(), Self::Error> {
//!         with_timeout(Duration::from_secs(1), self.socket.write_all(frame))
//!             .await
//!             .map_err(|_| LinkError::Timeout)?
//!             .map_err(LinkError::Tcp)
//!     }
//!
//!     /// Reads a chunk with a one-second timeout.
//!     async fn read_chunk<'a>(&'a mut self, buf: &'a mut [u8]) -> Result<usize, Self::Error> {
//!         with_timeout(Duration::from_secs(1), self.socket.read(buf))
//!             .await
//!             .map_err(|_| LinkError::Timeout)?
//!             .map_err(LinkError::Tcp)
//!     }
//! }
//!
//! /// Uses the transport with a socket provided by the firmware.
//! async fn control(socket: TcpSocket<'static>) -> Result<(), dtf_ebyte::EbyteError> {
//!     let mut dev = Me31Aaax2240::new(1, TcpStream { socket });
//!
//!     let mut di = [false; 2];
//!     dev.di_status(&mut di).await?;
//!     dev.set_do(0, true).await?;
//!     dev.reset().await?;
//!     Ok(())
//! }
//! ```
#![no_std]
// Public traits use `async fn`: in `no_std` embedded code the futures do not
// need to be `Send`, so the lint is irrelevant here.
#![allow(async_fn_in_trait)]

#[macro_use]
mod log;

mod error;
mod traits;
mod transport;

pub mod devices;

pub use devices::common::{
    AiSamplingRange, AiTriggerMode, DhcpMode, DiCountingMethod, DiResetMethod, DoFollowSource,
    DoWorkingMode, NET_TARGET_BYTES, NET_TARGET_REGISTERS, NetWorkMode, SerialBaudRate,
    SerialParity,
};
// `Me31` must stay publicly reachable because the public device aliases
// expand to it, but it is not part of the documented API: users only touch
// the per-model aliases.
#[doc(hidden)]
pub use devices::common::Me31;
pub use devices::me31_aaax2240::Me31Aaax2240;
pub use devices::me31_aaax4220::Me31Aaax4220;
pub use devices::me31_axax4040::Me31Axax4040;
pub use devices::me31_axxx8000::Me31Axxx8000;
pub use devices::me31_xaax0440::Me31Xaax0440;
pub use devices::me31_xaxa0404::Me31Xaxa0404;
pub use devices::me31_xaxx0600::Me31Xaxx0600;
pub use devices::me31_xdxx0400::Me31Xdxx0400;
pub use devices::me31_xexx0600::Me31Xexx0600;
pub use devices::me31_xxax0060::Me31Xxax0060;
pub use error::EbyteError;
pub use traits::{
    EbyteDevice, Unit, combine_u32, convert_temperature_celsius, convert_to_unit,
};
pub use transport::{AsyncTransport, TransportError};
