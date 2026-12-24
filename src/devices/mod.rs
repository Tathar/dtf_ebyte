//! Supported Ebyte devices, one file per hardware reference.
//!
//! Each file is only a type alias over the generic `Me31` core:
//! all the Modbus logic lives in the shared crate-private core.

pub(crate) mod common;

pub mod me31_aaax2240;
pub mod me31_aaax4220;
pub mod me31_axax4040;
pub mod me31_axxx8000;
pub mod me31_xaax0440;
pub mod me31_xaxa0404;
pub mod me31_xaxx0600;
pub mod me31_xdxx0400;
pub mod me31_xexx0600;
pub mod me31_xxax0060;
