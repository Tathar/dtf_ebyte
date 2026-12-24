//! **Ebyte ME31-XEXX0600** module: 6 temperature probes.
//!
//! The register map is shared across the whole ME31 series, so this module is
//! only a type alias over the generic `Me31` core parameterized
//! by the model's channel counts: no duplicated code.

/// Ebyte ME31-XEXX0600 device, generic over its transport.
pub type Me31Xexx0600<T, const MAX_RETRIES: u8 = 3> = crate::Me31<T, 0, 0, 0, 0, 6, MAX_RETRIES>;
