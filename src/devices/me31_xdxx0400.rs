//! **Ebyte ME31-XDXX0400** module: 4 temperature probes.
//!
//! The register map is shared across the whole ME31 series, so this module is
//! only a type alias over the generic `Me31` core parameterized
//! by the model's channel counts: no duplicated code.

/// Ebyte ME31-XDXX0400 device, generic over its transport.
pub type Me31Xdxx0400<T, const MAX_RETRIES: u8 = 3> = crate::Me31<T, 0, 0, 0, 0, 4, MAX_RETRIES>;
