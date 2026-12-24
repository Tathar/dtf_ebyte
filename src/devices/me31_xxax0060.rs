//! **Ebyte ME31-XXAX0060** module: 6 digital outputs.
//!
//! The register map is shared across the whole ME31 series, so this module is
//! only a type alias over the generic `Me31` core parameterized
//! by the model's channel counts: no duplicated code.

/// Ebyte ME31-XXAX0060 device, generic over its transport.
pub type Me31Xxax0060<T, const MAX_RETRIES: u8 = 3> = crate::Me31<T, 0, 0, 6, 0, 0, MAX_RETRIES>;
