//! **Ebyte ME31-AAAX4220** module: 4 digital inputs, 2 analog inputs, 2 digital outputs.
//!
//! The register map is shared across the whole ME31 series, so this module is
//! only a type alias over the generic `Me31` core parameterized
//! by the model's channel counts: no duplicated code.

/// Ebyte ME31-AAAX4220 device, generic over its transport.
pub type Me31Aaax4220<T, const MAX_RETRIES: u8 = 3> = crate::Me31<T, 4, 2, 2, 0, 0, MAX_RETRIES>;
