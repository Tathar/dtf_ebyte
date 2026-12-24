//! **Ebyte ME31-AAAX2240** module: 2 digital inputs, 2 analog inputs, 4 digital outputs.
//!
//! The register map is shared across the whole ME31 series, so this module is
//! only a type alias over the generic `Me31` core parameterized
//! by the model's channel counts: no duplicated code.

/// Ebyte ME31-AAAX2240 device, generic over its transport.
pub type Me31Aaax2240<T, const MAX_RETRIES: u8 = 3> = crate::Me31<T, 2, 2, 4, 0, 0, MAX_RETRIES>;
