//! **Ebyte ME31-AXXX8000** module: 8 digital inputs.
//!
//! The register map is shared across the whole ME31 series, so this module is
//! only a type alias over the generic `Me31` core parameterized
//! by the model's channel counts: no duplicated code.

/// Ebyte ME31-AXXX8000 device, generic over its transport.
pub type Me31Axxx8000<T, const MAX_RETRIES: u8 = 3> = crate::Me31<T, 8, 0, 0, 0, 0, MAX_RETRIES>;
