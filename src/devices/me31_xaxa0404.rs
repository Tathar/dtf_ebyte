//! **Ebyte ME31-XAXA0404** module: 4 analog inputs, 4 analog outputs.
//!
//! The register map is shared across the whole ME31 series, so this module is
//! only a type alias over the generic `Me31` core parameterized
//! by the model's channel counts: no duplicated code.

/// Ebyte ME31-XAXA0404 device, generic over its transport.
pub type Me31Xaxa0404<T, const MAX_RETRIES: u8 = 3> = crate::Me31<T, 0, 4, 0, 4, 0, MAX_RETRIES>;
