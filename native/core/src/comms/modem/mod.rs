//! Modem-layer home (plan DOMAIN layer): everything between the RF chain
//! and the bit stream.
//!
//! C4 lands here: embedded MODCOD tables ([`modcod`]), BER/FER math
//! ([`ber`]), ACM switching policies ([`acm`]), the request-boundary
//! [`ModemConfig`] ([`config`]), and the Doppler *rate* plus receiver
//! tracking limits extending the C2 first-order shift ([`doppler`]).
//!
//! FROZEN Doppler sign convention: `f_rx = f_tx * (1 - range_rate/c)`
//! with positive `range_rate_km_s` = opening range.

pub mod acm;
pub mod ber;
pub mod config;
pub mod doppler;
pub mod modcod;

pub use acm::{AcmConfig, AcmPolicy, build_acm_policy};
pub use ber::{ber_for_modcod, frame_error_rate};
pub use config::ModemConfig;
pub use doppler::{
    TrackingLimits, doppler_rate_hz_s, doppler_shift_hz, range_acceleration_km_s2,
    rotation_vector_j2000,
};
pub use modcod::{CodingScheme, ModCod, ModCodRegistry, Modulation};
