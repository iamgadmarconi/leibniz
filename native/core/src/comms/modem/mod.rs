//! Modem-layer home (plan DOMAIN layer): everything between the RF chain
//! and the bit stream.
//!
//! C4 grows MODCOD tables, ACM switching, Doppler *rate* and receiver
//! tracking limits here; C2 hosts only the first-order Doppler shift
//! placeholder.
//!
//! FROZEN Doppler sign convention: `f_rx = f_tx * (1 - range_rate/c)`
//! with positive `range_rate_km_s` = opening range.

pub mod doppler;

pub use doppler::doppler_shift_hz;
