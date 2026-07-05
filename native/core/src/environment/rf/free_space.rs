//! Free-space-only RF propagation: the null atmosphere.
//!
//! FROZEN conventions: Hz/rad in, dB out (dB discipline: the link chain
//! adds this term in dB). `attenuation_db` returns exactly 0.0 for every
//! input, reproducing the C1 free-space chain bit-identically — this is
//! the final behavior, not a placeholder.

use super::RfPropagationModel;

/// The null atmosphere: the C1 free-space placeholder expressed as a
/// model. Zero attenuation everywhere, which guarantees the
/// `FreeSpaceOnly` regression against the C1 link chain stays
/// bit-identical.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FreeSpaceOnlyModel;

impl RfPropagationModel for FreeSpaceOnlyModel {
    fn model_id(&self) -> &'static str {
        "free_space_only"
    }

    /// Exactly 0.0 dB for EVERY input — including NaN, infinities, and
    /// negative values (bit-identical C1 reproduction).
    fn attenuation_db(&self, frequency_hz: f64, elevation_rad: f64) -> f64 {
        let _ = (frequency_hz, elevation_rad);
        0.0
    }
}

#[cfg(test)]
mod tests {
    use core::f64::consts::FRAC_PI_2;

    use super::*;

    #[test]
    fn free_space_always_exactly_zero() {
        let model = FreeSpaceOnlyModel;
        let frequencies_hz = [
            f64::NAN,
            f64::INFINITY,
            f64::NEG_INFINITY,
            -8.4e9,
            -1.0,
            0.0,
            1.0,
            2.2e9,
            8.4e9,
            32.0e9,
        ];
        let elevations_rad = [
            f64::NAN,
            f64::INFINITY,
            f64::NEG_INFINITY,
            -1.0,
            -0.1,
            0.0,
            0.05,
            0.5,
            FRAC_PI_2,
        ];
        for &frequency_hz in &frequencies_hz {
            for &elevation_rad in &elevations_rad {
                assert_eq!(
                    model.attenuation_db(frequency_hz, elevation_rad).to_bits(),
                    0.0f64.to_bits(),
                    "attenuation at f = {frequency_hz} Hz, el = {elevation_rad} rad \
                     must be exactly +0.0",
                );
            }
        }
    }
}
