//! Free-space-only RF propagation: the null atmosphere.
//!
//! FROZEN conventions: Hz/rad in, dB out (dB discipline: the link chain
//! adds this term in dB). `attenuation_db` returns exactly 0.0 for every
//! valid finite input and rejects invalid inputs, reproducing the C1
//! free-space chain bit-identically. This is final behavior, not a placeholder.

use super::{RfPropagationModel, validate_evaluation_inputs};
use crate::runtime::errors::LeibnizResult;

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

    /// Exactly 0.0 dB for every valid input (bit-identical C1 reproduction).
    fn attenuation_db(&self, frequency_hz: f64, elevation_rad: f64) -> LeibnizResult<f64> {
        validate_evaluation_inputs(frequency_hz, elevation_rad)?;
        Ok(0.0)
    }
}

#[cfg(test)]
mod tests {
    use core::f64::consts::FRAC_PI_2;

    use super::*;

    #[test]
    fn free_space_is_exactly_zero_for_valid_inputs_and_rejects_invalid_inputs() {
        let model = FreeSpaceOnlyModel;
        let frequencies_hz = [1.0, 2.2e9, 8.4e9, 32.0e9];
        let elevations_rad = [-1.0, -0.1, 0.0, 0.05, 0.5, FRAC_PI_2];
        for &frequency_hz in &frequencies_hz {
            for &elevation_rad in &elevations_rad {
                assert_eq!(
                    model
                        .attenuation_db(frequency_hz, elevation_rad)
                        .expect("finite evaluation should succeed")
                        .to_bits(),
                    0.0f64.to_bits(),
                    "attenuation at f = {frequency_hz} Hz, el = {elevation_rad} rad \
                     must be exactly +0.0",
                );
            }
        }

        for frequency_hz in [0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert!(model.attenuation_db(frequency_hz, 0.5).is_err());
        }
        for elevation_rad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert!(model.attenuation_db(8.4e9, elevation_rad).is_err());
        }
    }
}
