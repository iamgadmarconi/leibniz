//! First-order Doppler shift: the C2 placeholder documented in the plan.
//!
//! C4 extends this home (`comms/modem/`) with Doppler RATE, receiver
//! tracking limits, and MODCOD; [`doppler_shift_hz`] itself stays the
//! single home for the shift formula.
//!
//! FROZEN Doppler sign convention: `f_rx = f_tx * (1 - range_rate/c)`
//! with positive `range_rate_km_s` = opening range, so the shift
//! `f_rx - f_tx` is negative while the range opens. `km_to_m` and
//! `SPEED_OF_LIGHT_M_S` come from `comms/link/units.rs` (single home).

use crate::comms::link::units::{SPEED_OF_LIGHT_M_S, km_to_m};

/// First-order Doppler shift `f_rx - f_tx`, Hz:
/// `-(frequency_hz * km_to_m(range_rate_km_s) / c)`.
///
/// FROZEN sign: `f_rx = f_tx * (1 - range_rate/c)` with positive
/// `range_rate_km_s` = opening, so an opening range gives a negative
/// shift.
///
/// Fail-soft neutral (environment convention, like eclipse returning
/// 1.0): returns exactly `0.0` when `frequency_hz` is non-finite or not
/// strictly positive, or when `range_rate_km_s` is non-finite.
pub fn doppler_shift_hz(frequency_hz: f64, range_rate_km_s: f64) -> f64 {
    if !frequency_hz.is_finite() || frequency_hz <= 0.0 || !range_rate_km_s.is_finite() {
        return 0.0;
    }
    if range_rate_km_s == 0.0 {
        // Exactly +0.0 (negating the zero product would yield IEEE -0.0).
        return 0.0;
    }
    -(frequency_hz * km_to_m(range_rate_km_s) / SPEED_OF_LIGHT_M_S)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn doppler_sign_convention_frozen() {
        // Positive range rate (opening) gives a strictly negative shift.
        assert!(doppler_shift_hz(8.425e9, 7.5) < 0.0);
        // Negative range rate (closing) gives a strictly positive shift.
        assert!(doppler_shift_hz(8.425e9, -7.5) > 0.0);
        // Zero range rate gives exactly 0.0 (bit-exact, not -0.0).
        assert_eq!(
            doppler_shift_hz(8.425e9, 0.0).to_bits(),
            0.0_f64.to_bits()
        );
    }

    #[test]
    fn doppler_closed_form() {
        // Raw-f64 recompute of the closed form (about -2.1076e5 Hz).
        let expected = -(8.425e9 * 7500.0 / 299_792_458.0);
        let got = doppler_shift_hz(8.425e9, 7.5);
        let rel = ((got - expected) / expected).abs();
        assert!(
            rel <= 1e-12,
            "got {got}, expected {expected}, relative error {rel}"
        );
    }

    #[test]
    fn doppler_fail_soft() {
        // Degenerate frequency: NaN / infinite / zero / negative.
        for bad_frequency_hz in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, 0.0, -8.425e9] {
            assert_eq!(
                doppler_shift_hz(bad_frequency_hz, 7.5).to_bits(),
                0.0_f64.to_bits(),
                "frequency {bad_frequency_hz}"
            );
        }
        // Degenerate range rate: NaN / infinite.
        for bad_range_rate_km_s in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert_eq!(
                doppler_shift_hz(8.425e9, bad_range_rate_km_s).to_bits(),
                0.0_f64.to_bits(),
                "range rate {bad_range_rate_km_s}"
            );
        }
    }
}
