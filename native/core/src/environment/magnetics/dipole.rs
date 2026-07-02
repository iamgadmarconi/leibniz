//! IGRF-14 degree-1 tilted-dipole magnetic-field model.
//!
//! Units: tesla. `b_field_ecef_t` evaluates on Earth-fixed (ECEF) axes;
//! `b_field_i_t` (trait) evaluates on J2000 inertial axes with `t_s` seconds
//! since the model epoch. Positions are km.
//!
//! The degree-1 Schmidt semi-normalized expansion is evaluated in the exact
//! cartesian dipole form `B = (a/r)^3 * (3 (m_hat . r_hat) r_hat - m_hat)`
//! scaled by the coefficient magnitudes, with the ECEF dipole coefficient
//! vector `m_nt = [g11, h11, g10]` (nT).
//!
//! # Frame note — GMST-only Earth rotation
//!
//! The inertial evaluation rotates J2000 into ECEF with a plain z-axis
//! rotation `R3(theta)`, `theta = gmst0_rad + OMEGA_EARTH_RAD_S * t_s`. This
//! deliberately ignores precession, nutation and polar motion: those effects
//! are far below the accuracy of a degree-1 field model (full IGRF with a
//! proper frame chain arrives in M12). `t_s` is propagation time in seconds
//! and `gmst0_rad` anchors the Earth orientation at `t = 0`.
//!
//! # Epoch note — coefficients frozen at construction
//!
//! `new()` linearly propagates the epoch-2025 coefficients to
//! `epoch_decimal_year` with the secular-variation rates and freezes them;
//! the coefficients do NOT evolve with `t_s` during a run (secular variation
//! over a propagation span of days is negligible at degree 1).

use super::{MagneticFieldConfig, MagneticFieldModel};
use crate::{
    math::numerics::math::{dot3, is_finite_vec3, norm3, scale3, sub3},
    runtime::errors::LeibnizResult,
};

// IGRF-14 degree-1 Gauss coefficients at epoch 2025.0 (nT) and their
// secular-variation rates (nT per Julian year). Source: IGRF-14 coefficient
// table, NOAA NCEI / IAGA V-MOD working group.
const G10_2025_NT: f64 = -29350.0;
const G11_2025_NT: f64 = -1410.3;
const H11_2025_NT: f64 = 4545.5;
const G10_DOT_NT_YR: f64 = 12.6;
const G11_DOT_NT_YR: f64 = 10.0;
const H11_DOT_NT_YR: f64 = -21.5;
/// IGRF reference (magnetic) Earth radius, km.
const A_KM: f64 = 6371.2;
/// Earth rotation rate, rad/s (GMST rate).
const OMEGA_EARTH_RAD_S: f64 = 7.2921150e-5;
/// UNITS NOTE — named unit-conversion point: coefficients are nT, fields are
/// returned in tesla.
const NT_TO_TESLA: f64 = 1.0e-9;
/// Fail-soft radius floor (km): positions closer to the geocenter than this
/// return a zero field instead of blowing up the 1/r^3 kernel.
const MIN_RADIUS_KM: f64 = 1.0;

/// IGRF-14 degree-1 tilted dipole (hardcoded g10/g11/h11 + secular rates —
/// no file I/O).
pub struct DipoleFieldModel {
    gmst0_rad: f64,
    /// ECEF dipole coefficient vector `[g11(e), h11(e), g10(e)]` in nT,
    /// frozen at the construction epoch.
    m_nt: [f64; 3],
}

impl DipoleFieldModel {
    pub fn new(epoch_decimal_year: f64, gmst0_rad: f64) -> LeibnizResult<Self> {
        // Same checks as MagneticFieldConfig::validate (single source).
        MagneticFieldConfig::Dipole {
            epoch_decimal_year,
            gmst0_rad,
        }
        .validate()?;
        // Linear secular-variation propagation from epoch 2025.0; frozen for
        // the lifetime of the model (see module docs).
        let dt_yr = epoch_decimal_year - 2025.0;
        let g10_nt = G10_2025_NT + G10_DOT_NT_YR * dt_yr;
        let g11_nt = G11_2025_NT + G11_DOT_NT_YR * dt_yr;
        let h11_nt = H11_2025_NT + H11_DOT_NT_YR * dt_yr;
        Ok(Self {
            gmst0_rad,
            m_nt: [g11_nt, h11_nt, g10_nt],
        })
    }

    /// Dipole field in tesla on Earth-fixed (ECEF) axes at ECEF position
    /// `r_ecef_km` (km); `_t_s` is seconds since the model epoch (unused: the
    /// coefficients are frozen at the construction epoch).
    ///
    /// Fail-soft: non-finite positions or `|r| < 1 km` return `[0.0; 3]`.
    pub fn b_field_ecef_t(&self, _t_s: f64, r_ecef_km: [f64; 3]) -> [f64; 3] {
        if !is_finite_vec3(r_ecef_km) {
            return [0.0; 3];
        }
        let r = norm3(r_ecef_km);
        if r < MIN_RADIUS_KM {
            return [0.0; 3];
        }
        let r_hat = scale3(r_ecef_km, 1.0 / r);
        let c = (A_KM / r).powi(3);
        // Exact cartesian form of the degree-1 Schmidt semi-normalized
        // expansion: B_nt = C * (3 (m . r_hat) r_hat - m).
        let b_nt = scale3(
            sub3(scale3(r_hat, 3.0 * dot3(self.m_nt, r_hat)), self.m_nt),
            c,
        );
        scale3(b_nt, NT_TO_TESLA)
    }
}

impl MagneticFieldModel for DipoleFieldModel {
    fn model_id(&self) -> &'static str {
        "dipole_igrf14_deg1"
    }

    fn b_field_i_t(&self, t_s: f64, r_i_km: [f64; 3]) -> [f64; 3] {
        // Fail-soft: a non-finite time makes theta (and hence the sin/cos
        // back-rotation below) NaN even though the ECEF kernel fail-softs to
        // a zero field, so guard it here and return exact zeros.
        if !t_s.is_finite() {
            return [0.0; 3];
        }
        // GMST-only J2000 -> ECEF frame rotation R3(theta); see module docs.
        let theta = self.gmst0_rad + OMEGA_EARTH_RAD_S * t_s;
        let (sin_t, cos_t) = theta.sin_cos();
        let [x_i, y_i, z_i] = r_i_km;
        let r_ecef_km = [x_i * cos_t + y_i * sin_t, -x_i * sin_t + y_i * cos_t, z_i];
        let [bx_e, by_e, bz_e] = self.b_field_ecef_t(t_s, r_ecef_km);
        // Rotate the field back with R3(theta)^T (ECEF -> J2000).
        [
            bx_e * cos_t - by_e * sin_t,
            bx_e * sin_t + by_e * cos_t,
            bz_e,
        ]
    }
}

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use super::*;
    use crate::{
        math::numerics::math::{cross3, normalize3},
        runtime::errors::LeibnizError,
    };

    fn assert_rel_close(actual: f64, expected: f64, rel_tol: f64, label: &str) {
        let err = (actual - expected).abs();
        assert!(
            err <= rel_tol * expected.abs(),
            "{label}: actual {actual:e}, expected {expected:e}, |err| = {err:e} \
             > rel {rel_tol:e}",
        );
    }

    #[test]
    fn dipole_equator_point_matches_spherical_harmonic_closed_form() {
        let model = DipoleFieldModel::new(2025.0, 0.0).unwrap();
        let b = model.b_field_ecef_t(0.0, [7000.0, 0.0, 0.0]);

        // Independent oracle: degree-1 Schmidt semi-normalized spherical
        // closed form at ECEF [r, 0, 0] (geocentric colatitude 90 deg,
        // longitude 0): B_x = 2C g11, B_y = -C h11, B_z = -C g10, C = (a/r)^3,
        // with the IGRF-14 epoch-2025 literals coded directly here.
        let c = (6371.2_f64 / 7000.0).powi(3);
        let expected_t = [
            2.0 * c * (-1410.3) * 1.0e-9,
            -c * 4545.5 * 1.0e-9,
            -c * (-29350.0) * 1.0e-9,
        ];
        for (i, (&actual, &expected)) in b.iter().zip(expected_t.iter()).enumerate() {
            assert_rel_close(actual, expected, 1.0e-12, &format!("B[{i}]"));
        }
    }

    #[test]
    fn dipole_axis_and_equator_magnitudes_and_ratio() {
        let model = DipoleFieldModel::new(2025.0, 0.0).unwrap();
        let m_nt = [G11_2025_NT, H11_2025_NT, G10_2025_NT];
        let m_mag = norm3(m_nt);
        let m_hat = normalize3(m_nt).unwrap();

        // Along the dipole axis at r = 2a: B parallel to m_hat, |B| =
        // 2 |m| (a/r)^3 = 2 |m| / 8 (nT scale).
        let b_pole = model.b_field_ecef_t(0.0, scale3(m_hat, 2.0 * A_KM));
        let pole_mag_expected = 2.0 * m_mag * (1.0 / 8.0) * 1.0e-9;
        assert_rel_close(norm3(b_pole), pole_mag_expected, 1.0e-12, "|B| pole");
        for (i, (&actual, &expected)) in b_pole
            .iter()
            .zip(scale3(m_hat, pole_mag_expected).iter())
            .enumerate()
        {
            let err = (actual - expected).abs();
            assert!(
                err <= 1.0e-12 * pole_mag_expected,
                "pole B[{i}] not parallel to m_hat: |err| = {err:e}",
            );
        }

        // Perpendicular to the dipole axis at r = 2a: B antiparallel to
        // m_hat with half the pole magnitude.
        let p_hat = normalize3(cross3(m_hat, [1.0, 0.0, 0.0])).unwrap();
        let b_eq = model.b_field_ecef_t(0.0, scale3(p_hat, 2.0 * A_KM));
        let eq_mag_expected = pole_mag_expected / 2.0;
        assert_rel_close(norm3(b_eq), eq_mag_expected, 1.0e-12, "|B| equator");
        for (i, (&actual, &expected)) in b_eq
            .iter()
            .zip(scale3(m_hat, -eq_mag_expected).iter())
            .enumerate()
        {
            let err = (actual - expected).abs();
            assert!(
                err <= 1.0e-12 * eq_mag_expected,
                "equator B[{i}] not antiparallel to m_hat: |err| = {err:e}",
            );
        }

        // Pole/equator magnitude ratio is exactly 2.
        assert_rel_close(norm3(b_pole) / norm3(b_eq), 2.0, 1.0e-12, "pole/eq ratio");

        // Doubling r scales |B| by exactly 1/8.
        let b_pole_2r = model.b_field_ecef_t(0.0, scale3(m_hat, 4.0 * A_KM));
        assert_rel_close(
            norm3(b_pole_2r),
            norm3(b_pole) / 8.0,
            1.0e-12,
            "|B(2r)| = |B(r)|/8",
        );
    }

    #[test]
    fn dipole_secular_rates_shift_coefficients_linearly() {
        // Model at epoch 2030.0 = 2025.0 + 5 years; recover the coefficients
        // through the equator closed form: at ECEF [r, 0, 0],
        // g11 = B_x / (2C), h11 = -B_y / C, g10 = -B_z / C (nT).
        let model = DipoleFieldModel::new(2030.0, 0.0).unwrap();
        let r_km = 7000.0;
        let b = model.b_field_ecef_t(0.0, [r_km, 0.0, 0.0]);
        let c = (6371.2_f64 / r_km).powi(3);
        let g11_nt = b[0] / (2.0 * c) / 1.0e-9;
        let h11_nt = -b[1] / c / 1.0e-9;
        let g10_nt = -b[2] / c / 1.0e-9;

        assert_rel_close(g10_nt, -29350.0 + 5.0 * 12.6, 1.0e-12, "g10(2030)");
        assert_rel_close(g11_nt, -1410.3 + 5.0 * 10.0, 1.0e-12, "g11(2030)");
        assert_rel_close(h11_nt, 4545.5 + 5.0 * (-21.5), 1.0e-12, "h11(2030)");
    }

    #[test]
    fn dipole_surface_magnitude_is_geophysical() {
        let model = DipoleFieldModel::new(2025.0, 0.0).unwrap();
        let inv_sqrt3 = 1.0 / 3.0_f64.sqrt();
        let directions = [
            [1.0, 0.0, 0.0],
            [-1.0, 0.0, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, -1.0, 0.0],
            [0.0, 0.0, 1.0],
            [0.0, 0.0, -1.0],
            [inv_sqrt3, inv_sqrt3, inv_sqrt3],
            [-inv_sqrt3, inv_sqrt3, -inv_sqrt3],
        ];
        for (i, dir) in directions.into_iter().enumerate() {
            let b_mag = norm3(model.b_field_ecef_t(0.0, scale3(dir, A_KM)));
            assert!(
                (2.2e-5..=7.0e-5).contains(&b_mag),
                "direction {i}: surface |B| = {b_mag:e} T outside \
                 [2.2e-5, 7.0e-5]",
            );
        }
    }

    #[test]
    fn dipole_inertial_field_matches_hand_rotated_ecef() {
        let gmst0_rad = PI / 2.0;
        let model = DipoleFieldModel::new(2025.0, gmst0_rad).unwrap();
        // t_s such that omega * t_s = pi/6, so theta = pi/2 + pi/6 = 2pi/3.
        let t_s = (PI / 6.0) / OMEGA_EARTH_RAD_S;
        let theta = gmst0_rad + OMEGA_EARTH_RAD_S * t_s;
        let (sin_t, cos_t) = theta.sin_cos();

        let r_i_km = [7000.0, -1500.0, 2500.0];
        // Hand-rotate the position into ECEF with R3(theta).
        let r_ecef_km = [
            r_i_km[0] * cos_t + r_i_km[1] * sin_t,
            -r_i_km[0] * sin_t + r_i_km[1] * cos_t,
            r_i_km[2],
        ];
        let b_ecef = model.b_field_ecef_t(t_s, r_ecef_km);
        // Hand-rotate the field back with R3(theta)^T.
        let b_i_expected = [
            b_ecef[0] * cos_t - b_ecef[1] * sin_t,
            b_ecef[0] * sin_t + b_ecef[1] * cos_t,
            b_ecef[2],
        ];

        let b_i = model.b_field_i_t(t_s, r_i_km);
        for (i, (&actual, &expected)) in b_i.iter().zip(b_i_expected.iter()).enumerate() {
            assert_rel_close(actual, expected, 1.0e-14, &format!("B_i[{i}]"));
        }
        // |B| is invariant under the frame rotation.
        assert_rel_close(norm3(b_i), norm3(b_ecef), 1.0e-14, "|B| rotation-invariant");
    }

    #[test]
    fn dipole_is_fail_soft_and_validates() {
        let model = DipoleFieldModel::new(2025.0, 0.3).unwrap();
        // Non-finite positions return exact zeros (ECEF and inertial paths).
        for bad in [
            [f64::NAN, 0.0, 7000.0],
            [f64::INFINITY, 0.0, 0.0],
            [0.0, f64::NEG_INFINITY, 0.0],
        ] {
            assert_eq!(model.b_field_ecef_t(0.0, bad), [0.0; 3]);
            assert_eq!(model.b_field_i_t(0.0, bad), [0.0; 3]);
        }
        // Radii below 1 km return exact zeros.
        assert_eq!(model.b_field_ecef_t(0.0, [0.0; 3]), [0.0; 3]);
        assert_eq!(model.b_field_ecef_t(0.0, [0.5, 0.0, 0.0]), [0.0; 3]);
        assert_eq!(model.b_field_i_t(0.0, [0.0, 0.3, 0.4]), [0.0; 3]);

        // Non-finite times return exact zeros on the inertial path (the
        // GMST back-rotation must not turn the zero ECEF field into NaN).
        for bad_t in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert_eq!(
                model.b_field_i_t(bad_t, [7000.0, 0.0, 0.0]),
                [0.0; 3],
                "b_field_i_t must fail soft to zeros for t_s = {bad_t}",
            );
            assert_eq!(
                model.b_field_ecef_t(bad_t, [7000.0, 0.0, 0.0]),
                model.b_field_ecef_t(0.0, [7000.0, 0.0, 0.0]),
                "the ECEF kernel ignores t_s (coefficients frozen at epoch)",
            );
        }

        // Construction rejects out-of-window and non-finite inputs.
        for (epoch, gmst0) in [
            (2019.0, 0.0),
            (2036.0, 0.0),
            (f64::NAN, 0.0),
            (2025.0, f64::NAN),
        ] {
            assert!(
                matches!(
                    DipoleFieldModel::new(epoch, gmst0),
                    Err(LeibnizError::Validation(_)),
                ),
                "epoch {epoch}, gmst0 {gmst0} must be rejected",
            );
        }
    }
}
