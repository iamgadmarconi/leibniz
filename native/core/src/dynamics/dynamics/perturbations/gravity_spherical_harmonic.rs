use std::{f64::consts::SQRT_2, sync::Arc};

use super::{
    PerturbationProviders,
    config::{PerturbationKind, SphericalHarmonicsConfig},
    gravity::{GravityFieldModel, GravityModelPerturbation},
    registry::PerturbationDescriptor,
};
use crate::{
    environment::gravity::{SphericalHarmonicCoefficientService, SphericalHarmonicCoefficients},
    runtime::errors::{LeibnizError, LeibnizResult},
};

pub struct SphericalHarmonicFieldModel {
    mu: f64,
    body_radius_km: f64,
    coeffs: Arc<SphericalHarmonicCoefficients>,
}

impl SphericalHarmonicFieldModel {
    pub(crate) fn new(
        mu: f64,
        body_radius_km: f64,
        coeffs: Arc<SphericalHarmonicCoefficients>,
    ) -> Result<Self, String> {
        if !mu.is_finite() || mu <= 0.0 {
            return Err("spherical harmonic model requires finite positive body_mu".into());
        }
        if !body_radius_km.is_finite() || body_radius_km <= 0.0 {
            return Err("spherical harmonic model requires finite positive body_radius".into());
        }
        if coeffs.n_max < 2 {
            return Err("spherical harmonic degree must be >= 2".into());
        }
        if coeffs.m_max > coeffs.n_max {
            return Err("spherical harmonic order must be <= degree".into());
        }
        // The coefficient tables are indexed by `idx(n, m) = n * (m_max + 1) + m`,
        // so the largest accessed index is `n_max * (m_max + 1) + m_max`, which
        // requires exactly `(n_max + 1) * (m_max + 1)` entries. Validate the
        // lengths here so the hot-path indexing in
        // `acceleration_correction_fixed` cannot panic on a malformed set.
        let expected_len = (coeffs.n_max + 1) * (coeffs.m_max + 1);
        if coeffs.c.len() != expected_len {
            return Err(format!(
                "spherical harmonic C coefficients length ({}) != (n_max+1)*(m_max+1) ({expected_len})",
                coeffs.c.len()
            ));
        }
        if coeffs.s.len() != expected_len {
            return Err(format!(
                "spherical harmonic S coefficients length ({}) != (n_max+1)*(m_max+1) ({expected_len})",
                coeffs.s.len()
            ));
        }
        Ok(Self {
            mu,
            body_radius_km,
            coeffs,
        })
    }
}

pub(crate) const fn descriptor() -> PerturbationDescriptor {
    PerturbationDescriptor {
        kind: PerturbationKind::SphericalHarmonics,
        id: "spherical_harmonics",
    }
}

pub(crate) fn build_spherical_harmonics(
    config: SphericalHarmonicsConfig,
    providers: &PerturbationProviders,
) -> LeibnizResult<Box<dyn super::Perturbation>> {
    if config.coeff_path.trim().is_empty() {
        return Err(LeibnizError::ValueError(
            "spherical_harmonics perturbation requires non-empty 'coeff_path'".into(),
        ));
    }
    let coeffs = SphericalHarmonicCoefficientService::load(
        &config.coeff_path,
        config.degree,
        config.order.min(config.degree),
    )?;
    let field =
        SphericalHarmonicFieldModel::new(config.body_mu.raw(), config.body_radius.raw(), coeffs)
            .map_err(LeibnizError::provider_config)?;
    if providers.rotation.is_none() {
        return Err(LeibnizError::ValueError(
            "spherical_harmonics perturbation requires sampled body-fixed rotation matrices".into(),
        ));
    }
    Ok(Box::new(GravityModelPerturbation::new(
        Box::new(field),
        providers,
        "gravity.spherical_harmonics",
    )))
}

impl GravityFieldModel for SphericalHarmonicFieldModel {
    fn acceleration_correction_fixed(&self, r_fixed: &[f64; 3], a_fixed_out: &mut [f64; 3]) {
        let rx = r_fixed[0];
        let ry = r_fixed[1];
        let rz = r_fixed[2];
        let r2 = rx * rx + ry * ry + rz * rz;
        let r = r2.sqrt();
        if r <= 0.0 || !r.is_finite() {
            return;
        }

        let xy = (rx * rx + ry * ry).sqrt();
        let sin_phi = rz / r;
        let cos_phi = (xy / r).max(1.0e-14);
        let lon = ry.atan2(rx);
        let cos_lon = lon.cos();
        let sin_lon = lon.sin();

        let n_max = self.coeffs.n_max;
        let m_max = self.coeffs.m_max;
        let stride = m_max + 1;

        let mut p = vec![0.0_f64; (n_max + 1) * stride];
        let mut dpdx = vec![0.0_f64; (n_max + 1) * stride];
        p[0] = 1.0;
        dpdx[0] = 0.0;
        if n_max >= 1 {
            let idx10 = stride;
            p[idx10] = 3.0_f64.sqrt() * sin_phi;
            dpdx[idx10] = 3.0_f64.sqrt();
        }

        for n in 1..=n_max {
            let diag_idx = n * stride + n.min(m_max);
            if n <= m_max {
                let k = (((2 * n + 1) as f64) / (2 * n) as f64).sqrt();
                let prev_idx = (n - 1) * stride + (n - 1);
                p[diag_idx] = k * cos_phi * p[prev_idx];
                let dcos_dsin = -sin_phi / cos_phi;
                dpdx[diag_idx] = k * (dcos_dsin * p[prev_idx] + cos_phi * dpdx[prev_idx]);
            }

            if n == 1 {
                continue;
            }
            let m_lim = n.saturating_sub(1).min(m_max);
            for m in 0..=m_lim {
                let idx_nm = n * stride + m;
                if n == 1 && m == 0 {
                    continue;
                }
                let a = (((2 * n + 1) * (2 * n - 1)) as f64 / ((n - m) * (n + m)) as f64).sqrt();
                let idx_n1m = (n - 1) * stride + m;
                let mut val = a * sin_phi * p[idx_n1m];
                let mut dval = a * (p[idx_n1m] + sin_phi * dpdx[idx_n1m]);

                if n >= 2 && m <= n - 2 {
                    let b_num = ((2 * n + 1) * (n + m - 1) * (n - m - 1)) as f64;
                    let b_den = ((2 * n - 3) * (n - m) * (n + m)) as f64;
                    let b = (b_num / b_den).sqrt();
                    let idx_n2m = (n - 2) * stride + m;
                    val -= b * p[idx_n2m];
                    dval -= b * dpdx[idx_n2m];
                }
                p[idx_nm] = val;
                dpdx[idx_nm] = dval;
            }
        }

        let mut cos_m = vec![0.0_f64; m_max + 1];
        let mut sin_m = vec![0.0_f64; m_max + 1];
        cos_m[0] = 1.0;
        sin_m[0] = 0.0;
        for m in 1..=m_max {
            cos_m[m] = cos_m[m - 1] * cos_lon - sin_m[m - 1] * sin_lon;
            sin_m[m] = sin_m[m - 1] * cos_lon + cos_m[m - 1] * sin_lon;
        }

        let mut sum_r = 0.0_f64;
        let mut sum_phi = 0.0_f64;
        let mut sum_lambda = 0.0_f64;
        let mut ar_pow_n = (self.body_radius_km / r) * (self.body_radius_km / r);

        for n in 2..=n_max {
            let m_lim = n.min(m_max);
            for m in 0..=m_lim {
                let idx = self.coeffs.idx(n, m);
                let normalization = if m == 0 { 1.0 } else { SQRT_2 };
                let p_nm = normalization * p[idx];
                let d_p_dphi = normalization * dpdx[idx] * cos_phi;
                let c_nm = self.coeffs.c[idx];
                let s_nm = self.coeffs.s[idx];
                let t_nm = c_nm * cos_m[m] + s_nm * sin_m[m];
                sum_r += (n as f64 + 1.0) * ar_pow_n * p_nm * t_nm;
                sum_phi += ar_pow_n * d_p_dphi * t_nm;
                if m > 0 {
                    let d_t_dlambda = (m as f64) * (-c_nm * sin_m[m] + s_nm * cos_m[m]);
                    sum_lambda += ar_pow_n * p_nm * d_t_dlambda;
                }
            }
            ar_pow_n *= self.body_radius_km / r;
        }

        let mu_r2 = self.mu / r2;
        let a_r = -mu_r2 * sum_r;
        let a_phi = mu_r2 * sum_phi;
        let a_lambda = if cos_phi > 1.0e-12 {
            mu_r2 * sum_lambda / cos_phi
        } else {
            0.0
        };

        let cos_lambda = if xy > 0.0 { rx / xy } else { 1.0 };
        let sin_lambda = if xy > 0.0 { ry / xy } else { 0.0 };
        let e_r = [cos_phi * cos_lambda, cos_phi * sin_lambda, sin_phi];
        let e_phi = [-sin_phi * cos_lambda, -sin_phi * sin_lambda, cos_phi];
        let e_lambda = [-sin_lambda, cos_lambda, 0.0];

        a_fixed_out[0] += a_r * e_r[0] + a_phi * e_phi[0] + a_lambda * e_lambda[0];
        a_fixed_out[1] += a_r * e_r[1] + a_phi * e_phi[1] + a_lambda * e_lambda[1];
        a_fixed_out[2] += a_r * e_r[2] + a_phi * e_phi[2] + a_lambda * e_lambda[2];
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::{GravityFieldModel, SphericalHarmonicFieldModel};
    use crate::environment::gravity::SphericalHarmonicCoefficients;

    #[test]
    fn sectoral_terms_use_fully_normalized_associated_legendre_functions() {
        let mut c = vec![0.0; 9];
        let s = vec![0.0; 9];
        c[2 * 3 + 2] = 1.0;
        let coeffs = Arc::new(SphericalHarmonicCoefficients {
            n_max: 2,
            m_max: 2,
            c,
            s,
        });
        let model = SphericalHarmonicFieldModel::new(1.0, 1.0, coeffs)
            .expect("valid normalized sectoral model should build");

        let mut accel = [0.0; 3];
        model.acceleration_correction_fixed(&[1.0, 0.0, 0.0], &mut accel);

        let expected_x = -3.0 * (15.0_f64 / 4.0).sqrt();
        assert!((accel[0] - expected_x).abs() < 1.0e-14);
        assert!(accel[1].abs() < 1.0e-14);
        assert!(accel[2].abs() < 1.0e-14);
    }
}
