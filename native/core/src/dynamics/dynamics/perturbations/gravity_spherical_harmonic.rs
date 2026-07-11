use std::{f64::consts::SQRT_2, sync::Arc};

use super::{
    PerturbationProviders,
    config::{PerturbationKind, SphericalHarmonicsConfig},
    gravity::{GravityFieldModel, GravityModelPerturbation},
    registry::PerturbationDescriptor,
};
use crate::{
    environment::gravity::{SphericalHarmonicCoefficientService, SphericalHarmonicCoefficients},
    math::numerics::math::is_finite_vec3,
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
    let coeffs = SphericalHarmonicCoefficientService::load(&config.coeff_path, config.truncation)?;
    let field =
        SphericalHarmonicFieldModel::new(config.body_mu.raw(), config.body_radius.raw(), coeffs)
            .map_err(LeibnizError::config)?;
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
    fn acceleration_correction_fixed(
        &self,
        r_fixed: &[f64; 3],
        a_fixed_out: &mut [f64; 3],
    ) -> LeibnizResult<()> {
        if !is_finite_vec3(*r_fixed) {
            return Err(LeibnizError::runtime(
                "spherical harmonic gravity received a non-finite body-fixed position",
            ));
        }
        let rx = r_fixed[0];
        let ry = r_fixed[1];
        let rz = r_fixed[2];
        let r2 = rx * rx + ry * ry + rz * rz;
        let r = r2.sqrt();
        if r <= 0.0 || !r.is_finite() {
            return Err(LeibnizError::runtime(format!(
                "spherical harmonic gravity geometry is singular at radius {r} km"
            )));
        }

        let xy = (rx * rx + ry * ry).sqrt();
        let sin_phi = rz / r;
        let cos_phi = (xy / r).max(1.0e-14);
        let lon = ry.atan2(rx);
        let cos_lon = lon.cos();
        let sin_lon = lon.sin();

        let truncation = self.coeffs.truncation();
        let n_max = truncation.degree();
        let m_max = truncation.order();
        let stride = truncation.stride();

        let mut p = vec![0.0_f64; truncation.rectangular_len()];
        let mut dpdx = vec![0.0_f64; truncation.rectangular_len()];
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

        let mut cos_m = vec![0.0_f64; stride];
        let mut sin_m = vec![0.0_f64; stride];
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
                let idx = n * stride + m;
                let normalization = if m == 0 { 1.0 } else { SQRT_2 };
                let p_nm = normalization * p[idx];
                let d_p_dphi = normalization * dpdx[idx] * cos_phi;
                let [c_nm, s_nm] = self.coeffs.coefficient(n, m);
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

        let correction = [
            a_r * e_r[0] + a_phi * e_phi[0] + a_lambda * e_lambda[0],
            a_r * e_r[1] + a_phi * e_phi[1] + a_lambda * e_lambda[1],
            a_r * e_r[2] + a_phi * e_phi[2] + a_lambda * e_lambda[2],
        ];
        if !is_finite_vec3(correction) {
            return Err(LeibnizError::runtime(
                "spherical harmonic gravity produced non-finite acceleration",
            ));
        }
        let candidate = [
            a_fixed_out[0] + correction[0],
            a_fixed_out[1] + correction[1],
            a_fixed_out[2] + correction[2],
        ];
        if !is_finite_vec3(candidate) {
            return Err(LeibnizError::runtime(
                "spherical harmonic gravity acceleration accumulation became non-finite",
            ));
        }
        *a_fixed_out = candidate;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use std::{
        fs,
        sync::{
            Arc,
            atomic::{AtomicUsize, Ordering},
        },
    };

    use super::{GravityFieldModel, SphericalHarmonicFieldModel, build_spherical_harmonics};
    use crate::{
        dynamics::dynamics::perturbations::{
            PerturbationProviders, config::SphericalHarmonicsConfig,
        },
        environment::gravity::{SphericalHarmonicCoefficients, SphericalHarmonicTruncation},
        mission::scenario::BodyRegistryKey,
        runtime::units::{BodyRadiusKm, GravitationalParameterKm3S2},
    };

    static TEMP_FILE_SEQUENCE: AtomicUsize = AtomicUsize::new(0);

    fn temporary_coefficient_file(contents: &str) -> std::path::PathBuf {
        let sequence = TEMP_FILE_SEQUENCE.fetch_add(1, Ordering::Relaxed);
        let path = std::env::temp_dir()
            .join(format!("leibniz-g01-{}-{sequence}.gfc", std::process::id(),));
        fs::write(&path, contents).expect("test coefficient fixture should be writable");
        path
    }

    #[test]
    fn sectoral_terms_use_fully_normalized_associated_legendre_functions() {
        let truncation =
            SphericalHarmonicTruncation::new(2, 2).expect("test truncation should validate");
        let coeffs = Arc::new(
            SphericalHarmonicCoefficients::from_complete_values(
                truncation,
                vec![[0.0, 0.0], [0.0, 0.0], [1.0, 0.0]],
            )
            .expect("complete finite test coefficients should build"),
        );
        let model = SphericalHarmonicFieldModel::new(1.0, 1.0, coeffs)
            .expect("valid normalized sectoral model should build");

        let mut accel = [0.0; 3];
        model
            .acceleration_correction_fixed(&[1.0, 0.0, 0.0], &mut accel)
            .expect("finite nonsingular spherical-harmonic geometry should evaluate");

        let expected_x = -3.0 * (15.0_f64 / 4.0).sqrt();
        assert!((accel[0] - expected_x).abs() < 1.0e-14);
        assert!(accel[1].abs() < 1.0e-14);
        assert!(accel[2].abs() < 1.0e-14);
    }

    #[test]
    fn spherical_harmonic_rejects_singular_geometry_without_output() {
        let truncation =
            SphericalHarmonicTruncation::new(2, 0).expect("test truncation should validate");
        let coeffs = Arc::new(
            SphericalHarmonicCoefficients::from_complete_values(truncation, vec![[0.0, 0.0]])
                .expect("complete finite test coefficients should build"),
        );
        let model =
            SphericalHarmonicFieldModel::new(1.0, 1.0, coeffs).expect("valid model should build");
        let mut acceleration = [0.0; 3];

        model
            .acceleration_correction_fixed(&[0.0; 3], &mut acceleration)
            .expect_err("singular spherical-harmonic geometry must fail explicitly");

        assert_eq!(acceleration, [0.0; 3]);
    }

    #[test]
    fn spherical_harmonic_build_propagates_coefficient_parse_failure_before_model_creation() {
        let path = temporary_coefficient_file("2 0 -4.84e-4\n");
        let config = SphericalHarmonicsConfig {
            body: BodyRegistryKey::new("earth").expect("body key should validate"),
            body_mu: GravitationalParameterKm3S2::new(398_600.441_8).expect("mu should validate"),
            body_radius: BodyRadiusKm::new(6_378.137),
            coeff_path: path.to_string_lossy().into_owned(),
            truncation: SphericalHarmonicTruncation::new(2, 0).expect("truncation should validate"),
        };

        let error = match build_spherical_harmonics(config, &PerturbationProviders::default()) {
            Ok(_) => panic!("malformed coefficient data must fail before model creation"),
            Err(error) => error,
        };
        fs::remove_file(path).expect("test coefficient fixture should be removable");

        assert!(
            error.to_string().contains("line 1")
                && error.to_string().contains("missing S coefficient"),
            "unexpected error: {error}",
        );
    }

    #[test]
    fn spherical_harmonic_order_above_degree_is_error_not_clamped() {
        let error = SphericalHarmonicTruncation::new(8, 9)
            .expect_err("order above degree must fail before build");
        assert!(error.to_string().contains("order 9") && error.to_string().contains("degree 8"));

        let production = include_str!("gravity_spherical_harmonic.rs")
            .split("#[cfg(test)]")
            .next()
            .expect("production source should precede tests");
        assert!(
            !production.contains(".min(config.degree)") && !production.contains("config.order.min"),
            "spherical-harmonic build must not clamp invalid order",
        );
    }
}
