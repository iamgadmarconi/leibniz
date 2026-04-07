use std::sync::Arc;

use super::{
    AccelDiagnosticsProvider, DynamicsContext, DynamicsModel,
    catalog::{ModelDescriptor, ModelId, ModelInputKind, ModelSpec},
    perturbations::AccelTermSample,
    sampled::{
        InterpolationSegment, interpolate_series_array, interpolation_segment,
        validate_sampled_series_len, validate_strictly_increasing_times,
    },
};
use crate::{
    errors::{LeibnizError, LeibnizResult},
    numerics::math::{scale3, sub3},
};

pub(crate) const fn descriptor() -> ModelDescriptor {
    ModelDescriptor {
        id: ModelId::NBody,
        display_name: "N-Body Problem",
        dim: 6,
        param_names: &[
            "central_mu",
            "body_mus",
            "body_positions_flat",
            "sample_times",
        ],
        state_names: &["x", "y", "z", "vx", "vy", "vz"],
        description: "Central-body Keplerian + third-body perturbation dynamics with interpolated ephemeris.",
        input_kind: ModelInputKind::SampledEphemeris,
        parse_scalar_params,
        build,
    }
}

fn parse_scalar_params(
    _params: &std::collections::HashMap<String, f64>,
) -> LeibnizResult<ModelSpec> {
    Err(LeibnizError::model_config(
        "n_body requires sampled ephemeris arrays and must be constructed from typed inputs",
    ))
}

pub(crate) fn build_spec(
    central_mu: f64,
    mus: Vec<f64>,
    positions: Arc<[f64]>,
    sample_times: Arc<[f64]>,
) -> LeibnizResult<ModelSpec> {
    if central_mu <= 0.0 {
        return Err(LeibnizError::model_config(
            "n_body central_mu must be positive",
        ));
    }
    let n_third_bodies = mus.len();
    if n_third_bodies > 0 {
        if sample_times.is_empty() {
            return Err(LeibnizError::model_config(
                "n_body sample_times must be non-empty when third bodies are present",
            ));
        }
        let expected_len = n_third_bodies * sample_times.len() * 3;
        if positions.len() != expected_len {
            return Err(LeibnizError::model_config(format!(
                "n_body positions length ({}) != n_third_bodies * n_samples * 3 ({expected_len})",
                positions.len()
            )));
        }
    }
    Ok(ModelSpec::NBody {
        central_mu,
        mus,
        positions,
        sample_times,
    })
}

fn build(spec: &ModelSpec) -> LeibnizResult<Box<dyn super::PropagationDynamics>> {
    let ModelSpec::NBody {
        central_mu,
        mus,
        positions,
        sample_times,
    } = spec
    else {
        unreachable!("n-body descriptor received non-n-body spec")
    };
    Ok(Box::new(NBody::new(
        *central_mu,
        mus,
        positions.clone(),
        sample_times.clone(),
    )?))
}

/// Indirect N-body dynamics: central-body Keplerian + third-body perturbations.
///
/// Uses the standard formulation from Montenbruck & Gill (eq. 3.37),
/// GMAT (`PointMassForce`), and Orekit (`ThirdBodyAttraction`):
///
/// ```text
/// a = -mu_0 * r / |r|^3  +  SUM_j [ mu_j * (d_j / |d_j|^3 - s_j / |s_j|^3) ]
/// ```
///
/// where `r` is the spacecraft position relative to the central body,
/// `s_j` is the j-th third body relative to the central body, and
/// `d_j = s_j - r` is the j-th third body relative to the spacecraft.
///
/// State vector: [x, y, z, vx, vy, vz] — central-body-relative ECLIPJ2000, km & km/s.
#[derive(Debug, Clone)]
pub struct NBody {
    central_mu: f64,
    n_third_bodies: usize,
    n_samples: usize,
    /// Gravitational parameters of third bodies only.
    mus: Vec<f64>,
    /// Flat array of third-body positions relative to the central body:
    /// `positions[body * n_samples * 3 + sample * 3 + axis]`
    positions: Arc<[f64]>,
    times: Arc<[f64]>,
}

impl NBody {
    pub fn new(
        central_mu: f64,
        mus: &[f64],
        positions: Arc<[f64]>,
        times: Arc<[f64]>,
    ) -> LeibnizResult<Self> {
        let n_third_bodies = mus.len();
        let n_samples = times.len();
        if central_mu <= 0.0 {
            return Err(LeibnizError::ValueError(
                "central_mu must be positive".into(),
            ));
        }
        // Zero third bodies is valid (pure Keplerian).
        if n_third_bodies > 0 {
            validate_strictly_increasing_times(&times, "n-body sample_times")?;
            let expected_len = n_third_bodies * n_samples * 3;
            validate_sampled_series_len("positions", positions.len(), expected_len)?;
        }
        Ok(Self {
            central_mu,
            n_third_bodies,
            n_samples,
            mus: mus.to_vec(),
            positions,
            times,
        })
    }

    #[inline]
    fn body_position(&self, body: usize, segment: InterpolationSegment) -> [f64; 3] {
        interpolate_series_array::<3>(&self.positions, self.n_samples, body, segment)
    }

    /// Keplerian acceleration from the central body: `-mu_0 * r / |r|^3`.
    #[inline]
    fn keplerian_acceleration(&self, y: &[f64]) -> [f64; 3] {
        let r = [y[0], y[1], y[2]];
        let r2 = r[0] * r[0] + r[1] * r[1] + r[2] * r[2];
        if r2 <= 0.0 {
            return [0.0, 0.0, 0.0];
        }
        let r_mag = r2.sqrt();
        let factor = -self.central_mu / (r_mag * r2);
        scale3(r, factor)
    }

    /// Third-body perturbation for body `j`: `mu_j * (d_j / |d_j|^3 - s_j / |s_j|^3)`.
    ///
    /// `s_j` = third body position relative to central body (from ephemeris).
    /// `d_j = s_j - r` = third body position relative to spacecraft.
    #[inline]
    fn third_body_perturbation(
        &self,
        body: usize,
        segment: InterpolationSegment,
        y: &[f64],
    ) -> [f64; 3] {
        let s = self.body_position(body, segment);
        let r_sc = [y[0], y[1], y[2]];
        let d = sub3(s, r_sc);
        let d2 = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
        let s2 = s[0] * s[0] + s[1] * s[1] + s[2] * s[2];
        if d2 <= 0.0 || s2 <= 0.0 {
            return [0.0, 0.0, 0.0];
        }
        let mu = self.mus[body];
        let d3_inv = 1.0 / (d2.sqrt() * d2);
        let s3_inv = 1.0 / (s2.sqrt() * s2);
        [
            mu * (d[0] * d3_inv - s[0] * s3_inv),
            mu * (d[1] * d3_inv - s[1] * s3_inv),
            mu * (d[2] * d3_inv - s[2] * s3_inv),
        ]
    }
}

impl DynamicsModel for NBody {
    fn name(&self) -> &'static str {
        "n_body"
    }

    fn dim(&self) -> usize {
        6
    }

    fn context(&self) -> DynamicsContext {
        DynamicsContext::inertial_translational()
    }

    fn rhs(&self, t: f64, y: &[f64], dy: &mut [f64]) -> LeibnizResult<()> {
        dy[0] = y[3];
        dy[1] = y[4];
        dy[2] = y[5];

        // Central body Keplerian term
        let kep = self.keplerian_acceleration(y);
        dy[3] = kep[0];
        dy[4] = kep[1];
        dy[5] = kep[2];

        // Third-body perturbations
        if self.n_third_bodies > 0 {
            let segment = interpolation_segment(&self.times, t);
            for b in 0..self.n_third_bodies {
                let pert = self.third_body_perturbation(b, segment, y);
                dy[3] += pert[0];
                dy[4] += pert[1];
                dy[5] += pert[2];
            }
        }
        Ok(())
    }
}

impl AccelDiagnosticsProvider for NBody {
    fn declare_accel_terms(&self, out: &mut Vec<String>) {
        out.push("base.n_body.keplerian".to_string());
        for b in 0..self.n_third_bodies {
            out.push(format!("base.n_body.third_body_{b}"));
        }
    }

    fn accel_terms(&self, t: f64, y: &[f64], out: &mut Vec<AccelTermSample>) {
        if y.len() < 6 {
            return;
        }
        out.push(AccelTermSample::new(
            "base.n_body.keplerian",
            self.keplerian_acceleration(y),
        ));
        if self.n_third_bodies > 0 {
            let segment = interpolation_segment(&self.times, t);
            for b in 0..self.n_third_bodies {
                out.push(AccelTermSample::new(
                    format!("base.n_body.third_body_{b}"),
                    self.third_body_perturbation(b, segment, y),
                ));
            }
        }
    }
}
