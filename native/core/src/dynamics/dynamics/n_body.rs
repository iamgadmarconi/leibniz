use std::sync::Arc;

use super::{
    AccelDiagnosticsProvider, DynamicsContext, DynamicsModel,
    catalog::{ModelDescriptor, ModelId, ModelInputKind, ModelSpec},
    perturbations::AccelTermSample,
    sampled::{
        InterpolationSegment, interpolate_series_array, interpolation_segment,
        validate_sampled_series_len, validate_strictly_increasing_times,
    },
    state::{TranslationalState6, TypedDynamics},
};
use crate::{
    environment::frames::InertialAxes,
    math::numerics::math::{scale3, sub3},
    runtime::errors::{LeibnizError, LeibnizResult},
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
    }
}

pub(crate) fn build_spec(
    central_mu: f64,
    mus: Vec<f64>,
    positions: Arc<[f64]>,
    sample_times: Arc<[f64]>,
) -> LeibnizResult<ModelSpec> {
    if central_mu <= 0.0 {
        return Err(LeibnizError::config("n_body central_mu must be positive"));
    }
    let n_third_bodies = mus.len();
    if n_third_bodies > 0 {
        if sample_times.is_empty() {
            return Err(LeibnizError::config(
                "n_body sample_times must be non-empty when third bodies are present",
            ));
        }
        let expected_len = n_third_bodies * sample_times.len() * 3;
        if positions.len() != expected_len {
            return Err(LeibnizError::config(format!(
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

pub(crate) fn from_spec(spec: &ModelSpec) -> LeibnizResult<NBody> {
    debug_assert!(matches!(spec, ModelSpec::NBody { .. }));
    let ModelSpec::NBody {
        central_mu,
        mus,
        positions,
        sample_times,
    } = spec
    else {
        return Err(LeibnizError::integration(
            "n-body descriptor received non-n-body spec",
        ));
    };
    NBody::new(*central_mu, mus, positions.clone(), sample_times.clone())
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
/// State vector: [x, y, z, vx, vy, vz] — central-body-relative, km & km/s,
/// expressed in the scenario's inertial frame (J2000 for mission scenarios).
/// The pre-sampled third-body `positions` must be supplied in that same frame.
#[derive(Debug, Clone)]
pub struct NBody {
    axes: InertialAxes,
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
        Self::new_in_axes(central_mu, mus, positions, times, InertialAxes::J2000)
    }

    pub(crate) fn new_in_axes(
        central_mu: f64,
        mus: &[f64],
        positions: Arc<[f64]>,
        times: Arc<[f64]>,
        axes: InertialAxes,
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
            axes,
            central_mu,
            n_third_bodies,
            n_samples,
            mus: mus.to_vec(),
            positions,
            times,
        })
    }

    pub(crate) fn inherent_model_spec(&self) -> ModelSpec {
        ModelSpec::NBody {
            central_mu: self.central_mu,
            mus: self.mus.clone(),
            positions: self.positions.clone(),
            sample_times: self.times.clone(),
        }
    }

    #[inline]
    fn body_position(&self, body: usize, segment: InterpolationSegment) -> [f64; 3] {
        interpolate_series_array::<3>(&self.positions, self.n_samples, body, segment)
    }

    /// Keplerian acceleration from the central body: `-mu_0 * r / |r|^3`.
    #[inline]
    fn keplerian_acceleration(&self, position: [f64; 3]) -> [f64; 3] {
        let r = position;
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
        position: [f64; 3],
    ) -> [f64; 3] {
        let s = self.body_position(body, segment);
        let d = sub3(s, position);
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

    fn fill_rhs(&self, t: f64, position: [f64; 3], velocity: [f64; 3], dy: &mut [f64]) {
        dy[0] = velocity[0];
        dy[1] = velocity[1];
        dy[2] = velocity[2];

        let kep = self.keplerian_acceleration(position);
        dy[3] = kep[0];
        dy[4] = kep[1];
        dy[5] = kep[2];

        if self.n_third_bodies > 0 {
            let segment = interpolation_segment(&self.times, t);
            for b in 0..self.n_third_bodies {
                let pert = self.third_body_perturbation(b, segment, position);
                dy[3] += pert[0];
                dy[4] += pert[1];
                dy[5] += pert[2];
            }
        }
    }
}

impl TypedDynamics for NBody {
    type State = TranslationalState6;

    fn name(&self) -> &'static str {
        "n_body"
    }

    fn rhs_typed(&self, t: f64, state: &Self::State, dy: &mut [f64]) -> LeibnizResult<()> {
        self.fill_rhs(t, state.position, state.velocity, dy);
        Ok(())
    }

    fn context(&self) -> DynamicsContext {
        DynamicsContext::inertial_translational(self.axes)
    }
}

impl DynamicsModel for NBody {
    fn as_any(&self) -> &dyn std::any::Any {
        self
    }

    fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
        self
    }

    fn name(&self) -> &'static str {
        "n_body"
    }

    fn dim(&self) -> usize {
        6
    }

    fn context(&self) -> DynamicsContext {
        DynamicsContext::inertial_translational(self.axes)
    }

    fn rhs(&self, t: f64, y: &[f64], dy: &mut [f64]) -> LeibnizResult<()> {
        if y.len() < 6 || dy.len() < 6 {
            return Err(LeibnizError::validation(format!(
                "n_body rhs requires state and derivative buffers of length >= 6, got y={} dy={}",
                y.len(),
                dy.len()
            )));
        }
        self.fill_rhs(t, [y[0], y[1], y[2]], [y[3], y[4], y[5]], dy);
        Ok(())
    }

    fn model_spec(&self) -> Option<ModelSpec> {
        Some(self.inherent_model_spec())
    }
}

impl AccelDiagnosticsProvider for NBody {
    fn declared_accel_terms(&self) -> LeibnizResult<Vec<String>> {
        let mut terms = Vec::with_capacity(self.n_third_bodies + 1);
        terms.push("base.n_body.keplerian".to_string());
        for b in 0..self.n_third_bodies {
            terms.push(format!("base.n_body.third_body_{b}"));
        }
        Ok(terms)
    }

    fn accel_terms(&self, t: f64, y: &[f64]) -> LeibnizResult<Vec<AccelTermSample>> {
        super::perturbations::diagnostics::validate_diagnostic_query(
            "n-body acceleration",
            t,
            y,
            6,
        )?;
        if self.n_third_bodies > 0 && (t < self.times[0] || t > self.times[self.n_samples - 1]) {
            return Err(LeibnizError::runtime(format!(
                "n-body acceleration diagnostics time {t} is outside sampled interval [{}, {}]",
                self.times[0],
                self.times[self.n_samples - 1]
            )));
        }
        let position = [y[0], y[1], y[2]];
        let r2 = position.iter().map(|value| value * value).sum::<f64>();
        if r2 <= 0.0 {
            return Err(LeibnizError::runtime(format!(
                "n-body acceleration diagnostic term 'base.n_body.keplerian' is singular at time {t}"
            )));
        }
        let mut terms = Vec::with_capacity(self.n_third_bodies + 1);
        terms.push(AccelTermSample::new(
            "base.n_body.keplerian",
            self.keplerian_acceleration(position),
        ));
        if self.n_third_bodies > 0 {
            let segment = interpolation_segment(&self.times, t);
            for b in 0..self.n_third_bodies {
                let body_position = self.body_position(b, segment);
                let relative = sub3(body_position, position);
                let body_r2 = body_position.iter().map(|value| value * value).sum::<f64>();
                let relative_r2 = relative.iter().map(|value| value * value).sum::<f64>();
                let term_id = format!("base.n_body.third_body_{b}");
                if body_r2 <= 0.0 || relative_r2 <= 0.0 {
                    return Err(LeibnizError::runtime(format!(
                        "n-body acceleration diagnostic term '{term_id}' is singular at time {t}"
                    )));
                }
                terms.push(AccelTermSample::new(
                    term_id,
                    self.third_body_perturbation(b, segment, position),
                ));
            }
        }
        for term in &terms {
            super::perturbations::diagnostics::validate_diagnostic_vector(
                "acceleration",
                &term.term_id,
                t,
                term.accel,
            )?;
        }
        Ok(terms)
    }
}
