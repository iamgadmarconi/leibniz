use std::sync::Arc;

use super::{
    AccelDiagnosticsProvider, DynamicsContext, DynamicsModel,
    catalog::{ModelDescriptor, ModelId, ModelInputKind, ModelSpec},
    perturbations::AccelTermSample,
    sampled::{
        InterpolationSegment, interpolate_hermite_series_array, interpolation_segment,
        validate_finite_slice, validate_sampled_series_len, validate_strictly_increasing_times,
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
            "body_velocities_flat",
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
    velocities: Arc<[f64]>,
    sample_times: Arc<[f64]>,
) -> LeibnizResult<ModelSpec> {
    if !central_mu.is_finite() || central_mu <= 0.0 {
        return Err(LeibnizError::config(
            "n_body central_mu must be finite and positive",
        ));
    }
    if mus.iter().any(|mu| !mu.is_finite() || *mu <= 0.0) {
        return Err(LeibnizError::config(
            "n_body third-body mus must be finite and positive",
        ));
    }
    let n_third_bodies = mus.len();
    if n_third_bodies > 0 {
        if sample_times.is_empty() {
            return Err(LeibnizError::config(
                "n_body sample_times must be non-empty when third bodies are present",
            ));
        }
        if sample_times.iter().any(|time| !time.is_finite())
            || sample_times.windows(2).any(|window| window[1] <= window[0])
        {
            return Err(LeibnizError::config(
                "n_body sample_times must be finite and strictly increasing",
            ));
        }
        let expected_len = n_third_bodies * sample_times.len() * 3;
        if positions.len() != expected_len {
            return Err(LeibnizError::config(format!(
                "n_body positions length ({}) != n_third_bodies * n_samples * 3 ({expected_len})",
                positions.len()
            )));
        }
        if velocities.len() != expected_len {
            return Err(LeibnizError::config(format!(
                "n_body velocities length ({}) != n_third_bodies * n_samples * 3 ({expected_len})",
                velocities.len()
            )));
        }
        validate_finite_slice(&positions, "n_body positions")?;
        validate_finite_slice(&velocities, "n_body velocities")?;
    } else if !positions.is_empty() || !velocities.is_empty() {
        return Err(LeibnizError::config(
            "n_body position and velocity payloads must be empty when no third bodies are present",
        ));
    }
    Ok(ModelSpec::NBody {
        central_mu,
        mus,
        positions,
        velocities,
        sample_times,
    })
}

pub(crate) fn from_spec(spec: &ModelSpec) -> LeibnizResult<NBody> {
    debug_assert!(matches!(spec, ModelSpec::NBody { .. }));
    let ModelSpec::NBody {
        central_mu,
        mus,
        positions,
        velocities,
        sample_times,
    } = spec
    else {
        return Err(LeibnizError::integration(
            "n-body descriptor received non-n-body spec",
        ));
    };
    NBody::new(
        *central_mu,
        mus,
        positions.clone(),
        velocities.clone(),
        sample_times.clone(),
    )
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
    /// Authoritative third-body velocities aligned exactly with `positions`.
    velocities: Arc<[f64]>,
    times: Arc<[f64]>,
}

impl NBody {
    pub fn new(
        central_mu: f64,
        mus: &[f64],
        positions: Arc<[f64]>,
        velocities: Arc<[f64]>,
        times: Arc<[f64]>,
    ) -> LeibnizResult<Self> {
        Self::new_in_axes(
            central_mu,
            mus,
            positions,
            velocities,
            times,
            InertialAxes::J2000,
        )
    }

    pub(crate) fn new_in_axes(
        central_mu: f64,
        mus: &[f64],
        positions: Arc<[f64]>,
        velocities: Arc<[f64]>,
        times: Arc<[f64]>,
        axes: InertialAxes,
    ) -> LeibnizResult<Self> {
        let n_third_bodies = mus.len();
        let n_samples = times.len();
        if !central_mu.is_finite() || central_mu <= 0.0 {
            return Err(LeibnizError::ValueError(
                "central_mu must be finite and positive".into(),
            ));
        }
        if mus.iter().any(|mu| !mu.is_finite() || *mu <= 0.0) {
            return Err(LeibnizError::ValueError(
                "third-body mus must be finite and positive".into(),
            ));
        }
        // Zero third bodies is valid (pure Keplerian).
        if n_third_bodies > 0 {
            if n_samples == 0 {
                return Err(LeibnizError::ValueError(
                    "n-body sample_times must be non-empty when third bodies are present".into(),
                ));
            }
            if times.iter().any(|time| !time.is_finite()) {
                return Err(LeibnizError::ValueError(
                    "n-body sample_times must be finite".into(),
                ));
            }
            if n_samples > 1 {
                validate_strictly_increasing_times(&times, "n-body sample_times")?;
            }
            let expected_len = n_third_bodies * n_samples * 3;
            validate_sampled_series_len("positions", positions.len(), expected_len)?;
            validate_sampled_series_len("velocities", velocities.len(), expected_len)?;
            validate_finite_slice(&positions, "n-body positions")?;
            validate_finite_slice(&velocities, "n-body velocities")?;
        } else if !positions.is_empty() || !velocities.is_empty() {
            return Err(LeibnizError::ValueError(
                "position and velocity payloads must be empty when no third bodies are present"
                    .into(),
            ));
        } else if times.iter().any(|time| !time.is_finite())
            || times.windows(2).any(|window| window[1] <= window[0])
        {
            return Err(LeibnizError::ValueError(
                "sample_times must be finite and strictly increasing when supplied".into(),
            ));
        }
        Ok(Self {
            axes,
            central_mu,
            n_third_bodies,
            n_samples,
            mus: mus.to_vec(),
            positions,
            velocities,
            times,
        })
    }

    pub(crate) fn inherent_model_spec(&self) -> ModelSpec {
        ModelSpec::NBody {
            central_mu: self.central_mu,
            mus: self.mus.clone(),
            positions: self.positions.clone(),
            velocities: self.velocities.clone(),
            sample_times: self.times.clone(),
        }
    }

    #[inline]
    fn body_position(&self, body: usize, segment: InterpolationSegment) -> [f64; 3] {
        if self.n_samples == 1 {
            let offset = body * 3;
            return [
                self.positions[offset],
                self.positions[offset + 1],
                self.positions[offset + 2],
            ];
        }
        interpolate_hermite_series_array::<3>(
            &self.positions,
            &self.velocities,
            &self.times,
            self.n_samples,
            body,
            segment,
        )
        .0
    }

    fn validate_query_time(&self, t: f64, operation: &str) -> LeibnizResult<()> {
        if !t.is_finite() {
            return Err(LeibnizError::runtime(format!(
                "{operation} time must be finite, got {t}"
            )));
        }
        if self.n_third_bodies == 0 {
            return Ok(());
        }
        let start = self.times[0];
        let end = self.times[self.n_samples - 1];
        if t < start || t > end {
            return Err(LeibnizError::runtime(format!(
                "{operation} time {t} is outside closed sampled interval [{start}, {end}]"
            )));
        }
        Ok(())
    }

    /// Interpolate the authoritative state used to locate one third-body
    /// force center. Time is relative to this model's sample origin.
    #[cfg(test)]
    pub(crate) fn third_body_state_at(&self, body: usize, t: f64) -> LeibnizResult<[f64; 6]> {
        if body >= self.n_third_bodies {
            return Err(LeibnizError::validation(format!(
                "n-body third-body index {body} is outside {} bodies",
                self.n_third_bodies
            )));
        }
        self.validate_query_time(t, "n-body state query")?;
        if self.n_samples == 1 {
            let offset = body * 3;
            return Ok([
                self.positions[offset],
                self.positions[offset + 1],
                self.positions[offset + 2],
                self.velocities[offset],
                self.velocities[offset + 1],
                self.velocities[offset + 2],
            ]);
        }
        let (position, velocity) = interpolate_hermite_series_array::<3>(
            &self.positions,
            &self.velocities,
            &self.times,
            self.n_samples,
            body,
            interpolation_segment(&self.times, t),
        );
        Ok([
            position[0],
            position[1],
            position[2],
            velocity[0],
            velocity[1],
            velocity[2],
        ])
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

    fn fill_rhs(
        &self,
        t: f64,
        position: [f64; 3],
        velocity: [f64; 3],
        dy: &mut [f64],
    ) -> LeibnizResult<()> {
        // Validate the force-center epoch before writing any derivative
        // component. Callers can therefore treat an out-of-coverage RHS as an
        // atomic failure rather than observing a partially updated buffer.
        self.validate_query_time(t, "n-body dynamics")?;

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
        Ok(())
    }
}

impl TypedDynamics for NBody {
    type State = TranslationalState6;

    fn name(&self) -> &'static str {
        "n_body"
    }

    fn rhs_typed(&self, t: f64, state: &Self::State, dy: &mut [f64]) -> LeibnizResult<()> {
        self.fill_rhs(t, state.position, state.velocity, dy)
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
        self.fill_rhs(t, [y[0], y[1], y[2]], [y[3], y[4], y[5]], dy)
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
        self.validate_query_time(t, "n-body acceleration diagnostics")?;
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

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::{build_spec, from_spec};
    use crate::dynamics::dynamics::{AccelDiagnosticsProvider, DynamicsModel};

    const SPACECRAFT_STATE: [f64; 6] = [7_000.0, 0.0, 0.0, 0.0, 7.5, 0.0];

    #[test]
    fn one_sample_third_body_state_is_exact_and_finite() {
        let spec = build_spec(
            398_600.441_8,
            vec![4_902.800_066],
            Arc::from([384_400.0, 10.0, -20.0]),
            Arc::from([0.0, 1.0, 0.25]),
            Arc::from([42.0]),
        )
        .expect("one authoritative third-body state should form a valid model spec");
        let model = from_spec(&spec).expect("one-sample model spec should build");

        assert_eq!(
            model
                .third_body_state_at(0, 42.0)
                .expect("the sole sample epoch should be queryable"),
            [384_400.0, 10.0, -20.0, 0.0, 1.0, 0.25]
        );

        let mut derivative = [0.0; 6];
        DynamicsModel::rhs(&model, 42.0, &SPACECRAFT_STATE, &mut derivative)
            .expect("force evaluation at the sole sample should succeed");
        assert!(derivative.iter().all(|value| value.is_finite()));
        assert!(AccelDiagnosticsProvider::accel_terms(&model, 42.0, &SPACECRAFT_STATE).is_ok());

        for invalid_time in [41.0, 43.0] {
            let mut untouched = [123.0; 6];
            DynamicsModel::rhs(&model, invalid_time, &SPACECRAFT_STATE, &mut untouched)
                .expect_err("one-sample force authority must reject every other epoch");
            assert_eq!(untouched, [123.0; 6]);
            assert!(model.third_body_state_at(0, invalid_time).is_err());
            assert!(
                AccelDiagnosticsProvider::accel_terms(&model, invalid_time, &SPACECRAFT_STATE)
                    .is_err()
            );
        }
    }

    #[test]
    fn rhs_accepts_exact_coverage_endpoints_and_rejects_outside_atomically() {
        let spec = build_spec(
            398_600.441_8,
            vec![4_902.800_066],
            Arc::from([384_400.0, 0.0, 0.0, 384_410.0, 10.0, 0.0]),
            Arc::from([1.0, 1.0, 0.0, 1.0, 1.0, 0.0]),
            Arc::from([10.0, 20.0]),
        )
        .expect("two-sample third-body state should form a valid model spec");
        let model = from_spec(&spec).expect("two-sample model spec should build");

        for endpoint in [10.0, 20.0] {
            let mut derivative = [0.0; 6];
            DynamicsModel::rhs(&model, endpoint, &SPACECRAFT_STATE, &mut derivative)
                .expect("both closed-interval endpoints must be executable");
            assert!(derivative.iter().all(|value| value.is_finite()));
            assert!(
                AccelDiagnosticsProvider::accel_terms(&model, endpoint, &SPACECRAFT_STATE).is_ok()
            );
        }

        for invalid_time in [9.999, 20.001, f64::NAN, f64::INFINITY] {
            let mut untouched = [123.0; 6];
            DynamicsModel::rhs(&model, invalid_time, &SPACECRAFT_STATE, &mut untouched)
                .expect_err("RHS must reject an epoch outside its closed force authority");
            assert_eq!(untouched, [123.0; 6]);
            assert!(
                AccelDiagnosticsProvider::accel_terms(&model, invalid_time, &SPACECRAFT_STATE)
                    .is_err()
            );
        }
    }

    #[test]
    fn zero_third_body_model_rejects_ignored_state_payloads() {
        for (positions, velocities) in [
            (vec![1.0, 2.0, 3.0], Vec::new()),
            (Vec::new(), vec![1.0, 2.0, 3.0]),
        ] {
            let error = build_spec(
                398_600.441_8,
                Vec::new(),
                Arc::from(positions),
                Arc::from(velocities),
                Arc::from([0.0, 60.0]),
            )
            .expect_err("payloads with no declared third body must not be ignored");
            assert!(error.to_string().contains("must be empty"));
        }
    }
}
