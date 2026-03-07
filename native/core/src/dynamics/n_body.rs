use std::sync::Arc;

use super::catalog::{ModelDescriptor, ModelId, ModelInputKind, ModelSpec};
use super::perturbations::AccelTermSample;
use super::sampled::{
    InterpolationSegment, interpolate_series_array, interpolation_segment,
    validate_sampled_series_len, validate_strictly_increasing_times,
};
use super::{AccelDiagnosticsProvider, DynamicsContext, DynamicsModel};
use crate::errors::{LeibnizError, LeibnizResult};

pub(crate) const fn descriptor() -> ModelDescriptor {
    ModelDescriptor {
        id: ModelId::NBody,
        display_name: "N-Body Problem",
        dim: 6,
        param_names: &["body_mus", "body_positions_flat", "sample_times"],
        state_names: &["x", "y", "z", "vx", "vy", "vz"],
        description: "N-body dynamics with interpolated ephemeris.",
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
    mus: Vec<f64>,
    positions: Arc<[f64]>,
    sample_times: Arc<[f64]>,
) -> LeibnizResult<ModelSpec> {
    if mus.is_empty() {
        return Err(LeibnizError::model_config(
            "n_body requires at least one body mass parameter",
        ));
    }
    if sample_times.is_empty() {
        return Err(LeibnizError::model_config(
            "n_body sample_times must be non-empty",
        ));
    }
    let expected_len = mus.len() * sample_times.len() * 3;
    if positions.len() != expected_len {
        return Err(LeibnizError::model_config(format!(
            "n_body positions length ({}) != n_bodies * n_samples * 3 ({expected_len})",
            positions.len()
        )));
    }
    Ok(ModelSpec::NBody {
        mus,
        positions,
        sample_times,
    })
}

fn build(spec: &ModelSpec) -> LeibnizResult<Box<dyn super::PropagationDynamics>> {
    let ModelSpec::NBody {
        mus,
        positions,
        sample_times,
    } = spec
    else {
        unreachable!("n-body descriptor received non-n-body spec")
    };
    Ok(Box::new(NBody::new(
        mus.clone(),
        positions.clone(),
        sample_times.clone(),
    )?))
}

/// Point-mass N-body dynamics with pre-sampled body ephemeris.
///
/// The spacecraft is propagated under the gravitational influence of
/// `n_bodies` massive bodies whose positions are given on a uniform-ish
/// time grid and linearly interpolated at arbitrary evaluation times.
///
/// State vector: [x, y, z, vx, vy, vz] -- heliocentric J2000 ecliptic, km & km/s.
#[derive(Debug, Clone)]
pub struct NBody {
    n_bodies: usize,
    n_samples: usize,
    mus: Vec<f64>,
    /// Flat array of body positions: `positions[body * n_samples * 3 + sample * 3 + axis]`
    positions: Arc<[f64]>,
    times: Arc<[f64]>,
}

impl NBody {
    pub fn new(mus: Vec<f64>, positions: Arc<[f64]>, times: Arc<[f64]>) -> LeibnizResult<Self> {
        let n_bodies = mus.len();
        let n_samples = times.len();
        if n_bodies == 0 {
            return Err(LeibnizError::ValueError(
                "at least one body required".into(),
            ));
        }
        validate_strictly_increasing_times(&times, "n-body sample_times")?;
        let expected_len = n_bodies * n_samples * 3;
        validate_sampled_series_len("positions", positions.len(), expected_len)?;
        Ok(Self {
            n_bodies,
            n_samples,
            mus,
            positions,
            times,
        })
    }

    #[inline]
    fn body_position(&self, body: usize, segment: InterpolationSegment) -> [f64; 3] {
        interpolate_series_array::<3>(&self.positions, self.n_samples, body, segment)
    }

    #[inline]
    fn body_acceleration(&self, body: usize, segment: InterpolationSegment, y: &[f64]) -> [f64; 3] {
        let pos = self.body_position(body, segment);
        let dx = y[0] - pos[0];
        let dy = y[1] - pos[1];
        let dz = y[2] - pos[2];
        let r2 = dx * dx + dy * dy + dz * dz;
        if r2 <= 0.0 {
            return [0.0, 0.0, 0.0];
        }
        let r = r2.sqrt();
        let factor = -self.mus[body] / (r * r2);
        [factor * dx, factor * dy, factor * dz]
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
        dy[3] = 0.0;
        dy[4] = 0.0;
        dy[5] = 0.0;

        let segment = interpolation_segment(&self.times, t);
        for b in 0..self.n_bodies {
            let accel = self.body_acceleration(b, segment, y);
            dy[3] += accel[0];
            dy[4] += accel[1];
            dy[5] += accel[2];
        }
        Ok(())
    }
}

impl AccelDiagnosticsProvider for NBody {
    fn declare_accel_terms(&self, out: &mut Vec<String>) {
        for b in 0..self.n_bodies {
            out.push(format!("base.n_body.body_{b}"));
        }
    }

    fn accel_terms(&self, t: f64, y: &[f64], out: &mut Vec<AccelTermSample>) {
        if y.len() < 6 {
            return;
        }
        let segment = interpolation_segment(&self.times, t);
        for b in 0..self.n_bodies {
            out.push(AccelTermSample::new(
                format!("base.n_body.body_{b}"),
                self.body_acceleration(b, segment, y),
            ));
        }
    }
}
