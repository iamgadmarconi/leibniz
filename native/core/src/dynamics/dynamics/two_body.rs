use super::{
    AccelDiagnosticsProvider, DynamicsContext, DynamicsModel,
    catalog::{ModelDescriptor, ModelId, ModelInputKind, ModelSpec},
    perturbations::AccelTermSample,
    state::{TranslationalState6, TypedDynamics},
};
use crate::runtime::errors::{LeibnizError, LeibnizResult};

pub(crate) const fn descriptor() -> ModelDescriptor {
    ModelDescriptor {
        id: ModelId::TwoBody,
        display_name: "Two-Body Problem",
        dim: 6,
        param_names: &["mu"],
        state_names: &["x", "y", "z", "vx", "vy", "vz"],
        description: "Keplerian two-body dynamics with gravitational parameter mu",
        input_kind: ModelInputKind::ScalarParams,
    }
}

pub(crate) fn from_spec(spec: &ModelSpec) -> LeibnizResult<TwoBody> {
    debug_assert!(matches!(spec, ModelSpec::TwoBody { .. }));
    let ModelSpec::TwoBody { mu } = spec else {
        return Err(LeibnizError::integration(
            "two-body descriptor received non-two-body spec",
        ));
    };
    if !mu.is_finite() || mu.raw() <= 0.0 {
        return Err(LeibnizError::ValueError(
            "mu must be finite and positive".into(),
        ));
    }
    Ok(TwoBody::new(mu.raw()))
}

/// Keplerian two-body dynamics.
///
/// State vector: [x, y, z, vx, vy, vz]
///   - position (km) and velocity (km/s) in an inertial frame.
///
/// Parameter:
///   - mu: gravitational parameter (km^3/s^2)
#[derive(Debug, Clone)]
pub struct TwoBody {
    mu: f64,
}

impl TwoBody {
    pub fn new(mu: f64) -> Self {
        Self { mu }
    }

    pub(crate) fn inherent_model_spec(&self) -> ModelSpec {
        ModelSpec::TwoBody {
            mu: crate::runtime::units::GravParam::new(self.mu),
        }
    }

    #[inline]
    fn gravity_accel(&self, position: [f64; 3]) -> [f64; 3] {
        let [x, y_pos, z] = position;
        let r2 = x * x + y_pos * y_pos + z * z;
        if r2 <= 0.0 {
            return [0.0, 0.0, 0.0];
        }
        let r = r2.sqrt();
        let factor = -self.mu / (r * r2);
        [factor * x, factor * y_pos, factor * z]
    }

    fn fill_rhs(&self, position: [f64; 3], velocity: [f64; 3], dy: &mut [f64]) {
        let accel = self.gravity_accel(position);
        dy[0] = velocity[0];
        dy[1] = velocity[1];
        dy[2] = velocity[2];
        dy[3] = accel[0];
        dy[4] = accel[1];
        dy[5] = accel[2];
    }
}

impl TypedDynamics for TwoBody {
    type State = TranslationalState6;

    fn name(&self) -> &'static str {
        "two_body"
    }

    fn rhs_typed(&self, _t: f64, state: &Self::State, dy: &mut [f64]) -> LeibnizResult<()> {
        self.fill_rhs(state.position, state.velocity, dy);
        Ok(())
    }

    fn context(&self) -> DynamicsContext {
        DynamicsContext::inertial_translational()
    }
}

impl DynamicsModel for TwoBody {
    fn as_any(&self) -> &dyn std::any::Any {
        self
    }

    fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
        self
    }

    fn name(&self) -> &'static str {
        "two_body"
    }

    fn dim(&self) -> usize {
        6
    }

    fn context(&self) -> DynamicsContext {
        DynamicsContext::inertial_translational()
    }

    fn rhs(&self, _t: f64, y: &[f64], dy: &mut [f64]) -> LeibnizResult<()> {
        if y.len() < 6 || dy.len() < 6 {
            return Err(LeibnizError::validation(format!(
                "two_body rhs requires state and derivative buffers of length >= 6, got y={} dy={}",
                y.len(),
                dy.len()
            )));
        }
        self.fill_rhs([y[0], y[1], y[2]], [y[3], y[4], y[5]], dy);
        Ok(())
    }

    fn model_spec(&self) -> Option<ModelSpec> {
        Some(self.inherent_model_spec())
    }
}

impl AccelDiagnosticsProvider for TwoBody {
    fn declare_accel_terms(&self, out: &mut Vec<String>) {
        out.push("base.two_body_gravity".to_string());
    }

    fn accel_terms(&self, _t: f64, y: &[f64], out: &mut Vec<AccelTermSample>) {
        if y.len() < 6 {
            return;
        }
        out.push(AccelTermSample::new(
            "base.two_body_gravity",
            self.gravity_accel([y[0], y[1], y[2]]),
        ));
    }
}
