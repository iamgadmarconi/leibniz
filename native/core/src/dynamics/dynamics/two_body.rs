use super::{
    AccelDiagnosticsProvider, DynamicsContext, DynamicsModel,
    catalog::{ModelDescriptor, ModelId, ModelInputKind, ModelSpec},
    perturbations::AccelTermSample,
    state::{TranslationalState6, TypedDynamics},
};
use crate::{
    environment::frames::InertialAxes,
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        units::GravitationalParameterKm3S2,
    },
};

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
    Ok(TwoBody::new(*mu))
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
    mu: GravitationalParameterKm3S2,
}

impl TwoBody {
    /// Constructs two-body dynamics from a validated gravitational parameter.
    pub fn new(mu: GravitationalParameterKm3S2) -> Self {
        Self { mu }
    }

    pub(crate) fn inherent_model_spec(&self) -> ModelSpec {
        ModelSpec::TwoBody { mu: self.mu }
    }

    #[inline]
    fn gravity_accel(&self, position: [f64; 3]) -> [f64; 3] {
        let [x, y_pos, z] = position;
        let r2 = x * x + y_pos * y_pos + z * z;
        if r2 <= 0.0 {
            return [0.0, 0.0, 0.0];
        }
        let r = r2.sqrt();
        let factor = -self.mu.raw() / (r * r2);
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
        DynamicsContext::inertial_translational(InertialAxes::J2000)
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
        DynamicsContext::inertial_translational(InertialAxes::J2000)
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
    fn declared_accel_terms(&self) -> LeibnizResult<Vec<String>> {
        Ok(vec!["base.two_body_gravity".to_string()])
    }

    fn accel_terms(&self, t: f64, y: &[f64]) -> LeibnizResult<Vec<AccelTermSample>> {
        super::perturbations::diagnostics::validate_diagnostic_query(
            "two-body acceleration",
            t,
            y,
            6,
        )?;
        let position = [y[0], y[1], y[2]];
        let r2 = position.iter().map(|value| value * value).sum::<f64>();
        if r2 <= 0.0 {
            return Err(LeibnizError::runtime(format!(
                "two-body acceleration diagnostic term 'base.two_body_gravity' is singular at time {t}"
            )));
        }
        let accel = self.gravity_accel(position);
        super::perturbations::diagnostics::validate_diagnostic_vector(
            "acceleration",
            "base.two_body_gravity",
            t,
            accel,
        )?;
        Ok(vec![AccelTermSample::new("base.two_body_gravity", accel)])
    }
}

#[cfg(test)]
mod tests {
    use super::TwoBody;
    use crate::runtime::units::GravitationalParameterKm3S2;

    #[test]
    fn constructor_requires_a_validated_gravitational_parameter() {
        assert!(GravitationalParameterKm3S2::new(f64::NAN).is_err());
    }

    #[test]
    fn production_surface_has_no_public_raw_gravitational_constructor() {
        let production = include_str!("two_body.rs")
            .split("#[cfg(test)]")
            .next()
            .expect("production source should precede tests");

        assert!(!production.contains("pub fn new(mu: f64)"));
        assert!(production.contains("pub fn new(mu: GravitationalParameterKm3S2)"));
        let _ = TwoBody::new(
            GravitationalParameterKm3S2::new(398_600.441_8)
                .expect("Earth gravitational parameter should be valid"),
        );
    }
}
