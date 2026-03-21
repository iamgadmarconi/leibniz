use std::collections::HashMap;

use super::{
    AccelDiagnosticsProvider, DynamicsContext, DynamicsModel,
    catalog::{ModelDescriptor, ModelId, ModelInputKind, ModelSpec},
    perturbations::AccelTermSample,
};
use crate::{
    errors::{LeibnizError, LeibnizResult},
    units::GravParam,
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
        parse_scalar_params,
        build,
    }
}

fn parse_scalar_params(params: &HashMap<String, f64>) -> LeibnizResult<ModelSpec> {
    let mu = *params
        .get("mu")
        .ok_or_else(|| LeibnizError::model_config("missing required parameter 'mu'"))?;
    Ok(ModelSpec::TwoBody {
        mu: GravParam::new(mu),
    })
}

fn build(spec: &ModelSpec) -> LeibnizResult<Box<dyn super::PropagationDynamics>> {
    let ModelSpec::TwoBody { mu } = spec else {
        unreachable!("two-body descriptor received non-two-body spec")
    };
    if !mu.is_finite() || mu.raw() <= 0.0 {
        return Err(LeibnizError::ValueError(
            "mu must be finite and positive".into(),
        ));
    }
    Ok(Box::new(TwoBody::new(mu.raw())))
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

    #[inline]
    fn gravity_accel(&self, y: &[f64]) -> [f64; 3] {
        let x = y[0];
        let y_pos = y[1];
        let z = y[2];
        let r2 = x * x + y_pos * y_pos + z * z;
        if r2 <= 0.0 {
            return [0.0, 0.0, 0.0];
        }
        let r = r2.sqrt();
        let factor = -self.mu / (r * r2);
        [factor * x, factor * y_pos, factor * z]
    }
}

impl DynamicsModel for TwoBody {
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
        let (x, y_pos, z) = (y[0], y[1], y[2]);
        let r2 = x * x + y_pos * y_pos + z * z;
        let r = r2.sqrt();
        let r3_inv = 1.0 / (r * r2);
        let neg_mu_r3 = -self.mu * r3_inv;

        dy[0] = y[3];
        dy[1] = y[4];
        dy[2] = y[5];
        dy[3] = neg_mu_r3 * x;
        dy[4] = neg_mu_r3 * y_pos;
        dy[5] = neg_mu_r3 * z;
        Ok(())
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
            self.gravity_accel(y),
        ));
    }
}
