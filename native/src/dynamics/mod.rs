pub mod cr3bp;
pub mod n_body;
pub mod perturbations;
pub mod two_body;

use std::collections::HashMap;

use crate::errors::LeibnizResult;
use perturbations::AccelTermSample;

pub trait DynamicsModel: Send {
    fn name(&self) -> &'static str;
    fn dim(&self) -> usize;
    fn rhs(&self, t: f64, y: &[f64], dy: &mut [f64]) -> LeibnizResult<()>;

    fn declare_accel_terms(&self, out: &mut Vec<String>) {
        out.push("base.total".to_string());
    }

    fn accel_terms(&self, t: f64, y: &[f64], out: &mut Vec<AccelTermSample>) {
        let dim = self.dim();
        if dim < 6 || y.len() < dim {
            return;
        }
        let mut dy = vec![0.0; dim];
        if self.rhs(t, y, &mut dy).is_err() {
            return;
        }
        if dy[3].is_finite() && dy[4].is_finite() && dy[5].is_finite() {
            out.push(AccelTermSample::new("base.total", [dy[3], dy[4], dy[5]]));
        }
    }
}

pub struct ModelInfo {
    pub id: &'static str,
    pub display_name: &'static str,
    pub dim: usize,
    pub param_names: &'static [&'static str],
    pub state_names: &'static [&'static str],
    pub description: &'static str,
}

pub fn list_models() -> Vec<ModelInfo> {
    vec![
        ModelInfo {
            id: "two_body",
            display_name: "Two-Body Problem",
            dim: 6,
            param_names: &["mu"],
            state_names: &["x", "y", "z", "vx", "vy", "vz"],
            description: "Keplerian two-body dynamics with gravitational parameter mu",
        },
        ModelInfo {
            id: "cr3bp",
            display_name: "Circular Restricted Three-Body Problem",
            dim: 6,
            param_names: &["mu"],
            state_names: &["x", "y", "z", "vx", "vy", "vz"],
            description: "CR3BP in the rotating frame with mass ratio mu",
        },
        ModelInfo {
            id: "n_body",
            display_name: "N-Body Problem",
            dim: 6,
            param_names: &["mu"],
            state_names: &["x", "y", "z", "vx", "vy", "vz"],
            description: "N-body dynamics with interpolated ephemeris. \
                Cannot be created via create_model — requires pre-sampled \
                body ephemeris arrays; construct via Python bindings instead.",
        },
    ]
}

/// Create a dynamics model from its ID and scalar parameters.
///
/// Models that require non-scalar data (e.g. `n_body`, which needs
/// pre-sampled body ephemeris arrays) cannot be constructed through this
/// factory; they are built directly via the Python bindings layer.
pub fn create_model(
    model_id: &str,
    params: &HashMap<String, f64>,
) -> Result<Box<dyn DynamicsModel>, String> {
    match model_id {
        "two_body" => {
            let mu = *params.get("mu").ok_or("missing required parameter 'mu'")?;
            if !mu.is_finite() || mu <= 0.0 {
                return Err("mu must be finite and positive".into());
            }
            Ok(Box::new(two_body::TwoBody::new(mu)))
        }
        "cr3bp" => {
            let mu = *params.get("mu").ok_or("missing required parameter 'mu'")?;
            if !mu.is_finite() || mu <= 0.0 || mu >= 1.0 {
                return Err("mu must be in the open interval (0, 1)".into());
            }
            Ok(Box::new(cr3bp::Cr3bp::new(mu)))
        }
        _ => Err(format!("unknown model id: '{model_id}'")),
    }
}
