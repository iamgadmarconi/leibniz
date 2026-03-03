pub mod cr3bp;
pub mod n_body;
pub mod perturbations;
pub mod two_body;

use std::collections::HashMap;

pub trait DynamicsModel: Send {
    fn name(&self) -> &'static str;
    fn dim(&self) -> usize;
    fn rhs(&self, t: f64, y: &[f64], dy: &mut [f64]);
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
    ]
}

pub fn create_model(
    model_id: &str,
    params: &HashMap<String, f64>,
) -> Result<Box<dyn DynamicsModel>, String> {
    match model_id {
        "two_body" => {
            let mu = *params
                .get("mu")
                .ok_or("missing required parameter 'mu'")?;
            if !mu.is_finite() || mu <= 0.0 {
                return Err("mu must be finite and positive".into());
            }
            Ok(Box::new(two_body::TwoBody::new(mu)))
        }
        "cr3bp" => {
            let mu = *params
                .get("mu")
                .ok_or("missing required parameter 'mu'")?;
            if !mu.is_finite() || mu <= 0.0 || mu >= 1.0 {
                return Err("mu must be in the open interval (0, 1)".into());
            }
            Ok(Box::new(cr3bp::Cr3bp::new(mu)))
        }
        _ => Err(format!("unknown model id: '{model_id}'")),
    }
}
