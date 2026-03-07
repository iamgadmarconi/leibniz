pub mod catalog;
pub mod context;
pub mod cr3bp;
pub mod n_body;
pub mod perturbations;
pub mod sampled;
pub mod two_body;

use std::collections::HashMap;

use crate::errors::LeibnizResult;
pub use catalog::{ModelDescriptor as ModelInfo, ModelFactory, ModelSpec};
pub use context::{
    Cr3bpScaling, DynamicsContext, PerturbationTransform, StateFrame, StateLayout, UnitSystem,
};
use perturbations::AccelTermSample;

pub trait DynamicsModel: Send {
    fn name(&self) -> &'static str;
    fn dim(&self) -> usize;
    fn rhs(&self, t: f64, y: &[f64], dy: &mut [f64]) -> LeibnizResult<()>;
    fn context(&self) -> DynamicsContext {
        DynamicsContext::arbitrary()
    }
}

pub trait AccelDiagnosticsProvider: DynamicsModel + Send {
    fn declare_accel_terms(&self, out: &mut Vec<String>) {
        out.push("base.total".to_string());
    }

    fn accel_terms(&self, t: f64, y: &[f64], out: &mut Vec<AccelTermSample>) {
        let dim = self.dim();
        if dim < 6 || y.len() < dim {
            return;
        }
        let mut dy = vec![0.0_f64; dim];
        if self.rhs(t, y, &mut dy).is_err() {
            return;
        }
        if dy[3].is_finite() && dy[4].is_finite() && dy[5].is_finite() {
            out.push(AccelTermSample::new("base.total", [dy[3], dy[4], dy[5]]));
        }
    }
}

pub trait PropagationDynamics: DynamicsModel + AccelDiagnosticsProvider {}

impl<T> PropagationDynamics for T where T: DynamicsModel + AccelDiagnosticsProvider {}

pub fn list_models() -> Vec<ModelInfo> {
    ModelFactory::descriptors()
}

/// Create a dynamics model from its ID and scalar parameters.
///
/// Models that require non-scalar data (e.g. `n_body`, which needs
/// pre-sampled body ephemeris arrays) cannot be constructed through this
/// factory; they are built directly via the Python bindings layer.
pub fn create_model(
    model_id: &str,
    params: &HashMap<String, f64>,
) -> Result<Box<dyn PropagationDynamics>, String> {
    let spec = ModelFactory::from_id_and_params(model_id, params).map_err(|err| err.to_string())?;
    ModelFactory::build(&spec).map_err(|err| err.to_string())
}
