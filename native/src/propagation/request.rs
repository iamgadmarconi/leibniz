use crate::dynamics::perturbations::factory::PerturbationConfig;
use crate::dynamics::{Cr3bpScaling, ModelSpec};
use crate::errors::{LeibnizError, LeibnizResult};
use crate::integrators::{IntegratorConfig, IntegratorMethod};

#[derive(Debug, Clone)]
pub struct SampledVectorProviderSpec {
    pub positions: Vec<f64>,
    pub times: Vec<f64>,
}

#[derive(Debug, Clone)]
pub struct SampledRotationProviderSpec {
    pub matrices: Vec<f64>,
    pub times: Vec<f64>,
}

#[derive(Debug, Clone, Default)]
pub struct ProviderBundleSpec {
    pub sun: Option<SampledVectorProviderSpec>,
    pub central_body: Option<SampledVectorProviderSpec>,
    pub rotation: Option<SampledRotationProviderSpec>,
}

#[derive(Debug, Clone, Copy)]
pub struct DiagnosticsOptions {
    pub return_accel_diagnostics: bool,
    pub max_points: usize,
}

impl Default for DiagnosticsOptions {
    fn default() -> Self {
        Self {
            return_accel_diagnostics: false,
            max_points: 4000,
        }
    }
}

#[derive(Debug, Clone)]
pub struct PropagationRequest {
    pub model: ModelSpec,
    pub y0: Vec<f64>,
    pub t_eval: Vec<f64>,
    pub integrator: IntegratorConfig,
    pub perturbations: Vec<PerturbationConfig>,
    pub providers: ProviderBundleSpec,
    pub diagnostics: DiagnosticsOptions,
}

impl PropagationRequest {
    pub fn validate(&self) -> LeibnizResult<()> {
        if self.y0.is_empty() {
            return Err(LeibnizError::ValueError("y0 must be non-empty".into()));
        }
        if self.y0.iter().any(|v| !v.is_finite()) {
            return Err(LeibnizError::ValueError(
                "y0 must contain only finite values".into(),
            ));
        }
        if self.t_eval.len() < 2 {
            return Err(LeibnizError::ValueError(
                "t_eval must have at least two entries".into(),
            ));
        }
        for window in self.t_eval.windows(2) {
            if !window[0].is_finite() || !window[1].is_finite() || window[1] <= window[0] {
                return Err(LeibnizError::ValueError(
                    "t_eval must be strictly increasing (forward integration only)".into(),
                ));
            }
        }
        if matches!(self.integrator.method, IntegratorMethod::Fixed)
            && !matches!(self.integrator.order, 4 | 6 | 8)
        {
            return Err(LeibnizError::ValueError("order must be 4, 6, or 8".into()));
        }
        Ok(())
    }

    pub fn cr3bp_scaling(&self) -> Option<Cr3bpScaling> {
        match &self.model {
            ModelSpec::Cr3bp { scaling, .. } => *scaling,
            _ => None,
        }
    }
}
