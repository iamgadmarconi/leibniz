use crate::correctors::request::CorrectionRequest;
use crate::correctors::types::CorrectionSpec;
use crate::errors::{LeibnizError, LeibnizResult};

use super::types::{
    ContinuationDiagnosticsOptions, ContinuationParameterSelector, ContinuationSpec,
    Cr3bpPeriodicOrbitContinuationSpec,
};

const MAX_CONTINUATION_MEMBERS: usize = 10_000;
const MAX_RETRIES_PER_STEP: usize = 1_000;

#[derive(Debug, Clone)]
pub enum ContinuationRequest {
    Cr3bpPeriodicOrbit(Cr3bpPeriodicOrbitContinuationRequest),
}

#[derive(Debug, Clone)]
pub struct Cr3bpPeriodicOrbitContinuationRequest {
    pub spec: Cr3bpPeriodicOrbitContinuationSpec,
    pub seed_request: crate::correctors::request::Cr3bpPeriodicOrbitCorrectionRequest,
    pub parameter_indices: Option<Vec<usize>>,
    pub target_min: Vec<f64>,
    pub target_max: Vec<f64>,
    pub step: Vec<f64>,
}

impl ContinuationRequest {
    pub fn from_spec(spec: ContinuationSpec) -> LeibnizResult<Self> {
        let request = match spec {
            ContinuationSpec::Cr3bpPeriodicOrbit(spec) => {
                Self::Cr3bpPeriodicOrbit(Cr3bpPeriodicOrbitContinuationRequest::from_spec(spec)?)
            }
        };
        request.validate()?;
        Ok(request)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        match self {
            Self::Cr3bpPeriodicOrbit(request) => request.validate(),
        }
    }
}

impl Cr3bpPeriodicOrbitContinuationRequest {
    pub fn from_spec(spec: Cr3bpPeriodicOrbitContinuationSpec) -> LeibnizResult<Self> {
        let parameter_indices = normalize_parameter_indices(&spec.parameter)?;
        let parameter_dim = parameter_indices.as_ref().map_or(6, Vec::len);
        let (target_min, target_max) = normalize_target(&spec.target, parameter_dim)?;
        let step = normalize_step(&spec.step, parameter_dim)?;
        let seed_request = match CorrectionRequest::from_spec(CorrectionSpec::Cr3bpPeriodicOrbit(
            spec.seed.clone(),
        ))? {
            CorrectionRequest::Cr3bpPeriodicOrbit(request) => request,
        };
        let request = Self {
            spec,
            seed_request,
            parameter_indices,
            target_min,
            target_max,
            step,
        };
        request.validate()?;
        Ok(request)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        let parameter_dim = self.parameter_indices.as_ref().map_or(6, Vec::len);
        if parameter_dim == 0 {
            return Err(LeibnizError::validation(
                "continuation parameter selection must contain at least one index",
            ));
        }
        if self.spec.max_members == 0 || self.spec.max_members > MAX_CONTINUATION_MEMBERS {
            return Err(LeibnizError::validation(format!(
                "max_members must be in 1..={MAX_CONTINUATION_MEMBERS}"
            )));
        }
        if self.spec.max_retries_per_step > MAX_RETRIES_PER_STEP {
            return Err(LeibnizError::validation(format!(
                "max_retries_per_step must be in 0..={MAX_RETRIES_PER_STEP}"
            )));
        }
        if !self.spec.step_min.is_finite() || self.spec.step_min <= 0.0 {
            return Err(LeibnizError::validation("step_min must be finite and > 0"));
        }
        if !self.spec.step_max.is_finite() || self.spec.step_max <= self.spec.step_min {
            return Err(LeibnizError::validation(
                "step_max must be finite and > step_min",
            ));
        }
        if !self.spec.shrink_factor.is_finite()
            || self.spec.shrink_factor <= 0.0
            || self.spec.shrink_factor >= 1.0
        {
            return Err(LeibnizError::validation(
                "shrink_factor must be finite and in (0, 1)",
            ));
        }
        validate_diagnostics(self.spec.diagnostics)?;
        if self.target_min.len() != parameter_dim || self.target_max.len() != parameter_dim {
            return Err(LeibnizError::validation(
                "normalized continuation target does not match parameter dimension",
            ));
        }
        if self.step.len() != parameter_dim {
            return Err(LeibnizError::validation(
                "normalized continuation step does not match parameter dimension",
            ));
        }
        for (&min_value, &max_value) in self.target_min.iter().zip(&self.target_max) {
            if !min_value.is_finite() || !max_value.is_finite() {
                return Err(LeibnizError::validation(
                    "continuation target bounds must contain only finite values",
                ));
            }
        }
        for &value in &self.step {
            if !value.is_finite() {
                return Err(LeibnizError::validation(
                    "continuation step must contain only finite values",
                ));
            }
            let magnitude = value.abs();
            if magnitude < self.spec.step_min || magnitude > self.spec.step_max {
                return Err(LeibnizError::validation(
                    "each continuation step magnitude must satisfy step_min <= |step| <= step_max",
                ));
            }
        }
        Ok(())
    }

    pub fn parameter_values(&self, state: &[f64]) -> LeibnizResult<Vec<f64>> {
        if state.len() != 6 {
            return Err(LeibnizError::validation(
                "CR3BP continuation expects a 6D state representation",
            ));
        }
        Ok(match &self.parameter_indices {
            Some(indices) => indices.iter().map(|&index| state[index]).collect(),
            None => state.to_vec(),
        })
    }

    pub fn state_from_prediction(&self, prediction: &[f64]) -> LeibnizResult<[f64; 6]> {
        if prediction.len() != 6 {
            return Err(LeibnizError::validation(
                "CR3BP continuation predictions must remain 6D states",
            ));
        }
        let mut state = [0.0_f64; 6];
        state.copy_from_slice(prediction);
        if state.iter().any(|value| !value.is_finite()) {
            return Err(LeibnizError::validation(
                "CR3BP continuation predictions must contain only finite values",
            ));
        }
        Ok(state)
    }

    pub fn correction_request_for_state(&self, state: [f64; 6]) -> CorrectionRequest {
        let mut spec = self.spec.seed.clone();
        spec.initial_state = state;
        CorrectionRequest::Cr3bpPeriodicOrbit(
            crate::correctors::request::Cr3bpPeriodicOrbitCorrectionRequest { spec },
        )
    }
}

fn normalize_parameter_indices(
    selector: &ContinuationParameterSelector,
) -> LeibnizResult<Option<Vec<usize>>> {
    match selector {
        ContinuationParameterSelector::AllState => Ok(None),
        ContinuationParameterSelector::StateIndices(indices) => {
            if indices.is_empty() {
                return Err(LeibnizError::validation(
                    "state index selection must not be empty",
                ));
            }
            let mut unique = Vec::with_capacity(indices.len());
            for &index in indices {
                if index >= 6 {
                    return Err(LeibnizError::validation(
                        "CR3BP continuation state indices must lie in 0..6",
                    ));
                }
                if unique.contains(&index) {
                    return Err(LeibnizError::validation(
                        "CR3BP continuation state indices must be unique",
                    ));
                }
                unique.push(index);
            }
            Ok(Some(unique))
        }
    }
}

fn normalize_target(
    target: &[Vec<f64>; 2],
    parameter_dim: usize,
) -> LeibnizResult<(Vec<f64>, Vec<f64>)> {
    if target[0].is_empty() || target[1].is_empty() {
        return Err(LeibnizError::validation(
            "continuation target bounds must not be empty",
        ));
    }
    if target[0].len() != target[1].len() {
        return Err(LeibnizError::validation(
            "continuation target bounds must have matching lengths",
        ));
    }
    if target[0].len() != parameter_dim {
        return Err(LeibnizError::validation(
            "continuation target bounds must match the parameter dimension",
        ));
    }

    let mut target_min = Vec::with_capacity(parameter_dim);
    let mut target_max = Vec::with_capacity(parameter_dim);
    for (&lhs, &rhs) in target[0].iter().zip(&target[1]) {
        target_min.push(lhs.min(rhs));
        target_max.push(lhs.max(rhs));
    }
    Ok((target_min, target_max))
}

fn normalize_step(step: &[f64], parameter_dim: usize) -> LeibnizResult<Vec<f64>> {
    if step.is_empty() {
        return Err(LeibnizError::validation(
            "continuation step must not be empty",
        ));
    }
    if step.len() == 1 && parameter_dim > 1 {
        return Ok(vec![step[0]; parameter_dim]);
    }
    if step.len() != parameter_dim {
        return Err(LeibnizError::validation(
            "continuation step must have length 1 or match the parameter dimension",
        ));
    }
    Ok(step.to_vec())
}

fn validate_diagnostics(options: ContinuationDiagnosticsOptions) -> LeibnizResult<()> {
    if (options.include_monodromy || options.include_stability)
        && (!options.stability_tolerance.is_finite() || options.stability_tolerance <= 0.0)
    {
        return Err(LeibnizError::validation(
            "diagnostics.stability_tolerance must be finite and > 0 when diagnostics are enabled",
        ));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::continuation::types::{
        ContinuationParameterSelector, ContinuationPredictor, ContinuationSpec,
        Cr3bpPeriodicOrbitContinuationSpec,
    };
    use crate::correctors::types::Cr3bpPeriodicOrbitCorrectionSpec;

    const MU: f64 = 0.012150585609624;

    fn sample_spec() -> Cr3bpPeriodicOrbitContinuationSpec {
        Cr3bpPeriodicOrbitContinuationSpec {
            seed: Cr3bpPeriodicOrbitCorrectionSpec::halo(MU, [0.84, 0.0, 0.01, 0.0, 0.0, 0.0]),
            parameter: ContinuationParameterSelector::StateIndices(vec![0, 2]),
            predictor: ContinuationPredictor::Natural,
            target: [vec![0.8, 0.0], vec![0.9, 0.2]],
            step: vec![1.0e-3],
            max_members: 5,
            max_retries_per_step: 3,
            step_min: 1.0e-4,
            step_max: 1.0e-1,
            shrink_factor: 0.5,
            diagnostics: ContinuationDiagnosticsOptions::default(),
        }
    }

    #[test]
    fn normalizes_step_and_target_bounds() {
        let mut spec = sample_spec();
        spec.target = [vec![0.9, 0.2], vec![0.8, 0.0]];
        let request = ContinuationRequest::from_spec(ContinuationSpec::Cr3bpPeriodicOrbit(spec))
            .expect("request should validate");

        let ContinuationRequest::Cr3bpPeriodicOrbit(request) = request;
        assert_eq!(request.target_min, vec![0.8, 0.0]);
        assert_eq!(request.target_max, vec![0.9, 0.2]);
        assert_eq!(request.step, vec![1.0e-3, 1.0e-3]);
    }

    #[test]
    fn rejects_duplicate_state_indices() {
        let mut spec = sample_spec();
        spec.parameter = ContinuationParameterSelector::StateIndices(vec![0, 0]);
        let err = ContinuationRequest::from_spec(ContinuationSpec::Cr3bpPeriodicOrbit(spec))
            .expect_err("duplicate indices should fail");
        assert!(err.to_string().contains("unique"));
    }
}
