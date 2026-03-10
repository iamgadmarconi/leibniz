use crate::coordinates::cr3bp::{crtbp_energy, energy_to_jacobi};
use crate::correctors::cr3bp_operator::{TARGET_JACOBI_INDEX, family_definition};
use crate::correctors::request::CorrectionRequest;
use crate::correctors::types::CorrectionSpec;
use crate::errors::{LeibnizError, LeibnizResult};

use super::types::{
    ContinuationDiagnosticsOptions, ContinuationParameterSelector, ContinuationPredictor,
    ContinuationSpec, Cr3bpPeriodicOrbitContinuationSpec, PseudoArclengthOptions,
};

const MAX_CONTINUATION_MEMBERS: usize = 10_000;
const MAX_RETRIES_PER_STEP: usize = 1_000;
const MAX_PALC_ATTEMPTS: usize = 128;

#[derive(Debug, Clone)]
pub enum ContinuationRequest {
    Cr3bpPeriodicOrbit(Cr3bpPeriodicOrbitContinuationRequest),
}

#[derive(Debug, Clone)]
pub struct Cr3bpPeriodicOrbitContinuationRequest {
    pub spec: Cr3bpPeriodicOrbitContinuationSpec,
    pub seed_request: crate::correctors::request::Cr3bpPeriodicOrbitCorrectionRequest,
    pub representation_dim: usize,
    pub parameter_indices: Option<Vec<usize>>,
    pub target_min: Vec<f64>,
    pub target_max: Vec<f64>,
    pub step: Vec<f64>,
    pub pseudo_arclength: Option<PseudoArclengthOptions>,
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
        let (representation_dim, parameter_indices, parameter_dim) =
            continuation_dimensions(&spec.parameter)?;
        let (target_min, target_max) = normalize_target(&spec.target, parameter_dim)?;
        let step = normalize_step(&spec.step, parameter_dim)?;
        let seed_request = match CorrectionRequest::from_spec(CorrectionSpec::Cr3bpPeriodicOrbit(
            spec.seed.clone(),
        ))? {
            CorrectionRequest::Cr3bpPeriodicOrbit(request) => request,
        };
        let pseudo_arclength = spec.pseudo_arclength;
        let request = Self {
            spec,
            seed_request,
            representation_dim,
            parameter_indices,
            target_min,
            target_max,
            step,
            pseudo_arclength,
        };
        request.validate()?;
        Ok(request)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        let (_, _, parameter_dim) = continuation_dimensions(&self.spec.parameter)?;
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
        validate_pseudo_arclength(self)?;
        Ok(())
    }

    pub fn parameter_values(&self, state: &[f64]) -> LeibnizResult<Vec<f64>> {
        if state.len() != 6 {
            return Err(LeibnizError::validation(
                "CR3BP continuation expects a 6D state representation",
            ));
        }
        Ok(match &self.spec.parameter {
            ContinuationParameterSelector::AllState => state.to_vec(),
            ContinuationParameterSelector::StateIndices(indices) => {
                indices.iter().map(|&index| state[index]).collect()
            }
            ContinuationParameterSelector::TargetJacobi => {
                let mut full = [0.0_f64; 6];
                full.copy_from_slice(state);
                vec![energy_to_jacobi(crtbp_energy(&full, self.spec.seed.mu))]
            }
        })
    }

    pub fn representation_from_state(&self, state: &[f64]) -> LeibnizResult<Vec<f64>> {
        if state.len() != 6 {
            return Err(LeibnizError::validation(
                "CR3BP continuation expects a 6D state representation",
            ));
        }
        let mut representation = state.to_vec();
        if matches!(
            self.spec.parameter,
            ContinuationParameterSelector::TargetJacobi
        ) {
            representation.extend(self.parameter_values(state)?);
        }
        Ok(representation)
    }

    pub fn state_from_prediction(&self, prediction: &[f64]) -> LeibnizResult<[f64; 6]> {
        if prediction.len() != self.representation_dim {
            return Err(LeibnizError::validation(
                "CR3BP continuation prediction dimension does not match the selected parameterization",
            ));
        }
        if prediction.len() < 6 {
            return Err(LeibnizError::validation(
                "CR3BP continuation predictions must include a 6D state",
            ));
        }
        let mut state = [0.0_f64; 6];
        state.copy_from_slice(&prediction[..6]);
        if state.iter().any(|value| !value.is_finite()) {
            return Err(LeibnizError::validation(
                "CR3BP continuation predictions must contain only finite values",
            ));
        }
        Ok(state)
    }

    pub fn correction_request_for_prediction(
        &self,
        prediction: &[f64],
    ) -> LeibnizResult<CorrectionRequest> {
        let state = self.state_from_prediction(prediction)?;
        let mut spec = self.spec.seed.clone();
        spec.initial_state = state;
        if matches!(
            self.spec.parameter,
            ContinuationParameterSelector::TargetJacobi
        ) {
            spec.target_jacobi = Some(*prediction.get(6).ok_or_else(|| {
                LeibnizError::validation(
                    "Jacobi continuation predictions must append target_jacobi",
                )
            })?);
        }
        Ok(CorrectionRequest::Cr3bpPeriodicOrbit(
            crate::correctors::request::Cr3bpPeriodicOrbitCorrectionRequest { spec },
        ))
    }

    pub fn palc_options(&self) -> LeibnizResult<PseudoArclengthOptions> {
        self.pseudo_arclength.ok_or_else(|| {
            LeibnizError::validation(
                "pseudo-arclength continuation requires pseudo_arclength options",
            )
        })
    }

    pub fn palc_active_indices(&self) -> LeibnizResult<Vec<usize>> {
        let family = family_definition(self.spec.seed.family, None);
        let mut indices = family.control_indices.clone();
        match &self.spec.parameter {
            ContinuationParameterSelector::StateIndices(parameter_indices) => {
                let index = *parameter_indices.first().ok_or_else(|| {
                    LeibnizError::validation(
                        "pseudo-arclength continuation requires exactly one state index",
                    )
                })?;
                if !indices.contains(&index) {
                    indices.push(index);
                }
            }
            ContinuationParameterSelector::TargetJacobi => {
                let jacobi_family = family_definition(self.spec.seed.family, Some(0.0));
                indices = jacobi_family.control_indices;
                indices.push(TARGET_JACOBI_INDEX);
            }
            ContinuationParameterSelector::AllState => {
                return Err(LeibnizError::validation(
                    "pseudo-arclength continuation does not support AllState for CR3BP",
                ));
            }
        }
        Ok(indices)
    }
}

fn continuation_dimensions(
    selector: &ContinuationParameterSelector,
) -> LeibnizResult<(usize, Option<Vec<usize>>, usize)> {
    match selector {
        ContinuationParameterSelector::AllState => Ok((6, None, 6)),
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
            let parameter_dim = unique.len();
            Ok((6, Some(unique), parameter_dim))
        }
        ContinuationParameterSelector::TargetJacobi => Ok((7, Some(vec![6]), 1)),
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

fn validate_pseudo_arclength(request: &Cr3bpPeriodicOrbitContinuationRequest) -> LeibnizResult<()> {
    match request.spec.predictor {
        ContinuationPredictor::PseudoArclength => {
            let options = request.palc_options()?;
            if !options.ds.is_finite() || options.ds <= 0.0 {
                return Err(LeibnizError::validation(
                    "pseudo_arclength.ds must be finite and > 0",
                ));
            }
            if !options.tol.is_finite() || options.tol <= 0.0 {
                return Err(LeibnizError::validation(
                    "pseudo_arclength.tol must be finite and > 0",
                ));
            }
            if !options.fd_step.is_finite() || options.fd_step <= 0.0 {
                return Err(LeibnizError::validation(
                    "pseudo_arclength.fd_step must be finite and > 0",
                ));
            }
            if options.max_attempts == 0 || options.max_attempts > MAX_PALC_ATTEMPTS {
                return Err(LeibnizError::validation(format!(
                    "pseudo_arclength.max_attempts must be in 1..={MAX_PALC_ATTEMPTS}"
                )));
            }
            match &request.spec.parameter {
                ContinuationParameterSelector::StateIndices(indices) => {
                    if indices.len() != 1 {
                        return Err(LeibnizError::validation(
                            "pseudo-arclength continuation currently requires exactly one monitored state index",
                        ));
                    }
                    let family = family_definition(request.spec.seed.family, None);
                    if family.control_indices.contains(&indices[0]) {
                        return Err(LeibnizError::validation(
                            "pseudo-arclength continuation requires a monitored state index outside the CR3BP control set",
                        ));
                    }
                }
                ContinuationParameterSelector::TargetJacobi => {}
                ContinuationParameterSelector::AllState => {
                    return Err(LeibnizError::validation(
                        "pseudo-arclength continuation does not support AllState for CR3BP",
                    ));
                }
            }
            if request.palc_active_indices()?.len() < 3 {
                return Err(LeibnizError::validation(
                    "pseudo-arclength continuation requires at least three active CR3BP coordinates",
                ));
            }
        }
        _ => {
            if request.pseudo_arclength.is_some() {
                return Err(LeibnizError::validation(
                    "pseudo_arclength options may only be set when predictor is PseudoArclength",
                ));
            }
        }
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
            pseudo_arclength: None,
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

    #[test]
    fn supports_target_jacobi_parameterization() {
        let mut spec = sample_spec();
        spec.parameter = ContinuationParameterSelector::TargetJacobi;
        spec.target = [vec![3.11], vec![3.09]];
        spec.step = vec![-1.0e-3];
        let request = ContinuationRequest::from_spec(ContinuationSpec::Cr3bpPeriodicOrbit(spec))
            .expect("jacobi continuation request should validate");

        let ContinuationRequest::Cr3bpPeriodicOrbit(request) = request;
        assert_eq!(request.representation_dim, 7);
        assert_eq!(request.parameter_indices, Some(vec![6]));
        assert_eq!(request.target_min, vec![3.09]);
        assert_eq!(request.target_max, vec![3.11]);
        assert_eq!(request.step, vec![-1.0e-3]);

        let representation = request
            .representation_from_state(&[0.84, 0.0, 0.01, 0.0, 0.0, 0.0])
            .expect("representation should append jacobi");
        assert_eq!(representation.len(), 7);

        let correction = request
            .correction_request_for_prediction(&representation)
            .expect("prediction should convert into a correction request");
        let CorrectionRequest::Cr3bpPeriodicOrbit(correction) = correction;
        assert_eq!(
            correction.spec.target_jacobi,
            representation.get(6).copied()
        );
    }

    #[test]
    fn pseudo_arclength_derives_cr3bp_active_indices() {
        let mut spec = Cr3bpPeriodicOrbitContinuationSpec::pseudo_arclength(
            Cr3bpPeriodicOrbitCorrectionSpec::lyapunov(MU, [0.85, 0.0, 0.0, 0.0, -0.12, 0.0]),
            ContinuationParameterSelector::state_index(0),
            [0.84, 0.87],
            1.0e-3,
        );
        spec.step = vec![1.0e-3];
        let request = ContinuationRequest::from_spec(ContinuationSpec::Cr3bpPeriodicOrbit(spec))
            .expect("PALC request should validate");

        let ContinuationRequest::Cr3bpPeriodicOrbit(request) = request;
        assert_eq!(request.palc_active_indices().unwrap(), vec![4, 5, 0]);
    }

    #[test]
    fn pseudo_arclength_rejects_control_state_monitor() {
        let spec = Cr3bpPeriodicOrbitContinuationSpec::pseudo_arclength(
            Cr3bpPeriodicOrbitCorrectionSpec::halo(MU, [0.84, 0.0, 0.01, 0.0, 0.0, 0.0]),
            ContinuationParameterSelector::state_index(0),
            [0.83, 0.86],
            1.0e-3,
        );
        let err = ContinuationRequest::from_spec(ContinuationSpec::Cr3bpPeriodicOrbit(spec))
            .expect_err("halo PALC should reject monitored control indices");
        assert!(err.to_string().contains("outside the CR3BP control set"));
    }
}
