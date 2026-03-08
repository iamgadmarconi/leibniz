use num_complex::Complex;

use crate::correctors::types::Cr3bpPeriodicOrbitCorrectionSpec;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ContinuationPredictor {
    Natural,
    Secant,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ContinuationParameterSelector {
    AllState,
    StateIndices(Vec<usize>),
}

impl ContinuationParameterSelector {
    pub fn state_index(index: usize) -> Self {
        Self::StateIndices(vec![index])
    }
}

#[derive(Debug, Clone, Copy)]
pub struct ContinuationDiagnosticsOptions {
    pub include_monodromy: bool,
    pub include_stability: bool,
    pub stability_tolerance: f64,
}

impl Default for ContinuationDiagnosticsOptions {
    fn default() -> Self {
        Self {
            include_monodromy: false,
            include_stability: false,
            stability_tolerance: 1.0e-6,
        }
    }
}

#[derive(Debug, Clone)]
pub struct ContinuationPointDiagnostics {
    pub monodromy: Option<[f64; 36]>,
    pub stability_indices: Option<[Complex<f64>; 3]>,
    pub eigenvalues: Option<[Complex<f64>; 6]>,
}

#[derive(Debug, Clone)]
pub struct Cr3bpPeriodicOrbitContinuationSpec {
    pub seed: Cr3bpPeriodicOrbitCorrectionSpec,
    pub parameter: ContinuationParameterSelector,
    pub predictor: ContinuationPredictor,
    pub target: [Vec<f64>; 2],
    pub step: Vec<f64>,
    pub max_members: usize,
    pub max_retries_per_step: usize,
    pub step_min: f64,
    pub step_max: f64,
    pub shrink_factor: f64,
    pub diagnostics: ContinuationDiagnosticsOptions,
}

impl Cr3bpPeriodicOrbitContinuationSpec {
    pub fn natural(
        seed: Cr3bpPeriodicOrbitCorrectionSpec,
        parameter: ContinuationParameterSelector,
        target: [f64; 2],
        step: f64,
    ) -> Self {
        Self {
            seed,
            parameter,
            predictor: ContinuationPredictor::Natural,
            target: [vec![target[0]], vec![target[1]]],
            step: vec![step],
            max_members: 100,
            max_retries_per_step: 50,
            step_min: 1.0e-10,
            step_max: 1.0,
            shrink_factor: 0.5,
            diagnostics: ContinuationDiagnosticsOptions::default(),
        }
    }

    pub fn secant(
        seed: Cr3bpPeriodicOrbitCorrectionSpec,
        parameter: ContinuationParameterSelector,
        target: [f64; 2],
        step: f64,
    ) -> Self {
        Self {
            predictor: ContinuationPredictor::Secant,
            ..Self::natural(seed, parameter, target, step)
        }
    }
}

#[derive(Debug, Clone)]
pub enum ContinuationSpec {
    Cr3bpPeriodicOrbit(Cr3bpPeriodicOrbitContinuationSpec),
}

#[derive(Debug, Clone)]
pub struct ContinuationPoint {
    pub corrected_state: Vec<f64>,
    pub event_state: Vec<f64>,
    pub event_time: f64,
    pub half_period: f64,
    pub full_period: f64,
    pub parameter_values: Vec<f64>,
    pub correction_delta_norm: f64,
    pub corrector_residual_norm: f64,
    pub iterations: usize,
    pub diagnostics: Option<ContinuationPointDiagnostics>,
}

#[derive(Debug, Clone)]
pub struct ContinuationResult {
    pub points: Vec<ContinuationPoint>,
    pub accepted_count: usize,
    pub rejected_count: usize,
    pub iterations: usize,
    pub success_rate: f64,
    pub final_step: Vec<f64>,
    pub terminated_by_failure: bool,
}
