use num_complex::Complex;

use crate::{
    dynamics::correctors::types::{CorrectionResult, Cr3bpPeriodicOrbitCorrectionSpec},
    runtime::errors::{LeibnizError, LeibnizResult},
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ContinuationPredictor {
    Natural,
    Secant,
    PseudoArclength,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ContinuationParameterSelector {
    AllState,
    StateIndices(Vec<usize>),
    TargetJacobi,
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

#[derive(Debug, Clone, Copy)]
pub struct PseudoArclengthOptions {
    pub ds: f64,
    pub max_attempts: usize,
    pub tol: f64,
    pub fd_step: f64,
}

impl Default for PseudoArclengthOptions {
    fn default() -> Self {
        Self {
            ds: 1.0e-3,
            max_attempts: 12,
            tol: 1.0e-10,
            fd_step: 1.0e-8,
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
    pub pseudo_arclength: Option<PseudoArclengthOptions>,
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
            pseudo_arclength: None,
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

    pub fn pseudo_arclength(
        seed: Cr3bpPeriodicOrbitCorrectionSpec,
        parameter: ContinuationParameterSelector,
        target: [f64; 2],
        ds: f64,
    ) -> Self {
        let mut spec = Self::natural(seed, parameter, target, ds);
        spec.predictor = ContinuationPredictor::PseudoArclength;
        spec.pseudo_arclength = Some(PseudoArclengthOptions {
            ds,
            ..PseudoArclengthOptions::default()
        });
        spec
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
    convergence: ContinuationPointConvergence,
}

impl ContinuationPoint {
    /// Build one accepted family member from a successful corrector result.
    ///
    /// `CorrectionResult` is emitted only after the active corrector satisfies
    /// its convergence criterion. Keeping construction behind this function
    /// makes that outcome an invariant of `ContinuationPoint`; callers do not
    /// reclassify convergence from unrelated predictor-distance telemetry.
    pub(crate) fn from_converged_correction(
        correction: &CorrectionResult,
        parameter_values: Vec<f64>,
        correction_delta_norm: f64,
        diagnostics: Option<ContinuationPointDiagnostics>,
    ) -> LeibnizResult<Self> {
        validate_exact_state_dimension(
            &correction.corrected_state,
            "continuation corrected state",
        )?;
        validate_exact_state_dimension(&correction.event_state, "continuation event state")?;
        validate_finite_values(&correction.corrected_state, "continuation corrected state")?;
        validate_finite_values(&correction.event_state, "continuation event state")?;
        if !correction.event_time.is_finite() || correction.event_time <= 0.0 {
            return Err(LeibnizError::validation(
                "continuation event time must be finite and positive",
            ));
        }
        if !correction.half_period.is_finite() || correction.half_period <= 0.0 {
            return Err(LeibnizError::validation(
                "continuation half period must be finite and positive",
            ));
        }
        let full_period = 2.0 * correction.half_period;
        if !full_period.is_finite() {
            return Err(LeibnizError::validation(
                "continuation full period must be finite",
            ));
        }
        if parameter_values.is_empty() {
            return Err(LeibnizError::validation(
                "continuation parameter values must not be empty",
            ));
        }
        validate_finite_values(&parameter_values, "continuation parameter values")?;
        validate_nonnegative_finite_norm(correction_delta_norm, "continuation correction delta")?;
        validate_nonnegative_finite_norm(
            correction.residual_norm,
            "continuation corrector residual",
        )?;
        if let Some(diagnostics) = diagnostics.as_ref() {
            validate_finite_diagnostics(diagnostics)?;
        }

        Ok(Self {
            corrected_state: correction.corrected_state.clone(),
            event_state: correction.event_state.clone(),
            event_time: correction.event_time,
            half_period: correction.half_period,
            full_period,
            parameter_values,
            correction_delta_norm,
            corrector_residual_norm: correction.residual_norm,
            iterations: correction.iterations,
            diagnostics,
            convergence: ContinuationPointConvergence::CorrectorConverged,
        })
    }

    /// Authoritative convergence outcome carried by this accepted member.
    pub const fn convergence(&self) -> ContinuationPointConvergence {
        self.convergence
    }
}

/// Stable convergence vocabulary for an accepted continuation member.
///
/// A non-converged corrector attempt is rejected and therefore cannot become a
/// `ContinuationPoint`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ContinuationPointConvergence {
    CorrectorConverged,
}

impl ContinuationPointConvergence {
    /// Stable transport spelling independent of Rust enum names.
    pub const fn stable_tag(self) -> &'static str {
        match self {
            Self::CorrectorConverged => "corrector_converged",
        }
    }
}

/// Why a continuation run stopped.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ContinuationTermination {
    TargetReached,
    MemberBudgetExhausted,
    CorrectorFailure,
}

impl ContinuationTermination {
    /// Stable transport spelling independent of Rust enum names.
    pub const fn stable_tag(self) -> &'static str {
        match self {
            Self::TargetReached => "target_reached",
            Self::MemberBudgetExhausted => "member_budget_exhausted",
            Self::CorrectorFailure => "corrector_failure",
        }
    }
}

#[derive(Debug, Clone)]
pub struct ContinuationResult {
    pub points: Vec<ContinuationPoint>,
    pub accepted_count: usize,
    pub rejected_count: usize,
    pub iterations: usize,
    pub success_rate: f64,
    pub final_step: Vec<f64>,
    termination: ContinuationTermination,
}

impl ContinuationResult {
    /// Authoritative reason this run stopped.
    pub const fn termination(&self) -> ContinuationTermination {
        self.termination
    }

    /// Construct a result whose counts and success rate cannot drift from the
    /// accepted member collection.
    pub(crate) fn new(
        points: Vec<ContinuationPoint>,
        rejected_count: usize,
        iterations: usize,
        final_step: Vec<f64>,
        termination: ContinuationTermination,
    ) -> LeibnizResult<Self> {
        if points.is_empty() {
            return Err(LeibnizError::validation(
                "continuation results require at least one accepted seed member",
            ));
        }
        if final_step.is_empty() || final_step.iter().any(|value| !value.is_finite()) {
            return Err(LeibnizError::validation(
                "continuation final step must be non-empty and finite",
            ));
        }
        let accepted_count = points.len();
        let attempted_count = accepted_count.checked_add(rejected_count).ok_or_else(|| {
            LeibnizError::validation("continuation accepted/rejected count overflow")
        })?;

        Ok(Self {
            points,
            accepted_count,
            rejected_count,
            iterations,
            success_rate: accepted_count as f64 / attempted_count as f64,
            final_step,
            termination,
        })
    }
}

fn validate_nonnegative_finite_norm(value: f64, label: &str) -> LeibnizResult<()> {
    if !value.is_finite() || value < 0.0 {
        return Err(LeibnizError::validation(format!(
            "{label} norm must be finite and non-negative"
        )));
    }
    Ok(())
}

fn validate_exact_state_dimension(values: &[f64], label: &str) -> LeibnizResult<()> {
    const CR3BP_STATE_DIM: usize = 6;
    if values.len() != CR3BP_STATE_DIM {
        return Err(LeibnizError::dimension_mismatch(
            label,
            CR3BP_STATE_DIM,
            values.len(),
        ));
    }
    Ok(())
}

fn validate_finite_values(values: &[f64], label: &str) -> LeibnizResult<()> {
    if values.iter().any(|value| !value.is_finite()) {
        return Err(LeibnizError::validation(format!(
            "{label} must contain only finite values"
        )));
    }
    Ok(())
}

fn validate_finite_diagnostics(diagnostics: &ContinuationPointDiagnostics) -> LeibnizResult<()> {
    if diagnostics
        .monodromy
        .is_some_and(|values| values.iter().any(|value| !value.is_finite()))
    {
        return Err(LeibnizError::validation(
            "continuation monodromy diagnostics must be finite",
        ));
    }
    if diagnostics.stability_indices.is_some_and(|values| {
        values
            .iter()
            .any(|value| !value.re.is_finite() || !value.im.is_finite())
    }) {
        return Err(LeibnizError::validation(
            "continuation stability diagnostics must be finite",
        ));
    }
    if diagnostics.eigenvalues.is_some_and(|values| {
        values
            .iter()
            .any(|value| !value.re.is_finite() || !value.im.is_finite())
    }) {
        return Err(LeibnizError::validation(
            "continuation eigenvalue diagnostics must be finite",
        ));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn correction(residual_norm: f64) -> CorrectionResult {
        CorrectionResult {
            corrected_state: vec![1.0; 6],
            event_state: vec![2.0; 6],
            event_time: 1.0,
            half_period: 1.0,
            iterations: 3,
            residual_norm,
            residual: vec![residual_norm],
        }
    }

    fn diagnostics() -> ContinuationPointDiagnostics {
        ContinuationPointDiagnostics {
            monodromy: Some([1.0; 36]),
            stability_indices: Some([Complex::new(1.0, 0.5); 3]),
            eigenvalues: Some([Complex::new(0.5, -0.25); 6]),
        }
    }

    fn assert_rejected(
        correction: CorrectionResult,
        parameter_values: Vec<f64>,
        correction_delta_norm: f64,
        diagnostics: Option<ContinuationPointDiagnostics>,
        expected: &str,
    ) {
        let error = ContinuationPoint::from_converged_correction(
            &correction,
            parameter_values,
            correction_delta_norm,
            diagnostics,
        )
        .expect_err("malformed accepted-member data must be rejected");
        assert!(error.to_string().contains(expected), "{error}");
    }

    #[test]
    fn accepted_continuation_points_preserve_corrector_convergence_without_delta_vs_residual_heuristic()
     {
        let point = ContinuationPoint::from_converged_correction(
            &correction(1.0e-12),
            vec![0.5],
            10.0,
            None,
        )
        .expect("a successful corrector result remains authoritative");

        assert_eq!(
            point.convergence(),
            ContinuationPointConvergence::CorrectorConverged
        );
        assert_eq!(point.convergence().stable_tag(), "corrector_converged");
        assert!(point.correction_delta_norm > point.corrector_residual_norm);

        let mut malformed = correction(1.0e-12);
        malformed.corrected_state.pop();
        assert_rejected(malformed, vec![0.5], 0.0, None, "corrected state");

        let mut malformed = correction(1.0e-12);
        malformed.event_state.push(0.0);
        assert_rejected(malformed, vec![0.5], 0.0, None, "event state");

        let mut malformed = correction(1.0e-12);
        malformed.corrected_state[0] = f64::NAN;
        assert_rejected(malformed, vec![0.5], 0.0, None, "corrected state");

        let mut malformed = correction(1.0e-12);
        malformed.event_state[0] = f64::INFINITY;
        assert_rejected(malformed, vec![0.5], 0.0, None, "event state");

        let mut malformed = correction(1.0e-12);
        malformed.event_time = f64::NAN;
        assert_rejected(malformed, vec![0.5], 0.0, None, "event time");

        for event_time in [0.0, -1.0] {
            let mut malformed = correction(1.0e-12);
            malformed.event_time = event_time;
            assert_rejected(malformed, vec![0.5], 0.0, None, "event time");
        }

        let mut malformed = correction(1.0e-12);
        malformed.half_period = 0.0;
        assert_rejected(malformed, vec![0.5], 0.0, None, "half period");

        let mut malformed = correction(1.0e-12);
        malformed.half_period = f64::NAN;
        assert_rejected(malformed, vec![0.5], 0.0, None, "half period");

        let mut malformed = correction(1.0e-12);
        malformed.half_period = f64::MAX;
        assert_rejected(malformed, vec![0.5], 0.0, None, "full period");

        assert_rejected(
            correction(1.0e-12),
            Vec::new(),
            0.0,
            None,
            "parameter values",
        );
        assert_rejected(
            correction(1.0e-12),
            vec![f64::NAN],
            0.0,
            None,
            "parameter values",
        );
        assert_rejected(
            correction(1.0e-12),
            vec![0.5],
            f64::INFINITY,
            None,
            "correction delta",
        );
        assert_rejected(correction(-1.0), vec![0.5], 0.0, None, "corrector residual");

        let mut malformed = diagnostics();
        malformed.monodromy.as_mut().unwrap()[0] = f64::NAN;
        assert_rejected(
            correction(1.0e-12),
            vec![0.5],
            0.0,
            Some(malformed),
            "monodromy",
        );

        let mut malformed = diagnostics();
        malformed.stability_indices.as_mut().unwrap()[0].im = f64::INFINITY;
        assert_rejected(
            correction(1.0e-12),
            vec![0.5],
            0.0,
            Some(malformed),
            "stability",
        );

        let mut malformed = diagnostics();
        malformed.eigenvalues.as_mut().unwrap()[0].re = f64::NAN;
        assert_rejected(
            correction(1.0e-12),
            vec![0.5],
            0.0,
            Some(malformed),
            "eigenvalue",
        );
    }

    #[test]
    fn accepted_continuation_points_reject_nonfinite_or_negative_norm_telemetry() {
        for delta in [f64::NAN, f64::INFINITY, -1.0] {
            let error = ContinuationPoint::from_converged_correction(
                &correction(1.0e-12),
                vec![0.5],
                delta,
                None,
            )
            .expect_err("invalid correction delta telemetry must fail");
            assert!(error.to_string().contains("correction delta"));
        }

        for residual in [f64::NAN, f64::INFINITY, -1.0] {
            let error = ContinuationPoint::from_converged_correction(
                &correction(residual),
                vec![0.5],
                0.0,
                None,
            )
            .expect_err("invalid residual telemetry must fail");
            assert!(error.to_string().contains("corrector residual"));
        }
    }

    #[test]
    fn continuation_termination_uses_complete_stable_vocabulary() {
        assert_eq!(
            ContinuationTermination::TargetReached.stable_tag(),
            "target_reached"
        );
        assert_eq!(
            ContinuationTermination::MemberBudgetExhausted.stable_tag(),
            "member_budget_exhausted"
        );
        assert_eq!(
            ContinuationTermination::CorrectorFailure.stable_tag(),
            "corrector_failure"
        );
    }
}
