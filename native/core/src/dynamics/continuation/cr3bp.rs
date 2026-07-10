use super::{
    diagnostics::compute_cr3bp_diagnostics,
    palc::{PalcProblem, run_palc},
    predictor::{
        SecantSupport, StepProposal, accept_step, natural_predict, reject_step, secant_predict,
        seed_secant_tangent,
    },
    request::Cr3bpPeriodicOrbitContinuationRequest,
    types::{
        ContinuationPoint, ContinuationPredictor, ContinuationResult, ContinuationTermination,
    },
};
use crate::{
    dynamics::correctors::{
        cr3bp_operator::Cr3bpPeriodicOrbitOperator, request::CorrectionRequest,
        service::CorrectionService, types::CorrectionResult,
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

pub(crate) fn trace_periodic_orbit_family(
    request: &Cr3bpPeriodicOrbitContinuationRequest,
) -> LeibnizResult<ContinuationResult> {
    match request.spec.predictor {
        ContinuationPredictor::PseudoArclength => {
            let problem = Cr3bpPalcProblem::new(request)?;
            run_palc(&problem, &request.step)
        }
        ContinuationPredictor::Natural | ContinuationPredictor::Secant => {
            let seed_result = CorrectionService::run(CorrectionRequest::Cr3bpPeriodicOrbit(
                request.seed_request.clone(),
            ))?;
            run_backend_loop(
                request,
                seed_result,
                |prediction| {
                    CorrectionService::run(request.correction_request_for_prediction(prediction)?)
                },
                |result, correction_delta_norm| build_point(request, result, correction_delta_norm),
            )
        }
    }
}

/// Phases of the natural/secant continuation loop.
///
/// Each variant captures exactly the data produced by the previous phase and
/// consumed by the next, making the predict-correct-evaluate cycle explicit.
#[derive(Debug)]
enum ContinuationPhase {
    /// Predict the next candidate using the current predictor strategy.
    Predict,
    /// Apply Newton correction to the predicted candidate.
    Correct { proposal: StepProposal },
    /// Evaluate the correction outcome: accept or reject, then advance or retry.
    Evaluate {
        proposal: StepProposal,
        outcome: Result<CorrectionResult, ()>,
    },
    /// Continuation complete with its authoritative termination outcome.
    Done(ContinuationTermination),
}

fn run_backend_loop<Corrector, Builder>(
    request: &Cr3bpPeriodicOrbitContinuationRequest,
    seed_result: CorrectionResult,
    mut corrector: Corrector,
    mut build_point: Builder,
) -> LeibnizResult<ContinuationResult>
where
    Corrector: FnMut(&[f64]) -> LeibnizResult<CorrectionResult>,
    Builder: FnMut(&CorrectionResult, f64) -> LeibnizResult<ContinuationPoint>,
{
    let mut points = vec![build_point(&seed_result, 0.0)?];
    let mut family = vec![request.representation_from_state(&seed_result.corrected_state)?];
    let mut step = request.step.clone();
    let mut rejected_count = 0usize;
    let mut iterations = 0usize;
    let mut attempt = 0usize;
    let mut secant_support = match request.spec.predictor {
        ContinuationPredictor::Secant => {
            let mut support = SecantSupport::default();
            support.seed(seed_secant_tangent(
                &family[0],
                &step,
                request.parameter_indices.as_deref(),
            )?);
            Some(support)
        }
        ContinuationPredictor::Natural | ContinuationPredictor::PseudoArclength => None,
    };

    // Helper: produce a step proposal from the last family member using the
    // active predictor strategy (natural or secant).  Extracted to avoid
    // duplicating the predictor dispatch between the Predict phase and the
    // retry path inside Evaluate.
    let make_proposal = |family: &[Vec<f64>],
                         step: &[f64],
                         secant_support: &Option<SecantSupport>|
     -> LeibnizResult<StepProposal> {
        let last = family.last().ok_or_else(|| {
            crate::runtime::errors::LeibnizError::Runtime(
                "continuation family unexpectedly empty".into(),
            )
        })?;
        match request.spec.predictor {
            ContinuationPredictor::Natural => {
                natural_predict(last, step, request.parameter_indices.as_deref())
            }
            ContinuationPredictor::Secant => Ok(secant_predict(
                last,
                step,
                secant_support.as_ref().and_then(SecantSupport::tangent),
            )),
            ContinuationPredictor::PseudoArclength => {
                unreachable!("pseudo-arclength continuation bypasses the legacy predictor loop")
            }
        }
    };

    let mut phase = ContinuationPhase::Predict;
    let termination = loop {
        phase = match phase {
            ContinuationPhase::Predict => {
                if points.len() >= request.spec.max_members {
                    ContinuationPhase::Done(ContinuationTermination::MemberBudgetExhausted)
                } else {
                    attempt = 0;
                    let proposal = make_proposal(&family, &step, &secant_support)?;
                    ContinuationPhase::Correct { proposal }
                }
            }

            ContinuationPhase::Correct { proposal } => {
                iterations += 1;
                let outcome = corrector(&proposal.prediction).map_err(|_| ());
                ContinuationPhase::Evaluate { proposal, outcome }
            }

            ContinuationPhase::Evaluate { proposal, outcome } => match outcome {
                Ok(corrected) => {
                    let corrected_representation =
                        request.representation_from_state(&corrected.corrected_state)?;
                    let correction_delta_norm =
                        l2_norm_difference(&corrected_representation, &proposal.prediction);
                    let point = build_point(&corrected, correction_delta_norm)?;
                    let corrected_state = corrected.corrected_state.clone();

                    family.push(corrected_representation);
                    points.push(point);

                    if let Some(support) = secant_support.as_mut() {
                        let prev = &family[family.len() - 2];
                        let curr = &family[family.len() - 1];
                        support.on_accept(prev, curr);
                    }

                    step = accept_step(
                        &step,
                        &proposal,
                        request.spec.step_min,
                        request.spec.step_max,
                    );

                    let parameter_values = request.parameter_values(&corrected_state)?;
                    let target_reached = outside_target_bounds(
                        &parameter_values,
                        &request.target_min,
                        &request.target_max,
                    );
                    if target_reached {
                        ContinuationPhase::Done(ContinuationTermination::TargetReached)
                    } else {
                        ContinuationPhase::Predict
                    }
                }
                Err(()) => {
                    rejected_count += 1;
                    attempt += 1;
                    step = reject_step(
                        &step,
                        request.spec.shrink_factor,
                        request.spec.step_min,
                        request.spec.step_max,
                    );
                    if attempt > request.spec.max_retries_per_step {
                        ContinuationPhase::Done(ContinuationTermination::CorrectorFailure)
                    } else {
                        // Retry: re-predict with the shrunk step from the same family point.
                        let proposal = make_proposal(&family, &step, &secant_support)?;
                        ContinuationPhase::Correct { proposal }
                    }
                }
            },

            ContinuationPhase::Done(termination) => break termination,
        };
    };

    ContinuationResult::new(points, rejected_count, iterations, step, termination)
}

fn build_point(
    request: &Cr3bpPeriodicOrbitContinuationRequest,
    correction: &CorrectionResult,
    correction_delta_norm: f64,
) -> LeibnizResult<ContinuationPoint> {
    let state: [f64; 6] = correction
        .corrected_state
        .as_slice()
        .try_into()
        .map_err(|_| {
            LeibnizError::dimension_mismatch(
                "continuation corrected state",
                6,
                correction.corrected_state.len(),
            )
        })?;
    let parameter_values = request.parameter_values(&correction.corrected_state)?;
    let diagnostics = compute_cr3bp_diagnostics(
        &state,
        2.0 * correction.half_period,
        request.spec.seed.mu,
        request.spec.diagnostics,
    )?;

    ContinuationPoint::from_converged_correction(
        correction,
        parameter_values,
        correction_delta_norm,
        diagnostics,
    )
}

fn outside_target_bounds(values: &[f64], target_min: &[f64], target_max: &[f64]) -> bool {
    values
        .iter()
        .zip(target_min.iter().zip(target_max))
        .any(|(&value, (&min_value, &max_value))| value < min_value || value > max_value)
}

fn l2_norm_difference(lhs: &[f64], rhs: &[f64]) -> f64 {
    lhs.iter()
        .zip(rhs)
        .map(|(&left, &right)| {
            let diff = left - right;
            diff * diff
        })
        .sum::<f64>()
        .sqrt()
}

struct Cr3bpPalcProblem<'a> {
    request: &'a Cr3bpPeriodicOrbitContinuationRequest,
    shared: Cr3bpPeriodicOrbitOperator,
    active_indices: Vec<usize>,
    palc_options: super::types::PseudoArclengthOptions,
}

impl<'a> Cr3bpPalcProblem<'a> {
    fn new(request: &'a Cr3bpPeriodicOrbitContinuationRequest) -> LeibnizResult<Self> {
        Ok(Self {
            request,
            shared: Cr3bpPeriodicOrbitOperator::new(&request.seed_request)?,
            active_indices: request.palc_active_indices()?,
            // Validate and cache the pseudo-arclength options once at construction so
            // the (infallible) `palc_options` trait method and the Jacobian hot path
            // carry a validated invariant rather than re-deriving a fallible value.
            palc_options: request.palc_options()?,
        })
    }
}

impl PalcProblem for Cr3bpPalcProblem<'_> {
    type Correction = CorrectionResult;

    fn correct_seed(&self) -> LeibnizResult<Self::Correction> {
        CorrectionService::run(CorrectionRequest::Cr3bpPeriodicOrbit(
            self.request.seed_request.clone(),
        ))
    }

    fn correct_bootstrap(&self, prediction: &[f64]) -> LeibnizResult<Self::Correction> {
        CorrectionService::run(self.request.correction_request_for_prediction(prediction)?)
    }

    fn correction_from_representation(
        &self,
        representation: &[f64],
        iterations: usize,
        residual: Vec<f64>,
        residual_norm: f64,
    ) -> LeibnizResult<Self::Correction> {
        let state = self.request.state_from_prediction(representation)?;
        self.shared
            .build_result_for_state(&state, iterations, residual, residual_norm)
    }

    fn representation_from_correction(
        &self,
        correction: &Self::Correction,
    ) -> LeibnizResult<Vec<f64>> {
        self.request
            .representation_from_state(&correction.corrected_state)
    }

    fn build_point(
        &self,
        correction: &Self::Correction,
        correction_delta_norm: f64,
    ) -> LeibnizResult<ContinuationPoint> {
        build_point(self.request, correction, correction_delta_norm)
    }

    fn bootstrap_prediction(
        &self,
        last_representation: &[f64],
        step: f64,
    ) -> LeibnizResult<Vec<f64>> {
        Ok(natural_predict(
            last_representation,
            &[step],
            self.request.parameter_indices.as_deref(),
        )?
        .prediction)
    }

    fn active_indices(&self) -> &[usize] {
        &self.active_indices
    }

    fn residual(&self, representation: &[f64]) -> LeibnizResult<Vec<f64>> {
        self.shared.residual_for_representation(representation)
    }

    fn jacobian(
        &self,
        representation: &[f64],
    ) -> LeibnizResult<crate::dynamics::correctors::operators::DenseJacobian> {
        self.shared.finite_difference_jacobian_for_representation(
            representation,
            &self.active_indices,
            self.palc_options.fd_step,
        )
    }

    fn parameter_values(&self, representation: &[f64]) -> LeibnizResult<Vec<f64>> {
        let state = self.request.state_from_prediction(representation)?;
        self.request.parameter_values(&state)
    }

    fn target_bounds(&self) -> (&[f64], &[f64]) {
        (&self.request.target_min, &self.request.target_max)
    }

    fn max_members(&self) -> usize {
        self.request.spec.max_members
    }

    fn max_retries_per_step(&self) -> usize {
        self.request.spec.max_retries_per_step
    }

    fn step_min(&self) -> f64 {
        self.request.spec.step_min
    }

    fn step_max(&self) -> f64 {
        self.request.spec.step_max
    }

    fn shrink_factor(&self) -> f64 {
        self.request.spec.shrink_factor
    }

    fn palc_options(&self) -> super::types::PseudoArclengthOptions {
        // `palc_options` is validated once in `Cr3bpPalcProblem::new`; the cached value
        // is a validated invariant carried by the type, so no fallible path remains.
        self.palc_options
    }

    fn max_delta(&self) -> Option<f64> {
        self.request.spec.seed.convergence.max_delta
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        dynamics::{
            continuation::{
                request::ContinuationRequest,
                service::ContinuationService,
                types::{
                    ContinuationDiagnosticsOptions, ContinuationParameterSelector,
                    ContinuationPredictor, ContinuationSpec, Cr3bpPeriodicOrbitContinuationSpec,
                },
            },
            correctors::types::{CorrectionResult, Cr3bpPeriodicOrbitCorrectionSpec},
            cr3bp::{
                Cr3bpLibrationPointId, Cr3bpPeriodicOrbitFamily, Cr3bpZenith,
                OrbitFamilySeedRequest, families::corrected_initial_condition,
            },
        },
        runtime::{errors::LeibnizError, validation::Validatable},
    };

    const MU: f64 = 0.012150585609624;
    const EARTH_MOON_L1_X: f64 = 0.8369151258197125;

    fn mock_result(x: f64) -> CorrectionResult {
        CorrectionResult {
            corrected_state: vec![x, 0.0, 0.0, 0.0, 0.0, 0.0],
            event_state: vec![x, 0.0, 0.0, 0.0, 0.0, 0.0],
            event_time: 1.0,
            half_period: 1.0,
            iterations: 2,
            residual_norm: 1.0e-12,
            residual: vec![0.0, 0.0],
        }
    }

    fn mock_point(
        request: &Cr3bpPeriodicOrbitContinuationRequest,
        correction: &CorrectionResult,
        correction_delta_norm: f64,
    ) -> LeibnizResult<ContinuationPoint> {
        ContinuationPoint::from_converged_correction(
            correction,
            request.parameter_values(&correction.corrected_state)?,
            correction_delta_norm,
            None,
        )
    }

    fn test_request(
        predictor: ContinuationPredictor,
        target: [f64; 2],
        step: f64,
        max_members: usize,
        max_retries_per_step: usize,
    ) -> Cr3bpPeriodicOrbitContinuationRequest {
        let mut spec = Cr3bpPeriodicOrbitContinuationSpec::natural(
            Cr3bpPeriodicOrbitCorrectionSpec::halo(MU, [EARTH_MOON_L1_X, 0.0, 0.01, 0.0, 0.0, 0.0]),
            ContinuationParameterSelector::state_index(0),
            target,
            step,
        );
        spec.predictor = predictor;
        spec.max_members = max_members;
        spec.max_retries_per_step = max_retries_per_step;
        spec.step_min = 1.0e-3;
        spec.step_max = 0.5;
        spec.diagnostics = ContinuationDiagnosticsOptions::default();

        let request = ContinuationRequest::from_spec(ContinuationSpec::Cr3bpPeriodicOrbit(spec))
            .expect("test continuation request should validate");
        let ContinuationRequest::Cr3bpPeriodicOrbit(request) = request;
        request
    }

    #[test]
    fn backend_loop_accepts_seed_and_stops_after_crossing_target() {
        let request = test_request(ContinuationPredictor::Natural, [0.0, 0.25], 0.1, 10, 3);
        let result = run_backend_loop(
            &request,
            mock_result(0.0),
            |prediction| Ok(mock_result(prediction[0])),
            |correction, delta| mock_point(&request, correction, delta),
        )
        .expect("continuation loop should succeed");

        assert_eq!(result.accepted_count, 4);
        assert_eq!(result.rejected_count, 0);
        assert!((result.points.last().unwrap().parameter_values[0] - 0.3).abs() < 1.0e-12);
        assert_eq!(result.termination(), ContinuationTermination::TargetReached);
    }

    #[test]
    fn point_builder_rejects_wrong_state_dimension_before_diagnostics() {
        let request = test_request(ContinuationPredictor::Natural, [0.0, 1.0], 0.1, 2, 1);
        let mut correction = mock_result(0.0);
        correction.corrected_state.pop();

        let error = build_point(&request, &correction, 0.0)
            .expect_err("malformed corrector state must return a typed error");
        assert!(matches!(
            error,
            LeibnizError::DimensionMismatch {
                expected: 6,
                actual: 5,
                ..
            }
        ));
    }

    #[test]
    fn backend_loop_reports_member_budget_when_target_is_not_reached() {
        let request = test_request(ContinuationPredictor::Natural, [0.0, 10.0], 0.1, 2, 3);
        let result = run_backend_loop(
            &request,
            mock_result(0.0),
            |prediction| Ok(mock_result(prediction[0])),
            |correction, delta| mock_point(&request, correction, delta),
        )
        .expect("continuation loop should stop at its accepted-member budget");

        assert_eq!(result.accepted_count, 2);
        assert_eq!(
            result.termination(),
            ContinuationTermination::MemberBudgetExhausted
        );
    }

    #[test]
    fn backend_loop_target_crossing_wins_on_last_budgeted_member() {
        let request = test_request(ContinuationPredictor::Natural, [0.0, 0.05], 0.1, 2, 3);
        let result = run_backend_loop(
            &request,
            mock_result(0.0),
            |prediction| Ok(mock_result(prediction[0])),
            |correction, delta| mock_point(&request, correction, delta),
        )
        .expect("continuation loop should preserve target-crossing precedence");

        assert_eq!(result.accepted_count, 2);
        assert_eq!(result.termination(), ContinuationTermination::TargetReached);
    }

    #[test]
    fn backend_loop_shrinks_step_after_rejection() {
        let request = test_request(ContinuationPredictor::Natural, [0.0, 0.049], 0.1, 4, 3);
        let result = run_backend_loop(
            &request,
            mock_result(0.0),
            |prediction| {
                if prediction[0] > 0.06 {
                    Err(LeibnizError::Runtime("synthetic failure".into()))
                } else {
                    Ok(mock_result(prediction[0]))
                }
            },
            |correction, delta| mock_point(&request, correction, delta),
        )
        .expect("continuation loop should recover after a rejection");

        assert_eq!(result.rejected_count, 1);
        assert!((result.points[1].parameter_values[0] - 0.05).abs() < 1.0e-12);
        assert!((result.final_step[0] - 0.05).abs() < 1.0e-12);
    }

    #[test]
    fn backend_loop_stops_after_retry_budget_is_exhausted() {
        let request = test_request(ContinuationPredictor::Natural, [0.0, 0.2], 0.1, 4, 1);
        let result = run_backend_loop(
            &request,
            mock_result(0.0),
            |_prediction| Err(LeibnizError::Runtime("synthetic failure".into())),
            |correction, delta| mock_point(&request, correction, delta),
        )
        .expect("continuation loop should return partial results");

        assert_eq!(result.accepted_count, 1);
        assert_eq!(result.rejected_count, 2);
        assert_eq!(
            result.termination(),
            ContinuationTermination::CorrectorFailure
        );
    }

    #[test]
    fn lyapunov_continuation_traces_multiple_members() {
        let mut seed = Cr3bpPeriodicOrbitCorrectionSpec::lyapunov(
            MU,
            [EARTH_MOON_L1_X + 0.01, 0.0, 0.0, 0.0, -0.12, 0.0],
        );
        seed.half_period_guess = Some(1.5);
        seed.half_period_window = Some(0.6);
        seed.line_search.enabled = false;

        let mut spec = Cr3bpPeriodicOrbitContinuationSpec::natural(
            seed,
            ContinuationParameterSelector::state_index(0),
            [EARTH_MOON_L1_X + 0.005, EARTH_MOON_L1_X + 0.018],
            0.002,
        );
        spec.max_members = 3;
        spec.max_retries_per_step = 4;
        let request = ContinuationRequest::from_spec(ContinuationSpec::Cr3bpPeriodicOrbit(spec))
            .expect("continuation request should validate");

        let validated = Validatable::validate(request).expect("request should validate");
        let result = ContinuationService::run(validated).expect("lyapunov continuation should run");
        assert!(result.accepted_count >= 3);
        assert!(result.points[1].parameter_values[0] > result.points[0].parameter_values[0]);
        assert_ne!(
            result.termination(),
            ContinuationTermination::CorrectorFailure
        );
    }

    #[test]
    fn halo_continuation_secant_traces_multiple_members() {
        let seed = Cr3bpPeriodicOrbitCorrectionSpec::halo(
            MU,
            [EARTH_MOON_L1_X + 0.01, 0.0, 0.01, 0.0, 0.0, 0.0],
        );
        let mut spec = Cr3bpPeriodicOrbitContinuationSpec::secant(
            seed,
            ContinuationParameterSelector::state_index(2),
            [0.009, 0.02],
            0.001,
        );
        spec.max_members = 3;
        spec.max_retries_per_step = 4;
        let request = ContinuationRequest::from_spec(ContinuationSpec::Cr3bpPeriodicOrbit(spec))
            .expect("continuation request should validate");

        let validated = Validatable::validate(request).expect("request should validate");
        let result = ContinuationService::run(validated).expect("halo continuation should run");
        assert!(result.accepted_count >= 3);
        assert!(result.points[1].parameter_values[0] > result.points[0].parameter_values[0]);
        assert_ne!(
            result.termination(),
            ContinuationTermination::CorrectorFailure
        );
    }

    #[test]
    fn halo_jacobi_continuation_traces_multiple_members() {
        let baseline = corrected_initial_condition(OrbitFamilySeedRequest {
            mu: MU,
            family: Cr3bpPeriodicOrbitFamily::Halo,
            libration_point: Cr3bpLibrationPointId::L1,
            amplitude_x: None,
            amplitude_y: None,
            amplitude_z: Some(0.01),
            zenith: Cr3bpZenith::Northern,
            target_jacobi: None,
        })
        .expect("baseline corrected halo orbit should converge");

        let mut seed = Cr3bpPeriodicOrbitCorrectionSpec::halo(MU, baseline.initial_state);
        seed.target_jacobi = Some(baseline.jacobi);
        seed.half_period_guess = Some(baseline.half_period);
        seed.half_period_window = Some((0.5 * baseline.half_period).max(0.2));

        let mut spec = Cr3bpPeriodicOrbitContinuationSpec::natural(
            seed,
            ContinuationParameterSelector::TargetJacobi,
            [baseline.jacobi - 2.0e-4, baseline.jacobi],
            -1.0e-4,
        );
        spec.max_members = 3;
        spec.max_retries_per_step = 4;
        let request = ContinuationRequest::from_spec(ContinuationSpec::Cr3bpPeriodicOrbit(spec))
            .expect("jacobi continuation request should validate");

        let result = ContinuationService::run(
            Validatable::validate(request).expect("request should validate"),
        )
        .expect("halo jacobi continuation should run");
        assert!(result.accepted_count >= 3);
        assert!(result.points[1].parameter_values[0] < result.points[0].parameter_values[0]);
        assert_ne!(
            result.termination(),
            ContinuationTermination::CorrectorFailure
        );
    }

    #[test]
    fn halo_pseudo_arclength_traces_multiple_members() {
        let seed = Cr3bpPeriodicOrbitCorrectionSpec::halo(
            MU,
            [EARTH_MOON_L1_X + 0.01, 0.0, 0.01, 0.0, 0.0, 0.0],
        );
        let mut spec = Cr3bpPeriodicOrbitContinuationSpec::pseudo_arclength(
            seed,
            ContinuationParameterSelector::state_index(2),
            [0.009, 0.02],
            1.0e-3,
        );
        spec.max_members = 3;
        spec.max_retries_per_step = 4;
        let request = ContinuationRequest::from_spec(ContinuationSpec::Cr3bpPeriodicOrbit(spec))
            .expect("halo PALC request should validate");

        let validated = Validatable::validate(request).expect("request should validate");
        let result =
            ContinuationService::run(validated).expect("halo PALC continuation should run");
        assert!(result.accepted_count >= 3);
        assert!(result.points[1].parameter_values[0] > result.points[0].parameter_values[0]);
        assert_ne!(
            result.termination(),
            ContinuationTermination::CorrectorFailure
        );
    }

    #[test]
    fn lyapunov_pseudo_arclength_traces_multiple_members() {
        let mut seed = Cr3bpPeriodicOrbitCorrectionSpec::lyapunov(
            MU,
            [EARTH_MOON_L1_X + 0.01, 0.0, 0.0, 0.0, -0.12, 0.0],
        );
        seed.half_period_guess = Some(1.5);
        seed.half_period_window = Some(0.6);
        seed.line_search.enabled = false;

        let mut spec = Cr3bpPeriodicOrbitContinuationSpec::pseudo_arclength(
            seed,
            ContinuationParameterSelector::state_index(0),
            [EARTH_MOON_L1_X + 0.005, EARTH_MOON_L1_X + 0.018],
            2.0e-3,
        );
        spec.max_members = 3;
        spec.max_retries_per_step = 4;
        let request = ContinuationRequest::from_spec(ContinuationSpec::Cr3bpPeriodicOrbit(spec))
            .expect("lyapunov PALC request should validate");

        let result = ContinuationService::run(
            Validatable::validate(request).expect("request should validate"),
        )
        .expect("lyapunov PALC continuation should run");
        assert!(result.accepted_count >= 3);
        assert!(result.points[1].parameter_values[0] > result.points[0].parameter_values[0]);
        assert_ne!(
            result.termination(),
            ContinuationTermination::CorrectorFailure
        );
    }

    #[test]
    fn jacobi_pseudo_arclength_traces_multiple_members() {
        let baseline = corrected_initial_condition(OrbitFamilySeedRequest {
            mu: MU,
            family: Cr3bpPeriodicOrbitFamily::Halo,
            libration_point: Cr3bpLibrationPointId::L1,
            amplitude_x: None,
            amplitude_y: None,
            amplitude_z: Some(0.01),
            zenith: Cr3bpZenith::Northern,
            target_jacobi: None,
        })
        .expect("baseline corrected halo orbit should converge");

        let mut seed = Cr3bpPeriodicOrbitCorrectionSpec::halo(MU, baseline.initial_state);
        seed.target_jacobi = Some(baseline.jacobi);
        seed.half_period_guess = Some(baseline.half_period);
        seed.half_period_window = Some((0.5 * baseline.half_period).max(0.2));

        let mut spec = Cr3bpPeriodicOrbitContinuationSpec::pseudo_arclength(
            seed,
            ContinuationParameterSelector::TargetJacobi,
            [baseline.jacobi - 2.0e-4, baseline.jacobi],
            1.0e-4,
        );
        spec.step = vec![-1.0e-4];
        spec.max_members = 3;
        spec.max_retries_per_step = 4;
        let request = ContinuationRequest::from_spec(ContinuationSpec::Cr3bpPeriodicOrbit(spec))
            .expect("jacobi PALC request should validate");

        let result = ContinuationService::run(
            Validatable::validate(request).expect("request should validate"),
        )
        .expect("jacobi PALC continuation should run");
        assert!(result.accepted_count >= 3);
        assert!(result.points[1].parameter_values[0] < result.points[0].parameter_values[0]);
        assert_ne!(
            result.termination(),
            ContinuationTermination::CorrectorFailure
        );
    }
}
