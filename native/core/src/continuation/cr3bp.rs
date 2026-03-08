use crate::correctors::request::CorrectionRequest;
use crate::correctors::service::CorrectionService;
use crate::correctors::types::CorrectionResult;
use crate::errors::LeibnizResult;

use super::diagnostics::compute_cr3bp_diagnostics;
use super::predictor::{
    SecantSupport, accept_step, natural_predict, reject_step, secant_predict, seed_secant_tangent,
};
use super::request::Cr3bpPeriodicOrbitContinuationRequest;
use super::types::{ContinuationPoint, ContinuationPredictor, ContinuationResult};

pub(crate) fn trace_periodic_orbit_family(
    request: &Cr3bpPeriodicOrbitContinuationRequest,
) -> LeibnizResult<ContinuationResult> {
    let seed_result = CorrectionService::run(CorrectionRequest::Cr3bpPeriodicOrbit(
        request.seed_request.clone(),
    ))?;

    run_backend_loop(
        request,
        seed_result,
        |prediction| {
            let state = request.state_from_prediction(prediction)?;
            CorrectionService::run(request.correction_request_for_state(state))
        },
        |result, correction_delta_norm| build_point(request, result, correction_delta_norm),
    )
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
    let mut family = vec![seed_result.corrected_state.clone()];
    let mut step = request.step.clone();
    let mut rejected_count = 0usize;
    let mut iterations = 0usize;
    let mut terminated_by_failure = false;
    let mut target_reached = false;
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
        ContinuationPredictor::Natural => None,
    };

    while points.len() < request.spec.max_members && !terminated_by_failure && !target_reached {
        let last = family
            .last()
            .expect("continuation family always contains the accepted seed")
            .clone();
        let mut attempt = 0usize;

        loop {
            let proposal = match request.spec.predictor {
                ContinuationPredictor::Natural => {
                    natural_predict(&last, &step, request.parameter_indices.as_deref())?
                }
                ContinuationPredictor::Secant => secant_predict(
                    &last,
                    &step,
                    secant_support.as_ref().and_then(SecantSupport::tangent),
                ),
            };

            iterations += 1;

            match corrector(&proposal.prediction) {
                Ok(corrected) => {
                    let correction_delta_norm =
                        l2_norm_difference(&corrected.corrected_state, &proposal.prediction);
                    let point = build_point(&corrected, correction_delta_norm)?;
                    let corrected_state = corrected.corrected_state.clone();

                    family.push(corrected_state.clone());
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
                    target_reached = outside_target_bounds(
                        &parameter_values,
                        &request.target_min,
                        &request.target_max,
                    );
                    break;
                }
                Err(_) => {
                    rejected_count += 1;
                    attempt += 1;
                    step = reject_step(
                        &step,
                        request.spec.shrink_factor,
                        request.spec.step_min,
                        request.spec.step_max,
                    );
                    if attempt > request.spec.max_retries_per_step {
                        terminated_by_failure = true;
                        break;
                    }
                }
            }
        }
    }

    let accepted_count = points.len();
    let denominator = (accepted_count + rejected_count).max(1) as f64;
    Ok(ContinuationResult {
        points,
        accepted_count,
        rejected_count,
        iterations,
        success_rate: accepted_count as f64 / denominator,
        final_step: step,
        terminated_by_failure,
    })
}

fn build_point(
    request: &Cr3bpPeriodicOrbitContinuationRequest,
    correction: &CorrectionResult,
    correction_delta_norm: f64,
) -> LeibnizResult<ContinuationPoint> {
    let state = request.state_from_prediction(&correction.corrected_state)?;
    let parameter_values = request.parameter_values(&correction.corrected_state)?;
    let full_period = 2.0 * correction.half_period;
    let diagnostics = compute_cr3bp_diagnostics(
        &state,
        full_period,
        request.spec.seed.mu,
        request.spec.diagnostics,
    )?;

    Ok(ContinuationPoint {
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
    })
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::continuation::request::ContinuationRequest;
    use crate::continuation::service::ContinuationService;
    use crate::continuation::types::{
        ContinuationDiagnosticsOptions, ContinuationParameterSelector, ContinuationPredictor,
        ContinuationSpec, Cr3bpPeriodicOrbitContinuationSpec,
    };
    use crate::correctors::types::{CorrectionResult, Cr3bpPeriodicOrbitCorrectionSpec};
    use crate::errors::LeibnizError;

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
        Ok(ContinuationPoint {
            corrected_state: correction.corrected_state.clone(),
            event_state: correction.event_state.clone(),
            event_time: correction.event_time,
            half_period: correction.half_period,
            full_period: 2.0 * correction.half_period,
            parameter_values: request.parameter_values(&correction.corrected_state)?,
            correction_delta_norm,
            corrector_residual_norm: correction.residual_norm,
            iterations: correction.iterations,
            diagnostics: None,
        })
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
        assert!(!result.terminated_by_failure);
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
        assert!(result.terminated_by_failure);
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

        let result = ContinuationService::run(request).expect("lyapunov continuation should run");
        assert!(result.accepted_count >= 3);
        assert!(result.points[1].parameter_values[0] > result.points[0].parameter_values[0]);
        assert!(!result.terminated_by_failure);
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

        let result = ContinuationService::run(request).expect("halo continuation should run");
        assert!(result.accepted_count >= 3);
        assert!(result.points[1].parameter_values[0] > result.points[0].parameter_values[0]);
        assert!(!result.terminated_by_failure);
    }
}
