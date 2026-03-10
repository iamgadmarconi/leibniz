use crate::correctors::operators::DenseJacobian;
use crate::correctors::step::{infinity_norm, plain_step};
use crate::errors::{LeibnizError, LeibnizResult};
use crate::linalg::{DenseSolveOptions, solve_dense_update};

use super::predictor::{StepProposal, accept_step, reject_step};
use super::types::{ContinuationPoint, ContinuationResult, PseudoArclengthOptions};

pub(crate) trait PalcProblem {
    type Correction;

    fn correct_seed(&self) -> LeibnizResult<Self::Correction>;
    fn correct_bootstrap(&self, prediction: &[f64]) -> LeibnizResult<Self::Correction>;
    fn correction_from_representation(
        &self,
        representation: &[f64],
        iterations: usize,
        residual: Vec<f64>,
        residual_norm: f64,
    ) -> LeibnizResult<Self::Correction>;
    fn representation_from_correction(
        &self,
        correction: &Self::Correction,
    ) -> LeibnizResult<Vec<f64>>;
    fn build_point(
        &self,
        correction: &Self::Correction,
        correction_delta_norm: f64,
    ) -> LeibnizResult<ContinuationPoint>;
    fn bootstrap_prediction(
        &self,
        last_representation: &[f64],
        step: f64,
    ) -> LeibnizResult<Vec<f64>>;
    fn active_indices(&self) -> &[usize];
    fn residual(&self, representation: &[f64]) -> LeibnizResult<Vec<f64>>;
    fn jacobian(&self, representation: &[f64]) -> LeibnizResult<DenseJacobian>;
    fn parameter_values(&self, representation: &[f64]) -> LeibnizResult<Vec<f64>>;
    fn target_bounds(&self) -> (&[f64], &[f64]);
    fn max_members(&self) -> usize;
    fn max_retries_per_step(&self) -> usize;
    fn step_min(&self) -> f64;
    fn step_max(&self) -> f64;
    fn shrink_factor(&self) -> f64;
    fn palc_options(&self) -> PseudoArclengthOptions;
    fn max_delta(&self) -> Option<f64>;

    fn project_active(&self, full: &[f64]) -> LeibnizResult<Vec<f64>> {
        let mut active = Vec::with_capacity(self.active_indices().len());
        for &index in self.active_indices() {
            let value = *full.get(index).ok_or_else(|| {
                LeibnizError::validation(
                    "PALC active index is out of bounds for the full representation",
                )
            })?;
            active.push(value);
        }
        Ok(active)
    }

    fn lift_full(&self, base_full: &[f64], active: &[f64]) -> LeibnizResult<Vec<f64>> {
        if active.len() != self.active_indices().len() {
            return Err(LeibnizError::validation(
                "PALC active coordinate length does not match the problem active index set",
            ));
        }
        let mut full = base_full.to_vec();
        for (&index, &value) in self.active_indices().iter().zip(active) {
            let slot = full.get_mut(index).ok_or_else(|| {
                LeibnizError::validation(
                    "PALC active index is out of bounds for the full representation",
                )
            })?;
            *slot = value;
        }
        Ok(full)
    }
}

pub(crate) fn run_palc<P: PalcProblem>(
    problem: &P,
    initial_step: &[f64],
) -> LeibnizResult<ContinuationResult> {
    if initial_step.len() != 1 {
        return Err(LeibnizError::validation(
            "pseudo-arclength continuation currently expects a scalar bootstrap step",
        ));
    }

    let seed_correction = problem.correct_seed()?;
    let seed_representation = problem.representation_from_correction(&seed_correction)?;
    let mut points = vec![problem.build_point(&seed_correction, 0.0)?];
    let mut family = vec![seed_representation];
    let mut step = initial_step.to_vec();
    let mut rejected_count = 0usize;
    let mut iterations = 0usize;
    let mut terminated_by_failure = false;

    if points.len() >= problem.max_members() {
        return Ok(finalize_result(
            points,
            rejected_count,
            iterations,
            step,
            terminated_by_failure,
        ));
    }

    // PALC needs a tangent seed, so bootstrap one additional corrected point.
    let last = family[0].clone();
    let mut attempt = 0usize;
    let mut target_reached;
    loop {
        let prediction = problem.bootstrap_prediction(&last, step[0])?;
        iterations += 1;
        match problem.correct_bootstrap(&prediction) {
            Ok(corrected) => {
                let corrected_representation =
                    problem.representation_from_correction(&corrected)?;
                let correction_delta_norm =
                    l2_norm_difference(&corrected_representation, &prediction);
                points.push(problem.build_point(&corrected, correction_delta_norm)?);
                family.push(corrected_representation.clone());
                step = accept_step(
                    &step,
                    &StepProposal {
                        prediction,
                        step_hint: Some(step.clone()),
                    },
                    problem.step_min(),
                    problem.step_max(),
                );
                let parameter_values = problem.parameter_values(&corrected_representation)?;
                target_reached = outside_target_bounds(
                    &parameter_values,
                    problem.target_bounds().0,
                    problem.target_bounds().1,
                );
                break;
            }
            Err(_) => {
                rejected_count += 1;
                attempt += 1;
                step = reject_step(
                    &step,
                    problem.shrink_factor(),
                    problem.step_min(),
                    problem.step_max(),
                );
                if attempt > problem.max_retries_per_step() {
                    terminated_by_failure = true;
                    return Ok(finalize_result(
                        points,
                        rejected_count,
                        iterations,
                        step,
                        terminated_by_failure,
                    ));
                }
            }
        }
    }

    let mut tangent = normalized_secant(&family[0], &family[1])?;
    while points.len() < problem.max_members() && !terminated_by_failure && !target_reached {
        let last = family
            .last()
            .expect("PALC continuation family always contains the accepted seed")
            .clone();
        let mut attempt = 0usize;
        loop {
            let ds = step[0].abs();
            let prediction = predict_along_tangent(&last, &tangent, ds)?;
            iterations += 1;
            match palc_correct(problem, &prediction, &tangent) {
                Ok(corrected) => {
                    let correction_delta_norm =
                        l2_norm_difference(&corrected.representation, &prediction);
                    points.push(problem.build_point(&corrected.correction, correction_delta_norm)?);
                    family.push(corrected.representation.clone());
                    step = accept_step(
                        &step,
                        &StepProposal {
                            prediction,
                            step_hint: Some(step.clone()),
                        },
                        problem.step_min(),
                        problem.step_max(),
                    );
                    let prev = &family[family.len() - 2];
                    let curr = &family[family.len() - 1];
                    tangent = orient_tangent(normalized_secant(prev, curr)?, &tangent);
                    let parameter_values = problem.parameter_values(curr)?;
                    target_reached = outside_target_bounds(
                        &parameter_values,
                        problem.target_bounds().0,
                        problem.target_bounds().1,
                    );
                    break;
                }
                Err(_) => {
                    rejected_count += 1;
                    attempt += 1;
                    step = reject_step(
                        &step,
                        problem.shrink_factor(),
                        problem.step_min(),
                        problem.step_max(),
                    );
                    if attempt > problem.max_retries_per_step() {
                        terminated_by_failure = true;
                        break;
                    }
                }
            }
        }
    }

    Ok(finalize_result(
        points,
        rejected_count,
        iterations,
        step,
        terminated_by_failure,
    ))
}

struct PalcCorrection<C> {
    correction: C,
    representation: Vec<f64>,
}

fn palc_correct<P: PalcProblem>(
    problem: &P,
    prediction: &[f64],
    tangent: &[f64],
) -> LeibnizResult<PalcCorrection<P::Correction>> {
    let options = problem.palc_options();
    let active_indices = problem.active_indices();
    let mut active = problem.project_active(prediction)?;

    for iteration in 0..options.max_attempts {
        let full = problem.lift_full(prediction, &active)?;
        let base_residual = problem.residual(&full)?;
        let residual = augmented_residual(&base_residual, &full, prediction, tangent);
        let residual_norm = infinity_norm(&residual);
        if residual_norm < options.tol {
            let correction = problem.correction_from_representation(
                &full,
                iteration,
                base_residual.clone(),
                infinity_norm(&base_residual),
            )?;
            return Ok(PalcCorrection {
                correction,
                representation: full,
            });
        }

        let base_jacobian = problem.jacobian(&full)?;
        if base_jacobian.rows != base_residual.len() || base_jacobian.cols != active.len() {
            return Err(LeibnizError::Runtime(
                "PALC problem Jacobian shape does not match the active correction system".into(),
            ));
        }
        let augmented = augment_jacobian(&base_jacobian, active_indices, tangent)?;
        let delta = solve_dense_update(
            &augmented.values,
            augmented.rows,
            augmented.cols,
            &residual,
            DenseSolveOptions::default(),
        )?;
        active = plain_step(&active, &delta, problem.max_delta());
    }

    let full = problem.lift_full(prediction, &active)?;
    let base_residual = problem.residual(&full)?;
    let residual = augmented_residual(&base_residual, &full, prediction, tangent);
    let residual_norm = infinity_norm(&residual);
    if residual_norm < options.tol {
        let correction = problem.correction_from_representation(
            &full,
            options.max_attempts,
            base_residual.clone(),
            infinity_norm(&base_residual),
        )?;
        return Ok(PalcCorrection {
            correction,
            representation: full,
        });
    }

    Err(LeibnizError::Runtime(format!(
        "pseudo-arclength correction did not converge after {} iterations (|R|={residual_norm:.3e})",
        options.max_attempts
    )))
}

fn augmented_residual(
    base_residual: &[f64],
    full: &[f64],
    prediction: &[f64],
    tangent: &[f64],
) -> Vec<f64> {
    let mut residual = base_residual.to_vec();
    residual.push(
        full.iter()
            .zip(prediction.iter().zip(tangent))
            .map(|(&value, (&predicted, &direction))| (value - predicted) * direction)
            .sum(),
    );
    residual
}

fn augment_jacobian(
    base_jacobian: &DenseJacobian,
    active_indices: &[usize],
    tangent: &[f64],
) -> LeibnizResult<DenseJacobian> {
    if tangent.len() < active_indices.iter().copied().max().unwrap_or(0) + 1 {
        return Err(LeibnizError::validation(
            "PALC tangent does not cover the active correction coordinates",
        ));
    }
    let mut values = base_jacobian.values.clone();
    values.extend(active_indices.iter().map(|&index| tangent[index]));
    Ok(DenseJacobian {
        rows: base_jacobian.rows + 1,
        cols: base_jacobian.cols,
        values,
    })
}

fn predict_along_tangent(last: &[f64], tangent: &[f64], ds: f64) -> LeibnizResult<Vec<f64>> {
    if last.len() != tangent.len() {
        return Err(LeibnizError::validation(
            "PALC tangent dimension does not match the full representation",
        ));
    }
    Ok(last
        .iter()
        .zip(tangent)
        .map(|(&value, &direction)| value + ds * direction)
        .collect())
}

fn normalized_secant(prev: &[f64], curr: &[f64]) -> LeibnizResult<Vec<f64>> {
    if prev.len() != curr.len() {
        return Err(LeibnizError::validation(
            "PALC secant endpoints must share the same dimension",
        ));
    }
    let diff: Vec<f64> = curr.iter().zip(prev).map(|(&c, &p)| c - p).collect();
    normalize(&diff).ok_or_else(|| {
        LeibnizError::Runtime("PALC secant direction became singular during continuation".into())
    })
}

fn orient_tangent(mut tangent: Vec<f64>, previous_tangent: &[f64]) -> Vec<f64> {
    let alignment: f64 = tangent
        .iter()
        .zip(previous_tangent)
        .map(|(&lhs, &rhs)| lhs * rhs)
        .sum();
    if alignment < 0.0 {
        for value in &mut tangent {
            *value = -*value;
        }
    }
    tangent
}

fn finalize_result(
    points: Vec<ContinuationPoint>,
    rejected_count: usize,
    iterations: usize,
    final_step: Vec<f64>,
    terminated_by_failure: bool,
) -> ContinuationResult {
    let accepted_count = points.len();
    let denominator = (accepted_count + rejected_count).max(1) as f64;
    ContinuationResult {
        points,
        accepted_count,
        rejected_count,
        iterations,
        success_rate: accepted_count as f64 / denominator,
        final_step,
        terminated_by_failure,
    }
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

fn normalize(values: &[f64]) -> Option<Vec<f64>> {
    let norm = values.iter().map(|value| value * value).sum::<f64>().sqrt();
    if norm == 0.0 || !norm.is_finite() {
        return None;
    }
    Some(values.iter().map(|value| value / norm).collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    struct SimpleFoldProblem;

    impl PalcProblem for SimpleFoldProblem {
        type Correction = Vec<f64>;

        fn correct_seed(&self) -> LeibnizResult<Self::Correction> {
            Ok(vec![0.0, 0.0])
        }

        fn correct_bootstrap(&self, prediction: &[f64]) -> LeibnizResult<Self::Correction> {
            let lambda = prediction[1];
            if lambda < 0.0 {
                return Err(LeibnizError::Runtime("negative lambda is invalid".into()));
            }
            Ok(vec![lambda.sqrt(), lambda])
        }

        fn correction_from_representation(
            &self,
            representation: &[f64],
            _iterations: usize,
            _residual: Vec<f64>,
            _residual_norm: f64,
        ) -> LeibnizResult<Self::Correction> {
            Ok(representation.to_vec())
        }

        fn representation_from_correction(
            &self,
            correction: &Self::Correction,
        ) -> LeibnizResult<Vec<f64>> {
            Ok(correction.clone())
        }

        fn build_point(
            &self,
            correction: &Self::Correction,
            correction_delta_norm: f64,
        ) -> LeibnizResult<ContinuationPoint> {
            Ok(ContinuationPoint {
                corrected_state: correction.clone(),
                event_state: correction.clone(),
                event_time: 0.0,
                half_period: 0.0,
                full_period: 0.0,
                parameter_values: vec![correction[1]],
                correction_delta_norm,
                corrector_residual_norm: 0.0,
                iterations: 0,
                diagnostics: None,
            })
        }

        fn bootstrap_prediction(
            &self,
            last_representation: &[f64],
            step: f64,
        ) -> LeibnizResult<Vec<f64>> {
            Ok(vec![last_representation[0], last_representation[1] + step])
        }

        fn active_indices(&self) -> &[usize] {
            &[0, 1]
        }

        fn residual(&self, representation: &[f64]) -> LeibnizResult<Vec<f64>> {
            Ok(vec![
                representation[0] * representation[0] - representation[1],
            ])
        }

        fn jacobian(&self, representation: &[f64]) -> LeibnizResult<DenseJacobian> {
            Ok(DenseJacobian {
                rows: 1,
                cols: 2,
                values: vec![2.0 * representation[0], -1.0],
            })
        }

        fn parameter_values(&self, representation: &[f64]) -> LeibnizResult<Vec<f64>> {
            Ok(vec![representation[1]])
        }

        fn target_bounds(&self) -> (&[f64], &[f64]) {
            (&[0.0], &[0.20])
        }

        fn max_members(&self) -> usize {
            6
        }

        fn max_retries_per_step(&self) -> usize {
            2
        }

        fn step_min(&self) -> f64 {
            1.0e-4
        }

        fn step_max(&self) -> f64 {
            0.05
        }

        fn shrink_factor(&self) -> f64 {
            0.5
        }

        fn palc_options(&self) -> PseudoArclengthOptions {
            PseudoArclengthOptions {
                ds: 0.02,
                max_attempts: 12,
                tol: 1.0e-10,
                fd_step: 1.0e-8,
            }
        }

        fn max_delta(&self) -> Option<f64> {
            None
        }
    }

    #[test]
    fn projection_and_lift_follow_active_indices() {
        let problem = SimpleFoldProblem;
        let active = problem.project_active(&[1.0, 2.0]).unwrap();
        assert_eq!(active, vec![1.0, 2.0]);
        let full = problem.lift_full(&[0.0, 0.0], &[3.0, 4.0]).unwrap();
        assert_eq!(full, vec![3.0, 4.0]);
    }

    #[test]
    fn augments_residual_with_arclength_constraint() {
        let residual = augmented_residual(&[1.0], &[1.5, 2.0], &[1.0, 2.5], &[1.0, -1.0]);
        assert_eq!(residual.len(), 2);
        assert!((residual[1] - 1.0).abs() < 1.0e-12);
    }

    #[test]
    fn tangent_orientation_preserves_branch_direction() {
        let tangent = orient_tangent(vec![-1.0, 0.0], &[1.0, 0.0]);
        assert_eq!(tangent, vec![1.0, -0.0]);
    }

    #[test]
    fn palc_traverses_simple_fold() {
        let result = run_palc(&SimpleFoldProblem, &[0.02]).unwrap();
        assert!(result.accepted_count >= 4);
        assert!(result.points.last().unwrap().parameter_values[0] > 0.0);
        assert!(!result.terminated_by_failure);
    }
}
