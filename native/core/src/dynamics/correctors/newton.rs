use super::{
    operators::{CorrectionOperator, DenseJacobian},
    step::{armijo_step, infinity_norm, plain_step},
    types::{ConvergenceOptions, LineSearchOptions},
};
use crate::{
    math::linalg::{DenseSolveOptions, solve_dense_update},
    runtime::errors::{LeibnizError, LeibnizResult},
};

#[derive(Debug, Clone)]
pub(crate) struct NewtonSolveResult {
    pub params: Vec<f64>,
    pub iterations: usize,
    pub residual_norm: f64,
    pub residual: Vec<f64>,
}

pub(crate) fn solve<O: CorrectionOperator>(
    operator: &O,
    convergence: ConvergenceOptions,
    line_search: LineSearchOptions,
) -> LeibnizResult<NewtonSolveResult> {
    let mut x = operator.initial_guess()?;

    for iteration in 0..convergence.max_attempts {
        let residual = operator.residual(&x)?;
        let residual_norm = infinity_norm(&residual);
        if residual_norm < convergence.tol {
            return Ok(NewtonSolveResult {
                params: x,
                iterations: iteration,
                residual_norm,
                residual,
            });
        }

        let jacobian = match operator.analytic_jacobian(&x)? {
            Some(jacobian) => jacobian,
            None => finite_difference_jacobian(operator, &x, convergence.fd_step)?,
        };
        let delta = solve_dense_update(
            &jacobian.values,
            jacobian.rows,
            jacobian.cols,
            &residual,
            DenseSolveOptions::default(),
        )?;

        x = if line_search.enabled {
            let (next, _, _) = armijo_step(
                &x,
                &delta,
                residual_norm,
                convergence.max_delta,
                line_search,
                |trial| operator.residual(trial),
            )?;
            next
        } else {
            plain_step(&x, &delta, convergence.max_delta)
        };
    }

    let residual = operator.residual(&x)?;
    let residual_norm = infinity_norm(&residual);
    if residual_norm < convergence.tol {
        return Ok(NewtonSolveResult {
            params: x,
            iterations: convergence.max_attempts,
            residual_norm,
            residual,
        });
    }

    Err(LeibnizError::Runtime(format!(
        "Newton correction did not converge after {} iterations (|R|={residual_norm:.3e})",
        convergence.max_attempts
    )))
}

fn finite_difference_jacobian<O: CorrectionOperator>(
    operator: &O,
    params: &[f64],
    fd_step: f64,
) -> LeibnizResult<DenseJacobian> {
    let r0 = operator.residual(params)?;
    let rows = r0.len();
    let cols = params.len();
    let mut values = vec![0.0_f64; rows * cols];

    for col in 0..cols {
        let h = fd_step * params[col].abs().max(1.0);
        let mut xp = params.to_vec();
        let mut xm = params.to_vec();
        xp[col] += h;
        xm[col] -= h;
        let rp = operator.residual(&xp)?;
        let rm = operator.residual(&xm)?;
        if rp.len() != rows || rm.len() != rows {
            return Err(LeibnizError::Runtime(
                "finite-difference residual dimension changed during correction".into(),
            ));
        }
        for row in 0..rows {
            values[row * cols + col] = (rp[row] - rm[row]) / (2.0 * h);
        }
    }

    Ok(DenseJacobian { rows, cols, values })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dynamics::{correctors::operators::CorrectionOperator, events::SectionHit};

    struct LinearProblem;

    impl CorrectionOperator for LinearProblem {
        fn initial_guess(&self) -> LeibnizResult<Vec<f64>> {
            Ok(vec![0.0, 0.0])
        }

        fn residual(&self, params: &[f64]) -> LeibnizResult<Vec<f64>> {
            Ok(vec![params[0] - 2.0, params[1] + 3.0])
        }

        fn analytic_jacobian(&self, _params: &[f64]) -> LeibnizResult<Option<DenseJacobian>> {
            Ok(Some(DenseJacobian {
                rows: 2,
                cols: 2,
                values: vec![
                    1.0, 0.0, //
                    0.0, 1.0,
                ],
            }))
        }

        fn reconstruct_state(&self, params: &[f64]) -> LeibnizResult<Vec<f64>> {
            Ok(params.to_vec())
        }

        fn event_hit(&self, params: &[f64]) -> LeibnizResult<SectionHit> {
            Ok(SectionHit {
                time: 1.0,
                state: params.to_vec(),
                point2d: [params[0], params[1]],
                trajectory_index: 0,
            })
        }
    }

    #[test]
    fn solves_linear_problem() {
        let result = solve(
            &LinearProblem,
            ConvergenceOptions {
                max_attempts: 8,
                tol: 1.0e-12,
                max_delta: None,
                fd_step: 1.0e-8,
            },
            LineSearchOptions {
                enabled: false,
                ..LineSearchOptions::default()
            },
        )
        .unwrap();

        assert!((result.params[0] - 2.0).abs() < 1.0e-12);
        assert!((result.params[1] + 3.0).abs() < 1.0e-12);
    }
}
