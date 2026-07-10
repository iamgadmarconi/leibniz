/// Dense active-set QP solver for the SQP subproblem.
///
/// Solves:  min  0.5 * p^T H p + g^T p
///          s.t. A_eq p + c_eq = 0
///               A_ineq p + c_ineq <= 0
///               lb <= x + p <= ub
///
/// Uses a primal active-set strategy suitable for the small-to-medium scale
/// QPs that arise in trajectory optimization (typically n < 100).
use nalgebra::{DMatrix, DVector};

/// QP subproblem result.
#[derive(Debug, Clone)]
pub(crate) struct QpSolution {
    /// Primal step direction.
    pub(crate) p: Vec<f64>,
    /// Lagrange multipliers for equality constraints.
    pub(crate) lambda_eq: Vec<f64>,
    /// Lagrange multipliers for inequality constraints.
    pub(crate) lambda_ineq: Vec<f64>,
}

/// Failure to construct or solve an SQP quadratic subproblem.
#[derive(Debug, thiserror::Error)]
pub(crate) enum QpError {
    #[error("invalid QP dimensions: {0}")]
    InvalidDimensions(String),
    #[error("QP input '{field}' contains a non-finite value at index {index}: {value}")]
    NonFiniteInput {
        field: &'static str,
        index: usize,
        value: f64,
    },
    #[error("invalid QP bound at index {index}: lower={lower}, upper={upper}")]
    InvalidBound {
        index: usize,
        lower: f64,
        upper: f64,
    },
    #[error("QP Hessian is not finite symmetric positive definite")]
    InvalidHessian,
    #[error("QP {stage} linear system is singular or rank deficient")]
    SingularSystem { stage: &'static str },
    #[error("QP {stage} residual {residual} exceeds tolerance {tolerance}")]
    ResidualTooLarge {
        stage: &'static str,
        residual: f64,
        tolerance: f64,
    },
    #[error("QP active-set solver did not converge in {iterations} iterations")]
    ActiveSetDidNotConverge { iterations: usize },
}

const QP_FEASIBILITY_TOLERANCE: f64 = 1.0e-9;
const QP_STATIONARITY_TOLERANCE: f64 = 1.0e-8;
const QP_SYMMETRY_TOLERANCE: f64 = 1.0e-12;

/// Solve the QP subproblem for SQP.
///
/// # Parameters
/// - `h`: Hessian approximation (row-major n x n, symmetric positive definite)
/// - `g`: gradient of the objective (length n)
/// - `a_eq`: equality constraint Jacobian (row-major m_eq x n)
/// - `c_eq`: equality constraint values at current point (length m_eq)
/// - `a_ineq`: inequality constraint Jacobian (row-major m_ineq x n)
/// - `c_ineq`: inequality constraint values at current point (length m_ineq)
/// - `x`: current point (length n)
/// - `lb`: lower bounds (length n)
/// - `ub`: upper bounds (length n)
pub(crate) fn solve_qp(
    h: &[f64],
    g: &[f64],
    a_eq: &[f64],
    c_eq: &[f64],
    a_ineq: &[f64],
    c_ineq: &[f64],
    x: &[f64],
    lb: &[f64],
    ub: &[f64],
) -> Result<QpSolution, QpError> {
    let n = g.len();
    let m_eq = c_eq.len();
    let m_ineq = c_ineq.len();
    validate_qp_inputs(h, g, a_eq, c_eq, a_ineq, c_ineq, x, lb, ub)?;

    // Convert bound constraints into inequality form: p_i >= lb_i - x_i  and  p_i <= ub_i - x_i
    // i.e.,  -(p_i) + (lb_i - x_i) <= 0  and  p_i - (ub_i - x_i) <= 0
    let mut all_ineq_rows: Vec<Vec<f64>> = Vec::new();
    let mut all_ineq_rhs: Vec<f64> = Vec::new();

    // Original inequality constraints: A_ineq * p + c_ineq <= 0
    for i in 0..m_ineq {
        let row: Vec<f64> = (0..n).map(|j| a_ineq[i * n + j]).collect();
        all_ineq_rows.push(row);
        all_ineq_rhs.push(c_ineq[i]);
    }

    // Lower bound constraints: x_i + p_i >= lb_i  =>  -p_i + (lb_i - x_i) <= 0
    for i in 0..n {
        if lb[i].is_finite() {
            let mut row = vec![0.0; n];
            row[i] = -1.0;
            let offset = lb[i] - x[i];
            if !offset.is_finite() {
                return Err(QpError::NonFiniteInput {
                    field: "lower-bound step offset",
                    index: i,
                    value: offset,
                });
            }
            all_ineq_rows.push(row);
            all_ineq_rhs.push(offset);
        }
    }

    // Upper bound constraints: x_i + p_i <= ub_i  =>  p_i + (x_i - ub_i) <= 0
    for i in 0..n {
        if ub[i].is_finite() {
            let mut row = vec![0.0; n];
            row[i] = 1.0;
            let offset = x[i] - ub[i];
            if !offset.is_finite() {
                return Err(QpError::NonFiniteInput {
                    field: "upper-bound step offset",
                    index: i,
                    value: offset,
                });
            }
            all_ineq_rows.push(row);
            all_ineq_rhs.push(offset);
        }
    }

    let total_ineq = all_ineq_rows.len();

    // Flatten inequality rows into a row-major matrix
    let a_all_ineq: Vec<f64> = all_ineq_rows
        .iter()
        .flat_map(|r| r.iter().copied())
        .collect();

    // Solve using the KKT system approach with active-set identification.
    // For robustness, we solve an unconstrained QP first, then iteratively
    // add violated constraints.
    solve_active_set_qp(
        h,
        g,
        a_eq,
        c_eq,
        &a_all_ineq,
        &all_ineq_rhs,
        n,
        m_eq,
        total_ineq,
        m_ineq,
    )
}

#[expect(
    clippy::too_many_arguments,
    reason = "QP matrix/vector domains are validated together before any indexing or allocation."
)]
fn validate_qp_inputs(
    h: &[f64],
    g: &[f64],
    a_eq: &[f64],
    c_eq: &[f64],
    a_ineq: &[f64],
    c_ineq: &[f64],
    x: &[f64],
    lb: &[f64],
    ub: &[f64],
) -> Result<(), QpError> {
    let n = g.len();
    if n == 0 {
        return Err(QpError::InvalidDimensions(
            "the decision dimension must be nonzero".to_string(),
        ));
    }
    let h_len = n.checked_mul(n).ok_or_else(|| {
        QpError::InvalidDimensions("the Hessian dimension overflowed".to_string())
    })?;
    let a_eq_len = c_eq.len().checked_mul(n).ok_or_else(|| {
        QpError::InvalidDimensions("the equality Jacobian dimension overflowed".to_string())
    })?;
    let a_ineq_len = c_ineq.len().checked_mul(n).ok_or_else(|| {
        QpError::InvalidDimensions("the inequality Jacobian dimension overflowed".to_string())
    })?;
    for (field, actual, expected) in [
        ("h", h.len(), h_len),
        ("a_eq", a_eq.len(), a_eq_len),
        ("a_ineq", a_ineq.len(), a_ineq_len),
        ("x", x.len(), n),
        ("lb", lb.len(), n),
        ("ub", ub.len(), n),
    ] {
        if actual != expected {
            return Err(QpError::InvalidDimensions(format!(
                "{field} length is {actual}, expected {expected}"
            )));
        }
    }

    for (field, values) in [
        ("h", h),
        ("g", g),
        ("a_eq", a_eq),
        ("c_eq", c_eq),
        ("a_ineq", a_ineq),
        ("c_ineq", c_ineq),
        ("x", x),
    ] {
        validate_finite(field, values)?;
    }
    for index in 0..n {
        let lower = lb[index];
        let upper = ub[index];
        if lower.is_nan()
            || upper.is_nan()
            || lower == f64::INFINITY
            || upper == f64::NEG_INFINITY
            || lower > upper
        {
            return Err(QpError::InvalidBound {
                index,
                lower,
                upper,
            });
        }
    }
    for row in 0..n {
        for column in 0..row {
            let left = h[row * n + column];
            let right = h[column * n + row];
            let scale = 1.0 + left.abs().max(right.abs());
            if (left - right).abs() > QP_SYMMETRY_TOLERANCE * scale {
                return Err(QpError::InvalidHessian);
            }
        }
    }
    if DMatrix::from_row_slice(n, n, h).cholesky().is_none() {
        return Err(QpError::InvalidHessian);
    }
    Ok(())
}

fn validate_finite(field: &'static str, values: &[f64]) -> Result<(), QpError> {
    for (index, value) in values.iter().copied().enumerate() {
        if !value.is_finite() {
            return Err(QpError::NonFiniteInput {
                field,
                index,
                value,
            });
        }
    }
    Ok(())
}

fn solve_active_set_qp(
    h: &[f64],
    g: &[f64],
    a_eq: &[f64],
    c_eq: &[f64],
    a_ineq: &[f64],
    c_ineq: &[f64],
    n: usize,
    m_eq: usize,
    m_ineq: usize,
    m_original_ineq: usize,
) -> Result<QpSolution, QpError> {
    let max_iter = 3usize.saturating_mul(n.saturating_add(m_ineq)).max(1);
    let mut active_set: Vec<usize> = Vec::new();
    let mut solution = solve_augmented_kkt(h, g, a_eq, c_eq, a_ineq, c_ineq, &active_set, n, m_eq)?;
    let mut converged = false;

    for _ in 0..max_iter {
        let mut worst_idx = None;
        let mut worst_violation = QP_FEASIBILITY_TOLERANCE;
        for i in 0..m_ineq {
            if active_set.contains(&i) {
                continue;
            }
            let value = constraint_value(a_ineq, c_ineq, i, &solution.p, n);
            if value > worst_violation {
                worst_violation = value;
                worst_idx = Some(i);
            }
        }
        if let Some(index) = worst_idx {
            active_set.push(index);
            solution = solve_augmented_kkt(h, g, a_eq, c_eq, a_ineq, c_ineq, &active_set, n, m_eq)?;
            continue;
        }

        let most_negative = solution
            .lambda_active
            .iter()
            .enumerate()
            .min_by(|(_, left), (_, right)| left.total_cmp(right));
        if let Some((position, multiplier)) = most_negative
            && *multiplier < -QP_FEASIBILITY_TOLERANCE
        {
            active_set.remove(position);
            solution = solve_augmented_kkt(h, g, a_eq, c_eq, a_ineq, c_ineq, &active_set, n, m_eq)?;
            continue;
        }

        converged = true;
        break;
    }
    if !converged {
        return Err(QpError::ActiveSetDidNotConverge {
            iterations: max_iter,
        });
    }

    verify_qp_solution(
        h,
        g,
        a_eq,
        c_eq,
        a_ineq,
        c_ineq,
        &active_set,
        &solution,
        n,
        m_eq,
        m_ineq,
    )?;

    let mut lambda_ineq = vec![0.0; m_original_ineq];
    for (active_position, constraint_index) in active_set.iter().copied().enumerate() {
        if constraint_index < m_original_ineq {
            lambda_ineq[constraint_index] = solution.lambda_active[active_position];
        }
    }
    Ok(QpSolution {
        p: solution.p,
        lambda_eq: solution.lambda_eq,
        lambda_ineq,
    })
}

#[derive(Debug)]
struct KktSolution {
    p: Vec<f64>,
    lambda_eq: Vec<f64>,
    lambda_active: Vec<f64>,
}

/// Solve KKT with equality constraints plus active inequalities as equalities.
fn solve_augmented_kkt(
    h: &[f64],
    g: &[f64],
    a_eq: &[f64],
    c_eq: &[f64],
    a_ineq: &[f64],
    c_ineq: &[f64],
    active_set: &[usize],
    n: usize,
    m_eq: usize,
) -> Result<KktSolution, QpError> {
    let m_active = active_set.len();
    let total_eq = m_eq + m_active;

    if total_eq == 0 {
        let hessian = DMatrix::from_row_slice(n, n, h);
        let rhs = DVector::from_iterator(n, g.iter().map(|value| -*value));
        let factor = hessian.clone().cholesky().ok_or(QpError::InvalidHessian)?;
        let solution = factor.solve(&rhs);
        validate_linear_solution("unconstrained Hessian", &hessian, &rhs, &solution)?;
        return Ok(KktSolution {
            p: solution.as_slice().to_vec(),
            lambda_eq: vec![],
            lambda_active: vec![],
        });
    }

    let dim = n + total_eq;
    let mut kkt = DMatrix::<f64>::zeros(dim, dim);
    let mut rhs = DVector::<f64>::zeros(dim);

    for i in 0..n {
        for j in 0..n {
            kkt[(i, j)] = h[i * n + j];
        }
        rhs[i] = -g[i];
    }

    // Equality constraints
    for i in 0..m_eq {
        for j in 0..n {
            let val = a_eq[i * n + j];
            kkt[(n + i, j)] = val;
            kkt[(j, n + i)] = val;
        }
        rhs[n + i] = -c_eq[i];
    }

    // Active inequality constraints (treated as equality: a_i . p + c_i = 0)
    for (k, &idx) in active_set.iter().enumerate() {
        let row = n + m_eq + k;
        for j in 0..n {
            let val = a_ineq[idx * n + j];
            kkt[(row, j)] = val;
            kkt[(j, row)] = val;
        }
        rhs[row] = -c_ineq[idx];
    }

    let solution = kkt
        .clone()
        .lu()
        .solve(&rhs)
        .ok_or(QpError::SingularSystem { stage: "KKT" })?;
    validate_linear_solution("KKT", &kkt, &rhs, &solution)?;
    Ok(KktSolution {
        p: solution.rows(0, n).as_slice().to_vec(),
        lambda_eq: solution.rows(n, m_eq).as_slice().to_vec(),
        lambda_active: solution.rows(n + m_eq, m_active).as_slice().to_vec(),
    })
}

fn validate_linear_solution(
    stage: &'static str,
    matrix: &DMatrix<f64>,
    rhs: &DVector<f64>,
    solution: &DVector<f64>,
) -> Result<(), QpError> {
    if solution.iter().any(|value| !value.is_finite()) {
        return Err(QpError::SingularSystem { stage });
    }
    let residual = (matrix * solution - rhs).norm();
    let tolerance = QP_STATIONARITY_TOLERANCE * (1.0 + rhs.norm());
    if !residual.is_finite() || residual > tolerance {
        return Err(QpError::ResidualTooLarge {
            stage,
            residual,
            tolerance,
        });
    }
    Ok(())
}

fn constraint_value(matrix: &[f64], values: &[f64], row: usize, p: &[f64], n: usize) -> f64 {
    values[row]
        + (0..n)
            .map(|column| matrix[row * n + column] * p[column])
            .sum::<f64>()
}

#[expect(
    clippy::too_many_arguments,
    reason = "The final QP oracle verifies every primal and dual domain together."
)]
fn verify_qp_solution(
    h: &[f64],
    g: &[f64],
    a_eq: &[f64],
    c_eq: &[f64],
    a_ineq: &[f64],
    c_ineq: &[f64],
    active_set: &[usize],
    solution: &KktSolution,
    n: usize,
    m_eq: usize,
    m_ineq: usize,
) -> Result<(), QpError> {
    let equality_residual = (0..m_eq)
        .map(|row| constraint_value(a_eq, c_eq, row, &solution.p, n).abs())
        .fold(0.0_f64, f64::max);
    if equality_residual > QP_FEASIBILITY_TOLERANCE {
        return Err(QpError::ResidualTooLarge {
            stage: "equality feasibility",
            residual: equality_residual,
            tolerance: QP_FEASIBILITY_TOLERANCE,
        });
    }
    let inequality_residual = (0..m_ineq)
        .map(|row| constraint_value(a_ineq, c_ineq, row, &solution.p, n).max(0.0))
        .fold(0.0_f64, f64::max);
    if inequality_residual > QP_FEASIBILITY_TOLERANCE {
        return Err(QpError::ResidualTooLarge {
            stage: "inequality feasibility",
            residual: inequality_residual,
            tolerance: QP_FEASIBILITY_TOLERANCE,
        });
    }

    let mut stationarity = vec![0.0; n];
    for row in 0..n {
        stationarity[row] = g[row]
            + (0..n)
                .map(|column| h[row * n + column] * solution.p[column])
                .sum::<f64>();
        for eq in 0..m_eq {
            stationarity[row] += a_eq[eq * n + row] * solution.lambda_eq[eq];
        }
        for (active_position, constraint_index) in active_set.iter().copied().enumerate() {
            stationarity[row] +=
                a_ineq[constraint_index * n + row] * solution.lambda_active[active_position];
        }
    }
    let stationarity_residual = stationarity
        .iter()
        .map(|value| value.abs())
        .fold(0.0_f64, f64::max);
    if stationarity_residual > QP_STATIONARITY_TOLERANCE {
        return Err(QpError::ResidualTooLarge {
            stage: "stationarity",
            residual: stationarity_residual,
            tolerance: QP_STATIONARITY_TOLERANCE,
        });
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unconstrained_quadratic() {
        // min 0.5*(p0^2 + p1^2) + [1,2]^T p
        let h = [1.0, 0.0, 0.0, 1.0];
        let g = [1.0, 2.0];
        let sol = solve_qp(
            &h,
            &g,
            &[],
            &[],
            &[],
            &[],
            &[0.0, 0.0],
            &[f64::NEG_INFINITY, f64::NEG_INFINITY],
            &[f64::INFINITY, f64::INFINITY],
        )
        .expect("positive-definite unconstrained QP should solve");
        assert!((sol.p[0] - (-1.0)).abs() < 1.0e-10);
        assert!((sol.p[1] - (-2.0)).abs() < 1.0e-10);
    }

    #[test]
    fn equality_constrained() {
        // min 0.5*(p0^2 + p1^2) + [1,0]^T p
        // s.t. p0 + p1 + 1 = 0  (c_eq = 1, A_eq = [1,1])
        let h = [1.0, 0.0, 0.0, 1.0];
        let g = [1.0, 0.0];
        let a_eq = [1.0, 1.0];
        let c_eq = [1.0];
        let sol = solve_qp(
            &h,
            &g,
            &a_eq,
            &c_eq,
            &[],
            &[],
            &[0.0, 0.0],
            &[f64::NEG_INFINITY, f64::NEG_INFINITY],
            &[f64::INFINITY, f64::INFINITY],
        )
        .expect("consistent equality-constrained QP should solve");
        // KKT: p0 + 1 + lambda = 0, p1 + lambda = 0, p0 + p1 + 1 = 0
        // => p0 = -1 + p1, p0 + p1 = -1 => 2p1 - 1 = -1 => p1 = 0, p0 = -1
        assert!((sol.p[0] - (-1.0)).abs() < 1.0e-8, "p0 = {}", sol.p[0]);
        assert!(sol.p[1].abs() < 1.0e-8, "p1 = {}", sol.p[1]);
    }

    #[test]
    fn bound_constrained() {
        // min 0.5*p0^2 + 3*p0, solution without bounds: p0 = -3
        // with lower bound x + p >= -1 => p >= -1 (from x=0)
        let h = [1.0];
        let g = [3.0];
        let sol = solve_qp(
            &h,
            &g,
            &[],
            &[],
            &[],
            &[],
            &[0.0],
            &[-1.0],
            &[f64::INFINITY],
        )
        .expect("consistent bound-constrained QP should solve");
        assert!((sol.p[0] - (-1.0)).abs() < 1.0e-8, "p0 = {}", sol.p[0]);
    }

    #[test]
    fn singular_or_infeasible_qp_is_failure_not_zero_success() {
        let singular = solve_qp(
            &[0.0],
            &[1.0],
            &[],
            &[],
            &[],
            &[],
            &[0.0],
            &[f64::NEG_INFINITY],
            &[f64::INFINITY],
        );
        assert!(matches!(singular, Err(QpError::InvalidHessian)));

        let infeasible = solve_qp(
            &[1.0],
            &[0.0],
            &[],
            &[],
            &[1.0, -1.0],
            &[1.0, 1.0],
            &[0.0],
            &[f64::NEG_INFINITY],
            &[f64::INFINITY],
        );
        assert!(infeasible.is_err());
    }

    #[test]
    fn malformed_or_nonfinite_qp_input_is_rejected_before_matrix_indexing() {
        let malformed = solve_qp(
            &[1.0],
            &[0.0, 1.0],
            &[],
            &[],
            &[],
            &[],
            &[0.0, 0.0],
            &[f64::NEG_INFINITY; 2],
            &[f64::INFINITY; 2],
        );
        assert!(matches!(malformed, Err(QpError::InvalidDimensions(_))));

        let nonfinite = solve_qp(
            &[1.0],
            &[f64::NAN],
            &[],
            &[],
            &[],
            &[],
            &[0.0],
            &[f64::NEG_INFINITY],
            &[f64::INFINITY],
        );
        assert!(matches!(
            nonfinite,
            Err(QpError::NonFiniteInput { field: "g", .. })
        ));

        let invalid_bounds = solve_qp(&[1.0], &[0.0], &[], &[], &[], &[], &[0.0], &[2.0], &[1.0]);
        assert!(matches!(invalid_bounds, Err(QpError::InvalidBound { .. })));
    }
}
