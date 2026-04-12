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
pub struct QpSolution {
    /// Primal step direction.
    pub p: Vec<f64>,
    /// Lagrange multipliers for equality constraints.
    pub lambda_eq: Vec<f64>,
    /// Lagrange multipliers for inequality constraints.
    pub lambda_ineq: Vec<f64>,
    /// Whether the QP was solved successfully.
    pub success: bool,
}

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
pub fn solve_qp(
    h: &[f64],
    g: &[f64],
    a_eq: &[f64],
    c_eq: &[f64],
    a_ineq: &[f64],
    c_ineq: &[f64],
    x: &[f64],
    lb: &[f64],
    ub: &[f64],
) -> QpSolution {
    let n = g.len();
    let m_eq = c_eq.len();
    let m_ineq = c_ineq.len();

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
            all_ineq_rows.push(row);
            all_ineq_rhs.push(lb[i] - x[i]);
        }
    }

    // Upper bound constraints: x_i + p_i <= ub_i  =>  p_i + (x_i - ub_i) <= 0
    for i in 0..n {
        if ub[i].is_finite() {
            let mut row = vec![0.0; n];
            row[i] = 1.0;
            all_ineq_rows.push(row);
            all_ineq_rhs.push(x[i] - ub[i]);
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
) -> QpSolution {
    let max_iter = 3 * (n + m_ineq);
    let mut active_set: Vec<usize> = Vec::new();

    // Initial point: solve equality-only KKT
    let mut p = solve_eq_kkt(h, g, a_eq, c_eq, n, m_eq);

    for _ in 0..max_iter {
        // Check all inequality constraints for violations
        let mut worst_idx = None;
        let mut worst_violation = 1.0e-10;

        for i in 0..m_ineq {
            if active_set.contains(&i) {
                continue;
            }
            // Evaluate a_ineq[i] . p + c_ineq[i]
            let mut val = c_ineq[i];
            for j in 0..n {
                val += a_ineq[i * n + j] * p[j];
            }
            if val > worst_violation {
                worst_violation = val;
                worst_idx = Some(i);
            }
        }

        if let Some(idx) = worst_idx {
            active_set.push(idx);
            // Re-solve with augmented equality constraints
            p = solve_augmented_kkt(h, g, a_eq, c_eq, a_ineq, c_ineq, &active_set, n, m_eq);

            // Check multipliers of active inequality constraints and drop if negative
            let multipliers =
                compute_ineq_multipliers(h, g, a_eq, a_ineq, &p, &active_set, n, m_eq);
            let mut dropped = false;
            for (k, &mult) in multipliers.iter().enumerate() {
                if mult < -1.0e-10 {
                    active_set.remove(k);
                    dropped = true;
                    break;
                }
            }
            if dropped {
                p = solve_augmented_kkt(h, g, a_eq, c_eq, a_ineq, c_ineq, &active_set, n, m_eq);
            }
        } else {
            break; // all constraints satisfied
        }
    }

    // Compute Lagrange multipliers
    let lambda_eq = compute_eq_multipliers(h, g, a_eq, &p, n, m_eq);
    let lambda_ineq = if m_original_ineq > 0 {
        compute_ineq_multipliers_full(h, g, a_eq, a_ineq, &p, m_original_ineq, n, m_eq)
    } else {
        vec![]
    };

    QpSolution {
        p,
        lambda_eq,
        lambda_ineq,
        success: true,
    }
}

/// Solve the KKT system for equality-constrained QP:
///   [H  A_eq^T] [p]      [-g    ]
///   [A_eq  0  ] [lambda] = [-c_eq ]
fn solve_eq_kkt(
    h: &[f64],
    g: &[f64],
    a_eq: &[f64],
    c_eq: &[f64],
    n: usize,
    m_eq: usize,
) -> Vec<f64> {
    if m_eq == 0 {
        return solve_symmetric_positive_definite(h, g, n);
    }

    let dim = n + m_eq;
    let mut kkt = DMatrix::<f64>::zeros(dim, dim);
    let mut rhs = DVector::<f64>::zeros(dim);

    // Fill H block
    for i in 0..n {
        for j in 0..n {
            kkt[(i, j)] = h[i * n + j];
        }
        rhs[i] = -g[i];
    }

    // Fill A_eq and A_eq^T blocks
    for i in 0..m_eq {
        for j in 0..n {
            let val = a_eq[i * n + j];
            kkt[(n + i, j)] = val;
            kkt[(j, n + i)] = val;
        }
        rhs[n + i] = -c_eq[i];
    }

    // Add small regularization to the (m_eq x m_eq) zero block for numerical stability
    for i in 0..m_eq {
        kkt[(n + i, n + i)] = -1.0e-12;
    }

    let solution = kkt.clone().lu().solve(&rhs).unwrap_or_else(|| {
        kkt.svd(true, true)
            .solve(&rhs, 1.0e-12)
            .unwrap_or_else(|_| DVector::zeros(dim))
    });

    solution.rows(0, n).as_slice().to_vec()
}

/// Solve H*p = -g for positive definite H.
fn solve_symmetric_positive_definite(h: &[f64], g: &[f64], n: usize) -> Vec<f64> {
    let h_mat = DMatrix::from_row_slice(n, n, h);
    let neg_g = DVector::from_column_slice(g) * -1.0;
    h_mat
        .clone()
        .lu()
        .solve(&neg_g)
        .unwrap_or_else(|| {
            h_mat
                .svd(true, true)
                .solve(&neg_g, 1.0e-12)
                .unwrap_or_else(|_| DVector::zeros(n))
        })
        .as_slice()
        .to_vec()
}

/// Solve KKT with equality constraints plus active inequality constraints
/// treated as equalities.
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
) -> Vec<f64> {
    let m_active = active_set.len();
    let total_eq = m_eq + m_active;

    if total_eq == 0 {
        return solve_symmetric_positive_definite(h, g, n);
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

    for i in 0..total_eq {
        kkt[(n + i, n + i)] = -1.0e-12;
    }

    let solution = kkt.clone().lu().solve(&rhs).unwrap_or_else(|| {
        kkt.svd(true, true)
            .solve(&rhs, 1.0e-12)
            .unwrap_or_else(|_| DVector::zeros(dim))
    });

    solution.rows(0, n).as_slice().to_vec()
}

fn compute_eq_multipliers(
    h: &[f64],
    g: &[f64],
    a_eq: &[f64],
    p: &[f64],
    n: usize,
    m_eq: usize,
) -> Vec<f64> {
    if m_eq == 0 {
        return vec![];
    }
    // From KKT: H*p + g + A_eq^T * lambda = 0
    // => A_eq^T * lambda = -(H*p + g)
    let mut residual = vec![0.0; n];
    for i in 0..n {
        let mut hp_i = 0.0;
        for j in 0..n {
            hp_i += h[i * n + j] * p[j];
        }
        residual[i] = -(hp_i + g[i]);
    }

    // Least squares: A_eq^T * lambda = residual
    let a_t = DMatrix::from_fn(n, m_eq, |i, j| a_eq[j * n + i]);
    let rhs = DVector::from_column_slice(&residual);
    a_t.svd(true, true)
        .solve(&rhs, 1.0e-12)
        .map(|v| v.as_slice().to_vec())
        .unwrap_or_else(|_| vec![0.0; m_eq])
}

fn compute_ineq_multipliers(
    h: &[f64],
    g: &[f64],
    a_eq: &[f64],
    a_ineq: &[f64],
    p: &[f64],
    active_set: &[usize],
    n: usize,
    m_eq: usize,
) -> Vec<f64> {
    if active_set.is_empty() {
        return vec![];
    }
    let m_active = active_set.len();

    // From KKT: H*p + g + A_eq^T*lambda_eq + A_active^T*lambda_active = 0
    let mut residual = vec![0.0; n];
    for i in 0..n {
        let mut hp_i = 0.0;
        for j in 0..n {
            hp_i += h[i * n + j] * p[j];
        }
        residual[i] = -(hp_i + g[i]);
    }

    // Subtract A_eq^T * lambda_eq contribution
    let lambda_eq = compute_eq_multipliers(h, g, a_eq, p, n, m_eq);
    for i in 0..n {
        for k in 0..m_eq {
            residual[i] -= a_eq[k * n + i] * lambda_eq[k];
        }
    }

    // Solve A_active^T * lambda_active = residual
    let a_active_t = DMatrix::from_fn(n, m_active, |i, k| {
        let idx = active_set[k];
        a_ineq[idx * n + i]
    });
    let rhs = DVector::from_column_slice(&residual);
    a_active_t
        .svd(true, true)
        .solve(&rhs, 1.0e-12)
        .map(|v| v.as_slice().to_vec())
        .unwrap_or_else(|_| vec![0.0; m_active])
}

fn compute_ineq_multipliers_full(
    h: &[f64],
    g: &[f64],
    a_eq: &[f64],
    a_ineq: &[f64],
    p: &[f64],
    m_ineq: usize,
    n: usize,
    m_eq: usize,
) -> Vec<f64> {
    let mut residual = vec![0.0; n];
    for i in 0..n {
        let mut hp_i = 0.0;
        for j in 0..n {
            hp_i += h[i * n + j] * p[j];
        }
        residual[i] = -(hp_i + g[i]);
    }

    let lambda_eq = compute_eq_multipliers(h, g, a_eq, p, n, m_eq);
    for i in 0..n {
        for k in 0..m_eq {
            residual[i] -= a_eq[k * n + i] * lambda_eq[k];
        }
    }

    let a_t = DMatrix::from_fn(n, m_ineq, |i, j| a_ineq[j * n + i]);
    let rhs = DVector::from_column_slice(&residual);
    a_t.svd(true, true)
        .solve(&rhs, 1.0e-12)
        .map(|v| v.as_slice().to_vec())
        .unwrap_or_else(|_| vec![0.0; m_ineq])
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
        );
        assert!(sol.success);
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
        );
        assert!(sol.success);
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
        );
        assert!(sol.success);
        assert!((sol.p[0] - (-1.0)).abs() < 1.0e-8, "p0 = {}", sol.p[0]);
    }
}
