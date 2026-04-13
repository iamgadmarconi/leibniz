use std::f64::consts::PI;

use super::{
    helpers::{izzo_transfer_angle, lambert_geometry, minmax_distances},
    request::LambertRequest,
    types::{LambertSolution, LambertSolveError, LambertSolver, LambertSolverKind, TransferPath},
};
use crate::math::numerics::math::{add3, cross3, scale3};

const MAX_ITERATIONS: usize = 35;
const RTOL: f64 = 1.0e-8;

/// Izzo's algorithm for Lambert's problem.
pub(crate) struct IzzoSolver;

impl LambertSolver for IzzoSolver {
    fn solve(&self, request: &LambertRequest) -> Result<LambertSolution, LambertSolveError> {
        solve(request)
    }
}

pub(crate) fn solve(request: &LambertRequest) -> Result<LambertSolution, LambertSolveError> {
    let geometry = lambert_geometry(request.r1, request.r2)?;
    let c_norm = geometry.chord;
    let r1_norm = geometry.r1;
    let r2_norm = geometry.r2;
    let s = geometry.semiperimeter;

    let mut ll = (1.0 - (c_norm / s).min(1.0)).sqrt();
    if !ll.is_finite() || ll.abs() >= 1.0 {
        return Err(LambertSolveError::degenerate_geometry(
            "Lambert geometry produced an invalid Izzo lambda parameter",
        ));
    }

    let mut tangential1;
    let mut tangential2;
    if geometry.normal_unit[2] < 0.0 {
        ll = -ll;
        tangential1 = cross3(geometry.r1_unit, geometry.normal_unit);
        tangential2 = cross3(geometry.r2_unit, geometry.normal_unit);
    } else {
        tangential1 = cross3(geometry.normal_unit, geometry.r1_unit);
        tangential2 = cross3(geometry.normal_unit, geometry.r2_unit);
    }

    if !request.prograde {
        ll = -ll;
        tangential1 = scale3(tangential1, -1.0);
        tangential2 = scale3(tangential2, -1.0);
    }
    if matches!(request.path, TransferPath::LongWay) {
        ll = -ll;
        tangential1 = scale3(tangential1, -1.0);
        tangential2 = scale3(tangential2, -1.0);
    }

    let non_dimensional_tof = (2.0 * request.mu / s.powi(3)).sqrt() * request.tof_seconds;
    let low_path = !super::helpers::is_left_branch(request.branch);
    let (x, y) = find_xy(ll, non_dimensional_tof, request.revolutions, low_path)?;

    let gamma = (request.mu * s / 2.0).sqrt();
    let rho = (r1_norm - r2_norm) / c_norm;
    let sigma2 = 1.0 - rho * rho;
    if !sigma2.is_finite() || sigma2 <= 0.0 {
        return Err(LambertSolveError::degenerate_geometry(
            "Lambert geometry produced an invalid Izzo sigma parameter",
        ));
    }
    let sigma = sigma2.sqrt();

    let vr1 = gamma * ((ll * y - x) - rho * (ll * y + x)) / r1_norm;
    let vr2 = -gamma * ((ll * y - x) + rho * (ll * y + x)) / r2_norm;
    let vt1 = gamma * sigma * (y + ll * x) / r1_norm;
    let vt2 = gamma * sigma * (y + ll * x) / r2_norm;

    let v1 = add3(scale3(geometry.r1_unit, vr1), scale3(tangential1, vt1));
    let v2 = add3(scale3(geometry.r2_unit, vr2), scale3(tangential2, vt2));

    let dtheta = izzo_transfer_angle(request.path, geometry.base_angle);
    let a = s / (2.0 * (1.0 - x * x));

    Ok(LambertSolution {
        v1,
        v2,
        extremal_distances: minmax_distances(
            geometry.r1_vec,
            geometry.r1,
            geometry.r2_vec,
            geometry.r2,
            dtheta,
            a,
            v1,
            v2,
            request.revolutions,
            request.mu,
        ),
        solver: LambertSolverKind::Izzo,
    })
}

fn find_xy(
    ll: f64,
    tof: f64,
    revolutions: usize,
    low_path: bool,
) -> Result<(f64, f64), LambertSolveError> {
    if ll.abs() >= 1.0 {
        return Err(LambertSolveError::degenerate_geometry(
            "Izzo lambda must satisfy |lambda| < 1",
        ));
    }
    if !tof.is_finite() || tof <= 0.0 {
        return Err(LambertSolveError::numerical_failure(
            "Lambert time of flight must be positive",
        ));
    }

    let m_max = max_revolutions(ll, tof)?;
    if revolutions > m_max {
        return Err(LambertSolveError::no_solution(
            "No feasible Izzo solution for the requested revolution count",
        ));
    }

    let x0 = initial_guess(tof, ll, revolutions, low_path)?;
    let x = householder(x0, tof, ll, revolutions)?;
    let y = compute_y(x, ll)?;
    Ok((x, y))
}

fn max_revolutions(ll: f64, tof: f64) -> Result<usize, LambertSolveError> {
    let mut m_max = (tof / PI).floor().max(0.0) as usize;
    let t00 = ll.acos() + ll * (1.0 - ll * ll).sqrt();
    if tof < t00 + (m_max as f64) * PI && m_max > 0 {
        let (_, t_min) = compute_t_min(ll, m_max)?;
        if tof < t_min {
            m_max = m_max.saturating_sub(1);
        }
    }
    Ok(m_max)
}

fn compute_y(x: f64, ll: f64) -> Result<f64, LambertSolveError> {
    let radicand = 1.0 - ll * ll * (1.0 - x * x);
    if !radicand.is_finite() || radicand < 0.0 {
        return Err(LambertSolveError::numerical_failure(
            "Izzo y reconstruction became invalid",
        ));
    }
    Ok(radicand.sqrt())
}

fn compute_psi(x: f64, y: f64, ll: f64) -> f64 {
    if (-1.0..1.0).contains(&x) {
        (x * y + ll * (1.0 - x * x)).clamp(-1.0, 1.0).acos()
    } else if x > 1.0 {
        ((y - x * ll) * (x * x - 1.0).sqrt()).asinh()
    } else {
        0.0
    }
}

fn tof_equation(x: f64, tof: f64, ll: f64, revolutions: usize) -> Result<f64, LambertSolveError> {
    let y = compute_y(x, ll)?;
    tof_equation_y(x, y, tof, ll, revolutions)
}

fn tof_equation_y(
    x: f64,
    y: f64,
    tof: f64,
    ll: f64,
    revolutions: usize,
) -> Result<f64, LambertSolveError> {
    let t_equation = if revolutions == 0 && x > 0.6_f64.sqrt() && x < 1.4_f64.sqrt() {
        let eta = y - ll * x;
        let s1 = 0.5 * (1.0 - ll - x * eta);
        let q = 4.0 / 3.0 * hyp2f1b(s1);
        0.5 * (eta.powi(3) * q + 4.0 * ll * eta)
    } else {
        let psi = compute_psi(x, y, ll);
        let one_minus_x2 = 1.0 - x * x;
        let root = one_minus_x2.abs().sqrt();
        if !root.is_finite() || root == 0.0 {
            return Err(LambertSolveError::numerical_failure(
                "Izzo time-of-flight equation encountered a singular root",
            ));
        }
        ((psi + (revolutions as f64) * PI) / root - x + ll * y) / one_minus_x2
    };
    Ok(t_equation - tof)
}

fn tof_equation_p(x: f64, y: f64, tof: f64, ll: f64) -> Result<f64, LambertSolveError> {
    let denom = 1.0 - x * x;
    if !denom.is_finite() || denom == 0.0 || !y.is_finite() || y == 0.0 {
        return Err(LambertSolveError::numerical_failure(
            "Izzo first derivative encountered a singular denominator",
        ));
    }
    Ok((3.0 * tof * x - 2.0 + 2.0 * ll.powi(3) * x / y) / denom)
}

fn tof_equation_p2(
    x: f64,
    y: f64,
    tof: f64,
    d_tof: f64,
    ll: f64,
) -> Result<f64, LambertSolveError> {
    let denom = 1.0 - x * x;
    if !denom.is_finite() || denom == 0.0 || !y.is_finite() || y == 0.0 {
        return Err(LambertSolveError::numerical_failure(
            "Izzo second derivative encountered a singular denominator",
        ));
    }
    Ok((3.0 * tof + 5.0 * x * d_tof + 2.0 * (1.0 - ll * ll) * ll.powi(3) / y.powi(3)) / denom)
}

fn tof_equation_p3(
    x: f64,
    y: f64,
    d_tof: f64,
    dd_tof: f64,
    ll: f64,
) -> Result<f64, LambertSolveError> {
    let denom = 1.0 - x * x;
    if !denom.is_finite() || denom == 0.0 || !y.is_finite() || y == 0.0 {
        return Err(LambertSolveError::numerical_failure(
            "Izzo third derivative encountered a singular denominator",
        ));
    }
    Ok(
        (7.0 * x * dd_tof + 8.0 * d_tof - 6.0 * (1.0 - ll * ll) * ll.powi(5) * x / y.powi(5))
            / denom,
    )
}

fn compute_t_min(ll: f64, revolutions: usize) -> Result<(f64, f64), LambertSolveError> {
    if (ll - 1.0).abs() <= 1.0e-15 {
        let x_t_min = 0.0;
        let t_min = tof_equation(x_t_min, 0.0, ll, revolutions)?;
        Ok((x_t_min, t_min))
    } else if revolutions == 0 {
        Ok((f64::INFINITY, 0.0))
    } else {
        let x_i = 0.1;
        let t_i = tof_equation(x_i, 0.0, ll, revolutions)?;
        let x_t_min = halley(x_i, t_i, ll)?;
        let t_min = tof_equation(x_t_min, 0.0, ll, revolutions)?;
        Ok((x_t_min, t_min))
    }
}

fn initial_guess(
    tof: f64,
    ll: f64,
    revolutions: usize,
    low_path: bool,
) -> Result<f64, LambertSolveError> {
    if revolutions == 0 {
        let t0 = ll.acos() + ll * (1.0 - ll.powi(2)).sqrt();
        let t1 = 2.0 * (1.0 - ll.powi(3)) / 3.0;
        let x0 = if tof >= t0 {
            (t0 / tof).powf(2.0 / 3.0) - 1.0
        } else if tof < t1 {
            2.5 * t1 / tof * (t1 - tof) / (1.0 - ll.powi(5)) + 1.0
        } else {
            (2.0_f64.ln() * (tof / t0).ln() / (t1 / t0).ln()).exp() - 1.0
        };
        Ok(x0)
    } else {
        let m = revolutions as f64;
        let left = ((((m + 1.0) * PI) / (8.0 * tof)).powf(2.0 / 3.0) - 1.0)
            / ((((m + 1.0) * PI) / (8.0 * tof)).powf(2.0 / 3.0) + 1.0);
        let right = (((8.0 * tof) / (m * PI)).powf(2.0 / 3.0) - 1.0)
            / (((8.0 * tof) / (m * PI)).powf(2.0 / 3.0) + 1.0);
        Ok(if low_path {
            left.max(right)
        } else {
            left.min(right)
        })
    }
}

fn halley(x0: f64, tof: f64, ll: f64) -> Result<f64, LambertSolveError> {
    let mut current = x0;
    for _ in 0..MAX_ITERATIONS {
        let y = compute_y(current, ll)?;
        let d1 = tof_equation_p(current, y, tof, ll)?;
        let d2 = tof_equation_p2(current, y, tof, d1, ll)?;
        if d2 == 0.0 {
            return Err(LambertSolveError::numerical_failure(
                "Izzo Halley iteration encountered a zero second derivative",
            ));
        }
        let d3 = tof_equation_p3(current, y, d1, d2, ll)?;
        let denom = 2.0 * d2 * d2 - d1 * d3;
        if !denom.is_finite() || denom == 0.0 {
            return Err(LambertSolveError::numerical_failure(
                "Izzo Halley iteration encountered a singular denominator",
            ));
        }
        let next = current - 2.0 * d1 * d2 / denom;
        if (next - current).abs() < RTOL {
            return Ok(next);
        }
        current = next;
    }
    Err(LambertSolveError::numerical_failure(
        "Izzo minimum-time Halley iteration failed to converge",
    ))
}

fn householder(x0: f64, tof: f64, ll: f64, revolutions: usize) -> Result<f64, LambertSolveError> {
    let mut current = x0;
    for _ in 0..MAX_ITERATIONS {
        let y = compute_y(current, ll)?;
        let fval = tof_equation_y(current, y, tof, ll, revolutions)?;
        let t = fval + tof;
        let d1 = tof_equation_p(current, y, t, ll)?;
        let d2 = tof_equation_p2(current, y, t, d1, ll)?;
        let d3 = tof_equation_p3(current, y, d1, d2, ll)?;
        let denom = d1 * (d1 * d1 - fval * d2) + d3 * fval * fval / 6.0;
        if !denom.is_finite() || denom == 0.0 {
            return Err(LambertSolveError::numerical_failure(
                "Izzo Householder iteration encountered a singular denominator",
            ));
        }
        let next = current - fval * ((d1 * d1 - fval * d2 / 2.0) / denom);
        if (next - current).abs() < RTOL {
            return Ok(next);
        }
        current = next;
    }
    Err(LambertSolveError::numerical_failure(
        "Izzo Householder iteration failed to converge",
    ))
}

fn hyp2f1b(x: f64) -> f64 {
    if x >= 1.0 {
        return f64::INFINITY;
    }
    let mut result = 1.0;
    let mut term = 1.0;
    let mut i = 0.0;
    loop {
        term *= (3.0 + i) * (1.0 + i) / (2.5 + i) * x / (i + 1.0);
        let previous = result;
        result += term;
        if previous == result {
            return result;
        }
        i += 1.0;
        if i > 10_000.0 {
            return result;
        }
    }
}
