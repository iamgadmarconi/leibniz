use std::f64::consts::PI;

use super::{
    helpers::{lambert_geometry, lancaster_transfer_angle, minmax_distances},
    request::LambertRequest,
    types::{LambertSolution, LambertSolveError, LambertSolver, LambertSolverKind, MultiRevBranch},
};
use crate::math::numerics::math::{add3, cross3, scale3};

/// Convergence tolerance for Halley iteration on the universal variable.
const HALLEY_CONVERGENCE_TOL: f64 = 1.0e-12;

/// When |x − 1| falls below this threshold the Lancaster-Blanchard T(x) function
/// switches to its sigma-series expansion to avoid the near-parabolic singularity.
const SERIES_EXPANSION_THRESHOLD: f64 = 1.0e-2;

const SIGMA_FACTORS: [f64; 25] = [
    4e-1,
    2.142857142857143e-001,
    4.629_629_629_629_63e-2,
    6.628787878787879e-003,
    7.211538461538461e-004,
    6.365_740_740_740_74e-5,
    4.741479925303455e-006,
    3.059406328320802e-007,
    1.742_836_409_255_06e-8,
    8.892477331109578e-010,
    4.110111531986532e-011,
    1.736709384841458e-012,
    6.759767240041426e-014,
    2.439123386614026e-015,
    8.203411614538007e-017,
    2.583771576869575e-018,
    7.652331327976716e-020,
    2.138860629743989e-021,
    5.659959451165552e-023,
    1.422104833817366e-024,
    3.401398483272306e-026,
    7.762544304774155e-028,
    1.693916882090479e-029,
    3.541_295_006_766_86e-31,
    7.105336187804402e-033,
];

/// Lancaster-Blanchard algorithm for Lambert's problem.
pub(crate) struct LancasterBlanchardSolver;

impl LambertSolver for LancasterBlanchardSolver {
    fn solve(&self, request: &LambertRequest) -> Result<LambertSolution, LambertSolveError> {
        solve(request)
    }
}

pub(crate) fn solve(request: &LambertRequest) -> Result<LambertSolution, LambertSolveError> {
    let tol = HALLEY_CONVERGENCE_TOL;
    let geometry = lambert_geometry(request.r1, request.r2)?;
    let dtheta = lancaster_transfer_angle(request.path, geometry.base_angle);
    let mut tangential1;
    let mut tangential2;
    if geometry.normal_unit[2] < 0.0 {
        tangential1 = cross3(geometry.r1_unit, geometry.normal_unit);
        tangential2 = cross3(geometry.r2_unit, geometry.normal_unit);
    } else {
        tangential1 = cross3(geometry.normal_unit, geometry.r1_unit);
        tangential2 = cross3(geometry.normal_unit, geometry.r2_unit);
    }
    if !request.prograde {
        tangential1 = scale3(tangential1, -1.0);
        tangential2 = scale3(tangential2, -1.0);
    }
    let c = geometry.chord;
    let s = geometry.semiperimeter;
    let revolutions = request.revolutions as f64;
    let longway = matches!(request.path, super::types::TransferPath::LongWay);
    let leftbranch = matches!(request.branch, MultiRevBranch::Left);

    let t = (8.0 * request.mu / s.powi(3)).sqrt() * request.tof_seconds;
    let q = (geometry.r1 * geometry.r2).sqrt() / s * (0.5 * dtheta).cos();
    let t0 = lancaster_blanchard(0.0, q, revolutions).0;
    let td = t0 - t;
    let phr = (2.0 * (1.0 - q * q).atan2(2.0 * q)).rem_euclid(2.0 * PI);

    let x0 = if request.revolutions == 0 {
        let x01 = t0 * td / (4.0 * t);
        let x0 = if td > 0.0 {
            x01
        } else {
            let x01 = td / (4.0 - td);
            let x02 = -(-td / (t + t0 / 2.0)).sqrt();
            let w = x01 + 1.7 * (2.0 - phr / PI).sqrt();
            let x03 = if w >= 0.0 {
                x01
            } else {
                x01 + (-w).powf(1.0 / 16.0) * (x02 - x01)
            };
            let lambda = 1.0 + x03 * (1.0 + x01) / 2.0 - 0.03 * x03 * x03 * (1.0 + x01).sqrt();
            lambda * x03
        };
        if x0 < -1.0 {
            return Err(LambertSolveError::no_solution(
                "Lambert problem has no single-revolution solution for the requested time of flight",
            ));
        }
        x0
    } else {
        let x_mpi = 4.0 / (3.0 * PI * (2.0 * revolutions + 1.0));
        let x_m0 = if phr < PI {
            x_mpi * (phr / PI).powf(1.0 / 8.0)
        } else if phr > PI {
            x_mpi * (2.0 - (2.0 - phr / PI).powf(1.0 / 8.0))
        } else {
            0.0
        };

        let mut x_m = x_m0;
        let mut tp = f64::INFINITY;
        let mut iterations = 0_usize;
        while tp.abs() > tol {
            iterations += 1;
            let (_, tp_cur, tpp_cur, tppp_cur) = lancaster_blanchard(x_m, q, revolutions);
            let previous = x_m;
            x_m -= 2.0 * tp_cur * tpp_cur / (2.0 * tpp_cur * tpp_cur - tp_cur * tppp_cur);
            if !iterations.is_multiple_of(7) {
                x_m = 0.5 * (previous + x_m);
            }
            tp = tp_cur;
            if iterations > 25 {
                return Err(LambertSolveError::numerical_failure(
                    "Lancaster-Blanchard minimization failed to converge",
                ));
            }
        }

        if !(-1.0..=1.0).contains(&x_m) {
            return Err(LambertSolveError::no_solution(
                "Lambert multi-revolution minimum lies outside the elliptic domain",
            ));
        }

        let tm = lancaster_blanchard(x_m, q, revolutions).0;
        if tm > t {
            return Err(LambertSolveError::no_solution(
                "Lambert problem has no solution above the multi-revolution minimum time",
            ));
        }

        let t_mtm = t - tm;
        let t0_mtm = t0 - tm;
        let (_, _, tpp, _) = lancaster_blanchard(x_m, q, revolutions);

        if !leftbranch {
            let x = (t_mtm / (tpp / 2.0 + t_mtm / (1.0 - x_m).powi(2))).sqrt();
            let mut w = x_m + x;
            w = 4.0 * w / (4.0 + t_mtm) + (1.0 - w).powi(2);
            let x0 = x
                * (1.0
                    - (1.0 + revolutions + (dtheta - 0.5)) / (1.0 + 0.15 * revolutions)
                        * x
                        * (w / 2.0 + 0.03 * x * w.sqrt()))
                + x_m;
            if x0 > 1.0 {
                return Err(LambertSolveError::no_solution(
                    "Lambert right-branch estimate lies outside the elliptic domain",
                ));
            }
            x0
        } else if td > 0.0 {
            x_m - (tm / (tpp / 2.0 - t_mtm * (tpp / 2.0 / t0_mtm - 1.0 / x_m.powi(2)))).sqrt()
        } else {
            let x00 = td / (4.0 - td);
            let w = x00 + 1.7 * (2.0 * (1.0 - phr)).sqrt();
            let x03 = if w >= 0.0 {
                x00
            } else {
                x00 - (-w).powf(1.0 / 16.0) * (x00 + (-td / (1.5 * t0 - td)).sqrt())
            };
            let w = 4.0 / (4.0 - td);
            let lambda = 1.0
                + (1.0 + revolutions + 0.24 * (dtheta - 0.5)) / (1.0 + 0.15 * revolutions)
                    * x03
                    * (w / 2.0 - 0.03 * x03 * w.sqrt());
            let x0 = x03 * lambda;
            if x0 < -1.0 {
                return Err(LambertSolveError::no_solution(
                    "Lambert left-branch estimate lies outside the elliptic domain",
                ));
            }
            x0
        }
    };

    let mut x = x0;
    let mut tx = f64::INFINITY;
    let mut iterations = 0_usize;
    while tx.abs() > tol {
        iterations += 1;
        let (mut value, tp, tpp, _) = lancaster_blanchard(x, q, revolutions);
        value -= t;
        let previous = x;
        x -= 2.0 * value * tp / (2.0 * tp * tp - value * tpp);
        if !iterations.is_multiple_of(7) {
            x = 0.5 * (previous + x);
        }
        tx = value;
        if iterations > 25 {
            return Err(LambertSolveError::numerical_failure(
                "Lancaster-Blanchard Halley iteration did not converge",
            ));
        }
    }

    let gamma = (request.mu * s / 2.0).sqrt();
    let (sigma, rho, z) = if c == 0.0 {
        (1.0, 0.0, x.abs())
    } else {
        (
            2.0 * (geometry.r1 * geometry.r2 / (c * c)).sqrt() * (0.5 * dtheta).sin(),
            (geometry.r1 - geometry.r2) / c,
            (1.0 + q * q * (x * x - 1.0)).sqrt(),
        )
    };

    let vr1 = gamma * ((q * z - x) - rho * (q * z + x)) / geometry.r1;
    let vr2 = -gamma * ((q * z - x) + rho * (q * z + x)) / geometry.r2;
    let vtan1 = sigma * gamma * (z + q * x) / geometry.r1;
    let vtan2 = sigma * gamma * (z + q * x) / geometry.r2;

    let v1 = add3(scale3(geometry.r1_unit, vr1), scale3(tangential1, vtan1));
    let v2 = add3(scale3(geometry.r2_unit, vr2), scale3(tangential2, vtan2));
    let a = s / (2.0 * (1.0 - x * x));
    let turn_angle = if longway {
        2.0 * PI - geometry.base_angle
    } else {
        geometry.base_angle
    };

    Ok(LambertSolution {
        v1,
        v2,
        extremal_distances: minmax_distances(
            geometry.r1_vec,
            geometry.r1,
            geometry.r2_vec,
            geometry.r2,
            turn_angle,
            a,
            v1,
            v2,
            request.revolutions,
            request.mu,
        ),
        solver: LambertSolverKind::LancasterBlanchard,
    })
}

#[cfg(test)]
mod tests {
    use super::solve;
    use crate::{
        dynamics::transfers::lambert::{
            request::LambertRequest,
            types::{MultiRevBranch, TransferPath},
        },
        math::numerics::math::{cross3, dot3},
    };

    #[test]
    fn matches_reference_short_way_prograde_solution() {
        let request = LambertRequest {
            r1: [5000.0, 10000.0, 2100.0],
            r2: [-14600.0, 2500.0, 7000.0],
            tof_seconds: 3600.0,
            revolutions: 0,
            mu: 398600.4418,
            prograde: true,
            path: TransferPath::ShortWay,
            branch: MultiRevBranch::Right,
        };

        let solution = solve(&request).expect("Lancaster-Blanchard solution should converge");
        let expected_v1 = [-5.992495020058077, 1.9253667141904018, 3.245638050488973];
        let expected_v2 = [-3.3124585029940894, -4.196619007811476, -0.3852890598361779];
        for (actual, expected) in solution.v1.into_iter().zip(expected_v1) {
            assert!(
                (actual - expected).abs() < 1.0e-8,
                "departure velocity drifted: got {actual}, expected {expected}"
            );
        }
        for (actual, expected) in solution.v2.into_iter().zip(expected_v2) {
            assert!(
                (actual - expected).abs() < 1.0e-8,
                "arrival velocity drifted: got {actual}, expected {expected}"
            );
        }
    }

    #[test]
    fn flips_angular_momentum_direction_for_retrograde_requests() {
        let base_request = LambertRequest {
            r1: [5000.0, 10000.0, 2100.0],
            r2: [-14600.0, 2500.0, 7000.0],
            tof_seconds: 3600.0,
            revolutions: 0,
            mu: 398600.4418,
            prograde: true,
            path: TransferPath::ShortWay,
            branch: MultiRevBranch::Right,
        };
        let prograde_solution = solve(&base_request).expect("prograde solution should converge");
        let retrograde_solution = solve(&LambertRequest {
            prograde: false,
            ..base_request.clone()
        })
        .expect("retrograde solution should converge");
        let plane_normal = cross3(base_request.r1, base_request.r2);
        let prograde_h = cross3(base_request.r1, prograde_solution.v1);
        let retrograde_h = cross3(base_request.r1, retrograde_solution.v1);

        assert!(
            dot3(prograde_h, plane_normal) > 0.0,
            "prograde solution should preserve the transfer plane orientation"
        );
        assert!(
            dot3(retrograde_h, plane_normal) < 0.0,
            "retrograde solution should flip the transfer plane orientation"
        );
    }
}

fn lancaster_blanchard(x: f64, q: f64, revolutions: f64) -> (f64, f64, f64, f64) {
    let mut x = x;
    if x < -1.0 {
        x = x.abs() - 2.0;
    } else if x == -1.0 {
        x += f64::EPSILON;
    }

    let e = x * x - 1.0;
    if x == 1.0 {
        let t = 4.0 / 3.0 * (1.0 - q.powi(3));
        let tp = 4.0 / 5.0 * (q.powi(5) - 1.0);
        let tpp = tp + 120.0 / 70.0 * (1.0 - q.powi(7));
        let tppp = 3.0 * (tpp - tp) + 2400.0 / 1080.0 * (q.powi(9) - 1.0);
        return (t, tp, tpp, tppp);
    }

    if (x - 1.0).abs() < SERIES_EXPANSION_THRESHOLD {
        let (sig1, dsig1, d2sig1, d3sig1) = sigmax(-e);
        let (sig2, dsig2, d2sig2, d3sig2) = sigmax(-e * q * q);
        let t = sig1 - q.powi(3) * sig2;
        let tp = 2.0 * x * (q.powi(5) * dsig2 - dsig1);
        let tpp = tp / x + 4.0 * x * x * (d2sig1 - q.powi(7) * d2sig2);
        let tppp = 3.0 * (tpp - tp / x) / x + 8.0 * x * x * (q.powi(9) * d3sig2 - d3sig1);
        return (t, tp, tpp, tppp);
    }

    let y = e.abs().sqrt();
    let z = (1.0 + q * q * e).sqrt();
    let f = y * (z - q * x);
    let g = x * z - q * e;
    let d = if e < 0.0 {
        f.atan2(g) + PI * revolutions
    } else if e == 0.0 {
        0.0
    } else {
        (f + g).max(0.0).ln()
    };

    let t = 2.0 * (x - q * z - d / y) / e;
    let tp = (4.0 - 4.0 * q.powi(3) * x / z - 3.0 * x * t) / e;
    let tpp =
        (-4.0 * q.powi(3) / z * (1.0 - q * q * x * x / z.powi(2)) - 3.0 * t - 3.0 * x * tp) / e;
    let tppp = (4.0 * q.powi(3) / z.powi(2)
        * ((1.0 - q * q * x * x / z.powi(2)) + 2.0 * q * q * x / z.powi(2) * (z - x))
        - 8.0 * tp
        - 7.0 * x * tpp)
        / e;
    (t, tp, tpp, tppp)
}

fn sigmax(y: f64) -> (f64, f64, f64, f64) {
    let mut powers = [0.0_f64; 25];
    let mut cur = y;
    for power in &mut powers {
        *power = cur;
        cur *= y;
    }

    let mut sig = 4.0 / 3.0;
    let mut dsigdx = 0.0;
    let mut d2sigdx2 = 0.0;
    let mut d3sigdx3 = 0.0;
    for (idx, coeff) in SIGMA_FACTORS.iter().enumerate() {
        let n = (idx + 1) as f64;
        sig += powers[idx] * coeff;

        let first_power = if idx == 0 { 1.0 } else { powers[idx - 1] };
        dsigdx += n * first_power * coeff;

        let second_factor = if idx == 0 {
            1.0 / y
        } else if idx == 1 {
            1.0
        } else {
            powers[idx - 2]
        };
        d2sigdx2 += n * (n - 1.0) * second_factor * coeff;

        let third_factor = if idx == 0 {
            1.0 / (y * y)
        } else if idx == 1 {
            1.0 / y
        } else if idx == 2 {
            1.0
        } else {
            powers[idx - 3]
        };
        d3sigdx3 += n * (n - 1.0) * (n - 2.0) * third_factor * coeff;
    }
    (sig, dsigdx, d2sigdx2, d3sigdx3)
}
