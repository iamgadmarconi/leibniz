/// Tisserand contour computation.
///
/// The Tisserand parameter for a heliocentric orbit with respect to a
/// planet p (coplanar case, i=0):
///
///   T = a_p / a + 2 * sqrt(a * (1 - e^2) / a_p)
///
/// For a given v-infinity at planet p:
///
///   v_inf^2 = v_p^2 * (3 - T)
///
/// where v_p = sqrt(mu_sun / a_p) is the planet's circular velocity.
///
/// Given v_inf at a planet, we can compute contours in the (r_p, r_a) plane:
/// for each periapsis radius r_p, find the corresponding apoapsis radius r_a
/// that satisfies the Tisserand constraint.
use super::types::{TisserandBodySpec, TisserandContour, TisserandGrid};
use crate::{
    dynamics::transfers::budget::TransferWorkBudget,
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        validation::require_all_finite,
    },
};

const AU_KM: f64 = 149_597_870.7;
const MU_SUN: f64 = 132_712_440_041.94;

/// Maximum iterations for the Newton solver in Tisserand r_a computation.
const NEWTON_MAX_ITER: usize = 50;
/// Convergence tolerance for the Newton solver (applied to step size).
const NEWTON_CONVERGENCE_TOL: f64 = 1e-6;
/// Tolerance for the final Tisserand parameter residual check.
const NEWTON_STEP_TOL: f64 = 1e-3;
/// Minimum positive radicand/derivative magnitude before the Newton step is
/// treated as numerically singular.
const NEWTON_SINGULAR_TOL: f64 = 1.0e-30;

/// Compute Tisserand contour grid for a single body.
///
/// Returns contours of constant v-infinity in the (r_p, r_a) plane
/// (expressed in AU).
///
/// `v_inf_range`: range of v-infinity values to compute (km/s)
/// `n_vinf`: number of v-infinity contours
/// `n_points`: number of points per contour
pub fn compute_tisserand_grid(
    body: &TisserandBodySpec,
    v_inf_range: [f64; 2],
    n_vinf: usize,
    n_points: usize,
) -> LeibnizResult<TisserandGrid> {
    validate_tisserand_work(1, n_vinf, n_points)?;
    body.validate()?;
    require_all_finite(&v_inf_range, "Tisserand v_inf_range")?;
    if v_inf_range[0] < 0.0 {
        return Err(LeibnizError::validation(
            "Tisserand v_inf_range lower bound must be nonnegative",
        ));
    }
    if v_inf_range[1] <= v_inf_range[0] {
        return Err(LeibnizError::validation(
            "Tisserand v_inf_range upper bound must exceed lower bound",
        ));
    }
    let a_p = body.semi_major_axis_km;
    let v_p = (MU_SUN / a_p).sqrt();

    let v_inf_step = if n_vinf > 1 {
        (v_inf_range[1] - v_inf_range[0]) / (n_vinf - 1) as f64
    } else {
        0.0
    };

    let mut contour_lines = Vec::with_capacity(n_vinf);

    for i in 0..n_vinf {
        let v_inf = v_inf_range[0] + i as f64 * v_inf_step;
        let contour = compute_single_contour(a_p, v_p, v_inf, n_points);
        contour_lines.push(contour);
    }

    Ok(TisserandGrid {
        body_id: body.body_id.clone(),
        v_inf_values: (0..n_vinf)
            .map(|i| v_inf_range[0] + i as f64 * v_inf_step)
            .collect(),
        contour_lines,
    })
}

fn validate_tisserand_work(body_count: usize, n_vinf: usize, n_points: usize) -> LeibnizResult<()> {
    let budget = TransferWorkBudget::default();
    let cells = budget.checked_grid_cells(
        "Tisserand contour grid",
        &[
            ("Tisserand body count", body_count, 0),
            ("Tisserand contour count", n_vinf, 1),
            ("Tisserand points per contour", n_points, 1),
        ],
    )?;
    budget.checked_solver_evaluations(
        "Tisserand Newton solve",
        &[
            ("contour grid cells", cells),
            ("Newton iteration limit", NEWTON_MAX_ITER),
        ],
    )?;
    Ok(())
}

/// Compute a single contour of constant v-infinity.
///
/// For a given v_inf at a planet with semi-major axis a_p and circular
/// velocity v_p:
///
/// T = 3 - (v_inf / v_p)^2
///
/// For the coplanar case, the orbit has semi-major axis a and eccentricity e:
///   T = a_p/a + 2*sqrt(a*(1-e^2)/a_p)
///
/// With r_p = a*(1-e) and r_a = a*(1+e):
///   a = (r_p + r_a) / 2
///   e = (r_a - r_p) / (r_a + r_p)
///   1 - e^2 = 4*r_p*r_a / (r_p + r_a)^2
///   sqrt(a*(1-e^2)/a_p) = sqrt(2*r_p*r_a / ((r_p+r_a)*a_p))
///
/// So: T = 2*a_p/(r_p+r_a) + 2*sqrt(2*r_p*r_a / ((r_p+r_a)*a_p))
///
/// Given r_p, solve for r_a.
fn compute_single_contour(a_p: f64, v_p: f64, v_inf: f64, n_points: usize) -> TisserandContour {
    let tisserand = 3.0 - (v_inf / v_p).powi(2);

    // r_p ranges from near the sun to roughly 2*a_p
    let r_p_min = 0.1 * AU_KM;
    let r_p_max = 3.0 * a_p;
    let r_p_step = (r_p_max - r_p_min) / (n_points - 1).max(1) as f64;

    let mut r_p_au = Vec::with_capacity(n_points);
    let mut r_a_au = Vec::with_capacity(n_points);

    for j in 0..n_points {
        let r_p = r_p_min + j as f64 * r_p_step;

        if let Some(r_a) = solve_ra_from_tisserand(tisserand, a_p, r_p)
            && r_a >= r_p
            && r_a.is_finite()
            && r_a < 100.0 * AU_KM
        {
            r_p_au.push(r_p / AU_KM);
            r_a_au.push(r_a / AU_KM);
        }
    }

    TisserandContour {
        v_inf,
        r_p_au,
        r_a_au,
    }
}

/// Solve for r_a given the Tisserand parameter and r_p.
///
/// T = 2*a_p/(r_p+r_a) + 2*sqrt(2*r_p*r_a / ((r_p+r_a)*a_p))
///
/// This is transcendental in r_a; solve via Newton's method.
fn solve_ra_from_tisserand(tisserand: f64, a_p: f64, r_p: f64) -> Option<f64> {
    if tisserand <= 0.0 || tisserand > 3.0 {
        return None;
    }

    // Initial guess: assume circular orbit, r_a = r_p
    let mut r_a = r_p.max(a_p);

    for _ in 0..NEWTON_MAX_ITER {
        let s = r_p + r_a;
        if s <= 0.0 {
            return None;
        }
        let prod = r_p * r_a;
        let sqrt_arg = 2.0 * prod / (s * a_p);
        if sqrt_arg < 0.0 {
            return None;
        }
        let sqrt_val = sqrt_arg.sqrt();
        let f_val = 2.0 * a_p / s + 2.0 * sqrt_val - tisserand;

        // Derivative with respect to r_a
        let df_ds = -2.0 * a_p / (s * s);
        let dsqrt_dra = if sqrt_arg > NEWTON_SINGULAR_TOL {
            r_p * r_p / (sqrt_val * s * s * a_p)
        } else {
            0.0
        };
        let df_dra = df_ds + 2.0 * dsqrt_dra;

        if df_dra.abs() < NEWTON_SINGULAR_TOL {
            break;
        }

        let delta = f_val / df_dra;
        r_a -= delta;

        if r_a < r_p * 0.5 {
            r_a = r_p;
        }

        if delta.abs() < NEWTON_CONVERGENCE_TOL {
            return Some(r_a);
        }
    }

    // Check if converged
    let s = r_p + r_a;
    let sqrt_arg = 2.0 * r_p * r_a / (s * a_p);
    if sqrt_arg < 0.0 {
        return None;
    }
    let t_check = 2.0 * a_p / s + 2.0 * sqrt_arg.sqrt();
    if (t_check - tisserand).abs() < NEWTON_STEP_TOL {
        Some(r_a)
    } else {
        None
    }
}

/// Compute Tisserand grids for multiple bodies.
pub fn compute_multi_body_grids(
    bodies: &[TisserandBodySpec],
    v_inf_range: [f64; 2],
    n_vinf: usize,
    n_points: usize,
) -> LeibnizResult<Vec<TisserandGrid>> {
    validate_tisserand_work(bodies.len(), n_vinf, n_points)?;
    bodies
        .iter()
        .map(|body| compute_tisserand_grid(body, v_inf_range, n_vinf, n_points))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dynamics::transfers::MAX_TRANSFER_AXIS_SAMPLES;

    #[test]
    fn rejects_limit_plus_one_before_contour_solver() {
        let invalid_body = TisserandBodySpec {
            body_id: crate::environment::bodies::BodyRegistryKey::from_static("earth"),
            semi_major_axis_km: -1.0,
            mu_body: -1.0,
            radius_km: -1.0,
        };
        let error =
            compute_tisserand_grid(&invalid_body, [1.0, 10.0], 1, MAX_TRANSFER_AXIS_SAMPLES + 1)
                .expect_err("unbounded contour work must fail before body or solver work");

        assert!(error.to_string().contains("supported limit"));
    }

    #[test]
    fn earth_contours_are_non_empty() {
        let earth = TisserandBodySpec {
            body_id: crate::environment::bodies::BodyRegistryKey::from_static("earth"),
            semi_major_axis_km: 149_597_870.7,
            mu_body: 398_600.435507,
            radius_km: 6378.137,
        };
        let grid = compute_tisserand_grid(&earth, [1.0, 10.0], 5, 50)
            .expect("bounded Earth grid should compute");
        assert_eq!(grid.contour_lines.len(), 5);
        for contour in &grid.contour_lines {
            assert!(
                !contour.r_p_au.is_empty(),
                "contour for v_inf={} should have points",
                contour.v_inf
            );
        }
    }

    #[test]
    fn rejects_negative_v_infinity_range() {
        let earth = TisserandBodySpec {
            body_id: crate::environment::bodies::BodyRegistryKey::from_static("earth"),
            semi_major_axis_km: 149_597_870.7,
            mu_body: 398_600.435507,
            radius_km: 6378.137,
        };

        let error = compute_tisserand_grid(&earth, [-1.0, 10.0], 5, 50)
            .expect_err("v-infinity is a magnitude and cannot be negative");
        assert!(error.to_string().contains("nonnegative"));
    }

    #[test]
    fn contours_have_ra_ge_rp() {
        let venus = TisserandBodySpec {
            body_id: crate::environment::bodies::BodyRegistryKey::from_static("venus"),
            semi_major_axis_km: 108_208_000.0,
            mu_body: 324_858.592,
            radius_km: 6051.8,
        };
        let grid = compute_tisserand_grid(&venus, [3.0, 8.0], 3, 30)
            .expect("bounded Venus grid should compute");
        for contour in &grid.contour_lines {
            for (rp, ra) in contour.r_p_au.iter().zip(&contour.r_a_au) {
                assert!(
                    ra >= rp || (ra - rp).abs() < 1.0e-6,
                    "r_a ({ra}) should be >= r_p ({rp}) for v_inf={}",
                    contour.v_inf
                );
            }
        }
    }
}
