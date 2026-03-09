use std::f64::consts::PI;

use super::helpers::{
    add3, clamp_unit, cross3, izzo_transfer_angle, lambert_geometry, minmax_distances, path_sign,
    scale3,
};
use super::request::LambertRequest;
use super::types::{LambertSolution, LambertSolveError, LambertSolverKind};

pub(crate) fn solve(request: &LambertRequest) -> Result<LambertSolution, LambertSolveError> {
    let tol = 1.0e-14;
    let geometry = lambert_geometry(request.r1, request.r2)?;
    let path_multiplier = path_sign(request.path);
    let dtheta = izzo_transfer_angle(request.path, geometry.base_angle);
    let revolutions = request.revolutions as f64;

    let velocity_scale = (request.mu / geometry.r1).sqrt();
    let time_scale = geometry.r1 / velocity_scale;
    let tf = request.tof_seconds / time_scale;

    let mr2 = geometry.r2 / geometry.r1;
    let chord = geometry.chord / geometry.r1;
    let semiperimeter = geometry.semiperimeter / geometry.r1;
    let a_min = geometry.minimum_energy_a / geometry.r1;
    let lambda = mr2.sqrt() * (0.5 * dtheta).cos() / semiperimeter;

    let logt = tf.ln();
    let (inn1, inn2) = if request.revolutions == 0 {
        (-0.5233_f64, 0.5233_f64)
    } else if super::helpers::is_left_branch(request.branch) {
        (-0.5234_f64, -0.2234_f64)
    } else {
        (0.7234_f64, 0.5234_f64)
    };
    let mut x1 = if request.revolutions == 0 {
        (1.0 + inn1).ln()
    } else {
        (inn1 * PI / 2.0).tan()
    };
    let mut x2 = if request.revolutions == 0 {
        (1.0 + inn2).ln()
    } else {
        (inn2 * PI / 2.0).tan()
    };

    let xx = [inn1, inn2];
    let aa = [a_min / (1.0 - xx[0] * xx[0]), a_min / (1.0 - xx[1] * xx[1])];
    let beta0 = [
        path_multiplier * 2.0 * ((semiperimeter - chord) / (2.0 * aa[0])).sqrt().asin(),
        path_multiplier * 2.0 * ((semiperimeter - chord) / (2.0 * aa[1])).sqrt().asin(),
    ];
    let alpha0 = [
        2.0 * clamp_unit(xx[0]).acos(),
        2.0 * clamp_unit(xx[1]).acos(),
    ];
    let y12 = [
        aa[0]
            * aa[0].sqrt()
            * ((alpha0[0] - alpha0[0].sin()) - (beta0[0] - beta0[0].sin())
                + 2.0 * PI * revolutions),
        aa[1]
            * aa[1].sqrt()
            * ((alpha0[1] - alpha0[1].sin()) - (beta0[1] - beta0[1].sin())
                + 2.0 * PI * revolutions),
    ];
    if y12.iter().any(|value| !value.is_finite() || *value <= 0.0) {
        return Err(LambertSolveError::numerical_failure(
            "Izzo initial time-of-flight estimate became invalid",
        ));
    }
    let mut y1 = if request.revolutions == 0 {
        y12[0].ln() - logt
    } else {
        y12[0] - tf
    };
    let mut y2 = if request.revolutions == 0 {
        y12[1].ln() - logt
    } else {
        y12[1] - tf
    };

    let mut iterations = 0_usize;
    let mut err = f64::INFINITY;
    let mut xnew = 0.0;
    while err > tol {
        iterations += 1;
        let denom = y2 - y1;
        if !denom.is_finite() || denom.abs() <= 1.0e-15 {
            return Err(LambertSolveError::numerical_failure(
                "Izzo iteration encountered a singular secant denominator",
            ));
        }
        xnew = (x1 * y2 - y1 * x2) / denom;
        let x = if request.revolutions == 0 {
            xnew.exp() - 1.0
        } else {
            xnew.atan() * 2.0 / PI
        };
        let a = a_min / (1.0 - x * x);
        let tof = if x < 1.0 {
            let beta = path_multiplier * 2.0 * ((semiperimeter - chord) / (2.0 * a)).sqrt().asin();
            let alpha = 2.0 * clamp_unit(x).acos();
            a * a.sqrt() * ((alpha - alpha.sin()) - (beta - beta.sin()) + 2.0 * PI * revolutions)
        } else {
            let alpha = 2.0 * x.acosh();
            let beta =
                path_multiplier * 2.0 * ((semiperimeter - chord) / (-2.0 * a)).sqrt().asinh();
            -a * (-a).sqrt() * ((alpha.sinh() - alpha) - (beta.sinh() - beta))
        };
        if !tof.is_finite() || tof <= 0.0 {
            return Err(LambertSolveError::numerical_failure(
                "Izzo iteration produced an invalid time of flight",
            ));
        }
        let ynew = if request.revolutions == 0 {
            tof.ln() - logt
        } else {
            tof - tf
        };
        x1 = x2;
        x2 = xnew;
        y1 = y2;
        y2 = ynew;
        err = (x1 - xnew).abs();
        if iterations > 15 {
            return Err(LambertSolveError::numerical_failure(
                "Izzo iteration did not converge within 15 iterations",
            ));
        }
    }

    let x = if request.revolutions == 0 {
        xnew.exp() - 1.0
    } else {
        xnew.atan() * 2.0 / PI
    };
    let a = a_min / (1.0 - x * x);
    let (eta, eta2) = if x < 1.0 {
        let beta = path_multiplier * 2.0 * ((semiperimeter - chord) / (2.0 * a)).sqrt().asin();
        let alpha = 2.0 * clamp_unit(x).acos();
        let psi = 0.5 * (alpha - beta);
        let eta2 = 2.0 * a * psi.sin().powi(2) / semiperimeter;
        (eta2.sqrt(), eta2)
    } else {
        let beta = path_multiplier * 2.0 * ((chord - semiperimeter) / (2.0 * a)).sqrt().asinh();
        let alpha = 2.0 * x.acosh();
        let psi = 0.5 * (alpha - beta);
        let eta2 = -2.0 * a * psi.sinh().powi(2) / semiperimeter;
        (eta2.sqrt(), eta2)
    };
    if !eta.is_finite() || eta <= 0.0 || !eta2.is_finite() || eta2 <= 0.0 {
        return Err(LambertSolveError::numerical_failure(
            "Izzo final conic reconstruction produced an invalid eta parameter",
        ));
    }

    let plane_normal = scale3(geometry.normal_unit, path_multiplier);
    let crsprd1 = cross3(plane_normal, geometry.r1_unit);
    let crsprd2 = cross3(plane_normal, geometry.r2_unit);
    let vr1 = (2.0 * lambda * a_min - lambda - x * eta) / (eta * a_min.sqrt());
    let vt1 = (mr2 / a_min / eta2 * (0.5 * dtheta).sin().powi(2)).sqrt();
    let vt2 = vt1 / mr2;
    let tan_half = (0.5 * dtheta).tan();
    if !tan_half.is_finite() || tan_half.abs() <= 1.0e-14 {
        return Err(LambertSolveError::degenerate_geometry(
            "Lambert transfer angle is too close to a singular half-angle",
        ));
    }
    let vr2 = (vt1 - vt2) / tan_half - vr1;
    let v1 = scale3(
        add3(scale3(geometry.r1_unit, vr1), scale3(crsprd1, vt1)),
        velocity_scale,
    );
    let v2 = scale3(
        add3(scale3(geometry.r2_unit, vr2), scale3(crsprd2, vt2)),
        velocity_scale,
    );

    Ok(LambertSolution {
        v1,
        v2,
        extremal_distances: minmax_distances(
            geometry.r1_vec,
            geometry.r1,
            geometry.r2_vec,
            geometry.r2,
            dtheta,
            a * geometry.r1,
            v1,
            v2,
            request.revolutions,
            request.mu,
        ),
        solver: LambertSolverKind::Izzo,
    })
}
