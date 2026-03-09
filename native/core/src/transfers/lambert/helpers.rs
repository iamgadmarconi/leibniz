use std::f64::consts::PI;

use super::types::{LambertSolveError, MultiRevBranch, TransferPath};

#[derive(Debug, Clone)]
pub(crate) struct LambertGeometry {
    pub r1_vec: [f64; 3],
    pub r2_vec: [f64; 3],
    pub r1: f64,
    pub r2: f64,
    pub r1_unit: [f64; 3],
    pub r2_unit: [f64; 3],
    pub base_angle: f64,
    pub chord: f64,
    pub semiperimeter: f64,
    pub minimum_energy_a: f64,
    pub normal_unit: [f64; 3],
    pub tangential1: [f64; 3],
    pub tangential2: [f64; 3],
}

pub(crate) fn clamp_unit(value: f64) -> f64 {
    value.clamp(-1.0, 1.0)
}

pub(crate) fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

pub(crate) fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

pub(crate) fn norm3(value: [f64; 3]) -> f64 {
    dot3(value, value).sqrt()
}

pub(crate) fn scale3(value: [f64; 3], scale: f64) -> [f64; 3] {
    [value[0] * scale, value[1] * scale, value[2] * scale]
}

pub(crate) fn add3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

pub(crate) fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

pub(crate) fn path_sign(path: TransferPath) -> f64 {
    match path {
        TransferPath::ShortWay => 1.0,
        TransferPath::LongWay => -1.0,
    }
}

pub(crate) fn is_left_branch(branch: MultiRevBranch) -> bool {
    matches!(branch, MultiRevBranch::Left)
}

pub(crate) fn izzo_transfer_angle(path: TransferPath, base_angle: f64) -> f64 {
    match path {
        TransferPath::ShortWay => base_angle,
        TransferPath::LongWay => 2.0 * PI - base_angle,
    }
}

pub(crate) fn lancaster_transfer_angle(path: TransferPath, base_angle: f64) -> f64 {
    match path {
        TransferPath::ShortWay => base_angle,
        TransferPath::LongWay => base_angle - 2.0 * PI,
    }
}

pub(crate) fn lambert_geometry(
    r1_vec: [f64; 3],
    r2_vec: [f64; 3],
) -> Result<LambertGeometry, LambertSolveError> {
    let r1 = norm3(r1_vec);
    let r2 = norm3(r2_vec);
    if r1 <= 0.0 || r2 <= 0.0 {
        return Err(LambertSolveError::degenerate_geometry(
            "Lambert endpoint position vectors must be non-zero",
        ));
    }
    let r1_unit = scale3(r1_vec, 1.0 / r1);
    let r2_unit = scale3(r2_vec, 1.0 / r2);
    let cos_dtheta = clamp_unit(dot3(r1_unit, r2_unit));
    let base_angle = cos_dtheta.acos();
    let cross = cross3(r1_vec, r2_vec);
    let cross_mag = norm3(cross);
    let singular_cross_tol = f64::EPSILON * r1 * r2;
    if !cross_mag.is_finite() || cross_mag <= singular_cross_tol {
        return Err(LambertSolveError::degenerate_geometry(
            "Lambert geometry is singular or nearly singular; transfer plane is undefined",
        ));
    }
    let normal_unit = scale3(cross, 1.0 / cross_mag);
    let tangential1 = cross3(normal_unit, r1_unit);
    let tangential2 = cross3(normal_unit, r2_unit);
    let chord = norm3(sub3(r2_vec, r1_vec));
    let semiperimeter = 0.5 * (r1 + r2 + chord);
    let minimum_energy_a = 0.5 * semiperimeter;
    if !minimum_energy_a.is_finite() || minimum_energy_a <= 0.0 {
        return Err(LambertSolveError::degenerate_geometry(
            "Lambert geometry produced an invalid minimum-energy semimajor axis",
        ));
    }
    Ok(LambertGeometry {
        r1_vec,
        r2_vec,
        r1,
        r2,
        r1_unit,
        r2_unit,
        base_angle,
        chord,
        semiperimeter,
        minimum_energy_a,
        normal_unit,
        tangential1,
        tangential2,
    })
}

fn sign_with_zero(value: f64) -> f64 {
    if value > 0.0 {
        1.0
    } else if value < 0.0 {
        -1.0
    } else {
        0.0
    }
}

pub(crate) fn minmax_distances(
    r1_vec: [f64; 3],
    r1: f64,
    r2_vec: [f64; 3],
    r2: f64,
    turn_angle: f64,
    a: f64,
    v1: [f64; 3],
    v2: [f64; 3],
    revolutions: usize,
    mu: f64,
) -> [f64; 2] {
    let mut minimum_distance = r1.min(r2);
    let mut maximum_distance = r1.max(r2);
    let longway = turn_angle.abs() > PI;

    let v1_sq = dot3(v1, v1);
    let v1_dot_r1 = dot3(v1, r1_vec);
    let evec = sub3(
        scale3(sub3(scale3(r1_vec, v1_sq), scale3(v1, v1_dot_r1)), 1.0 / mu),
        scale3(r1_vec, 1.0 / r1),
    );
    let e = norm3(evec);
    if !e.is_finite() {
        return [minimum_distance, maximum_distance];
    }

    let pericenter = a * (1.0 - e);
    let apocenter = if e < 1.0 {
        a * (1.0 + e)
    } else {
        f64::INFINITY
    };

    if revolutions > 0 {
        return [pericenter, apocenter];
    }
    if e <= 1.0e-14 {
        let circular_radius = if a.is_finite() && a > 0.0 {
            a
        } else {
            minimum_distance
        };
        return [circular_radius, circular_radius];
    }

    let ehat = scale3(evec, 1.0 / e);
    let r1hat = scale3(r1_vec, 1.0 / r1);
    let r2hat = scale3(r2_vec, 1.0 / r2);

    let pm1 = sign_with_zero(r1 * r1 * dot3(evec, v1) - dot3(r1_vec, evec) * dot3(r1_vec, v1));
    let pm2 = sign_with_zero(r2 * r2 * dot3(evec, v2) - dot3(r2_vec, evec) * dot3(r2_vec, v2));
    let theta1 = pm1 * clamp_unit(dot3(r1hat, ehat)).acos();
    let theta2 = pm2 * clamp_unit(dot3(r2hat, ehat)).acos();

    if theta1 * theta2 < 0.0 {
        let angle_sum = theta1.abs() + theta2.abs();
        let tol = 5.0 * f64::EPSILON * turn_angle.abs().max(1.0);
        if (angle_sum - turn_angle.abs()).abs() < tol {
            minimum_distance = pericenter;
        } else {
            maximum_distance = apocenter;
        }
    } else if longway {
        minimum_distance = pericenter;
        if e < 1.0 {
            maximum_distance = apocenter;
        }
    }

    [minimum_distance, maximum_distance]
}

#[cfg(test)]
mod tests {
    use super::lambert_geometry;

    #[test]
    fn accepts_near_antipodal_geometry_with_defined_plane() {
        let geometry = lambert_geometry([7000.0, 0.0, 0.0], [-7000.0, 1.0e-9, 0.0])
            .expect("geometry should remain solvable");
        assert!(geometry.base_angle.is_finite());
    }

    #[test]
    fn rejects_exactly_antipodal_geometry_without_plane() {
        let error = lambert_geometry([7000.0, 0.0, 0.0], [-7000.0, 0.0, 0.0])
            .expect_err("exactly antipodal endpoints should remain singular");
        assert!(
            error.to_string().contains("transfer plane is undefined"),
            "unexpected error: {error}"
        );
    }
}
