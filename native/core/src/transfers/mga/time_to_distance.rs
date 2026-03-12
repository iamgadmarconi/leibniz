use crate::errors::{LeibnizError, LeibnizResult};

fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn norm3(v: [f64; 3]) -> f64 {
    dot3(v, v).sqrt()
}

fn orbital_elements_from_state(
    r: [f64; 3],
    v: [f64; 3],
    mu: f64,
) -> LeibnizResult<(f64, f64, f64, f64)> {
    let r_norm = norm3(r);
    if r_norm <= 0.0 || !r_norm.is_finite() {
        return Err(LeibnizError::validation(
            "state position norm must be positive and finite",
        ));
    }
    let h = cross3(r, v);
    let h_norm = norm3(h);
    if h_norm <= 0.0 || !h_norm.is_finite() {
        return Err(LeibnizError::validation(
            "state angular momentum norm must be positive and finite",
        ));
    }
    let v_sq = dot3(v, v);
    let rv = dot3(r, v);
    let e_vec = [
        ((v_sq - mu / r_norm) * r[0] - rv * v[0]) / mu,
        ((v_sq - mu / r_norm) * r[1] - rv * v[1]) / mu,
        ((v_sq - mu / r_norm) * r[2] - rv * v[2]) / mu,
    ];
    let e = norm3(e_vec);
    let p = h_norm * h_norm / mu;
    let energy = 0.5 * v_sq - mu / r_norm;
    let a = -mu / (2.0 * energy);

    let cos_nu = (dot3(e_vec, r) / (e * r_norm)).clamp(-1.0, 1.0);
    let mut nu = cos_nu.acos();
    if rv < 0.0 {
        nu = -nu;
    }
    Ok((a, e, p, nu))
}

/// Port of the GTOP `time2distance()` helper.
///
/// Inputs are nondimensional with `mu = 1`, matching the reference helper.
pub fn time_to_distance(r0: [f64; 3], v0: [f64; 3], rtarget: f64) -> LeibnizResult<f64> {
    let r0norm = norm3(r0);
    if !rtarget.is_finite() || rtarget <= 0.0 {
        return Err(LeibnizError::validation(
            "target radius must be positive and finite",
        ));
    }
    if r0norm >= rtarget {
        return Ok(12.0);
    }

    let radial_dot = dot3(r0, v0);
    let (a, e, p, nu0) = orbital_elements_from_state(r0, v0, 1.0)?;
    if e < 1.0 {
        let ra = a * (1.0 + e);
        if rtarget > ra {
            return Ok(-1.0);
        }
        let ni = ((p / rtarget - 1.0) / e).clamp(-1.0, 1.0).acos();
        let et = 2.0 * ((((1.0 - e) / (1.0 + e)).sqrt()) * (ni / 2.0).tan()).atan();
        let mut e0 =
            2.0 * ((((1.0 - e) / (1.0 + e)).sqrt()) * (nu0 / 2.0).tan()).atan();
        if radial_dot > 0.0 {
            Ok(a.powi(3).sqrt() * (et - e * et.sin() - e0 + e * e0.sin()))
        } else {
            e0 = -e0;
            Ok(a.powi(3).sqrt() * (et - e * et.sin() + e0 - e * e0.sin()))
        }
    } else {
        let ni = ((p / rtarget - 1.0) / e).clamp(-1.0, 1.0).acos();
        let et = 2.0 * ((((e - 1.0) / (e + 1.0)).sqrt()) * (ni / 2.0).tan()).atan();
        let mut e0 =
            2.0 * ((((e - 1.0) / (e + 1.0)).sqrt()) * (nu0 / 2.0).tan()).atan();
        if radial_dot > 0.0 {
            Ok(((-a).powi(3)).sqrt()
                * (e * et.tan() - (et / 2.0 + std::f64::consts::PI / 4.0).tan().ln()
                    - e * e0.tan()
                    + (e0 / 2.0 + std::f64::consts::PI / 4.0).tan().ln()))
        } else {
            e0 = -e0;
            Ok(((-a).powi(3)).sqrt()
                * (e * et.tan() - (et / 2.0 + std::f64::consts::PI / 4.0).tan().ln()
                    + e * e0.tan()
                    - (e0 / 2.0 + std::f64::consts::PI / 4.0).tan().ln()))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn returns_positive_time_for_outbound_ellipse() {
        let r0 = [1.0, 0.0, 0.0];
        let v0 = [0.0, 1.1, 0.0];
        let time = time_to_distance(r0, v0, 1.2).unwrap();
        assert!(time > 0.0);
    }

    #[test]
    fn returns_minus_one_when_target_is_unreachable() {
        let r0 = [1.0, 0.0, 0.0];
        let v0 = [0.0, 0.8, 0.0];
        let time = time_to_distance(r0, v0, 10.0).unwrap();
        assert_eq!(time, -1.0);
    }
}
