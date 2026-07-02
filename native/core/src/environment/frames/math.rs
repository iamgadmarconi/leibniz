// Re-export interpolation helpers so existing call sites in the frames module keep working.
pub use crate::math::numerics::{interpolation::interp_vector_at, math::mul_mat3_vec3};
use crate::{
    math::numerics::math::{cross3, norm3, scale3},
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Central-difference velocity estimate for each position sample.
///
/// # Panics
///
/// Panics if `positions` is non-empty but `times.len() < positions.len()`:
/// each index `i` reads `times[i0]` and `times[i1]` where `i0`/`i1` are clamped
/// into `0..positions.len()`, so `times` must be at least as long as
/// `positions`. When `positions` is empty the function returns an empty vector
/// without indexing `times`.
pub fn finite_difference_velocity(positions: &[[f64; 3]], times: &[f64]) -> Vec<[f64; 3]> {
    let n = positions.len();
    let mut out = vec![[0.0, 0.0, 0.0]; n];
    for i in 0..n {
        let i0 = i.saturating_sub(1);
        let i1 = (i + 1).min(n.saturating_sub(1));
        let dt = times[i1] - times[i0];
        if dt != 0.0 {
            out[i][0] = (positions[i1][0] - positions[i0][0]) / dt;
            out[i][1] = (positions[i1][1] - positions[i0][1]) / dt;
            out[i][2] = (positions[i1][2] - positions[i0][2]) / dt;
        }
    }
    out
}

/// Compute rotation rate matrices via central finite differences.
/// Returns dR/dt at each sample point.
pub fn finite_difference_rotation_rate(
    rotations: &[[[f64; 3]; 3]],
    times: &[f64],
) -> Vec<[[f64; 3]; 3]> {
    let n = rotations.len();
    let mut out = vec![[[0.0; 3]; 3]; n];
    for i in 0..n {
        let i0 = i.saturating_sub(1);
        let i1 = (i + 1).min(n.saturating_sub(1));
        let dt = times[i1] - times[i0];
        if dt != 0.0 {
            let inv_dt = 1.0 / dt;
            for r in 0..3 {
                for c in 0..3 {
                    out[i][r][c] = (rotations[i1][r][c] - rotations[i0][r][c]) * inv_dt;
                }
            }
        }
    }
    out
}

pub fn interpolate_ref_positions(ref_positions: &[[f64; 3]], n_traj: usize) -> Vec<[f64; 3]> {
    let n_ref = ref_positions.len();
    if n_traj == 0 {
        return Vec::new();
    }
    if n_ref == n_traj {
        return ref_positions.to_vec();
    }
    if n_ref == 0 {
        return vec![[0.0, 0.0, 0.0]; n_traj];
    }
    if n_ref == 1 {
        return vec![ref_positions[0]; n_traj];
    }
    let mut out = vec![[0.0, 0.0, 0.0]; n_traj];
    let denom = (n_traj - 1).max(1) as f64;
    for (i, slot) in out.iter_mut().enumerate() {
        let frac = (i as f64) * ((n_ref - 1) as f64) / denom;
        let lo = (frac.floor() as usize).min(n_ref - 2);
        let f = frac - (lo as f64);
        slot[0] = ref_positions[lo][0] * (1.0 - f) + ref_positions[lo + 1][0] * f;
        slot[1] = ref_positions[lo][1] * (1.0 - f) + ref_positions[lo + 1][1] * f;
        slot[2] = ref_positions[lo][2] * (1.0 - f) + ref_positions[lo + 1][2] * f;
    }
    out
}

/// Resolve the time grid for `n_traj` trajectory states.
///
/// When `trajectory_times` is supplied it is used verbatim (after a length
/// check). Otherwise the grid is derived from `sample_times`: reused directly
/// when `n_traj == n_points`, collapsed to a single point when `n_traj <= 1`,
/// or linearly spanned from the first to the last sample time.
///
/// # Errors
///
/// Returns [`LeibnizError::ValueError`] when `trajectory_times` is `Some` and
/// its length does not equal `n_traj`.
///
/// # Panics
///
/// Panics if `trajectory_times` is `None` and `sample_times` is empty while
/// `n_traj >= 1`: the derived-grid branches read `sample_times[0]` and
/// `sample_times[len - 1]`, so a non-empty trajectory requires a non-empty
/// `sample_times`.
pub fn resolve_trajectory_times(
    n_points: usize,
    n_traj: usize,
    sample_times: &[f64],
    trajectory_times: Option<&[f64]>,
) -> LeibnizResult<Vec<f64>> {
    if let Some(times) = trajectory_times {
        if times.len() != n_traj {
            return Err(LeibnizError::ValueError(format!(
                "trajectory_times length {} does not match trajectory_states length {}",
                times.len(),
                n_traj
            )));
        }
        return Ok(times.to_vec());
    }
    if n_traj == n_points {
        return Ok(sample_times.to_vec());
    }
    if n_traj <= 1 {
        return Ok(vec![sample_times[0]]);
    }
    let start = sample_times[0];
    let end = sample_times[sample_times.len() - 1];
    let mut out = vec![0.0; n_traj];
    let denom = (n_traj - 1) as f64;
    for (i, slot) in out.iter_mut().enumerate() {
        let f = (i as f64) / denom;
        *slot = start * (1.0 - f) + end * f;
    }
    Ok(out)
}

/// Extract the visual spin angle from an ECLIPJ2000→body-fixed rotation matrix.
///
/// Returns the angle (radians) from the vernal-equinox reference direction
/// (projected onto the body's equatorial plane) to the prime meridian,
/// measured around the pole via the right-hand rule.  This matches the
/// `theta` parameter in the frontend's `orientBodyQuaternion`.
pub fn spin_angle_from_pxform(rot: &[[f64; 3]; 3]) -> f64 {
    // Body-fixed X (prime meridian) in ECLIPJ2000 = first row of R.
    let pm = rot[0];
    // Body-fixed Z (pole) in ECLIPJ2000 = third row of R.
    let pole = rot[2];

    // Project vernal equinox (1,0,0) onto the equatorial plane (⊥ pole).
    let dot_vp = pole[0]; // dot([1,0,0], pole)
    let mut ref_dir = [1.0 - dot_vp * pole[0], -dot_vp * pole[1], -dot_vp * pole[2]];
    let ref_len =
        (ref_dir[0] * ref_dir[0] + ref_dir[1] * ref_dir[1] + ref_dir[2] * ref_dir[2]).sqrt();
    if ref_len < 1e-12 {
        return 0.0;
    }
    let inv = 1.0 / ref_len;
    ref_dir[0] *= inv;
    ref_dir[1] *= inv;
    ref_dir[2] *= inv;

    // Project prime-meridian direction onto equatorial plane.
    let dot_pm = pm[0] * pole[0] + pm[1] * pole[1] + pm[2] * pole[2];
    let mut pp = [
        pm[0] - dot_pm * pole[0],
        pm[1] - dot_pm * pole[1],
        pm[2] - dot_pm * pole[2],
    ];
    let pp_len = (pp[0] * pp[0] + pp[1] * pp[1] + pp[2] * pp[2]).sqrt();
    if pp_len < 1e-12 {
        return 0.0;
    }
    let inv = 1.0 / pp_len;
    pp[0] *= inv;
    pp[1] *= inv;
    pp[2] *= inv;

    // Signed angle from ref_dir to pp around pole.
    let cross = [
        ref_dir[1] * pp[2] - ref_dir[2] * pp[1],
        ref_dir[2] * pp[0] - ref_dir[0] * pp[2],
        ref_dir[0] * pp[1] - ref_dir[1] * pp[0],
    ];
    let sin_a = cross[0] * pole[0] + cross[1] * pole[1] + cross[2] * pole[2];
    let cos_a = ref_dir[0] * pp[0] + ref_dir[1] * pp[1] + ref_dir[2] * pp[2];
    sin_a.atan2(cos_a)
}

/// Compute RSW rotation matrix from relative position and velocity.
/// Rows are R (radial), S (along-track), W (cross-track) unit vectors.
pub(crate) fn rsw_basis_from_rv(r: [f64; 3], v: [f64; 3]) -> [[f64; 3]; 3] {
    let r_mag = norm3(r);
    if r_mag < 1e-15 || !r_mag.is_finite() {
        return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    }
    let r_hat = scale3(r, 1.0 / r_mag);
    let h = cross3(r, v);
    let h_mag = norm3(h);
    if h_mag < 1e-15 || !h_mag.is_finite() {
        return [r_hat, [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    }
    let w_hat = scale3(h, 1.0 / h_mag);
    let s_hat = cross3(w_hat, r_hat);
    [r_hat, s_hat, w_hat]
}

/// Compute VNB (Velocity-Normal-Binormal) rotation matrix from relative
/// position and velocity vectors.
/// Rows are [V_hat, N_hat, B_hat].
pub(crate) fn vnb_basis_from_rv(r: [f64; 3], v: [f64; 3]) -> [[f64; 3]; 3] {
    let v_mag = norm3(v);
    if v_mag < 1e-15 || !v_mag.is_finite() {
        return [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    }
    let v_hat = scale3(v, 1.0 / v_mag);
    let h = cross3(r, v);
    let h_mag = norm3(h);
    if h_mag < 1e-15 || !h_mag.is_finite() {
        return [v_hat, [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    }
    let n_hat = scale3(h, 1.0 / h_mag);
    let b_hat = cross3(v_hat, n_hat);
    [v_hat, n_hat, b_hat]
}

/// Build a 3D rotation matrix that maps the synodic frame axes to inertial.
///
/// - e_x = unit(secondary - primary)        (along the line of bodies)
/// - e_z = unit(separation x velocity_diff)  (normal to the orbital plane)
/// - e_y = e_z x e_x                        (completes the triad)
///
/// Returns `R` such that `r_rotating = R^T * r_inertial`.  The rows of
/// `R` are e_x, e_y, e_z, so `R^T * v` projects `v` onto the synodic axes.
pub(crate) fn synodic_rotation_matrix(
    p_pos: [f64; 3],
    s_pos: [f64; 3],
    p_vel: [f64; 3],
    s_vel: [f64; 3],
) -> [[f64; 3]; 3] {
    let sep = [
        s_pos[0] - p_pos[0],
        s_pos[1] - p_pos[1],
        s_pos[2] - p_pos[2],
    ];
    let vel_diff = [
        s_vel[0] - p_vel[0],
        s_vel[1] - p_vel[1],
        s_vel[2] - p_vel[2],
    ];
    let d = norm3(sep);
    let ex = if d > 0.0 {
        [sep[0] / d, sep[1] / d, sep[2] / d]
    } else {
        [1.0, 0.0, 0.0]
    };

    let h = cross3(sep, vel_diff);
    let h_mag = norm3(h);
    let ez = if h_mag > 0.0 {
        [h[0] / h_mag, h[1] / h_mag, h[2] / h_mag]
    } else {
        [0.0, 0.0, 1.0]
    };

    let ey = cross3(ez, ex);

    // Rows of R: projection onto synodic axes  ->  R^T * v_inertial = v_rotating
    [ex, ey, ez]
}
