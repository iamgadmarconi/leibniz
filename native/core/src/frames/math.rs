// Re-export interpolation helpers so existing call sites in the frames module keep working.
pub use crate::{interpolation::interp_vector_at, math::mul_mat3_vec3};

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

pub fn resolve_trajectory_times(
    n_points: usize,
    n_traj: usize,
    sample_times: &[f64],
    trajectory_times: Option<&[f64]>,
) -> Result<Vec<f64>, String> {
    if let Some(times) = trajectory_times {
        if times.len() != n_traj {
            return Err(format!(
                "trajectory_times length {} does not match trajectory_states length {}",
                times.len(),
                n_traj
            ));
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

pub fn body_inertial(positions: &[f64], ref_positions: &[f64], n_points: usize) -> Vec<f64> {
    let mut out = vec![0.0; n_points * 3];
    for i in 0..n_points {
        let base = i * 3;
        out[base] = positions[base] - ref_positions[base];
        out[base + 1] = positions[base + 1] - ref_positions[base + 1];
        out[base + 2] = positions[base + 2] - ref_positions[base + 2];
    }
    out
}

pub fn body_rotating(positions: &[f64], ref_positions: &[f64], n_points: usize) -> Vec<f64> {
    let mut out = vec![0.0; n_points * 3];
    for i in 0..n_points {
        let base = i * 3;
        let dx = positions[base] - ref_positions[base];
        let dy = positions[base + 1] - ref_positions[base + 1];
        let dz = positions[base + 2] - ref_positions[base + 2];

        let theta = -(ref_positions[base + 1].atan2(ref_positions[base]));
        let (sin_t, cos_t) = theta.sin_cos();

        out[base] = dx * cos_t - dy * sin_t;
        out[base + 1] = dx * sin_t + dy * cos_t;
        out[base + 2] = dz;
    }
    out
}
