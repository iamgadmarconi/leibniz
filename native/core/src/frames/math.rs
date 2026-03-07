pub fn mul_mat3_vec3(m: [[f64; 3]; 3], v: [f64; 3]) -> [f64; 3] {
    [
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    ]
}

pub fn mul_mat6_vec6(m: [[f64; 6]; 6], v: [f64; 6]) -> [f64; 6] {
    let mut out = [0.0; 6];
    for i in 0..6 {
        out[i] = m[i][0] * v[0]
            + m[i][1] * v[1]
            + m[i][2] * v[2]
            + m[i][3] * v[3]
            + m[i][4] * v[4]
            + m[i][5] * v[5];
    }
    out
}

pub fn finite_difference_velocity(positions: &[[f64; 3]], times_et: &[f64]) -> Vec<[f64; 3]> {
    let n = positions.len();
    let mut out = vec![[0.0, 0.0, 0.0]; n];
    for i in 0..n {
        let i0 = i.saturating_sub(1);
        let i1 = (i + 1).min(n.saturating_sub(1));
        let dt = times_et[i1] - times_et[i0];
        if dt != 0.0 {
            out[i][0] = (positions[i1][0] - positions[i0][0]) / dt;
            out[i][1] = (positions[i1][1] - positions[i0][1]) / dt;
            out[i][2] = (positions[i1][2] - positions[i0][2]) / dt;
        }
    }
    out
}

pub fn interp_vectors(
    values: &[[f64; 3]],
    source_times_et: &[f64],
    target_times_et: &[f64],
) -> Vec<[f64; 3]> {
    if values.is_empty() || source_times_et.is_empty() {
        return vec![[0.0, 0.0, 0.0]; target_times_et.len()];
    }
    let mut out = vec![[0.0, 0.0, 0.0]; target_times_et.len()];
    for (i, &t) in target_times_et.iter().enumerate() {
        if t <= source_times_et[0] {
            out[i] = values[0];
            continue;
        }
        let last = source_times_et.len() - 1;
        if t >= source_times_et[last] {
            out[i] = values[last];
            continue;
        }

        let mut lo = 0usize;
        let mut hi = last;
        while hi - lo > 1 {
            let mid = (lo + hi) >> 1;
            if source_times_et[mid] <= t {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let t0 = source_times_et[lo];
        let t1 = source_times_et[hi];
        let f = if t1 == t0 { 0.0 } else { (t - t0) / (t1 - t0) };
        out[i][0] = values[lo][0] * (1.0 - f) + values[hi][0] * f;
        out[i][1] = values[lo][1] * (1.0 - f) + values[hi][1] * f;
        out[i][2] = values[lo][2] * (1.0 - f) + values[hi][2] * f;
    }
    out
}

pub fn interp_vector_at(
    values: &[[f64; 3]],
    source_times_et: &[f64],
    target_time_et: f64,
) -> [f64; 3] {
    if values.is_empty() || source_times_et.is_empty() {
        return [0.0, 0.0, 0.0];
    }
    if target_time_et <= source_times_et[0] {
        return values[0];
    }
    let last = source_times_et.len() - 1;
    if target_time_et >= source_times_et[last] {
        return values[last];
    }

    let mut lo = 0usize;
    let mut hi = last;
    while hi - lo > 1 {
        let mid = (lo + hi) >> 1;
        if source_times_et[mid] <= target_time_et {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let t0 = source_times_et[lo];
    let t1 = source_times_et[hi];
    let f = if t1 == t0 {
        0.0
    } else {
        (target_time_et - t0) / (t1 - t0)
    };
    [
        values[lo][0] * (1.0 - f) + values[hi][0] * f,
        values[lo][1] * (1.0 - f) + values[hi][1] * f,
        values[lo][2] * (1.0 - f) + values[hi][2] * f,
    ]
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

pub fn resolve_trajectory_times_et(
    n_points: usize,
    n_traj: usize,
    sample_times_et: &[f64],
    trajectory_times_et: Option<&[f64]>,
) -> Result<Vec<f64>, String> {
    if let Some(times) = trajectory_times_et {
        if times.len() != n_traj {
            return Err(format!(
                "trajectory_times_et length {} does not match trajectory_states length {}",
                times.len(),
                n_traj
            ));
        }
        return Ok(times.to_vec());
    }
    if n_traj == n_points {
        return Ok(sample_times_et.to_vec());
    }
    if n_traj <= 1 {
        return Ok(vec![sample_times_et[0]]);
    }
    let start = sample_times_et[0];
    let end = sample_times_et[sample_times_et.len() - 1];
    let mut out = vec![0.0; n_traj];
    let denom = (n_traj - 1) as f64;
    for (i, slot) in out.iter_mut().enumerate() {
        let f = (i as f64) / denom;
        *slot = start * (1.0 - f) + end * f;
    }
    Ok(out)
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

pub fn unwrap_angles(angles: &[f64]) -> Vec<f64> {
    if angles.is_empty() {
        return Vec::new();
    }
    let mut out = Vec::with_capacity(angles.len());
    out.push(angles[0]);
    for i in 1..angles.len() {
        let mut a = angles[i];
        let prev = out[i - 1];
        let mut da = a - prev;
        while da > std::f64::consts::PI {
            a -= 2.0 * std::f64::consts::PI;
            da = a - prev;
        }
        while da < -std::f64::consts::PI {
            a += 2.0 * std::f64::consts::PI;
            da = a - prev;
        }
        out.push(a);
    }
    out
}

pub fn finite_difference_rates(values: &[f64], times: &[f64]) -> Vec<f64> {
    let n = values.len();
    let mut out = vec![0.0; n];
    if n == 0 || times.len() != n {
        return out;
    }
    for i in 0..n {
        let i0 = i.saturating_sub(1);
        let i1 = (i + 1).min(n.saturating_sub(1));
        let dt = times[i1] - times[i0];
        if dt.is_finite() && dt != 0.0 {
            out[i] = (values[i1] - values[i0]) / dt;
        }
    }
    out
}

pub fn interp_scalars(values: &[f64], source_times: &[f64], target_times: &[f64]) -> Vec<f64> {
    if values.is_empty() || source_times.is_empty() {
        return vec![0.0; target_times.len()];
    }
    let mut out = vec![0.0; target_times.len()];
    for (i, &t) in target_times.iter().enumerate() {
        if t <= source_times[0] {
            out[i] = values[0];
            continue;
        }
        let last = source_times.len() - 1;
        if t >= source_times[last] {
            out[i] = values[last];
            continue;
        }
        let mut lo = 0usize;
        let mut hi = last;
        while hi - lo > 1 {
            let mid = (lo + hi) >> 1;
            if source_times[mid] <= t {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let t0 = source_times[lo];
        let t1 = source_times[hi];
        let f = if t1 == t0 { 0.0 } else { (t - t0) / (t1 - t0) };
        out[i] = values[lo] * (1.0 - f) + values[hi] * f;
    }
    out
}

pub fn interp_scalar_at(values: &[f64], source_times: &[f64], target_time: f64) -> f64 {
    if values.is_empty() || source_times.is_empty() {
        return 0.0;
    }
    if target_time <= source_times[0] {
        return values[0];
    }
    let last = source_times.len() - 1;
    if target_time >= source_times[last] {
        return values[last];
    }
    let mut lo = 0usize;
    let mut hi = last;
    while hi - lo > 1 {
        let mid = (lo + hi) >> 1;
        if source_times[mid] <= target_time {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let t0 = source_times[lo];
    let t1 = source_times[hi];
    let f = if t1 == t0 {
        0.0
    } else {
        (target_time - t0) / (t1 - t0)
    };
    values[lo] * (1.0 - f) + values[hi] * f
}
