/// Reference frame transformations for visualization.
///
/// All input/output positions are in ECLIPJ2000 coordinates (km).
/// The transform changes the origin and optionally rotates the axes,
/// but does NOT change the coordinate convention (still ecliptic z-up).

/// Body-centered inertial: subtract reference body position.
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

/// Body-centered rotating: subtract reference position, then rotate so
/// the Sun-to-body direction aligns with the +x axis at each timestep.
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
