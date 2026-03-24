use crate::{
    interpolation::{lerp_mat3, lerp_vec3, precompute_brackets},
    math::{cross3, mul_mat3_vec3, norm3, normalize3, position, sub3},
    spice::SpiceBackend,
};

/// Complete body-fixed ground track: spacecraft lat/lon and day/night terminator.
/// All coordinates are geographic (body-fixed) regardless of the display frame.
#[derive(Clone, Debug)]
pub struct GroundTrack {
    /// Geographic latitude per trajectory point \[deg\].
    pub sc_lat: Vec<f64>,
    /// Geographic longitude per trajectory point \[deg\].
    pub sc_lon: Vec<f64>,
    /// Radial distance from body center per trajectory point \[km\].
    pub sc_r: Vec<f64>,
    /// Day/night terminator curves and subsolar point.
    pub terminator: Option<GroundTrackTerminator>,
}

#[derive(Clone, Debug)]
pub struct GroundTrackTerminator {
    pub lon: Vec<Vec<f64>>,
    pub lat: Vec<Vec<f64>>,
    pub subsolar_lon: Vec<f64>,
    pub subsolar_lat: Vec<f64>,
}

fn clamp_lon_deg(angle: f64) -> f64 {
    ((angle + 180.0).rem_euclid(360.0)) - 180.0
}

pub fn resample_positions(positions: &[[f64; 3]], out_len: usize) -> Vec<[f64; 3]> {
    let in_len = positions.len();
    if out_len == 0 {
        return Vec::new();
    }
    if in_len == out_len {
        return positions.to_vec();
    }
    if in_len == 0 {
        return vec![[0.0, 0.0, 0.0]; out_len];
    }
    if in_len == 1 {
        return vec![positions[0]; out_len];
    }

    let mut out = vec![[0.0, 0.0, 0.0]; out_len];
    let denom = (out_len - 1).max(1) as f64;
    let src_span = (in_len - 1) as f64;
    for (i, slot) in out.iter_mut().enumerate() {
        let frac = (i as f64) * src_span / denom;
        let lo = frac.floor() as usize;
        let lo = lo.min(in_len - 2);
        let hi = lo + 1;
        let f = frac - (lo as f64);
        slot[0] = positions[lo][0] * (1.0 - f) + positions[hi][0] * f;
        slot[1] = positions[lo][1] * (1.0 - f) + positions[hi][1] * f;
        slot[2] = positions[lo][2] * (1.0 - f) + positions[hi][2] * f;
    }
    out
}

fn build_terminator_curve_from_sun_vector(
    sun_vec: [f64; 3],
    n_curve_points: usize,
) -> (Vec<f64>, Vec<f64>) {
    if n_curve_points == 0 {
        return (Vec::new(), Vec::new());
    }
    let n = match normalize3(sun_vec) {
        Some(v) => v,
        None => return (Vec::new(), Vec::new()),
    };

    let ref_axis = if n[2].abs() > 0.95 {
        [0.0, 1.0, 0.0]
    } else {
        [0.0, 0.0, 1.0]
    };
    let mut e1 = cross3(n, ref_axis);
    let e1_norm = norm3(e1);
    if e1_norm <= 0.0 || !e1_norm.is_finite() {
        return (Vec::new(), Vec::new());
    }
    e1 = [e1[0] / e1_norm, e1[1] / e1_norm, e1[2] / e1_norm];
    let e2 = cross3(n, e1);

    let mut lon = Vec::with_capacity(n_curve_points);
    let mut lat = Vec::with_capacity(n_curve_points);
    let denom = (n_curve_points - 1).max(1) as f64;
    for idx in 0..n_curve_points {
        let theta = 2.0 * std::f64::consts::PI * (idx as f64) / denom;
        let c = theta.cos();
        let s = theta.sin();
        let p = [
            c * e1[0] + s * e2[0],
            c * e1[1] + s * e2[1],
            c * e1[2] + s * e2[2],
        ];
        lon.push(clamp_lon_deg(p[1].atan2(p[0]).to_degrees()));
        lat.push(p[2].atan2(norm3([p[0], p[1], 0.0])).to_degrees());
    }
    (lon, lat)
}

pub fn compute_ground_track_terminator(
    body_ephemeris: &super::FrameBundle,
    spec: &super::FrameSpec,
    n_times: usize,
    n_curve_points: usize,
) -> Option<GroundTrackTerminator> {
    if n_times == 0 {
        return None;
    }
    let sun_positions = super::resolve_body_positions(body_ephemeris, "sun")?;
    let sun_arr = resample_positions(sun_positions, n_times);
    let frame_type = spec.frame_type();

    let sun_rel = if frame_type == super::FRAME_SUN_INERTIAL {
        let ref_body = spec.reference_body()?;
        let ref_positions = super::resolve_body_positions(body_ephemeris, ref_body)?;
        let ref_arr = resample_positions(ref_positions, n_times);
        sun_arr
            .iter()
            .zip(ref_arr.iter())
            .map(|(s, r)| sub3(*s, *r))
            .collect::<Vec<_>>()
    } else {
        sun_arr
    };

    let mut lon_series: Vec<Vec<f64>> = Vec::with_capacity(n_times);
    let mut lat_series: Vec<Vec<f64>> = Vec::with_capacity(n_times);
    let mut subsolar_lon: Vec<f64> = Vec::with_capacity(n_times);
    let mut subsolar_lat: Vec<f64> = Vec::with_capacity(n_times);

    for vec in sun_rel {
        let v_norm = norm3(vec);
        if v_norm > 0.0 && v_norm.is_finite() {
            let ux = vec[0] / v_norm;
            let uy = vec[1] / v_norm;
            let uz = vec[2] / v_norm;
            subsolar_lon.push(clamp_lon_deg(uy.atan2(ux).to_degrees()));
            subsolar_lat.push(uz.atan2(norm3([ux, uy, 0.0])).to_degrees());
        } else {
            subsolar_lon.push(0.0);
            subsolar_lat.push(0.0);
        }

        let (lon, lat) = build_terminator_curve_from_sun_vector(vec, n_curve_points);
        lon_series.push(lon);
        lat_series.push(lat);
    }

    Some(GroundTrackTerminator {
        lon: lon_series,
        lat: lat_series,
        subsolar_lon,
        subsolar_lat,
    })
}

// ── Body-fixed ground track computation ─────────────────────────────

/// Convert body-fixed Cartesian states to geographic lat/lon/r.
fn positions_to_ground_track(states: &[Vec<f64>]) -> (Vec<f64>, Vec<f64>, Vec<f64>) {
    let mut lats = Vec::with_capacity(states.len());
    let mut lons = Vec::with_capacity(states.len());
    let mut radii = Vec::with_capacity(states.len());
    for state in states {
        if state.len() < 3 {
            lats.push(0.0);
            lons.push(0.0);
            radii.push(0.0);
            continue;
        }
        let (x, y, z) = (state[0], state[1], state[2]);
        let rho = (x * x + y * y).sqrt();
        lats.push(z.atan2(rho).to_degrees());
        lons.push(clamp_lon_deg(y.atan2(x).to_degrees()));
        radii.push((x * x + y * y + z * z).sqrt());
    }
    (lats, lons, radii)
}

/// Compute terminator from body-fixed sun positions (relative to body center).
fn terminator_from_sun_positions(
    sun_bf: &[[f64; 3]],
    n_curve_points: usize,
) -> GroundTrackTerminator {
    let n_times = sun_bf.len();
    let mut lon_series = Vec::with_capacity(n_times);
    let mut lat_series = Vec::with_capacity(n_times);
    let mut subsolar_lon = Vec::with_capacity(n_times);
    let mut subsolar_lat = Vec::with_capacity(n_times);

    for vec in sun_bf {
        let v_norm = norm3(*vec);
        if v_norm > 0.0 && v_norm.is_finite() {
            let ux = vec[0] / v_norm;
            let uy = vec[1] / v_norm;
            let uz = vec[2] / v_norm;
            subsolar_lon.push(clamp_lon_deg(uy.atan2(ux).to_degrees()));
            subsolar_lat.push(uz.atan2(norm3([ux, uy, 0.0])).to_degrees());
        } else {
            subsolar_lon.push(0.0);
            subsolar_lat.push(0.0);
        }
        let (lon, lat) = build_terminator_curve_from_sun_vector(*vec, n_curve_points);
        lon_series.push(lon);
        lat_series.push(lat);
    }

    GroundTrackTerminator {
        lon: lon_series,
        lat: lat_series,
        subsolar_lon,
        subsolar_lat,
    }
}

/// Compute ground track when the display frame is already body-fixed rotating.
/// No additional SPICE call needed — the data is already in the correct frame.
pub fn compute_ground_track_from_body_fixed(
    body_ephemeris: &super::FrameBundle,
    trajectory_states: Option<&[Vec<f64>]>,
    n_curve_points: usize,
) -> Option<GroundTrack> {
    let states = trajectory_states?;
    if states.is_empty() {
        return None;
    }

    let (sc_lat, sc_lon, sc_r) = positions_to_ground_track(states);

    // Sun positions are already body-fixed in this frame
    let terminator = super::resolve_body_positions(body_ephemeris, "sun").map(|sun_pos| {
        let sun_arr = resample_positions(sun_pos, states.len());
        terminator_from_sun_positions(&sun_arr, n_curve_points)
    });

    Some(GroundTrack {
        sc_lat,
        sc_lon,
        sc_r,
        terminator,
    })
}

/// Dispatch ground track computation based on the frame spec.
///
/// Body-fixed frames use the already-transformed data directly. All other
/// frames rotate the original ECLIPJ2000 data to body-fixed via SPICE.
pub fn compute_ground_track_for_spec(
    spice: Option<&dyn SpiceBackend>,
    spec: &super::FrameSpec,
    original_ephemeris: &super::FrameBundle,
    original_states: Option<&[Vec<f64>]>,
    transformed_ephemeris: &super::FrameBundle,
    transformed_states: Option<&[Vec<f64>]>,
    sample_times: Option<&[f64]>,
    trajectory_times: Option<&[f64]>,
    n_curve_points: usize,
) -> Option<GroundTrack> {
    if spec.frame_id() == super::spec::FrameId::BodyFixedRotating {
        compute_ground_track_from_body_fixed(
            transformed_ephemeris,
            transformed_states,
            n_curve_points,
        )
    } else {
        compute_ground_track(
            spice,
            original_ephemeris,
            spec,
            original_states,
            sample_times,
            trajectory_times,
            n_curve_points,
        )
    }
}

/// Compute body-fixed ground track for any display frame by rotating
/// the original ECLIPJ2000 data to the reference body's IAU fixed frame
/// via SPICE `pxform_batch`.
pub fn compute_ground_track(
    spice: Option<&dyn SpiceBackend>,
    original_ephemeris: &super::FrameBundle,
    spec: &super::FrameSpec,
    original_states: Option<&[Vec<f64>]>,
    sample_times: Option<&[f64]>,
    trajectory_times: Option<&[f64]>,
    n_curve_points: usize,
) -> Option<GroundTrack> {
    let ref_body = match spec.reference_body() {
        Some(b) => b,
        None => {
            return None;
        }
    };
    let spice = match spice {
        Some(s) => s,
        None => {
            return None;
        }
    };
    let sample_times = match sample_times {
        Some(t) if !t.is_empty() => t,
        _ => {
            return None;
        }
    };

    let ref_positions = match super::resolve_body_positions(original_ephemeris, ref_body) {
        Some(p) => p,
        None => {
            return None;
        }
    };
    let n_samples = ref_positions.len();
    if n_samples != sample_times.len() {
        return None;
    }

    // Get SPICE rotation matrices: ECLIPJ2000 → IAU_<BODY>
    if let Err(_e) = spice.load_kernels() {
        return None;
    }
    let fixed_frame = match spice.validate_body_fixed_frame(ref_body) {
        Ok(f) => f,
        Err(_e) => {
            return None;
        }
    };
    let rotations = match spice.pxform_batch("ECLIPJ2000", &fixed_frame, sample_times) {
        Ok(r) => r,
        Err(_e) => {
            return None;
        }
    };

    // Rotate sun positions to body-fixed for the terminator
    let terminator = super::resolve_body_positions(original_ephemeris, "sun").map(|sun_pos| {
        let sun_arr = resample_positions(sun_pos, n_samples);
        let ref_arr = resample_positions(ref_positions, n_samples);
        let sun_bf: Vec<[f64; 3]> = sun_arr
            .iter()
            .zip(ref_arr.iter())
            .zip(rotations.iter())
            .map(|((s, r), rot)| mul_mat3_vec3(*rot, sub3(*s, *r)))
            .collect();
        terminator_from_sun_positions(&sun_bf, n_curve_points)
    });

    // Rotate trajectory states to body-fixed for sc lat/lon
    let states = match original_states {
        Some(s) if !s.is_empty() => s,
        _ => {
            return Some(GroundTrack {
                sc_lat: Vec::new(),
                sc_lon: Vec::new(),
                sc_r: Vec::new(),
                terminator,
            });
        }
    };

    let n_traj = states.len();
    let traj_times =
        match super::resolve_trajectory_times(n_samples, n_traj, sample_times, trajectory_times) {
            Ok(t) => t,
            Err(_e) => {
                return None;
            }
        };
    let brackets = precompute_brackets(sample_times, &traj_times);

    let mut bf_states = Vec::with_capacity(n_traj);
    for (i, state) in states.iter().enumerate() {
        if state.len() < 3 {
            bf_states.push(state.clone());
            continue;
        }
        let (lo, f) = brackets[i];
        let hi = (lo + 1).min(n_samples - 1);
        let ref_pos = lerp_vec3(&ref_positions[lo], &ref_positions[hi], f);
        let rel_pos = sub3(position(state), ref_pos);
        let r = lerp_mat3(&rotations[lo], &rotations[hi], f);
        let out_pos = mul_mat3_vec3(r, rel_pos);
        bf_states.push(vec![out_pos[0], out_pos[1], out_pos[2]]);
    }

    let (sc_lat, sc_lon, sc_r) = positions_to_ground_track(&bf_states);

    Some(GroundTrack {
        sc_lat,
        sc_lon,
        sc_r,
        terminator,
    })
}
