use crate::math::{cross3, norm3, normalize3, sub3};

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
