use std::collections::HashMap;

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

fn norm3(v: [f64; 3]) -> f64 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

fn normalize3(v: [f64; 3]) -> Option<[f64; 3]> {
    let n = norm3(v);
    if n <= 0.0 || !n.is_finite() {
        return None;
    }
    Some([v[0] / n, v[1] / n, v[2] / n])
}

fn body_positions<'a>(
    body_ephemeris: &'a HashMap<String, Vec<[f64; 3]>>,
    body: &str,
) -> Option<&'a Vec<[f64; 3]>> {
    if let Some(v) = body_ephemeris.get(body) {
        return Some(v);
    }
    let body_lc = body.to_ascii_lowercase();
    body_ephemeris
        .iter()
        .find(|(k, _)| k.to_ascii_lowercase() == body_lc)
        .map(|(_, v)| v)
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
    let mut e1 = cross(n, ref_axis);
    let e1_norm = norm3(e1);
    if e1_norm <= 0.0 || !e1_norm.is_finite() {
        return (Vec::new(), Vec::new());
    }
    e1 = [e1[0] / e1_norm, e1[1] / e1_norm, e1[2] / e1_norm];
    let e2 = cross(n, e1);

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
        lat.push(p[2].atan2((p[0] * p[0] + p[1] * p[1]).sqrt()).to_degrees());
    }
    (lon, lat)
}

fn normalize_frame_type(frame_type: &str) -> String {
    let ft = frame_type.trim().to_ascii_lowercase();
    if ft == "body_rotating" {
        "body_orbital_rotating".to_string()
    } else {
        ft
    }
}

pub fn compute_ground_track_terminator(
    body_ephemeris: &HashMap<String, Vec<[f64; 3]>>,
    reference_body: &str,
    frame_type: &str,
    n_times: usize,
    n_curve_points: usize,
) -> Option<GroundTrackTerminator> {
    if n_times == 0 {
        return None;
    }
    let sun_positions = body_positions(body_ephemeris, "sun")?;
    let sun_arr = resample_positions(sun_positions, n_times);
    let normalized_frame = normalize_frame_type(frame_type);
    let ref_body = reference_body.to_ascii_lowercase();

    let sun_rel = if normalized_frame == "sun_inertial" {
        let ref_positions = body_positions(body_ephemeris, &ref_body)?;
        let ref_arr = resample_positions(ref_positions, n_times);
        sun_arr
            .iter()
            .zip(ref_arr.iter())
            .map(|(s, r)| [s[0] - r[0], s[1] - r[1], s[2] - r[2]])
            .collect::<Vec<_>>()
    } else {
        // Body-centered frames are already in-frame; Sun is expected relative.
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
            subsolar_lat.push(uz.atan2((ux * ux + uy * uy).sqrt()).to_degrees());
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
