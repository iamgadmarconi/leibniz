use crate::errors::LeibnizResult;
use crate::transfers::kepler::propagate_kep;

#[inline]
pub fn dot3(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
pub fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[inline]
pub fn norm3(v: [f64; 3]) -> f64 {
    dot3(v, v).sqrt()
}

#[inline]
pub fn scale3(v: [f64; 3], scale: f64) -> [f64; 3] {
    [v[0] * scale, v[1] * scale, v[2] * scale]
}

#[inline]
pub fn add3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

#[inline]
pub fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

#[inline]
pub fn normalize3(v: [f64; 3]) -> Option<[f64; 3]> {
    let mag = norm3(v);
    if mag <= 1.0e-15 || !mag.is_finite() {
        None
    } else {
        Some(scale3(v, 1.0 / mag))
    }
}

#[inline]
pub fn position_of(state: [f64; 6]) -> [f64; 3] {
    [state[0], state[1], state[2]]
}

#[inline]
pub fn velocity_of(state: [f64; 6]) -> [f64; 3] {
    [state[3], state[4], state[5]]
}

#[inline]
pub fn state_from_parts(position: [f64; 3], velocity: [f64; 3]) -> [f64; 6] {
    [
        position[0],
        position[1],
        position[2],
        velocity[0],
        velocity[1],
        velocity[2],
    ]
}

pub fn propagate_two_body_state(state0: [f64; 6], dt: f64, mu: f64) -> LeibnizResult<[f64; 6]> {
    if dt.abs() <= 1.0e-15 {
        return Ok(state0);
    }
    let r0 = [state0[0], state0[1], state0[2]];
    let v0 = [state0[3], state0[4], state0[5]];
    let (r, v) = propagate_kep(r0, v0, dt, mu);
    Ok([r[0], r[1], r[2], v[0], v[1], v[2]])
}

pub fn sample_two_body_segment(
    state0: [f64; 6],
    dt: f64,
    mu: f64,
    n_samples: usize,
) -> LeibnizResult<(Vec<f64>, Vec<[f64; 6]>)> {
    let samples = n_samples.max(2);
    if dt.abs() <= 1.0e-15 {
        return Ok((vec![0.0, dt], vec![state0, state0]));
    }
    let r0 = [state0[0], state0[1], state0[2]];
    let v0 = [state0[3], state0[4], state0[5]];
    let step = dt / (samples - 1) as f64;
    let mut times = Vec::with_capacity(samples);
    let mut states = Vec::with_capacity(samples);
    for i in 0..samples {
        let t = i as f64 * step;
        let (r, v) = propagate_kep(r0, v0, t, mu);
        times.push(t);
        states.push([r[0], r[1], r[2], v[0], v[1], v[2]]);
    }
    Ok((times, states))
}
