use crate::dynamics::DynamicsModel;
use crate::dynamics::two_body::TwoBody;
use crate::errors::LeibnizResult;
use crate::integrators::{self, IntegratorConfig, IntegratorMethod};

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

fn default_integrator() -> IntegratorConfig {
    IntegratorConfig {
        method: IntegratorMethod::Dop853,
        order: 0,
        rtol: 1.0e-11,
        atol: 1.0e-13,
        max_step: f64::INFINITY,
        min_step: 1.0e-12,
        max_steps: 100_000,
    }
}

pub fn propagate_two_body_state(state0: [f64; 6], dt: f64, mu: f64) -> LeibnizResult<[f64; 6]> {
    if dt.abs() <= 1.0e-15 {
        return Ok(state0);
    }

    let model = TwoBody::new(mu);
    let t_eval = [0.0, dt];
    let mut rhs_cb = |t: f64, y: &[f64], dy: &mut [f64]| model.rhs(t, y, dy);
    let result = integrators::dispatch(
        default_integrator(),
        &mut rhs_cb,
        &state0,
        &t_eval,
        false,
        None,
        0,
        false,
        1.0e-12,
        1.0e-12,
    )?;
    let len = result.times.len();
    let flat = result.states_flat;
    Ok([
        flat[(len - 1) * 6],
        flat[(len - 1) * 6 + 1],
        flat[(len - 1) * 6 + 2],
        flat[(len - 1) * 6 + 3],
        flat[(len - 1) * 6 + 4],
        flat[(len - 1) * 6 + 5],
    ])
}

pub fn sample_two_body_segment(
    state0: [f64; 6],
    dt: f64,
    mu: f64,
    n_samples: usize,
) -> LeibnizResult<(Vec<f64>, Vec<[f64; 6]>)> {
    let samples = n_samples.max(2);
    if dt.abs() <= 1.0e-15 {
        return Ok((vec![0.0, 0.0], vec![state0, state0]));
    }

    let step = dt / (samples - 1) as f64;
    let t_eval: Vec<f64> = (0..samples).map(|i| i as f64 * step).collect();
    let model = TwoBody::new(mu);
    let mut rhs_cb = |t: f64, y: &[f64], dy: &mut [f64]| model.rhs(t, y, dy);
    let result = integrators::dispatch(
        default_integrator(),
        &mut rhs_cb,
        &state0,
        &t_eval,
        false,
        None,
        0,
        false,
        1.0e-12,
        1.0e-12,
    )?;

    let mut states = Vec::with_capacity(result.times.len());
    for idx in 0..result.times.len() {
        let base = idx * 6;
        states.push([
            result.states_flat[base],
            result.states_flat[base + 1],
            result.states_flat[base + 2],
            result.states_flat[base + 3],
            result.states_flat[base + 4],
            result.states_flat[base + 5],
        ]);
    }
    Ok((result.times, states))
}
