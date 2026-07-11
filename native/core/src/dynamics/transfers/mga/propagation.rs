use crate::{
    dynamics::transfers::{budget::TransferWorkBudget, kepler::propagate_kep},
    runtime::errors::LeibnizResult,
};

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
    let r0 = [state0[0], state0[1], state0[2]];
    let v0 = [state0[3], state0[4], state0[5]];
    let (r, v) = propagate_kep(r0, v0, dt, mu)?;
    Ok([r[0], r[1], r[2], v[0], v[1], v[2]])
}

pub fn sample_two_body_segment(
    state0: [f64; 6],
    dt: f64,
    mu: f64,
    n_samples: usize,
) -> LeibnizResult<(Vec<f64>, Vec<[f64; 6]>)> {
    TransferWorkBudget::default().validate_axis_count(
        "transfer propagation sample count",
        n_samples,
        2,
    )?;
    let validated_state0 = propagate_two_body_state(state0, 0.0, mu)?;
    let samples = n_samples;
    if dt.abs() <= 1.0e-15 {
        return Ok((vec![0.0; samples], vec![validated_state0; samples]));
    }
    let r0 = [state0[0], state0[1], state0[2]];
    let v0 = [state0[3], state0[4], state0[5]];
    let step = dt / (samples - 1) as f64;
    let mut times = Vec::with_capacity(samples);
    let mut states = Vec::with_capacity(samples);
    for i in 0..samples {
        let t = i as f64 * step;
        let (r, v) = propagate_kep(r0, v0, t, mu)?;
        times.push(t);
        states.push([r[0], r[1], r[2], v[0], v[1], v[2]]);
    }
    Ok((times, states))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dynamics::transfers::MAX_TRANSFER_AXIS_SAMPLES;

    #[test]
    fn rejects_limit_plus_one_before_segment_allocation_or_solver_work() {
        let error =
            sample_two_body_segment([0.0; 6], f64::NAN, -1.0, MAX_TRANSFER_AXIS_SAMPLES + 1)
                .expect_err("unbounded propagation must fail before allocation or solver work");

        assert!(error.to_string().contains("supported limit"));
    }

    #[test]
    fn zero_duration_still_validates_state_and_mu() {
        assert!(propagate_two_body_state([f64::NAN; 6], 0.0, 398_600.0).is_err());
        assert!(propagate_two_body_state([7_000.0, 0.0, 0.0, 0.0, 7.5, 0.0], 0.0, -1.0).is_err());
        assert!(sample_two_body_segment([f64::NAN; 6], 0.0, 398_600.0, 3).is_err());
    }

    #[test]
    fn zero_duration_preserves_requested_sample_cardinality() {
        let state = [7_000.0, 0.0, 0.0, 0.0, 7.5, 0.0];
        let (times, states) = sample_two_body_segment(state, 0.0, 398_600.0, 7).unwrap();

        assert_eq!(times, vec![0.0; 7]);
        assert_eq!(states, vec![state; 7]);
    }
}
