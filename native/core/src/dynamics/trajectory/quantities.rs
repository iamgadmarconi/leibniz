//! Fallible, bounded derived quantities for trajectory state arrays.

use super::{MAX_TRAJECTORY_OUTPUT_SCALARS, MAX_TRAJECTORY_SAMPLE_POINTS};
use crate::{
    math::numerics::math::{cross3, norm3},
    runtime::errors::{LeibnizError, LeibnizResult},
};

const TRANSLATIONAL_COMPONENTS: usize = 6;
const BASE_OUTPUT_SCALARS_PER_SAMPLE: usize = 6;

/// Batch-computed derived quantities from trajectory state rows.
pub struct TrajectoryQuantities {
    /// Orbital radius magnitude in km.
    pub radius: Vec<f64>,
    /// Speed magnitude in km/s.
    pub speed: Vec<f64>,
    /// Specific orbital energy in km²/s² when a gravitational parameter was supplied.
    pub specific_energy: Option<Vec<f64>>,
    /// Angular momentum vectors, flat row-major `[hx₀, hy₀, hz₀, hx₁, …]`.
    pub angular_momentum_flat: Vec<f64>,
    /// Angular momentum magnitude in km²/s.
    pub angular_momentum_magnitude: Vec<f64>,
}

/// Allocation-free, validated shape for one quantities calculation.
#[derive(Clone, Copy, Debug)]
pub struct PreparedTrajectoryQuantities {
    sample_count: usize,
    state_stride: usize,
    input_scalars: usize,
    mu: Option<f64>,
}

/// Sole authority for preparing and computing trajectory-derived quantities.
#[derive(Clone, Copy, Debug, Default)]
pub struct TrajectoryQuantitiesService;

impl TrajectoryQuantitiesService {
    /// Validate row shape, resource bounds, and optional gravitational
    /// parameter without scanning or copying the state payload.
    pub fn prepare(
        sample_count: usize,
        state_stride: usize,
        mu: Option<f64>,
    ) -> LeibnizResult<PreparedTrajectoryQuantities> {
        if sample_count == 0 || sample_count > MAX_TRAJECTORY_SAMPLE_POINTS {
            return Err(LeibnizError::validation(format!(
                "trajectory quantity sample count must be in 1..={MAX_TRAJECTORY_SAMPLE_POINTS}, got {sample_count}"
            )));
        }
        if state_stride < TRANSLATIONAL_COMPONENTS {
            return Err(LeibnizError::validation(format!(
                "trajectory quantity state rows require at least {TRANSLATIONAL_COMPONENTS} components, got {state_stride}"
            )));
        }
        if let Some(mu) = mu
            && (!mu.is_finite() || mu <= 0.0)
        {
            return Err(LeibnizError::validation(format!(
                "trajectory quantity gravitational parameter must be finite and positive, got {mu}"
            )));
        }

        let input_scalars = sample_count.checked_mul(state_stride).ok_or_else(|| {
            LeibnizError::validation("trajectory quantity input scalar-count overflow")
        })?;
        let output_width = BASE_OUTPUT_SCALARS_PER_SAMPLE + usize::from(mu.is_some());
        let output_scalars = sample_count.checked_mul(output_width).ok_or_else(|| {
            LeibnizError::validation("trajectory quantity output scalar-count overflow")
        })?;
        let total_scalars = input_scalars.checked_add(output_scalars).ok_or_else(|| {
            LeibnizError::validation("trajectory quantity aggregate scalar-count overflow")
        })?;
        if total_scalars > MAX_TRAJECTORY_OUTPUT_SCALARS {
            return Err(LeibnizError::validation(format!(
                "trajectory quantity aggregate work {total_scalars} exceeds the supported limit of {MAX_TRAJECTORY_OUTPUT_SCALARS} scalars"
            )));
        }

        Ok(PreparedTrajectoryQuantities {
            sample_count,
            state_stride,
            input_scalars,
            mu,
        })
    }

    /// Compute a complete finite result from a prepared exact-shape payload.
    pub fn compute(
        prepared: PreparedTrajectoryQuantities,
        states_flat: &[f64],
    ) -> LeibnizResult<TrajectoryQuantities> {
        if states_flat.len() != prepared.input_scalars {
            return Err(LeibnizError::dimension_mismatch(
                "trajectory quantity state payload",
                prepared.input_scalars,
                states_flat.len(),
            ));
        }
        if let Some((index, value)) = states_flat
            .iter()
            .copied()
            .enumerate()
            .find(|(_, value)| !value.is_finite())
        {
            return Err(LeibnizError::validation(format!(
                "trajectory quantity state payload[{index}] must be finite, got {value}"
            )));
        }

        let mut radius = Vec::with_capacity(prepared.sample_count);
        let mut speed = Vec::with_capacity(prepared.sample_count);
        let mut specific_energy = prepared
            .mu
            .map(|_| Vec::with_capacity(prepared.sample_count));
        let angular_momentum_capacity = prepared.sample_count.checked_mul(3).ok_or_else(|| {
            LeibnizError::validation("trajectory angular-momentum scalar-count overflow")
        })?;
        let mut angular_momentum_flat = Vec::with_capacity(angular_momentum_capacity);
        let mut angular_momentum_magnitude = Vec::with_capacity(prepared.sample_count);

        for (sample_index, row) in states_flat.chunks_exact(prepared.state_stride).enumerate() {
            let position = [row[0], row[1], row[2]];
            let velocity = [row[3], row[4], row[5]];
            let radius_magnitude = norm3(position);
            let speed_magnitude = norm3(velocity);
            require_finite_output("radius", sample_index, radius_magnitude)?;
            require_finite_output("speed", sample_index, speed_magnitude)?;
            if prepared.mu.is_some() && radius_magnitude == 0.0 {
                return Err(LeibnizError::validation(format!(
                    "trajectory quantity sample {sample_index} has zero radius; specific energy is undefined"
                )));
            }

            let angular_momentum = cross3(position, velocity);
            for (component, value) in angular_momentum.iter().copied().enumerate() {
                require_finite_output(
                    &format!("angular momentum component {component}"),
                    sample_index,
                    value,
                )?;
            }
            let angular_momentum_norm = norm3(angular_momentum);
            require_finite_output(
                "angular momentum magnitude",
                sample_index,
                angular_momentum_norm,
            )?;

            if let (Some(output), Some(mu)) = (specific_energy.as_mut(), prepared.mu) {
                let energy = 0.5 * speed_magnitude * speed_magnitude - mu / radius_magnitude;
                require_finite_output("specific energy", sample_index, energy)?;
                output.push(energy);
            }
            radius.push(radius_magnitude);
            speed.push(speed_magnitude);
            angular_momentum_flat.extend_from_slice(&angular_momentum);
            angular_momentum_magnitude.push(angular_momentum_norm);
        }

        Ok(TrajectoryQuantities {
            radius,
            speed,
            specific_energy,
            angular_momentum_flat,
            angular_momentum_magnitude,
        })
    }
}

fn require_finite_output(label: &str, sample_index: usize, value: f64) -> LeibnizResult<()> {
    if !value.is_finite() {
        return Err(LeibnizError::validation(format!(
            "trajectory quantity {label} is non-finite at sample {sample_index}"
        )));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn compute(
        states: &[f64],
        sample_count: usize,
        stride: usize,
        mu: Option<f64>,
    ) -> LeibnizResult<TrajectoryQuantities> {
        let prepared = TrajectoryQuantitiesService::prepare(sample_count, stride, mu)?;
        TrajectoryQuantitiesService::compute(prepared, states)
    }

    #[test]
    fn circular_orbit_quantities_are_complete_and_finite() {
        let mu: f64 = 398600.4418;
        let radius: f64 = 7000.0;
        let velocity = (mu / radius).sqrt();
        let result = compute(&[radius, 0.0, 0.0, 0.0, velocity, 0.0], 1, 6, Some(mu)).unwrap();

        assert!((result.radius[0] - radius).abs() < 1e-10);
        assert!((result.speed[0] - velocity).abs() < 1e-10);
        assert!((result.specific_energy.as_ref().unwrap()[0] + mu / (2.0 * radius)).abs() < 1e-10);
        assert!((result.angular_momentum_flat[2] - radius * velocity).abs() < 1e-10);
    }

    #[test]
    fn row_stride_preserves_sample_boundaries() {
        let result = compute(
            &[
                7000.0, 0.0, 0.0, 0.0, 7.5, 0.0, 100.0, 8000.0, 0.0, 0.0, 0.0, 7.0, 0.0, 90.0,
            ],
            2,
            7,
            None,
        )
        .unwrap();
        assert_eq!(result.radius, vec![7000.0, 8000.0]);
    }

    #[test]
    fn service_rejects_invalid_mu_zero_radius_and_nonfinite_output() {
        assert!(TrajectoryQuantitiesService::prepare(1, 6, Some(0.0)).is_err());
        assert!(compute(&[0.0; 6], 1, 6, Some(398600.4418)).is_err());
        assert!(compute(&[f64::MAX, 0.0, 0.0, 0.0, 1.0, 0.0], 1, 6, None).is_err());
    }

    #[test]
    fn service_rejects_unbounded_and_overflowing_shapes_before_payload_access() {
        assert!(
            TrajectoryQuantitiesService::prepare(MAX_TRAJECTORY_SAMPLE_POINTS + 1, 6, None)
                .is_err()
        );
        assert!(TrajectoryQuantitiesService::prepare(2, usize::MAX, None).is_err());
    }
}
