use std::{fmt::Debug, sync::Arc};

use crate::math::numerics::math::normalize3;

pub trait GuidanceLaw: Debug + Send + Sync {
    /// Thrust direction in the specified frame at time `t` given the current state.
    fn direction(&self, t: f64, state: &[f64]) -> [f64; 3];

    /// Throttle level in `[0.0, 1.0]` at time `t` given the current state.
    fn throttle(&self, t: f64, state: &[f64]) -> f64;
}

pub type SharedGuidanceLaw = Arc<dyn GuidanceLaw>;

#[derive(Debug, Clone, PartialEq)]
pub struct FixedGuidance {
    pub direction: [f64; 3],
    pub throttle: f64,
}

impl GuidanceLaw for FixedGuidance {
    fn direction(&self, _t: f64, _state: &[f64]) -> [f64; 3] {
        normalize3(self.direction).unwrap_or(self.direction)
    }

    fn throttle(&self, _t: f64, _state: &[f64]) -> f64 {
        self.throttle
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct VelocityAlignedGuidance {
    pub throttle: f64,
}

impl GuidanceLaw for VelocityAlignedGuidance {
    fn direction(&self, _t: f64, state: &[f64]) -> [f64; 3] {
        let Some(velocity) = state.get(3..6) else {
            return [0.0; 3];
        };
        normalize3([velocity[0], velocity[1], velocity[2]]).unwrap_or([0.0; 3])
    }

    fn throttle(&self, _t: f64, _state: &[f64]) -> f64 {
        self.throttle
    }
}

#[cfg(test)]
mod tests {
    use super::{FixedGuidance, GuidanceLaw, VelocityAlignedGuidance};

    fn assert_vec3_close(actual: [f64; 3], expected: [f64; 3]) {
        for index in 0..3 {
            assert!(
                (actual[index] - expected[index]).abs() < 1.0e-12,
                "component {index} mismatch: actual={}, expected={}",
                actual[index],
                expected[index]
            );
        }
    }

    #[test]
    fn fixed_guidance_returns_constant_vector_and_throttle() {
        let guidance = FixedGuidance {
            direction: [0.0, 1.0, 0.0],
            throttle: 0.25,
        };

        assert_vec3_close(
            guidance.direction(15.0, &[1.0, 2.0, 3.0, 4.0, 5.0, 6.0]),
            [0.0, 1.0, 0.0],
        );
        assert_eq!(
            guidance.throttle(15.0, &[1.0, 2.0, 3.0, 4.0, 5.0, 6.0]),
            0.25
        );
    }

    #[test]
    fn velocity_aligned_guidance_returns_unit_velocity_direction() {
        let guidance = VelocityAlignedGuidance { throttle: 0.75 };

        assert_vec3_close(
            guidance.direction(12.0, &[7000.0, 0.0, 0.0, 0.0, 3.0, 4.0]),
            [0.0, 0.6, 0.8],
        );
        assert_eq!(
            guidance.throttle(12.0, &[7000.0, 0.0, 0.0, 0.0, 3.0, 4.0]),
            0.75
        );
    }
}
