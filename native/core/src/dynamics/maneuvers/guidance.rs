//! Finite-burn guidance laws: strategies that decide thrust direction and
//! throttle as a function of time and the current spacecraft state.
//!
//! The `state` slice passed to a [`GuidanceLaw`] follows the translational
//! layout `[x, y, z, vx, vy, vz, ...]` (position km, velocity km/s), and may
//! carry additional trailing components (e.g. mass or STM entries).
//! Implementations must tolerate slices shorter than six components and never
//! index them unconditionally.
use std::{fmt::Debug, sync::Arc};

use crate::math::numerics::math::normalize3;

/// A guidance strategy that supplies thrust direction and throttle over a
/// finite burn.
///
/// The `state` slice uses the layout `[x, y, z, vx, vy, vz, ...]`. Additional
/// trailing components may be present depending on the dynamics model, and the
/// slice may be shorter than six components; implementations must not panic on
/// short slices.
pub trait GuidanceLaw: Debug + Send + Sync {
    /// Thrust direction (unit vector) in the specified frame at time `t` given
    /// the current `state` slice (`[x, y, z, vx, vy, vz, ...]`).
    ///
    /// Implementations must tolerate a `state` slice shorter than the layout
    /// they read from and return a well-defined direction instead of panicking.
    fn direction(&self, t: f64, state: &[f64]) -> [f64; 3];

    /// Throttle level in `[0.0, 1.0]` at time `t` given the current `state`
    /// slice (`[x, y, z, vx, vy, vz, ...]`).
    ///
    /// Implementations must tolerate a `state` slice shorter than the layout
    /// they read from.
    fn throttle(&self, t: f64, state: &[f64]) -> f64;
}

/// Shared, thread-safe handle to a [`GuidanceLaw`] trait object.
pub type SharedGuidanceLaw = Arc<dyn GuidanceLaw>;

/// Guidance law with a constant thrust `direction` and constant `throttle`,
/// independent of time and state.
#[derive(Debug, Clone, PartialEq)]
pub struct FixedGuidance {
    /// Thrust direction; normalized on read (falls back to the raw vector if it
    /// has near-zero magnitude).
    pub direction: [f64; 3],
    /// Constant throttle level, expected in `[0.0, 1.0]`.
    pub throttle: f64,
}

impl GuidanceLaw for FixedGuidance {
    /// Returns the configured direction, normalized to a unit vector. Ignores
    /// `t` and `state`, so any `state` length (including empty) is accepted.
    fn direction(&self, _t: f64, _state: &[f64]) -> [f64; 3] {
        normalize3(self.direction).unwrap_or(self.direction)
    }

    /// Returns the configured constant throttle. Ignores `t` and `state`.
    fn throttle(&self, _t: f64, _state: &[f64]) -> f64 {
        self.throttle
    }
}

/// Guidance law that aligns thrust with the spacecraft's inertial velocity
/// (prograde/retrograde depending on sign of the velocity components) at a
/// constant `throttle`.
#[derive(Debug, Clone, PartialEq)]
pub struct VelocityAlignedGuidance {
    /// Constant throttle level, expected in `[0.0, 1.0]`.
    pub throttle: f64,
}

impl GuidanceLaw for VelocityAlignedGuidance {
    /// Returns the unit velocity direction from `state[3..6]`. If the slice is
    /// shorter than six components (no full velocity block) or the velocity has
    /// near-zero magnitude, returns `[0.0; 3]` instead of panicking.
    fn direction(&self, _t: f64, state: &[f64]) -> [f64; 3] {
        let Some(velocity) = state.get(3..6) else {
            return [0.0; 3];
        };
        normalize3([velocity[0], velocity[1], velocity[2]]).unwrap_or([0.0; 3])
    }

    /// Returns the configured constant throttle. Ignores `t` and `state`.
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
