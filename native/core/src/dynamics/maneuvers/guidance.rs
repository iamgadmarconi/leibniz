//! Finite-burn guidance laws: strategies that decide thrust direction and
//! throttle as a function of time and the current spacecraft state.
//!
//! The `state` slice passed to a [`GuidanceLaw`] follows the translational
//! layout `[x, y, z, vx, vy, vz, ...]` (position km, velocity km/s), and may
//! carry additional trailing components (e.g. mass or STM entries).
//! Implementations must tolerate slices shorter than six components and never
//! index them unconditionally.
use std::{fmt::Debug, sync::Arc};

use crate::{
    math::numerics::math::normalize3,
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// One validated guidance evaluation for a finite burn.
///
/// Direction is always finite, non-zero, and stored as a unit vector. Throttle
/// is always finite and lies in `[0.0, 1.0]`. Keeping both values in one object
/// prevents consumers from accepting a direction while independently
/// clamping or suppressing a bad throttle evaluation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GuidanceCommand {
    direction: [f64; 3],
    throttle: f64,
}

impl GuidanceCommand {
    /// Validate and canonicalize one direction/throttle pair.
    pub fn new(direction: [f64; 3], throttle: f64) -> LeibnizResult<Self> {
        let direction = normalize3(direction).ok_or_else(|| {
            LeibnizError::validation("guidance direction must be finite and non-zero")
        })?;
        validate_throttle(throttle)?;
        Ok(Self {
            direction,
            throttle,
        })
    }

    /// Canonical unit thrust direction.
    pub fn direction(self) -> [f64; 3] {
        self.direction
    }

    /// Validated throttle level.
    pub fn throttle(self) -> f64 {
        self.throttle
    }
}

fn validate_throttle(throttle: f64) -> LeibnizResult<()> {
    if !throttle.is_finite() || !(0.0..=1.0).contains(&throttle) {
        return Err(LeibnizError::validation(
            "guidance throttle must be finite and in [0.0, 1.0]",
        ));
    }
    Ok(())
}

/// A guidance strategy that supplies one validated thrust command over a
/// finite burn.
///
/// The `state` slice uses the layout `[x, y, z, vx, vy, vz, ...]`. Additional
/// trailing components may be present depending on the dynamics model, and the
/// slice may be shorter than six components; implementations must not panic on
/// short slices.
pub trait GuidanceLaw: Debug + Send + Sync {
    /// Validate state-independent configuration before propagation begins.
    fn validate(&self) -> LeibnizResult<()>;

    /// Evaluate direction and throttle atomically at time `t` for the current
    /// `state` slice (`[x, y, z, vx, vy, vz, ...]`).
    ///
    /// Implementations must tolerate a `state` slice shorter than the layout
    /// they read from and return an error instead of panicking, clamping, or
    /// fabricating a command.
    fn evaluate(&self, t: f64, state: &[f64]) -> LeibnizResult<GuidanceCommand>;

    /// Evaluate only the canonical unit direction.
    fn direction(&self, t: f64, state: &[f64]) -> LeibnizResult<[f64; 3]> {
        self.evaluate(t, state).map(GuidanceCommand::direction)
    }

    /// Evaluate only the validated throttle level.
    fn throttle(&self, t: f64, state: &[f64]) -> LeibnizResult<f64> {
        self.evaluate(t, state).map(GuidanceCommand::throttle)
    }
}

/// Shared, thread-safe handle to a [`GuidanceLaw`] trait object.
pub type SharedGuidanceLaw = Arc<dyn GuidanceLaw>;

/// Guidance law with a constant thrust `direction` and constant `throttle`,
/// independent of time and state.
#[derive(Debug, Clone, PartialEq)]
pub struct FixedGuidance {
    command: GuidanceCommand,
}

impl FixedGuidance {
    /// Construct constant guidance after validating and normalizing its
    /// direction and validating its throttle.
    pub fn new(direction: [f64; 3], throttle: f64) -> LeibnizResult<Self> {
        Ok(Self {
            command: GuidanceCommand::new(direction, throttle)?,
        })
    }
}

impl GuidanceLaw for FixedGuidance {
    fn validate(&self) -> LeibnizResult<()> {
        GuidanceCommand::new(self.command.direction, self.command.throttle).map(drop)
    }

    /// Returns the validated constant command. Ignores `t` and `state`, so any
    /// `state` length (including empty) is accepted.
    fn evaluate(&self, _t: f64, _state: &[f64]) -> LeibnizResult<GuidanceCommand> {
        Ok(self.command)
    }
}

/// Guidance law that aligns thrust with the spacecraft's inertial velocity
/// (prograde/retrograde depending on sign of the velocity components) at a
/// constant `throttle`.
#[derive(Debug, Clone, PartialEq)]
pub struct VelocityAlignedGuidance {
    throttle: f64,
}

impl VelocityAlignedGuidance {
    /// Construct velocity-aligned guidance with a validated constant throttle.
    pub fn new(throttle: f64) -> LeibnizResult<Self> {
        validate_throttle(throttle)?;
        Ok(Self { throttle })
    }
}

impl GuidanceLaw for VelocityAlignedGuidance {
    fn validate(&self) -> LeibnizResult<()> {
        validate_throttle(self.throttle)
    }

    /// Evaluates a command aligned to `state[3..6]`. Missing, zero, or
    /// non-finite velocity is an error.
    fn evaluate(&self, _t: f64, state: &[f64]) -> LeibnizResult<GuidanceCommand> {
        let Some(velocity) = state.get(3..6) else {
            return Err(LeibnizError::dimension_mismatch(
                "velocity-aligned guidance state",
                6,
                state.len(),
            ));
        };
        GuidanceCommand::new([velocity[0], velocity[1], velocity[2]], self.throttle).map_err(|_| {
            LeibnizError::validation(
                "velocity-aligned guidance requires a finite non-zero velocity",
            )
        })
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
        let guidance =
            FixedGuidance::new([0.0, 1.0, 0.0], 0.25).expect("fixed guidance should validate");

        assert_vec3_close(
            guidance
                .direction(15.0, &[1.0, 2.0, 3.0, 4.0, 5.0, 6.0])
                .unwrap(),
            [0.0, 1.0, 0.0],
        );
        assert_eq!(
            guidance
                .throttle(15.0, &[1.0, 2.0, 3.0, 4.0, 5.0, 6.0])
                .unwrap(),
            0.25
        );
    }

    #[test]
    fn velocity_aligned_guidance_returns_unit_velocity_direction() {
        let guidance =
            VelocityAlignedGuidance::new(0.75).expect("velocity guidance should validate");

        assert_vec3_close(
            guidance
                .direction(12.0, &[7000.0, 0.0, 0.0, 0.0, 3.0, 4.0])
                .unwrap(),
            [0.0, 0.6, 0.8],
        );
        assert_eq!(
            guidance
                .throttle(12.0, &[7000.0, 0.0, 0.0, 0.0, 3.0, 4.0])
                .unwrap(),
            0.75
        );
    }

    #[test]
    fn fixed_guidance_rejects_zero_or_nonfinite_direction_at_construction() {
        for direction in [
            [0.0, 0.0, 0.0],
            [f64::NAN, 0.0, 0.0],
            [f64::INFINITY, 0.0, 0.0],
        ] {
            let error = FixedGuidance::new(direction, 0.5)
                .expect_err("invalid fixed direction must fail construction");
            assert!(error.to_string().contains("direction"));
        }
    }

    #[test]
    fn built_in_guidance_rejects_invalid_throttle_at_construction() {
        for throttle in [-0.1, 1.1, f64::NAN, f64::INFINITY] {
            assert!(
                FixedGuidance::new([1.0, 0.0, 0.0], throttle).is_err(),
                "fixed guidance accepted throttle {throttle}"
            );
            assert!(
                VelocityAlignedGuidance::new(throttle).is_err(),
                "velocity guidance accepted throttle {throttle}"
            );
        }
    }

    #[test]
    fn velocity_aligned_guidance_rejects_missing_or_degenerate_velocity() {
        let guidance =
            VelocityAlignedGuidance::new(0.75).expect("velocity guidance should validate");

        assert!(guidance.evaluate(0.0, &[0.0; 5]).is_err());
        assert!(guidance.evaluate(0.0, &[0.0; 6]).is_err());
        assert!(
            guidance
                .evaluate(0.0, &[0.0, 0.0, 0.0, f64::NAN, 0.0, 0.0])
                .is_err()
        );
    }
}
