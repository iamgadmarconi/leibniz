//! Relative navigation seam (M9): truth-passthrough relative navigation
//! behind the [`RelativeNavigation`] trait (owned by the
//! rpo-sequencer-nav-burns package; shapes frozen by the M9 scaffold).
//!
//! FROZEN conventions: burns plan from PRE-BURN relative-navigation
//! estimates; target LVLH frame from `rsw_basis_from_rv`; km, km/s.
//! Noisy range/bearing navigation and a CW relative EKF are the M10+
//! extension points behind this trait (`NoisyRangeBearing` lands as a new
//! [`RelativeNavConfig`] variant, forcing a new match arm at compile time).

use super::relative::RelativeState;
use crate::{
    adcs::estimation::AttitudeTruth, math::numerics::quaternion::Quat,
    runtime::errors::LeibnizResult,
};

/// Relative navigation seam: the FSW-side estimate of the chaser state
/// relative to the target.
pub trait RelativeNavigation: Send {
    /// Stable navigation identifier.
    fn nav_id(&self) -> &'static str;

    /// Estimate the relative state from the chaser truth sample and the
    /// target inertial truth state (truth-passthrough implementations
    /// echo the exact relative state; noisy implementations corrupt it
    /// deterministically from their seeded substream).
    ///
    /// Positions km, velocities km/s, quaternions scalar-first Hamilton
    /// body-to-inertial, angular rates rad/s in the respective body
    /// frames (frozen conventions).
    fn estimate(
        &mut self,
        chaser: &AttitudeTruth,
        target_r_km: [f64; 3],
        target_v_km_s: [f64; 3],
        target_q_bi: Quat,
        target_omega_b_rad_s: [f64; 3],
    ) -> LeibnizResult<RelativeState>;
}

/// Truth-passthrough relative navigation (the M9 baseline): zero noise,
/// zero internal state — [`RelativeNavigation::estimate`] is exactly
/// [`RelativeState::compute`] on the truth inputs.
pub struct TruthRelativeNavigation;

impl RelativeNavigation for TruthRelativeNavigation {
    fn nav_id(&self) -> &'static str {
        "truth"
    }

    fn estimate(
        &mut self,
        chaser: &AttitudeTruth,
        target_r_km: [f64; 3],
        target_v_km_s: [f64; 3],
        target_q_bi: Quat,
        target_omega_b_rad_s: [f64; 3],
    ) -> LeibnizResult<RelativeState> {
        RelativeState::compute(
            target_r_km,
            target_v_km_s,
            chaser.position_i_km,
            chaser.velocity_i_km_s,
            target_q_bi,
            target_omega_b_rad_s,
            chaser.q_bi,
            chaser.omega_b_rad_s,
        )
    }
}

/// Declarative relative-navigation configuration (closed set; M10 adds
/// noisy range/bearing variants).
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum RelativeNavConfig {
    /// Truth passthrough.
    Truth,
}

impl RelativeNavConfig {
    /// Structural validation of the navigation configuration.
    pub fn validate(&self) -> LeibnizResult<()> {
        match self {
            RelativeNavConfig::Truth => Ok(()),
        }
    }
}

/// Build the relative navigation for a validated configuration
/// (compile-checked match, no wildcard arm).
pub fn build_relative_navigation(
    config: &RelativeNavConfig,
) -> LeibnizResult<Box<dyn RelativeNavigation>> {
    match config {
        RelativeNavConfig::Truth => Ok(Box::new(TruthRelativeNavigation)),
    }
}
