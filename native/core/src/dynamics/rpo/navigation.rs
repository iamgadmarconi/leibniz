//! Relative navigation seam (M9/M10): truth-passthrough
//! ([`TruthRelativeNavigation`]) and noisy range/bearing relative
//! navigation ([`NoisyRangeBearingNav`]) behind the [`RelativeNavigation`]
//! trait.
//!
//! FROZEN conventions: scalar-first Hamilton quaternion `[qw, qx, qy,
//! qz]`, body-to-inertial, single home
//! [`crate::math::numerics::quaternion`]; burns plan from PRE-BURN
//! relative-navigation estimates; target LVLH frame from
//! `rsw_basis_from_rv` (rows R, S, W); relative order `[x, y, z, vx, vy,
//! vz]` in km and km/s; rotational SI. Safety margins are POSITIVE-SAFE
//! (above 0 safe, at or below 0 violated) — the opposite of the analysis
//! `AccessConstraint` sign.
//!
//! Noisy-nav determinism contract (FROZEN): draws come ONLY from
//! `math/rng.rs` seeded substreams — the substream name is
//! [`RPO_NAV_RANGE_BEARING_SUBSTREAM`] (`"rpo.nav.range_bearing"`),
//! derived from the run's master seed via `SeededRng::substream`. Each
//! in-range estimate consumes EXACTLY four gaussians in the frozen order
//! range (`sigma_range_km`), bearing-1 (`sigma_bearing_rad`), bearing-2
//! (`sigma_bearing_rad`), range-rate (`sigma_range_rate_km_s`); above
//! `max_range_km` the estimate is a truth passthrough that consumes ZERO
//! draws. Both rules are part of the bit-identical replay contract.

use super::relative::RelativeState;
use crate::{
    adcs::estimation::AttitudeTruth,
    math::{
        numerics::{
            math::{add3, cross3, dot3, norm3, normalize3, scale3, sub3},
            quaternion::Quat,
        },
        rng::SeededRng,
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// FROZEN noisy-nav substream name, derived from the run's master seed via
/// `SeededRng::substream(master_seed, RPO_NAV_RANGE_BEARING_SUBSTREAM)`.
pub const RPO_NAV_RANGE_BEARING_SUBSTREAM: &str = "rpo.nav.range_bearing";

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

/// Noisy range/bearing navigation configuration (M10): range, range-rate,
/// and bearing noise plus biases behind a maximum sensing range.
#[derive(Debug, Clone, PartialEq)]
pub struct NoisyRangeBearingConfig {
    /// Range noise 1-sigma, km.
    pub sigma_range_km: f64,
    /// Range-rate noise 1-sigma, km/s.
    pub sigma_range_rate_km_s: f64,
    /// Bearing noise 1-sigma per transverse angle, rad. Must stay below
    /// 0.5 rad: the bearing corruption is a small-angle model (unit
    /// line-of-sight vector plus transverse gaussian offsets,
    /// renormalized), which loses its 1-sigma interpretation for large
    /// angles.
    pub sigma_bearing_rad: f64,
    /// Constant range bias, km.
    pub bias_range_km: f64,
    /// Constant range-rate bias, km/s.
    pub bias_range_rate_km_s: f64,
    /// Maximum sensing range, km: above it the estimate degrades to the
    /// truth passthrough with ZERO RNG draws (frozen).
    pub max_range_km: f64,
}

/// Small-angle model bound on `sigma_bearing_rad` (exclusive), rad.
const MAX_SIGMA_BEARING_RAD: f64 = 0.5;

impl NoisyRangeBearingConfig {
    /// Structural validation of the noisy-nav configuration: sigmas
    /// finite and non-negative, `sigma_bearing_rad` below the small-angle
    /// bound (0.5 rad), biases finite, `max_range_km` positive finite.
    pub fn validate(&self) -> LeibnizResult<()> {
        for (value, label) in [
            (self.sigma_range_km, "sigma_range_km"),
            (self.sigma_range_rate_km_s, "sigma_range_rate_km_s"),
            (self.sigma_bearing_rad, "sigma_bearing_rad"),
        ] {
            if !value.is_finite() || value < 0.0 {
                return Err(LeibnizError::validation(format!(
                    "noisy range/bearing nav: {label} must be finite and non-negative, got {value}"
                )));
            }
        }
        if self.sigma_bearing_rad >= MAX_SIGMA_BEARING_RAD {
            return Err(LeibnizError::validation(format!(
                "noisy range/bearing nav: sigma_bearing_rad must stay below \
                 {MAX_SIGMA_BEARING_RAD} rad (small-angle bearing model), got {}",
                self.sigma_bearing_rad
            )));
        }
        for (value, label) in [
            (self.bias_range_km, "bias_range_km"),
            (self.bias_range_rate_km_s, "bias_range_rate_km_s"),
        ] {
            if !value.is_finite() {
                return Err(LeibnizError::validation(format!(
                    "noisy range/bearing nav: {label} must be finite, got {value}"
                )));
            }
        }
        if !self.max_range_km.is_finite() || self.max_range_km <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "noisy range/bearing nav: max_range_km must be positive and finite, got {}",
                self.max_range_km
            )));
        }
        Ok(())
    }
}

/// Declarative relative-navigation configuration (closed set; adding a
/// variant forces new match arms at compile time).
#[derive(Debug, Clone, PartialEq)]
pub enum RelativeNavConfig {
    /// Truth passthrough.
    Truth,
    /// Noisy range/bearing measurement model (M10).
    NoisyRangeBearing(NoisyRangeBearingConfig),
}

impl RelativeNavConfig {
    /// Structural validation of the navigation configuration.
    pub fn validate(&self) -> LeibnizResult<()> {
        match self {
            RelativeNavConfig::Truth => Ok(()),
            RelativeNavConfig::NoisyRangeBearing(config) => config.validate(),
        }
    }
}

/// Noisy range/bearing relative navigation (M10): deterministic noise from
/// the FROZEN [`RPO_NAV_RANGE_BEARING_SUBSTREAM`] substream of the run's
/// master seed, 4 gaussian draws per in-range estimate (frozen order),
/// zero draws above `max_range_km`.
pub struct NoisyRangeBearingNav {
    /// Validated noisy-nav configuration.
    config: NoisyRangeBearingConfig,
    /// The frozen `rpo.nav.range_bearing` substream.
    rng: SeededRng,
}

impl NoisyRangeBearingNav {
    /// New noisy navigation over its FROZEN substream of the master seed.
    pub fn new(config: NoisyRangeBearingConfig, master_seed: u64) -> Self {
        Self {
            config,
            rng: SeededRng::substream(master_seed, RPO_NAV_RANGE_BEARING_SUBSTREAM),
        }
    }
}

/// Degenerate line-of-sight threshold, km: below it the true LVLH
/// position has no usable direction and the conventional los `[1, 0, 0]`
/// (target radial axis) is used instead (documented convention).
const MIN_LOS_NORM_KM: f64 = 1e-12;

/// Physical floor on the noisy range, km: keeps the corrupted state on
/// the correct side of the target even when a large negative noise draw
/// would push the measured range through zero.
const MIN_NOISY_RANGE_KM: f64 = 1e-9;

impl RelativeNavigation for NoisyRangeBearingNav {
    fn nav_id(&self) -> &'static str {
        "noisy_range_bearing"
    }

    /// FROZEN measurement algorithm (part of the replay contract):
    ///
    /// 1. Compute the exact relative truth via [`RelativeState::compute`]
    ///    (single geometry home).
    /// 2. MAX-RANGE HANDOVER: when the true range exceeds
    ///    `max_range_km`, return the truth UNCHANGED and consume ZERO rng
    ///    draws — above sensor range the FSW falls back to coarse
    ///    absolute-navigation differencing, modeled as truth passthrough;
    ///    the zero-draw rule is frozen so replay stays bit-identical.
    /// 3. Otherwise consume EXACTLY four gaussians in the frozen order:
    ///    range, bearing-1, bearing-2, range-rate.
    /// 4. Corrupt range/bearing/range-rate: the noisy line of sight is
    ///    the true unit los plus small-angle transverse gaussian offsets,
    ///    renormalized; the noisy velocity keeps the truth velocity's
    ///    transverse component about the NOISY los and carries the noisy
    ///    range rate along the NOISY los — the stored vector state is
    ///    exactly consistent with the scalar `range_rate_km_s` channel
    ///    (bearing noise never leaks into the radial velocity).
    /// 5. Relative ATTITUDE navigation is truth passthrough (v1 scope; a
    ///    relative EKF is the deferred extension behind this same trait).
    fn estimate(
        &mut self,
        chaser: &AttitudeTruth,
        target_r_km: [f64; 3],
        target_v_km_s: [f64; 3],
        target_q_bi: Quat,
        target_omega_b_rad_s: [f64; 3],
    ) -> LeibnizResult<RelativeState> {
        let truth = RelativeState::compute(
            target_r_km,
            target_v_km_s,
            chaser.position_i_km,
            chaser.velocity_i_km_s,
            target_q_bi,
            target_omega_b_rad_s,
            chaser.q_bi,
            chaser.omega_b_rad_s,
        )?;

        // MAX-RANGE HANDOVER (frozen): truth passthrough, ZERO draws.
        if truth.range_km > self.config.max_range_km {
            return Ok(truth);
        }

        // Frozen draw order: range, bearing-1, bearing-2, range-rate.
        let g_range = self.rng.gaussian_scaled(self.config.sigma_range_km);
        let g_bearing_1 = self.rng.gaussian_scaled(self.config.sigma_bearing_rad);
        let g_bearing_2 = self.rng.gaussian_scaled(self.config.sigma_bearing_rad);
        let g_range_rate = self.rng.gaussian_scaled(self.config.sigma_range_rate_km_s);

        // True unit line of sight; degenerate-los convention [1, 0, 0].
        let u = if norm3(truth.position_lvlh_km) < MIN_LOS_NORM_KM {
            [1.0, 0.0, 0.0]
        } else {
            normalize3(truth.position_lvlh_km).ok_or_else(|| {
                LeibnizError::validation(
                    "noisy range/bearing nav: non-finite relative position line of sight",
                )
            })?
        };

        // Deterministic transverse orthonormal pair about the los.
        let cross_z = cross3(u, [0.0, 0.0, 1.0]);
        let e1_raw = if norm3(cross_z) < 1e-9 {
            cross3(u, [0.0, 1.0, 0.0])
        } else {
            cross_z
        };
        let e1 = normalize3(e1_raw).ok_or_else(|| {
            LeibnizError::validation(
                "noisy range/bearing nav: degenerate transverse bearing basis",
            )
        })?;
        let e2 = cross3(u, e1);

        // Range plus bias plus noise, floored to stay physical.
        let range_noisy = (truth.range_km + self.config.bias_range_km + g_range)
            .max(MIN_NOISY_RANGE_KM);

        // Small-angle bearing corruption of the unit los.
        let u_noisy = normalize3(add3(
            u,
            add3(scale3(e1, g_bearing_1), scale3(e2, g_bearing_2)),
        ))
        .ok_or_else(|| {
            LeibnizError::validation(
                "noisy range/bearing nav: degenerate noisy line of sight",
            )
        })?;
        let position_noisy = scale3(u_noisy, range_noisy);

        // The stored velocity vector is EXACTLY self-consistent with the
        // scalar channels: the transverse velocity is the truth velocity
        // with its component along the NOISY los removed, so the radial
        // component of the vector along the noisy los equals the noisy
        // range rate. (Removing the transverse component about the TRUE
        // los instead would leak bearing noise into the radial velocity —
        // an unconfigured error of order sigma_bearing times the
        // transverse speed, typically far above sigma_range_rate — and
        // make the vector disagree with the range_rate_km_s channel.)
        let rate_noisy =
            truth.range_rate_km_s + self.config.bias_range_rate_km_s + g_range_rate;
        let v_transverse = sub3(
            truth.velocity_lvlh_km_s,
            scale3(u_noisy, dot3(truth.velocity_lvlh_km_s, u_noisy)),
        );
        let velocity_noisy = add3(v_transverse, scale3(u_noisy, rate_noisy));

        Ok(RelativeState {
            position_lvlh_km: position_noisy,
            velocity_lvlh_km_s: velocity_noisy,
            range_km: range_noisy,
            range_rate_km_s: rate_noisy,
            // Relative attitude nav stays truth passthrough (v1 scope).
            q_rel: truth.q_rel,
            omega_rel_b_rad_s: truth.omega_rel_b_rad_s,
        })
    }
}

/// Build the relative navigation for a validated configuration
/// (compile-checked match, no wildcard arm). RNG-consuming
/// implementations derive their FROZEN substream from `master_seed`.
pub fn build_relative_navigation(
    config: &RelativeNavConfig,
    master_seed: u64,
) -> LeibnizResult<Box<dyn RelativeNavigation>> {
    match config {
        // Truth passthrough draws nothing; the seed is deliberately unused
        // (leading-underscore binding).
        RelativeNavConfig::Truth => {
            let _master_seed = master_seed;
            Ok(Box::new(TruthRelativeNavigation))
        }
        RelativeNavConfig::NoisyRangeBearing(config) => Ok(Box::new(NoisyRangeBearingNav::new(
            config.clone(),
            master_seed,
        ))),
    }
}
