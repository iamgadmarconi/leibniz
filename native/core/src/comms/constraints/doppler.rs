//! [`DopplerTrackableConstraint`] (C4): receiver Doppler / Doppler-rate
//! tracking feasibility as an `AccessConstraint` switching function.
//!
//! FROZEN conventions: Doppler `f_rx = f_tx * (1 - range_rate/c)` with
//! positive range rate = opening; the Doppler rate is its exact time
//! derivative; the switching function `g` is continuous with `g < 0` =
//! trackable = access (the max over the configured [`TrackingLimits`]
//! excesses, AND semantics); constraints never panic and return backing
//! failures as errors instead of no-access values. All constants come from
//! `comms/link/units.rs` (single
//! home); the Doppler shift/rate/rotation-vector math comes from
//! `comms/modem/doppler.rs` (single home). The spacecraft acceleration
//! for the rate term uses the analytic two-body `central_mu_km3_s2`
//! model (`0.0` = force-free); the ground-side acceleration uses the
//! uniform-rotation model when `station_body` is set.

use crate::{
    analysis::access::AccessConstraint,
    comms::modem::doppler::{
        TrackingLimits, doppler_rate_hz_s, doppler_shift_hz, range_acceleration_km_s2,
        rotation_vector_j2000,
    },
    environment::{
        bodies::{BodyRegistryKey, IntoBodyRegistryKey},
        frames::{FrameAxes, orientation::j2000_to_axes_rotation},
    },
    math::numerics::math::{cross3, dot3, norm3, scale3, sub3},
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
    },
};

/// Range below which the relative geometry is considered coincident (km),
/// mirroring `comms/modem/doppler.rs` and `topocentric.rs`: at or below
/// this range the range-direction derivatives are fail-soft 0.0.
const DEGENERATE_RANGE_KM: f64 = 1e-12;

/// Access constraint satisfied while the instantaneous Doppler shift and
/// Doppler rate stay inside the receiver's [`TrackingLimits`]:
/// `g < 0` = trackable = access.
///
/// FROZEN calling convention (the same trap note as
/// `ElevationConstraint`): the `observer` argument of [`Self::g`] is the
/// SPACECRAFT and the `target` argument is the ground-anchored endpoint
/// (e.g. the `GroundStationSpec` `StateProvider` J2000 state, which
/// includes body rotation) — exactly how `ContactService` composes
/// constraints. Swapping the ends flips the sign of the range rate and
/// silently corrupts the shift term's geometry.
#[derive(Debug, Clone, PartialEq)]
pub struct DopplerTrackableConstraint {
    /// Carrier frequency the shift/rate are evaluated at, Hz.
    frequency_hz: f64,
    /// Receiver tracking-loop limits.
    limits: TrackingLimits,
    /// Two-body gravitational parameter about the frame center for the
    /// analytic spacecraft acceleration, km^3/s^2 (`0.0` = force-free).
    central_mu_km3_s2: f64,
    /// Optional station parent-body name for the ground-side
    /// uniform-rotation contribution to the rate term; `None` = the
    /// target is treated as inertially fixed.
    station_body: Option<BodyRegistryKey>,
}

impl DopplerTrackableConstraint {
    /// Build a validated Doppler-trackability constraint: the frequency
    /// must be finite and strictly positive, and `limits` must pass
    /// [`TrackingLimits::validate`] (every present limit finite and
    /// strictly positive, at least one present). Defaults:
    /// `central_mu_km3_s2 = 0.0` (force-free observer) and no
    /// `station_body` (inertially fixed target).
    pub fn new(frequency_hz: f64, limits: TrackingLimits) -> LeibnizResult<Self> {
        if !frequency_hz.is_finite() || frequency_hz <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "doppler trackable constraint frequency_hz must be finite and > 0, got \
                 {frequency_hz}"
            )));
        }
        limits.validate()?;
        Ok(Self {
            frequency_hz,
            limits,
            central_mu_km3_s2: 0.0,
            station_body: None,
        })
    }

    /// Select the two-body `mu` (km^3/s^2) for the analytic spacecraft
    /// acceleration in the rate term; must be finite and at least 0.0
    /// (`0.0` = force-free).
    pub fn with_central_mu(mut self, mu_km3_s2: f64) -> LeibnizResult<Self> {
        if !mu_km3_s2.is_finite() || mu_km3_s2 < 0.0 {
            return Err(LeibnizError::validation(format!(
                "doppler trackable constraint central_mu_km3_s2 must be finite and >= 0, got \
                 {mu_km3_s2}"
            )));
        }
        self.central_mu_km3_s2 = mu_km3_s2;
        Ok(self)
    }

    /// Select the station parent body for the ground-side uniform-rotation
    /// contribution to the rate term.
    pub fn with_station_body(mut self, body_name: impl IntoBodyRegistryKey) -> Self {
        self.station_body = Some(body_name.into_body_registry_key());
        self
    }

    /// Carrier frequency the shift/rate are evaluated at, Hz.
    pub fn frequency_hz(&self) -> f64 {
        self.frequency_hz
    }

    /// Receiver tracking-loop limits.
    pub fn limits(&self) -> TrackingLimits {
        self.limits
    }

    /// Two-body gravitational parameter about the frame center,
    /// km^3/s^2 (`0.0` = force-free).
    pub fn central_mu_km3_s2(&self) -> f64 {
        self.central_mu_km3_s2
    }

    /// Optional station parent-body name; `None` = inertially fixed
    /// target.
    pub fn station_body(&self) -> Option<&BodyRegistryKey> {
        self.station_body.as_ref()
    }
}

impl AccessConstraint for DopplerTrackableConstraint {
    /// Doppler-trackability switching function: `g` = the max over the
    /// configured limit excesses (`|shift| - max_abs_doppler_hz` and
    /// `|rate| - max_abs_doppler_rate_hz_s`, AND semantics), so `g < 0`
    /// = trackable = access. `g` is continuous in the observer/target
    /// states (absolute values of continuous functions minus constants),
    /// which the `compute_access` Brent refinement requires.
    ///
    /// FROZEN calling convention: `observer` = the spacecraft, `target` =
    /// the ground-anchored endpoint (see the type-level trap note).
    /// `r_rel`/`v_rel` are observer minus target, so a positive projected
    /// range rate = opening, consistent with the contact series.
    ///
    /// Acceleration model for the rate term (documented v1, fully
    /// analytic, no finite differences):
    /// - observer: two-body point mass about the frame center,
    ///   `a_obs = -mu * r_obs / |r_obs|^3` (`mu = 0.0` = force-free;
    ///   skipped when `|r_obs|` is at most 1e-12 km to avoid 0/0);
    /// - target: uniform rotation when `station_body` is set —
    ///   `a_tgt = omega x v_tgt` with `omega` extracted per evaluation
    ///   from the body-fixed frame transform (`omega_dot = 0` under the
    ///   uniform-rotation assumption); `a_tgt = 0` (inertially fixed
    ///   target) when `None`.
    ///
    /// Never panics; returns an error on any non-finite state component,
    /// frame-transform failure, or NaN switching value.
    fn g(
        &self,
        epoch_et: f64,
        observer: &[f64; 6],
        target: &[f64; 6],
        ctx: &Context<'_>,
    ) -> LeibnizResult<f64> {
        if observer
            .iter()
            .chain(target.iter())
            .any(|component| !component.is_finite())
        {
            return Err(LeibnizError::runtime(
                "doppler constraint received a non-finite observer or target state",
            ));
        }

        let r_obs = [observer[0], observer[1], observer[2]];
        let v_obs = [observer[3], observer[4], observer[5]];
        let r_tgt = [target[0], target[1], target[2]];
        let v_tgt = [target[3], target[4], target[5]];

        let r_rel = sub3(r_obs, r_tgt);
        let v_rel = sub3(v_obs, v_tgt);

        // Range rate, guarded like `range_acceleration_km_s2` (fail-soft
        // 0.0 at or below the degenerate range); positive = opening
        // (FROZEN sign).
        let rho = norm3(r_rel);
        let rho_dot_km_s = if rho <= DEGENERATE_RANGE_KM {
            0.0
        } else {
            dot3(r_rel, v_rel) / rho
        };

        let mut g_max: Option<f64> = None;

        if let Some(limit_hz) = self.limits.max_abs_doppler_hz {
            let shift_hz = doppler_shift_hz(self.frequency_hz, rho_dot_km_s);
            g_max = Some(shift_hz.abs() - limit_hz);
        }

        if let Some(limit_hz_s) = self.limits.max_abs_doppler_rate_hz_s {
            // Observer: analytic two-body point mass about the frame
            // center (mu 0.0 = force-free; the degenerate-position guard
            // avoids 0/0 at the frame center).
            let r_obs_norm = norm3(r_obs);
            let a_obs = if self.central_mu_km3_s2 > 0.0 && r_obs_norm > DEGENERATE_RANGE_KM {
                scale3(
                    r_obs,
                    -self.central_mu_km3_s2 / (r_obs_norm * r_obs_norm * r_obs_norm),
                )
            } else {
                [0.0; 3]
            };

            // Target: uniform-rotation model (omega_dot = 0) when
            // anchored to a rotating body; inertially fixed otherwise.
            let a_tgt = match self.station_body.as_ref() {
                Some(body_name) => {
                    let axes = FrameAxes::BodyFixed(body_name.clone());
                    let xf = j2000_to_axes_rotation(&axes, epoch_et, ctx, None)?;
                    cross3(rotation_vector_j2000(&xf), v_tgt)
                }
                None => [0.0; 3],
            };

            let a_rel = sub3(a_obs, a_tgt);
            let rho_ddot_km_s2 = range_acceleration_km_s2(r_rel, v_rel, a_rel);
            let rate_hz_s = doppler_rate_hz_s(self.frequency_hz, rho_ddot_km_s2);
            let term = rate_hz_s.abs() - limit_hz_s;
            g_max = Some(g_max.map_or(term, |current| current.max(term)));
        }

        let g = g_max.ok_or_else(|| {
            LeibnizError::runtime("doppler constraint has no configured tracking limit")
        })?;
        if g.is_nan() {
            Err(LeibnizError::runtime(format!(
                "doppler constraint produced NaN at epoch {epoch_et}"
            )))
        } else {
            Ok(g)
        }
    }

    fn name(&self) -> &str {
        "doppler_trackable"
    }
}

// Compile-time Send + Sync assertion (always checked, not just during
// tests), matching the access-constraint idiom in
// `analysis/access/constraint.rs`.
const _: () = {
    const fn assert_send_sync<T: Send + Sync>() {}
    assert_send_sync::<DopplerTrackableConstraint>();
};

#[cfg(test)]
mod tests {
    use super::*;
    use crate::environment::{
        bodies::BodyRegistry,
        spice::{SpiceBackend, SpiceCapabilities},
    };

    // -----------------------------------------------------------------
    // Per-module SpiceBackend stubs (comms/contacts.rs test idiom)
    // -----------------------------------------------------------------

    /// SPICE stub that must never be reached (hand-built-state tests).
    struct NullSpice;
    impl SpiceBackend for NullSpice {
        fn load_kernels(&self) -> LeibnizResult<()> {
            unimplemented!()
        }
        fn validate_body_fixed_frame(&self, _: &str) -> LeibnizResult<String> {
            unimplemented!()
        }
        fn pxform(&self, _: &str, _: &str, _: f64) -> LeibnizResult<[[f64; 3]; 3]> {
            unimplemented!()
        }
        fn sxform(&self, _: &str, _: &str, _: f64) -> LeibnizResult<[[f64; 6]; 6]> {
            unimplemented!()
        }
        fn spkezr(&self, _: &str, _: f64, _: &str, _: &str, _: &str) -> LeibnizResult<[f64; 6]> {
            unimplemented!()
        }
    }

    /// SPICE stub whose frame queries fail (error-propagation test).
    struct FailSpice;
    impl SpiceBackend for FailSpice {
        fn capabilities(&self) -> SpiceCapabilities {
            SpiceCapabilities::ALL
        }

        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }
        fn validate_body_fixed_frame(&self, _: &str) -> LeibnizResult<String> {
            Err(LeibnizError::runtime("spice frame data unavailable"))
        }
        fn pxform(&self, _: &str, _: &str, _: f64) -> LeibnizResult<[[f64; 3]; 3]> {
            unimplemented!()
        }
        fn sxform(&self, _: &str, _: &str, _: f64) -> LeibnizResult<[[f64; 6]; 6]> {
            Err(LeibnizError::runtime("spice rotation unavailable"))
        }
        fn spkezr(&self, _: &str, _: f64, _: &str, _: &str, _: &str) -> LeibnizResult<[f64; 6]> {
            unimplemented!()
        }
    }

    /// SPICE stub for a body-fixed frame rotating uniformly about +Z at
    /// `omega_rad_s`: `sxform`(body-fixed to J2000) is `[[R, 0],
    /// [Rdot, R]]` with `R = Rz(omega * et)` (the `comms/contacts.rs`
    /// rotating stub).
    struct RotatingSpice {
        omega_rad_s: f64,
    }
    impl SpiceBackend for RotatingSpice {
        fn capabilities(&self) -> SpiceCapabilities {
            SpiceCapabilities::ALL
        }

        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }
        fn validate_body_fixed_frame(&self, _: &str) -> LeibnizResult<String> {
            Ok("IAU_EARTH".to_string())
        }
        fn pxform(&self, _: &str, _: &str, et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
            let (s, c) = (self.omega_rad_s * et).sin_cos();
            Ok([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
        }
        fn sxform(&self, _: &str, _: &str, et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
            let (s, c) = (self.omega_rad_s * et).sin_cos();
            let w = self.omega_rad_s;
            Ok([
                [c, -s, 0.0, 0.0, 0.0, 0.0],
                [s, c, 0.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
                [-w * s, -w * c, 0.0, c, -s, 0.0],
                [w * c, -w * s, 0.0, s, c, 0.0],
                [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            ])
        }
        fn spkezr(&self, _: &str, _: f64, _: &str, _: &str, _: &str) -> LeibnizResult<[f64; 6]> {
            unimplemented!()
        }
    }

    // -----------------------------------------------------------------
    // Fixtures
    // -----------------------------------------------------------------

    const F_HZ: f64 = 8.425e9;
    const C_M_S: f64 = 299_792_458.0;

    fn limits(shift_hz: Option<f64>, rate_hz_s: Option<f64>) -> TrackingLimits {
        TrackingLimits {
            max_abs_doppler_hz: shift_hz,
            max_abs_doppler_rate_hz_s: rate_hz_s,
        }
    }

    fn state(r_km: [f64; 3], v_km_s: [f64; 3]) -> [f64; 6] {
        [r_km[0], r_km[1], r_km[2], v_km_s[0], v_km_s[1], v_km_s[2]]
    }

    fn expect_validation_containing(
        result: LeibnizResult<DopplerTrackableConstraint>,
        needles: &[&str],
    ) {
        let err = result.expect_err("expected a validation rejection");
        let msg = err.to_string();
        for needle in needles {
            assert!(
                msg.contains(needle),
                "message '{msg}' should contain '{needle}'"
            );
        }
    }

    // -----------------------------------------------------------------
    // Tests
    // -----------------------------------------------------------------

    /// Shift-limit sign cases on hand-built states, both signs of the
    /// range rate: `g < 0` when |shift| clears the limit, `g > 0` when it
    /// violates it, and g equals |shift| - limit.
    #[test]
    fn shift_limit_sign_cases() {
        let spice = NullSpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let target = [0.0; 6];
        // |shift| for |rho_dot| = 7.5 km/s (about 2.1076e5 Hz).
        let shift_abs_hz = F_HZ * (7.5 * 1.0e3) / C_M_S;

        for radial_rate_km_s in [7.5, -7.5] {
            let observer = state([1000.0, 0.0, 0.0], [radial_rate_km_s, 0.0, 0.0]);

            // Generous limit: trackable (g < 0).
            let generous = DopplerTrackableConstraint::new(F_HZ, limits(Some(3.0e5), None))
                .expect("constraint should build");
            let g = generous
                .g(0.0, &observer, &target, &ctx)
                .expect("constraint evaluation should succeed");
            assert!(g < 0.0, "rate {radial_rate_km_s}: g {g} should be negative");
            let expected = shift_abs_hz - 3.0e5;
            assert!(
                ((g - expected) / expected).abs() <= 1e-12,
                "rate {radial_rate_km_s}: g {g} vs expected {expected}"
            );

            // Tight limit: violated (g > 0).
            let tight = DopplerTrackableConstraint::new(F_HZ, limits(Some(1.0e5), None))
                .expect("constraint should build");
            let g = tight
                .g(0.0, &observer, &target, &ctx)
                .expect("constraint evaluation should succeed");
            assert!(g > 0.0, "rate {radial_rate_km_s}: g {g} should be positive");
            let expected = shift_abs_hz - 1.0e5;
            assert!(
                ((g - expected) / expected).abs() <= 1e-12,
                "rate {radial_rate_km_s}: g {g} vs expected {expected}"
            );
        }
    }

    /// With both limits configured, g is the max of the two terms (AND
    /// semantics) — exercised on states where the terms differ in sign.
    #[test]
    fn both_limits_g_is_max_of_terms() {
        let spice = NullSpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let target = [0.0; 6];
        let constraint = DopplerTrackableConstraint::new(F_HZ, limits(Some(1.0e5), Some(100.0)))
            .expect("constraint should build");

        // Case A: transverse velocity at closest approach — the shift is
        // exactly 0 (term1 = -1e5 < 0) while rho_ddot = v^2/rho = 0.025
        // km/s^2 makes |rate| about 702.6 Hz/s (term2 > 0): g = term2.
        let observer = state([1000.0, 0.0, 0.0], [0.0, 5.0, 0.0]);
        let g = constraint
            .g(0.0, &observer, &target, &ctx)
            .expect("constraint evaluation should succeed");
        let expected_rate_abs = F_HZ * (0.025 * 1.0e3) / C_M_S;
        let expected_term2 = expected_rate_abs - 100.0;
        assert!(g > 0.0, "case A: g {g} should be positive");
        assert!(
            ((g - expected_term2) / expected_term2).abs() <= 1e-12,
            "case A: g {g} vs rate term {expected_term2}"
        );

        // Case B: purely radial opening velocity — |shift| about 2.1e5 Hz
        // violates the 1e5 Hz limit (term1 > 0) while rho_ddot =
        // (v^2 - rho_dot^2)/rho is exactly 0 (term2 = -100 < 0): g = term1.
        let observer = state([1000.0, 0.0, 0.0], [7.5, 0.0, 0.0]);
        let g = constraint
            .g(0.0, &observer, &target, &ctx)
            .expect("constraint evaluation should succeed");
        let expected_term1 = F_HZ * (7.5 * 1.0e3) / C_M_S - 1.0e5;
        assert!(g > 0.0, "case B: g {g} should be positive");
        assert!(
            ((g - expected_term1) / expected_term1).abs() <= 1e-12,
            "case B: g {g} vs shift term {expected_term1}"
        );
    }

    /// Continuity probe for the Brent refinement: two states straddling
    /// the shift limit give g values of opposite sign and small magnitude.
    #[test]
    fn continuity_probe_straddles_shift_limit() {
        let spice = NullSpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let target = [0.0; 6];
        let limit_hz = 2.0e5;
        let constraint = DopplerTrackableConstraint::new(F_HZ, limits(Some(limit_hz), None))
            .expect("constraint should build");

        // The radial rate at which |shift| exactly hits the limit.
        let rho_dot_star_km_s = limit_hz * C_M_S / (F_HZ * 1.0e3);

        let g_below = {
            let observer = state(
                [1000.0, 0.0, 0.0],
                [rho_dot_star_km_s * (1.0 - 1.0e-6), 0.0, 0.0],
            );
            constraint
                .g(0.0, &observer, &target, &ctx)
                .expect("constraint evaluation should succeed")
        };
        let g_above = {
            let observer = state(
                [1000.0, 0.0, 0.0],
                [rho_dot_star_km_s * (1.0 + 1.0e-6), 0.0, 0.0],
            );
            constraint
                .g(0.0, &observer, &target, &ctx)
                .expect("constraint evaluation should succeed")
        };

        assert!(g_below < 0.0, "just-below state: g {g_below}");
        assert!(g_above > 0.0, "just-above state: g {g_above}");
        // Small magnitude on both sides (about 0.2 Hz for the 1e-6
        // straddle), so Brent sees a well-conditioned crossing.
        assert!(g_below.abs() <= 1.0, "g below magnitude {}", g_below.abs());
        assert!(g_above.abs() <= 1.0, "g above magnitude {}", g_above.abs());
    }

    /// Any NaN state component is invalid input.
    #[test]
    fn nan_state_component_is_an_error() {
        let spice = NullSpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let constraint = DopplerTrackableConstraint::new(F_HZ, limits(Some(1.0e5), Some(100.0)))
            .expect("constraint should build");

        let good = state([1000.0, 0.0, 0.0], [7.5, 0.0, 0.0]);
        let mut bad_observer = good;
        bad_observer[0] = f64::NAN;
        assert!(constraint.g(0.0, &bad_observer, &good, &ctx).is_err());
        let mut bad_target = good;
        bad_target[4] = f64::NAN;
        assert!(constraint.g(0.0, &good, &bad_target, &ctx).is_err());
    }

    /// With a station body configured, a frame-transform failure is returned.
    #[test]
    fn frame_failure_is_an_error() {
        let spice = FailSpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let constraint = DopplerTrackableConstraint::new(F_HZ, limits(None, Some(100.0)))
            .expect("constraint should build")
            .with_station_body("earth");

        let observer = state([7378.137, 0.0, 0.0], [0.0, 0.0, 0.0]);
        let target = state([6378.137, 0.0, 0.0], [0.0, 0.4665, 0.0]);
        assert!(constraint.g(0.0, &observer, &target, &ctx).is_err());
    }

    /// End-to-end uniform-rotation target acceleration: with the rotating
    /// sxform stub and an inertially pinned observer (mu = 0), the rate
    /// term recovered from g must match the trig closed form
    /// `rho_ddot = (R0 Re w^2 cos(theta) - rho_dot^2)/rho` within 1e-9
    /// relative.
    #[test]
    fn uniform_rotation_target_acceleration_matches_trig() {
        const OMEGA_RAD_S: f64 = 1.0e-4;
        const R0_KM: f64 = 7378.137;
        const RE_KM: f64 = 6378.137;
        const RATE_LIMIT_HZ_S: f64 = 1.0;

        let spice = RotatingSpice {
            omega_rad_s: OMEGA_RAD_S,
        };
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let constraint = DopplerTrackableConstraint::new(F_HZ, limits(None, Some(RATE_LIMIT_HZ_S)))
            .expect("constraint should build")
            .with_station_body("earth");

        // Observer pinned at [R0, 0, 0] with zero velocity; the target is
        // the rotating station's J2000 state (initially [Re, 0, 0]).
        let observer = state([R0_KM, 0.0, 0.0], [0.0, 0.0, 0.0]);
        for epoch_et in [1000.0, 10_000.0, 20_000.0, 40_000.0] {
            let theta = OMEGA_RAD_S * epoch_et;
            let (s, c) = theta.sin_cos();
            let target = state(
                [RE_KM * c, RE_KM * s, 0.0],
                [-RE_KM * OMEGA_RAD_S * s, RE_KM * OMEGA_RAD_S * c, 0.0],
            );

            // Rate-only limits: g = |rate| - limit.
            let g = constraint
                .g(epoch_et, &observer, &target, &ctx)
                .expect("constraint evaluation should succeed");
            let rate_abs_hz_s = g + RATE_LIMIT_HZ_S;

            // Independent trig closed form.
            let rho = (R0_KM * R0_KM + RE_KM * RE_KM - 2.0 * R0_KM * RE_KM * c).sqrt();
            let rho_dot = R0_KM * RE_KM * OMEGA_RAD_S * s / rho;
            let rho_ddot =
                (R0_KM * RE_KM * OMEGA_RAD_S * OMEGA_RAD_S * c - rho_dot * rho_dot) / rho;
            let expected_abs = (F_HZ * rho_ddot * 1000.0 / C_M_S).abs();
            assert!(expected_abs > 0.0, "theta {theta}: vacuous oracle");

            let rel = ((rate_abs_hz_s - expected_abs) / expected_abs).abs();
            assert!(
                rel <= 1e-9,
                "theta {theta}: |rate| {rate_abs_hz_s} vs closed form {expected_abs}, \
                 relative error {rel}"
            );
        }
    }

    /// Validation rejections name the offending fields.
    #[test]
    fn validation_rejections() {
        // No limits at all: the error names both fields.
        expect_validation_containing(
            DopplerTrackableConstraint::new(F_HZ, limits(None, None)),
            &["max_abs_doppler_hz", "max_abs_doppler_rate_hz_s"],
        );

        // Zero / negative / NaN limit values name the field.
        for bad in [0.0, -1.0, f64::NAN] {
            expect_validation_containing(
                DopplerTrackableConstraint::new(F_HZ, limits(Some(bad), None)),
                &["max_abs_doppler_hz"],
            );
            expect_validation_containing(
                DopplerTrackableConstraint::new(F_HZ, limits(None, Some(bad))),
                &["max_abs_doppler_rate_hz_s"],
            );
        }

        // Non-positive or NaN frequency.
        for bad in [0.0, -8.425e9, f64::NAN] {
            expect_validation_containing(
                DopplerTrackableConstraint::new(bad, limits(Some(1.0e5), None)),
                &["frequency_hz"],
            );
        }

        // Negative or NaN mu.
        for bad in [-1.0, f64::NAN] {
            expect_validation_containing(
                DopplerTrackableConstraint::new(F_HZ, limits(Some(1.0e5), None))
                    .expect("base constraint should build")
                    .with_central_mu(bad),
                &["central_mu_km3_s2"],
            );
        }
    }

    /// g never panics on coincident observer/target states: it returns
    /// INFINITY or a finite value, never NaN. The all-zero state also
    /// exercises the two-body 0/0 guard at the frame center.
    #[test]
    fn coincident_states_never_panic_or_nan() {
        let spice = NullSpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let constraint = DopplerTrackableConstraint::new(F_HZ, limits(Some(1.0e5), Some(100.0)))
            .expect("constraint should build")
            .with_central_mu(398600.4418)
            .expect("mu should validate");

        let coincident = state([7000.0, 0.0, 0.0], [0.0, 7.5, 0.0]);
        let zeros = [0.0; 6];
        for st in [coincident, zeros] {
            let g = constraint
                .g(0.0, &st, &st, &ctx)
                .expect("constraint evaluation should succeed");
            assert!(!g.is_nan(), "g must never be NaN, got {g}");
        }
    }

    /// Constructor defaults and builders round-trip through the getters.
    #[test]
    fn getters_round_trip() {
        let base = DopplerTrackableConstraint::new(F_HZ, limits(Some(1.0e5), Some(100.0)))
            .expect("constraint should build");
        assert_eq!(base.frequency_hz(), F_HZ);
        assert_eq!(base.limits(), limits(Some(1.0e5), Some(100.0)));
        assert_eq!(base.central_mu_km3_s2(), 0.0);
        assert!(base.station_body().is_none());
        assert_eq!(base.name(), "doppler_trackable");

        let built = base
            .with_central_mu(398600.4418)
            .expect("mu should validate")
            .with_station_body("earth");
        assert_eq!(built.central_mu_km3_s2(), 398600.4418);
        assert_eq!(
            built.station_body().map(BodyRegistryKey::as_str),
            Some("earth")
        );
    }
}
