//! `LinkClosureConstraint` (C2; atmosphere-aware since C3,
//! attitude-aware since C9): the RF link-closure switching function.
//!
//! FROZEN conventions: `margin_db = achieved - required` (single numeric
//! home [`LinkBudget`], all dB math via `comms/link/units.rs`); the link
//! closes iff `margin_db >= closure_threshold_db`; the switching function
//! is `g = closure_threshold_db - margin_db` (the comms.md-corrected form,
//! NOT required-minus-achieved) so `g < 0` = link closed = access,
//! matching the existing access-engine convention. `g` is continuous in
//! time: the margin is continuous in range, the C3 atmospheric term is
//! continuous in elevation (the `environment/rf` validity-floor clamp
//! keeps the attenuation continuous there too) with the elevation
//! continuous in the J2000 states, and the C9 attitude-pointing term is
//! continuous because a slerp attitude is continuous in time and the
//! off-boresight angle is continuous in the states — exactly what the
//! `compute_access` Brent root refinement requires. Invalid states and
//! attitude-source failures are returned as errors (never panic, never NaN).
//! Under `FreeSpaceOnly` (the `new` default) the
//! evaluation path is BIT-IDENTICAL to the C2 free-space constraint: the
//! atmospheric term is 0.0 with no elevation derivation at all. Without
//! `with_attitude_pointing` both off-boresight angles are the literal
//! `0.0` of the pre-C9 IdealPointing path, bit-identically; with it the
//! C9 seam is DELIVERED: the attitude-driven off-boresight angle of the
//! pointed end enters the frozen C1 chain through [`LinkSample`].

use core::fmt;
use std::sync::Arc;

use crate::{
    analysis::access::AccessConstraint,
    comms::link::{
        budget::{LinkBudget, LinkSample},
        pointing::{AttitudePointing, PointedEnd, off_boresight_rad},
    },
    environment::rf::{RfPropagationConfig, RfPropagationModel, build_rf_propagation},
    math::numerics::math::{dot3, norm3, scale3, sub3},
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
    },
};

/// Below this target-position norm (km) an atmospheric link-closure
/// constraint cannot derive a local-up direction: an atmospheric
/// link-closure constraint requires a ground-anchored target (a body-frame
/// radial J2000 position, e.g. the `GroundStationSpec` `StateProvider`),
/// so a near-origin target is an evaluation error.
const TARGET_UP_DEGENERATE_KM: f64 = 1e-6;

/// Access constraint satisfied while a static link budget closes at a
/// given threshold: `g = closure_threshold_db - margin_db`, `g < 0` =
/// access. Since C3 the margin includes the per-instant atmospheric
/// attenuation of the configured `environment/rf` model (elevation and
/// frequency dependent; `FreeSpaceOnly` keeps the legacy free-space path
/// bit-identically).
pub struct LinkClosureConstraint {
    /// Validated direction-agnostic budget evaluated at each instant.
    budget: LinkBudget,
    /// Closure threshold, dB: the link closes iff
    /// `margin_db >= closure_threshold_db`.
    closure_threshold_db: f64,
    /// Validated RF propagation configuration (the pure-data identity of
    /// `rf_model`; also the `Clone`/`PartialEq`/`Debug` surface).
    rf_propagation: RfPropagationConfig,
    /// The built model matching `rf_propagation` (rebuilt on clone).
    rf_model: Box<dyn RfPropagationModel>,
    /// Optional attitude-driven spacecraft-antenna pointing (C9); `None`
    /// means ideal pointing (zero off-boresight at both ends — the exact
    /// pre-C9 behavior).
    attitude: Option<AttitudePointing>,
}

impl LinkClosureConstraint {
    /// Build a validated link-closure constraint.
    ///
    /// The budget is already validated by [`LinkBudget::new`] /
    /// [`LinkBudget::from_ends`] and is not re-validated here; only the
    /// threshold is checked (it must be finite). The RF propagation model
    /// starts as [`RfPropagationConfig::FreeSpaceOnly`] (the factory is
    /// infallible for it), preserving the C2 semantics bit-identically;
    /// use [`Self::with_rf_propagation`] to make the constraint
    /// atmosphere-aware.
    pub fn new(budget: LinkBudget, closure_threshold_db: f64) -> LeibnizResult<Self> {
        if !closure_threshold_db.is_finite() {
            return Err(LeibnizError::validation(format!(
                "link closure closure_threshold_db must be finite, got {closure_threshold_db}"
            )));
        }
        Ok(Self {
            budget,
            closure_threshold_db,
            rf_propagation: RfPropagationConfig::FreeSpaceOnly,
            rf_model: build_rf_propagation(&RfPropagationConfig::FreeSpaceOnly)?,
            attitude: None,
        })
    }

    /// Apply attitude-driven spacecraft-antenna pointing (C9 builder);
    /// without it the constraint keeps ideal pointing (zero off-boresight
    /// at both ends — the exact pre-C9 behavior).
    pub fn with_attitude_pointing(mut self, pointing: AttitudePointing) -> Self {
        self.attitude = Some(pointing);
        self
    }

    /// Select the RF propagation model applied per instant (C3 builder).
    ///
    /// Validates `config` through [`build_rf_propagation`] (which calls
    /// `config.validate()`), storing both the pure-data config and the
    /// built model. The budget's carrier is known here, so a config
    /// whose frequency-validity windows exclude it is rejected loudly
    /// (`RfPropagationConfig::validate_carrier_frequency_hz`) instead of
    /// letting eval silently flat-clamp the carrier.
    pub fn with_rf_propagation(mut self, config: RfPropagationConfig) -> LeibnizResult<Self> {
        config.validate_carrier_frequency_hz(self.budget.frequency_hz())?;
        self.rf_model = build_rf_propagation(&config)?;
        self.rf_propagation = config;
        Ok(self)
    }

    /// The static link budget this constraint evaluates.
    pub fn budget(&self) -> &LinkBudget {
        &self.budget
    }

    /// Closure threshold, dB (FROZEN margin sign: the link closes iff
    /// `margin_db >= closure_threshold_db`).
    pub fn closure_threshold_db(&self) -> f64 {
        self.closure_threshold_db
    }

    /// The RF propagation configuration applied per instant.
    pub fn rf_propagation(&self) -> RfPropagationConfig {
        self.rf_propagation
    }
}

impl Clone for LinkClosureConstraint {
    /// Rebuild the model from the stored (already validated) config: the
    /// pure-data config is the single identity of the model.
    fn clone(&self) -> Self {
        Self {
            budget: self.budget.clone(),
            closure_threshold_db: self.closure_threshold_db,
            rf_propagation: self.rf_propagation,
            rf_model: build_rf_propagation(&self.rf_propagation)
                .expect("validated rf propagation config must rebuild"),
            attitude: self.attitude.clone(),
        }
    }
}

impl PartialEq for LinkClosureConstraint {
    /// Pure-data equality: budget, threshold, and RF propagation config
    /// (the built model is fully determined by the config). The C9
    /// attitude pointing compares as: both `None`, or both `Some` with
    /// equal end, per-component bit-equal boresight, and `Arc::ptr_eq`
    /// attitude sources (identity, not value, for the trait object).
    fn eq(&self, other: &Self) -> bool {
        let attitude_eq = match (&self.attitude, &other.attitude) {
            (None, None) => true,
            (Some(a), Some(b)) => {
                a.end() == b.end()
                    && a.boresight_b()
                        .iter()
                        .zip(b.boresight_b().iter())
                        .all(|(x, y)| x.to_bits() == y.to_bits())
                    && Arc::ptr_eq(a.source(), b.source())
            }
            _ => false,
        };
        self.budget == other.budget
            && self.closure_threshold_db == other.closure_threshold_db
            && self.rf_propagation == other.rf_propagation
            && attitude_eq
    }
}

impl fmt::Debug for LinkClosureConstraint {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("LinkClosureConstraint")
            .field("budget", &self.budget)
            .field("closure_threshold_db", &self.closure_threshold_db)
            .field("rf_propagation", &self.rf_propagation)
            .field("rf_model", &self.rf_model.model_id())
            .field("attitude", &self.attitude)
            .finish()
    }
}

impl AccessConstraint for LinkClosureConstraint {
    /// `g = closure_threshold_db - margin_db` evaluated at the instant's
    /// slant range with the configured per-instant atmospheric term and —
    /// when attitude pointing is configured (C9) — the attitude-driven
    /// off-boresight angle on the pointed end.
    ///
    /// Under `FreeSpaceOnly` the atmospheric term is 0.0 WITHOUT any
    /// elevation derivation — the bit-identical legacy C2 path, valid for
    /// arbitrary space targets. Otherwise the station-local elevation is
    /// derived under the FROZEN spherical-geodesy convention: the target's
    /// J2000 position is radial for a ground-anchored target (the
    /// `GroundStationSpec` `StateProvider` includes body rotation), so
    /// `up = unit(target)`; `sin_el = dot(observer - target, up) / range`
    /// clamped into [-1, 1]; `elevation = asin(sin_el)`; the attenuation
    /// is the model at (budget frequency, elevation).
    ///
    /// C9 attitude path: without `with_attitude_pointing` both
    /// off-boresight angles are the literal `0.0` (the pre-C9
    /// IdealPointing path, bit-identical). With it, the body-to-inertial
    /// attitude is sampled at `epoch_et` from the `AttitudeSource` and the
    /// line of sight is `target - observer` — FROZEN orientation contract:
    /// the OBSERVER must be the attitude-bearing spacecraft and the TARGET
    /// the far end, exactly the `ContactService` convention (mirroring the
    /// `ElevationConstraint` observer-is-the-spacecraft trap). The angle
    /// lands on the transmit or receive [`LinkSample`] slot per
    /// [`PointedEnd`]; the other end keeps `0.0`.
    ///
    /// `g` stays continuous in time (what the `compute_access` Brent
    /// refinement requires): the attenuation is continuous in elevation by
    /// the validity-floor clamp, the elevation is continuous in the
    /// states, a slerp attitude is continuous in time, and the
    /// off-boresight angle is continuous in the states.
    ///
    /// Fallible (never panic, never emit a non-finite switching value): non-finite position components,
    /// a target-position norm below [`TARGET_UP_DEGENERATE_KM`] on the
    /// atmospheric path, an erroring attitude source, or a NaN result
    /// return an error. Coincident states are invalid link geometry and
    /// return an error before access-window refinement can consume them.
    fn g(
        &self,
        epoch_et: f64,
        observer: &[f64; 6],
        target: &[f64; 6],
        _ctx: &Context<'_>,
    ) -> LeibnizResult<f64> {
        let observer_pos = [observer[0], observer[1], observer[2]];
        let target_pos = [target[0], target[1], target[2]];
        if observer_pos
            .iter()
            .chain(target_pos.iter())
            .any(|component| !component.is_finite())
        {
            return Err(LeibnizError::runtime(
                "link closure received a non-finite observer or target position",
            ));
        }
        // Both states are J2000 km per the StateProvider contract, so the
        // norm of the difference IS the slant range.
        let range_km = norm3(sub3(target_pos, observer_pos));
        let atmospheric_db = match self.rf_propagation {
            // Legacy C2 path, bit-identical: no elevation derivation.
            RfPropagationConfig::FreeSpaceOnly => 0.0,
            RfPropagationConfig::ItuAnalytic { .. } => {
                let target_norm_km = norm3(target_pos);
                if target_norm_km < TARGET_UP_DEGENERATE_KM {
                    return Err(LeibnizError::runtime(
                        "atmospheric link closure cannot derive local up from a near-origin target",
                    ));
                }
                // FROZEN spherical geodesy: unit(target) IS the local up.
                let up = scale3(target_pos, 1.0 / target_norm_km);
                let sin_el = (dot3(sub3(observer_pos, target_pos), up) / range_km).clamp(-1.0, 1.0);
                let elevation_rad = sin_el.asin();
                self.rf_model
                    .attenuation_db(self.budget.frequency_hz(), elevation_rad)?
            }
        };
        let (tx_off_boresight_rad, rx_off_boresight_rad) = match &self.attitude {
            // Ideal pointing: both angles are the literal 0.0 — the
            // pre-C9 path MUST stay bit-identical.
            None => (0.0, 0.0),
            Some(pointing) => {
                let q_bi = pointing.source().attitude_at(epoch_et).map_err(|error| {
                    LeibnizError::runtime(format!(
                        "link closure attitude source failed at epoch {epoch_et}: {error}"
                    ))
                })?;
                // FROZEN orientation contract: the observer is the
                // attitude-bearing spacecraft and the target is the far
                // end (the ContactService convention, mirroring the
                // ElevationConstraint observer-is-the-spacecraft trap).
                let los_i = sub3(target_pos, observer_pos);
                let theta =
                    off_boresight_rad(q_bi, pointing.boresight_b(), los_i).map_err(|error| {
                        LeibnizError::runtime(format!(
                            "link closure pointing evaluation failed at epoch {epoch_et}: {error}"
                        ))
                    })?;
                match pointing.end() {
                    PointedEnd::Transmit => (theta, 0.0),
                    PointedEnd::Receive => (0.0, theta),
                }
            }
        };
        let sample = LinkSample::new(
            range_km,
            tx_off_boresight_rad,
            rx_off_boresight_rad,
            atmospheric_db,
        )
        .map_err(|error| {
            LeibnizError::runtime(format!(
                "link closure sample validation failed at epoch {epoch_et}: {error}"
            ))
        })?;
        let margin_db = self
            .budget
            .evaluate(&sample)
            .map_err(|error| {
                LeibnizError::runtime(format!(
                    "link closure budget evaluation failed at epoch {epoch_et}: {error}"
                ))
            })?
            .margin_db;
        let g = self.closure_threshold_db - margin_db;
        if !g.is_finite() {
            Err(LeibnizError::runtime(format!(
                "link closure produced non-finite switching value {g} at epoch {epoch_et}"
            )))
        } else {
            Ok(g)
        }
    }

    fn name(&self) -> &str {
        "link_closure"
    }
}

// Compile-time Send + Sync assertion (always checked, not just during
// tests), matching the access-constraint idiom in
// `analysis/access/constraint.rs`.
const _: () = {
    const fn assert_send_sync<T: Send + Sync>() {}
    assert_send_sync::<LinkClosureConstraint>();
};

#[cfg(test)]
mod tests {
    use core::f64::consts::PI;

    use super::*;
    use crate::{
        analysis::{
            access::{CompositeConstraint, RangeConstraint},
            adcs::AttitudeSource,
        },
        comms::link::pattern::GainPattern,
        environment::{
            bodies::BodyRegistry,
            rf::{ELEVATION_VALIDITY_FLOOR_RAD, RainPolarization},
            spice::SpiceBackend,
        },
        math::numerics::{
            math::add3,
            quaternion::{QUAT_IDENTITY, Quat, quat_from_axis_angle},
        },
        mission::comms::{Polarization, ReceiverNoise},
    };

    // -----------------------------------------------------------------
    // Per-module SpiceBackend stub (link/service.rs test idiom).
    // RangeConstraint and LinkClosureConstraint never call SPICE, so an
    // unimplemented-method stub suffices.
    // -----------------------------------------------------------------

    struct NullSpice;
    impl SpiceBackend for NullSpice {
        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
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

    /// Run a test body with a Context built on the NullSpice stub.
    fn with_ctx(run: impl FnOnce(&Context<'_>)) {
        let spice = NullSpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        run(&ctx);
    }

    // -----------------------------------------------------------------
    // Fixture: the temp_budget chain from budget.rs tests (8.425 GHz,
    // Gaussian antennas, 214 K system noise temperature, 3.7 Mbit/s,
    // required Eb/N0 4.4 dB).
    // -----------------------------------------------------------------

    fn gaussian(peak_gain_dbi: f64, half_power_beamwidth_rad: f64) -> GainPattern {
        GainPattern::Gaussian {
            peak_gain_dbi,
            half_power_beamwidth_rad,
        }
    }

    fn fixture_budget() -> LinkBudget {
        LinkBudget::new(
            8.425e9,
            17.3,
            1.7,
            gaussian(27.0, 0.05),
            Polarization::Rhcp,
            gaussian(52.3, 0.01),
            Polarization::Linear,
            ReceiverNoise::SystemNoiseTemperature { temp_k: 214.0 },
            0.35,
            3.7e6,
            4.4,
        )
        .expect("budget should build")
    }

    fn constraint(closure_threshold_db: f64) -> LinkClosureConstraint {
        LinkClosureConstraint::new(fixture_budget(), closure_threshold_db)
            .expect("constraint should build")
    }

    /// Target state at `[r, 0, 0]` km with zero velocity.
    fn target_at(range_km: f64) -> [f64; 6] {
        [range_km, 0.0, 0.0, 0.0, 0.0, 0.0]
    }

    const ORIGIN: [f64; 6] = [0.0; 6];

    #[test]
    fn threshold_algebra_bit_exact() {
        with_ctx(|ctx| {
            let budget = fixture_budget();
            for threshold_db in [0.0, 3.0, -2.5] {
                let constraint = constraint(threshold_db);
                for range_km in [500.0, 1500.0, 5000.0] {
                    let g = constraint
                        .g(0.0, &ORIGIN, &target_at(range_km), ctx)
                        .expect("constraint evaluation should succeed");
                    let sample =
                        LinkSample::ideal_free_space(range_km).expect("valid free-space sample");
                    let expected = threshold_db
                        - budget
                            .evaluate(&sample)
                            .expect("valid budget evaluation")
                            .margin_db;
                    assert_eq!(
                        g.to_bits(),
                        expected.to_bits(),
                        "range {range_km} km, threshold {threshold_db} dB: \
                         got {g}, expected {expected}"
                    );
                }
            }
        });
    }

    /// MILESTONE KEY TEST (range form): under IdealPointing,
    /// `margin(r) + fspl_db(r, f)` is constant in `r`, so the closure
    /// range satisfies `fspl_db(r_star, f) = M0 - T`. Inverting the FSPL
    /// closed form with raw f64 ops (not the units.rs helpers) must put
    /// the switching-function root at `r_star` within 1e-9, with strict
    /// sign flips just inside/outside.
    #[test]
    fn analytic_closure_range() {
        with_ctx(|ctx| {
            let budget = fixture_budget();
            let frequency_hz = budget.frequency_hz();
            let sample = LinkSample::ideal_free_space(1000.0).expect("valid probe sample");
            let probe = budget.evaluate(&sample).expect("valid probe evaluation");
            let m0 = probe.margin_db + probe.fspl_db;
            for threshold_db in [0.0, 3.0, -2.5] {
                let constraint = constraint(threshold_db);
                // Raw-f64 FSPL inversion: d_m = c/(4*pi*f) * 10^(fspl/20).
                let r_star_km = (299_792_458.0 / (4.0 * PI * frequency_hz))
                    * 10f64.powf((m0 - threshold_db) / 20.0)
                    / 1000.0;
                let g_at = |r: f64| {
                    constraint
                        .g(0.0, &ORIGIN, &target_at(r), ctx)
                        .expect("constraint evaluation should succeed")
                };
                let g_star = g_at(r_star_km);
                assert!(
                    g_star.abs() <= 1e-9,
                    "threshold {threshold_db} dB: g at r_star {r_star_km} km is {g_star}"
                );
                let g_inside = g_at(r_star_km * (1.0 - 1e-6));
                assert!(
                    g_inside < 0.0,
                    "threshold {threshold_db} dB: g just inside r_star is {g_inside}"
                );
                let g_outside = g_at(r_star_km * (1.0 + 1e-6));
                assert!(
                    g_outside > 0.0,
                    "threshold {threshold_db} dB: g just outside r_star is {g_outside}"
                );
            }
        });
    }

    #[test]
    fn monotone_in_range() {
        with_ctx(|ctx| {
            let constraint = constraint(0.0);
            let mut previous = f64::NEG_INFINITY;
            for i in 0..100 {
                // 100 strictly increasing ranges spanning LEO to cislunar.
                let range_km = 200.0 * 1.1f64.powi(i);
                let g = constraint
                    .g(0.0, &ORIGIN, &target_at(range_km), ctx)
                    .expect("constraint evaluation should succeed");
                assert!(
                    g > previous,
                    "g must strictly increase with range: g({range_km} km) = {g}, \
                     previous {previous}"
                );
                previous = g;
            }
        });
    }

    #[test]
    fn link_consumers_propagate_invalid_geometry_before_window_or_telemetry_output() {
        with_ctx(|ctx| {
            let closure = constraint(0.0);
            let bads = [f64::NAN, f64::INFINITY, f64::NEG_INFINITY];
            // Non-finite state is invalid input, not a no-access value.
            for component in 0..3 {
                for &bad in &bads {
                    let mut observer = ORIGIN;
                    observer[component] = bad;
                    assert!(closure.g(0.0, &observer, &target_at(1000.0), ctx).is_err());

                    let mut target = target_at(1000.0);
                    target[component] = bad;
                    assert!(closure.g(0.0, &ORIGIN, &target, ctx).is_err());
                }
            }
            // Coincident observer/target is invalid geometry. The closure
            // constraint is the boundary immediately upstream of access
            // refinement, so the error occurs before any window is emitted.
            assert!(closure.g(0.0, &ORIGIN, &ORIGIN, ctx).is_err());
            let coincident = [1234.5, -6789.0, 42.0, 1.0, -2.0, 3.0];
            assert!(closure.g(0.0, &coincident, &coincident, ctx).is_err());

            // Invalid attitude geometry is likewise propagated before a
            // switching value (and therefore before telemetry) exists.
            let invalid_attitude = constraint(0.0).with_attitude_pointing(
                AttitudePointing::new(
                    Arc::new(MockAttitudeSource {
                        q_bi: [f64::NAN, 0.0, 0.0, 0.0],
                    }),
                    [1.0, 0.0, 0.0],
                    PointedEnd::Transmit,
                )
                .expect("pointing descriptor should build"),
            );
            assert!(
                invalid_attitude
                    .g(0.0, &ORIGIN, &target_at(1000.0), ctx)
                    .is_err()
            );

            // Adversarial grid: finite valid geometry yields finite output;
            // non-finite or coincident/overflowing geometry yields an error.
            let values = [
                0.0,
                -0.0,
                1.0,
                -1.0,
                1e-300,
                1e300,
                f64::NAN,
                f64::INFINITY,
                f64::NEG_INFINITY,
            ];
            for &a in &values {
                for &b in &values {
                    let observer = [a, b, 0.0, 0.0, 0.0, 0.0];
                    let target = [b, a, 1.0, 0.0, 0.0, 0.0];
                    let result = closure.g(0.0, &observer, &target, ctx);
                    if let Ok(g) = result {
                        assert!(g.is_finite());
                    } else {
                        assert!(
                            !a.is_finite()
                                || !b.is_finite()
                                || a == b
                                || a.abs() > 1e200
                                || b.abs() > 1e200
                        );
                    }
                }
            }
        });
    }

    #[test]
    fn composite_and_with_existing() {
        with_ctx(|ctx| {
            // Regimes against the fixture budget at threshold 0.0 (its
            // analytic closure range is roughly 3.5e5 km):
            // (range_km, max_km, range_violated, link_violated).
            let regimes = [
                // Only the range constraint binds.
                (10_000.0, 5_000.0, true, false),
                // Only the link-closure constraint binds.
                (500_000.0, 1.0e6, false, true),
                // Both satisfied.
                (1_000.0, 5_000.0, false, false),
            ];
            for (range_km, max_km, range_violated, link_violated) in regimes {
                let range_constraint =
                    RangeConstraint::new(max_km).expect("test range constraint should be valid");
                let link_constraint = constraint(0.0);
                let target = target_at(range_km);
                let g_range = range_constraint
                    .g(0.0, &ORIGIN, &target, ctx)
                    .expect("constraint evaluation should succeed");
                let g_link = link_constraint
                    .g(0.0, &ORIGIN, &target, ctx)
                    .expect("constraint evaluation should succeed");
                assert_eq!(
                    g_range > 0.0,
                    range_violated,
                    "range {range_km} km, max {max_km} km: g_range = {g_range}"
                );
                assert_eq!(
                    g_link > 0.0,
                    link_violated,
                    "range {range_km} km: g_link = {g_link}"
                );
                let composite = CompositeConstraint::and(vec![
                    Box::new(range_constraint),
                    Box::new(link_constraint),
                ])
                .expect("composite should build");
                let g_and = composite
                    .g(0.0, &ORIGIN, &target, ctx)
                    .expect("constraint evaluation should succeed");
                assert_eq!(
                    g_and.to_bits(),
                    g_range.max(g_link).to_bits(),
                    "range {range_km} km: composite AND g = {g_and}, \
                     expected max({g_range}, {g_link})"
                );
            }
        });
    }

    #[test]
    fn new_rejects_bad_threshold() {
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let err = LinkClosureConstraint::new(fixture_budget(), bad)
                .expect_err("non-finite threshold must be rejected");
            let msg = err.to_string();
            assert!(
                msg.contains("closure_threshold_db"),
                "message '{msg}' should name closure_threshold_db (value {bad})"
            );
        }
        // Finite thresholds (including negative) build; getters echo.
        let constraint = LinkClosureConstraint::new(fixture_budget(), -2.5)
            .expect("finite threshold should build");
        assert_eq!(constraint.closure_threshold_db(), -2.5);
        assert_eq!(constraint.budget(), &fixture_budget());
        assert_eq!(constraint.name(), "link_closure");
        assert_eq!(
            constraint.rf_propagation(),
            RfPropagationConfig::FreeSpaceOnly
        );
    }

    // -----------------------------------------------------------------
    // C3 atmosphere-aware tests
    // -----------------------------------------------------------------

    /// The fixed C3 `ItuAnalytic` test configuration (water vapor 7.5
    /// g/m^3, rain 25.0 mm/h at 0.01 percent exceedance, 4.0 km rain
    /// height, circular polarization).
    fn itu_config() -> RfPropagationConfig {
        RfPropagationConfig::ItuAnalytic {
            water_vapor_density_g_m3: 7.5,
            rain_rate_mm_h: 25.0,
            rain_exceedance_percent: 0.01,
            rain_height_km: 4.0,
            rain_polarization: RainPolarization::Circular,
        }
    }

    fn itu_constraint(closure_threshold_db: f64) -> LinkClosureConstraint {
        constraint(closure_threshold_db)
            .with_rf_propagation(itu_config())
            .expect("itu constraint should build")
    }

    /// Ground-anchored target at `[6378.137, 0, 0]` km (radial J2000
    /// position, spherical geodesy).
    const GROUND_TARGET_KM: [f64; 3] = [6378.137, 0.0, 0.0];

    /// Observer state at the given station-local elevation and slant
    /// range: `observer = target + range * (cos(el)*tangent + sin(el)*
    /// radial)` with radial `[1,0,0]` (the local up of the ground target)
    /// and tangent `[0,1,0]`.
    fn observer_at_elevation(elevation_rad: f64, range_km: f64) -> [f64; 6] {
        let radial = [1.0, 0.0, 0.0];
        let tangent = [0.0, 1.0, 0.0];
        let direction = add3(
            scale3(tangent, elevation_rad.cos()),
            scale3(radial, elevation_rad.sin()),
        );
        let position = add3(GROUND_TARGET_KM, scale3(direction, range_km));
        [position[0], position[1], position[2], 0.0, 0.0, 0.0]
    }

    fn ground_target_state() -> [f64; 6] {
        [
            GROUND_TARGET_KM[0],
            GROUND_TARGET_KM[1],
            GROUND_TARGET_KM[2],
            0.0,
            0.0,
            0.0,
        ]
    }

    /// `with_rf_propagation(FreeSpaceOnly)` gives `g` bit-equal to the
    /// legacy `new()` constraint on the existing fixture grid (the
    /// explicit free-space model IS the legacy path, not merely close).
    #[test]
    fn free_space_path_bit_identical() {
        with_ctx(|ctx| {
            for threshold_db in [0.0, 3.0, -2.5] {
                let legacy = constraint(threshold_db);
                let explicit = constraint(threshold_db)
                    .with_rf_propagation(RfPropagationConfig::FreeSpaceOnly)
                    .expect("free-space config should build");
                assert_eq!(legacy, explicit);
                for range_km in [500.0, 1500.0, 5000.0] {
                    let g_legacy = legacy
                        .g(0.0, &ORIGIN, &target_at(range_km), ctx)
                        .expect("constraint evaluation should succeed");
                    let g_explicit = explicit
                        .g(0.0, &ORIGIN, &target_at(range_km), ctx)
                        .expect("constraint evaluation should succeed");
                    assert_eq!(
                        g_legacy.to_bits(),
                        g_explicit.to_bits(),
                        "range {range_km} km, threshold {threshold_db} dB: \
                         legacy {g_legacy}, explicit {g_explicit}"
                    );
                }
            }
        });
    }

    /// Atmosphere-aware g algebra: for a ground-anchored target and
    /// observers constructed at known elevations, `g` equals threshold
    /// minus the margin recomputed in-test from a `LinkSample` carrying
    /// the factory-model attenuation at the same derived elevation
    /// (bit-exact), and the derived elevation matches the construction
    /// elevation within 1e-12 rad.
    #[test]
    fn atmosphere_g_algebra() {
        with_ctx(|ctx| {
            let threshold_db = 3.0;
            let range_km = 1500.0;
            let constraint = itu_constraint(threshold_db);
            let budget = fixture_budget();
            let model = build_rf_propagation(&itu_config()).expect("itu model should build");
            let target = ground_target_state();

            for el_deg in [5.0_f64, 10.0, 30.0, 90.0] {
                let el_rad = el_deg.to_radians();
                let observer = observer_at_elevation(el_rad, range_km);
                let g = constraint
                    .g(0.0, &observer, &target, ctx)
                    .expect("constraint evaluation should succeed");

                // In-test mirror of the FROZEN derivation.
                let observer_pos = [observer[0], observer[1], observer[2]];
                let derived_range_km = norm3(sub3(GROUND_TARGET_KM, observer_pos));
                let up = scale3(GROUND_TARGET_KM, 1.0 / norm3(GROUND_TARGET_KM));
                let sin_el = (dot3(sub3(observer_pos, GROUND_TARGET_KM), up) / derived_range_km)
                    .clamp(-1.0, 1.0);
                let derived_el_rad = sin_el.asin();
                assert!(
                    (derived_el_rad - el_rad).abs() <= 1e-12,
                    "construction el {el_rad} rad vs derived {derived_el_rad} rad"
                );

                let atmospheric_db = model
                    .attenuation_db(budget.frequency_hz(), derived_el_rad)
                    .expect("valid atmospheric evaluation");
                assert!(
                    atmospheric_db > 0.0,
                    "el {el_deg} deg: attenuation must be strictly positive"
                );
                let sample = LinkSample::new(derived_range_km, 0.0, 0.0, atmospheric_db)
                    .expect("valid atmospheric sample");
                let margin_db = budget
                    .evaluate(&sample)
                    .expect("valid budget evaluation")
                    .margin_db;
                let expected_g = threshold_db - margin_db;
                assert_eq!(
                    g.to_bits(),
                    expected_g.to_bits(),
                    "el {el_deg} deg: g {g} vs in-test recompute {expected_g}"
                );
            }
        });
    }

    /// An atmospheric constraint requires a ground-anchored target: a
    /// target-position norm below `TARGET_UP_DEGENERATE_KM` returns an
    /// evaluation error, while the
    /// FreeSpaceOnly constraint keeps the origin-target behavior for a
    /// nonzero range, while coincident geometry is rejected.
    #[test]
    fn degenerate_atmospheric_target_is_an_error() {
        with_ctx(|ctx| {
            let itu = itu_constraint(0.0);
            let observer = [1000.0, 0.0, 0.0, 0.0, 0.0, 0.0];
            // Target exactly at the origin (norm 0).
            assert!(itu.g(0.0, &observer, &ORIGIN, ctx).is_err());
            // Target at norm 1e-9 km, still below the 1e-6 km guard.
            let near_origin = [1e-9, 0.0, 0.0, 0.0, 0.0, 0.0];
            assert!(itu.g(0.0, &observer, &near_origin, ctx).is_err());

            // Legacy FreeSpaceOnly behavior is preserved: an origin target
            // with a nonzero range is perfectly evaluable (finite g)...
            let free = constraint(0.0);
            let g_free = free
                .g(0.0, &observer, &ORIGIN, ctx)
                .expect("constraint evaluation should succeed");
            assert!(
                g_free.is_finite(),
                "free-space path must not gain a target guard, got {g_free}"
            );
            // Coincident states are not a physical no-access sentinel.
            assert!(free.g(0.0, &ORIGIN, &ORIGIN, ctx).is_err());
        });
    }

    /// `with_rf_propagation` rejects an `ItuAnalytic` config whose
    /// frequency-validity windows exclude the budget's carrier (the
    /// carrier is known at the builder boundary): a 94 GHz W-band budget
    /// violates the gaseous [1, 57] GHz window, and a 45 GHz budget
    /// violates the rain [1, 40] GHz window while rain is active —
    /// while `FreeSpaceOnly` (no atmospheric fit) still builds.
    #[test]
    fn with_rf_propagation_rejects_out_of_window_carrier() {
        let budget_at = |frequency_hz: f64| {
            LinkBudget::new(
                frequency_hz,
                17.3,
                1.7,
                gaussian(27.0, 0.05),
                Polarization::Rhcp,
                gaussian(52.3, 0.01),
                Polarization::Linear,
                ReceiverNoise::SystemNoiseTemperature { temp_k: 214.0 },
                0.35,
                3.7e6,
                4.4,
            )
            .expect("budget should build")
        };

        // W-band: outside the gaseous window, rejected loudly.
        let err = LinkClosureConstraint::new(budget_at(94.0e9), 0.0)
            .expect("constraint should build")
            .with_rf_propagation(itu_config())
            .expect_err("94 GHz carrier must be rejected by the itu config");
        assert!(
            err.to_string()
                .contains("gaseous model validity window [1, 57] GHz"),
            "message '{err}' should name the gaseous window"
        );

        // Q/V-band with active rain: outside the rain window only.
        let err = LinkClosureConstraint::new(budget_at(45.0e9), 0.0)
            .expect("constraint should build")
            .with_rf_propagation(itu_config())
            .expect_err("45 GHz carrier with rain must be rejected");
        assert!(
            err.to_string()
                .contains("rain model validity window [1, 40] GHz"),
            "message '{err}' should name the rain window"
        );

        // FreeSpaceOnly imposes no window on the same budgets.
        for frequency_hz in [45.0e9, 94.0e9] {
            LinkClosureConstraint::new(budget_at(frequency_hz), 0.0)
                .expect("constraint should build")
                .with_rf_propagation(RfPropagationConfig::FreeSpaceOnly)
                .expect("free space imposes no carrier window");
        }

        // The 8.425 GHz fixture stays valid (regression guard).
        itu_constraint(0.0);
    }

    /// `g` stays continuous across the `environment/rf` 5 degree
    /// elevation validity floor (the attenuation is clamped flat, not
    /// stepped): two observers straddling the floor by 1e-7 rad give g
    /// values differing by less than 1e-6 (what Brent refinement needs).
    ///
    /// A gaseous-only `ItuAnalytic` config (rain rate 0) keeps the
    /// genuine attenuation-vs-elevation slope inside the 1e-6 budget for
    /// a 1e-7 rad straddle: any clamp DISCONTINUITY would be a finite
    /// jump, orders of magnitude above the slope term this bound admits.
    #[test]
    fn g_continuous_across_floor() {
        with_ctx(|ctx| {
            let gaseous_only = RfPropagationConfig::ItuAnalytic {
                water_vapor_density_g_m3: 7.5,
                rain_rate_mm_h: 0.0,
                rain_exceedance_percent: 0.01,
                rain_height_km: 4.0,
                rain_polarization: RainPolarization::Circular,
            };
            let constraint = constraint(0.0)
                .with_rf_propagation(gaseous_only)
                .expect("gaseous-only constraint should build");
            let target = ground_target_state();
            let range_km = 1000.0;
            let below = observer_at_elevation(ELEVATION_VALIDITY_FLOOR_RAD - 1e-7, range_km);
            let above = observer_at_elevation(ELEVATION_VALIDITY_FLOOR_RAD + 1e-7, range_km);
            let g_below = constraint
                .g(0.0, &below, &target, ctx)
                .expect("constraint evaluation should succeed");
            let g_above = constraint
                .g(0.0, &above, &target, ctx)
                .expect("constraint evaluation should succeed");
            assert!(g_below.is_finite() && g_above.is_finite());
            assert!(
                (g_below - g_above).abs() < 1e-6,
                "g across the floor: below {g_below}, above {g_above}"
            );
        });
    }

    // -----------------------------------------------------------------
    // C9 attitude-pointing tests. Mock AttitudeSource impls only: this
    // package codes against the frozen trait, never
    // TelemetryAttitudeSource.
    // -----------------------------------------------------------------

    /// Fixed-attitude mock (body-to-inertial, scalar-first Hamilton).
    #[derive(Debug)]
    struct MockAttitudeSource {
        q_bi: Quat,
    }

    impl AttitudeSource for MockAttitudeSource {
        fn attitude_at(&self, _epoch_et_s: f64) -> LeibnizResult<Quat> {
            Ok(self.q_bi)
        }

        fn time_bounds(&self) -> (f64, f64) {
            (f64::NEG_INFINITY, f64::INFINITY)
        }
    }

    /// Always-erroring mock (e.g. an epoch outside the telemetry span).
    #[derive(Debug)]
    struct FailSource;

    impl AttitudeSource for FailSource {
        fn attitude_at(&self, _epoch_et_s: f64) -> LeibnizResult<Quat> {
            Err(LeibnizError::validation("FailSource always errors"))
        }

        fn time_bounds(&self) -> (f64, f64) {
            (0.0, 0.0)
        }
    }

    /// Pointing whose fixed attitude tilts the `[1, 0, 0]` body boresight
    /// exactly `angle_rad` away from the `+x` line of sight of the
    /// `ORIGIN` -> `target_at(...)` fixture geometry (rotation about `z`,
    /// an axis perpendicular to the los).
    fn off_x_pointing(angle_rad: f64, end: PointedEnd) -> AttitudePointing {
        let q_bi =
            quat_from_axis_angle([0.0, 0.0, 1.0], angle_rad).expect("axis-angle quat builds");
        AttitudePointing::new(Arc::new(MockAttitudeSource { q_bi }), [1.0, 0.0, 0.0], end)
            .expect("pointing should build")
    }

    /// MILESTONE KEY TEST (constraint form): tilting the transmit
    /// boresight by half the 0.05 rad tx HPBW raises `g` by exactly the
    /// 3.0 dB Gaussian rolloff (frozen C0 oracle) relative to the
    /// no-attitude twin, within 1e-12; a full-HPBW tilt gives 12.0 dB.
    #[test]
    fn attitude_margin_drop_equals_pattern_rolloff() {
        with_ctx(|ctx| {
            let target = target_at(1500.0);
            let g_without = constraint(0.0)
                .g(0.0, &ORIGIN, &target, ctx)
                .expect("constraint evaluation should succeed");
            for (angle_rad, expected_drop_db) in [(0.025, 3.0), (0.05, 12.0)] {
                let with_attitude = constraint(0.0)
                    .with_attitude_pointing(off_x_pointing(angle_rad, PointedEnd::Transmit));
                let g_with = with_attitude
                    .g(0.0, &ORIGIN, &target, ctx)
                    .expect("constraint evaluation should succeed");
                let drop_db = g_with - g_without;
                assert!(
                    (drop_db - expected_drop_db).abs() <= 1e-12,
                    "angle {angle_rad} rad: g rose by {drop_db} dB, \
                     expected the {expected_drop_db} dB Gaussian rolloff"
                );
            }
        });
    }

    /// `PointedEnd` routes the angle onto the correct `LinkSample` slot:
    /// with `Receive`, the drop equals the RX pattern rolloff (hpbw 0.01:
    /// exactly 3.0 dB at 0.005 rad) rather than the TX pattern's; and a
    /// GOverT-mode receiver sees the same drop (the `budget.rs`
    /// `g_over_t_db_k` boresight-delta contract).
    #[test]
    fn attitude_end_routing_tx_vs_rx() {
        with_ctx(|ctx| {
            let target = target_at(1500.0);
            let g_without = constraint(0.0)
                .g(0.0, &ORIGIN, &target, ctx)
                .expect("constraint evaluation should succeed");
            // 0.005 rad on the RECEIVE slot: half the 0.01 rad rx HPBW,
            // exactly 3.0 dB.
            let g_rx = constraint(0.0)
                .with_attitude_pointing(off_x_pointing(0.005, PointedEnd::Receive))
                .g(0.0, &ORIGIN, &target, ctx)
                .expect("constraint evaluation should succeed");
            assert!(
                (g_rx - g_without - 3.0).abs() <= 1e-12,
                "rx-end drop {} dB, expected the 3.0 dB rx rolloff",
                g_rx - g_without
            );
            // The SAME 0.005 rad on the TRANSMIT slot lands on the tx
            // pattern (hpbw 0.05): 12*(0.005/0.05)^2 = 0.12 dB — the
            // angle demonstrably reaches the correct slot.
            let g_tx = constraint(0.0)
                .with_attitude_pointing(off_x_pointing(0.005, PointedEnd::Transmit))
                .g(0.0, &ORIGIN, &target, ctx)
                .expect("constraint evaluation should succeed");
            assert!(
                (g_tx - g_without - 0.12).abs() <= 1e-12,
                "tx-end drop {} dB, expected the 0.12 dB tx rolloff",
                g_tx - g_without
            );

            // GOverT-mode receiver: the composite figure is
            // boresight-referenced, so the off-boresight DELTA still
            // applies and the drop is the same 3.0 dB.
            let g_over_t_budget = || {
                LinkBudget::new(
                    8.425e9,
                    17.3,
                    1.7,
                    gaussian(27.0, 0.05),
                    Polarization::Rhcp,
                    gaussian(52.3, 0.01),
                    Polarization::Linear,
                    ReceiverNoise::GOverT {
                        g_over_t_db_k: 30.0,
                    },
                    0.35,
                    3.7e6,
                    4.4,
                )
                .expect("GOverT budget should build")
            };
            let g_gt_without = LinkClosureConstraint::new(g_over_t_budget(), 0.0)
                .expect("constraint should build")
                .g(0.0, &ORIGIN, &target, ctx)
                .expect("constraint evaluation should succeed");
            let g_gt_with = LinkClosureConstraint::new(g_over_t_budget(), 0.0)
                .expect("constraint should build")
                .with_attitude_pointing(off_x_pointing(0.005, PointedEnd::Receive))
                .g(0.0, &ORIGIN, &target, ctx)
                .expect("constraint evaluation should succeed");
            assert!(
                (g_gt_with - g_gt_without - 3.0).abs() <= 1e-12,
                "GOverT rx-end drop {} dB, expected 3.0 dB",
                g_gt_with - g_gt_without
            );
        });
    }

    /// An erroring attitude source and invalid geometry are errors; a healthy
    /// source only produces finite switching values on success.
    #[test]
    fn attitude_source_failure_is_an_error() {
        with_ctx(|ctx| {
            let failing = constraint(0.0).with_attitude_pointing(
                AttitudePointing::new(Arc::new(FailSource), [1.0, 0.0, 0.0], PointedEnd::Transmit)
                    .expect("pointing should build"),
            );
            let error = failing
                .g(0.0, &ORIGIN, &target_at(1500.0), ctx)
                .unwrap_err();
            assert!(error.to_string().contains("attitude source failed"));

            // Adversarial grid with a healthy attitude source: finite output
            // or a typed error, never a numeric sentinel.
            let healthy =
                constraint(0.0).with_attitude_pointing(off_x_pointing(0.0, PointedEnd::Transmit));
            let values = [
                0.0,
                -0.0,
                1.0,
                -1.0,
                1e-300,
                1e300,
                f64::NAN,
                f64::INFINITY,
                f64::NEG_INFINITY,
            ];
            for &a in &values {
                for &b in &values {
                    let observer = [a, b, 0.0, 0.0, 0.0, 0.0];
                    let target = [b, a, 1.0, 0.0, 0.0, 0.0];
                    let result = healthy.g(0.0, &observer, &target, ctx);
                    if let Ok(g) = result {
                        assert!(g.is_finite());
                    }
                }
            }
            // Coincident states have no usable line of sight.
            assert!(healthy.g(0.0, &ORIGIN, &ORIGIN, ctx).is_err());
        });
    }

    /// COMBINED C3 + C9 path: a constraint carrying BOTH an `ItuAnalytic`
    /// atmosphere and attitude pointing evaluates `g` as threshold minus
    /// the margin of ONE `LinkSample` carrying BOTH the per-instant
    /// atmospheric term (factory model at the derived elevation) and the
    /// attitude-driven off-boresight angle on the pointed slot — bit-exact
    /// against the in-test recompute. Twin-difference oracles pin each
    /// term's independence: adding the attitude on top of the atmosphere
    /// raises `g` by exactly the pattern rolloff at theta, and the
    /// atmospheric contribution is identical with and without attitude. A
    /// regression that drops, double-counts, or reorders either term only
    /// when the other is present (e.g. an early return or a rebuilt
    /// `LinkSample` in the attitude arm) fails here while every
    /// single-term test stays green.
    #[test]
    fn atmosphere_and_attitude_combined_g_algebra() {
        with_ctx(|ctx| {
            let threshold_db = 3.0;
            let range_km = 1500.0;
            let budget = fixture_budget();
            let model = build_rf_propagation(&itu_config()).expect("itu model should build");
            let target = ground_target_state();

            // Identity attitude, boresight +x: theta is the angle between
            // +x and the observer-to-target line of sight (well off
            // boresight for every construction elevation below).
            let pointing = AttitudePointing::new(
                Arc::new(MockAttitudeSource {
                    q_bi: QUAT_IDENTITY,
                }),
                [1.0, 0.0, 0.0],
                PointedEnd::Transmit,
            )
            .expect("pointing should build");

            for el_deg in [10.0_f64, 30.0, 60.0] {
                let el_rad = el_deg.to_radians();
                let observer = observer_at_elevation(el_rad, range_km);
                let observer_pos = [observer[0], observer[1], observer[2]];

                let combined =
                    itu_constraint(threshold_db).with_attitude_pointing(pointing.clone());
                let g_both = combined
                    .g(0.0, &observer, &target, ctx)
                    .expect("constraint evaluation should succeed");

                // In-test mirror of BOTH terms on one LinkSample.
                let derived_range_km = norm3(sub3(GROUND_TARGET_KM, observer_pos));
                let up = scale3(GROUND_TARGET_KM, 1.0 / norm3(GROUND_TARGET_KM));
                let sin_el = (dot3(sub3(observer_pos, GROUND_TARGET_KM), up) / derived_range_km)
                    .clamp(-1.0, 1.0);
                let atmospheric_db = model
                    .attenuation_db(budget.frequency_hz(), sin_el.asin())
                    .expect("valid atmospheric evaluation");
                let los_i = sub3(GROUND_TARGET_KM, observer_pos);
                let theta = off_boresight_rad(QUAT_IDENTITY, [1.0, 0.0, 0.0], los_i)
                    .expect("valid pointing geometry");
                let sample = LinkSample::new(derived_range_km, theta, 0.0, atmospheric_db)
                    .expect("valid combined link sample");
                let expected_margin_db = budget
                    .evaluate(&sample)
                    .expect("valid budget evaluation")
                    .margin_db;
                assert_eq!(
                    g_both.to_bits(),
                    (threshold_db - expected_margin_db).to_bits(),
                    "el {el_deg} deg: combined g {g_both} vs in-test recompute {}",
                    threshold_db - expected_margin_db
                );

                // Non-vacuity: both terms are live and material.
                assert!(
                    atmospheric_db > 0.0,
                    "el {el_deg} deg: atmospheric term must be strictly positive"
                );
                assert!(
                    theta > 0.01,
                    "el {el_deg} deg: off-boresight angle {theta} rad must be material"
                );

                // Twin-difference oracles. (1) Attitude on top of the
                // atmosphere raises g by exactly the tx Gaussian rolloff
                // at theta (hpbw 0.05, peak delta 12*(theta/hpbw)^2).
                let g_atmo_only = itu_constraint(threshold_db)
                    .g(0.0, &observer, &target, ctx)
                    .expect("constraint evaluation should succeed");
                let rolloff_db = 12.0 * (theta / 0.05).powi(2);
                assert!(
                    ((g_both - g_atmo_only) - rolloff_db).abs() <= 1e-9,
                    "el {el_deg} deg: attitude delta {} dB vs rolloff {rolloff_db} dB",
                    g_both - g_atmo_only
                );
                // (2) The atmospheric contribution is IDENTICAL with and
                // without attitude (free-space twins isolate it).
                let g_free_attitude = constraint(threshold_db)
                    .with_attitude_pointing(pointing.clone())
                    .g(0.0, &observer, &target, ctx)
                    .expect("constraint evaluation should succeed");
                let g_free_plain = constraint(threshold_db)
                    .g(0.0, &observer, &target, ctx)
                    .expect("constraint evaluation should succeed");
                assert!(
                    ((g_both - g_free_attitude) - (g_atmo_only - g_free_plain)).abs() <= 1e-9,
                    "el {el_deg} deg: atmospheric delta must not depend on attitude presence \
                     (with attitude {}, without {})",
                    g_both - g_free_attitude,
                    g_atmo_only - g_free_plain
                );
            }
        });
    }

    /// A `new()` constraint (attitude `None`) reproduces the pre-C9
    /// fixture grid bit-identically (the `threshold_algebra_bit_exact`
    /// grid), and `PartialEq` distinguishes attitude presence while twins
    /// sharing one `Arc` compare equal (identity-based source equality).
    #[test]
    fn attitude_none_bit_identical_regression() {
        with_ctx(|ctx| {
            let budget = fixture_budget();
            for threshold_db in [0.0, 3.0, -2.5] {
                let none_constraint = constraint(threshold_db);
                for range_km in [500.0, 1500.0, 5000.0] {
                    let g = none_constraint
                        .g(0.0, &ORIGIN, &target_at(range_km), ctx)
                        .expect("constraint evaluation should succeed");
                    let sample =
                        LinkSample::ideal_free_space(range_km).expect("valid free-space sample");
                    let expected = threshold_db
                        - budget
                            .evaluate(&sample)
                            .expect("valid budget evaluation")
                            .margin_db;
                    assert_eq!(
                        g.to_bits(),
                        expected.to_bits(),
                        "range {range_km} km, threshold {threshold_db} dB: \
                         attitude-None g {g} must stay bit-identical to {expected}"
                    );
                }
            }
        });

        // PartialEq: attitude presence distinguishes from the no-attitude
        // twin; two twins sharing one Arc source compare equal.
        let source: Arc<dyn AttitudeSource> = Arc::new(MockAttitudeSource {
            q_bi: QUAT_IDENTITY,
        });
        let pointing =
            AttitudePointing::new(Arc::clone(&source), [1.0, 0.0, 0.0], PointedEnd::Transmit)
                .expect("pointing should build");
        let plain = constraint(0.0);
        let with_attitude = constraint(0.0).with_attitude_pointing(pointing.clone());
        assert_ne!(plain, with_attitude);
        let twin = constraint(0.0).with_attitude_pointing(pointing);
        assert_eq!(with_attitude, twin);
        // Clone clones the attitude Option (Arc clone), keeping the Arc
        // identity: an owned clone still compares equal to the twin.
        let assert_owned_equal = |owned: LinkClosureConstraint, other: &LinkClosureConstraint| {
            assert_eq!(&owned, other);
        };
        assert_owned_equal(with_attitude.clone(), &twin);
        // An identical-quat but DIFFERENT Arc source is not equal
        // (identity-based, not value-based, equality).
        let other_source: Arc<dyn AttitudeSource> = Arc::new(MockAttitudeSource {
            q_bi: QUAT_IDENTITY,
        });
        let other = constraint(0.0).with_attitude_pointing(
            AttitudePointing::new(other_source, [1.0, 0.0, 0.0], PointedEnd::Transmit)
                .expect("pointing should build"),
        );
        assert_ne!(with_attitude, other);
    }
}
