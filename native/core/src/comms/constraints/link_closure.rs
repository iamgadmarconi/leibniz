//! `LinkClosureConstraint` (C2): the RF link-closure switching function.
//!
//! FROZEN conventions: `margin_db = achieved - required` (single numeric
//! home [`LinkBudget`], all dB math via `comms/link/units.rs`); the link
//! closes iff `margin_db >= closure_threshold_db`; the switching function
//! is `g = closure_threshold_db - margin_db` (the comms.md-corrected form,
//! NOT required-minus-achieved) so `g < 0` = link closed = access,
//! matching the existing access-engine convention. `g` is continuous in
//! time because the margin is continuous in range under the IdealPointing
//! assumption, which is exactly what the `compute_access` Brent root
//! refinement requires; fail-safe `f64::INFINITY` on any degenerate input
//! mirrors the other constraints (never panic, never NaN).

use crate::{
    analysis::access::AccessConstraint,
    comms::link::budget::{LinkBudget, LinkSample},
    math::numerics::math::{norm3, sub3},
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
    },
};

/// Access constraint satisfied while a static link budget closes at a
/// given threshold: `g = closure_threshold_db - margin_db`, `g < 0` =
/// access.
#[derive(Debug, Clone, PartialEq)]
pub struct LinkClosureConstraint {
    /// Validated direction-agnostic budget evaluated at each instant.
    budget: LinkBudget,
    /// Closure threshold, dB: the link closes iff
    /// `margin_db >= closure_threshold_db`.
    closure_threshold_db: f64,
}

impl LinkClosureConstraint {
    /// Build a validated link-closure constraint.
    ///
    /// The budget is already validated by [`LinkBudget::new`] /
    /// [`LinkBudget::from_ends`] and is not re-validated here; only the
    /// threshold is checked (it must be finite).
    pub fn new(budget: LinkBudget, closure_threshold_db: f64) -> LeibnizResult<Self> {
        if !closure_threshold_db.is_finite() {
            return Err(LeibnizError::validation(format!(
                "link closure closure_threshold_db must be finite, got {closure_threshold_db}"
            )));
        }
        Ok(Self {
            budget,
            closure_threshold_db,
        })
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
}

impl AccessConstraint for LinkClosureConstraint {
    /// `g = closure_threshold_db - margin_db` evaluated at the instant's
    /// slant range under the C1 IdealPointing seam
    /// ([`LinkSample::ideal_free_space`]: zero off-boresight at both
    /// ends, atmospheric 0.0 — C3/C9 later inject through the same seam).
    ///
    /// Fail-safe: non-finite position components or a NaN result return
    /// `f64::INFINITY` (maximally violated, no access). Coincident states
    /// flow automatically: range 0 gives `fspl_db` +infinity, margin
    /// -infinity, `g` +infinity.
    fn g(&self, _epoch_et: f64, observer: &[f64; 6], target: &[f64; 6], _ctx: &Context<'_>) -> f64 {
        let observer_pos = [observer[0], observer[1], observer[2]];
        let target_pos = [target[0], target[1], target[2]];
        if observer_pos
            .iter()
            .chain(target_pos.iter())
            .any(|component| !component.is_finite())
        {
            return f64::INFINITY;
        }
        // Both states are J2000 km per the StateProvider contract, so the
        // norm of the difference IS the slant range.
        let range_km = norm3(sub3(target_pos, observer_pos));
        let margin_db = self
            .budget
            .evaluate(&LinkSample::ideal_free_space(range_km))
            .margin_db;
        let g = self.closure_threshold_db - margin_db;
        if g.is_nan() { f64::INFINITY } else { g }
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
        analysis::access::{CompositeConstraint, RangeConstraint},
        comms::link::pattern::GainPattern,
        environment::{bodies::BodyRegistry, spice::SpiceBackend},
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
                    let g = constraint.g(0.0, &ORIGIN, &target_at(range_km), ctx);
                    let expected = threshold_db
                        - budget
                            .evaluate(&LinkSample::ideal_free_space(range_km))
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
            let probe = budget.evaluate(&LinkSample::ideal_free_space(1000.0));
            let m0 = probe.margin_db + probe.fspl_db;
            for threshold_db in [0.0, 3.0, -2.5] {
                let constraint = constraint(threshold_db);
                // Raw-f64 FSPL inversion: d_m = c/(4*pi*f) * 10^(fspl/20).
                let r_star_km = (299_792_458.0 / (4.0 * PI * frequency_hz))
                    * 10f64.powf((m0 - threshold_db) / 20.0)
                    / 1000.0;
                let g_at = |r: f64| constraint.g(0.0, &ORIGIN, &target_at(r), ctx);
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
                let g = constraint.g(0.0, &ORIGIN, &target_at(range_km), ctx);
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
    fn fail_safe_never_nan() {
        with_ctx(|ctx| {
            let constraint = constraint(0.0);
            let bads = [f64::NAN, f64::INFINITY, f64::NEG_INFINITY];
            // Non-finite in any of the six position components (either
            // state) returns exactly +infinity.
            for component in 0..3 {
                for &bad in &bads {
                    let mut observer = ORIGIN;
                    observer[component] = bad;
                    let g = constraint.g(0.0, &observer, &target_at(1000.0), ctx);
                    assert_eq!(g, f64::INFINITY, "observer[{component}] = {bad}");

                    let mut target = target_at(1000.0);
                    target[component] = bad;
                    let g = constraint.g(0.0, &ORIGIN, &target, ctx);
                    assert_eq!(g, f64::INFINITY, "target[{component}] = {bad}");
                }
            }
            // Coincident observer/target: range 0 flows to fspl +infinity,
            // margin -infinity, g +infinity (fail-safe, no access).
            assert_eq!(constraint.g(0.0, &ORIGIN, &ORIGIN, ctx), f64::INFINITY);
            let coincident = [1234.5, -6789.0, 42.0, 1.0, -2.0, 3.0];
            assert_eq!(
                constraint.g(0.0, &coincident, &coincident, ctx),
                f64::INFINITY
            );
            // Adversarial grid: no combination ever yields NaN.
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
                    let g = constraint.g(0.0, &observer, &target, ctx);
                    assert!(!g.is_nan(), "observer x/y = {a}/{b}, target x/y = {b}/{a}");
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
                let range_constraint = RangeConstraint::new(max_km);
                let link_constraint = constraint(0.0);
                let target = target_at(range_km);
                let g_range = range_constraint.g(0.0, &ORIGIN, &target, ctx);
                let g_link = link_constraint.g(0.0, &ORIGIN, &target, ctx);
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
                let g_and = composite.g(0.0, &ORIGIN, &target, ctx);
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
    }
}
