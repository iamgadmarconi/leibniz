//! Access-pass detection algorithm.
//!
//! Provides [`compute_access`], which finds all time intervals during which
//! an observer–target pair satisfies a set of [`AccessConstraint`]s.
//!
//! Algorithm (matches STK JulianDateFunctionExplorer + Orekit EventState):
//! 1. Sample both providers at regular intervals within a time span.
//! 2. At each sample, evaluate all constraints to produce a composite `g` value
//!    (AND semantics: `g = max(g_i)`).
//! 3. Detect sign changes in `g` (falling = access start, rising = access end).
//! 4. Refine each crossing with Brent's method.
//! 5. Probe positive local minima of the sampled `g` for windows narrower
//!    than the sample step (dips that open and close between two samples).
//! 6. Characterize each pass (TCA via golden section, range at TCA).

use super::provider::{
    AlignedStateProvider, require_finite_provider_state, validate_provider_time_span,
};
use crate::{
    analysis::{
        access::{
            AccessCharacterization, AccessConstraint, AccessPass, ConstraintWork, StateProvider,
            constraint::{FramedEndpointStates, checked_constraint_value_in_frame},
            switching::find_switching_windows,
        },
        budget::{AnalysisBudget, SampleGrid},
        interval::EphemerisInterval,
    },
    math::numerics::{
        math::{norm3, sub3},
        rootfinding,
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
    },
};

// ---------------------------------------------------------------------------
// AccessConfig
// ---------------------------------------------------------------------------

/// Algorithm tuning parameters for access-pass detection.
#[derive(Debug, Clone, PartialEq)]
pub struct AccessConfig {
    /// Brent root-finder tolerance for access boundary epochs (seconds).
    pub brent_tol_s: f64,
    /// Maximum Brent iterations for boundary refinement.
    pub brent_max_iter: usize,
    /// Golden section tolerance for TCA search (seconds).
    pub tca_tol_s: f64,
    /// Maximum golden section iterations for TCA search.
    pub tca_max_iter: usize,
}

impl Default for AccessConfig {
    fn default() -> Self {
        Self {
            brent_tol_s: 1e-3,
            brent_max_iter: 50,
            tca_tol_s: 1.0,
            tca_max_iter: 50,
        }
    }
}

impl AccessConfig {
    /// Validate solver controls against the default analysis budget.
    pub fn validate(&self) -> LeibnizResult<ValidatedAccessConfig> {
        self.validate_with_budget(AnalysisBudget::default())
    }

    pub fn validate_with_budget(
        &self,
        budget: AnalysisBudget,
    ) -> LeibnizResult<ValidatedAccessConfig> {
        for (label, value) in [
            ("brent_tol_s", self.brent_tol_s),
            ("tca_tol_s", self.tca_tol_s),
        ] {
            if !value.is_finite() || value <= 0.0 {
                return Err(LeibnizError::validation(format!(
                    "{label} must be finite and greater than zero"
                )));
            }
        }
        budget.validate_refinement_iterations("brent_max_iter", self.brent_max_iter)?;
        budget.validate_refinement_iterations("tca_max_iter", self.tca_max_iter)?;
        Ok(ValidatedAccessConfig {
            inner: self.clone(),
        })
    }
}

/// Access solver controls that passed finite, positive, and bounded checks.
#[derive(Debug, Clone, PartialEq)]
pub struct ValidatedAccessConfig {
    inner: AccessConfig,
}

impl ValidatedAccessConfig {
    pub const fn brent_tol_s(&self) -> f64 {
        self.inner.brent_tol_s
    }

    pub const fn brent_max_iter(&self) -> usize {
        self.inner.brent_max_iter
    }

    pub const fn tca_tol_s(&self) -> f64 {
        self.inner.tca_tol_s
    }

    pub const fn tca_max_iter(&self) -> usize {
        self.inner.tca_max_iter
    }

    pub const fn as_config(&self) -> &AccessConfig {
        &self.inner
    }
}

impl std::ops::Deref for ValidatedAccessConfig {
    type Target = AccessConfig;

    fn deref(&self) -> &Self::Target {
        self.as_config()
    }
}

// ---------------------------------------------------------------------------
// compute_access
// ---------------------------------------------------------------------------

/// Compute access passes between an observer and target.
///
/// Algorithm (matches STK JulianDateFunctionExplorer + Orekit EventState):
/// 1. Sample both providers at regular intervals within `time_span`.
/// 2. At each sample, evaluate all constraints to produce a composite `g` value
///    (AND semantics: `g = max(g_i)`).
/// 3. Detect sign changes in `g` (falling = access start, rising = access end).
/// 4. Refine each crossing with Brent's method (via [`rootfinding::brent`]).
/// 5. Probe positive local minima of the sampled `g` for windows narrower
///    than the sample step (dips that open and close between two samples,
///    which leave no sign change on the grid).
/// 6. Characterize each pass (TCA via golden section, range at TCA).
///
/// Completeness caveat: the sub-step probe fires where the sampled `g` shows
/// a local minimum, so `sample_step_s` must still resolve the *variation* of
/// `g` around a pass — a dip buried inside a stretch whose samples are
/// strictly monotone remains invisible. Choose `sample_step_s` below the
/// timescale on which the constraint geometry changes.
///
/// # Arguments
///
/// * `observer` — Position provider for the observer.
/// * `target` — Position provider for the target.
/// * `constraints` — Access constraints to evaluate (combined with AND semantics).
/// * `time_span` — `(start_et, end_et)` bounding the search interval.
/// * `sample_step_s` — Sample interval in seconds for the coarse pass.
/// * `config` — Algorithm tuning parameters.
///
/// # Errors
///
/// Returns [`LeibnizError::validation`] when:
/// - `time_span` or `sample_step_s` cannot form a bounded [`SampleGrid`],
/// - `constraints` is empty (at least one constraint is required), or
/// - solver controls or checked total work exceed the [`AnalysisBudget`],
/// - either provider does not cover the complete requested interval, or
/// - an endpoint cannot be transformed into the observer provider's exact
///   coordinate system without guessing frame authority.
pub fn compute_access(
    observer: &dyn StateProvider,
    target: &dyn StateProvider,
    constraints: &[&dyn AccessConstraint],
    time_span: (f64, f64),
    sample_step_s: f64,
    config: &AccessConfig,
    ctx: &Context<'_>,
) -> LeibnizResult<Vec<AccessPass>> {
    compute_access_with_budget(
        observer,
        target,
        constraints,
        time_span,
        sample_step_s,
        config,
        AnalysisBudget::default(),
        ctx,
    )
}

/// Compute access passes under an explicit checked resource budget.
///
/// This is the configurable counterpart to [`compute_access`]. The default
/// entry point delegates here with [`AnalysisBudget::default`] so existing
/// callers retain identical source and behavior contracts.
#[expect(
    clippy::too_many_arguments,
    reason = "The explicit budget is part of the public request contract; grouping the domain inputs would obscure their meaning."
)]
pub fn compute_access_with_budget(
    observer: &dyn StateProvider,
    target: &dyn StateProvider,
    constraints: &[&dyn AccessConstraint],
    time_span: (f64, f64),
    sample_step_s: f64,
    config: &AccessConfig,
    budget: AnalysisBudget,
    ctx: &Context<'_>,
) -> LeibnizResult<Vec<AccessPass>> {
    if constraints.is_empty() {
        return Err(LeibnizError::validation(
            "at least one constraint is required",
        ));
    }

    let sample_grid = SampleGrid::with_budget(time_span, sample_step_s, budget)?;
    let constraint_work = ConstraintWork::sum(constraints.iter().copied())?;
    budget.checked_total_work(&[
        ("samples", sample_grid.sample_count()),
        (
            "constraint leaf evaluations",
            constraint_work.leaf_evaluations(),
        ),
    ])?;
    let config = config.validate_with_budget(budget)?;
    validate_provider_time_span("observer", observer, time_span)?;
    validate_provider_time_span("target", target, time_span)?;

    // The observer's declared coordinate system is the canonical pairwise
    // access frame. Both providers pass through the same adapter so origin and
    // axes semantics cannot diverge between coarse sampling and refinement.
    let access_frame = observer.frame();
    let observer = AlignedStateProvider::new("observer", observer, access_frame.clone())?;
    let target = AlignedStateProvider::new("target", target, access_frame.clone())?;
    find_switching_windows(
        sample_grid,
        &config,
        |point| {
            evaluate_access_g(
                point.epoch_et(),
                &observer,
                &target,
                constraints,
                &access_frame,
                ctx,
            )
        },
        |interval| characterize_window(interval, &observer, &target, &config, ctx),
    )
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

fn evaluate_access_g(
    epoch_et: f64,
    observer: &dyn StateProvider,
    target: &dyn StateProvider,
    constraints: &[&dyn AccessConstraint],
    access_frame: &crate::environment::frames::Frame,
    ctx: &Context<'_>,
) -> LeibnizResult<f64> {
    let observer_state = observer.state_at(epoch_et, ctx).map_err(|error| {
        LeibnizError::runtime(format!(
            "access observer state provider failed at epoch {epoch_et}: {error}"
        ))
    })?;
    let target_state = target.state_at(epoch_et, ctx).map_err(|error| {
        LeibnizError::runtime(format!(
            "access target state provider failed at epoch {epoch_et}: {error}"
        ))
    })?;
    require_finite_provider_state("observer", epoch_et, &observer_state)?;
    require_finite_provider_state("target", epoch_et, &target_state)?;
    constraints
        .iter()
        .enumerate()
        .try_fold(-f64::MAX, |g, (index, constraint)| {
            checked_constraint_value_in_frame(
                *constraint,
                index,
                "access constraint",
                epoch_et,
                FramedEndpointStates::new(&observer_state, &target_state, access_frame),
                ctx,
            )
            .map(|constraint_g| g.max(constraint_g))
        })
}

/// Characterize an access pass: find TCA and range at TCA.
fn characterize_window(
    interval: EphemerisInterval,
    observer: &dyn StateProvider,
    target: &dyn StateProvider,
    config: &ValidatedAccessConfig,
    ctx: &Context<'_>,
) -> LeibnizResult<AccessPass> {
    let mut negative_range =
        |epoch_et| range_at(epoch_et, observer, target, ctx).map(|range| -range);
    let t_tca = rootfinding::golden_section_max_checked(
        &mut negative_range,
        interval.start_epoch_et(),
        interval.end_epoch_et(),
        config.tca_tol_s(),
        config.tca_max_iter(),
    )?
    .ok_or_else(|| {
        LeibnizError::runtime(format!(
            "access TCA search failed to converge inside [{}, {}]",
            interval.start_epoch_et(),
            interval.end_epoch_et()
        ))
    })?;
    let tca_range = range_at(t_tca, observer, target, ctx)?;

    AccessPass::new(
        interval,
        Some(AccessCharacterization::new(t_tca, tca_range, None)?),
    )
}

fn range_at(
    epoch_et: f64,
    observer: &dyn StateProvider,
    target: &dyn StateProvider,
    ctx: &Context<'_>,
) -> LeibnizResult<f64> {
    let observer_state = observer.state_at(epoch_et, ctx).map_err(|error| {
        LeibnizError::runtime(format!(
            "access TCA observer state provider failed at epoch {epoch_et}: {error}"
        ))
    })?;
    let target_state = target.state_at(epoch_et, ctx).map_err(|error| {
        LeibnizError::runtime(format!(
            "access TCA target state provider failed at epoch {epoch_et}: {error}"
        ))
    })?;
    let relative = sub3(
        [target_state[0], target_state[1], target_state[2]],
        [observer_state[0], observer_state[1], observer_state[2]],
    );
    let range = norm3(relative);
    if !range.is_finite() {
        return Err(LeibnizError::runtime(format!(
            "access TCA range is non-finite at epoch {epoch_et}"
        )));
    }
    Ok(range)
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use std::{
        f64::consts::PI,
        sync::atomic::{AtomicUsize, Ordering},
    };

    use super::*;
    use crate::{
        analysis::{
            access::constraint::{
                AngularSeparationConstraint, CompositeConstraint, IlluminationConstraint,
                RangeConstraint,
            },
            budget::MAX_ANALYSIS_SAMPLES,
            coverage::sensor::IlluminationRequirement,
        },
        environment::{
            bodies::BodyRegistry,
            frames::{Frame, FrameAxes, FrameOrigin, InertialAxes},
            spice::SpiceBackend,
        },
        runtime::context::Context,
    };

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

    fn test_ctx() -> (NullSpice, BodyRegistry) {
        (NullSpice, BodyRegistry::new())
    }

    // -----------------------------------------------------------------------
    // Mock providers
    // -----------------------------------------------------------------------

    /// A provider that moves linearly from a starting position.
    struct LinearProvider {
        pos_start: [f64; 3],
        vel: [f64; 3],
    }

    impl StateProvider for LinearProvider {
        fn state_at(&self, epoch_et: f64, _ctx: &Context<'_>) -> LeibnizResult<[f64; 6]> {
            Ok([
                self.pos_start[0] + self.vel[0] * epoch_et,
                self.pos_start[1] + self.vel[1] * epoch_et,
                self.pos_start[2] + self.vel[2] * epoch_et,
                self.vel[0],
                self.vel[1],
                self.vel[2],
            ])
        }

        fn frame(&self) -> Frame {
            Frame::body_j2000("earth")
        }

        fn time_bounds(&self) -> (f64, f64) {
            (f64::NEG_INFINITY, f64::INFINITY)
        }
    }

    /// A provider that oscillates sinusoidally along the X axis.
    struct OscillatingProvider {
        center: [f64; 3],
        amplitude: f64,
        period: f64,
    }

    impl StateProvider for OscillatingProvider {
        fn state_at(&self, epoch_et: f64, _ctx: &Context<'_>) -> LeibnizResult<[f64; 6]> {
            let phase = 2.0 * PI * epoch_et / self.period;
            Ok([
                self.center[0] + self.amplitude * phase.cos(),
                self.center[1],
                self.center[2],
                -self.amplitude * (2.0 * PI / self.period) * phase.sin(),
                0.0,
                0.0,
            ])
        }

        fn frame(&self) -> Frame {
            Frame::body_j2000("earth")
        }

        fn time_bounds(&self) -> (f64, f64) {
            (f64::NEG_INFINITY, f64::INFINITY)
        }
    }

    /// A provider at a fixed position (never moves).
    struct FixedProvider {
        state: [f64; 6],
    }

    impl StateProvider for FixedProvider {
        fn state_at(&self, _epoch_et: f64, _ctx: &Context<'_>) -> LeibnizResult<[f64; 6]> {
            Ok(self.state)
        }

        fn frame(&self) -> Frame {
            Frame::body_j2000("earth")
        }

        fn time_bounds(&self) -> (f64, f64) {
            (f64::NEG_INFINITY, f64::INFINITY)
        }
    }

    /// Succeeds only at the coarse endpoints so the switching scan can form a
    /// window, then fails when characterization evaluates its interior.
    struct InteriorFailProvider;

    impl StateProvider for InteriorFailProvider {
        fn state_at(&self, epoch_et: f64, _ctx: &Context<'_>) -> LeibnizResult<[f64; 6]> {
            if epoch_et == 0.0 || epoch_et == 100.0 {
                Ok([100.0, 0.0, 0.0, 0.0, 0.0, 0.0])
            } else {
                Err(LeibnizError::runtime("interior state unavailable"))
            }
        }

        fn frame(&self) -> Frame {
            Frame::body_j2000("earth")
        }

        fn time_bounds(&self) -> (f64, f64) {
            (0.0, 100.0)
        }
    }

    struct FramedFixedProvider {
        state: [f64; 6],
        frame: Frame,
    }

    impl StateProvider for FramedFixedProvider {
        fn state_at(&self, _epoch_et: f64, _ctx: &Context<'_>) -> LeibnizResult<[f64; 6]> {
            Ok(self.state)
        }

        fn frame(&self) -> Frame {
            self.frame.clone()
        }

        fn time_bounds(&self) -> (f64, f64) {
            (f64::NEG_INFINITY, f64::INFINITY)
        }
    }

    struct BoundedCountingProvider<'a> {
        calls: &'a AtomicUsize,
        bounds: (f64, f64),
    }

    impl StateProvider for BoundedCountingProvider<'_> {
        fn state_at(&self, _epoch_et: f64, _ctx: &Context<'_>) -> LeibnizResult<[f64; 6]> {
            self.calls.fetch_add(1, Ordering::SeqCst);
            Ok([0.0; 6])
        }

        fn frame(&self) -> Frame {
            Frame::body_j2000("earth")
        }

        fn time_bounds(&self) -> (f64, f64) {
            self.bounds
        }
    }

    struct TranslationSpice;

    impl SpiceBackend for TranslationSpice {
        fn capabilities(&self) -> crate::environment::spice::SpiceCapabilities {
            crate::environment::spice::SpiceCapabilities::only(
                crate::environment::spice::SpiceCapability::EphemerisStates,
            )
            .with(crate::environment::spice::SpiceCapability::FrameTransforms)
        }

        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }

        fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
            Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
        }

        fn pxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }

        fn sxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
            let mut transform = [[0.0; 6]; 6];
            for (index, row) in transform.iter_mut().enumerate() {
                row[index] = 1.0;
            }
            Ok(transform)
        }

        fn spkezr(
            &self,
            target: &str,
            _et: f64,
            _frame: &str,
            _abcorr: &str,
            _observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            match target {
                "EARTH" => Ok([0.0; 6]),
                "MARS" => Ok([1_000.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
                _ => Err(LeibnizError::runtime(format!(
                    "unexpected ephemeris target {target}"
                ))),
            }
        }
    }

    struct QuarterTurnAxesSpice;

    impl SpiceBackend for QuarterTurnAxesSpice {
        fn capabilities(&self) -> crate::environment::spice::SpiceCapabilities {
            crate::environment::spice::SpiceCapabilities::only(
                crate::environment::spice::SpiceCapability::FrameTransforms,
            )
        }

        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }

        fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
            Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
        }

        fn pxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }

        fn sxform(&self, from: &str, to: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
            if (from, to) != ("ECLIPJ2000", "J2000") {
                return Err(LeibnizError::runtime(format!(
                    "unexpected frame transform {from} -> {to}"
                )));
            }
            Ok([
                [0.0, -1.0, 0.0, 0.0, 0.0, 0.0],
                [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, -1.0, 0.0],
                [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            ])
        }

        fn spkezr(
            &self,
            _target: &str,
            _et: f64,
            _frame: &str,
            _abcorr: &str,
            _observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            Err(LeibnizError::runtime("unexpected ephemeris query"))
        }
    }

    struct FixedSwitchingConstraint {
        value: f64,
        label: &'static str,
    }

    impl AccessConstraint for FixedSwitchingConstraint {
        fn g(
            &self,
            _epoch_et: f64,
            _observer: &[f64; 6],
            _target: &[f64; 6],
            _ctx: &Context<'_>,
        ) -> LeibnizResult<f64> {
            Ok(self.value)
        }

        fn name(&self) -> &str {
            self.label
        }
    }

    // -----------------------------------------------------------------------
    // 1. Single pass
    // -----------------------------------------------------------------------

    #[test]
    fn single_pass_linear_approach_and_recede() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        // Observer at origin, target moves along X.
        // Target starts far away, approaches, then recedes.
        let observer = FixedProvider {
            state: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        };
        // Target at x=1000 at t=0, moving at vx=-10 km/s.
        // Distance = |1000 - 10*t|
        // Within 500 km when |1000 - 10*t| < 500 => 50 < t < 150
        let target = LinearProvider {
            pos_start: [1000.0, 0.0, 0.0],
            vel: [-10.0, 0.0, 0.0],
        };

        let range = RangeConstraint::new(500.0).unwrap();
        let constraints: Vec<&dyn AccessConstraint> = vec![&range];
        let config = AccessConfig::default();

        let windows = compute_access(
            &observer,
            &target,
            &constraints,
            (0.0, 200.0),
            1.0,
            &config,
            &ctx,
        )
        .unwrap();

        assert_eq!(windows.len(), 1, "expected exactly one access window");

        let w = &windows[0];
        assert!(
            (w.start_epoch_et() - 50.0).abs() < 0.5,
            "start should be near t=50"
        );
        assert!(
            (w.end_epoch_et() - 150.0).abs() < 0.5,
            "end should be near t=150"
        );
        assert!(
            (w.duration_s() - 100.0).abs() < 1.0,
            "duration should be about 100s"
        );
        // TCA at t=100 when target crosses origin
        assert!(
            (w.tca_epoch_et()
                .expect("computed access pass must be characterized")
                - 100.0)
                .abs()
                < 2.0,
            "TCA should be near t=100"
        );
        // Golden section with tca_tol_s=1.0 on a 100s window can leave
        // up to ~10 km residual (target moves at 10 km/s).
        assert!(
            w.tca_range_km()
                .expect("computed access pass must be characterized")
                < 15.0,
            "TCA range should be small, got {}",
            w.tca_range_km()
                .expect("computed access pass must be characterized")
        );
        assert!(w.max_elevation_rad().is_none());
    }

    // -----------------------------------------------------------------------
    // 2. No access
    // -----------------------------------------------------------------------

    #[test]
    fn no_access_always_too_far() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let observer = FixedProvider {
            state: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        };
        // Target at 10000 km, never within 500 km
        let target = FixedProvider {
            state: [10000.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        };

        let range = RangeConstraint::new(500.0).unwrap();
        let constraints: Vec<&dyn AccessConstraint> = vec![&range];
        let config = AccessConfig::default();

        let windows = compute_access(
            &observer,
            &target,
            &constraints,
            (0.0, 1000.0),
            10.0,
            &config,
            &ctx,
        )
        .unwrap();

        assert!(windows.is_empty(), "expected no access windows");
    }

    // -----------------------------------------------------------------------
    // 3. Always in access
    // -----------------------------------------------------------------------

    #[test]
    fn always_in_access() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let observer = FixedProvider {
            state: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        };
        // Target at 100 km, always within 500 km
        let target = FixedProvider {
            state: [100.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        };

        let range = RangeConstraint::new(500.0).unwrap();
        let constraints: Vec<&dyn AccessConstraint> = vec![&range];
        let config = AccessConfig::default();

        let windows = compute_access(
            &observer,
            &target,
            &constraints,
            (0.0, 1000.0),
            10.0,
            &config,
            &ctx,
        )
        .unwrap();

        assert_eq!(windows.len(), 1, "expected one spanning window");
        let w = &windows[0];
        assert!(
            (w.start_epoch_et() - 0.0).abs() < 1e-6,
            "start should be at span start"
        );
        assert!(
            (w.end_epoch_et() - 1000.0).abs() < 1e-6,
            "end should be at span end"
        );
        assert!(
            (w.duration_s() - 1000.0).abs() < 1e-6,
            "duration should equal span"
        );
    }

    // -----------------------------------------------------------------------
    // 4. Multiple passes
    // -----------------------------------------------------------------------

    #[test]
    fn multiple_passes_oscillating() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        // Observer at origin, target oscillates along X with amplitude 600 km
        // and center at 0 km. Range constraint at 500 km.
        // Distance = |600 * cos(2*pi*t/period)|
        // In access when |600*cos(...)| < 500, i.e. |cos(...)| < 5/6
        let observer = FixedProvider {
            state: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        };
        let target = OscillatingProvider {
            center: [0.0, 0.0, 0.0],
            amplitude: 600.0,
            period: 100.0,
        };

        let range = RangeConstraint::new(500.0).unwrap();
        let constraints: Vec<&dyn AccessConstraint> = vec![&range];
        let config = AccessConfig::default();

        // Over 200s (2 full periods), expect multiple access windows.
        let windows = compute_access(
            &observer,
            &target,
            &constraints,
            (0.0, 200.0),
            0.5,
            &config,
            &ctx,
        )
        .unwrap();

        // With 2 periods and the constraint, we get multiple windows.
        // Each period has 2 in-access arcs (when cos approaches zero from
        // either side). Over 2 periods that's at least 4 windows.
        assert!(
            windows.len() >= 4,
            "expected at least 4 windows over 2 periods, got {}",
            windows.len()
        );

        // Verify all windows have positive duration
        for w in &windows {
            assert!(w.duration_s() > 0.0, "window duration must be positive");
            assert!(
                w.tca_range_km()
                    .expect("computed access pass must be characterized")
                    < 500.0,
                "TCA range must be within constraint"
            );
        }
    }

    // -----------------------------------------------------------------------
    // 5. Starts in access
    // -----------------------------------------------------------------------

    #[test]
    fn starts_in_access() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        // Observer at origin, target starts at 100 km and moves away.
        // Within 500 km until t = (500 - 100) / 5 = 80s.
        let observer = FixedProvider {
            state: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        };
        let target = LinearProvider {
            pos_start: [100.0, 0.0, 0.0],
            vel: [5.0, 0.0, 0.0],
        };

        let range = RangeConstraint::new(500.0).unwrap();
        let constraints: Vec<&dyn AccessConstraint> = vec![&range];
        let config = AccessConfig::default();

        let windows = compute_access(
            &observer,
            &target,
            &constraints,
            (0.0, 200.0),
            1.0,
            &config,
            &ctx,
        )
        .unwrap();

        assert_eq!(windows.len(), 1, "expected one window");
        let w = &windows[0];
        assert!(
            (w.start_epoch_et() - 0.0).abs() < 1e-6,
            "window should start at span start"
        );
        assert!(
            (w.end_epoch_et() - 80.0).abs() < 0.5,
            "window should end near t=80"
        );
    }

    // -----------------------------------------------------------------------
    // 6. Ends in access
    // -----------------------------------------------------------------------

    #[test]
    fn ends_in_access() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        // Observer at origin, target starts far away and approaches.
        // At t=0: distance = 1000 km, vx = -5 km/s.
        // distance(t) = 1000 - 5*t
        // Within 500 km when 1000 - 5*t < 500 => t > 100
        let observer = FixedProvider {
            state: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        };
        let target = LinearProvider {
            pos_start: [1000.0, 0.0, 0.0],
            vel: [-5.0, 0.0, 0.0],
        };

        let range = RangeConstraint::new(500.0).unwrap();
        let constraints: Vec<&dyn AccessConstraint> = vec![&range];
        let config = AccessConfig::default();

        let windows = compute_access(
            &observer,
            &target,
            &constraints,
            (0.0, 150.0),
            1.0,
            &config,
            &ctx,
        )
        .unwrap();

        assert_eq!(windows.len(), 1, "expected one window");
        let w = &windows[0];
        assert!(
            (w.start_epoch_et() - 100.0).abs() < 0.5,
            "window should start near t=100"
        );
        assert!(
            (w.end_epoch_et() - 150.0).abs() < 1e-6,
            "window should end at span end"
        );
    }

    // -----------------------------------------------------------------------
    // 7. Multiple constraints (AND semantics)
    // -----------------------------------------------------------------------

    #[test]
    fn multiple_constraints_and_semantics() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        // Observer at origin, target moves along X from 1000 to -1000.
        // RangeConstraint: max 500 km => in access when |1000 - 10*t| < 500 => 50 < t < 150
        //
        // Also add a second RangeConstraint at 300 km => |1000 - 10*t| < 300 => 70 < t < 130
        // AND of both: intersection => 70 < t < 130
        let observer = FixedProvider {
            state: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        };
        let target = LinearProvider {
            pos_start: [1000.0, 0.0, 0.0],
            vel: [-10.0, 0.0, 0.0],
        };

        let range_wide = RangeConstraint::new(500.0).unwrap();
        let range_narrow = RangeConstraint::new(300.0).unwrap();
        let constraints: Vec<&dyn AccessConstraint> = vec![&range_wide, &range_narrow];
        let config = AccessConfig::default();

        let windows = compute_access(
            &observer,
            &target,
            &constraints,
            (0.0, 200.0),
            1.0,
            &config,
            &ctx,
        )
        .unwrap();

        assert_eq!(
            windows.len(),
            1,
            "expected one window from AND intersection"
        );
        let w = &windows[0];
        // The narrow constraint dominates: 70 < t < 130
        assert!(
            (w.start_epoch_et() - 70.0).abs() < 0.5,
            "AND start should be near t=70, got {}",
            w.start_epoch_et()
        );
        assert!(
            (w.end_epoch_et() - 130.0).abs() < 0.5,
            "AND end should be near t=130, got {}",
            w.end_epoch_et()
        );
    }

    // -----------------------------------------------------------------------
    // 8. Windows narrower than the sample step
    // -----------------------------------------------------------------------

    #[test]
    fn detects_window_narrower_than_sample_step() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        // Target crosses the 50 km range sphere between t=95 and t=105 — a
        // 10 s window sampled at 40 s steps (samples at 80 and 120 are both
        // out of access), so sign-change detection alone drops it.
        let observer = FixedProvider {
            state: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        };
        let target = LinearProvider {
            pos_start: [1000.0, 0.0, 0.0],
            vel: [-10.0, 0.0, 0.0],
        };

        let range = RangeConstraint::new(50.0).unwrap();
        let constraints: Vec<&dyn AccessConstraint> = vec![&range];
        let config = AccessConfig::default();

        let windows = compute_access(
            &observer,
            &target,
            &constraints,
            (0.0, 200.0),
            40.0,
            &config,
            &ctx,
        )
        .unwrap();

        assert_eq!(
            windows.len(),
            1,
            "sub-step window must be detected, got {}",
            windows.len()
        );
        let w = &windows[0];
        assert!(
            (w.start_epoch_et() - 95.0).abs() < 0.5,
            "start should be near t=95, got {}",
            w.start_epoch_et()
        );
        assert!(
            (w.end_epoch_et() - 105.0).abs() < 0.5,
            "end should be near t=105, got {}",
            w.end_epoch_et()
        );
        assert!(
            (w.tca_epoch_et()
                .expect("computed access pass must be characterized")
                - 100.0)
                .abs()
                < 2.0,
            "TCA should be near t=100, got {}",
            w.tca_epoch_et()
                .expect("computed access pass must be characterized")
        );
    }

    #[test]
    fn tca_provider_failure_is_not_replaced_with_a_zero_state() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let observer = FixedProvider {
            state: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        };
        let target = InteriorFailProvider;
        let range = RangeConstraint::new(500.0).unwrap();
        let constraints: Vec<&dyn AccessConstraint> = vec![&range];

        let error = compute_access(
            &observer,
            &target,
            &constraints,
            (0.0, 100.0),
            100.0,
            &AccessConfig::default(),
            &ctx,
        )
        .unwrap_err();

        let message = error.to_string();
        assert!(message.contains("access TCA target state provider failed"));
        assert!(message.contains("interior state unavailable"));
    }

    #[test]
    fn tca_iteration_exhaustion_is_an_error() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let observer = FixedProvider {
            state: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        };
        let target = FixedProvider {
            state: [100.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        };
        let range = RangeConstraint::new(500.0).unwrap();
        let constraints: Vec<&dyn AccessConstraint> = vec![&range];
        let config = AccessConfig {
            tca_tol_s: 1.0e-12,
            tca_max_iter: 1,
            ..AccessConfig::default()
        };

        let error = compute_access(
            &observer,
            &target,
            &constraints,
            (0.0, 100.0),
            100.0,
            &config,
            &ctx,
        )
        .unwrap_err();

        assert!(
            error
                .to_string()
                .contains("access TCA search failed to converge")
        );
    }

    #[test]
    fn compute_access_rejects_nan_provider_state_before_constraint_composition() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let observer = FixedProvider {
            state: [0.0, 0.0, f64::NAN, 0.0, 0.0, 0.0],
        };
        let target = FixedProvider {
            state: [100.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        };
        let range = RangeConstraint::new(500.0).unwrap();
        let constraints: Vec<&dyn AccessConstraint> = vec![&range];

        let error = compute_access(
            &observer,
            &target,
            &constraints,
            (0.0, 10.0),
            10.0,
            &AccessConfig::default(),
            &ctx,
        )
        .unwrap_err();

        assert!(matches!(error, LeibnizError::Runtime(_)));
        let message = error.to_string();
        assert!(message.contains("access observer state provider"));
        assert!(message.contains("component 2 (NaN)"));
        assert!(message.contains("epoch 0"));
    }

    #[test]
    fn compute_access_rejects_nan_constraint_after_valid_sibling() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let observer = FixedProvider { state: [0.0; 6] };
        let target = FixedProvider {
            state: [100.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        };
        let valid = FixedSwitchingConstraint {
            value: -1.0,
            label: "valid",
        };
        let nan = FixedSwitchingConstraint {
            value: f64::NAN,
            label: "nan",
        };
        let constraints: Vec<&dyn AccessConstraint> = vec![&valid, &nan];

        let error = compute_access(
            &observer,
            &target,
            &constraints,
            (0.0, 10.0),
            10.0,
            &AccessConfig::default(),
            &ctx,
        )
        .unwrap_err();

        assert!(matches!(error, LeibnizError::Runtime(_)));
        let message = error.to_string();
        assert!(message.contains("access constraint 1 ('nan')"));
        assert!(message.contains("NaN"));
        assert!(message.contains("epoch 0"));
    }

    #[test]
    fn sub_step_probe_does_not_duplicate_resolved_windows() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        // Same geometry as above but sampled finely enough that the window is
        // caught by the sign-change scan; the probe must not add a duplicate.
        let observer = FixedProvider {
            state: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        };
        let target = LinearProvider {
            pos_start: [1000.0, 0.0, 0.0],
            vel: [-10.0, 0.0, 0.0],
        };

        let range = RangeConstraint::new(50.0).unwrap();
        let constraints: Vec<&dyn AccessConstraint> = vec![&range];
        let config = AccessConfig::default();

        let windows = compute_access(
            &observer,
            &target,
            &constraints,
            (0.0, 200.0),
            1.0,
            &config,
            &ctx,
        )
        .unwrap();

        assert_eq!(windows.len(), 1, "expected exactly one window");
        assert!((windows[0].start_epoch_et() - 95.0).abs() < 0.5);
        assert!((windows[0].end_epoch_et() - 105.0).abs() < 0.5);
    }

    #[test]
    fn detects_repeated_sub_step_windows() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        // Oscillating target dips inside the 40 km range sphere for ~2 s
        // around t = 25, 75, 125, 175; sampled at 10 s every dip falls
        // between samples.
        let observer = FixedProvider {
            state: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        };
        let target = OscillatingProvider {
            center: [0.0, 0.0, 0.0],
            amplitude: 600.0,
            period: 100.0,
        };

        let range = RangeConstraint::new(40.0).unwrap();
        let constraints: Vec<&dyn AccessConstraint> = vec![&range];
        let config = AccessConfig::default();

        let windows = compute_access(
            &observer,
            &target,
            &constraints,
            (0.0, 200.0),
            10.0,
            &config,
            &ctx,
        )
        .unwrap();

        assert_eq!(
            windows.len(),
            4,
            "expected 4 sub-step windows over 2 periods, got {}",
            windows.len()
        );
        for (k, w) in windows.iter().enumerate() {
            let expected_center = 25.0 + 50.0 * k as f64;
            assert!(
                (w.tca_epoch_et()
                    .expect("computed access pass must be characterized")
                    - expected_center)
                    .abs()
                    < 2.0,
                "window {k} TCA should be near t={expected_center}, got {}",
                w.tca_epoch_et()
                    .expect("computed access pass must be characterized")
            );
            assert!(
                w.duration_s() > 1.0 && w.duration_s() < 4.0,
                "window {k} duration should be ~2 s, got {}",
                w.duration_s()
            );
        }
        // Sorted output.
        for pair in windows.windows(2) {
            assert!(pair[0].start_epoch_et() < pair[1].start_epoch_et());
        }
    }

    #[test]
    fn plateau_skip_does_not_drop_adjacent_sub_step_window() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        // Two short access dips separated by a flat out-of-access plateau on
        // the sample grid:
        //   dip A in (5, 9), dip B in (21, 25), samples every 10 s.
        // Sampled g is [+, 3, 3, +] — a plateau local minimum at the first
        // interior sample. Advancing with a hard `i += 2` after recovering
        // dip A would skip the triple that brackets dip B.
        struct TwinDipConstraint;
        impl AccessConstraint for TwinDipConstraint {
            fn g(
                &self,
                epoch_et: f64,
                _observer: &[f64; 6],
                _target: &[f64; 6],
                _ctx: &Context<'_>,
            ) -> LeibnizResult<f64> {
                let in_a = (5.0..9.0).contains(&epoch_et);
                let in_b = (21.0..25.0).contains(&epoch_et);
                Ok(if in_a {
                    (epoch_et - 7.0).powi(2) - 4.0
                } else if in_b {
                    (epoch_et - 23.0).powi(2) - 4.0
                } else if (9.0..=21.0).contains(&epoch_et) {
                    3.0
                } else {
                    5.0 + (epoch_et - 15.0).abs() * 0.1
                })
            }

            fn name(&self) -> &str {
                "twin_dip"
            }
        }

        let observer = FixedProvider {
            state: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        };
        let target = FixedProvider {
            state: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        };
        let dip = TwinDipConstraint;
        let constraints: Vec<&dyn AccessConstraint> = vec![&dip];
        let config = AccessConfig::default();

        let windows = compute_access(
            &observer,
            &target,
            &constraints,
            (0.0, 30.0),
            10.0,
            &config,
            &ctx,
        )
        .unwrap();

        assert_eq!(
            windows.len(),
            2,
            "both plateau-adjacent sub-step windows must be kept, got {}",
            windows.len()
        );
        // Providers are co-located; TCA/range are meaningless here — assert
        // the recovered boundaries of each dip instead.
        assert!(
            (windows[0].start_epoch_et() - 5.0).abs() < 0.5
                && (windows[0].end_epoch_et() - 9.0).abs() < 0.5,
            "first window should cover (5, 9), got [{}, {}]",
            windows[0].start_epoch_et(),
            windows[0].end_epoch_et()
        );
        assert!(
            (windows[1].start_epoch_et() - 21.0).abs() < 0.5
                && (windows[1].end_epoch_et() - 25.0).abs() < 0.5,
            "second window should cover (21, 25), got [{}, {}]",
            windows[1].start_epoch_et(),
            windows[1].end_epoch_et()
        );
    }

    // -----------------------------------------------------------------------
    // Input validation
    // -----------------------------------------------------------------------

    #[test]
    fn mixed_origins_are_transformed_into_the_observer_frame() {
        let spice = TranslationSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let observer = FramedFixedProvider {
            state: [0.0; 6],
            frame: Frame::body_j2000("earth"),
        };
        let target = FramedFixedProvider {
            state: [0.0; 6],
            frame: Frame::body_j2000("mars"),
        };
        let range = RangeConstraint::new(500.0).unwrap();
        let constraints: [&dyn AccessConstraint; 1] = [&range];

        let windows = compute_access(
            &observer,
            &target,
            &constraints,
            (0.0, 10.0),
            1.0,
            &AccessConfig::default(),
            &ctx,
        )
        .expect("explicit body frames should transform through the frame service");

        assert!(
            windows.is_empty(),
            "the Mars-centered target is 1000 km from the Earth-centered observer and must fail a 500 km range gate"
        );
    }

    #[test]
    fn angular_separation_provider_is_aligned_to_the_access_frame() {
        let spice = QuarterTurnAxesSpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let ecliptic = Frame::new(
            FrameOrigin::CentralBody("earth".into()),
            FrameAxes::Inertial(InertialAxes::EclipJ2000),
        );
        let observer = FramedFixedProvider {
            state: [0.0; 6],
            frame: ecliptic.clone(),
        };
        let target = FramedFixedProvider {
            state: [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            frame: ecliptic,
        };
        let exclusion_body = FramedFixedProvider {
            state: [10.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            frame: Frame::body_j2000("earth"),
        };
        let separation =
            AngularSeparationConstraint::new(Box::new(exclusion_body), 30.0_f64.to_radians())
                .unwrap();
        let constraints: [&dyn AccessConstraint; 1] = [&separation];

        let windows = compute_access(
            &observer,
            &target,
            &constraints,
            (0.0, 10.0),
            1.0,
            &AccessConfig::default(),
            &ctx,
        )
        .unwrap();

        assert_eq!(windows.len(), 1);
    }

    #[test]
    fn illumination_provider_is_aligned_to_the_access_frame() {
        let spice = QuarterTurnAxesSpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let ecliptic = Frame::new(
            FrameOrigin::CentralBody("earth".into()),
            FrameAxes::Inertial(InertialAxes::EclipJ2000),
        );
        let observer = FramedFixedProvider {
            state: [0.0; 6],
            frame: ecliptic.clone(),
        };
        let target = FramedFixedProvider {
            state: [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            frame: ecliptic,
        };
        let sun = FramedFixedProvider {
            state: [0.0, 10.0, 0.0, 0.0, 0.0, 0.0],
            frame: Frame::body_j2000("earth"),
        };
        let illumination =
            IlluminationConstraint::new(IlluminationRequirement::Sunlit, Box::new(sun));
        let composite = CompositeConstraint::and(vec![
            Box::new(illumination),
            Box::new(RangeConstraint::new(2.0).unwrap()),
        ])
        .unwrap();
        let constraints: [&dyn AccessConstraint; 1] = [&composite];

        let windows = compute_access(
            &observer,
            &target,
            &constraints,
            (0.0, 10.0),
            1.0,
            &AccessConfig::default(),
            &ctx,
        )
        .unwrap();

        assert_eq!(windows.len(), 1);
    }

    #[test]
    fn incompatible_opaque_origin_is_rejected_before_state_evaluation() {
        let calls = AtomicUsize::new(0);
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let observer = BoundedCountingProvider {
            calls: &calls,
            bounds: (f64::NEG_INFINITY, f64::INFINITY),
        };
        let target = FramedFixedProvider {
            state: [0.0; 6],
            frame: Frame::new(
                FrameOrigin::Opaque("unresolved_target_origin".to_string()),
                FrameAxes::Inertial(InertialAxes::J2000),
            ),
        };
        let range = RangeConstraint::new(500.0).unwrap();
        let constraints: [&dyn AccessConstraint; 1] = [&range];

        let error = compute_access(
            &observer,
            &target,
            &constraints,
            (0.0, 10.0),
            1.0,
            &AccessConfig::default(),
            &ctx,
        )
        .expect_err("opaque cross-origin access must not fall back to the SSB");

        assert!(error.to_string().contains("opaque origin"), "{error}");
        assert_eq!(calls.load(Ordering::SeqCst), 0);
    }

    #[test]
    fn target_validity_is_enforced_before_either_provider_is_evaluated() {
        let calls = AtomicUsize::new(0);
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let observer = BoundedCountingProvider {
            calls: &calls,
            bounds: (f64::NEG_INFINITY, f64::INFINITY),
        };
        let target = BoundedCountingProvider {
            calls: &calls,
            bounds: (0.0, 10.0),
        };
        let range = RangeConstraint::new(500.0).unwrap();
        let constraints: [&dyn AccessConstraint; 1] = [&range];

        let error = compute_access(
            &observer,
            &target,
            &constraints,
            (-1.0, 5.0),
            1.0,
            &AccessConfig::default(),
            &ctx,
        )
        .expect_err("the target does not cover the complete requested interval");

        assert!(
            error.to_string().contains("target provider bounds"),
            "{error}"
        );
        assert_eq!(calls.load(Ordering::SeqCst), 0);
    }

    #[test]
    fn recursive_constraint_leaf_count_is_rejected_before_provider_evaluation() {
        let calls = AtomicUsize::new(0);
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let observer = BoundedCountingProvider {
            calls: &calls,
            bounds: (f64::NEG_INFINITY, f64::INFINITY),
        };
        let target = BoundedCountingProvider {
            calls: &calls,
            bounds: (f64::NEG_INFINITY, f64::INFINITY),
        };
        let children: Vec<Box<dyn AccessConstraint>> = (0..4_001)
            .map(|_| {
                Box::new(RangeConstraint::new(1.0).expect("range must be valid"))
                    as Box<dyn AccessConstraint>
            })
            .collect();
        let composite = CompositeConstraint::and(children).expect("flat composite must be valid");
        let constraints: [&dyn AccessConstraint; 1] = [&composite];

        let error = compute_access(
            &observer,
            &target,
            &constraints,
            (0.0, (MAX_ANALYSIS_SAMPLES - 1) as f64),
            1.0,
            &AccessConfig::default(),
            &ctx,
        )
        .expect_err("recursive leaf count must exceed the request-shape cap");

        assert!(
            error.to_string().contains("constraint leaf count"),
            "{error}"
        );
        assert_eq!(calls.load(Ordering::SeqCst), 0);
    }

    #[test]
    fn rejects_zero_time_span() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let obs = FixedProvider { state: [0.0; 6] };
        let tgt = FixedProvider {
            state: [100.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        };
        let range = RangeConstraint::new(500.0).unwrap();
        let constraints: Vec<&dyn AccessConstraint> = vec![&range];
        let result = compute_access(
            &obs,
            &tgt,
            &constraints,
            (100.0, 100.0),
            1.0,
            &AccessConfig::default(),
            &ctx,
        );
        assert!(result.is_err());
    }

    #[test]
    fn rejects_negative_time_span() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let obs = FixedProvider { state: [0.0; 6] };
        let tgt = FixedProvider {
            state: [100.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        };
        let range = RangeConstraint::new(500.0).unwrap();
        let constraints: Vec<&dyn AccessConstraint> = vec![&range];
        let result = compute_access(
            &obs,
            &tgt,
            &constraints,
            (200.0, 100.0),
            1.0,
            &AccessConfig::default(),
            &ctx,
        );
        assert!(result.is_err());
    }

    #[test]
    fn rejects_zero_sample_step() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let obs = FixedProvider { state: [0.0; 6] };
        let tgt = FixedProvider {
            state: [100.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        };
        let range = RangeConstraint::new(500.0).unwrap();
        let constraints: Vec<&dyn AccessConstraint> = vec![&range];
        let result = compute_access(
            &obs,
            &tgt,
            &constraints,
            (0.0, 100.0),
            0.0,
            &AccessConfig::default(),
            &ctx,
        );
        assert!(result.is_err());
    }

    #[test]
    fn rejects_empty_constraints() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let obs = FixedProvider { state: [0.0; 6] };
        let tgt = FixedProvider {
            state: [100.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        };
        let constraints: Vec<&dyn AccessConstraint> = vec![];
        let result = compute_access(
            &obs,
            &tgt,
            &constraints,
            (0.0, 100.0),
            1.0,
            &AccessConfig::default(),
            &ctx,
        );
        assert!(result.is_err());
    }

    // -----------------------------------------------------------------------
    // AccessConfig defaults
    // -----------------------------------------------------------------------

    #[test]
    fn access_config_default_values() {
        let cfg = AccessConfig::default();
        assert!((cfg.brent_tol_s - 1e-3).abs() < 1e-15);
        assert_eq!(cfg.brent_max_iter, 50);
        assert!((cfg.tca_tol_s - 1.0).abs() < 1e-15);
        assert_eq!(cfg.tca_max_iter, 50);
    }

    // -----------------------------------------------------------------------
    // AccessPass invariants
    // -----------------------------------------------------------------------

    #[test]
    fn access_window_send_sync() {
        fn assert_send_sync<T: Send + Sync>() {}
        assert_send_sync::<AccessPass>();
    }

    #[test]
    fn access_window_clone_eq() {
        let mut w = AccessPass::new(
            EphemerisInterval::new(0.0, 100.0).unwrap(),
            Some(AccessCharacterization::new(50.0, 42.0, Some(0.5)).unwrap()),
        )
        .unwrap();
        w.set_labels(Some("obs".into()), Some("tgt".into()));
        let w2 = w.clone();
        assert_eq!(w, w2);
    }
}
