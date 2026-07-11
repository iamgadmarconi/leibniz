//! Access window detection algorithm.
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

use crate::{
    analysis::access::{AccessConstraint, StateProvider},
    math::numerics::{
        math::{norm3, sub3},
        rootfinding,
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
    },
};

/// Upper bound on the number of coarse samples [`compute_access`] will
/// materialize, to keep caller-controlled `time_span`/`sample_step_s` inputs
/// from triggering an unbounded allocation. Chosen generously (100 million
/// samples ≈ 1.6 GiB of `f64` scratch) so only pathological inputs are rejected.
const MAX_ACCESS_SAMPLES: usize = 100_000_000;

// ---------------------------------------------------------------------------
// AccessConfig
// ---------------------------------------------------------------------------

/// Algorithm tuning parameters for access window detection.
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

// ---------------------------------------------------------------------------
// AccessWindow
// ---------------------------------------------------------------------------

/// A single access window between an observer and target.
///
/// Generalized: not tied to ground stations. The `max_elevation_rad` field
/// is populated only when an `ElevationConstraint` is present.
#[derive(Debug, Clone, PartialEq)]
pub struct AccessWindow {
    /// Start of the access window (ET seconds past J2000).
    pub start_epoch_et: f64,
    /// End of the access window (ET seconds past J2000).
    pub end_epoch_et: f64,
    /// Duration of the access window (seconds).
    pub duration_s: f64,
    /// Time of closest approach within this window (ET seconds past J2000).
    pub tca_epoch_et: f64,
    /// Range at time of closest approach (km).
    pub tca_range_km: f64,
    /// Maximum elevation angle during the window (radians).
    /// Not populated by [`compute_access`]; set by the caller or by
    /// specialized wrapper functions for ground-station scenarios.
    pub max_elevation_rad: Option<f64>,
    /// Observer identifier (optional, for labeling in multi-observer scenarios).
    pub observer_id: Option<String>,
    /// Target identifier (optional, for labeling).
    pub target_id: Option<String>,
}

// ---------------------------------------------------------------------------
// compute_access
// ---------------------------------------------------------------------------

/// Compute access windows between an observer and target.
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
/// - `time_span.1 <= time_span.0` (the end epoch is not after the start),
/// - `sample_step_s` is not positive and finite,
/// - `constraints` is empty (at least one constraint is required), or
/// - the requested `time_span`/`sample_step_s` would require more than
///   [`MAX_ACCESS_SAMPLES`] coarse samples (guards against unbounded allocation).
pub fn compute_access(
    observer: &dyn StateProvider,
    target: &dyn StateProvider,
    constraints: &[&dyn AccessConstraint],
    time_span: (f64, f64),
    sample_step_s: f64,
    config: &AccessConfig,
    ctx: &Context<'_>,
) -> LeibnizResult<Vec<AccessWindow>> {
    // Input validation
    if time_span.1 <= time_span.0 {
        return Err(LeibnizError::validation(
            "time_span end must be after start",
        ));
    }
    if sample_step_s <= 0.0 || !sample_step_s.is_finite() {
        return Err(LeibnizError::validation(
            "sample_step_s must be positive and finite",
        ));
    }
    if constraints.is_empty() {
        return Err(LeibnizError::validation(
            "at least one constraint is required",
        ));
    }

    // Build sample times.
    //
    // `n_samples` is derived from caller-controlled inputs. Guard against an
    // astronomically large sample count (a tiny `sample_step_s` over a huge
    // `time_span`) that would otherwise abort the process via allocation
    // failure while materializing `times`/`g_values`. Return a validation error
    // instead so a library caller cannot trigger an OOM abort.
    let raw_n_samples = ((time_span.1 - time_span.0) / sample_step_s).ceil();
    if !raw_n_samples.is_finite() || raw_n_samples > MAX_ACCESS_SAMPLES as f64 {
        return Err(LeibnizError::validation(format!(
            "access sampling requires too many samples ({raw_n_samples}); \
             reduce time_span or increase sample_step_s (max {MAX_ACCESS_SAMPLES})"
        )));
    }
    let n_samples = raw_n_samples as usize + 1;
    let times: Vec<f64> = (0..n_samples)
        .map(|i| (time_span.0 + i as f64 * sample_step_s).min(time_span.1))
        .collect();

    // Composite g function: AND of all constraints = max(g_i).
    // Returns INFINITY on provider failure (fail-safe: no access).
    let eval_g = |epoch_et: f64| -> f64 {
        let obs = match observer.state_at(epoch_et, ctx) {
            Ok(s) => s,
            Err(_) => return f64::INFINITY,
        };
        let tgt = match target.state_at(epoch_et, ctx) {
            Ok(s) => s,
            Err(_) => return f64::INFINITY,
        };
        constraints
            .iter()
            .map(|c| c.g(epoch_et, &obs, &tgt, ctx))
            .fold(f64::NEG_INFINITY, f64::max)
    };

    // Phase 1: sample g at each time
    let g_values: Vec<f64> = times.iter().map(|&t| eval_g(t)).collect();

    // Phase 2: detect sign changes and refine
    let mut windows = Vec::new();
    let mut access_start: Option<f64> = None;

    // Handle already-in-access at start
    if g_values[0] < 0.0 {
        access_start = Some(times[0]);
    }

    for i in 0..n_samples - 1 {
        let g_curr = g_values[i];
        let g_next = g_values[i + 1];

        if g_curr >= 0.0 && g_next < 0.0 {
            // Falling crossing: access starts — refine with Brent
            let t_start = refine_crossing(&eval_g, times[i], times[i + 1], config);
            access_start = Some(t_start);
        } else if g_curr < 0.0 && g_next >= 0.0 {
            // Rising crossing: access ends
            if let Some(t_start) = access_start.take() {
                let t_end = refine_crossing(&eval_g, times[i], times[i + 1], config);
                let window = characterize_window(t_start, t_end, observer, target, config, ctx);
                windows.push(window);
            }
        }
    }

    // Handle still-in-access at end
    if let Some(t_start) = access_start {
        let t_end = times[n_samples - 1];
        let window = characterize_window(t_start, t_end, observer, target, config, ctx);
        windows.push(window);
    }

    // Phase 3: probe positive local minima for windows narrower than the
    // sample step. A contact that opens and closes entirely between two
    // consecutive samples leaves both endpoints out of access — no sign
    // change, and the scan above drops the window silently. Wherever the
    // sampled g dips to a local minimum while staying non-negative, search
    // the surrounding two-step bracket for an interior minimum below zero
    // and refine both crossings when one exists. The triples probed here are
    // fully out-of-access at the samples, so these windows are disjoint from
    // everything the sign-change scan found.
    let mut i = 1;
    while i + 1 < n_samples {
        let (g_prev, g_curr, g_next) = (g_values[i - 1], g_values[i], g_values[i + 1]);
        if g_curr.is_finite()
            && g_prev >= 0.0
            && g_curr >= 0.0
            && g_next >= 0.0
            && g_curr <= g_prev
            && g_curr <= g_next
            // An exactly-flat triple carries no dip signal; skipping it keeps
            // constant-g spans (fixed geometry, clamped constraints) from
            // paying for a probe at every sample.
            && (g_prev > g_curr || g_curr < g_next)
        {
            let t_min = rootfinding::golden_section_max(
                &mut |t| -eval_g(t),
                times[i - 1],
                times[i + 1],
                config.brent_tol_s,
                config.tca_max_iter,
            );
            if eval_g(t_min) < 0.0 {
                let t_start = refine_crossing(&eval_g, times[i - 1], t_min, config);
                let t_end = refine_crossing(&eval_g, t_min, times[i + 1], config);
                windows.push(characterize_window(
                    t_start, t_end, observer, target, config, ctx,
                ));
                // Advance until the next probe bracket starts at or after
                // this window's end. A flat plateau (g_curr == g_next) would
                // otherwise re-detect the same dip from the neighboring
                // triple, but a hard `i += 2` also skips a later disjoint
                // sub-step window whose samples sit on that plateau.
                while i + 1 < n_samples && times[i - 1] < t_end {
                    i += 1;
                }
                continue;
            }
        }
        i += 1;
    }

    windows.sort_by(|a, b| a.start_epoch_et.total_cmp(&b.start_epoch_et));

    Ok(windows)
}

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

/// Refine a sign-change crossing to sub-second precision via Brent's method.
///
/// Falls back to the bracket midpoint if Brent fails to converge. Shared with
/// the access-grid path in [`super::grid`].
pub(crate) fn refine_crossing(
    eval_g: &impl Fn(f64) -> f64,
    t_lo: f64,
    t_hi: f64,
    config: &AccessConfig,
) -> f64 {
    rootfinding::brent(
        &mut |t| eval_g(t),
        t_lo,
        t_hi,
        config.brent_tol_s,
        config.brent_max_iter,
    )
    .unwrap_or(0.5 * (t_lo + t_hi))
}

/// Characterize an access window: find TCA and range at TCA.
fn characterize_window(
    t_start: f64,
    t_end: f64,
    observer: &dyn StateProvider,
    target: &dyn StateProvider,
    config: &AccessConfig,
    ctx: &Context<'_>,
) -> AccessWindow {
    // Range function: Euclidean distance between observer and target.
    let range_fn = |t: f64| -> f64 {
        let obs = observer.state_at(t, ctx).unwrap_or([0.0; 6]);
        let tgt = target.state_at(t, ctx).unwrap_or([0.0; 6]);
        let rel = sub3([tgt[0], tgt[1], tgt[2]], [obs[0], obs[1], obs[2]]);
        norm3(rel)
    };

    // golden_section_max finds the maximum; we want minimum range,
    // so negate: find max of -range.
    let t_tca = rootfinding::golden_section_max(
        &mut |t| -range_fn(t),
        t_start,
        t_end,
        config.tca_tol_s,
        config.tca_max_iter,
    );

    let tca_range = range_fn(t_tca);

    AccessWindow {
        start_epoch_et: t_start,
        end_epoch_et: t_end,
        duration_s: t_end - t_start,
        tca_epoch_et: t_tca,
        tca_range_km: tca_range,
        max_elevation_rad: None,
        observer_id: None,
        target_id: None,
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use std::f64::consts::PI;

    use super::*;
    use crate::{
        analysis::access::constraint::RangeConstraint,
        environment::{bodies::BodyRegistry, spice::SpiceBackend},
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

        fn time_bounds(&self) -> (f64, f64) {
            (f64::NEG_INFINITY, f64::INFINITY)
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

        let range = RangeConstraint::new(500.0);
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
            (w.start_epoch_et - 50.0).abs() < 0.5,
            "start should be near t=50"
        );
        assert!(
            (w.end_epoch_et - 150.0).abs() < 0.5,
            "end should be near t=150"
        );
        assert!(
            (w.duration_s - 100.0).abs() < 1.0,
            "duration should be about 100s"
        );
        // TCA at t=100 when target crosses origin
        assert!(
            (w.tca_epoch_et - 100.0).abs() < 2.0,
            "TCA should be near t=100"
        );
        // Golden section with tca_tol_s=1.0 on a 100s window can leave
        // up to ~10 km residual (target moves at 10 km/s).
        assert!(
            w.tca_range_km < 15.0,
            "TCA range should be small, got {}",
            w.tca_range_km
        );
        assert!(w.max_elevation_rad.is_none());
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

        let range = RangeConstraint::new(500.0);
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

        let range = RangeConstraint::new(500.0);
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
            (w.start_epoch_et - 0.0).abs() < 1e-6,
            "start should be at span start"
        );
        assert!(
            (w.end_epoch_et - 1000.0).abs() < 1e-6,
            "end should be at span end"
        );
        assert!(
            (w.duration_s - 1000.0).abs() < 1e-6,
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

        let range = RangeConstraint::new(500.0);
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
            assert!(w.duration_s > 0.0, "window duration must be positive");
            assert!(
                w.tca_range_km < 500.0,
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

        let range = RangeConstraint::new(500.0);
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
            (w.start_epoch_et - 0.0).abs() < 1e-6,
            "window should start at span start"
        );
        assert!(
            (w.end_epoch_et - 80.0).abs() < 0.5,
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

        let range = RangeConstraint::new(500.0);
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
            (w.start_epoch_et - 100.0).abs() < 0.5,
            "window should start near t=100"
        );
        assert!(
            (w.end_epoch_et - 150.0).abs() < 1e-6,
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

        let range_wide = RangeConstraint::new(500.0);
        let range_narrow = RangeConstraint::new(300.0);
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
            (w.start_epoch_et - 70.0).abs() < 0.5,
            "AND start should be near t=70, got {}",
            w.start_epoch_et
        );
        assert!(
            (w.end_epoch_et - 130.0).abs() < 0.5,
            "AND end should be near t=130, got {}",
            w.end_epoch_et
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

        let range = RangeConstraint::new(50.0);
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
            (w.start_epoch_et - 95.0).abs() < 0.5,
            "start should be near t=95, got {}",
            w.start_epoch_et
        );
        assert!(
            (w.end_epoch_et - 105.0).abs() < 0.5,
            "end should be near t=105, got {}",
            w.end_epoch_et
        );
        assert!(
            (w.tca_epoch_et - 100.0).abs() < 2.0,
            "TCA should be near t=100, got {}",
            w.tca_epoch_et
        );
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

        let range = RangeConstraint::new(50.0);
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
        assert!((windows[0].start_epoch_et - 95.0).abs() < 0.5);
        assert!((windows[0].end_epoch_et - 105.0).abs() < 0.5);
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

        let range = RangeConstraint::new(40.0);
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
                (w.tca_epoch_et - expected_center).abs() < 2.0,
                "window {k} TCA should be near t={expected_center}, got {}",
                w.tca_epoch_et
            );
            assert!(
                w.duration_s > 1.0 && w.duration_s < 4.0,
                "window {k} duration should be ~2 s, got {}",
                w.duration_s
            );
        }
        // Sorted output.
        for pair in windows.windows(2) {
            assert!(pair[0].start_epoch_et < pair[1].start_epoch_et);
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
            ) -> f64 {
                let in_a = (5.0..9.0).contains(&epoch_et);
                let in_b = (21.0..25.0).contains(&epoch_et);
                if in_a {
                    (epoch_et - 7.0).powi(2) - 4.0
                } else if in_b {
                    (epoch_et - 23.0).powi(2) - 4.0
                } else if (9.0..=21.0).contains(&epoch_et) {
                    3.0
                } else {
                    5.0 + (epoch_et - 15.0).abs() * 0.1
                }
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
            (windows[0].start_epoch_et - 5.0).abs() < 0.5
                && (windows[0].end_epoch_et - 9.0).abs() < 0.5,
            "first window should cover (5, 9), got [{}, {}]",
            windows[0].start_epoch_et,
            windows[0].end_epoch_et
        );
        assert!(
            (windows[1].start_epoch_et - 21.0).abs() < 0.5
                && (windows[1].end_epoch_et - 25.0).abs() < 0.5,
            "second window should cover (21, 25), got [{}, {}]",
            windows[1].start_epoch_et,
            windows[1].end_epoch_et
        );
    }

    // -----------------------------------------------------------------------
    // Input validation
    // -----------------------------------------------------------------------

    #[test]
    fn rejects_zero_time_span() {
        let (spice, bodies) = test_ctx();
        let ctx = Context::new(&spice, &bodies);
        let obs = FixedProvider { state: [0.0; 6] };
        let tgt = FixedProvider {
            state: [100.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        };
        let range = RangeConstraint::new(500.0);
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
        let range = RangeConstraint::new(500.0);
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
        let range = RangeConstraint::new(500.0);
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
    // AccessWindow fields
    // -----------------------------------------------------------------------

    #[test]
    fn access_window_send_sync() {
        fn assert_send_sync<T: Send + Sync>() {}
        assert_send_sync::<AccessWindow>();
    }

    #[test]
    fn access_window_clone_eq() {
        let w = AccessWindow {
            start_epoch_et: 0.0,
            end_epoch_et: 100.0,
            duration_s: 100.0,
            tca_epoch_et: 50.0,
            tca_range_km: 42.0,
            max_elevation_rad: Some(0.5),
            observer_id: Some("obs".into()),
            target_id: Some("tgt".into()),
        };
        let w2 = w.clone();
        assert_eq!(w, w2);
    }
}
