//! [`AccessConstraint`] trait and built-in constraint implementations.
//!
//! Each constraint defines a continuous switching function `g()` following
//! Orekit's `EventDetector.g()` convention:
//!
//! - `g < 0` : constraint satisfied (access)
//! - `g > 0` : constraint violated (no access)
//! - `g = 0` : access boundary (refined by root-finding)
//!
//! The continuity requirement ensures reliable root detection via Brent's method.

use crate::access::StateProvider;
use crate::errors::{LeibnizError, LeibnizResult};
use crate::numerics::math::{dot3, norm3, sub3};

// ---------------------------------------------------------------------------
// Trait
// ---------------------------------------------------------------------------

/// A switching function for access detection.
///
/// `g < 0`: constraint satisfied (access).
/// `g > 0`: constraint violated (no access).
/// `g = 0`: access boundary (refined by Brent's method).
///
/// Follows Orekit's `EventDetector.g()` pattern.
pub trait AccessConstraint: Send + Sync {
    /// Evaluate the switching function.
    ///
    /// `observer` and `target` are `[x, y, z, vx, vy, vz]` state vectors
    /// in J2000 equatorial coordinates (km, km/s).
    fn g(&self, epoch_et: f64, observer: &[f64; 6], target: &[f64; 6]) -> f64;

    /// Human-readable name for reporting.
    fn name(&self) -> &str;
}

// ---------------------------------------------------------------------------
// CompositeConstraint
// ---------------------------------------------------------------------------

/// Boolean composition mode for [`CompositeConstraint`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CompositeMode {
    /// All children must be satisfied: `g = max(g_i)`.
    And,
    /// Any child may be satisfied: `g = min(g_i)`.
    Or,
    /// Negate a single child: `g = -g_child`.
    Not,
}

/// Composes child constraints using boolean logic on continuous switching functions.
///
/// Follows Orekit's `BooleanDetector` pattern: using `min`/`max` of continuous
/// switching functions preserves root-finding convergence (constructive solid
/// geometry on implicit functions).
///
/// - **AND**: `max(g_i)` — positive only when ALL children are positive (violated).
/// - **OR**: `min(g_i)` — negative when ANY child is negative (satisfied).
/// - **NOT**: `-g` of single child.
pub struct CompositeConstraint {
    children: Vec<Box<dyn AccessConstraint>>,
    mode: CompositeMode,
}

impl CompositeConstraint {
    /// Create an AND composite: all children must be satisfied.
    ///
    /// Requires at least 2 children.
    pub fn and(children: Vec<Box<dyn AccessConstraint>>) -> LeibnizResult<Self> {
        if children.len() < 2 {
            return Err(LeibnizError::validation(
                "CompositeConstraint::and requires at least 2 children",
            ));
        }
        Ok(Self {
            children,
            mode: CompositeMode::And,
        })
    }

    /// Create an OR composite: any child may be satisfied.
    ///
    /// Requires at least 2 children.
    pub fn or(children: Vec<Box<dyn AccessConstraint>>) -> LeibnizResult<Self> {
        if children.len() < 2 {
            return Err(LeibnizError::validation(
                "CompositeConstraint::or requires at least 2 children",
            ));
        }
        Ok(Self {
            children,
            mode: CompositeMode::Or,
        })
    }

    /// Create a NOT composite: negate a single child.
    ///
    /// Requires exactly 1 child.
    pub fn not(child: Box<dyn AccessConstraint>) -> LeibnizResult<Self> {
        Ok(Self {
            children: vec![child],
            mode: CompositeMode::Not,
        })
    }
}

impl AccessConstraint for CompositeConstraint {
    fn g(&self, epoch_et: f64, observer: &[f64; 6], target: &[f64; 6]) -> f64 {
        match self.mode {
            CompositeMode::And => {
                // max(g_i): positive (violated) when ANY child is positive
                self.children
                    .iter()
                    .map(|c| c.g(epoch_et, observer, target))
                    .fold(f64::NEG_INFINITY, f64::max)
            }
            CompositeMode::Or => {
                // min(g_i): negative (satisfied) when ANY child is negative
                self.children
                    .iter()
                    .map(|c| c.g(epoch_et, observer, target))
                    .fold(f64::INFINITY, f64::min)
            }
            CompositeMode::Not => {
                // Negate the single child
                -self.children[0].g(epoch_et, observer, target)
            }
        }
    }

    fn name(&self) -> &str {
        match self.mode {
            CompositeMode::And => "composite(AND)",
            CompositeMode::Or => "composite(OR)",
            CompositeMode::Not => "composite(NOT)",
        }
    }
}

// ---------------------------------------------------------------------------
// RangeConstraint
// ---------------------------------------------------------------------------

/// Constraint on the Euclidean distance between observer and target.
///
/// Frame-independent: works on position vectors in any common frame.
///
/// `g = distance - max_km` (negative when within range = access).
pub struct RangeConstraint {
    max_km: f64,
}

impl RangeConstraint {
    /// Create a range constraint with the given maximum distance in kilometers.
    pub fn new(max_km: f64) -> Self {
        Self { max_km }
    }
}

impl AccessConstraint for RangeConstraint {
    fn g(&self, _epoch_et: f64, observer: &[f64; 6], target: &[f64; 6]) -> f64 {
        let rel = sub3(
            [target[0], target[1], target[2]],
            [observer[0], observer[1], observer[2]],
        );
        norm3(rel) - self.max_km
    }

    fn name(&self) -> &str {
        "range"
    }
}

// ---------------------------------------------------------------------------
// AngularSeparationConstraint
// ---------------------------------------------------------------------------

/// Constraint on the angular separation between the target and a third body
/// as seen from the observer.
///
/// Typically used for solar exclusion zones: e.g. "target must be at least 15
/// degrees away from the Sun as seen from the observer."
///
/// Frame-independent: angular separation is invariant under rotation.
///
/// `g = min_separation - angle` (negative when separation exceeds minimum = access).
pub struct AngularSeparationConstraint {
    body_provider: Box<dyn StateProvider>,
    min_separation_rad: f64,
}

impl AngularSeparationConstraint {
    /// Create an angular separation constraint.
    ///
    /// - `body_provider`: provides the J2000 position of the exclusion body (e.g. the Sun).
    /// - `min_separation_rad`: minimum required angular separation in radians.
    pub fn new(body_provider: Box<dyn StateProvider>, min_separation_rad: f64) -> Self {
        Self {
            body_provider,
            min_separation_rad,
        }
    }
}

impl AccessConstraint for AngularSeparationConstraint {
    fn g(&self, epoch_et: f64, observer: &[f64; 6], target: &[f64; 6]) -> f64 {
        // Get the third body's position; on failure, return INFINITY (fail-safe: no access).
        let body_pos = match self.body_provider.position_at(epoch_et) {
            Ok(p) => p,
            Err(_) => return f64::INFINITY,
        };

        let obs_pos = [observer[0], observer[1], observer[2]];
        let tgt_pos = [target[0], target[1], target[2]];

        // Direction vectors from observer to target and from observer to body
        let to_target = sub3(tgt_pos, obs_pos);
        let to_body = sub3(body_pos, obs_pos);

        let norm_target = norm3(to_target);
        let norm_body = norm3(to_body);

        // Guard against zero-length direction vectors
        if norm_target < 1e-15 || norm_body < 1e-15 {
            return f64::INFINITY;
        }

        // cos(angle) = (to_target . to_body) / (|to_target| * |to_body|)
        let cos_angle = (dot3(to_target, to_body) / (norm_target * norm_body)).clamp(-1.0, 1.0);
        let angle = cos_angle.acos();

        // g < 0 when angle > min_separation (sufficient separation = access)
        self.min_separation_rad - angle
    }

    fn name(&self) -> &str {
        "angular_separation"
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;

    // -----------------------------------------------------------------------
    // Mock StateProvider for testing
    // -----------------------------------------------------------------------

    /// A test-only [`StateProvider`] that returns a fixed state at any epoch.
    struct FixedStateProvider {
        state: [f64; 6],
    }

    impl FixedStateProvider {
        fn new(pos: [f64; 3]) -> Self {
            Self {
                state: [pos[0], pos[1], pos[2], 0.0, 0.0, 0.0],
            }
        }
    }

    impl StateProvider for FixedStateProvider {
        fn state_at(&self, _epoch_et: f64) -> LeibnizResult<[f64; 6]> {
            Ok(self.state)
        }

        fn time_bounds(&self) -> (f64, f64) {
            (f64::NEG_INFINITY, f64::INFINITY)
        }
    }

    /// A test-only [`StateProvider`] that always returns an error.
    struct FailingStateProvider;

    impl StateProvider for FailingStateProvider {
        fn state_at(&self, _epoch_et: f64) -> LeibnizResult<[f64; 6]> {
            Err(LeibnizError::runtime("provider failed"))
        }

        fn time_bounds(&self) -> (f64, f64) {
            (f64::NEG_INFINITY, f64::INFINITY)
        }
    }

    /// A simple test constraint that returns a fixed g value.
    struct FixedConstraint {
        value: f64,
        label: &'static str,
    }

    impl FixedConstraint {
        fn new(value: f64, label: &'static str) -> Self {
            Self { value, label }
        }
    }

    impl AccessConstraint for FixedConstraint {
        fn g(&self, _epoch_et: f64, _observer: &[f64; 6], _target: &[f64; 6]) -> f64 {
            self.value
        }

        fn name(&self) -> &str {
            self.label
        }
    }

    // -----------------------------------------------------------------------
    // RangeConstraint tests
    // -----------------------------------------------------------------------

    #[test]
    fn range_negative_when_within() {
        let c = RangeConstraint::new(1000.0);
        // Observer at origin, target at 500 km along x
        let obs = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let tgt = [500.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let g = c.g(0.0, &obs, &tgt);
        assert!(g < 0.0, "g should be negative when within range, got {g}");
        assert!((g - (-500.0)).abs() < 1e-10);
    }

    #[test]
    fn range_positive_when_beyond() {
        let c = RangeConstraint::new(1000.0);
        let obs = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let tgt = [1500.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let g = c.g(0.0, &obs, &tgt);
        assert!(g > 0.0, "g should be positive when beyond range, got {g}");
        assert!((g - 500.0).abs() < 1e-10);
    }

    #[test]
    fn range_zero_at_boundary() {
        let c = RangeConstraint::new(1000.0);
        let obs = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let tgt = [1000.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let g = c.g(0.0, &obs, &tgt);
        assert!(g.abs() < 1e-10, "g should be zero at boundary, got {g}");
    }

    #[test]
    fn range_3d_distance() {
        let c = RangeConstraint::new(1000.0);
        let obs = [100.0, 200.0, 300.0, 0.0, 0.0, 0.0];
        let tgt = [400.0, 600.0, 300.0, 0.0, 0.0, 0.0];
        // distance = sqrt(300^2 + 400^2) = 500
        let g = c.g(0.0, &obs, &tgt);
        assert!((g - (-500.0)).abs() < 1e-10);
    }

    #[test]
    fn range_name() {
        let c = RangeConstraint::new(1000.0);
        assert_eq!(c.name(), "range");
    }

    // -----------------------------------------------------------------------
    // AngularSeparationConstraint tests
    // -----------------------------------------------------------------------

    #[test]
    fn angular_separation_negative_when_sufficient() {
        // Observer at origin, target along +x, body along +y => 90 deg separation
        let body = FixedStateProvider::new([0.0, 1e6, 0.0]);
        let c = AngularSeparationConstraint::new(
            Box::new(body),
            30.0_f64.to_radians(), // require 30 deg
        );
        let obs = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let tgt = [1e6, 0.0, 0.0, 0.0, 0.0, 0.0];
        let g = c.g(0.0, &obs, &tgt);
        // angle = 90 deg, min = 30 deg => g = 30 - 90 = -60 deg (in radians)
        assert!(g < 0.0, "g should be negative when separation exceeds minimum, got {g}");
        let expected = 30.0_f64.to_radians() - std::f64::consts::FRAC_PI_2;
        assert!((g - expected).abs() < 1e-10);
    }

    #[test]
    fn angular_separation_positive_when_insufficient() {
        // Observer at origin, target along +x, body along +x => 0 deg separation
        let body = FixedStateProvider::new([1e6, 0.0, 0.0]);
        let c = AngularSeparationConstraint::new(
            Box::new(body),
            30.0_f64.to_radians(), // require 30 deg
        );
        let obs = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let tgt = [500.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let g = c.g(0.0, &obs, &tgt);
        // angle = 0 deg, min = 30 deg => g = 30 - 0 > 0
        assert!(g > 0.0, "g should be positive when separation is insufficient, got {g}");
        let expected = 30.0_f64.to_radians();
        assert!((g - expected).abs() < 1e-10);
    }

    #[test]
    fn angular_separation_fail_safe_on_provider_error() {
        let c = AngularSeparationConstraint::new(
            Box::new(FailingStateProvider),
            30.0_f64.to_radians(),
        );
        let obs = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let tgt = [1e6, 0.0, 0.0, 0.0, 0.0, 0.0];
        let g = c.g(0.0, &obs, &tgt);
        assert!(g == f64::INFINITY, "g should be INFINITY on provider failure, got {g}");
    }

    #[test]
    fn angular_separation_name() {
        let body = FixedStateProvider::new([0.0, 0.0, 0.0]);
        let c = AngularSeparationConstraint::new(Box::new(body), 0.0);
        assert_eq!(c.name(), "angular_separation");
    }

    // -----------------------------------------------------------------------
    // CompositeConstraint tests
    // -----------------------------------------------------------------------

    #[test]
    fn composite_and_both_satisfied() {
        // Both children return negative g => AND is satisfied
        let children: Vec<Box<dyn AccessConstraint>> = vec![
            Box::new(FixedConstraint::new(-5.0, "a")),
            Box::new(FixedConstraint::new(-3.0, "b")),
        ];
        let c = CompositeConstraint::and(children).unwrap();
        let obs = [0.0; 6];
        let tgt = [0.0; 6];
        let g = c.g(0.0, &obs, &tgt);
        // max(-5, -3) = -3
        assert!((g - (-3.0)).abs() < 1e-10, "AND both satisfied: g = max(-5, -3) = -3, got {g}");
        assert!(g < 0.0);
    }

    #[test]
    fn composite_and_one_violated() {
        // One child positive => AND is violated
        let children: Vec<Box<dyn AccessConstraint>> = vec![
            Box::new(FixedConstraint::new(-5.0, "a")),
            Box::new(FixedConstraint::new(2.0, "b")),
        ];
        let c = CompositeConstraint::and(children).unwrap();
        let obs = [0.0; 6];
        let tgt = [0.0; 6];
        let g = c.g(0.0, &obs, &tgt);
        // max(-5, 2) = 2
        assert!((g - 2.0).abs() < 1e-10, "AND one violated: g = max(-5, 2) = 2, got {g}");
        assert!(g > 0.0);
    }

    #[test]
    fn composite_or_one_satisfied() {
        // One child negative => OR is satisfied
        let children: Vec<Box<dyn AccessConstraint>> = vec![
            Box::new(FixedConstraint::new(-5.0, "a")),
            Box::new(FixedConstraint::new(2.0, "b")),
        ];
        let c = CompositeConstraint::or(children).unwrap();
        let obs = [0.0; 6];
        let tgt = [0.0; 6];
        let g = c.g(0.0, &obs, &tgt);
        // min(-5, 2) = -5
        assert!((g - (-5.0)).abs() < 1e-10, "OR one satisfied: g = min(-5, 2) = -5, got {g}");
        assert!(g < 0.0);
    }

    #[test]
    fn composite_or_none_satisfied() {
        // Both children positive => OR is violated
        let children: Vec<Box<dyn AccessConstraint>> = vec![
            Box::new(FixedConstraint::new(3.0, "a")),
            Box::new(FixedConstraint::new(7.0, "b")),
        ];
        let c = CompositeConstraint::or(children).unwrap();
        let obs = [0.0; 6];
        let tgt = [0.0; 6];
        let g = c.g(0.0, &obs, &tgt);
        // min(3, 7) = 3
        assert!((g - 3.0).abs() < 1e-10, "OR none satisfied: g = min(3, 7) = 3, got {g}");
        assert!(g > 0.0);
    }

    #[test]
    fn composite_not_negates() {
        let c = CompositeConstraint::not(Box::new(FixedConstraint::new(-5.0, "a"))).unwrap();
        let obs = [0.0; 6];
        let tgt = [0.0; 6];
        let g = c.g(0.0, &obs, &tgt);
        assert!((g - 5.0).abs() < 1e-10, "NOT should negate: -(-5) = 5, got {g}");
    }

    #[test]
    fn composite_not_negates_positive() {
        let c = CompositeConstraint::not(Box::new(FixedConstraint::new(3.0, "a"))).unwrap();
        let obs = [0.0; 6];
        let tgt = [0.0; 6];
        let g = c.g(0.0, &obs, &tgt);
        assert!((g - (-3.0)).abs() < 1e-10, "NOT should negate: -(3) = -3, got {g}");
    }

    #[test]
    fn composite_and_rejects_fewer_than_two() {
        let children: Vec<Box<dyn AccessConstraint>> =
            vec![Box::new(FixedConstraint::new(-1.0, "a"))];
        let result = CompositeConstraint::and(children);
        assert!(result.is_err());
    }

    #[test]
    fn composite_and_rejects_empty() {
        let children: Vec<Box<dyn AccessConstraint>> = vec![];
        let result = CompositeConstraint::and(children);
        assert!(result.is_err());
    }

    #[test]
    fn composite_or_rejects_fewer_than_two() {
        let children: Vec<Box<dyn AccessConstraint>> =
            vec![Box::new(FixedConstraint::new(-1.0, "a"))];
        let result = CompositeConstraint::or(children);
        assert!(result.is_err());
    }

    #[test]
    fn composite_names() {
        let and = CompositeConstraint::and(vec![
            Box::new(FixedConstraint::new(0.0, "a")),
            Box::new(FixedConstraint::new(0.0, "b")),
        ])
        .unwrap();
        assert_eq!(and.name(), "composite(AND)");

        let or = CompositeConstraint::or(vec![
            Box::new(FixedConstraint::new(0.0, "a")),
            Box::new(FixedConstraint::new(0.0, "b")),
        ])
        .unwrap();
        assert_eq!(or.name(), "composite(OR)");

        let not = CompositeConstraint::not(Box::new(FixedConstraint::new(0.0, "a"))).unwrap();
        assert_eq!(not.name(), "composite(NOT)");
    }

    // -----------------------------------------------------------------------
    // Trait object safety and Send + Sync
    // -----------------------------------------------------------------------

    fn _assert_send_sync<T: Send + Sync>() {}

    #[test]
    fn range_constraint_is_send_sync() {
        _assert_send_sync::<RangeConstraint>();
    }

    #[test]
    fn angular_separation_constraint_is_send_sync() {
        _assert_send_sync::<AngularSeparationConstraint>();
    }

    #[test]
    fn composite_constraint_is_send_sync() {
        _assert_send_sync::<CompositeConstraint>();
    }

    #[test]
    fn trait_is_object_safe() {
        let c: Box<dyn AccessConstraint> = Box::new(RangeConstraint::new(1000.0));
        let obs = [0.0; 6];
        let tgt = [500.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let g = c.g(0.0, &obs, &tgt);
        assert!(g < 0.0);
    }
}
