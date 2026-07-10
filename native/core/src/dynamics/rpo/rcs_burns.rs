//! RCS finite-burn model (M10, owned by the rpo-rcs-finite-burns package):
//! least-squares allocation of a commanded delta-v onto the RCS thruster
//! set, realized as held throttles over whole control ticks.
//!
//! # FROZEN Conventions
//!
//! - Quaternion: scalar-first Hamilton `[qw, qx, qy, qz]`, body-to-inertial
//!   (`v_I = C_BI(q) v_B`); single home
//!   [`crate::math::numerics::quaternion`].
//! - Units: translational km, km/s; rotational/force SI (forces N, masses
//!   kg, torques N*m). The ONLY km/s-to-m/s conversion is the named point
//!   in [`RcsFiniteBurnPlanner::plan`] step (f).
//! - The delta-v budget ledger counts the COMMANDED, not the realized,
//!   delta-v (same as impulses; see `rpo/burns.rs`).
//! - Frozen M10 burn decisions: RcsFinite planning uses the TRUE boundary
//!   attitude at the burn tick (the planner itself is attitude-agnostic —
//!   it burns through whatever `q_bi_plan` it is given); a new `Impulse`
//!   command preempts an active burn (`VelocitySetpoint` corrections
//!   DEFER to an active burn — see `rpo/simulation/service.rs` step (e),
//!   which keeps the commanded-delta-v ledger counting one physical
//!   maneuver once); burn throttles REPLACE FSW RCS desat throttles on
//!   burn ticks.
//! - The fractional final tick scales THROTTLES by the leftover duration
//!   fraction — a duty-averaged equivalent impulse under the ZOH command
//!   hold, the documented v1 RCS PWM posture (true pulse-train realization
//!   is v2).
//! - Burn mass is FROZEN at the burn start: propellant depletion during
//!   the burn slightly over-delivers delta-v (relative error of order
//!   `dv / (isp * g0)`), a documented v1 posture — closed-loop
//!   re-targeting absorbs it.

use crate::{
    adcs::allocation::math::{gramian_determinant_and_inverse, pseudoinverse_rows},
    math::numerics::{
        math::{dot3, is_finite_vec3, norm3, normalize3},
        quaternion::{Quat, quat_normalize, quat_rotate_inv},
    },
    mission::spacecraft::PropulsionSystem,
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Minimum delta-v magnitude, km/s: callers must not emit null burns
/// (mirrors the identical floor in `rpo/burns.rs`).
const MIN_BURN_DV_KM_S: f64 = 1e-15;

/// Span guard threshold on the NORMALIZED force-column gramian
/// determinant (mirrors the `MIN_UNIT_GRAMIAN_DET` semantics of the
/// `adcs/allocation` torque allocators: unit columns make the gramian
/// entries order one, so weak-but-well-distributed thruster sets are not
/// scale-rejected).
const MIN_UNIT_FORCE_GRAMIAN_DET: f64 = 1e-9;

/// Hard upper bound on `max_burn_ticks` accepted by
/// [`RpoBurnModelConfig::validate`].
const MAX_BURN_TICKS_CAP: usize = 100_000;

/// Fractional-tick threshold: a leftover duration fraction at or below
/// this is absorbed into the last whole tick (guards against float noise
/// promoting an exact whole-tick duration to an extra tick).
const FINAL_TICK_FRAC_EPS: f64 = 1e-12;

/// How translational burns are realized (`Impulsive` reproduces the M9
/// behavior exactly and is the default at every transport surface;
/// `RcsFinite` realizes commanded delta-v as held RCS throttles over whole
/// control ticks).
#[derive(Debug, Clone, PartialEq)]
pub enum RpoBurnModelConfig {
    /// Ideal instantaneous delta-v at a tick boundary (M9 behavior).
    Impulsive,
    /// Finite burn through the RCS thruster set and the TRUE attitude.
    RcsFinite {
        /// Maximum burn length, control ticks (at least 1, at most
        /// [`MAX_BURN_TICKS_CAP`]).
        max_burn_ticks: usize,
        /// Maximum angle between the commanded and the realizable thrust
        /// direction, rad (finite, in the open interval `(0, pi/2)`).
        direction_tolerance_rad: f64,
    },
}

impl RpoBurnModelConfig {
    /// Structural validation of the burn-model configuration:
    /// `max_burn_ticks` in `[1, 100_000]`; `direction_tolerance_rad`
    /// finite in the open interval `(0, pi/2)`.
    pub fn validate(&self) -> LeibnizResult<()> {
        match self {
            Self::Impulsive => Ok(()),
            Self::RcsFinite {
                max_burn_ticks,
                direction_tolerance_rad,
            } => {
                if *max_burn_ticks < 1 || *max_burn_ticks > MAX_BURN_TICKS_CAP {
                    return Err(LeibnizError::validation(format!(
                        "rcs finite burn config: max_burn_ticks must be at least 1 and \
                         at most {MAX_BURN_TICKS_CAP} (got {max_burn_ticks})"
                    )));
                }
                if !direction_tolerance_rad.is_finite()
                    || *direction_tolerance_rad <= 0.0
                    || *direction_tolerance_rad >= std::f64::consts::FRAC_PI_2
                {
                    return Err(LeibnizError::validation(format!(
                        "rcs finite burn config: direction_tolerance_rad must be finite \
                         in the open interval (0, pi/2) (got {direction_tolerance_rad})"
                    )));
                }
                Ok(())
            }
        }
    }
}

/// One planned finite burn: per-thruster throttles held over
/// `tick_count` whole control ticks, with the LAST tick's throttles
/// scaled by `final_tick_scale` (duty-averaged equivalent impulse under
/// ZOH — the frozen v1 PWM posture).
#[derive(Debug, Clone, PartialEq)]
pub struct RcsFiniteBurnPlan {
    /// Per-thruster full-burn throttles in suite order, each in `[0, 1]`
    /// with the maximum element exactly `1.0` (full-throttle burn:
    /// minimum duration).
    pub throttles: Vec<f64>,
    /// Throttle scale applied element-wise on the LAST tick, in `(0, 1]`
    /// (`1.0` when the duration is a whole number of ticks).
    pub final_tick_scale: f64,
    /// Burn length, control ticks (at least 1).
    pub tick_count: usize,
    /// Planned thrust duration, seconds (mass frozen at burn start).
    pub duration_s: f64,
    /// Angle between the commanded and the achieved thrust direction, rad
    /// (unidirectional-thruster clamping makes some directions only
    /// approximately realizable).
    pub direction_error_rad: f64,
    /// Commanded delta-v on inertial axes, km/s.
    pub dv_inertial_km_s: [f64; 3],
    /// Commanded delta-v magnitude, km/s (the ledger counts this
    /// COMMANDED value — frozen).
    pub dv_mag_km_s: f64,
}

/// Least-squares planner allocating a commanded delta-v onto the RCS
/// thruster set through a planning attitude (the service passes the TRUE
/// boundary attitude at the burn tick — frozen; the planner itself is
/// attitude-agnostic).
#[derive(Debug, Clone)]
pub struct RcsFiniteBurnPlanner {
    /// Per-thruster full-throttle body-frame force columns, N
    /// (`thruster.full_thrust_force_b()`), suite order; column `j` of the 3xN
    /// force matrix `F`.
    force_columns_n: Vec<[f64; 3]>,
    /// Rows of the N x 3 pseudoinverse `F_pinv = F^T (F F^T)^{-1}` over
    /// the DIMENSIONAL force columns (same gramian route as the
    /// `adcs/allocation` torque allocators).
    f_pinv: Vec<[f64; 3]>,
}

impl RcsFiniteBurnPlanner {
    /// New planner over the RCS propulsion system.
    ///
    /// Validation: the propulsion system re-validates; at least 3
    /// thrusters; the NORMALIZED force columns must span three axes
    /// (gramian determinant of the unit columns above
    /// [`MIN_UNIT_FORCE_GRAMIAN_DET`]) — force-degenerate sets (e.g.
    /// pure-couple pairs whose forces cancel, or planar force sets) are
    /// rejected.
    pub fn new(rcs: &PropulsionSystem) -> LeibnizResult<Self> {
        rcs.validate()?;
        let n = rcs.thrusters().len();
        if n < 3 {
            return Err(LeibnizError::validation(format!(
                "rcs finite burn planner: three-axis force allocation needs at \
                 least 3 thrusters (got {n})"
            )));
        }

        let force_columns_n: Vec<[f64; 3]> = rcs
            .thrusters()
            .iter()
            .map(|thruster| thruster.full_thrust_force_b())
            .collect();

        // Span guard on the NORMALIZED force columns (scale-safe; zero
        // columns contribute no span and are skipped).
        let normalized: Vec<[f64; 3]> = force_columns_n
            .iter()
            .filter_map(|column| normalize3(*column))
            .collect();
        let (unit_det, _) = gramian_determinant_and_inverse(&normalized);
        if unit_det <= MIN_UNIT_FORCE_GRAMIAN_DET || unit_det.is_nan() {
            return Err(LeibnizError::validation(format!(
                "rcs finite burn planner: the thruster force columns do not span \
                 three axes (normalized force gramian is singular: det = \
                 {unit_det:e} <= {MIN_UNIT_FORCE_GRAMIAN_DET:e}); pure-couple \
                 pairs or planar force sets cannot realize arbitrary delta-v \
                 directions"
            )));
        }

        // Pseudoinverse over the DIMENSIONAL force columns. The span guard
        // above implies a positive dimensional determinant; the explicit
        // arm is defensive (mirrors the torque allocators).
        let (det, g_inv) = gramian_determinant_and_inverse(&force_columns_n);
        if det <= 0.0 || det.is_nan() {
            return Err(LeibnizError::validation(format!(
                "rcs finite burn planner: dimensional force-column gramian is \
                 singular (det = {det:e}); this is unreachable after the \
                 normalized span guard"
            )));
        }
        let f_pinv = pseudoinverse_rows(&force_columns_n, &g_inv);

        Ok(Self {
            force_columns_n,
            f_pinv,
        })
    }

    /// Plan a finite burn realizing `dv_inertial_km_s` through the
    /// planning attitude `q_bi_plan` (the service passes the TRUE boundary
    /// attitude at the burn tick — frozen).
    ///
    /// FROZEN algorithm, in order:
    /// (a) validate inputs (delta-v finite and above the null-burn floor,
    ///     mass and tick length positive finite, quaternion normalizable,
    ///     config limits);
    /// (b) rotate the commanded unit direction inertial-to-body through
    ///     `q_bi_plan`;
    /// (c) pseudoinverse throttles, negatives clamped to 0
    ///     (unidirectional thrusters); an all-zero result means the
    ///     direction is outside the thruster set's positive force cone;
    /// (d) scale so the largest throttle is exactly 1.0 (full-throttle
    ///     burn, minimum duration);
    /// (e) achieved-direction error check against
    ///     `direction_tolerance_rad`;
    /// (f) NAMED CONVERSION POINT — the only km/s-to-m/s conversion in
    ///     this module: `dv_m_s = 1e3 * dv_mag_km_s`; then
    ///     `duration_s = mass_kg * dv_m_s / |f_achieved_n|`
    ///     (kg * (m/s) / N = s). Mass is FROZEN at burn start: depletion
    ///     during the burn slightly over-delivers (documented v1 posture;
    ///     closed-loop re-targeting absorbs it);
    /// (g) whole-tick decomposition: full ticks plus a fractional final
    ///     tick whose THROTTLES are scaled by the leftover fraction (the
    ///     duty-averaged equivalent impulse under ZOH — frozen v1 PWM
    ///     posture); durations below one tick get `tick_count = 1` and
    ///     `final_tick_scale = duration_s / control_dt_s` (this holds all
    ///     the way down to sub-epsilon durations — the float-noise
    ///     absorption into the last whole tick applies only when a whole
    ///     tick exists). Plans longer than `max_burn_ticks` are rejected.
    pub fn plan(
        &self,
        dv_inertial_km_s: [f64; 3],
        q_bi_plan: Quat,
        mass_kg: f64,
        control_dt_s: f64,
        max_burn_ticks: usize,
        direction_tolerance_rad: f64,
    ) -> LeibnizResult<RcsFiniteBurnPlan> {
        // (a) Input validation.
        RpoBurnModelConfig::RcsFinite {
            max_burn_ticks,
            direction_tolerance_rad,
        }
        .validate()?;
        if !is_finite_vec3(dv_inertial_km_s) {
            return Err(LeibnizError::validation(format!(
                "rcs finite burn plan: delta-v must be finite, got {dv_inertial_km_s:?}"
            )));
        }
        let dv_mag_km_s = norm3(dv_inertial_km_s);
        if dv_mag_km_s < MIN_BURN_DV_KM_S {
            return Err(LeibnizError::validation(format!(
                "rcs finite burn plan: delta-v magnitude {dv_mag_km_s} km/s is below \
                 {MIN_BURN_DV_KM_S}; callers must not emit null burns"
            )));
        }
        if !mass_kg.is_finite() || mass_kg <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "rcs finite burn plan: mass_kg must be positive finite (got {mass_kg})"
            )));
        }
        if !control_dt_s.is_finite() || control_dt_s <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "rcs finite burn plan: control_dt_s must be positive finite \
                 (got {control_dt_s})"
            )));
        }
        let q = quat_normalize(q_bi_plan).ok_or_else(|| {
            LeibnizError::validation(format!(
                "rcs finite burn plan: planning attitude quaternion is not \
                 normalizable (got {q_bi_plan:?})"
            ))
        })?;

        // (b) Commanded unit thrust direction, inertial to body through the
        //     PLANNING attitude.
        let dv_hat_i = normalize3(dv_inertial_km_s).ok_or_else(|| {
            LeibnizError::validation(format!(
                "rcs finite burn plan: delta-v direction is degenerate \
                 (got {dv_inertial_km_s:?})"
            ))
        })?;
        let f_hat_b = quat_rotate_inv(q, dv_hat_i);

        // (c) Pseudoinverse throttles, negatives clamped to 0
        //     (unidirectional thrusters).
        let mut u_max = 0.0_f64;
        let mut throttles: Vec<f64> = self
            .f_pinv
            .iter()
            .map(|row| {
                let u = dot3(*row, f_hat_b).max(0.0);
                u_max = u_max.max(u);
                u
            })
            .collect();
        if u_max <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "rcs finite burn plan: the commanded thrust direction (body frame \
                 [{}, {}, {}]) is unreachable — every pseudoinverse throttle \
                 clamps to zero (outside the unidirectional thruster set's \
                 positive force cone)",
                f_hat_b[0], f_hat_b[1], f_hat_b[2],
            )));
        }

        // (d) Scale so the largest throttle is exactly 1.0.
        for u in &mut throttles {
            *u /= u_max;
        }

        // (e) Achieved force and direction-error check.
        let mut f_ach_b_n = [0.0_f64; 3];
        for (axis, achieved) in f_ach_b_n.iter_mut().enumerate() {
            let mut sum = 0.0_f64;
            for (column, u) in self.force_columns_n.iter().zip(&throttles) {
                sum += column[axis] * u;
            }
            *achieved = sum;
        }
        let f_ach_hat_b = normalize3(f_ach_b_n).ok_or_else(|| {
            LeibnizError::validation(
                "rcs finite burn plan: the achieved thrust force is degenerate \
                 (clamped throttle sum has no direction)",
            )
        })?;
        let direction_error_rad = dot3(f_ach_hat_b, f_hat_b).clamp(-1.0, 1.0).acos();
        if direction_error_rad > direction_tolerance_rad {
            return Err(LeibnizError::validation(format!(
                "rcs finite burn plan: achieved thrust direction deviates from the \
                 commanded direction by {direction_error_rad} rad, above the \
                 tolerance {direction_tolerance_rad} rad"
            )));
        }

        // (f) NAMED CONVERSION POINT (km/s -> m/s, the only unit conversion
        //     in this module): duration from the frozen operation order
        //     mass_kg * dv_m_s / |f_ach_n| (kg * m/s / N = s). Mass FROZEN
        //     at burn start (documented v1 over-delivery posture).
        let dv_m_s = 1.0e3 * dv_mag_km_s;
        let duration_s = mass_kg * dv_m_s / norm3(f_ach_b_n);
        if !duration_s.is_finite() || duration_s <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "rcs finite burn plan: computed thrust duration {duration_s} s is \
                 not positive finite"
            )));
        }

        // (g) Whole-tick decomposition with a duty-scaled fractional final
        //     tick (frozen v1 PWM posture).
        let n_full = (duration_s / control_dt_s).floor() as usize;
        let frac = (duration_s - n_full as f64 * control_dt_s) / control_dt_s;
        let (tick_count, final_tick_scale) = if frac > FINAL_TICK_FRAC_EPS {
            (n_full + 1, frac)
        } else if n_full == 0 {
            // Sub-epsilon duration with NO whole tick to absorb the float
            // noise into: keep the duty-scaled fractional single tick.
            // Promoting to a full-throttle whole tick would realize
            // F * dt / m instead of the commanded (numerically tiny)
            // delta-v — up to ~12 orders of magnitude of unintended
            // delta-v from a residual just above the null-burn floor.
            (1, frac)
        } else {
            (n_full, 1.0)
        };
        if tick_count > max_burn_ticks {
            return Err(LeibnizError::validation(format!(
                "rcs finite burn plan: thrust duration {duration_s} s needs \
                 {tick_count} control ticks of {control_dt_s} s, above the \
                 max_burn_ticks cap {max_burn_ticks}"
            )));
        }

        Ok(RcsFiniteBurnPlan {
            throttles,
            final_tick_scale,
            tick_count,
            duration_s,
            direction_error_rad,
            dv_inertial_km_s,
            dv_mag_km_s,
        })
    }
}

/// One in-progress finite burn tracked by the run loop (a new `Impulse`
/// command preempts an active burn; `VelocitySetpoint` corrections defer
/// to it; a phase change — including the forced safety-abort routing —
/// cancels it; see `rpo/simulation/service.rs`).
#[derive(Debug, Clone, PartialEq)]
pub struct ActiveRcsBurn {
    /// The plan being executed.
    plan: RcsFiniteBurnPlan,
    /// Whole ticks already realized.
    ticks_done: usize,
}

impl ActiveRcsBurn {
    /// Track a freshly planned burn (no ticks realized yet).
    pub fn new(plan: RcsFiniteBurnPlan) -> Self {
        Self {
            plan,
            ticks_done: 0,
        }
    }

    /// The plan being executed.
    pub fn plan(&self) -> &RcsFiniteBurnPlan {
        &self.plan
    }

    /// Throttles to hold over the NEXT control tick: the full plan
    /// throttles on every tick before the last, the element-wise
    /// `final_tick_scale`-scaled throttles on the LAST tick (duty-averaged
    /// fractional tick — frozen v1 PWM posture). Only meaningful while
    /// [`Self::active`].
    pub fn throttles_for_next_tick(&self) -> Vec<f64> {
        if self.ticks_done < self.plan.tick_count.saturating_sub(1) {
            self.plan.throttles.clone()
        } else {
            self.plan
                .throttles
                .iter()
                .map(|u| u * self.plan.final_tick_scale)
                .collect()
        }
    }

    /// Mark one control tick as realized.
    pub fn advance(&mut self) {
        self.ticks_done += 1;
    }

    /// True while burn ticks remain to be realized.
    pub fn active(&self) -> bool {
        self.ticks_done < self.plan.tick_count
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mission::spacecraft::{FuelTank, ThrusterSpec};

    fn thruster(name: &str, position_m: [f64; 3], direction: [f64; 3]) -> ThrusterSpec {
        ThrusterSpec::new(name, position_m, direction, 10.0, 220.0).expect("valid thruster")
    }

    fn propulsion(thrusters: Vec<ThrusterSpec>) -> PropulsionSystem {
        let map = vec![0; thrusters.len()];
        PropulsionSystem::new(
            vec![FuelTank::new("tank", 50.0).expect("tank builds")],
            thrusters,
            map,
        )
        .expect("propulsion builds")
    }

    /// Six 10 N thrusters with orthogonal +/- axis unit force directions
    /// through the COM.
    fn orthogonal_six() -> PropulsionSystem {
        propulsion(vec![
            thruster("t+x", [0.0; 3], [1.0, 0.0, 0.0]),
            thruster("t-x", [0.0; 3], [-1.0, 0.0, 0.0]),
            thruster("t+y", [0.0; 3], [0.0, 1.0, 0.0]),
            thruster("t-y", [0.0; 3], [0.0, -1.0, 0.0]),
            thruster("t+z", [0.0; 3], [0.0, 0.0, 1.0]),
            thruster("t-z", [0.0; 3], [0.0, 0.0, -1.0]),
        ])
    }

    #[test]
    fn config_validation_covers_limits() {
        assert!(RpoBurnModelConfig::Impulsive.validate().is_ok());
        assert!(
            RpoBurnModelConfig::RcsFinite {
                max_burn_ticks: 1,
                direction_tolerance_rad: 0.1,
            }
            .validate()
            .is_ok()
        );
        assert!(
            RpoBurnModelConfig::RcsFinite {
                max_burn_ticks: 100_000,
                direction_tolerance_rad: 1.5,
            }
            .validate()
            .is_ok()
        );
        for (ticks, tol) in [
            (0, 0.1),
            (100_001, 0.1),
            (10, 0.0),
            (10, -0.1),
            (10, std::f64::consts::FRAC_PI_2),
            (10, f64::NAN),
            (10, f64::INFINITY),
        ] {
            assert!(
                matches!(
                    RpoBurnModelConfig::RcsFinite {
                        max_burn_ticks: ticks,
                        direction_tolerance_rad: tol,
                    }
                    .validate(),
                    Err(LeibnizError::Validation(_)),
                ),
                "config (ticks {ticks}, tol {tol}) must be rejected",
            );
        }
    }

    #[test]
    fn planner_rejects_fewer_than_three_thrusters() {
        let rcs = propulsion(vec![
            thruster("t1", [0.0; 3], [1.0, 0.0, 0.0]),
            thruster("t2", [0.0; 3], [0.0, 1.0, 0.0]),
        ]);
        let err = RcsFiniteBurnPlanner::new(&rcs).expect_err("2 thrusters rejected");
        assert!(matches!(err, LeibnizError::Validation(_)));
        assert!(err.to_string().contains("at least 3"));
    }

    #[test]
    fn plan_rejects_degenerate_inputs() {
        let planner = RcsFiniteBurnPlanner::new(&orthogonal_six()).expect("planner builds");
        let dv = [1.0e-3, 0.0, 0.0];
        let q = crate::math::numerics::quaternion::QUAT_IDENTITY;

        // Null and non-finite delta-v.
        for bad_dv in [[0.0; 3], [1e-16, 0.0, 0.0], [f64::NAN, 0.0, 0.0]] {
            assert!(matches!(
                planner.plan(bad_dv, q, 500.0, 1.0, 1000, 0.1),
                Err(LeibnizError::Validation(_)),
            ));
        }
        // Bad mass / tick length.
        for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            assert!(matches!(
                planner.plan(dv, q, bad, 1.0, 1000, 0.1),
                Err(LeibnizError::Validation(_)),
            ));
            assert!(matches!(
                planner.plan(dv, q, 500.0, bad, 1000, 0.1),
                Err(LeibnizError::Validation(_)),
            ));
        }
        // Degenerate planning quaternion.
        assert!(matches!(
            planner.plan(dv, [0.0; 4], 500.0, 1.0, 1000, 0.1),
            Err(LeibnizError::Validation(_)),
        ));
        // Bad config limits propagate.
        assert!(matches!(
            planner.plan(dv, q, 500.0, 1.0, 0, 0.1),
            Err(LeibnizError::Validation(_)),
        ));
    }

    #[test]
    fn active_burn_tick_pattern_scales_only_the_last_tick() {
        let plan = RcsFiniteBurnPlan {
            throttles: vec![1.0, 0.5, 0.0],
            final_tick_scale: 0.25,
            tick_count: 3,
            duration_s: 2.25,
            direction_error_rad: 0.0,
            dv_inertial_km_s: [1.0e-3, 0.0, 0.0],
            dv_mag_km_s: 1.0e-3,
        };
        let mut burn = ActiveRcsBurn::new(plan.clone());
        assert!(burn.active());
        assert_eq!(burn.plan(), &plan);
        assert_eq!(burn.throttles_for_next_tick(), vec![1.0, 0.5, 0.0]);
        burn.advance();
        assert!(burn.active());
        assert_eq!(burn.throttles_for_next_tick(), vec![1.0, 0.5, 0.0]);
        burn.advance();
        assert!(burn.active(), "last tick still pending");
        assert_eq!(burn.throttles_for_next_tick(), vec![0.25, 0.125, 0.0]);
        burn.advance();
        assert!(!burn.active(), "all ticks realized");

        // A single-tick plan scales immediately.
        let mut single = ActiveRcsBurn::new(RcsFiniteBurnPlan {
            tick_count: 1,
            final_tick_scale: 0.4,
            ..plan
        });
        assert_eq!(single.throttles_for_next_tick(), vec![0.4, 0.2, 0.0]);
        single.advance();
        assert!(!single.active());
    }
}
