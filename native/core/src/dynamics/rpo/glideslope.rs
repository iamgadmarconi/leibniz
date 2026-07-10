//! Hablani glideslope guidance (M9): closed-form range profile plus the
//! impulsive/continuous glideslope guidance laws (owned by the
//! rpo-guidance-core package; shapes frozen by the M9 scaffold).
//!
//! # Exponential range profile (Hablani, Tapper, Dabney, JGCD 25(3) 2002)
//!
//! Let `pT` be the arrival point, `p0` the relative position at phase
//! activation, and `u = (p0 - pT) / |p0 - pT|` the unit vector from the
//! arrival point back toward the start. The distance-to-go along the
//! glideslope line is `rho = (p - pT) . u` with `rho0 = |p0 - pT|`. The
//! commanded range rate is affine in range,
//!
//! ```text
//! rho_dot(rho) = a * rho + rho_dot_T,   a = (rho_dot_0 - rho_dot_T) / rho0,
//! ```
//!
//! with `rho_dot_0 < rho_dot_T < 0` (rates NEGATIVE closing, the frozen
//! Hablani sign convention), so `a < 0`. The closed-form solution is
//!
//! ```text
//! rho(t) = rho0 e^(a t) + (rho_dot_T / a)(e^(a t) - 1),
//! T      = (1 / a) ln(rho_dot_T / (a rho0 + rho_dot_T))
//!        = (1 / a) ln(rho_dot_T / rho_dot_0).
//! ```
//!
//! # FROZEN impulse timing
//!
//! Scheduled impulse epochs fire at the FIRST `command` call whose
//! `phase_elapsed_s` is at or after the scheduled time (right-continuous).
//! The impulsive law schedules `N` glide impulses at `t_k = k * T / N`
//! (`k = 0..N-1`) plus a terminal null impulse at `t_N = T`. Each glide leg
//! re-targets from the CURRENT estimated state to the next waypoint
//! `pT + rho(t_(k+1)) * u`, with the leg time of flight quantized to the
//! control-tick grid (arrival at the first tick at or after the closed-form
//! epoch) so waypoints are reached exactly at command ticks.

use super::{
    cw::CwModel,
    guidance::{
        PhaseActivation, TranslationalCommand, TranslationalGuidance, TranslationalGuidanceContext,
    },
};
use crate::{
    math::numerics::math::{add3, dot3, is_finite_vec3, norm3, scale3, sub3},
    runtime::errors::{LeibnizError, LeibnizResult},
};

pub const MAX_GLIDESLOPE_IMPULSES: usize = 10_000;

/// Bounded preparation-work authority for impulsive glideslope guidance.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct GlideslopeImpulseCount(usize);

impl GlideslopeImpulseCount {
    pub fn new(value: usize) -> LeibnizResult<Self> {
        if !(2..=MAX_GLIDESLOPE_IMPULSES).contains(&value) {
            return Err(LeibnizError::validation(format!(
                "impulsive glideslope impulse_count must be in 2..={MAX_GLIDESLOPE_IMPULSES}, got {value}"
            )));
        }
        Ok(Self(value))
    }

    pub const fn get(self) -> usize {
        self.0
    }
}

impl TryFrom<usize> for GlideslopeImpulseCount {
    type Error = LeibnizError;

    fn try_from(value: usize) -> Result<Self, Self::Error> {
        Self::new(value)
    }
}

/// Minimum activation distance-to-go (km) for a glideslope to be
/// well-defined; below this the glideslope line direction is degenerate.
pub(crate) const MIN_GLIDESLOPE_RANGE_KM: f64 = 1e-9;

/// Fixed lateral-damping gain of the continuous glideslope law (1/s): the
/// velocity setpoint adds `-LATERAL_GAIN_PER_S * lateral` to drive the
/// off-line position error to zero (documented internal constant; the
/// frozen M9 config carries no lateral-gain field).
const LATERAL_GAIN_PER_S: f64 = 0.01;

/// Validate a Hablani glideslope rate pair: both rates finite and strictly
/// negative (negative closes), with `rho_dot_0 < rho_dot_T` (the approach
/// decelerates), so the profile coefficient `a` is strictly negative.
pub(crate) fn validate_glideslope_rates(
    rho_dot_0_km_s: f64,
    rho_dot_t_km_s: f64,
) -> LeibnizResult<()> {
    if !rho_dot_0_km_s.is_finite() || !rho_dot_t_km_s.is_finite() {
        return Err(LeibnizError::validation(format!(
            "glideslope requires finite range rates; got rho_dot_0_km_s = \
             {rho_dot_0_km_s}, rho_dot_t_km_s = {rho_dot_t_km_s}"
        )));
    }
    if rho_dot_t_km_s >= 0.0 {
        return Err(LeibnizError::validation(format!(
            "glideslope arrival range rate must be strictly negative (negative \
             closes, Hablani convention); got rho_dot_t_km_s = {rho_dot_t_km_s}"
        )));
    }
    if rho_dot_0_km_s >= rho_dot_t_km_s {
        return Err(LeibnizError::validation(format!(
            "glideslope requires rho_dot_0 < rho_dot_T < 0 (the approach \
             decelerates as range closes); got rho_dot_0_km_s = {rho_dot_0_km_s}, \
             rho_dot_t_km_s = {rho_dot_t_km_s}"
        )));
    }
    Ok(())
}

/// Glideslope line geometry shared by the impulsive and continuous laws:
/// unit vector `u` from the arrival point back toward the activation
/// position, initial distance-to-go `rho0`, and profile coefficient `a`.
fn glideslope_geometry(
    activation: &PhaseActivation,
    target_lvlh_km: [f64; 3],
    rho_dot_0_km_s: f64,
    rho_dot_t_km_s: f64,
) -> LeibnizResult<([f64; 3], f64, f64)> {
    if !is_finite_vec3(target_lvlh_km) {
        return Err(LeibnizError::validation(format!(
            "glideslope requires a finite arrival point; got target_lvlh_km = \
             {target_lvlh_km:?}"
        )));
    }
    let p0 = [
        activation.state_lvlh_at_activation[0],
        activation.state_lvlh_at_activation[1],
        activation.state_lvlh_at_activation[2],
    ];
    if !is_finite_vec3(p0) {
        return Err(LeibnizError::validation(format!(
            "glideslope requires a finite activation position; got {p0:?}"
        )));
    }
    let offset = sub3(p0, target_lvlh_km);
    let rho0 = norm3(offset);
    if rho0 < MIN_GLIDESLOPE_RANGE_KM {
        return Err(LeibnizError::validation(format!(
            "glideslope requires the activation position to be at least \
             {MIN_GLIDESLOPE_RANGE_KM} km from the arrival point; got rho0 = {rho0} km"
        )));
    }
    let u = scale3(offset, 1.0 / rho0);
    let a = (rho_dot_0_km_s - rho_dot_t_km_s) / rho0;
    Ok((u, rho0, a))
}

/// Glideslope range at time `t` along the Hablani exponential profile:
/// `rho(t) = rho_0 e^(a t) + (rho_dot_T / a)(e^(a t) - 1)` with
/// `a = (rho_dot_0 - rho_dot_T) / rho_0`.
///
/// Ranges km, rates km/s (negative closes), time s. Assumes inputs already
/// validated by [`glideslope_duration`] (finite `rho_0 > 0`, rates strictly
/// negative with `rho_dot_0 < rho_dot_T`); degenerate inputs propagate as
/// NaN. The equal-rates limit `a == 0` degrades to the linear profile
/// `rho_0 + rho_dot_T t`.
pub fn glideslope_range_at(
    rho0_km: f64,
    rho_dot_0_km_s: f64,
    rho_dot_t_km_s: f64,
    t_s: f64,
) -> f64 {
    let a = (rho_dot_0_km_s - rho_dot_t_km_s) / rho0_km;
    if a == 0.0 {
        return rho0_km + rho_dot_t_km_s * t_s;
    }
    let growth = (a * t_s).exp();
    rho0_km * growth + (rho_dot_t_km_s / a) * (growth - 1.0)
}

/// Total glideslope duration from range `rho_0` down to arrival (range 0)
/// for the Hablani profile; rejects non-closing or degenerate rate pairs.
///
/// Ranges km, rates km/s (negative closes); returns seconds:
/// `T = (1 / a) ln(rho_dot_T / rho_dot_0)` with
/// `a = (rho_dot_0 - rho_dot_T) / rho_0 < 0`.
pub fn glideslope_duration(
    rho0_km: f64,
    rho_dot_0_km_s: f64,
    rho_dot_t_km_s: f64,
) -> LeibnizResult<f64> {
    if !rho0_km.is_finite() || rho0_km <= 0.0 {
        return Err(LeibnizError::validation(format!(
            "glideslope duration requires a finite positive initial range; \
             got rho0_km = {rho0_km}"
        )));
    }
    validate_glideslope_rates(rho_dot_0_km_s, rho_dot_t_km_s)?;
    let a = (rho_dot_0_km_s - rho_dot_t_km_s) / rho0_km;
    if !a.is_finite() || a >= 0.0 {
        return Err(LeibnizError::validation(format!(
            "glideslope duration requires a strictly negative finite profile \
             coefficient; got a = {a} 1/s"
        )));
    }
    Ok((rho_dot_t_km_s / rho_dot_0_km_s).ln() / a)
}

/// First control tick at or after `epoch_s` on the `dt_s` tick grid
/// anchored at phase-elapsed zero (FROZEN right-continuous impulse timing).
fn quantize_to_tick(epoch_s: f64, dt_s: f64) -> f64 {
    (epoch_s / dt_s).ceil() * dt_s
}

/// Hablani multi-impulse glideslope guidance law. Internal representation
/// is owned by the rpo-guidance-core package.
pub struct GlideslopeImpulsiveGuidance {
    /// CW model the impulse plan is built against.
    cw: CwModel,
    /// Approach destination in target LVLH, km.
    target_lvlh_km: [f64; 3],
    /// Initial range rate, km/s (negative closes).
    rho_dot_0_km_s: f64,
    /// Arrival range rate, km/s (negative closes).
    rho_dot_t_km_s: f64,
    /// Number of impulses along the glideslope (at least 2).
    impulse_count: GlideslopeImpulseCount,
    /// Unit vector from the arrival point back toward the start.
    line_unit: [f64; 3],
    /// Initial distance-to-go at activation, km.
    rho0_km: f64,
    /// Total glideslope duration, s.
    duration_s: f64,
    /// Leg time `T / N`, s.
    leg_time_s: f64,
    /// Index of the next glide impulse (`impulse_count` = terminal due).
    next_impulse: usize,
    /// True once the terminal null impulse has fired.
    complete: bool,
}

impl GlideslopeImpulsiveGuidance {
    /// New impulsive glideslope anchored at the phase activation snapshot.
    ///
    /// Rejects non-finite geometry, rate pairs violating
    /// `rho_dot_0 < rho_dot_T < 0`, fewer than 2 impulses, non-positive
    /// control ticks, activation positions within
    /// [`MIN_GLIDESLOPE_RANGE_KM`] of the arrival point, and any
    /// QUANTIZED leg TOF the CW two-impulse solver would reject
    /// (singular-TOF windows AND the short-TOF conditioning floor).
    ///
    /// The runtime never solves over the ideal leg time `T / N`: firing
    /// and arrival epochs both quantize to the `control_dt_s` tick grid
    /// (frozen right-continuous timing), so the actual per-leg TOFs range
    /// over the tick-quantized values (with the one-tick fallback when a
    /// leg collapses inside a single tick). Probing exactly those TOFs at
    /// construction keeps a runtime CW rejection from killing the run
    /// mid-approach.
    pub fn new(
        cw: &CwModel,
        activation: &PhaseActivation,
        target_lvlh_km: [f64; 3],
        rho_dot_0_km_s: f64,
        rho_dot_t_km_s: f64,
        impulse_count: GlideslopeImpulseCount,
        control_dt_s: f64,
    ) -> LeibnizResult<Self> {
        let impulse_count = impulse_count.get();
        if !control_dt_s.is_finite() || control_dt_s <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "impulsive glideslope requires a finite positive control tick; \
                 got control_dt_s = {control_dt_s}"
            )));
        }
        let (line_unit, rho0_km, _a) =
            glideslope_geometry(activation, target_lvlh_km, rho_dot_0_km_s, rho_dot_t_km_s)?;
        let duration_s = glideslope_duration(rho0_km, rho_dot_0_km_s, rho_dot_t_km_s)?;
        let leg_time_s = duration_s / impulse_count as f64;
        // Probe the ACTUAL tick-quantized leg TOFs the runtime will solve
        // (firing tick = first tick at or after k * leg_time, arrival tick
        // = first tick at or after (k + 1) * leg_time, one-tick fallback
        // when the two coincide), surfacing the CW model's own validation
        // error with the offending leg named. Distinct TOFs only: the
        // quantized legs take at most a few values.
        let mut probed_tofs: Vec<f64> = Vec::new();
        for leg in 0..impulse_count {
            let fire_s = quantize_to_tick(leg as f64 * leg_time_s, control_dt_s);
            let mut arrival_s = quantize_to_tick((leg + 1) as f64 * leg_time_s, control_dt_s);
            if arrival_s <= fire_s {
                arrival_s = fire_s + control_dt_s;
            }
            let tof_s = arrival_s - fire_s;
            if probed_tofs.iter().any(|probed| *probed == tof_s) {
                continue;
            }
            cw.solve_two_impulse([1.0, 0.0, 0.0], [0.0; 3], [0.0; 3], [0.0; 3], tof_s)
                .map_err(|e| {
                    LeibnizError::validation(format!(
                        "impulsive glideslope leg {leg} solves over the \
                         tick-quantized time of flight {tof_s} s (ideal leg \
                         time {leg_time_s} s on the control_dt_s = \
                         {control_dt_s} s grid): {e}",
                    ))
                })?;
            probed_tofs.push(tof_s);
        }
        Ok(Self {
            cw: *cw,
            target_lvlh_km,
            rho_dot_0_km_s,
            rho_dot_t_km_s,
            impulse_count: GlideslopeImpulseCount::new(impulse_count)?,
            line_unit,
            rho0_km,
            duration_s,
            leg_time_s,
            next_impulse: 0,
            complete: false,
        })
    }
}

impl TranslationalGuidance for GlideslopeImpulsiveGuidance {
    fn mode_id(&self) -> &'static str {
        "glideslope_impulsive"
    }

    fn command(
        &mut self,
        ctx: &TranslationalGuidanceContext<'_>,
    ) -> LeibnizResult<TranslationalCommand> {
        if self.complete {
            return Ok(TranslationalCommand::Coast);
        }
        let t = ctx.phase_elapsed_s;
        let dt = ctx.control_dt_s;
        if !t.is_finite() || t < 0.0 {
            return Err(LeibnizError::validation(format!(
                "impulsive glideslope requires a finite non-negative phase time; \
                 got phase_elapsed_s = {t}"
            )));
        }
        if !dt.is_finite() || dt <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "impulsive glideslope requires a finite positive control tick; \
                 got control_dt_s = {dt}"
            )));
        }
        let position = ctx.relative.position_lvlh_km;
        let velocity = ctx.relative.velocity_lvlh_km_s;

        if self.next_impulse >= self.impulse_count.get() {
            // Terminal null impulse at the first tick at or after T (the
            // same tick the last glide leg targeted its arrival at).
            if t >= self.duration_s {
                self.complete = true;
                return Ok(TranslationalCommand::Impulse {
                    dv_lvlh_km_s: scale3(velocity, -1.0),
                });
            }
            return Ok(TranslationalCommand::Coast);
        }

        let due_s = self.next_impulse as f64 * self.leg_time_s;
        if t < due_s {
            return Ok(TranslationalCommand::Coast);
        }

        // Glide impulse k: re-target from the current (pre-burn navigation)
        // state to the next closed-form waypoint, arriving at the first
        // control tick at or after the next scheduled epoch.
        let epoch_next = (self.next_impulse + 1) as f64 * self.leg_time_s;
        let mut arrival_s = quantize_to_tick(epoch_next, dt);
        if arrival_s <= t {
            arrival_s = t + dt;
        }
        let tof_s = arrival_s - t;
        let rho_next = glideslope_range_at(
            self.rho0_km,
            self.rho_dot_0_km_s,
            self.rho_dot_t_km_s,
            epoch_next,
        )
        .max(0.0);
        let waypoint = add3(self.target_lvlh_km, scale3(self.line_unit, rho_next));
        let solution = self
            .cw
            .solve_two_impulse(position, velocity, waypoint, [0.0; 3], tof_s)?;
        self.next_impulse += 1;
        Ok(TranslationalCommand::Impulse {
            dv_lvlh_km_s: solution.dv1_lvlh_km_s,
        })
    }
}

/// Continuous (velocity-setpoint) glideslope guidance law. Internal
/// representation is owned by the rpo-guidance-core package.
///
/// Before the arrival plane the commanded rate follows the affine Hablani
/// profile along the glideslope line plus lateral damping; AT or PAST the
/// arrival plane the law damps the full position error back toward the
/// arrival point ([`LATERAL_GAIN_PER_S`]), so the commanded equilibrium
/// is the arrival point itself (never a standoff past it) and the
/// setpoint decays to zero on station.
pub struct GlideslopeContinuousGuidance {
    /// Approach destination in target LVLH, km.
    target_lvlh_km: [f64; 3],
    /// Arrival range rate, km/s (negative closes).
    rho_dot_t_km_s: f64,
    /// Unit vector from the arrival point back toward the start.
    line_unit: [f64; 3],
    /// Profile coefficient `a = (rho_dot_0 - rho_dot_T) / rho0`, 1/s.
    coefficient_per_s: f64,
}

impl GlideslopeContinuousGuidance {
    /// New continuous glideslope anchored at the phase activation snapshot.
    ///
    /// Rejects non-finite geometry, rate pairs violating
    /// `rho_dot_0 < rho_dot_T < 0`, and activation positions within
    /// [`MIN_GLIDESLOPE_RANGE_KM`] of the arrival point.
    pub fn new(
        activation: &PhaseActivation,
        target_lvlh_km: [f64; 3],
        rho_dot_0_km_s: f64,
        rho_dot_t_km_s: f64,
    ) -> LeibnizResult<Self> {
        let (line_unit, _rho0, coefficient_per_s) =
            glideslope_geometry(activation, target_lvlh_km, rho_dot_0_km_s, rho_dot_t_km_s)?;
        Ok(Self {
            target_lvlh_km,
            rho_dot_t_km_s,
            line_unit,
            coefficient_per_s,
        })
    }
}

impl TranslationalGuidance for GlideslopeContinuousGuidance {
    fn mode_id(&self) -> &'static str {
        "glideslope_continuous"
    }

    fn command(
        &mut self,
        ctx: &TranslationalGuidanceContext<'_>,
    ) -> LeibnizResult<TranslationalCommand> {
        let offset = sub3(ctx.relative.position_lvlh_km, self.target_lvlh_km);
        if !is_finite_vec3(offset) {
            return Err(LeibnizError::validation(format!(
                "continuous glideslope requires a finite relative position; \
                 got position_lvlh_km = {:?}",
                ctx.relative.position_lvlh_km
            )));
        }
        let rho_now = dot3(offset, self.line_unit);
        if rho_now <= 0.0 {
            // AT or PAST the arrival plane: stop commanding the (closing)
            // arrival rate and damp the FULL position error back toward
            // the arrival point instead, so the commanded equilibrium is
            // the arrival point itself — never a standoff on the target
            // side of it (continuing to command `rho_dot_T` here would
            // balance the damping at |rho_dot_T| / gain PAST the arrival
            // point, a corridor hazard, with station-keeping burns
            // forever).
            return Ok(TranslationalCommand::VelocitySetpoint {
                v_lvlh_km_s: scale3(offset, -LATERAL_GAIN_PER_S),
            });
        }
        let lateral = sub3(offset, scale3(self.line_unit, rho_now));
        let along_rate = self.coefficient_per_s * rho_now + self.rho_dot_t_km_s;
        let setpoint = sub3(
            scale3(self.line_unit, along_rate),
            scale3(lateral, LATERAL_GAIN_PER_S),
        );
        Ok(TranslationalCommand::VelocitySetpoint {
            v_lvlh_km_s: setpoint,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn glideslope_guidance_does_not_retain_dead_activation_state() {
        let source = include_str!("glideslope.rs");
        let production = source.split("#[cfg(test)]").next().unwrap_or(source);
        let continuous = production
            .split("pub struct GlideslopeContinuousGuidance")
            .nth(1)
            .and_then(|tail| tail.split("impl GlideslopeContinuousGuidance").next())
            .expect("continuous glideslope struct should remain present");

        assert!(!production.contains("activation: PhaseActivation"));
        assert!(!production.contains("let _ = &self.activation"));
        assert!(!production.contains("let _ = (&self.activation"));
        assert!(!continuous.contains("rho_dot_0_km_s: f64"));
    }

    #[test]
    fn glideslope_impulse_count_bounds_preparation_work() {
        assert!(GlideslopeImpulseCount::new(1).is_err());
        assert_eq!(
            GlideslopeImpulseCount::new(MAX_GLIDESLOPE_IMPULSES)
                .expect("documented maximum should validate")
                .get(),
            MAX_GLIDESLOPE_IMPULSES
        );
        assert!(GlideslopeImpulseCount::new(MAX_GLIDESLOPE_IMPULSES + 1).is_err());
        assert!(GlideslopeImpulseCount::new(usize::MAX).is_err());
    }

    #[test]
    fn duration_matches_hand_formula() {
        let rho0: f64 = 1.9;
        let rho_dot_0: f64 = -2e-3;
        let rho_dot_t: f64 = -1e-4;
        let a = (rho_dot_0 - rho_dot_t) / rho0;
        let expected = (rho_dot_t / rho_dot_0).ln() / a;
        let duration = glideslope_duration(rho0, rho_dot_0, rho_dot_t).expect("duration");
        assert!(((duration - expected) / expected).abs() < 1e-15);
        // Boundary values of the closed-form range profile.
        assert!((glideslope_range_at(rho0, rho_dot_0, rho_dot_t, 0.0) - rho0).abs() < 1e-15);
        assert!(glideslope_range_at(rho0, rho_dot_0, rho_dot_t, duration).abs() < 1e-12);
    }

    #[test]
    fn range_profile_rate_is_affine_in_range() {
        // Finite-difference check: d(rho)/dt == a * rho + rho_dot_T.
        let rho0 = 2.5;
        let rho_dot_0 = -3e-3;
        let rho_dot_t = -2e-4;
        let a = (rho_dot_0 - rho_dot_t) / rho0;
        let t = 500.0;
        let h = 1e-3;
        let rho = glideslope_range_at(rho0, rho_dot_0, rho_dot_t, t);
        let numeric_rate = (glideslope_range_at(rho0, rho_dot_0, rho_dot_t, t + h)
            - glideslope_range_at(rho0, rho_dot_0, rho_dot_t, t - h))
            / (2.0 * h);
        assert!((numeric_rate - (a * rho + rho_dot_t)).abs() < 1e-10);
    }

    #[test]
    fn duration_rejects_degenerate_inputs() {
        use crate::runtime::errors::LeibnizError;
        // Non-closing arrival rate.
        assert!(matches!(
            glideslope_duration(1.9, -2e-3, 0.0),
            Err(LeibnizError::Validation(_))
        ));
        assert!(matches!(
            glideslope_duration(1.9, -2e-3, 1e-4),
            Err(LeibnizError::Validation(_))
        ));
        // Initial rate not faster than arrival rate (a >= 0).
        assert!(matches!(
            glideslope_duration(1.9, -1e-4, -2e-3),
            Err(LeibnizError::Validation(_))
        ));
        assert!(matches!(
            glideslope_duration(1.9, -1e-3, -1e-3),
            Err(LeibnizError::Validation(_))
        ));
        // Degenerate range and non-finite values.
        assert!(matches!(
            glideslope_duration(0.0, -2e-3, -1e-4),
            Err(LeibnizError::Validation(_))
        ));
        assert!(matches!(
            glideslope_duration(f64::NAN, -2e-3, -1e-4),
            Err(LeibnizError::Validation(_))
        ));
        assert!(matches!(
            glideslope_duration(1.9, f64::NAN, -1e-4),
            Err(LeibnizError::Validation(_))
        ));
    }
}
