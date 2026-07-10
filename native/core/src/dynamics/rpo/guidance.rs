//! RPO translational guidance layer (M9): per-tick translational commands
//! in the target LVLH frame (owned by the rpo-guidance-core package;
//! shapes frozen by the M9 scaffold).
//!
//! # FROZEN Conventions
//!
//! - Target-centered RSW/LVLH frame from `LocalOrbitalBasis::rsw` (rows R
//!   radial, S along-track, W cross-track); relative order
//!   `[x, y, z, vx, vy, vz]` in km and km/s.
//! - Impulses are applied at tick boundaries, right-continuously: a
//!   scheduled impulse fires at the FIRST `command` call whose
//!   `phase_elapsed_s` is at or after the scheduled time.
//! - CW ([`CwModel`]) is a guidance/planning model ONLY; truth is always
//!   full nonlinear propagation.
//! - Glideslope/approach rates are NEGATIVE closing (Hablani convention).

use super::{
    cw::CwModel,
    glideslope::{
        GlideslopeContinuousGuidance, GlideslopeImpulseCount, GlideslopeImpulsiveGuidance,
        validate_glideslope_rates,
    },
    profiles::ApproachProfile,
    relative::RelativeState,
};
use crate::{
    math::numerics::math::{is_finite_vec3, norm3, normalize3, scale3, sub3},
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Minimum range (km) below which the profiled approach commands a zero
/// velocity setpoint instead of a line-of-sight pursuit direction.
const MIN_PURSUIT_RANGE_KM: f64 = 1e-9;

/// Tolerance on the retreat direction unit norm.
const UNIT_DIRECTION_TOL: f64 = 1e-6;

/// Per-tick translational guidance command (target LVLH frame; km, km/s).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum TranslationalCommand {
    /// No translational actuation this tick.
    Coast,
    /// Instantaneous delta-v in target-LVLH axes, km/s — applied at the
    /// tick boundary, right-continuously (FROZEN); rotated LVLH-to-inertial
    /// via the inverse of `LocalOrbitalBasis::rsw`.
    Impulse {
        /// Delta-v in target LVLH axes, km/s.
        dv_lvlh_km_s: [f64; 3],
    },
    /// Desired relative velocity setpoint in target-LVLH axes, km/s
    /// (continuous/profiled modes; realized as a per-tick corrective
    /// impulse in M9).
    VelocitySetpoint {
        /// Desired relative velocity in target LVLH axes, km/s.
        v_lvlh_km_s: [f64; 3],
    },
}

/// Per-tick translational guidance evaluation context.
#[derive(Debug, Clone)]
pub struct TranslationalGuidanceContext<'a> {
    /// Tick time, seconds.
    pub t_s: f64,
    /// Time elapsed since the active phase activated, seconds.
    pub phase_elapsed_s: f64,
    /// Control tick length, seconds.
    pub control_dt_s: f64,
    /// Estimated chaser relative state (target LVLH; produced by the
    /// relative-navigation stage BEFORE the burn is planned — FROZEN
    /// pre-burn relative-navigation estimates).
    pub relative: &'a RelativeState,
}

/// Translational guidance mode seam (Strategy, mirrors
/// `crate::adcs::guidance::AttitudeGuidance`).
pub trait TranslationalGuidance: Send {
    /// Stable mode identifier.
    fn mode_id(&self) -> &'static str;

    /// Evaluate the translational command for the given context.
    ///
    /// Implementations fail explicitly with a validation error on
    /// degenerate input; they never silently coast on broken state.
    fn command(
        &mut self,
        ctx: &TranslationalGuidanceContext<'_>,
    ) -> LeibnizResult<TranslationalCommand>;
}

/// Snapshot captured when a phase activates: guidance laws plan from the
/// relative state AT activation (transfer/glideslope waypoint anchoring).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PhaseActivation {
    /// Phase activation time, seconds.
    pub t_activation_s: f64,
    /// Relative LVLH state at activation, frozen order
    /// `[x, y, z, vx, vy, vz]`, km and km/s.
    pub state_lvlh_at_activation: [f64; 6],
}

/// Declarative translational guidance configuration (frozen inter-package
/// contract; mirrors [`crate::adcs::guidance::GuidanceModeConfig`]).
///
/// Positions/ranges km, rates km/s, times s (frozen translational-km
/// convention). Glideslope rates follow the Hablani sign convention:
/// negative range rate closes on the target.
#[derive(Debug, Clone, PartialEq)]
pub enum TranslationalGuidanceConfig {
    /// No translational actuation.
    Coast,
    /// Station-keep at a fixed LVLH hold point with periodic corrective
    /// impulses.
    HoldPoint {
        /// Hold position in target LVLH, km.
        position_lvlh_km: [f64; 3],
        /// Interval between station-keeping correction impulses, s.
        correction_period_s: f64,
    },
    /// CW two-impulse transfer from the activation state to a hold point.
    TransferToHold {
        /// Transfer destination in target LVLH, km.
        target_lvlh_km: [f64; 3],
        /// Transfer time of flight, s.
        transfer_time_s: f64,
        /// Re-target with a mid-course correction impulse at half the
        /// time of flight.
        midcourse_correction: bool,
    },
    /// Hablani multi-impulse glideslope approach to a target point.
    GlideslopeImpulsive {
        /// Approach destination in target LVLH, km.
        target_lvlh_km: [f64; 3],
        /// Initial range rate, km/s (negative closes).
        rho_dot_0_km_s: f64,
        /// Arrival range rate, km/s (negative closes).
        rho_dot_t_km_s: f64,
        /// Number of impulses along the glideslope (at least 2).
        impulse_count: GlideslopeImpulseCount,
    },
    /// Continuous (velocity-setpoint) glideslope approach.
    GlideslopeContinuous {
        /// Approach destination in target LVLH, km.
        target_lvlh_km: [f64; 3],
        /// Initial range rate, km/s (negative closes).
        rho_dot_0_km_s: f64,
        /// Arrival range rate, km/s (negative closes).
        rho_dot_t_km_s: f64,
    },
    /// Corridor approach following a piecewise closing-rate-vs-range
    /// profile ([`super::profiles::ApproachProfile`], ISS/Gates-style).
    ProfiledApproach {
        /// Approach destination in target LVLH, km.
        target_lvlh_km: [f64; 3],
        /// Profile knots `(range_km, closing_rate_km_s)`, strictly
        /// decreasing in range.
        knots: Vec<(f64, f64)>,
    },
    /// Football/safety-ellipse fly-around of the target.
    FlyAround {
        /// Along-track semi-axis of the 2x1 CW football ellipse, km.
        amplitude_km: f64,
    },
    /// Open-loop retreat along a fixed LVLH direction.
    Retreat {
        /// Retreat direction in target LVLH (unit).
        direction_lvlh: [f64; 3],
        /// Retreat rate, km/s (positive opens).
        rate_km_s: f64,
    },
}

/// Require a finite 3-vector, with the offending label in the error.
fn require_finite_vec3(label: &str, value: [f64; 3]) -> LeibnizResult<()> {
    if !is_finite_vec3(value) {
        return Err(LeibnizError::validation(format!(
            "translational guidance requires finite {label}; got {value:?}"
        )));
    }
    Ok(())
}

/// Require a finite strictly positive scalar, with the label in the error.
fn require_positive(label: &str, value: f64) -> LeibnizResult<()> {
    if !value.is_finite() || value <= 0.0 {
        return Err(LeibnizError::validation(format!(
            "translational guidance requires a finite positive {label}; got {value}"
        )));
    }
    Ok(())
}

impl TranslationalGuidanceConfig {
    /// Number of variable-size profile knots retained by this guidance mode.
    pub const fn profile_point_count(&self) -> usize {
        match self {
            Self::ProfiledApproach { knots, .. } => knots.len(),
            _ => 0,
        }
    }

    /// Structural validation of the mode configuration.
    ///
    /// Checks everything that does not require the CW model or the
    /// phase-activation snapshot (finiteness, positivity, rate ordering,
    /// knot structure); [`TranslationalGuidanceRegistry::build`] re-runs
    /// these checks and adds the CW-dependent ones (singular-TOF probes,
    /// activation-geometry checks).
    pub fn validate(&self) -> LeibnizResult<()> {
        match self {
            TranslationalGuidanceConfig::Coast => Ok(()),
            TranslationalGuidanceConfig::HoldPoint {
                position_lvlh_km,
                correction_period_s,
            } => {
                require_finite_vec3("hold position", *position_lvlh_km)?;
                require_positive("correction period", *correction_period_s)
            }
            TranslationalGuidanceConfig::TransferToHold {
                target_lvlh_km,
                transfer_time_s,
                midcourse_correction: _,
            } => {
                require_finite_vec3("transfer destination", *target_lvlh_km)?;
                require_positive("transfer time of flight", *transfer_time_s)
            }
            TranslationalGuidanceConfig::GlideslopeImpulsive {
                target_lvlh_km,
                rho_dot_0_km_s,
                rho_dot_t_km_s,
                impulse_count: _,
            } => {
                require_finite_vec3("glideslope arrival point", *target_lvlh_km)?;
                validate_glideslope_rates(*rho_dot_0_km_s, *rho_dot_t_km_s)?;
                Ok(())
            }
            TranslationalGuidanceConfig::GlideslopeContinuous {
                target_lvlh_km,
                rho_dot_0_km_s,
                rho_dot_t_km_s,
            } => {
                require_finite_vec3("glideslope arrival point", *target_lvlh_km)?;
                validate_glideslope_rates(*rho_dot_0_km_s, *rho_dot_t_km_s)
            }
            TranslationalGuidanceConfig::ProfiledApproach {
                target_lvlh_km,
                knots,
            } => {
                require_finite_vec3("approach destination", *target_lvlh_km)?;
                ApproachProfile::new(knots.clone()).map(drop)
            }
            TranslationalGuidanceConfig::FlyAround { amplitude_km } => {
                require_positive("fly-around along-track amplitude", *amplitude_km)
            }
            TranslationalGuidanceConfig::Retreat {
                direction_lvlh,
                rate_km_s,
            } => {
                require_finite_vec3("retreat direction", *direction_lvlh)?;
                let norm = norm3(*direction_lvlh);
                if (norm - 1.0).abs() > UNIT_DIRECTION_TOL {
                    return Err(LeibnizError::validation(format!(
                        "retreat direction must be a unit vector within \
                         {UNIT_DIRECTION_TOL}; got |direction_lvlh| = {norm}"
                    )));
                }
                require_positive("retreat rate", *rate_km_s)
            }
        }
    }
}

/// Closed-set translational guidance registry: config in, boxed mode out
/// (mirrors `GuidanceModeRegistry` / `build_torque_models`).
pub struct TranslationalGuidanceRegistry;

impl TranslationalGuidanceRegistry {
    /// Build the translational guidance law for a validated configuration,
    /// planning from the CW model, the phase-activation snapshot, and the
    /// control tick length `control_dt_s` (impulse epochs quantize to the
    /// control-tick grid, so the tick-aware laws probe their ACTUAL
    /// quantized runtime TOFs at construction — a TOF the CW solver would
    /// reject mid-run is rejected here instead).
    ///
    /// Compile-checked match with no wildcard arm: a new
    /// [`TranslationalGuidanceConfig`] variant must not compile until it
    /// gets an arm.
    pub fn build(
        config: &TranslationalGuidanceConfig,
        cw: &CwModel,
        activation: &PhaseActivation,
        control_dt_s: f64,
    ) -> LeibnizResult<Box<dyn TranslationalGuidance>> {
        require_positive("control tick length", control_dt_s)?;
        match config {
            TranslationalGuidanceConfig::Coast => Ok(Box::new(CoastGuidance)),
            TranslationalGuidanceConfig::HoldPoint {
                position_lvlh_km,
                correction_period_s,
            } => Ok(Box::new(HoldPointGuidance::new(
                cw,
                *position_lvlh_km,
                *correction_period_s,
            )?)),
            TranslationalGuidanceConfig::TransferToHold {
                target_lvlh_km,
                transfer_time_s,
                midcourse_correction,
            } => Ok(Box::new(TransferToHoldGuidance::new(
                cw,
                *target_lvlh_km,
                *transfer_time_s,
                *midcourse_correction,
                control_dt_s,
            )?)),
            TranslationalGuidanceConfig::GlideslopeImpulsive {
                target_lvlh_km,
                rho_dot_0_km_s,
                rho_dot_t_km_s,
                impulse_count,
            } => Ok(Box::new(GlideslopeImpulsiveGuidance::new(
                cw,
                activation,
                *target_lvlh_km,
                *rho_dot_0_km_s,
                *rho_dot_t_km_s,
                *impulse_count,
                control_dt_s,
            )?)),
            TranslationalGuidanceConfig::GlideslopeContinuous {
                target_lvlh_km,
                rho_dot_0_km_s,
                rho_dot_t_km_s,
            } => Ok(Box::new(GlideslopeContinuousGuidance::new(
                activation,
                *target_lvlh_km,
                *rho_dot_0_km_s,
                *rho_dot_t_km_s,
            )?)),
            TranslationalGuidanceConfig::ProfiledApproach {
                target_lvlh_km,
                knots,
            } => Ok(Box::new(ProfiledApproachGuidance::new(
                *target_lvlh_km,
                ApproachProfile::new(knots.clone())?,
            )?)),
            TranslationalGuidanceConfig::FlyAround { amplitude_km } => Ok(Box::new(
                FlyAroundGuidance::new(cw, activation, *amplitude_km)?,
            )),
            TranslationalGuidanceConfig::Retreat {
                direction_lvlh,
                rate_km_s,
            } => Ok(Box::new(RetreatGuidance::new(*direction_lvlh, *rate_km_s)?)),
        }
    }
}

/// No-actuation guidance: always [`TranslationalCommand::Coast`].
pub struct CoastGuidance;

impl TranslationalGuidance for CoastGuidance {
    fn mode_id(&self) -> &'static str {
        "coast"
    }

    fn command(
        &mut self,
        _ctx: &TranslationalGuidanceContext<'_>,
    ) -> LeibnizResult<TranslationalCommand> {
        Ok(TranslationalCommand::Coast)
    }
}

/// Hold-point station-keeping: every `correction_period_s` (first tick at
/// or after each scheduled epoch, FROZEN right-continuous timing), solve a
/// CW two-impulse return from the current estimated state to the hold
/// point at rest over one correction period and apply the departure
/// impulse. An exactly zero correction (the hold point is a CW
/// equilibrium and the chaser sits on it at rest) coasts instead, so
/// equilibrium holds spend no delta-v.
pub struct HoldPointGuidance {
    /// CW model corrections are planned against.
    cw: CwModel,
    /// Hold position in target LVLH, km.
    position_lvlh_km: [f64; 3],
    /// Interval between correction impulses, s.
    correction_period_s: f64,
    /// Next scheduled correction epoch (phase-elapsed seconds).
    next_correction_s: f64,
}

impl HoldPointGuidance {
    /// New hold-point law about `position_lvlh_km`.
    ///
    /// Rejects non-finite positions, non-positive correction periods, and
    /// correction periods inside the CW singular-TOF windows (the
    /// [`CwModel`] two-impulse validation error is surfaced directly).
    pub fn new(
        cw: &CwModel,
        position_lvlh_km: [f64; 3],
        correction_period_s: f64,
    ) -> LeibnizResult<Self> {
        require_finite_vec3("hold position", position_lvlh_km)?;
        require_positive("correction period", correction_period_s)?;
        // Probe a unit-offset solve over one correction period so singular
        // periods are rejected at construction, not on the first tick.
        cw.solve_two_impulse(
            [1.0, 0.0, 0.0],
            [0.0; 3],
            [0.0; 3],
            [0.0; 3],
            correction_period_s,
        )?;
        Ok(Self {
            cw: *cw,
            position_lvlh_km,
            correction_period_s,
            next_correction_s: 0.0,
        })
    }
}

impl TranslationalGuidance for HoldPointGuidance {
    fn mode_id(&self) -> &'static str {
        "hold_point"
    }

    fn command(
        &mut self,
        ctx: &TranslationalGuidanceContext<'_>,
    ) -> LeibnizResult<TranslationalCommand> {
        let t = ctx.phase_elapsed_s;
        if !t.is_finite() || t < 0.0 {
            return Err(LeibnizError::validation(format!(
                "hold-point guidance requires a finite non-negative phase time; \
                 got phase_elapsed_s = {t}"
            )));
        }
        if t < self.next_correction_s {
            return Ok(TranslationalCommand::Coast);
        }
        self.next_correction_s += self.correction_period_s;
        let solution = self.cw.solve_two_impulse(
            ctx.relative.position_lvlh_km,
            ctx.relative.velocity_lvlh_km_s,
            self.position_lvlh_km,
            [0.0; 3],
            self.correction_period_s,
        )?;
        let dv = solution.dv1_lvlh_km_s;
        if norm3(dv) == 0.0 {
            // Exact equilibrium (e.g. an on-station v-bar hold): no impulse.
            return Ok(TranslationalCommand::Coast);
        }
        Ok(TranslationalCommand::Impulse { dv_lvlh_km_s: dv })
    }
}

/// Transfer stage of [`TransferToHoldGuidance`].
enum TransferStage {
    /// Departure impulse pending (fires at the first tick).
    AwaitDeparture,
    /// Mid-course correction pending (fires at half the time of flight).
    AwaitMidcourse,
    /// Arrival null impulse pending (fires at the time of flight).
    AwaitArrival,
    /// Transfer complete; coast forever.
    Done,
}

/// CW two-impulse transfer to a hold point: departure impulse at the first
/// tick, an optional mid-course re-target at half the time of flight, and
/// an arrival null impulse at the time of flight (all FROZEN
/// first-tick-at-or-after timing). Each burn re-plans from the CURRENT
/// pre-burn navigation estimate over the remaining time of flight.
pub struct TransferToHoldGuidance {
    /// CW model the transfer is planned against.
    cw: CwModel,
    /// Transfer destination in target LVLH, km.
    target_lvlh_km: [f64; 3],
    /// Transfer time of flight, s.
    transfer_time_s: f64,
    /// Mid-course correction enabled.
    midcourse_correction: bool,
    /// Current stage of the transfer state machine.
    stage: TransferStage,
}

impl TransferToHoldGuidance {
    /// New transfer law toward `target_lvlh_km` at rest.
    ///
    /// Rejects non-finite destinations, non-positive times of flight and
    /// control ticks, mid-course schedules with no remaining time of
    /// flight (the mid-course burn fires at the FIRST control tick at or
    /// after half the transfer time, so `transfer_time_s` must exceed
    /// that quantized epoch), and departure or quantized mid-course TOFs
    /// inside the CW singular-TOF windows (the [`CwModel`] two-impulse
    /// validation error is surfaced directly). Probing the ACTUAL
    /// quantized mid-course TOF at construction keeps a runtime CW
    /// rejection from killing the run mid-transfer.
    pub fn new(
        cw: &CwModel,
        target_lvlh_km: [f64; 3],
        transfer_time_s: f64,
        midcourse_correction: bool,
        control_dt_s: f64,
    ) -> LeibnizResult<Self> {
        require_finite_vec3("transfer destination", target_lvlh_km)?;
        require_positive("transfer time of flight", transfer_time_s)?;
        require_positive("control tick length", control_dt_s)?;
        cw.solve_two_impulse(
            [1.0, 0.0, 0.0],
            [0.0; 3],
            [0.0; 3],
            [0.0; 3],
            transfer_time_s,
        )?;
        if midcourse_correction {
            // The mid-course burn fires at the FIRST tick at or after
            // T / 2 (frozen right-continuous timing) and re-targets over
            // the remaining TOF; probe THAT TOF, not the ideal T / 2.
            let fire_s = (0.5 * transfer_time_s / control_dt_s).ceil() * control_dt_s;
            let remaining_s = transfer_time_s - fire_s;
            if remaining_s <= 0.0 {
                return Err(LeibnizError::validation(format!(
                    "transfer-to-hold mid-course correction has no remaining \
                     time of flight: the mid-course burn fires at the first \
                     control tick at or after transfer_time_s / 2 = {} s, \
                     which is t = {fire_s} s on the control_dt_s = \
                     {control_dt_s} s grid, at or past transfer_time_s = \
                     {transfer_time_s} s — disable midcourse_correction or \
                     use transfer_time_s above the control tick",
                    0.5 * transfer_time_s,
                )));
            }
            cw.solve_two_impulse([1.0, 0.0, 0.0], [0.0; 3], [0.0; 3], [0.0; 3], remaining_s)
                .map_err(|e| {
                    LeibnizError::validation(format!(
                        "transfer-to-hold mid-course correction re-targets over \
                         the quantized remaining time of flight {remaining_s} s \
                         (mid-course fires at t = {fire_s} s on the control_dt_s \
                         = {control_dt_s} s grid): {e}",
                    ))
                })?;
        }
        Ok(Self {
            cw: *cw,
            target_lvlh_km,
            transfer_time_s,
            midcourse_correction,
            stage: TransferStage::AwaitDeparture,
        })
    }

    /// Remaining time of flight at phase time `t`, rejected when the
    /// scheduled arrival has already passed (degenerate tick grids).
    fn remaining_tof(&self, t: f64) -> LeibnizResult<f64> {
        let remaining = self.transfer_time_s - t;
        if remaining <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "transfer-to-hold has no remaining time of flight at \
                 phase_elapsed_s = {t} (transfer_time_s = {})",
                self.transfer_time_s
            )));
        }
        Ok(remaining)
    }
}

impl TranslationalGuidance for TransferToHoldGuidance {
    fn mode_id(&self) -> &'static str {
        "transfer_to_hold"
    }

    fn command(
        &mut self,
        ctx: &TranslationalGuidanceContext<'_>,
    ) -> LeibnizResult<TranslationalCommand> {
        let t = ctx.phase_elapsed_s;
        if !t.is_finite() || t < 0.0 {
            return Err(LeibnizError::validation(format!(
                "transfer-to-hold guidance requires a finite non-negative phase \
                 time; got phase_elapsed_s = {t}"
            )));
        }
        let position = ctx.relative.position_lvlh_km;
        let velocity = ctx.relative.velocity_lvlh_km_s;
        match self.stage {
            TransferStage::AwaitDeparture => {
                let solution = self.cw.solve_two_impulse(
                    position,
                    velocity,
                    self.target_lvlh_km,
                    [0.0; 3],
                    self.remaining_tof(t)?,
                )?;
                self.stage = if self.midcourse_correction {
                    TransferStage::AwaitMidcourse
                } else {
                    TransferStage::AwaitArrival
                };
                Ok(TranslationalCommand::Impulse {
                    dv_lvlh_km_s: solution.dv1_lvlh_km_s,
                })
            }
            TransferStage::AwaitMidcourse => {
                if t < 0.5 * self.transfer_time_s {
                    return Ok(TranslationalCommand::Coast);
                }
                let solution = self.cw.solve_two_impulse(
                    position,
                    velocity,
                    self.target_lvlh_km,
                    [0.0; 3],
                    self.remaining_tof(t)?,
                )?;
                self.stage = TransferStage::AwaitArrival;
                Ok(TranslationalCommand::Impulse {
                    dv_lvlh_km_s: solution.dv1_lvlh_km_s,
                })
            }
            TransferStage::AwaitArrival => {
                if t < self.transfer_time_s {
                    return Ok(TranslationalCommand::Coast);
                }
                self.stage = TransferStage::Done;
                Ok(TranslationalCommand::Impulse {
                    dv_lvlh_km_s: scale3(velocity, -1.0),
                })
            }
            TransferStage::Done => Ok(TranslationalCommand::Coast),
        }
    }
}

/// Football/safety-ellipse fly-around: a single injection impulse at the
/// first tick puts the chaser on a drift-free 2x1 CW relative ellipse
/// that ENCLOSES the target, with the configured along-track semi-axis,
/// then coast forever.
///
/// Injection (in-plane CW closed form): with mean motion `n`, current
/// in-plane offsets `x0`, `y0`, and radial semi-axis
/// `A_x = amplitude / 2`, the drift-free condition fixes
/// `vy+ = -2 n x0`; the ellipse size fixes
/// `|vx+| = n sqrt(A_x^2 - x0^2)` with `sign(vx+) = sign(y0)`
/// (deterministic; positive for `y0 = 0`), which pulls the along-track
/// ellipse center `y_c = y0 - 2 vx+ / n` toward the target. The
/// cross-track velocity is left unchanged. A fly-around must fly AROUND
/// the target: geometries whose best achievable `|y_c|` still fails to
/// enclose the target along-track (`|y_c| >= amplitude`) are rejected
/// explicitly, never silently flown offset.
pub struct FlyAroundGuidance {
    /// CW model providing the mean motion.
    cw: CwModel,
    /// Along-track semi-axis of the 2x1 football ellipse, km.
    amplitude_km: f64,
    /// True once the injection impulse has fired.
    injected: bool,
}

/// Drift-free fly-around injection velocities at in-plane offsets
/// `(x0, y0)`: returns `(vx_plus, vy_plus)` km/s, or a validation error
/// when the radial offset exceeds the radial semi-axis or the resulting
/// ellipse would not enclose the target along-track (see
/// [`FlyAroundGuidance`]).
fn fly_around_injection(
    n_rad_s: f64,
    x0_km: f64,
    y0_km: f64,
    amplitude_km: f64,
) -> LeibnizResult<(f64, f64)> {
    let radial_semi_axis = 0.5 * amplitude_km;
    let discriminant = radial_semi_axis * radial_semi_axis - x0_km * x0_km;
    if !x0_km.is_finite() || discriminant < 0.0 {
        return Err(LeibnizError::validation(format!(
            "fly-around requires |radial offset| <= amplitude / 2; \
             got x0 = {x0_km} km, amplitude_km = {amplitude_km}"
        )));
    }
    // Root sign toward the target: y_c = y0 - 2 vx / n, so sign(vx) =
    // sign(y0) minimizes |y_c| (positive root for y0 = 0, deterministic).
    let vx_mag = n_rad_s * discriminant.sqrt();
    let vx_plus = if y0_km < 0.0 { -vx_mag } else { vx_mag };
    let vy_plus = -2.0 * n_rad_s * x0_km;
    // Enclosure: the 2x1 ellipse has along-track semi-axis 2 * A_x =
    // amplitude about the center y_c, so it encircles the target exactly
    // when |y_c| < amplitude. Failing geometry errors explicitly — a
    // fly-around that never encloses the target is a silent hazard.
    let center_y_km = y0_km - 2.0 * vx_plus / n_rad_s;
    if !center_y_km.is_finite() || center_y_km.abs() >= amplitude_km {
        return Err(LeibnizError::validation(format!(
            "fly-around ellipse would not enclose the target: the best \
             achievable along-track center offset is {center_y_km} km with \
             along-track semi-axis amplitude_km = {amplitude_km} (offsets at \
             activation x0 = {x0_km} km, y0 = {y0_km} km require |y0 - \
             2*vx/n| < amplitude_km) — increase amplitude_km or start the \
             fly-around closer to the target",
        )));
    }
    Ok((vx_plus, vy_plus))
}

impl FlyAroundGuidance {
    /// New fly-around law with the given along-track semi-axis.
    ///
    /// Rejects non-positive amplitudes, activation radial offsets that
    /// exceed the radial semi-axis `amplitude / 2` (no real drift-free
    /// injection exists), and activation geometry whose injected ellipse
    /// would not enclose the target along-track (`|y_c| >= amplitude`;
    /// a fly-around must encircle the target, not loop beside it).
    pub fn new(
        cw: &CwModel,
        activation: &PhaseActivation,
        amplitude_km: f64,
    ) -> LeibnizResult<Self> {
        require_positive("fly-around along-track amplitude", amplitude_km)?;
        let x0 = activation.state_lvlh_at_activation[0];
        let y0 = activation.state_lvlh_at_activation[1];
        if !x0.is_finite() || !y0.is_finite() {
            return Err(LeibnizError::validation(format!(
                "fly-around requires finite in-plane activation offsets; got \
                 x0 = {x0} km, y0 = {y0} km"
            )));
        }
        // Reject non-injectable / non-enclosing activation geometry at
        // construction (the injection re-checks against the current
        // navigation estimate at the first tick).
        fly_around_injection(cw.mean_motion_rad_s(), x0, y0, amplitude_km)?;
        Ok(Self {
            cw: *cw,
            amplitude_km,
            injected: false,
        })
    }
}

impl TranslationalGuidance for FlyAroundGuidance {
    fn mode_id(&self) -> &'static str {
        "fly_around"
    }

    fn command(
        &mut self,
        ctx: &TranslationalGuidanceContext<'_>,
    ) -> LeibnizResult<TranslationalCommand> {
        if self.injected {
            return Ok(TranslationalCommand::Coast);
        }
        let position = ctx.relative.position_lvlh_km;
        let velocity = ctx.relative.velocity_lvlh_km_s;
        if !is_finite_vec3(position) || !is_finite_vec3(velocity) {
            return Err(LeibnizError::validation(format!(
                "fly-around injection requires a finite relative state; got \
                 position {position:?}, velocity {velocity:?}"
            )));
        }
        // Drift-free CW condition plus ellipse sizing and the
        // target-enclosure guard (root sign toward the target).
        let (vx_plus, vy_plus) = fly_around_injection(
            self.cw.mean_motion_rad_s(),
            position[0],
            position[1],
            self.amplitude_km,
        )?;
        self.injected = true;
        Ok(TranslationalCommand::Impulse {
            dv_lvlh_km_s: [vx_plus - velocity[0], vy_plus - velocity[1], 0.0],
        })
    }
}

/// Open-loop retreat: command a constant velocity setpoint along a fixed
/// LVLH direction at the configured rate, every tick.
pub struct RetreatGuidance {
    /// Retreat velocity setpoint (direction times rate), km/s.
    setpoint_lvlh_km_s: [f64; 3],
}

impl RetreatGuidance {
    /// New open-loop retreat along `direction_lvlh` (unit vector within
    /// [`UNIT_DIRECTION_TOL`]) at `rate_km_s` (positive opens).
    pub fn new(direction_lvlh: [f64; 3], rate_km_s: f64) -> LeibnizResult<Self> {
        require_finite_vec3("retreat direction", direction_lvlh)?;
        let norm = norm3(direction_lvlh);
        if (norm - 1.0).abs() > UNIT_DIRECTION_TOL {
            return Err(LeibnizError::validation(format!(
                "retreat direction must be a unit vector within \
                 {UNIT_DIRECTION_TOL}; got |direction_lvlh| = {norm}"
            )));
        }
        require_positive("retreat rate", rate_km_s)?;
        let unit = normalize3(direction_lvlh)
            .ok_or_else(|| LeibnizError::validation("retreat direction must be normalizable"))?;
        Ok(Self {
            setpoint_lvlh_km_s: scale3(unit, rate_km_s),
        })
    }
}

impl TranslationalGuidance for RetreatGuidance {
    fn mode_id(&self) -> &'static str {
        "retreat"
    }

    fn command(
        &mut self,
        _ctx: &TranslationalGuidanceContext<'_>,
    ) -> LeibnizResult<TranslationalCommand> {
        Ok(TranslationalCommand::VelocitySetpoint {
            v_lvlh_km_s: self.setpoint_lvlh_km_s,
        })
    }
}

/// Corridor approach: pure pursuit toward the aim point at the profiled
/// closing rate. Each tick, with `d = position - aim` and `range = |d|`,
/// the commanded velocity is `closing_rate_at(range) * d / range`
/// (closing rates are negative, so the setpoint points at the aim point);
/// below [`MIN_PURSUIT_RANGE_KM`] the setpoint is zero.
pub struct ProfiledApproachGuidance {
    /// Approach destination in target LVLH, km.
    target_lvlh_km: [f64; 3],
    /// Closing-rate-vs-range profile.
    profile: ApproachProfile,
}

impl ProfiledApproachGuidance {
    /// New profiled approach toward `target_lvlh_km`.
    pub fn new(target_lvlh_km: [f64; 3], profile: ApproachProfile) -> LeibnizResult<Self> {
        require_finite_vec3("approach destination", target_lvlh_km)?;
        Ok(Self {
            target_lvlh_km,
            profile,
        })
    }
}

impl TranslationalGuidance for ProfiledApproachGuidance {
    fn mode_id(&self) -> &'static str {
        "profiled_approach"
    }

    fn command(
        &mut self,
        ctx: &TranslationalGuidanceContext<'_>,
    ) -> LeibnizResult<TranslationalCommand> {
        let offset = sub3(ctx.relative.position_lvlh_km, self.target_lvlh_km);
        if !is_finite_vec3(offset) {
            return Err(LeibnizError::validation(format!(
                "profiled approach requires a finite relative position; got \
                 position_lvlh_km = {:?}",
                ctx.relative.position_lvlh_km
            )));
        }
        let range = norm3(offset);
        if range < MIN_PURSUIT_RANGE_KM {
            return Ok(TranslationalCommand::VelocitySetpoint {
                v_lvlh_km_s: [0.0; 3],
            });
        }
        let line_of_sight = scale3(offset, 1.0 / range);
        let rate = self.profile.closing_rate_at(range);
        // Negative closing rate: the setpoint points from the chaser toward
        // the aim point.
        Ok(TranslationalCommand::VelocitySetpoint {
            v_lvlh_km_s: scale3(line_of_sight, rate),
        })
    }
}
