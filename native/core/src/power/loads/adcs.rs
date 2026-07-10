//! P5 ADCS actuator load source: reaction-wheel motor power and
//! magnetorquer coil power derived from ADCS telemetry.
//!
//! Layering: ADCS data enters ONLY via the analysis contract
//! [`AdcsTelemetryView`] (`crate::analysis::adcs`) — `power/` never
//! imports `dynamics/` or `adcs/` simulation code. Actuator electrical
//! parameters come from the mission spec single homes
//! (`WheelElectricalSpec` / `MtqElectricalSpec` on
//! `crate::mission::attitude`).
//!
//! Telemetry recon truths (do NOT invent telemetry):
//!
//! - There is NO wheel-speed channel in [`AdcsTelemetryView`]; the
//!   wheel angular rate is DERIVED as `wheel_momentum_nms /
//!   ReactionWheelSpec::rotor_inertia_kg_m2` (h = J·ω, so ω = h / J).
//!   Per-wheel applied torque IS available as `wheel_torque_nm`. Both
//!   wheel channels are sample-major flat (`sample * wheel_count +
//!   wheel`); an empty channel means absent.
//! - There is NO magnetorquer dipole channel, so telemetry-driven MTQ
//!   power is a SCOPED DEFERRAL: MTQ dipole commands arrive via the
//!   explicit [`MtqDipoleSeries`] input instead.
//!
//! Units: power W, torque N·m, angular rate rad/s, dipole A·m²,
//! resistance ohm, time TDB `et` seconds past J2000. Fully
//! deterministic — no RNG, bit-identical replay. Resampling onto the
//! march grid uses ONLY the frozen ZOH idioms (interval.rs /
//! math/numerics/grid.rs).

use super::interval::{MarchGrid, uniform_grid_step, zoh_resample_index};
use crate::{
    analysis::{LeibnizError, LeibnizResult, adcs::AdcsTelemetryView},
    mission::attitude::{MagnetorquerSpec, ReactionWheelSpec},
};

/// Reaction-wheel electrical power (W) for one wheel sample: torque
/// N·m, wheel speed rad/s, motor efficiency fraction, idle draw W.
///
/// `P = |τ·ω| / motor_efficiency + idle_power_w`.
///
/// The `abs()` IS the frozen regenerative-braking clamp: when
/// `τ·ω < 0` the wheel decelerates and returns mechanical power, but
/// v1 still charges the full `|τ·ω| / motor_efficiency` electrical
/// draw — regenerated energy is NOT credited back to the bus
/// (plan-frozen v1 convention).
pub fn wheel_electrical_power_w(
    torque_nm: f64,
    omega_rad_s: f64,
    motor_efficiency: f64,
    idle_power_w: f64,
) -> f64 {
    (torque_nm * omega_rad_s).abs() / motor_efficiency + idle_power_w
}

/// Magnetorquer coil power (W) for one coil sample: commanded dipole
/// A·m², moment constant A·m²/A, coil resistance ohm.
///
/// Coil current `I = m / k` (dipole over moment constant), ohmic
/// dissipation `P = I² · R = (m / k)² · R`.
pub fn mtq_coil_power_w(
    dipole_a_m2: f64,
    moment_constant_a_m2_per_a: f64,
    resistance_ohm: f64,
) -> f64 {
    let current_a = dipole_a_m2 / moment_constant_a_m2_per_a;
    current_a * current_a * resistance_ohm
}

/// Sample-major flat magnetorquer dipole series (A·m²), index
/// `sample * coil_count + coil`, on its own uniform grid (TDB et
/// seconds past J2000) — the AdcsTelemetryView has no dipole channel,
/// so this series is supplied explicitly.
///
/// Timeline contract: `start_et_s` and the derived sample times live
/// on the SAME timeline as the march grid; this source does NO epoch
/// rebasing — aligning the series with the run timeline is the
/// caller's responsibility (matching `AdcsTelemetryView`, whose
/// `times_s` live on the run timeline).
///
/// The commanded dipole magnitudes are NOT checked against
/// `MagnetorquerSpec::max_dipole_a_m2`: the series is truth data
/// recorded from elsewhere, not a command to be clamped here.
#[derive(Debug, Clone, PartialEq)]
pub struct MtqDipoleSeries {
    start_et_s: f64,
    step_s: f64,
    coil_count: usize,
    dipole_a_m2: Vec<f64>,
}

impl MtqDipoleSeries {
    /// Builds a dipole series, validating that `start_et_s` is finite,
    /// `step_s` is finite and strictly positive, `coil_count` is at
    /// least 1, and `dipole_a_m2` is non-empty, an exact multiple of
    /// `coil_count` long, with every entry finite.
    pub fn new(
        start_et_s: f64,
        step_s: f64,
        coil_count: usize,
        dipole_a_m2: Vec<f64>,
    ) -> LeibnizResult<Self> {
        if !start_et_s.is_finite() {
            return Err(LeibnizError::validation(format!(
                "MtqDipoleSeries start_et_s must be finite, got {start_et_s}"
            )));
        }
        if !step_s.is_finite() || step_s <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "MtqDipoleSeries step_s must be finite and strictly positive, got {step_s}"
            )));
        }
        if coil_count == 0 {
            return Err(LeibnizError::validation(
                "MtqDipoleSeries coil_count must be at least 1, got 0",
            ));
        }
        if dipole_a_m2.is_empty() {
            return Err(LeibnizError::validation(
                "MtqDipoleSeries dipole_a_m2 must be non-empty",
            ));
        }
        if !dipole_a_m2.len().is_multiple_of(coil_count) {
            return Err(LeibnizError::validation(format!(
                "MtqDipoleSeries dipole_a_m2 length {} must be an exact multiple of \
                 coil_count {coil_count}",
                dipole_a_m2.len(),
            )));
        }
        for (i, &value) in dipole_a_m2.iter().enumerate() {
            if !value.is_finite() {
                return Err(LeibnizError::validation(format!(
                    "MtqDipoleSeries dipole_a_m2[{i}] = {value} must be finite"
                )));
            }
        }
        Ok(Self {
            start_et_s,
            step_s,
            coil_count,
            dipole_a_m2,
        })
    }

    /// Series start instant, TDB et seconds past J2000.
    pub fn start_et_s(&self) -> f64 {
        self.start_et_s
    }

    /// Series step, seconds.
    pub fn step_s(&self) -> f64 {
        self.step_s
    }

    /// Number of coils per sample.
    pub fn coil_count(&self) -> usize {
        self.coil_count
    }

    /// Sample-major flat dipole values, A·m².
    pub fn dipole_a_m2(&self) -> &[f64] {
        &self.dipole_a_m2
    }

    /// Number of samples in the series (`dipole_a_m2.len() /
    /// coil_count`; exact by construction — `new` validates the length
    /// is a non-zero multiple of `coil_count`).
    pub fn sample_count(&self) -> usize {
        self.dipole_a_m2.len() / self.coil_count
    }

    /// Dipole of `coil` at `sample`, A·m² (sample-major flat
    /// indexing). Assumes indices in range (plain indexing).
    fn dipole_at(&self, sample: usize, coil: usize) -> f64 {
        self.dipole_a_m2[sample * self.coil_count + coil]
    }
}

/// ADCS actuator load source: derives wheel motor power and MTQ coil
/// power from telemetry plus the mission actuator electrical specs.
///
/// Wheel path: per-wheel torque comes from the telemetry
/// `wheel_torque_nm` channel; the wheel angular rate is DERIVED as
/// `wheel_momentum_nms / rotor_inertia_kg_m2` (no wheel-speed channel
/// exists — recon truth). A wheel whose `electrical()` is `None`
/// contributes 0.0 W (the params-present rule: a source term
/// contributes only when its electrical params are present).
///
/// MTQ path: telemetry carries no dipole channel (scoped deferral), so
/// dipole commands arrive via the explicit [`MtqDipoleSeries`]; every
/// magnetorquer paired with a series MUST carry electrical params —
/// an explicit dipole series with a missing coil param is a loud
/// config error. Conversely, magnetorquers WITHOUT a dipole series are
/// rejected (rather than silently unused) to keep configs honest.
#[derive(Debug, Clone)]
pub struct AdcsActuatorSource {
    view: AdcsTelemetryView,
    wheels: Vec<ReactionWheelSpec>,
    magnetorquers: Vec<MagnetorquerSpec>,
    mtq_dipoles: Option<MtqDipoleSeries>,
    /// Uniform telemetry step (s), derived once in `new` via the
    /// single-home `uniform_grid_step` check (span-averaged canonical
    /// step). `Some` iff the wheel path is active (`wheels` non-empty)
    /// — the ONLY consumer of the telemetry time grid; MTQ-only
    /// sources resample their own `MtqDipoleSeries` grid and place no
    /// uniformity requirement on the telemetry times.
    telemetry_step_s: Option<f64>,
}

impl AdcsActuatorSource {
    /// Builds the source. Validation:
    ///
    /// - `view.validate()` must pass;
    /// - wheel path: when `wheels` is non-empty, the telemetry times
    ///   must be UNIFORM per the single-home `uniform_grid_step` check
    ///   (`interval.rs`: at least 2 samples; every consecutive
    ///   difference matching the first within the shared
    ///   relative-plus-epoch-ulp tolerance) — required for ZOH
    ///   resampling, since `AdcsTelemetryView` only guarantees
    ///   strictly increasing times; `wheels.len()` must equal
    ///   `view.wheel_count` and both `wheel_momentum_nms` and
    ///   `wheel_torque_nm` must be present (non-empty). When `wheels`
    ///   is empty the wheel channels are ignored AND no uniformity or
    ///   sample-count requirement is placed on the telemetry times —
    ///   the MTQ path resamples the dipole series' OWN grid and never
    ///   touches them;
    /// - MTQ path: when `mtq_dipoles` is `Some`, `magnetorquers.len()`
    ///   must equal the series `coil_count` and EVERY magnetorquer
    ///   must carry electrical params; when `None`, non-empty
    ///   `magnetorquers` are rejected (configs stay honest — an
    ///   actuator that cannot contribute must be omitted);
    /// - at least one contributing path must exist (some wheel with
    ///   electrical params, or an MTQ series), otherwise the source
    ///   should be omitted entirely.
    pub fn new(
        view: AdcsTelemetryView,
        wheels: Vec<ReactionWheelSpec>,
        magnetorquers: Vec<MagnetorquerSpec>,
        mtq_dipoles: Option<MtqDipoleSeries>,
    ) -> LeibnizResult<Self> {
        // (i) internal telemetry consistency.
        view.validate()?;

        // (ii)+(iii) wheel path — the ONLY consumer of the telemetry
        // time grid, so the uniform-grid requirement (single home
        // `uniform_grid_step`, epoch-ulp-aware) applies exactly when
        // wheels are supplied; MTQ-only sources resample their own
        // series grid and accept any (even single-sample) telemetry
        // times.
        let telemetry_step_s = if wheels.is_empty() {
            None
        } else {
            Some(uniform_grid_step(
                &view.times_s,
                "AdcsActuatorSource: telemetry times_s",
            )?)
        };
        if !wheels.is_empty() {
            if wheels.len() != view.wheel_count {
                return Err(LeibnizError::validation(format!(
                    "AdcsActuatorSource: wheels.len() = {} must equal telemetry \
                     wheel_count = {}",
                    wheels.len(),
                    view.wheel_count,
                )));
            }
            if view.wheel_momentum_nms.is_empty() {
                return Err(LeibnizError::validation(
                    "AdcsActuatorSource: wheels were supplied but the telemetry \
                     wheel_momentum_nms channel is absent (empty)",
                ));
            }
            if view.wheel_torque_nm.is_empty() {
                return Err(LeibnizError::validation(
                    "AdcsActuatorSource: wheels were supplied but the telemetry \
                     wheel_torque_nm channel is absent (empty)",
                ));
            }
        }

        // (iv) MTQ path.
        match &mtq_dipoles {
            Some(series) => {
                if magnetorquers.len() != series.coil_count() {
                    return Err(LeibnizError::validation(format!(
                        "AdcsActuatorSource: magnetorquers.len() = {} must equal the \
                         MtqDipoleSeries coil_count = {}",
                        magnetorquers.len(),
                        series.coil_count(),
                    )));
                }
                for (coil, mtq) in magnetorquers.iter().enumerate() {
                    if mtq.electrical().is_none() {
                        return Err(LeibnizError::validation(format!(
                            "AdcsActuatorSource: magnetorquer '{}' (coil {coil}) has no \
                             electrical params, but an explicit MtqDipoleSeries was \
                             supplied — attach MtqElectricalSpec via with_electrical",
                            mtq.name(),
                        )));
                    }
                }
            }
            None => {
                if !magnetorquers.is_empty() {
                    return Err(LeibnizError::validation(format!(
                        "AdcsActuatorSource: {} magnetorquer(s) supplied without an \
                         MtqDipoleSeries — telemetry carries no dipole channel, so \
                         provide the series or omit the magnetorquers",
                        magnetorquers.len(),
                    )));
                }
            }
        }

        // (v) at least one contributing path.
        let any_wheel_electrical = wheels.iter().any(|wheel| wheel.electrical().is_some());
        if !any_wheel_electrical && mtq_dipoles.is_none() {
            return Err(LeibnizError::validation(
                "AdcsActuatorSource: the AdcsActuators source has no electrical \
                 parameters (no wheel with electrical params and no MTQ dipole series) \
                 and should be omitted",
            ));
        }

        Ok(Self {
            view,
            wheels,
            magnetorquers,
            mtq_dipoles,
            telemetry_step_s,
        })
    }

    /// Evaluates the total per-sample actuator load (W) on `grid`
    /// (ZOH resample of the telemetry grids, decisions at step START).
    ///
    /// For grid sample `i`, the wheel part ZOH-resamples the telemetry
    /// grid: outside the telemetry span there is no actuator data, so
    /// the wheel part is 0.0 W; inside, it is the left-to-right sum in
    /// wheel-declaration order over wheels with electrical params of
    /// `wheel_electrical_power_w(τ, h / J, η, P_idle)` with the wheel
    /// rate derived from momentum (ω = h / J, no wheel-speed channel).
    /// Note `idle_power_w` is drawn whenever the telemetry covers the
    /// sample — the wheel is powered even at zero torque. The MTQ part
    /// resamples the dipole series the same way (`None` → 0.0 W) and
    /// sums `mtq_coil_power_w` over coils. The channel value is the
    /// wheel part plus the MTQ part, summed in that frozen order;
    /// everything is plain f64 arithmetic in fixed iteration order —
    /// bit-identical replay.
    pub fn evaluate(&self, grid: &MarchGrid) -> LeibnizResult<Vec<f64>> {
        let telemetry_start = self.view.times_s[0];
        let telemetry_len = self.view.times_s.len();
        let mut channel = Vec::with_capacity(grid.sample_count());

        for i in 0..grid.sample_count() {
            // Wheel part: derived rate ω = h / J; params-present rule.
            // `telemetry_step_s` is `Some` iff the wheel path is
            // active (wheels non-empty) — construction invariant.
            let mut wheel_part = 0.0;
            if let Some(telemetry_step_s) = self.telemetry_step_s {
                if let Some(j) =
                    zoh_resample_index(grid, i, telemetry_start, telemetry_step_s, telemetry_len)
                {
                    for (w, wheel) in self.wheels.iter().enumerate() {
                        if let Some(params) = wheel.electrical() {
                            let omega_rad_s =
                                self.view.wheel_momentum_at(j, w) / wheel.rotor_inertia_kg_m2();
                            wheel_part += wheel_electrical_power_w(
                                self.view.wheel_torque_at(j, w),
                                omega_rad_s,
                                params.motor_efficiency(),
                                params.idle_power_w(),
                            );
                        }
                    }
                }
            }

            // MTQ part: explicit dipole series (scoped deferral — no
            // telemetry dipole channel exists).
            let mut mtq_part = 0.0;
            if let Some(series) = &self.mtq_dipoles {
                if let Some(k) = zoh_resample_index(
                    grid,
                    i,
                    series.start_et_s(),
                    series.step_s(),
                    series.sample_count(),
                ) {
                    for (coil, mtq) in self.magnetorquers.iter().enumerate() {
                        let params = mtq.electrical().ok_or_else(|| {
                            LeibnizError::validation(format!(
                                "AdcsActuatorSource: magnetorquer '{}' (coil {coil}) lost \
                                 its electrical params after construction",
                                mtq.name(),
                            ))
                        })?;
                        mtq_part += mtq_coil_power_w(
                            series.dipole_at(k, coil),
                            params.moment_constant_a_m2_per_a(),
                            params.resistance_ohm(),
                        );
                    }
                }
            }

            channel.push(wheel_part + mtq_part);
        }

        Ok(channel)
    }
}
