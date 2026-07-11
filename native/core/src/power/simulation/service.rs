//! The standalone power simulation service boundary (P6, owned by
//! p6-service): request validation, environment/attitude resolution,
//! load composition, march dispatch by fidelity tier, and telemetry
//! assembly.
//!
//! Layering: `Context` / `Validatable` / `Validated` are reached ONLY
//! via the `crate::analysis` root re-exports (frozen convention-7
//! allow-list; never `crate::runtime`). Eclipse math ONLY via
//! `environment/eclipse`; attitude ONLY via the `analysis/adcs`
//! `AttitudeSource` seam. Fully deterministic — no RNG.
//!
//! Frozen conventions: time span in absolute TDB seconds past J2000
//! (et); ZOH march on an explicit grid with shed/gate decisions at
//! step START; SoC in [0,1] over FULL capacity.

use std::sync::Arc;

use crate::{
    analysis::{
        Context, LeibnizError, LeibnizResult, Validatable, Validated,
        access::StateProvider,
        adcs::{ATTITUDE_CONTAINMENT_TOL_S, AttitudeSource},
        observability::run_observed,
        power::{LoadShedEvent, PowerLoadChannel, PowerTelemetry},
    },
    environment::eclipse::EclipseModel,
    math::numerics::grid::sample_count,
    mission::{
        power::{PowerModelFidelity, PowerSubsystem, resolve_power_subsystem},
        spacecraft::Spacecraft,
    },
    power::{
        degradation::DegradationModels,
        electrical::{BatteryPackModel, FlatPlateThermalModel, SolarArrayModel},
        eps::EpsModel,
        geometry::{PanelArraySpec, PointingSource, SolarSampleGeometry},
        loads::{LoadSource, LoadTimeline, MarchGrid},
        simulation::{
            flux::{default_panel_array, evaluate_solar_flux_sample},
            march::{
                DegradationMarchInput, ElectricalMarchInput, EnergyMarchInput, electrical_march,
                energy_balance_march,
            },
        },
    },
};

/// Hard cap on the number of march samples.
///
/// Mirrors the comms data-flow cap; declared as a NEW const because
/// `power/` never imports the comms home (frozen layering).
pub const MAX_POWER_SIM_SAMPLES: usize = 1_000_000;

/// Request for one standalone power simulation over a completed
/// trajectory (field order scaffold-FROZEN).
///
/// `time_span` is absolute TDB seconds past J2000 (et); `step_s` is
/// the ZOH grid step in seconds.
#[derive(Clone)]
pub struct PowerSimulationRequest {
    /// Trajectory state source (J2000 km, km/s).
    pub state_provider: Arc<dyn StateProvider>,
    /// Central (occulting) body name; must be in the body registry.
    pub central_body: String,
    /// Absolute march span `(start_et_s, end_et_s)` in TDB seconds past J2000.
    pub time_span: (f64, f64),
    /// ZOH grid step in seconds.
    pub step_s: f64,
    /// Power subsystem spec (arrays, battery, loads, fidelity tier).
    pub power: Option<PowerSubsystem>,
    /// Full spacecraft model (alternate home of the power subsystem).
    pub spacecraft: Option<Spacecraft>,
    /// Attitude-first incidence source (analytic fallback when None).
    pub attitude: Option<Arc<dyn AttitudeSource>>,
    /// Per-panel geometry (body-frame unit normals).
    pub panels: Option<PanelArraySpec>,
    /// Shadow-geometry model (single home: `environment/eclipse`).
    pub eclipse_model: EclipseModel,
    /// Load sources composed onto the march grid (P5 timeline).
    pub loads: Option<Vec<LoadSource>>,
}

impl core::fmt::Debug for PowerSimulationRequest {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("PowerSimulationRequest")
            // `dyn StateProvider` is not `Debug`: print a fixed placeholder.
            .field("state_provider", &"<dyn StateProvider>")
            .field("central_body", &self.central_body)
            .field("time_span", &self.time_span)
            .field("step_s", &self.step_s)
            .field("power", &self.power)
            .field("spacecraft", &self.spacecraft)
            .field("attitude", &self.attitude)
            .field("panels", &self.panels)
            .field("eclipse_model", &self.eclipse_model)
            .field("loads", &self.loads)
            .finish()
    }
}

impl Validatable for PowerSimulationRequest {
    /// Validate the request; every rejection is a
    /// `LeibnizError::validation` naming the offending field.
    ///
    /// Rules, in FROZEN order:
    ///
    /// (a) `time_span` endpoints finite, start strictly before end.
    /// (b) `step_s` finite, strictly positive.
    /// (c) sample count over the span (the `math/numerics/grid.rs`
    ///     single home — NEVER re-derived) at most
    ///     [`MAX_POWER_SIM_SAMPLES`].
    /// (d) span containment in `state_provider.time_bounds()`: a
    ///     `Trajectory` provider silently CLAMPS out-of-span queries
    ///     (`analysis/access/provider.rs:137`), so an uncontained power
    ///     march would silently freeze the geometry at the span edge —
    ///     reject loudly up front. Infinite bounds pass.
    /// (e) subsystem resolution through the P3 precedence single home
    ///     `resolve_power_subsystem` (`mission/power/mod.rs`): the
    ///     EXPLICIT `power` field wins, `Spacecraft::power` is the
    ///     fallback; neither present is a validation error; the
    ///     resolved subsystem is re-validated defensively. After
    ///     validation the `power` field carries the EFFECTIVE subsystem
    ///     (the comms rule-a3 idiom, `comms/simulation/service.rs`
    ///     around line 394).
    /// (f) tier rules — EXHAUSTIVE match on the closed
    ///     [`PowerModelFidelity`] (no wildcard arm):
    ///     `EnergyBalance` requires `attitude` None AND `panels` None
    ///     (the energy tier is the frozen analytic C7 path —
    ///     attitude-driven incidence and multi-panel geometry are
    ///     Electrical-tier features); `Electrical` with `attitude` Some
    ///     requires `panels` Some (the default single panel carries a
    ///     placeholder normal that is meaningless under true attitude).
    /// (g) `panels` when Some: cascaded `validate()`; additionally a
    ///     multi-panel array without a true attitude source is rejected
    ///     here with a request-level error (pre-empting the
    ///     `evaluate_array_illumination` guard).
    /// (h) `attitude` when Some: containment of the SNAPPED march grid
    ///     (its last sample `start + (n - 1) * step_s`, which grid snap
    ///     can push up to 1e-9 of the span past the raw `end`) in
    ///     `attitude.time_bounds()`, with the source's own
    ///     `ATTITUDE_CONTAINMENT_TOL_S` slack (the source clamps only
    ///     within that 1e-6 s tolerance and errors farther out —
    ///     validate up front for a clean message).
    /// (i) `central_body` non-empty.
    /// (j) `loads` when Some may be an EMPTY vec (legal: a zero-load
    ///     timeline) — no rule.
    fn validate(mut self) -> LeibnizResult<Validated<Self>> {
        let (start, end) = self.time_span;
        // (a) Span endpoints.
        if !start.is_finite() || !end.is_finite() || start >= end {
            return Err(LeibnizError::validation(format!(
                "power simulation time_span endpoints must be finite with start strictly \
                 before end, got ({start}, {end})"
            )));
        }
        // (b) Step.
        if !self.step_s.is_finite() || self.step_s <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "power simulation step_s must be finite and strictly positive, got {}",
                self.step_s
            )));
        }
        // (c) Sample cap (the single-home grid-snap count, never
        // re-derived).
        let n = sample_count(start, end, self.step_s) as usize;
        if n > MAX_POWER_SIM_SAMPLES {
            return Err(LeibnizError::validation(format!(
                "power simulation time_span/step_s yield {n} samples, above the cap \
                 MAX_POWER_SIM_SAMPLES = {MAX_POWER_SIM_SAMPLES}"
            )));
        }
        // (d) Provider span containment (a Trajectory provider silently
        // clamps out-of-span queries — the march must never rely on
        // frozen edge geometry). Infinite bounds pass.
        let (provider_start, provider_end) = self.state_provider.time_bounds();
        if start < provider_start || end > provider_end {
            return Err(LeibnizError::validation(format!(
                "power simulation time_span ({start}, {end}) must be contained in \
                 state_provider.time_bounds() ({provider_start}, {provider_end}): a \
                 trajectory provider silently clamps out-of-span queries, which would \
                 freeze the march geometry"
            )));
        }
        // (e) Effective subsystem through the P3 precedence single home.
        let resolved =
            resolve_power_subsystem(self.power.as_ref(), self.spacecraft.as_ref()).cloned();
        let Some(subsystem) = resolved else {
            return Err(LeibnizError::validation(
                "power simulation request carries no power subsystem and the spacecraft \
                 has none: set the request's power field or attach one via \
                 Spacecraft::with_power",
            ));
        };
        subsystem.validate()?;
        // (f) Tier rules — exhaustive match on the closed enum.
        match subsystem.fidelity() {
            PowerModelFidelity::EnergyBalance => {
                if self.attitude.is_some() {
                    return Err(LeibnizError::validation(
                        "power simulation attitude must be None for the EnergyBalance \
                         tier: the energy tier is the frozen analytic C7 path — \
                         attitude-driven incidence is an Electrical-tier feature",
                    ));
                }
                if self.panels.is_some() {
                    return Err(LeibnizError::validation(
                        "power simulation panels must be None for the EnergyBalance \
                         tier: the energy tier is the frozen analytic C7 path — \
                         multi-panel geometry is an Electrical-tier feature",
                    ));
                }
            }
            PowerModelFidelity::Electrical => {
                if self.attitude.is_some() && self.panels.is_none() {
                    return Err(LeibnizError::validation(
                        "power simulation panels must be Some when attitude is provided: \
                         the default single panel carries a placeholder normal that is \
                         meaningless under true attitude",
                    ));
                }
            }
        }
        // (g) Panel spec cascade plus the multi-panel/analytic guard.
        if let Some(panels) = &self.panels {
            panels.validate()?;
            if self.attitude.is_none() && panels.panels().len() > 1 {
                return Err(LeibnizError::validation(format!(
                    "power simulation panels with {} panels requires a true attitude \
                     source (attitude is None): the analytic pointing fallbacks carry \
                     one shared effective-normal incidence and would over-collect power \
                     over multiple panels",
                    panels.panels().len()
                )));
            }
        }
        // (h) Attitude span containment (the source clamps only within
        // its 1e-6 s tolerance and errors farther out). Checked against
        // the SNAPPED march grid, not the raw end: the grid-snap
        // `sample_count` can round the span/step ratio UP within 1e-9
        // relative, so the last sample the march actually queries
        // (frozen product rule `start + (n - 1) * step`) may overshoot
        // `end` by up to 1e-9 of the span — far past the source's 1e-6 s
        // clamp tolerance for long spans, which would kill the run
        // mid-march. The tolerance term keeps the documented decimal
        // span/step pairs (ulp-level overshoot) valid, exactly the slack
        // the source itself grants.
        if let Some(attitude) = &self.attitude {
            let (attitude_start, attitude_end) = attitude.time_bounds();
            let last_sample = start + (n - 1) as f64 * self.step_s;
            if start < attitude_start || last_sample > attitude_end + ATTITUDE_CONTAINMENT_TOL_S {
                return Err(LeibnizError::validation(format!(
                    "power simulation march grid [{start}, {last_sample}] (last grid \
                     sample of time_span ({start}, {end}) at step_s {}) must be \
                     contained in attitude.time_bounds() ({attitude_start}, \
                     {attitude_end})",
                    self.step_s
                )));
            }
        }
        // (i) Central body name.
        if self.central_body.is_empty() {
            return Err(LeibnizError::validation(
                "power simulation central_body must be non-empty",
            ));
        }
        // (j) loads: an explicit empty vec is legal (zero-load
        // timeline) — no rule.
        //
        // Rule (e) postcondition: the request now carries the EFFECTIVE
        // subsystem in its power field (the comms rule-a3 idiom).
        self.power = Some(subsystem);
        Ok(Validated::new(self))
    }
}

/// Response of one standalone power simulation: the marched telemetry.
#[derive(Debug, Clone)]
pub struct PowerSimulationResponse {
    /// Structure-of-arrays power telemetry over the march grid.
    pub telemetry: PowerTelemetry,
}

/// Orchestration boundary for the standalone power simulation.
pub struct PowerSimulationService;

impl PowerSimulationService {
    /// Validate the request, resolve environment and attitude, compose
    /// loads, march the selected fidelity tier, and assemble telemetry.
    ///
    /// `ctx` is BY VALUE with an elided lifetime, exactly like
    /// `CommsDataFlowService::simulate`. The whole body runs under
    /// `run_observed("power.simulate", ...)`.
    ///
    /// Steps (FROZEN choices restated inline):
    ///
    /// 1. validate the request (rules (a)-(j) of
    ///    [`PowerSimulationRequest::validate`]) and destructure it;
    ///    derive `n` through the single-home grid-snap `sample_count`
    ///    (never re-derived) and the march grid
    ///    [`MarchGrid`] (`power/loads/interval.rs`; `grid.time_at` is
    ///    the frozen PRODUCT rule `start + i * step`);
    /// 2. body lookups ONCE, hoisted out of the sample loop: the
    ///    central (occulting) body by request name and `"sun"`, each
    ///    a loud validation error naming the missing body (mirroring
    ///    `comms/simulation/service.rs:754-765`);
    /// 3. pointing through the FROZEN attitude-first rule
    ///    [`PointingSource::attitude_first`]
    ///    (`power/geometry/pointing.rs`): telemetry attitude wins
    ///    whenever provided; the subsystem's analytic
    ///    `SolarArrayPointing` is the fallback;
    /// 4. panels: the explicit [`PanelArraySpec`], else the DEFAULT
    ///    single panel (`"array"`, normal `[0, 0, 1]`, the legacy
    ///    `SolarArraySpec::area_m2`) — the placeholder normal is
    ///    IGNORED by both analytic pointing variants
    ///    ([`crate::power::geometry::ResolvedPointing`] docs) and
    ///    validation rule (f) bars it from the true-attitude path;
    /// 5. loads: the request sources, defaulting to a single
    ///    [`LoadSource::Base`] at the subsystem base load; composed
    ///    onto the grid by the P5 home [`LoadTimeline::compose`]
    ///    (FROZEN channel names);
    /// 6. per-sample geometry loop `i` in `0..n`: spacecraft state
    ///    through [`StateProvider::state_at`] (J2000 km, km/s — errors
    ///    propagate loudly); the sun state relative to the central
    ///    body via the SPICE-backed `CelestialBody::state_at`; the
    ///    occulting body at `[0, 0, 0]` — the central body sits at the
    ///    provider origin (the frozen comms convention); illumination
    ///    through the P4 single home [`evaluate_array_illumination`]
    ///    (attitude errors PROPAGATE; degenerate translational
    ///    geometry fail-softs to the zeroed sample); irradiance via
    ///    [`solar_irradiance_w_m2`] (`power/energy.rs`; an infinite
    ///    zeroed-sample range gives exactly `0.0`). Recorded per
    ///    sample: `shadow_fraction`; `incidence` as
    ///    `effective_area_m2 / total_area_m2` (FROZEN definition:
    ///    area-weighted mean incidence, equal to the single panel's
    ///    incidence up to one rounding for the default panel), clamped
    ///    to at most `1.0` so a panel normal within the 1e-9 unit-norm
    ///    spec tolerance (or quaternion-rotation rounding) can never
    ///    push the channel past the telemetry [0, 1] bound;
    ///    `solar_incident_w` as
    ///    `irradiance * effective_area_m2 * shadow_fraction` (frozen
    ///    left-to-right factor order) under the never-NaN
    ///    `f64::max(0.0, ..)` guard of `power::solar_input_w`. For the
    ///    ENERGY tier also
    ///    `array_p_w[i] = irradiance * area_m2 * cell_efficiency *
    ///    incidence[0] * shadow_fraction` — the EXACT frozen C7 factor
    ///    order AND trailing never-NaN max guard of
    ///    `power::solar_input_w` (`power/energy.rs`); P4 proved the
    ///    analytic incidence path bit-identical, so this reproduces the
    ///    legacy solar series bit-for-bit for analytic plus cylindrical
    ///    configs. For the ELECTRICAL tier
    ///    `g_effective[i] = irradiance * incidence[i] *
    ///    shadow_fraction` (frozen left-to-right; the plane-of-array
    ///    irradiance contract of
    ///    [`crate::power::eps::EpsStepInput`]; same max guard);
    /// 7. tier march — EXHAUSTIVE match on the closed
    ///    [`PowerModelFidelity`]: `EnergyBalance` through
    ///    [`energy_balance_march`] seeded by the P3 mission single
    ///    home `PowerSubsystem::initial_battery_wh`; `Electrical`
    ///    lowers the models through the P3 single homes
    ///    ([`SolarArrayModel::from_specs`],
    ///    [`BatteryPackModel::from_spec`], [`EpsModel::from_spec`] —
    ///    the SoC-floor single home — and
    ///    [`FlatPlateThermalModel::from_spec`]) and runs
    ///    [`electrical_march`]. P9: when
    ///    `subsystem.degradation()` is `Some`, the spec is lowered
    ///    ONCE through the P9 spec-to-model single home
    ///    [`DegradationModels::from_spec`]
    ///    (`power/degradation/mod.rs`) and threaded as a
    ///    [`DegradationMarchInput`] with `grid_start_et_s = start` —
    ///    the absolute span start, which IS grid sample 0; the march
    ///    re-derives every `t_i` by the frozen PRODUCT rule — while
    ///    `None` passes `None` (bit-identical to the pre-P9 march);
    /// 8. assemble [`PowerTelemetry`]: `times_s = grid.times()`;
    ///    `load_channels` cloned from the timeline. ENERGY tier: `soc`
    ///    from the march; the optional electrical group (`battery_v`,
    ///    `battery_i_a`, `bus_v`, `shunt_p_w`) absent (empty);
    ///    `array_p_w` the step-6 energy series; `load_p_w` the
    ///    timeline total (the energy tier always serves the load);
    ///    `shed` all-false, `shed_events` empty; the P9 degradation
    ///    group all-empty (a degradation-carrying EnergyBalance
    ///    subsystem is impossible — see the arm comment). ELECTRICAL
    ///    tier: `soc` / `battery_v` / `battery_i_a` / `bus_v` /
    ///    `array_p_w` / `load_p_w` / `shunt_p_w` / `shed` from the
    ///    march; `shed_events` via [`LoadShedEvent::from_flags`]; the
    ///    three P9 march degradation channels
    ///    (`array_degradation_factor`, `battery_capacity_factor`,
    ///    `battery_fec`) MOVED into the matching telemetry fields —
    ///    they are empty when degradation was `None`, so the
    ///    empty-Vec-means-absent group flows through unchanged. Both
    ///    tiers: `solar_incident_w`, `shadow_fraction`, `incidence`
    ///    from step 6;
    /// 9. `telemetry.validate()` (defense in depth), then respond.
    ///
    /// P9 needs NO new request-level validation rule: rule (e)
    /// re-validates the EFFECTIVE subsystem
    /// (`PowerSubsystem::validate`), which already enforces the
    /// Electrical-tier requirement for a degradation spec.
    pub fn simulate(
        request: PowerSimulationRequest,
        ctx: Context<'_>,
    ) -> LeibnizResult<PowerSimulationResponse> {
        run_observed("power.simulate", || Self::simulate_impl(request, ctx))
    }

    /// The observed body of [`Self::simulate`]; see the step list
    /// there.
    fn simulate_impl(
        request: PowerSimulationRequest,
        ctx: Context<'_>,
    ) -> LeibnizResult<PowerSimulationResponse> {
        // (1) Validate and destructure; grid via the single homes.
        let validated = request.validate()?;
        let PowerSimulationRequest {
            state_provider,
            central_body,
            time_span: (start, end),
            step_s,
            power,
            spacecraft: _,
            attitude,
            panels,
            eclipse_model,
            loads,
        } = validated.into_inner();
        // Rule (e) guarantees the effective subsystem is present;
        // defensive, never a panic.
        let Some(subsystem) = power else {
            return Err(LeibnizError::validation(
                "power simulation validated request lost its effective power subsystem \
                 (internal invariant violation)",
            ));
        };
        let n = sample_count(start, end, step_s) as usize;
        let grid = MarchGrid::new(start, step_s, n)?;

        // (2) Body lookups ONCE, hoisted out of the sample loop.
        let central = ctx.bodies().get(&central_body).ok_or_else(|| {
            LeibnizError::validation(format!(
                "power simulation: central body '{central_body}' is not in the body \
                 registry"
            ))
        })?;
        let sun = ctx.bodies().get("sun").ok_or_else(|| {
            LeibnizError::validation("power simulation needs 'sun' in the body registry")
        })?;

        // (3) FROZEN attitude-first pointing rule.
        let pointing = PointingSource::attitude_first(attitude, subsystem.solar_array().pointing());

        // (4) Explicit panels, else the FROZEN default single panel
        // through the single home `default_panel_array`
        // (power/simulation/flux.rs). The placeholder normal is
        // ignored by both analytic pointing variants and rule (f) bars
        // it from the true-attitude path.
        let panels = match panels {
            Some(panels) => panels,
            None => default_panel_array(subsystem.solar_array().area_m2())?,
        };

        // (5) Load timeline through the P5 single home (FROZEN channel
        // names).
        let sources = loads.unwrap_or_else(|| {
            vec![LoadSource::Base {
                load_w: subsystem.loads().base_load_w(),
            }]
        });
        let timeline = LoadTimeline::compose(&grid, &sources)?;

        // (6) Per-sample geometry loop.
        let fidelity = subsystem.fidelity();
        let mut shadow_fraction = Vec::with_capacity(n);
        let mut incidence = Vec::with_capacity(n);
        let mut solar_incident_w = Vec::with_capacity(n);
        // Tier-specific series (exactly one is filled — exhaustive
        // match below).
        let mut energy_array_p_w: Vec<f64> = Vec::new();
        let mut g_effective_w_m2: Vec<f64> = Vec::new();
        match fidelity {
            PowerModelFidelity::EnergyBalance => energy_array_p_w.reserve(n),
            PowerModelFidelity::Electrical => g_effective_w_m2.reserve(n),
        }
        for i in 0..n {
            // Grid time via the frozen product rule.
            let t_i = grid.time_at(i);
            // Spacecraft state (J2000 km, km/s); errors propagate
            // loudly.
            let state = state_provider.state_at(t_i, &ctx)?;
            // Sun state relative to the central body; errors propagate
            // loudly.
            let sun_state = sun.state_at(t_i, central, "J2000", &ctx)?;
            let geometry = SolarSampleGeometry {
                sc_pos_i_km: [state[0], state[1], state[2]],
                sc_vel_i_km_s: [state[3], state[4], state[5]],
                sun_pos_i_km: [sun_state[0], sun_state[1], sun_state[2]],
                // The central body sits at the provider origin — the
                // frozen comms convention.
                occulting_body_pos_i_km: [0.0; 3],
                occulting_body_radius_km: central.radius_km,
                sun_radius_km: sun.radius_km,
            };
            // The P7 flux single home (power/simulation/flux.rs — the
            // P4 illumination plus the FROZEN mean-incidence /
            // g_effective / solar_incident compositions, never
            // re-derived here): attitude errors PROPAGATE; degenerate
            // translational geometry fail-softs to the zeroed sample.
            let flux =
                evaluate_solar_flux_sample(&panels, &pointing, eclipse_model, t_i, &geometry)?;
            shadow_fraction.push(flux.illumination.shadow_fraction);
            // FROZEN definition: area-weighted mean incidence (equal to
            // the single panel's incidence up to one rounding for the
            // default panel); in [0, 1] — see the SolarFluxSample field
            // doc for the ulp-overshoot clamp rationale
            // (`PowerTelemetry::validate` bounds this channel to
            // [0, 1]).
            incidence.push(flux.mean_incidence);
            solar_incident_w.push(flux.solar_incident_w);
            match fidelity {
                // The EXACT frozen C7 factor order AND never-NaN max
                // guard of power::solar_input_w (power/energy.rs): P4
                // proved the analytic incidence path bit-identical, so
                // this reproduces the legacy solar series bit-for-bit
                // for analytic plus cylindrical configs (including the
                // overflow-times-zero case the guard maps to 0.0). This
                // legacy CONVERTED-power composition is the bit-frozen
                // energy-tier exception that stays inline (it is not
                // part of the flux single home).
                PowerModelFidelity::EnergyBalance => energy_array_p_w.push(f64::max(
                    0.0,
                    flux.irradiance_w_m2
                        * subsystem.solar_array().area_m2()
                        * subsystem.solar_array().cell_efficiency()
                        * flux.illumination.incidence[0]
                        * flux.illumination.shadow_fraction,
                )),
                // The plane-of-array irradiance contract of
                // EpsStepInput (power/eps/solve.rs), composed in the
                // flux single home.
                PowerModelFidelity::Electrical => g_effective_w_m2.push(flux.g_effective_w_m2),
            }
        }

        // (7) Tier march + (8) telemetry assembly — exhaustive match on
        // the closed fidelity enum.
        let times_s = grid.times();
        let load_channels: Vec<PowerLoadChannel> = timeline
            .channels()
            .iter()
            .map(|channel| PowerLoadChannel {
                name: channel.name().to_string(),
                power_w: channel.power_w().to_vec(),
            })
            .collect();
        let telemetry = match fidelity {
            PowerModelFidelity::EnergyBalance => {
                let march = energy_balance_march(EnergyMarchInput {
                    battery: subsystem.battery(),
                    // The P3 mission single home of the soc-to-Wh
                    // conversion.
                    initial_battery_wh: subsystem.initial_battery_wh(),
                    array_p_w: &energy_array_p_w,
                    load_w: timeline.total_w(),
                    step_s,
                })?;
                PowerTelemetry {
                    times_s,
                    soc: march.soc,
                    // The optional electrical group is absent on the
                    // energy tier (empty-Vec-means-absent convention).
                    battery_v: Vec::new(),
                    battery_i_a: Vec::new(),
                    bus_v: Vec::new(),
                    shunt_p_w: Vec::new(),
                    array_p_w: energy_array_p_w,
                    solar_incident_w,
                    // The energy tier always serves the load (it never
                    // sheds).
                    load_p_w: timeline.total_w().to_vec(),
                    load_channels,
                    shadow_fraction,
                    incidence,
                    shed: vec![false; n],
                    shed_events: Vec::new(),
                    // The P9 degradation group is always absent on the
                    // energy tier: a degradation-carrying EnergyBalance
                    // subsystem is impossible — PowerSubsystem::validate
                    // rejects it (degradation is Electrical-tier-only),
                    // and the service re-validates the effective
                    // subsystem via rule (e) — so no dead rule is
                    // needed here.
                    array_degradation_factor: Vec::new(),
                    battery_capacity_factor: Vec::new(),
                    battery_fec: Vec::new(),
                }
            }
            PowerModelFidelity::Electrical => {
                // Present by validation rules (e)/(f) via
                // PowerSubsystem::validate; defensive, never a panic.
                let Some(electrical) = subsystem.electrical() else {
                    return Err(LeibnizError::validation(
                        "power simulation Electrical tier requires an ElectricalPowerSpec \
                         on the effective subsystem (internal invariant violation)",
                    ));
                };
                // The P3 spec-to-model lowering single homes.
                let array = SolarArrayModel::from_specs(
                    electrical.solar_cell(),
                    electrical.array_circuit(),
                )?;
                let battery = BatteryPackModel::from_spec(
                    electrical.battery_cell(),
                    electrical.battery_pack(),
                )?;
                // The SoC-floor single home.
                let eps = EpsModel::from_spec(electrical.eps(), subsystem.battery())?;
                let thermal = electrical
                    .array_thermal()
                    .map(FlatPlateThermalModel::from_spec)
                    .transpose()?;
                // P9: lower the optional degradation spec ONCE through
                // the P9 spec-to-model single home
                // (DegradationModels::from_spec,
                // power/degradation/mod.rs); None threads None — the
                // march is bit-identical to pre-P9.
                let degradation_models = match subsystem.degradation() {
                    Some(spec) => Some(DegradationModels::from_spec(spec)?),
                    None => None,
                };
                let march = electrical_march(ElectricalMarchInput {
                    array: &array,
                    battery: &battery,
                    eps: &eps,
                    thermal: thermal.as_ref(),
                    t_ref_k: electrical.solar_cell().t_ref_k(),
                    g_effective_w_m2: &g_effective_w_m2,
                    load_w: timeline.total_w(),
                    initial_soc: subsystem.initial_soc(),
                    step_s,
                    // P9: grid_start_et_s is the absolute span start —
                    // grid sample 0 (the march re-derives every t_i by
                    // the frozen product rule).
                    degradation: degradation_models.as_ref().map(|models| {
                        DegradationMarchInput {
                            models,
                            grid_start_et_s: start,
                        }
                    }),
                })?;
                let shed_events = LoadShedEvent::from_flags(&times_s, &march.shed);
                PowerTelemetry {
                    times_s,
                    soc: march.soc,
                    battery_v: march.battery_v,
                    battery_i_a: march.battery_i_a,
                    bus_v: march.bus_v,
                    shunt_p_w: march.shunt_p_w,
                    array_p_w: march.array_p_w,
                    solar_incident_w,
                    load_p_w: march.load_p_w,
                    load_channels,
                    shadow_fraction,
                    incidence,
                    shed: march.shed,
                    shed_events,
                    // P9: the march degradation channels MOVE into the
                    // telemetry group — empty when degradation was
                    // None, so the empty-Vec-means-absent group flows
                    // through unchanged.
                    array_degradation_factor: march.array_degradation_factor,
                    battery_capacity_factor: march.battery_capacity_factor,
                    battery_fec: march.battery_fec,
                }
            }
        };

        // (9) Defense in depth, then respond.
        telemetry.validate()?;
        Ok(PowerSimulationResponse { telemetry })
    }
}
