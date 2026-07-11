//! The `simulate-power` operation (P8, owner: package
//! `p8-config-transport`).
//!
//! Recipe (mirrors `operations/comms.rs`): deserialize the envelope
//! spec into the mirror DTO, lower the power / panels / attitude /
//! eclipse / loads blocks through validated core constructors
//! (validate-parity: everything `validate` rejects, `run` rejects
//! identically BEFORE propagating), propagate the trajectory, dispatch
//! `PowerSimulationService`, then shape the marched telemetry into
//! [`OperationOutput`] — one ndjson row per march sample plus the P6
//! metrics summary.
//!
//! FROZEN conventions: units power W / battery energy Wh / capacity Ah
//! / voltage V / current A / temperature K; SoC in [0,1] over FULL
//! capacity (`soc_floor = 1 - depth_of_discharge_limit`); battery
//! current positive = CHARGING; per-step balance identity
//! `P_array = P_loads + P_battery_charge + P_shunt + P_losses`; all
//! epochs absolute TDB `et` seconds past J2000; load channel names
//! `base` / `modes` / `comms:x` / `payload:y` (single home
//! `power/loads/timeline.rs`); the `EnergyBalance` tier output carries
//! null electrical channels (the empty-Vec-means-absent telemetry
//! group); the march is fully deterministic (no RNG).
//!
//! The operation resolves the sun ephemeris for the solar-flux march,
//! so it requires a full SPICE backend; the analytic `NullSpice`
//! backend is rejected up front with an actionable message.

use std::sync::Arc;

use native_core::{
    analysis::{
        adcs::{AttitudeSource, TelemetryAttitudeSource},
        power::{
            PowerTelemetry, battery_throughput_fec, dod_margin, min_soc, per_orbit_energy_balance,
            per_source_energy_shares, worst_eclipse,
        },
    },
    environment::{eclipse::EclipseModel, frames::FrameOrigin},
    mission::power::{
        ArrayCircuitSpec, ArrayDegradationSpec, ArrayThermalSpec, BatteryCellSpec,
        BatteryDegradationSpec, BatteryPackSpec, BatterySpec, DegradationSpec,
        ElectricalPowerSpec, EpsSpec, EpsTopology, LoadSpec, PowerModelFidelity, PowerSubsystem,
        SolarArrayPointing, SolarArraySpec, SolarCellSpec,
    },
    power::{
        ArrayDegradationModel, CommsTransmitSource, LoadSource, ModeScheduleSpec, ModeWindow,
        PanelArraySpec, PanelSpec, PayloadDutySource, PowerSimulationRequest,
        PowerSimulationService, TimeInterval,
    },
    runtime::context::Context,
};
use serde::Serialize;
use serde_json::{Value, json};

use crate::{
    dto::{
        comms::AttitudeTelemetryDto,
        power::{
            ArrayDegradationDto, DegradationDto, ElectricalPowerDto, EpsTopologyDto,
            LoadSourceDto, PanelDto, PointingDto, PowerSubsystemDto, SimulatePowerDto,
            TimeWindowDto,
        },
    },
    error::CliError,
    operations::analysis::{absolute_trajectory_span, run_simulation_trajectory},
    registry::{Backend, OperationOutput, OutputProjection},
    translate::analysis_simulation_into_core,
};

// ── Backend guard ────────────────────────────────────────────────────────────

/// Reject the analytic backend for the power operation, which resolves
/// the real sun ephemeris for the solar-flux march (the
/// `operations/comms.rs` `require_full_backend` idiom).
fn require_full_backend(operation: &str, backend: Backend) -> Result<(), CliError> {
    if backend.is_full() {
        return Ok(());
    }
    Err(CliError::config(format!(
        "operation '{operation}' resolves the sun ephemeris for the solar-flux march and \
         requires a real SPICE backend; the analytic backend cannot supply this. Pass --cspice \
         <cspice-dll> together with --kernels-dir (or set LEIBNIZ_KERNELS / LEIBNIZ_DATA)"
    ))
    .at("/spec"))
}

// ── Power subsystem lowering ─────────────────────────────────────────────────

/// Lower the analytic pointing selector (infallible string-enum
/// mapping; absent defaults to sun tracking).
fn pointing_into_core(dto: Option<PointingDto>) -> SolarArrayPointing {
    match dto {
        None | Some(PointingDto::SunTracking) => SolarArrayPointing::SunTracking,
        Some(PointingDto::BodyFixedLvlh { normal_lvlh }) => {
            SolarArrayPointing::BodyFixedLvlh { normal_lvlh }
        }
    }
}

/// Lower the fidelity tier string onto the CLOSED
/// [`PowerModelFidelity`] enum; unknown strings reject listing both
/// accepted values, anchored at `path`.
fn fidelity_into_core(value: &str, path: &str) -> Result<PowerModelFidelity, CliError> {
    match value {
        "energy_balance" => Ok(PowerModelFidelity::EnergyBalance),
        "electrical" => Ok(PowerModelFidelity::Electrical),
        other => Err(CliError::validation(format!(
            "unknown power fidelity '{other}': accepted values are 'energy_balance' and \
             'electrical'"
        ))
        .at(path)),
    }
}

/// The fidelity tier's frozen output string (the inverse of
/// [`fidelity_into_core`]; exhaustive match on the closed enum).
fn fidelity_as_str(fidelity: PowerModelFidelity) -> &'static str {
    match fidelity {
        PowerModelFidelity::EnergyBalance => "energy_balance",
        PowerModelFidelity::Electrical => "electrical",
    }
}

/// Lower the P3 electrical spec through the core validated component
/// constructors, threading per-component JSON-pointer paths.
fn electrical_into_core(
    dto: ElectricalPowerDto,
    path: &str,
) -> Result<ElectricalPowerSpec, CliError> {
    let cell = dto.solar_cell;
    let solar_cell = SolarCellSpec::new(
        cell.voc_v,
        cell.isc_a,
        cell.vmp_v,
        cell.imp_a,
        cell.g_ref_w_m2,
        cell.t_ref_k,
        cell.alpha_isc_a_per_k,
        cell.beta_voc_v_per_k,
    )
    .map_err(|e| CliError::from(e).at(&format!("{path}/solar_cell")))?;
    let array_circuit = ArrayCircuitSpec::new(
        dto.array_circuit.cells_per_string,
        dto.array_circuit.strings,
    )
    .map_err(|e| CliError::from(e).at(&format!("{path}/array_circuit")))?;
    let array_thermal = dto
        .array_thermal
        .map(|thermal| {
            ArrayThermalSpec::new(
                thermal.absorptivity,
                thermal.emissivity_effective,
                thermal.sink_temperature_k,
                thermal.areal_heat_capacity_j_per_m2_k,
            )
            .map_err(|e| CliError::from(e).at(&format!("{path}/array_thermal")))
        })
        .transpose()?;
    let voc_points: Vec<(f64, f64)> = dto
        .battery_cell
        .voc_points
        .iter()
        .map(|&[soc, voc_v]| (soc, voc_v))
        .collect();
    let battery_cell = BatteryCellSpec::new(
        voc_points,
        dto.battery_cell.r_int_ohm,
        dto.battery_cell.capacity_ah,
        dto.battery_cell.coulombic_efficiency,
    )
    .map_err(|e| CliError::from(e).at(&format!("{path}/battery_cell")))?;
    let battery_pack = BatteryPackSpec::new(dto.battery_pack.series, dto.battery_pack.parallel)
        .map_err(|e| CliError::from(e).at(&format!("{path}/battery_pack")))?;
    let topology = match dto.eps.topology {
        EpsTopologyDto::DirectEnergyTransfer => EpsTopology::DirectEnergyTransfer,
        EpsTopologyDto::PeakPowerTracking { mppt_efficiency } => {
            EpsTopology::PeakPowerTracking { mppt_efficiency }
        }
    };
    let eps = EpsSpec::new(
        topology,
        dto.eps.harness_efficiency,
        dto.eps.soc_taper_start,
    )
    .map_err(|e| CliError::from(e).at(&format!("{path}/eps")))?;
    ElectricalPowerSpec::new(
        solar_cell,
        array_circuit,
        array_thermal,
        battery_cell,
        battery_pack,
        eps,
    )
    .map_err(|e| CliError::from(e).at(path))
}

/// Lower the P9 degradation block through the core validated
/// constructors, threading per-component JSON-pointer paths:
/// `{path}/array` for the array model, `{path}/battery` for the
/// battery model, `{path}` for the aggregate (`mission_start_et_s`).
///
/// The [`ArrayDegradationDto`] variants map one-to-one onto the
/// public-field [`ArrayDegradationSpec`] enum (infallible
/// construction); the array parameters are then validated through the
/// core model-layer single home ([`ArrayDegradationModel::from_spec`],
/// byte-identical messages to the `DegradationSpec::new` path — the
/// documented defense-in-depth constructor) so array errors anchor at
/// the ARRAY pointer instead of the aggregate one.
fn degradation_into_core(dto: DegradationDto, path: &str) -> Result<DegradationSpec, CliError> {
    let array = dto
        .array
        .map(|array| {
            let spec = match array {
                ArrayDegradationDto::AnnualRate { rate_per_year } => {
                    ArrayDegradationSpec::AnnualRate { rate_per_year }
                }
                ArrayDegradationDto::BolEol {
                    bol_factor,
                    eol_factor,
                    eol_years,
                } => ArrayDegradationSpec::BolEol {
                    bol_factor,
                    eol_factor,
                    eol_years,
                },
            };
            ArrayDegradationModel::from_spec(&spec)
                .map_err(|e| CliError::from(e).at(&format!("{path}/array")))?;
            Ok::<_, CliError>(spec)
        })
        .transpose()?;
    let battery = dto
        .battery
        .map(|battery| {
            BatteryDegradationSpec::new(
                battery.calendar_fade_per_year,
                battery.cycle_fade_per_fec,
                battery.initial_fec,
            )
            .map_err(|e| CliError::from(e).at(&format!("{path}/battery")))
        })
        .transpose()?;
    DegradationSpec::new(dto.mission_start_et_s, array, battery)
        .map_err(|e| CliError::from(e).at(path))
}

/// Lower the power subsystem through the FROZEN builder order:
/// `PowerSubsystem::new(solar_array, battery, loads)` (defaults to the
/// `EnergyBalance` tier), then `.with_electrical` when the electrical
/// block is present (switches the tier to `Electrical` per the P3
/// rule), then `.with_fidelity` when the DTO carries an explicit
/// fidelity string, then `.with_initial_soc` when `initial_soc` is
/// present, then `.with_degradation` when the P9 degradation block is
/// present (LAST — the tier is settled by then, so the core
/// Electrical-tier-only rule fires deterministically).
///
/// VALIDATE-PARITY NOTE (P9): `validate` mirrors `run` through this
/// same lowering chain (both call [`power_subsystem_into_core`]
/// Context-free, before any propagation), so the degradation rules —
/// parameter windows, the Electrical-tier requirement — reject
/// identically in both with NO separate `validate` edit needed.
fn power_subsystem_into_core(
    dto: PowerSubsystemDto,
    path: &str,
) -> Result<PowerSubsystem, CliError> {
    let pointing = pointing_into_core(dto.solar_array.pointing);
    let solar_array = SolarArraySpec::new(
        dto.solar_array.area_m2,
        dto.solar_array.cell_efficiency,
        pointing,
    )
    .map_err(|e| CliError::from(e).at(&format!("{path}/solar_array")))?;
    let battery = BatterySpec::new(
        dto.battery.capacity_wh,
        dto.battery.depth_of_discharge_limit,
        dto.battery.charge_efficiency,
        dto.battery.discharge_efficiency,
    )
    .map_err(|e| CliError::from(e).at(&format!("{path}/battery")))?;
    let transmit_loads_w: Vec<(String, f64)> = dto
        .loads
        .transmit_loads_w
        .into_iter()
        .map(|load| (load.name, load.power_w))
        .collect();
    let loads = LoadSpec::new(dto.loads.base_load_w, transmit_loads_w)
        .map_err(|e| CliError::from(e).at(&format!("{path}/loads")))?;
    let mut subsystem =
        PowerSubsystem::new(solar_array, battery, loads).map_err(|e| CliError::from(e).at(path))?;
    if let Some(electrical) = dto.electrical {
        let electrical_path = format!("{path}/electrical");
        let spec = electrical_into_core(electrical, &electrical_path)?;
        subsystem = subsystem
            .with_electrical(spec)
            .map_err(|e| CliError::from(e).at(&electrical_path))?;
    }
    if let Some(fidelity) = dto.fidelity {
        let fidelity_path = format!("{path}/fidelity");
        let tier = fidelity_into_core(&fidelity, &fidelity_path)?;
        subsystem = subsystem
            .with_fidelity(tier)
            .map_err(|e| CliError::from(e).at(&fidelity_path))?;
    }
    if let Some(initial_soc) = dto.initial_soc {
        subsystem = subsystem
            .with_initial_soc(initial_soc)
            .map_err(|e| CliError::from(e).at(&format!("{path}/initial_soc")))?;
    }
    if let Some(degradation) = dto.degradation {
        let degradation_path = format!("{path}/degradation");
        let spec = degradation_into_core(degradation, &degradation_path)?;
        // The aggregate re-validation (which enforces the P9
        // Electrical-tier-only rule) anchors at the degradation
        // pointer.
        subsystem = subsystem
            .with_degradation(spec)
            .map_err(|e| CliError::from(e).at(&degradation_path))?;
    }
    Ok(subsystem)
}

// ── Panels / attitude / eclipse / loads lowering ─────────────────────────────

/// Lower the panel list through the core validated constructors,
/// threading per-element JSON-pointer paths.
fn panels_into_core(dtos: Vec<PanelDto>, base_path: &str) -> Result<PanelArraySpec, CliError> {
    let panels: Vec<PanelSpec> = dtos
        .into_iter()
        .enumerate()
        .map(|(i, panel)| {
            PanelSpec::new(panel.name, panel.normal_b, panel.area_m2)
                .map_err(|e| CliError::from(e).at(&format!("{base_path}/{i}")))
        })
        .collect::<Result<_, _>>()?;
    PanelArraySpec::new(panels).map_err(|e| CliError::from(e).at(base_path))
}

/// Lower the optional attitude-telemetry block onto a shared
/// [`AttitudeSource`] (the comms C9 `attitude_into_core` idiom,
/// `operations/comms.rs`). Core is the SINGLE validation source:
/// channel lengths, strictly increasing times, unit quaternions
/// (within 1e-9), and the finite epoch all reject inside
/// [`TelemetryAttitudeSource::from_samples`]; errors anchor at `path`.
fn attitude_into_core(
    dto: AttitudeTelemetryDto,
    path: &str,
) -> Result<Arc<dyn AttitudeSource>, CliError> {
    let source = TelemetryAttitudeSource::from_samples(dto.times_s, dto.q_true_bi, dto.epoch_et_s)
        .map_err(|e| CliError::from(e).at(path))?;
    Ok(Arc::new(source))
}

/// Lower the eclipse-model string: absent defaults to `cylindrical`;
/// unknown strings reject at `/spec/eclipse_model` listing the
/// supported ids (the `environment/eclipse` single home).
fn eclipse_into_core(dto: Option<String>) -> Result<EclipseModel, CliError> {
    match dto {
        None => Ok(EclipseModel::Cylindrical),
        Some(value) => EclipseModel::parse(&value).ok_or_else(|| {
            CliError::validation(format!(
                "unknown eclipse_model '{value}': supported models are {}",
                EclipseModel::supported_ids().join(", ")
            ))
            .at("/spec/eclipse_model")
        }),
    }
}

/// Lower one half-open time window through the core `TimeInterval`
/// constructor; errors anchor at `path`.
fn window_into_core(window: &TimeWindowDto, path: &str) -> Result<TimeInterval, CliError> {
    TimeInterval::new(window.start_et_s, window.end_et_s).map_err(|e| CliError::from(e).at(path))
}

/// Lower one load source through the core P5 constructors; the
/// `comms_transmit` variant resolves its transmitter wattage in the
/// LOWERED subsystem's `LoadSpec` (so the power block lowers FIRST).
fn load_source_into_core(
    dto: LoadSourceDto,
    subsystem: &PowerSubsystem,
    path: &str,
) -> Result<LoadSource, CliError> {
    match dto {
        LoadSourceDto::Base { load_w } => {
            // Context-free mirror of the core `evaluate_base` rule
            // (`power/loads/timeline.rs`): the mode_schedule /
            // payload_duty variants validate in their core
            // constructors at lowering time, but the base variant has
            // no constructor — without this check a negative or
            // non-finite base load would pass `validate` and only
            // reject inside `run` AFTER the full propagation, with no
            // JSON-pointer anchor.
            if !load_w.is_finite() || load_w < 0.0 {
                return Err(CliError::validation(format!(
                    "base load_w must be a finite non-negative number, got {load_w}"
                ))
                .at(path));
            }
            Ok(LoadSource::Base { load_w })
        }
        LoadSourceDto::ModeSchedule { modes, schedule } => {
            let modes: Vec<(String, f64)> = modes
                .into_iter()
                .map(|mode| (mode.name, mode.load_w))
                .collect();
            let windows: Vec<ModeWindow> = schedule
                .into_iter()
                .map(|window| {
                    let interval = TimeInterval::new(window.start_et_s, window.end_et_s)
                        .map_err(|e| CliError::from(e).at(path))?;
                    ModeWindow::new(window.mode, interval).map_err(|e| CliError::from(e).at(path))
                })
                .collect::<Result<_, _>>()?;
            ModeScheduleSpec::new(modes, windows)
                .map(LoadSource::Modes)
                .map_err(|e| CliError::from(e).at(path))
        }
        LoadSourceDto::CommsTransmit {
            transmitter,
            schedule,
        } => {
            let intervals: Vec<TimeInterval> = schedule
                .iter()
                .map(|window| window_into_core(window, path))
                .collect::<Result<_, _>>()?;
            CommsTransmitSource::from_schedule(subsystem.loads(), &transmitter, intervals)
                .map(LoadSource::CommsTransmit)
                .map_err(|e| CliError::from(e).at(path))
        }
        LoadSourceDto::PayloadDuty {
            name,
            power_w,
            windows,
        } => {
            let windows: Vec<TimeInterval> = windows
                .iter()
                .map(|window| window_into_core(window, path))
                .collect::<Result<_, _>>()?;
            PayloadDutySource::new(name, power_w, windows)
                .map(LoadSource::PayloadDuty)
                .map_err(|e| CliError::from(e).at(path))
        }
    }
}

/// Lower the optional load-source list, threading per-element paths.
/// `None` passes `None` to the service (which defaults to a single
/// base source at the subsystem base load); an explicit EMPTY list is
/// legal (zero-load timeline). Duplicate FROZEN channel names
/// (`LoadSource::channel_name`, e.g. two `base` sources) reject here —
/// the context-free mirror of the `LoadTimeline::compose` rule, which
/// would otherwise only reject inside `run` AFTER the full
/// propagation, with no JSON-pointer anchor.
fn loads_into_core(
    dtos: Option<Vec<LoadSourceDto>>,
    subsystem: &PowerSubsystem,
    base_path: &str,
) -> Result<Option<Vec<LoadSource>>, CliError> {
    let Some(list) = dtos else {
        return Ok(None);
    };
    let mut sources: Vec<LoadSource> = Vec::with_capacity(list.len());
    for (i, dto) in list.into_iter().enumerate() {
        let source = load_source_into_core(dto, subsystem, &format!("{base_path}/{i}"))?;
        let name = source.channel_name();
        if sources.iter().any(|prior| prior.channel_name() == name) {
            return Err(CliError::validation(format!(
                "duplicate load channel name '{name}'"
            ))
            .at(&format!("{base_path}/{i}")));
        }
        sources.push(source);
    }
    Ok(Some(sources))
}

// ── Numeric structural checks ────────────────────────────────────────────────

/// Context-free tier-compatibility rules — the anchored transport
/// mirror of the core `PowerSimulationRequest::validate` rules (f)/(g)
/// (`power/simulation/service.rs`), which would otherwise only reject
/// inside `run` AFTER the full propagation, with no JSON-pointer
/// anchor. EXHAUSTIVE match on the closed [`PowerModelFidelity`] (no
/// wildcard arm): `EnergyBalance` requires no `attitude` and no
/// `panels` blocks (the energy tier is the frozen analytic C7 path —
/// attitude-driven incidence and multi-panel geometry are
/// Electrical-tier features); `Electrical` with `attitude` requires
/// `panels` (the default single panel carries a placeholder normal
/// that is meaningless under true attitude); a multi-panel array
/// without an attitude block is rejected (the analytic pointing
/// fallbacks carry one shared effective-normal incidence and would
/// over-collect power over multiple panels).
fn validate_tier_compatibility(
    subsystem: &PowerSubsystem,
    panels: Option<&PanelArraySpec>,
    attitude_present: bool,
) -> Result<(), CliError> {
    match subsystem.fidelity() {
        PowerModelFidelity::EnergyBalance => {
            if attitude_present {
                return Err(CliError::validation(
                    "attitude must be absent on the energy_balance fidelity tier: the energy \
                     tier is the frozen analytic C7 path — attitude-driven incidence is an \
                     electrical-tier feature"
                        .to_string(),
                )
                .at("/spec/attitude"));
            }
            if panels.is_some() {
                return Err(CliError::validation(
                    "panels must be absent on the energy_balance fidelity tier: the energy \
                     tier is the frozen analytic C7 path — multi-panel geometry is an \
                     electrical-tier feature"
                        .to_string(),
                )
                .at("/spec/panels"));
            }
        }
        PowerModelFidelity::Electrical => {
            if attitude_present && panels.is_none() {
                return Err(CliError::validation(
                    "panels must be present when attitude is provided: the default single \
                     panel carries a placeholder normal that is meaningless under true \
                     attitude"
                        .to_string(),
                )
                .at("/spec/panels"));
            }
        }
    }
    if let Some(panels) = panels
        && !attitude_present
        && panels.panels().len() > 1
    {
        return Err(CliError::validation(format!(
            "panels with {} panels requires an attitude block: the analytic pointing \
             fallbacks carry one shared effective-normal incidence and would over-collect \
             power over multiple panels",
            panels.panels().len()
        ))
        .at("/spec/panels"));
    }
    Ok(())
}

/// Check the sampling numbers: `sample_step_s` finite and strictly
/// positive; `time_span_et_s` (when present) finite with start strictly
/// before end.
fn validate_sampling(sample_step_s: f64, time_span_et_s: Option<[f64; 2]>) -> Result<(), CliError> {
    if !sample_step_s.is_finite() || sample_step_s <= 0.0 {
        return Err(CliError::validation(format!(
            "sample_step_s must be finite and strictly positive, got {sample_step_s}"
        ))
        .at("/spec/sample_step_s"));
    }
    if let Some([start, end]) = time_span_et_s
        && (!start.is_finite() || !end.is_finite() || start >= end)
    {
        return Err(CliError::validation(format!(
            "time_span_et_s endpoints must be finite with start strictly before end, got \
             [{start}, {end}]"
        ))
        .at("/spec/time_span_et_s"));
    }
    Ok(())
}

/// Check the optional orbit period (drives the per-orbit summary block
/// only): when present it must be finite and strictly positive.
fn validate_orbit_period(orbit_period_s: Option<f64>) -> Result<(), CliError> {
    if let Some(period) = orbit_period_s
        && (!period.is_finite() || period <= 0.0)
    {
        return Err(CliError::validation(format!(
            "orbit_period_s must be finite and strictly positive, got {period}"
        ))
        .at("/spec/orbit_period_s"));
    }
    Ok(())
}

// ── Output shaping ───────────────────────────────────────────────────────────

/// Flat per-sample mirror of one [`PowerTelemetry`] march sample. One
/// ndjson row per grid instant.
///
/// The four electrical columns (`battery_v`, `battery_i_a`, `bus_v`,
/// `shunt_p_w`) serialize as EXPLICIT nulls on the `EnergyBalance` tier
/// (no `skip_serializing_if`): rows stay self-describing with a fixed
/// column set — the comms `LinkBudgetRowDto` convention, mirroring the
/// telemetry's empty-Vec-means-absent electrical group. The three P9
/// degradation columns (`array_degradation_factor`,
/// `battery_capacity_factor`, `battery_fec`) follow the same rule:
/// EXPLICIT nulls whenever the run carried no degradation spec.
#[derive(Debug, Serialize)]
pub struct PowerRowDto {
    /// Sample time, absolute TDB seconds past J2000.
    pub t_et_s: f64,
    /// Battery state of charge in [0,1] over FULL capacity.
    pub soc: f64,
    /// Battery terminal voltage, V; null on the `EnergyBalance` tier.
    pub battery_v: Option<f64>,
    /// Battery current, A, positive = CHARGING (frozen sign); null on
    /// the `EnergyBalance` tier.
    pub battery_i_a: Option<f64>,
    /// Bus voltage, V; null on the `EnergyBalance` tier.
    pub bus_v: Option<f64>,
    /// Shunt-dissipated power, W; null on the `EnergyBalance` tier.
    pub shunt_p_w: Option<f64>,
    /// Delivered solar-array power, W.
    pub array_p_w: f64,
    /// Solar power incident on the array, W (pre-conversion).
    pub solar_incident_w: f64,
    /// Total SERVED load power, W (0 on shed steps in the Electrical
    /// tier).
    pub load_p_w: f64,
    /// Per-source REQUESTED loads, W: FROZEN channel name (`base`,
    /// `modes`, `comms:x`, `payload:y`) to this sample's draw; the
    /// same key set on every row.
    pub loads: serde_json::Map<String, Value>,
    /// Visible-sun fraction nu in [0,1] (1 fully lit, 0 umbra).
    pub shadow_fraction: f64,
    /// Array incidence factor in [0,1].
    pub incidence: f64,
    /// Load-shed flag (decision at step START, ZOH).
    pub shed: bool,
    /// P9 array degradation factor (dimensionless multiplier in
    /// (0,1], evaluated at step START); null when the run carried no
    /// degradation spec.
    pub array_degradation_factor: Option<f64>,
    /// P9 combined battery capacity factor (dimensionless multiplier
    /// in (0,1], evaluated at step START); null when the run carried
    /// no degradation spec.
    pub battery_capacity_factor: Option<f64>,
    /// P9 accumulated full-equivalent-cycle count at step START
    /// (non-decreasing; `battery_fec[0]` is the configured
    /// `initial_fec`); null when the run carried no degradation spec.
    pub battery_fec: Option<f64>,
}

/// Build the row for sample `i`. `electrical_group` /
/// `degradation_group` are the telemetry's empty-Vec-means-absent
/// group presences (per group, all channels populated iff any is —
/// the core validates all-or-none).
fn power_row(
    telemetry: &PowerTelemetry,
    electrical_group: bool,
    degradation_group: bool,
    i: usize,
) -> PowerRowDto {
    let mut loads = serde_json::Map::new();
    for channel in &telemetry.load_channels {
        loads.insert(channel.name.clone(), json!(channel.power_w[i]));
    }
    PowerRowDto {
        t_et_s: telemetry.times_s[i],
        soc: telemetry.soc[i],
        battery_v: electrical_group.then(|| telemetry.battery_v[i]),
        battery_i_a: electrical_group.then(|| telemetry.battery_i_a[i]),
        bus_v: electrical_group.then(|| telemetry.bus_v[i]),
        shunt_p_w: electrical_group.then(|| telemetry.shunt_p_w[i]),
        array_p_w: telemetry.array_p_w[i],
        solar_incident_w: telemetry.solar_incident_w[i],
        load_p_w: telemetry.load_p_w[i],
        loads,
        shadow_fraction: telemetry.shadow_fraction[i],
        incidence: telemetry.incidence[i],
        shed: telemetry.shed[i],
        array_degradation_factor: degradation_group
            .then(|| telemetry.array_degradation_factor[i]),
        battery_capacity_factor: degradation_group.then(|| telemetry.battery_capacity_factor[i]),
        battery_fec: degradation_group.then(|| telemetry.battery_fec[i]),
    }
}

/// Build the `simulate-power` output: one ndjson row per march sample
/// plus the top-level json with counts and the P6 metrics summary
/// (every number computed by the `analysis/power/metrics` single homes
/// — transport adds no arithmetic). `per_orbit` appears ONLY when the
/// spec carried `orbit_period_s`.
fn build_simulate_power_output(
    fidelity: &str,
    time_span: (f64, f64),
    soc_floor: f64,
    orbit_period_s: Option<f64>,
    telemetry: &PowerTelemetry,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    let n = telemetry.times_s.len();
    // Group presences per the empty-Vec-means-absent telemetry
    // convention (each group validated all-or-none by the core).
    let electrical_group = !telemetry.battery_v.is_empty();
    let degradation_group = !telemetry.array_degradation_factor.is_empty();
    let rows: Vec<Value> = (0..n)
        .map(|i| {
            serde_json::to_value(power_row(telemetry, electrical_group, degradation_group, i))
                .map_err(CliError::from)
        })
        .collect::<Result<_, _>>()?;

    // P6 metrics — the analysis single homes, never re-derived here.
    let min_soc = min_soc(telemetry).map_err(CliError::from)?;
    let dod_margin = dod_margin(telemetry, soc_floor).map_err(CliError::from)?;
    let fec = battery_throughput_fec(telemetry).map_err(CliError::from)?;
    let worst_eclipse_json = match worst_eclipse(telemetry).map_err(CliError::from)? {
        Some(stats) => json!({
            "count": stats.count,
            "worst_duration_s": stats.worst_duration_s,
            "worst_depth": stats.worst_depth,
            "worst_start_et_s": stats.worst_start_et_s,
            "worst_end_et_s": stats.worst_end_et_s,
        }),
        None => Value::Null,
    };
    let energy_shares: Vec<Value> = per_source_energy_shares(telemetry)
        .map_err(CliError::from)?
        .iter()
        .map(|share| {
            json!({
                "name": share.name,
                "energy_wh": share.energy_wh,
                "fraction": share.fraction,
            })
        })
        .collect();
    let shed_events: Vec<Value> = telemetry
        .shed_events
        .iter()
        .map(|event| json!({ "start_et_s": event.start_et_s, "end_et_s": event.end_et_s }))
        .collect();
    let shed_step_count = telemetry.shed.iter().filter(|&&shed| shed).count();

    let mut summary = json!({
        "min_soc": {
            "soc": min_soc.soc,
            "epoch_et_s": min_soc.epoch_et_s,
            "sample_index": min_soc.sample_index,
        },
        "dod_margin": dod_margin,
        "battery_throughput_fec": fec,
        "worst_eclipse": worst_eclipse_json,
        "energy_shares": energy_shares,
        "shed_events": shed_events,
        "shed_step_count": shed_step_count,
    });
    if let Some(period) = orbit_period_s {
        let per_orbit: Vec<Value> = per_orbit_energy_balance(telemetry, period)
            .map_err(|e| CliError::from(e).at("/spec/orbit_period_s"))?
            .iter()
            .map(|orbit| {
                json!({
                    "orbit_index": orbit.orbit_index,
                    "start_et_s": orbit.start_et_s,
                    "end_et_s": orbit.end_et_s,
                    "array_wh": orbit.array_wh,
                    "load_wh": orbit.load_wh,
                    "net_wh": orbit.net_wh,
                })
            })
            .collect();
        summary
            .as_object_mut()
            .expect("the summary literal is an object")
            .insert("per_orbit".to_string(), json!(per_orbit));
    }

    let json = json!({
        "ok": true,
        "operation": "simulate-power",
        "fidelity": fidelity,
        "sample_count": n,
        // P9 column-discovery flag for ndjson consumers: true iff the
        // per-row degradation columns carry values (they serialize as
        // explicit nulls otherwise).
        "degradation_modeled": degradation_group,
        "time_span_et_s": [time_span.0, time_span.1],
        "summary": summary,
    });
    Ok(match projection {
        OutputProjection::CanonicalJson => OperationOutput::single(json),
        OutputProjection::NdjsonRows => OperationOutput::row_stream(true, rows),
    })
}

// ── Run ──────────────────────────────────────────────────────────────────────

/// Deserialize, lower, run, and shape the `simulate-power` operation.
///
/// Lowering order (validate-parity): the power / panels / attitude /
/// eclipse / loads blocks, the tier-compatibility rules, and the
/// numeric checks run BEFORE the propagation, so `run` rejects
/// everything `validate` rejects, identically, pre-propagation. The march span defaults to the
/// propagated trajectory's absolute span; the trajectory's frame
/// origin must be a central body (the frozen comms let-else guard —
/// the shadow/solar geometry assumes the occulting body sits at the
/// trajectory frame origin).
fn run_simulate_power(
    spec: Value,
    ctx: Context<'_>,
    backend: Backend,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    require_full_backend("simulate-power", backend)?;
    let dto: SimulatePowerDto =
        serde_json::from_value(spec).map_err(|e| CliError::from(e).at("/spec"))?;

    // Context-free lowering FIRST (validate-parity). The power block
    // lowers before the loads: the comms_transmit source resolves its
    // transmitter wattage in the lowered subsystem's LoadSpec.
    let subsystem = power_subsystem_into_core(dto.power, "/spec/power")?;
    let panels = dto
        .panels
        .map(|panels| panels_into_core(panels, "/spec/panels"))
        .transpose()?;
    let attitude: Option<Arc<dyn AttitudeSource>> = dto
        .attitude
        .map(|attitude| attitude_into_core(attitude, "/spec/attitude"))
        .transpose()?;
    validate_tier_compatibility(&subsystem, panels.as_ref(), attitude.is_some())?;
    let eclipse_model = eclipse_into_core(dto.eclipse_model)?;
    let loads = loads_into_core(dto.loads, &subsystem, "/spec/loads")?;
    validate_sampling(dto.sample_step_s, dto.time_span_et_s)?;
    validate_orbit_period(dto.orbit_period_s)?;

    // Capture the summary inputs BEFORE moving the subsystem into the
    // request: soc_floor (the BatterySpec single home) and the
    // fidelity output string.
    let soc_floor = subsystem.battery().soc_floor();
    let fidelity = fidelity_as_str(subsystem.fidelity());

    let (trajectory, scenario) =
        run_simulation_trajectory(dto.propagation, "/spec/propagation", ctx.clone())?;
    drop(scenario);
    // The frozen comms let-else guard: the power march's shadow/solar
    // geometry assumes the occulting body sits at the trajectory frame
    // origin.
    let FrameOrigin::CentralBody(central_body) = trajectory.frame().origin.clone() else {
        return Err(CliError::validation(format!(
            "simulate-power requires the propagated trajectory's frame origin to be a central \
             body (FrameOrigin::CentralBody), got frame origin {:?}",
            trajectory.frame().origin
        ))
        .at("/spec/propagation"));
    };
    let time_span = match dto.time_span_et_s {
        Some([start, end]) => (start, end),
        None => absolute_trajectory_span(&trajectory)?,
    };

    let request = PowerSimulationRequest {
        // Trajectory implements StateProvider (J2000 km, km/s).
        state_provider: Arc::new(trajectory),
        central_body: central_body.as_str().to_string(),
        time_span,
        step_s: dto.sample_step_s,
        power: Some(subsystem),
        spacecraft: None,
        attitude,
        panels,
        eclipse_model,
        loads,
    };
    let response = PowerSimulationService::simulate(request, ctx).map_err(CliError::from)?;
    build_simulate_power_output(
        fidelity,
        time_span,
        soc_floor,
        dto.orbit_period_s,
        &response.telemetry,
        projection,
    )
}

// ── Dispatch entry point ─────────────────────────────────────────────────────

/// Route a power operation by name (the canonical-JSON projection).
pub fn run(
    operation: &str,
    spec: Value,
    ctx: Context<'_>,
    backend: Backend,
) -> Result<OperationOutput, CliError> {
    run_with_projection(
        operation,
        spec,
        ctx,
        backend,
        OutputProjection::CanonicalJson,
    )
}

/// Route a power operation by name while constructing only the
/// selected output projection.
pub(crate) fn run_with_projection(
    operation: &str,
    spec: Value,
    ctx: Context<'_>,
    backend: Backend,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    match operation {
        "simulate-power" => run_simulate_power(spec, ctx, backend, projection),
        other => Err(CliError::unsupported(format!(
            "operation '{other}' is not a power operation"
        ))),
    }
}

// ── Validation ───────────────────────────────────────────────────────────────

/// Validate a power spec by running the Context-free part of the
/// lowering chain — deserialization, the power / panels / attitude /
/// eclipse / loads structural constructors (the `comms_transmit`
/// source CAN lower here because its wattage resolves in the spec's
/// own power block), the tier-compatibility rules
/// ([`validate_tier_compatibility`]), the duplicate-load-channel and
/// base-load rules of the loads lowering, and the numeric checks —
/// *without* propagating or resolving the environment.
///
/// Documented run-only checks: the SPICE backend gate, the propagation
/// itself, the frame-origin guard, the body-registry lookups (central
/// body and sun), and the provider/attitude span-containment rules of
/// the core `PowerSimulationRequest::validate`.
pub fn validate(operation: &str, spec: Value) -> Result<(), CliError> {
    match operation {
        "simulate-power" => {
            let dto: SimulatePowerDto =
                serde_json::from_value(spec).map_err(|e| CliError::from(e).at("/spec"))?;
            let subsystem = power_subsystem_into_core(dto.power, "/spec/power")?;
            let panels = dto
                .panels
                .map(|panels| panels_into_core(panels, "/spec/panels"))
                .transpose()?;
            let attitude_present = dto.attitude.is_some();
            if let Some(attitude) = dto.attitude {
                attitude_into_core(attitude, "/spec/attitude")?;
            }
            validate_tier_compatibility(&subsystem, panels.as_ref(), attitude_present)?;
            eclipse_into_core(dto.eclipse_model)?;
            loads_into_core(dto.loads, &subsystem, "/spec/loads")?;
            validate_sampling(dto.sample_step_s, dto.time_span_et_s)?;
            validate_orbit_period(dto.orbit_period_s)?;
            // Lower the scenario / options / spacecraft / state constructors.
            analysis_simulation_into_core(dto.propagation, "/spec/propagation")?;
            Ok(())
        }
        other => Err(CliError::unsupported(format!(
            "operation '{other}' is not a power operation"
        ))),
    }
}

// ── Examples ─────────────────────────────────────────────────────────────────

/// Canonical example envelopes for the power operations.
pub fn example(operation: &str) -> Option<Value> {
    match operation {
        "simulate-power" => Some(simulate_power_example()),
        _ => None,
    }
}

/// Canonical `simulate-power` example: the shared circular LEO
/// propagation block marched on the ELECTRICAL fidelity tier — a full
/// electrical spec (triple-junction-like cell, 20x8 array, flat-plate
/// thermal model, 8s3p Li-ion pack with a monotone five-point voc
/// curve, peak-power-tracking EPS) plus a four-source load timeline
/// (base, a two-mode schedule, an `x-tx` comms transmit window
/// resolving in `loads.transmit_loads_w`, and an imager payload duty
/// window). `orbit_period_s` enables the per-orbit summary block; the
/// conical eclipse model exercises the penumbra path.
fn simulate_power_example() -> Value {
    json!({
        "schema_version": "1",
        "operation": "simulate-power",
        "spec": {
            "propagation": crate::operations::analysis::leo_propagation_block(),
            "power": {
                "solar_array": {
                    "area_m2": 4.0,
                    "cell_efficiency": 0.3,
                    "pointing": { "type": "sun_tracking" }
                },
                "battery": {
                    "capacity_wh": 420.0,
                    "depth_of_discharge_limit": 0.8,
                    "charge_efficiency": 0.95,
                    "discharge_efficiency": 0.92
                },
                "loads": {
                    "base_load_w": 150.0,
                    "transmit_loads_w": [{ "name": "x-tx", "power_w": 80.0 }]
                },
                "electrical": {
                    "solar_cell": {
                        "voc_v": 2.7,
                        "isc_a": 0.52,
                        "vmp_v": 2.4,
                        "imp_a": 0.5,
                        "g_ref_w_m2": 1361.0,
                        "t_ref_k": 298.15,
                        "alpha_isc_a_per_k": 0.00032,
                        "beta_voc_v_per_k": -0.0062
                    },
                    "array_circuit": { "cells_per_string": 20, "strings": 8 },
                    "array_thermal": {
                        "absorptivity": 0.92,
                        "emissivity_effective": 0.85,
                        "sink_temperature_k": 3.0,
                        "areal_heat_capacity_j_per_m2_k": 9000.0
                    },
                    "battery_cell": {
                        "voc_points": [
                            [0.0, 3.0],
                            [0.25, 3.45],
                            [0.5, 3.7],
                            [0.75, 3.95],
                            [1.0, 4.2]
                        ],
                        "r_int_ohm": 0.05,
                        "capacity_ah": 5.2,
                        "coulombic_efficiency": 0.99
                    },
                    "battery_pack": { "series": 8, "parallel": 3 },
                    "eps": {
                        "topology": {
                            "type": "peak_power_tracking",
                            "mppt_efficiency": 0.97
                        },
                        "harness_efficiency": 0.98,
                        "soc_taper_start": 0.9
                    }
                }
            },
            "eclipse_model": "conical",
            "loads": [
                { "type": "base", "load_w": 150.0 },
                {
                    "type": "mode_schedule",
                    "modes": [
                        { "name": "safe", "load_w": 20.0 },
                        { "name": "science", "load_w": 60.0 }
                    ],
                    "schedule": [
                        { "mode": "science", "start_et_s": 300.0, "end_et_s": 900.0 },
                        { "mode": "safe", "start_et_s": 900.0, "end_et_s": 1500.0 }
                    ]
                },
                {
                    "type": "comms_transmit",
                    "transmitter": "x-tx",
                    "schedule": [{ "start_et_s": 1800.0, "end_et_s": 2400.0 }]
                },
                {
                    "type": "payload_duty",
                    "name": "imager",
                    "power_w": 45.0,
                    "windows": [{ "start_et_s": 600.0, "end_et_s": 1200.0 }]
                }
            ],
            "orbit_period_s": 5431.0,
            "sample_step_s": 30.0
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::ErrorKind;

    fn example_spec() -> Value {
        simulate_power_example()["spec"].clone()
    }

    #[test]
    fn simulate_power_example_deserializes_and_validates() {
        let dto: SimulatePowerDto = serde_json::from_value(example_spec())
            .expect("canonical example spec should deserialize into the mirror DTO");
        assert!(dto.power.electrical.is_some(), "example is electrical-tier");
        validate("simulate-power", example_spec()).expect("canonical example spec should validate");
    }

    #[test]
    fn validate_rejects_unknown_fidelity_string() {
        let mut spec = example_spec();
        spec["power"]["fidelity"] = json!("quantum");
        let err = validate("simulate-power", spec).expect_err("unknown fidelity must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/power/fidelity"));
        assert!(
            err.message.contains("energy_balance") && err.message.contains("electrical"),
            "message must list both accepted values, got: {}",
            err.message
        );
    }

    #[test]
    fn unknown_operation_is_unsupported() {
        let err = validate("simulate-flux-capacitor", json!({}))
            .expect_err("unknown operation must be unsupported");
        assert_eq!(err.kind, ErrorKind::Unsupported);
    }

    /// A minimal two-sample attitude-telemetry block (identity
    /// body-to-inertial quaternions, scalar-first Hamilton).
    fn attitude_block() -> Value {
        json!({
            "times_s": [0.0, 20000.0],
            "q_true_bi": [[1.0, 0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]],
            "epoch_et_s": 0.0
        })
    }

    fn panel_block(name: &str, normal_b: [f64; 3]) -> Value {
        json!({ "name": name, "normal_b": normal_b, "area_m2": 1.0 })
    }

    // Context-free tier/loads rules: everything below must reject in
    // `validate` (anchored), not only inside `run` after propagation.

    #[test]
    fn validate_rejects_attitude_on_energy_balance_tier() {
        let mut spec = example_spec();
        spec["power"]
            .as_object_mut()
            .expect("power block")
            .remove("electrical");
        spec["attitude"] = attitude_block();
        let err = validate("simulate-power", spec)
            .expect_err("energy_balance tier with an attitude block must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/attitude"));
    }

    #[test]
    fn validate_rejects_panels_on_energy_balance_tier() {
        let mut spec = example_spec();
        spec["power"]
            .as_object_mut()
            .expect("power block")
            .remove("electrical");
        spec["panels"] = json!([panel_block("px", [1.0, 0.0, 0.0])]);
        let err = validate("simulate-power", spec)
            .expect_err("energy_balance tier with a panels block must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/panels"));
    }

    #[test]
    fn validate_rejects_attitude_without_panels() {
        let mut spec = example_spec();
        spec["attitude"] = attitude_block();
        let err = validate("simulate-power", spec)
            .expect_err("an attitude block without panels must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/panels"));
    }

    #[test]
    fn validate_rejects_multi_panel_array_without_attitude() {
        let mut spec = example_spec();
        spec["panels"] = json!([
            panel_block("px", [1.0, 0.0, 0.0]),
            panel_block("py", [0.0, 1.0, 0.0]),
        ]);
        let err = validate("simulate-power", spec)
            .expect_err("a multi-panel array without attitude must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/panels"));
    }

    #[test]
    fn validate_rejects_negative_base_load() {
        let mut spec = example_spec();
        spec["loads"][0] = json!({ "type": "base", "load_w": -5.0 });
        let err = validate("simulate-power", spec)
            .expect_err("a negative base load must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/loads/0"));
        assert!(
            err.message.contains("finite non-negative"),
            "message must state the rule, got: {}",
            err.message
        );
    }

    #[test]
    fn base_load_lowering_rejects_non_finite_values() {
        // JSON cannot carry NaN/inf (serde_json rejects them), so the
        // non-finite arm is exercised through the lowering helper the
        // way `run`/`validate` call it.
        let subsystem = power_subsystem_into_core(
            serde_json::from_value(example_spec()["power"].clone())
                .expect("power DTO should deserialize"),
            "/spec/power",
        )
        .expect("example power block should lower");
        for load_w in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let err = load_source_into_core(
                LoadSourceDto::Base { load_w },
                &subsystem,
                "/spec/loads/0",
            )
            .expect_err("a non-finite base load must be rejected");
            assert_eq!(err.kind, ErrorKind::Validation);
            assert_eq!(err.path.as_deref(), Some("/spec/loads/0"));
        }
    }

    // ── P9 degradation transport tests ──────────────────────────────────────

    /// A full degradation block: mission start epoch, annual-rate
    /// array fade, calendar+cycle battery fade with prior FEC history.
    fn degradation_block() -> Value {
        json!({
            "mission_start_et_s": 0.0,
            "array": { "type": "annual_rate", "rate_per_year": 0.02 },
            "battery": {
                "calendar_fade_per_year": 0.01,
                "cycle_fade_per_fec": 5e-5,
                "initial_fec": 120.0
            }
        })
    }

    /// MILESTONE KEY TEST (P9 transport): a full envelope spec with a
    /// degradation block (on the electrical-tier example) passes the
    /// Context-free `validate` — for both array model variants.
    #[test]
    fn validate_accepts_degradation_block() {
        let mut spec = example_spec();
        spec["power"]["degradation"] = degradation_block();
        validate("simulate-power", spec).expect("degradation-carrying spec should validate");

        // The bol/eol variant lowers through the same chain.
        let mut spec = example_spec();
        spec["power"]["degradation"] = json!({
            "mission_start_et_s": 3.15576e8,
            "array": {
                "type": "bol_eol",
                "bol_factor": 1.0,
                "eol_factor": 0.85,
                "eol_years": 15.0
            }
        });
        validate("simulate-power", spec).expect("bol/eol degradation spec should validate");
    }

    #[test]
    fn validate_rejects_unknown_degradation_field() {
        let mut spec = example_spec();
        let mut block = degradation_block();
        block
            .as_object_mut()
            .expect("degradation block is an object")
            .insert("bogus".to_string(), json!(1.0));
        spec["power"]["degradation"] = block;
        let err = validate("simulate-power", spec)
            .expect_err("an unknown degradation field must be rejected (deny_unknown_fields)");
        assert_eq!(err.kind, ErrorKind::Parse);
        assert_eq!(err.path.as_deref(), Some("/spec"));
        assert!(
            err.message.contains("bogus"),
            "message must name the unknown field, got: {}",
            err.message
        );
    }

    /// An array fade rate of exactly 1.0 rejects (the core half-open
    /// [0, 1) fade-rate window) ANCHORED at the array pointer — not
    /// the aggregate degradation pointer.
    #[test]
    fn validate_rejects_unit_array_fade_rate_at_array_pointer() {
        let mut spec = example_spec();
        spec["power"]["degradation"] = json!({
            "mission_start_et_s": 0.0,
            "array": { "type": "annual_rate", "rate_per_year": 1.0 }
        });
        let err = validate("simulate-power", spec)
            .expect_err("an array fade rate of 1.0 must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(
            err.path.as_deref(),
            Some("/spec/power/degradation/array")
        );
        assert!(
            err.message.contains("rate_per_year"),
            "message must name the field, got: {}",
            err.message
        );
    }

    /// Degradation on an EnergyBalance-tier subsystem rejects (the P9
    /// Electrical-tier-only rule, enforced by the core
    /// `PowerSubsystem::validate` through `with_degradation`) anchored
    /// at the subsystem's degradation pointer. Because `validate`
    /// mirrors `run` through the same Context-free
    /// `power_subsystem_into_core` chain, `run` rejects this
    /// identically BEFORE propagating.
    #[test]
    fn validate_rejects_degradation_on_energy_balance_tier() {
        let mut spec = example_spec();
        spec["power"]
            .as_object_mut()
            .expect("power block")
            .remove("electrical");
        spec["power"]["degradation"] = degradation_block();
        let err = validate("simulate-power", spec)
            .expect_err("degradation on the energy_balance tier must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/power/degradation"));
        assert!(
            err.message.contains("mission-life degradation requires"),
            "message must state the tier rule, got: {}",
            err.message
        );
    }

    /// Battery degradation parameter errors anchor at the battery
    /// pointer with the core field-naming message.
    #[test]
    fn validate_rejects_negative_initial_fec_at_battery_pointer() {
        let mut spec = example_spec();
        spec["power"]["degradation"] = json!({
            "mission_start_et_s": 0.0,
            "battery": {
                "calendar_fade_per_year": 0.01,
                "cycle_fade_per_fec": 5e-5,
                "initial_fec": -1.0
            }
        });
        let err = validate("simulate-power", spec)
            .expect_err("a negative initial_fec must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(
            err.path.as_deref(),
            Some("/spec/power/degradation/battery")
        );
        assert!(
            err.message.contains("initial_fec"),
            "message must name the field, got: {}",
            err.message
        );
    }

    /// The P9 row columns and the `degradation_modeled` flag follow
    /// the telemetry group presence: explicit nulls + `false` when the
    /// group is absent, values + `true` when present.
    #[test]
    fn output_rows_carry_degradation_columns_by_group_presence() {
        use native_core::analysis::power::PowerTelemetry;

        let base = PowerTelemetry {
            times_s: vec![0.0, 10.0],
            soc: vec![1.0, 0.9],
            array_p_w: vec![100.0, 100.0],
            solar_incident_w: vec![400.0, 400.0],
            load_p_w: vec![50.0, 50.0],
            shadow_fraction: vec![1.0, 1.0],
            incidence: vec![1.0, 1.0],
            shed: vec![false, false],
            ..PowerTelemetry::default()
        };

        // Group absent: explicit nulls, flag false.
        let out = build_simulate_power_output(
            "electrical",
            (0.0, 10.0),
            0.2,
            None,
            &base,
            OutputProjection::CanonicalJson,
        )
        .expect("output should build");
        assert_eq!(out.json["degradation_modeled"], json!(false));
        assert_eq!(out.json["ok"], json!(true), "ok framing stays untouched");
        let rows = build_simulate_power_output(
            "electrical",
            (0.0, 10.0),
            0.2,
            None,
            &base,
            OutputProjection::NdjsonRows,
        )
        .expect("row output should build")
        .rows
        .expect("the row projection carries rows");
        for row in &rows {
            for column in [
                "array_degradation_factor",
                "battery_capacity_factor",
                "battery_fec",
            ] {
                assert!(
                    row.get(column).expect("fixed column set").is_null(),
                    "column {column} must be an explicit null when the group is absent"
                );
            }
        }

        // Group present: per-sample values, flag true.
        let degraded = PowerTelemetry {
            array_degradation_factor: vec![1.0, 0.98],
            battery_capacity_factor: vec![1.0, 0.99],
            battery_fec: vec![120.0, 120.5],
            ..base
        };
        let out = build_simulate_power_output(
            "electrical",
            (0.0, 10.0),
            0.2,
            None,
            &degraded,
            OutputProjection::CanonicalJson,
        )
        .expect("output should build");
        assert_eq!(out.json["degradation_modeled"], json!(true));
        let rows = build_simulate_power_output(
            "electrical",
            (0.0, 10.0),
            0.2,
            None,
            &degraded,
            OutputProjection::NdjsonRows,
        )
        .expect("row output should build")
        .rows
        .expect("the row projection carries rows");
        assert_eq!(rows[1]["array_degradation_factor"], json!(0.98));
        assert_eq!(rows[1]["battery_capacity_factor"], json!(0.99));
        assert_eq!(rows[1]["battery_fec"], json!(120.5));
    }

    #[test]
    fn validate_rejects_duplicate_load_channel_names() {
        let mut spec = example_spec();
        let loads = spec["loads"].as_array_mut().expect("loads array");
        let duplicate_index = loads.len();
        loads.push(json!({ "type": "base", "load_w": 10.0 }));
        let err = validate("simulate-power", spec)
            .expect_err("two base load sources must be rejected (duplicate channel 'base')");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(
            err.path.as_deref(),
            Some(format!("/spec/loads/{duplicate_index}").as_str())
        );
        assert!(
            err.message.contains("duplicate load channel name 'base'"),
            "message must name the duplicate channel, got: {}",
            err.message
        );
    }
}
