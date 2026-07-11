//! P8 `simulate-power` mirror DTOs (owner: package `p8-config-transport`).
//!
//! Serde mirror of the power-simulation spec envelope. Like every DTO
//! family, structural validation is delegated to the `native_core`
//! validated constructors during lowering; this module does only
//! string-enum parsing.
//!
//! FROZEN conventions the DTO carries: units power W / battery
//! energy Wh / capacity Ah / voltage V / current A / temperature K; SoC
//! in [0,1] over FULL capacity (`soc_floor = 1 - depth_of_discharge_limit`);
//! battery current positive = CHARGING; all epochs absolute TDB `et`
//! seconds past J2000; the `EnergyBalance` tier output carries null
//! electrical channels.

use serde::Deserialize;

use crate::dto::{analysis::AnalysisPropagationDto, comms::AttitudeTelemetryDto};

/// Top-level mirror DTO for the `simulate-power` operation (P8): march
/// the spacecraft electrical power subsystem over a propagated
/// trajectory.
///
/// The attitude block REUSES the comms C9 [`AttitudeTelemetryDto`]
/// single home (`dto/comms.rs`) — there is deliberately no second
/// attitude DTO in this crate.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct SimulatePowerDto {
    /// Trajectory-producing propagation inputs (the shared
    /// propagate-then-analyze block).
    pub propagation: AnalysisPropagationDto,
    /// Power subsystem (solar array, battery, loads, optional
    /// electrical spec, fidelity tier, initial SoC).
    pub power: PowerSubsystemDto,
    /// Optional per-panel geometry (body-frame unit normals); absent
    /// means the service's default single panel from the legacy
    /// solar-array area.
    #[serde(default)]
    pub panels: Option<Vec<PanelDto>>,
    /// Optional attitude telemetry driving attitude-first incidence
    /// (the comms C9 single home; quaternions scalar-first Hamilton
    /// body-to-inertial). Absent means the analytic pointing fallback.
    #[serde(default)]
    pub attitude: Option<AttitudeTelemetryDto>,
    /// Shadow-geometry model: `"cylindrical"` (the default) or
    /// `"conical"` (single home: `environment/eclipse`).
    #[serde(default)]
    pub eclipse_model: Option<String>,
    /// Optional load sources composed onto the march grid (the P5
    /// timeline). Absent means a single base source at the subsystem
    /// base load; an EXPLICIT empty list is legal (zero-load timeline).
    #[serde(default)]
    pub loads: Option<Vec<LoadSourceDto>>,
    /// Optional `[start_et_s, end_et_s]` window (absolute TDB et;
    /// defaults to the propagated trajectory span).
    #[serde(default)]
    pub time_span_et_s: Option<[f64; 2]>,
    /// ZOH march grid step, seconds (defaults to 10.0).
    #[serde(default = "default_sample_step_s")]
    pub sample_step_s: f64,
    /// Optional orbit period, seconds: drives the per-orbit summary
    /// block ONLY (absent means no per-orbit block).
    #[serde(default)]
    pub orbit_period_s: Option<f64>,
}

fn default_sample_step_s() -> f64 {
    10.0
}

/// Mirror of [`native_core::mission::power::PowerSubsystem`]: the P3
/// spec surface (legacy solar array / battery / loads plus the optional
/// electrical spec, the fidelity tier string, and the initial SoC).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct PowerSubsystemDto {
    /// Legacy solar array (area, cell efficiency, analytic pointing).
    pub solar_array: SolarArrayDto,
    /// Battery (capacity Wh, DoD limit, charge/discharge efficiencies).
    pub battery: BatteryDto,
    /// Electrical loads (base W plus named transmit loads).
    pub loads: LoadSpecDto,
    /// Optional P3 electrical spec; attaching it selects the
    /// `Electrical` fidelity tier (unless `fidelity` overrides).
    #[serde(default)]
    pub electrical: Option<ElectricalPowerDto>,
    /// Optional explicit fidelity tier: `"energy_balance"` or
    /// `"electrical"` (the closed `PowerModelFidelity` enum).
    #[serde(default)]
    pub fidelity: Option<String>,
    /// Optional initial state of charge at march start, in [0,1] over
    /// FULL capacity (defaults to 1.0 — battery starts full).
    #[serde(default)]
    pub initial_soc: Option<f64>,
    /// Optional P9 mission-life degradation block. Absent means ZERO
    /// degradation (bit-identical to a run that never mentioned
    /// degradation). Requires the `Electrical` fidelity tier — the
    /// core `PowerSubsystem` validation rejects a degradation block on
    /// `energy_balance` (the bit-frozen C7 path).
    #[serde(default)]
    pub degradation: Option<DegradationDto>,
}

/// Mirror of [`native_core::mission::power::SolarArraySpec`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct SolarArrayDto {
    /// Collecting area, m^2.
    pub area_m2: f64,
    /// Cell efficiency, fraction in (0, 1].
    pub cell_efficiency: f64,
    /// Analytic pointing model; absent defaults to `sun_tracking`.
    #[serde(default)]
    pub pointing: Option<PointingDto>,
}

/// Mirror of [`native_core::mission::power::SolarArrayPointing`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum PointingDto {
    /// Ideal sun tracking: incidence exactly 1.0 whenever sunlit.
    SunTracking,
    /// Array normal fixed on LVLH axes (frozen M4 RSW triad: x radial,
    /// y along-track, z orbit-normal).
    BodyFixedLvlh {
        /// Array normal, LVLH-frame unit vector (unit within 1e-9).
        normal_lvlh: [f64; 3],
    },
}

/// Mirror of [`native_core::mission::power::BatterySpec`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct BatteryDto {
    /// Battery capacity, Wh.
    pub capacity_wh: f64,
    /// Depth-of-discharge limit, fraction in (0, 1]
    /// (`soc_floor = 1 - depth_of_discharge_limit`).
    pub depth_of_discharge_limit: f64,
    /// Charge efficiency, fraction in (0, 1].
    pub charge_efficiency: f64,
    /// Discharge efficiency, fraction in (0, 1].
    pub discharge_efficiency: f64,
}

/// Mirror of [`native_core::mission::power::LoadSpec`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct LoadSpecDto {
    /// Constant base (housekeeping) load, W.
    pub base_load_w: f64,
    /// Named per-transmitter transmit loads, W (`comms_transmit` load
    /// sources resolve their wattage here by transmitter name).
    #[serde(default)]
    pub transmit_loads_w: Vec<TransmitLoadDto>,
}

/// One named transmit load: transmitter name plus its draw in W.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct TransmitLoadDto {
    /// Transmitter name (unique within the load spec).
    pub name: String,
    /// Transmit load, W.
    pub power_w: f64,
}

/// Mirror of [`native_core::mission::power::ElectricalPowerSpec`]: the
/// P3 electrical component specs (IV-curve solar cell/circuit, optional
/// array thermal model, equivalent-circuit battery cell/pack, EPS bus).
///
/// Frozen units: power W, battery energy Wh, capacity Ah, voltage V,
/// current A, temperature K.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct ElectricalPowerDto {
    /// Solar-cell IV-curve reference points.
    pub solar_cell: SolarCellDto,
    /// Array circuit (cells-per-string x strings).
    pub array_circuit: ArrayCircuitDto,
    /// Optional lumped array thermal model; absent holds the array at
    /// the cell reference temperature.
    #[serde(default)]
    pub array_thermal: Option<ArrayThermalDto>,
    /// Equivalent-circuit battery cell.
    pub battery_cell: BatteryCellDto,
    /// Battery pack (series x parallel).
    pub battery_pack: BatteryPackDto,
    /// EPS bus (topology, harness efficiency, charge-taper window).
    pub eps: EpsDto,
}

/// Mirror of [`native_core::mission::power::SolarCellSpec`] (all eight
/// reference-condition parameters required).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct SolarCellDto {
    /// Open-circuit voltage at reference conditions, V.
    pub voc_v: f64,
    /// Short-circuit current at reference conditions, A.
    pub isc_a: f64,
    /// Maximum-power-point voltage at reference conditions, V.
    pub vmp_v: f64,
    /// Maximum-power-point current at reference conditions, A.
    pub imp_a: f64,
    /// Reference irradiance, W/m^2.
    pub g_ref_w_m2: f64,
    /// Reference temperature, K.
    pub t_ref_k: f64,
    /// Short-circuit-current temperature coefficient, A/K.
    pub alpha_isc_a_per_k: f64,
    /// Open-circuit-voltage temperature coefficient, V/K.
    pub beta_voc_v_per_k: f64,
}

/// Mirror of [`native_core::mission::power::ArrayCircuitSpec`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct ArrayCircuitDto {
    /// Series cells per string.
    pub cells_per_string: u32,
    /// Parallel strings.
    pub strings: u32,
}

/// Mirror of [`native_core::mission::power::ArrayThermalSpec`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct ArrayThermalDto {
    /// Solar absorptivity, fraction in (0, 1].
    pub absorptivity: f64,
    /// Effective emissivity, fraction.
    pub emissivity_effective: f64,
    /// Radiative sink temperature, K.
    pub sink_temperature_k: f64,
    /// Areal heat capacity, J/(m^2 K).
    pub areal_heat_capacity_j_per_m2_k: f64,
}

/// Mirror of [`native_core::mission::power::BatteryCellSpec`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct BatteryCellDto {
    /// Open-circuit-voltage curve as `(soc, voc_v)` pairs: soc strictly
    /// increasing from exactly 0.0 to exactly 1.0, voc monotone
    /// non-decreasing (core validation).
    pub voc_points: Vec<[f64; 2]>,
    /// Internal resistance, ohm (0.0 legal — lossless idealization).
    pub r_int_ohm: f64,
    /// Cell capacity, Ah.
    pub capacity_ah: f64,
    /// Coulombic efficiency, fraction in (0, 1]; absent resolves to the
    /// ideal 1.0.
    #[serde(default)]
    pub coulombic_efficiency: Option<f64>,
}

/// Mirror of [`native_core::mission::power::BatteryPackSpec`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct BatteryPackDto {
    /// Series cell count.
    pub series: u32,
    /// Parallel cell count.
    pub parallel: u32,
}

/// Mirror of [`native_core::mission::power::EpsSpec`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct EpsDto {
    /// Bus topology (closed enum).
    pub topology: EpsTopologyDto,
    /// Harness efficiency, fraction in (0, 1].
    pub harness_efficiency: f64,
    /// Charge-taper window start, SoC in [0, 1) over FULL capacity.
    pub soc_taper_start: f64,
}

/// Mirror of [`native_core::mission::power::EpsTopology`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum EpsTopologyDto {
    /// Array, battery, and loads share one unregulated bus node.
    DirectEnergyTransfer,
    /// Array held at its maximum power point through a converter.
    PeakPowerTracking {
        /// MPPT converter efficiency, fraction in (0, 1].
        mppt_efficiency: f64,
    },
}

/// Mirror of [`native_core::mission::power::DegradationSpec`] (P9):
/// the whole mission-life degradation block — the absolute mission
/// begin-of-life epoch plus the optional array and battery fade
/// models.
///
/// FROZEN P9 semantics: an absent component (or the whole block
/// absent) means ZERO degradation; elapsed mission life is measured
/// from `mission_start_et_s` in Julian years (31 557 600 s, single
/// home `power/degradation`); degradation is an Electrical-tier-only
/// feature — the core validates and rejects it on the bit-frozen
/// `energy_balance` C7 path. NO unit conversion happens at this
/// boundary (all inputs are already core units).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct DegradationDto {
    /// Hardware begin-of-life epoch, absolute TDB seconds past J2000
    /// (the frozen time convention; UTC only at the SPICE boundary).
    pub mission_start_et_s: f64,
    /// Optional solar-array power fade model.
    #[serde(default)]
    pub array: Option<ArrayDegradationDto>,
    /// Optional battery capacity fade model.
    #[serde(default)]
    pub battery: Option<BatteryDegradationDto>,
}

/// Mirror of [`native_core::mission::power::ArrayDegradationSpec`]
/// (P9): the solar-array fade model selector.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum ArrayDegradationDto {
    /// Constant fractional array-power fade per Julian year,
    /// compounded: factor `(1 - rate_per_year)^years`.
    AnnualRate {
        /// Fractional power fade per Julian year (dimensionless), in
        /// the half-open window [0, 1): `0.0` accepted (zero
        /// degradation), `1.0` rejected.
        rate_per_year: f64,
    },
    /// Begin-of-life / end-of-life factor pair reached at `eol_years`,
    /// linearly interpolated on the years axis and HELD at
    /// `eol_factor` beyond end-of-life (no extrapolation).
    BolEol {
        /// Begin-of-life power factor (dimensionless multiplier), in
        /// (0, 1].
        bol_factor: f64,
        /// End-of-life power factor (dimensionless multiplier), in
        /// (0, 1] and at most `bol_factor`.
        eol_factor: f64,
        /// Mission years at which `eol_factor` is reached (Julian
        /// years), strictly positive.
        eol_years: f64,
    },
}

/// Mirror of [`native_core::mission::power::BatteryDegradationSpec`]
/// (P9): calendar fade per Julian year plus cycle fade per FEC (full
/// equivalent cycle, SoC throughput over full capacity).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct BatteryDegradationDto {
    /// Fractional capacity fade per Julian year (dimensionless), in
    /// the half-open window [0, 1).
    pub calendar_fade_per_year: f64,
    /// Fractional capacity fade per FEC (dimensionless), in the
    /// half-open window [0, 1).
    pub cycle_fade_per_fec: f64,
    /// Optional FEC count already accumulated at `mission_start_et_s`
    /// (prior mission life); absent resolves to `0.0` (a fresh
    /// battery).
    #[serde(default)]
    pub initial_fec: Option<f64>,
}

/// Mirror of `native_core::power::geometry::PanelSpec`: one solar
/// panel's body-frame geometry.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct PanelDto {
    /// Panel name (unique within the array).
    pub name: String,
    /// Body-frame unit normal (unit within 1e-9).
    pub normal_b: [f64; 3],
    /// Collecting area, m^2.
    pub area_m2: f64,
}

/// Mirror of `native_core::power::loads::LoadSource` (P5 timeline):
/// one electrical load source composed onto the march grid.
///
/// FROZEN channel names (single home `power/loads/timeline.rs`
/// `LoadSource::channel_name`): `base`, `modes`, `comms:{transmitter}`,
/// `payload:{name}`.
///
/// DOCUMENTED TRANSPORT DEFERRAL: the core `AdcsActuators` load source
/// (channel `adcs_actuators`) is NOT accepted here — a config JSON spec
/// cannot carry the ADCS telemetry (wheel torque/momentum channels plus
/// MTQ dipole series) that source consumes; run the unified simulation
/// and use the core/python surfaces instead.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum LoadSourceDto {
    /// Constant base bus load, W (channel `base`).
    Base {
        /// Load, W (finite, at least 0.0).
        load_w: f64,
    },
    /// Mode-schedule load: per-mode W table plus half-open mode
    /// windows (channel `modes`).
    ModeSchedule {
        /// Per-mode power table.
        modes: Vec<ModeLoadDto>,
        /// Scheduled mode windows (sorted, disjoint; touching legal).
        schedule: Vec<ModeWindowDto>,
    },
    /// Comms transmitter load over an explicit transmit schedule
    /// (channel `comms:{transmitter}`); the wattage resolves in the
    /// power block's `loads.transmit_loads_w` by transmitter name.
    CommsTransmit {
        /// Transmitter name (must appear in `loads.transmit_loads_w`).
        transmitter: String,
        /// Half-open transmit intervals (sorted, disjoint).
        schedule: Vec<TimeWindowDto>,
    },
    /// Payload duty-cycle load over duty windows (channel
    /// `payload:{name}`).
    PayloadDuty {
        /// Payload name.
        name: String,
        /// Payload draw, W (finite, at least 0.0).
        power_w: f64,
        /// Half-open duty windows (sorted, disjoint).
        windows: Vec<TimeWindowDto>,
    },
}

/// One `(mode name, load W)` table entry of a mode-schedule source.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct ModeLoadDto {
    /// Mode name (unique within the table).
    pub name: String,
    /// Mode load, W (finite, at least 0.0).
    pub load_w: f64,
}

/// One scheduled mode occupancy: mode name plus its half-open window
/// (absolute TDB et seconds; start inclusive, end exclusive).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct ModeWindowDto {
    /// Mode name (must appear in the source's mode table).
    pub mode: String,
    /// Window start (inclusive), TDB et seconds past J2000.
    pub start_et_s: f64,
    /// Window end (exclusive), TDB et seconds past J2000.
    pub end_et_s: f64,
}

/// One half-open time window (absolute TDB et seconds; start inclusive,
/// end exclusive).
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct TimeWindowDto {
    /// Window start (inclusive), TDB et seconds past J2000.
    pub start_et_s: f64,
    /// Window end (exclusive), TDB et seconds past J2000.
    pub end_et_s: f64,
}
