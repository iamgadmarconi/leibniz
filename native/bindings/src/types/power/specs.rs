//! Power argument DTOs (P8; owner: package `p8-bindings`): spec classes
//! wrapping the core mission/power types.
//!
//! Every class here is an argument DTO (`#[pyclass(from_py_object)]`,
//! the `types/comms/specs.rs` idiom) holding one `pub(crate)` field
//! wrapping the corresponding `native_core` type. Python names and
//! constructor signatures are FROZEN; every constructor delegates ALL
//! validation to the core validated constructors (never duplicated
//! here) and maps `LeibnizError` via `to_py_err`; string enums parse
//! lowercase with a `PyValueError` listing every accepted value.
//!
//! FROZEN conventions: units power W, battery energy Wh, capacity Ah,
//! voltage V, current A, temperature K; SoC in [0,1] over FULL capacity
//! (`soc_floor = 1 - depth_of_discharge_limit`, single home
//! `BatterySpec::floor_wh`); battery current positive = CHARGING;
//! per-panel body-frame unit normal `normal_b`; all epochs absolute TDB
//! `et` seconds past J2000.

use native_core::{
    mission::power::{
        ArrayCircuitSpec, ArrayDegradationSpec, ArrayThermalSpec, BatteryCellSpec,
        BatteryDegradationSpec, BatteryPackSpec, BatterySpec, DegradationSpec,
        ElectricalPowerSpec, EpsSpec, EpsTopology, LoadSpec, PowerModelFidelity,
        PowerSubsystem as CorePowerSubsystem, SolarArrayPointing, SolarArraySpec, SolarCellSpec,
    },
    power::{
        degradation::ArrayDegradationModel,
        geometry::{PanelArraySpec, PanelSpec},
        loads::{ModeScheduleSpec, ModeWindow, PayloadDutySource, interval::TimeInterval},
    },
};
use pyo3::{
    exceptions::PyValueError,
    prelude::*,
    types::{PyDict, PyTuple},
};

use crate::support::py_errors::to_py_err;

/// Parse a python solar-array pointing string plus the optional LVLH
/// normal into the closed core `SolarArrayPointing` enum.
///
/// FROZEN rules: `sun_tracking` REJECTS a provided `normal_lvlh`;
/// `body_fixed_lvlh` REQUIRES one; unknown strings list both accepted
/// values.
fn parse_pointing(pointing: &str, normal_lvlh: Option<[f64; 3]>) -> PyResult<SolarArrayPointing> {
    match pointing.to_ascii_lowercase().as_str() {
        "sun_tracking" => {
            if normal_lvlh.is_some() {
                return Err(PyValueError::new_err(
                    "pointing 'sun_tracking' rejects a provided normal_lvlh: the ideal \
                     sun-tracking model has no fixed normal (use pointing \
                     'body_fixed_lvlh' to supply one)",
                ));
            }
            Ok(SolarArrayPointing::SunTracking)
        }
        "body_fixed_lvlh" => {
            let Some(normal_lvlh) = normal_lvlh else {
                return Err(PyValueError::new_err(
                    "pointing 'body_fixed_lvlh' requires normal_lvlh (a list of 3 floats, \
                     the LVLH-frame array unit normal)",
                ));
            };
            Ok(SolarArrayPointing::BodyFixedLvlh { normal_lvlh })
        }
        other => Err(PyValueError::new_err(format!(
            "unknown pointing '{other}'; expected 'sun_tracking' or 'body_fixed_lvlh'"
        ))),
    }
}

/// Parse a python fidelity string into the closed core
/// `PowerModelFidelity` enum (unknown strings list both accepted
/// values).
fn parse_fidelity(fidelity: &str) -> PyResult<PowerModelFidelity> {
    match fidelity.to_ascii_lowercase().as_str() {
        "energy_balance" => Ok(PowerModelFidelity::EnergyBalance),
        "electrical" => Ok(PowerModelFidelity::Electrical),
        other => Err(PyValueError::new_err(format!(
            "unknown fidelity '{other}'; expected 'energy_balance' or 'electrical'"
        ))),
    }
}

/// Parse a python EPS topology string plus the optional MPPT efficiency
/// into the closed core `EpsTopology` enum.
///
/// FROZEN rules: `direct_energy_transfer` REJECTS a provided
/// `mppt_efficiency`; `peak_power_tracking` REQUIRES one; unknown
/// strings list both accepted values.
fn parse_topology(topology: &str, mppt_efficiency: Option<f64>) -> PyResult<EpsTopology> {
    match topology.to_ascii_lowercase().as_str() {
        "direct_energy_transfer" => {
            if mppt_efficiency.is_some() {
                return Err(PyValueError::new_err(
                    "topology 'direct_energy_transfer' rejects a provided mppt_efficiency: \
                     the DET bus has no MPPT converter (use topology 'peak_power_tracking' \
                     to supply one)",
                ));
            }
            Ok(EpsTopology::DirectEnergyTransfer)
        }
        "peak_power_tracking" => {
            let Some(mppt_efficiency) = mppt_efficiency else {
                return Err(PyValueError::new_err(
                    "topology 'peak_power_tracking' requires mppt_efficiency (the MPPT \
                     converter efficiency, a fraction in (0, 1])",
                ));
            };
            Ok(EpsTopology::PeakPowerTracking { mppt_efficiency })
        }
        other => Err(PyValueError::new_err(format!(
            "unknown topology '{other}'; expected 'direct_energy_transfer' or \
             'peak_power_tracking'"
        ))),
    }
}

/// Legacy single-effective-normal solar array (wraps the core
/// `mission::power::SolarArraySpec`; area m^2, efficiency fraction in
/// (0,1]).
#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct SolarArray {
    pub(crate) spec: SolarArraySpec,
}

#[pymethods]
impl SolarArray {
    /// `pointing` accepts `'sun_tracking'` (the default; rejects a
    /// provided `normal_lvlh`) or `'body_fixed_lvlh'` (requires
    /// `normal_lvlh`, a list of 3 floats on the frozen M4 RSW LVLH
    /// triad).
    #[new]
    #[pyo3(signature = (area_m2, cell_efficiency, *, pointing = "sun_tracking", normal_lvlh = None))]
    fn new(
        area_m2: f64,
        cell_efficiency: f64,
        pointing: &str,
        normal_lvlh: Option<[f64; 3]>,
    ) -> PyResult<Self> {
        let pointing = parse_pointing(pointing, normal_lvlh)?;
        SolarArraySpec::new(area_m2, cell_efficiency, pointing)
            .map(|spec| Self { spec })
            .map_err(to_py_err)
    }

    fn __repr__(&self) -> String {
        format!("SolarArray(area_m2={})", self.spec.area_m2())
    }
}

/// Energy-balance battery (wraps the core `mission::power::BatterySpec`;
/// capacity Wh, DoD limit fraction in (0,1] — `soc_floor = 1 - DoD`,
/// single home `BatterySpec::floor_wh`).
#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct Battery {
    pub(crate) spec: BatterySpec,
}

#[pymethods]
impl Battery {
    #[new]
    fn new(
        capacity_wh: f64,
        depth_of_discharge_limit: f64,
        charge_efficiency: f64,
        discharge_efficiency: f64,
    ) -> PyResult<Self> {
        BatterySpec::new(
            capacity_wh,
            depth_of_discharge_limit,
            charge_efficiency,
            discharge_efficiency,
        )
        .map(|spec| Self { spec })
        .map_err(to_py_err)
    }

    fn __repr__(&self) -> String {
        format!("Battery(capacity_wh={})", self.spec.capacity_wh())
    }
}

/// Base + per-transmitter loads (wraps the core
/// `mission::power::LoadSpec`; loads in W, finite and non-negative).
#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct PowerLoads {
    pub(crate) spec: LoadSpec,
}

#[pymethods]
impl PowerLoads {
    /// `transmit_loads_w` is a list of `(transmitter, load_w)` pairs
    /// (defaults to empty).
    #[new]
    #[pyo3(signature = (base_load_w, transmit_loads_w = None))]
    fn new(base_load_w: f64, transmit_loads_w: Option<Vec<(String, f64)>>) -> PyResult<Self> {
        LoadSpec::new(base_load_w, transmit_loads_w.unwrap_or_default())
            .map(|spec| Self { spec })
            .map_err(to_py_err)
    }

    fn __repr__(&self) -> String {
        format!("PowerLoads(base_load_w={})", self.spec.base_load_w())
    }
}

/// Solar-cell IV-curve spec (wraps the core
/// `mission::power::SolarCellSpec`; voltages V, currents A,
/// temperatures K).
#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct SolarCell {
    pub(crate) spec: SolarCellSpec,
}

#[pymethods]
impl SolarCell {
    /// All eight datasheet reference-condition parameters are required,
    /// in the frozen declared field order.
    #[new]
    #[expect(
        clippy::too_many_arguments,
        reason = "frozen python signature: the eight reference-condition cell parameters"
    )]
    fn new(
        voc_v: f64,
        isc_a: f64,
        vmp_v: f64,
        imp_a: f64,
        g_ref_w_m2: f64,
        t_ref_k: f64,
        alpha_isc_a_per_k: f64,
        beta_voc_v_per_k: f64,
    ) -> PyResult<Self> {
        SolarCellSpec::new(
            voc_v,
            isc_a,
            vmp_v,
            imp_a,
            g_ref_w_m2,
            t_ref_k,
            alpha_isc_a_per_k,
            beta_voc_v_per_k,
        )
        .map(|spec| Self { spec })
        .map_err(to_py_err)
    }

    fn __repr__(&self) -> String {
        format!(
            "SolarCell(voc_v={}, isc_a={})",
            self.spec.voc_v(),
            self.spec.isc_a()
        )
    }
}

/// Array series/parallel circuit spec (wraps the core
/// `mission::power::ArrayCircuitSpec`).
#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct ArrayCircuit {
    pub(crate) spec: ArrayCircuitSpec,
}

#[pymethods]
impl ArrayCircuit {
    #[new]
    fn new(cells_per_string: u32, strings: u32) -> PyResult<Self> {
        ArrayCircuitSpec::new(cells_per_string, strings)
            .map(|spec| Self { spec })
            .map_err(to_py_err)
    }

    fn __repr__(&self) -> String {
        format!(
            "ArrayCircuit(cells_per_string={}, strings={})",
            self.spec.cells_per_string(),
            self.spec.strings()
        )
    }
}

/// Array thermal model spec (wraps the core
/// `mission::power::ArrayThermalSpec`; temperatures K).
#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct ArrayThermal {
    pub(crate) spec: ArrayThermalSpec,
}

#[pymethods]
impl ArrayThermal {
    #[new]
    fn new(
        absorptivity: f64,
        emissivity_effective: f64,
        sink_temperature_k: f64,
        areal_heat_capacity_j_per_m2_k: f64,
    ) -> PyResult<Self> {
        ArrayThermalSpec::new(
            absorptivity,
            emissivity_effective,
            sink_temperature_k,
            areal_heat_capacity_j_per_m2_k,
        )
        .map(|spec| Self { spec })
        .map_err(to_py_err)
    }

    fn __repr__(&self) -> String {
        format!("ArrayThermal(absorptivity={})", self.spec.absorptivity())
    }
}

/// Equivalent-circuit battery cell spec (wraps the core
/// `mission::power::BatteryCellSpec`; capacity Ah, voltage V,
/// current A; positive current = CHARGING).
#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct BatteryCell {
    pub(crate) spec: BatteryCellSpec,
}

#[pymethods]
impl BatteryCell {
    /// `voc_points` is a list of `(soc, voc_v)` pairs (SoC in [0,1]
    /// over FULL capacity, first exactly 0.0, last exactly 1.0,
    /// strictly increasing SoC, non-decreasing voltage);
    /// `coulombic_efficiency` of `None` resolves to the ideal `1.0`.
    #[new]
    #[pyo3(signature = (voc_points, r_int_ohm, capacity_ah, *, coulombic_efficiency = None))]
    fn new(
        voc_points: Vec<(f64, f64)>,
        r_int_ohm: f64,
        capacity_ah: f64,
        coulombic_efficiency: Option<f64>,
    ) -> PyResult<Self> {
        BatteryCellSpec::new(voc_points, r_int_ohm, capacity_ah, coulombic_efficiency)
            .map(|spec| Self { spec })
            .map_err(to_py_err)
    }

    fn __repr__(&self) -> String {
        format!("BatteryCell(capacity_ah={})", self.spec.capacity_ah())
    }
}

/// Battery pack series/parallel spec (wraps the core
/// `mission::power::BatteryPackSpec`).
#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct BatteryPack {
    pub(crate) spec: BatteryPackSpec,
}

#[pymethods]
impl BatteryPack {
    #[new]
    fn new(series: u32, parallel: u32) -> PyResult<Self> {
        BatteryPackSpec::new(series, parallel)
            .map(|spec| Self { spec })
            .map_err(to_py_err)
    }

    fn __repr__(&self) -> String {
        format!(
            "BatteryPack(series={}, parallel={})",
            self.spec.series(),
            self.spec.parallel()
        )
    }
}

/// EPS bus spec (wraps the core `mission::power::EpsSpec`; efficiencies
/// as fractions in (0,1], the charge-taper window as SoC in [0,1)).
#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct Eps {
    pub(crate) spec: EpsSpec,
}

#[pymethods]
impl Eps {
    /// `topology` accepts `'direct_energy_transfer'` (rejects a
    /// provided `mppt_efficiency`) or `'peak_power_tracking'` (requires
    /// `mppt_efficiency`).
    #[new]
    #[pyo3(signature = (topology, harness_efficiency, soc_taper_start, *, mppt_efficiency = None))]
    fn new(
        topology: &str,
        harness_efficiency: f64,
        soc_taper_start: f64,
        mppt_efficiency: Option<f64>,
    ) -> PyResult<Self> {
        let topology = parse_topology(topology, mppt_efficiency)?;
        EpsSpec::new(topology, harness_efficiency, soc_taper_start)
            .map(|spec| Self { spec })
            .map_err(to_py_err)
    }

    fn __repr__(&self) -> String {
        format!("Eps({:?})", self.spec.topology())
    }
}

/// Electrical-tier component bundle (wraps the core
/// `mission::power::ElectricalPowerSpec`; attaching it selects
/// `PowerModelFidelity::Electrical` — `EnergyBalance` stays the
/// bit-frozen C7 math).
#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct ElectricalPower {
    pub(crate) spec: ElectricalPowerSpec,
}

#[pymethods]
impl ElectricalPower {
    /// An absent `array_thermal` holds the array at the cell reference
    /// temperature during the march.
    #[new]
    #[pyo3(signature = (solar_cell, array_circuit, battery_cell, battery_pack, eps, *, array_thermal = None))]
    fn new(
        solar_cell: SolarCell,
        array_circuit: ArrayCircuit,
        battery_cell: BatteryCell,
        battery_pack: BatteryPack,
        eps: Eps,
        array_thermal: Option<ArrayThermal>,
    ) -> PyResult<Self> {
        ElectricalPowerSpec::new(
            solar_cell.spec,
            array_circuit.spec,
            array_thermal.map(|thermal| thermal.spec),
            battery_cell.spec,
            battery_pack.spec,
            eps.spec,
        )
        .map(|spec| Self { spec })
        .map_err(to_py_err)
    }

    fn __repr__(&self) -> String {
        format!(
            "ElectricalPower(thermal={})",
            self.spec.array_thermal().is_some()
        )
    }
}

/// Whole power subsystem (wraps the core
/// `mission::power::PowerSubsystem`: solar array + battery + loads +
/// optional electrical tier).
#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct PowerSubsystem {
    pub(crate) spec: CorePowerSubsystem,
}

#[pymethods]
impl PowerSubsystem {
    /// FROZEN lowering order: core `PowerSubsystem::new`, then
    /// `with_electrical` when `electrical` is given (which switches the
    /// tier to `Electrical` per P3), then `with_fidelity` when an
    /// explicit `fidelity` string (`'energy_balance'` or
    /// `'electrical'`) is given, then `with_initial_soc` when
    /// `initial_soc` is given, then `with_degradation` when the P9
    /// `degradation` block is given (LAST — the tier is settled by
    /// then, so the core Electrical-tier-only rule fires
    /// deterministically).
    #[new]
    #[pyo3(signature = (solar_array, battery, loads, *, electrical = None, fidelity = None, initial_soc = None, degradation = None))]
    fn new(
        solar_array: SolarArray,
        battery: Battery,
        loads: PowerLoads,
        electrical: Option<ElectricalPower>,
        fidelity: Option<&str>,
        initial_soc: Option<f64>,
        degradation: Option<PowerDegradation>,
    ) -> PyResult<Self> {
        let mut spec = CorePowerSubsystem::new(solar_array.spec, battery.spec, loads.spec)
            .map_err(to_py_err)?;
        if let Some(electrical) = electrical {
            spec = spec.with_electrical(electrical.spec).map_err(to_py_err)?;
        }
        if let Some(fidelity) = fidelity {
            spec = spec
                .with_fidelity(parse_fidelity(fidelity)?)
                .map_err(to_py_err)?;
        }
        if let Some(initial_soc) = initial_soc {
            spec = spec.with_initial_soc(initial_soc).map_err(to_py_err)?;
        }
        if let Some(degradation) = degradation {
            spec = spec
                .with_degradation(degradation.spec)
                .map_err(to_py_err)?;
        }
        Ok(Self { spec })
    }

    /// Fidelity tier as its lowercase string (`'energy_balance'` or
    /// `'electrical'`) — exhaustive match on the closed core enum.
    #[getter]
    fn fidelity(&self) -> &'static str {
        match self.spec.fidelity() {
            PowerModelFidelity::EnergyBalance => "energy_balance",
            PowerModelFidelity::Electrical => "electrical",
        }
    }

    fn __repr__(&self) -> String {
        format!("PowerSubsystem(fidelity='{}')", self.fidelity())
    }
}

/// P9 solar-array degradation model (wraps the core
/// `mission::power::ArrayDegradationSpec`; factors are dimensionless
/// multipliers, mission life in Julian years of 31 557 600 s).
#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct ArrayDegradation {
    pub(crate) spec: ArrayDegradationSpec,
}

#[pymethods]
impl ArrayDegradation {
    /// Keyword-only variant selection (the `Eps` topology-string
    /// pattern of this file, on optionals instead of a tag string):
    /// `rate_per_year` ALONE selects the `annual_rate` model (factor
    /// `(1 - rate_per_year)^years`); `bol_factor` + `eol_factor` +
    /// `eol_years` TOGETHER select the `bol_eol` model (linear on the
    /// years axis, held at `eol_factor` past end-of-life). Any other
    /// combination raises `ValueError` naming both legal groups.
    ///
    /// Parameter validation is delegated to the core single home
    /// (`validate_array_degradation`, through the model-layer
    /// defense-in-depth constructor) — messages surface unchanged.
    #[new]
    #[pyo3(signature = (*, rate_per_year = None, bol_factor = None, eol_factor = None, eol_years = None))]
    fn new(
        rate_per_year: Option<f64>,
        bol_factor: Option<f64>,
        eol_factor: Option<f64>,
        eol_years: Option<f64>,
    ) -> PyResult<Self> {
        let spec = match (rate_per_year, bol_factor, eol_factor, eol_years) {
            (Some(rate_per_year), None, None, None) => {
                ArrayDegradationSpec::AnnualRate { rate_per_year }
            }
            (None, Some(bol_factor), Some(eol_factor), Some(eol_years)) => {
                ArrayDegradationSpec::BolEol {
                    bol_factor,
                    eol_factor,
                    eol_years,
                }
            }
            _ => {
                return Err(PyValueError::new_err(
                    "ArrayDegradation requires exactly one parameter group: \
                     rate_per_year alone (the annual-rate model), or bol_factor + \
                     eol_factor + eol_years together (the BOL/EOL anchor model)",
                ));
            }
        };
        // Core validation (single home) — the model-layer constructor
        // re-validates through `validate_array_degradation` with
        // byte-identical messages; the lowered model is discarded.
        ArrayDegradationModel::from_spec(&spec).map_err(to_py_err)?;
        Ok(Self { spec })
    }

    /// Annual fractional power fade (dimensionless), or `None` on the
    /// BOL/EOL variant — exhaustive match on the closed core enum.
    #[getter]
    fn rate_per_year(&self) -> Option<f64> {
        match self.spec {
            ArrayDegradationSpec::AnnualRate { rate_per_year } => Some(rate_per_year),
            ArrayDegradationSpec::BolEol { .. } => None,
        }
    }

    /// Begin-of-life power factor, or `None` on the annual-rate
    /// variant.
    #[getter]
    fn bol_factor(&self) -> Option<f64> {
        match self.spec {
            ArrayDegradationSpec::AnnualRate { .. } => None,
            ArrayDegradationSpec::BolEol { bol_factor, .. } => Some(bol_factor),
        }
    }

    /// End-of-life power factor, or `None` on the annual-rate variant.
    #[getter]
    fn eol_factor(&self) -> Option<f64> {
        match self.spec {
            ArrayDegradationSpec::AnnualRate { .. } => None,
            ArrayDegradationSpec::BolEol { eol_factor, .. } => Some(eol_factor),
        }
    }

    /// Mission years at which `eol_factor` is reached (Julian years),
    /// or `None` on the annual-rate variant.
    #[getter]
    fn eol_years(&self) -> Option<f64> {
        match self.spec {
            ArrayDegradationSpec::AnnualRate { .. } => None,
            ArrayDegradationSpec::BolEol { eol_years, .. } => Some(eol_years),
        }
    }

    fn __repr__(&self) -> String {
        format!("ArrayDegradation({:?})", self.spec)
    }
}

/// P9 battery degradation model (wraps the core
/// `mission::power::BatteryDegradationSpec`; calendar fade per Julian
/// year of 31 557 600 s, cycle fade per FEC — full equivalent cycle,
/// SoC throughput over full capacity; both fractions in [0, 1)).
#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct BatteryDegradation {
    pub(crate) spec: BatteryDegradationSpec,
}

#[pymethods]
impl BatteryDegradation {
    /// An `initial_fec` of `None` resolves to `0.0` (a fresh battery);
    /// a `Some` value pre-loads full-equivalent-cycle history
    /// accumulated before the simulated span. All validation is the
    /// core `BatteryDegradationSpec::new` — messages surface
    /// unchanged.
    #[new]
    #[pyo3(signature = (calendar_fade_per_year, cycle_fade_per_fec, *, initial_fec = None))]
    fn new(
        calendar_fade_per_year: f64,
        cycle_fade_per_fec: f64,
        initial_fec: Option<f64>,
    ) -> PyResult<Self> {
        BatteryDegradationSpec::new(calendar_fade_per_year, cycle_fade_per_fec, initial_fec)
            .map(|spec| Self { spec })
            .map_err(to_py_err)
    }

    /// Fractional capacity fade per Julian year (dimensionless).
    #[getter]
    fn calendar_fade_per_year(&self) -> f64 {
        self.spec.calendar_fade_per_year()
    }

    /// Fractional capacity fade per FEC (dimensionless).
    #[getter]
    fn cycle_fade_per_fec(&self) -> f64 {
        self.spec.cycle_fade_per_fec()
    }

    /// FEC count already accumulated at mission start (a `None`
    /// constructor argument reads back as exactly `0.0`).
    #[getter]
    fn initial_fec(&self) -> f64 {
        self.spec.initial_fec()
    }

    fn __repr__(&self) -> String {
        format!(
            "BatteryDegradation(calendar_fade_per_year={})",
            self.spec.calendar_fade_per_year()
        )
    }
}

/// P9 whole mission-life degradation block (wraps the core
/// `mission::power::DegradationSpec`; `mission_start_et_s` is the
/// hardware begin-of-life epoch, an absolute TDB epoch in seconds past
/// J2000 — the frozen time convention).
///
/// BOTH components `None` is legal and equivalent to zero degradation
/// (every factor exactly `1.0`). Mission-life degradation is an
/// Electrical-tier-only feature: attaching it to an `energy_balance`
/// `PowerSubsystem` (the bit-frozen C7 path) is a core validation
/// error.
#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct PowerDegradation {
    pub(crate) spec: DegradationSpec,
}

#[pymethods]
impl PowerDegradation {
    /// `mission_start_et_s` in absolute TDB seconds past J2000;
    /// `array` / `battery` are the optional component models. All
    /// validation is the core `DegradationSpec::new` — messages
    /// surface unchanged.
    #[new]
    #[pyo3(signature = (mission_start_et_s, *, array = None, battery = None))]
    fn new(
        mission_start_et_s: f64,
        array: Option<ArrayDegradation>,
        battery: Option<BatteryDegradation>,
    ) -> PyResult<Self> {
        DegradationSpec::new(
            mission_start_et_s,
            array.map(|array| array.spec),
            battery.map(|battery| battery.spec),
        )
        .map(|spec| Self { spec })
        .map_err(to_py_err)
    }

    /// Hardware begin-of-life epoch, absolute TDB seconds past J2000.
    #[getter]
    fn mission_start_et_s(&self) -> f64 {
        self.spec.mission_start_et_s()
    }

    /// Optional solar-array degradation model (present iff
    /// configured).
    #[getter]
    fn array(&self) -> Option<ArrayDegradation> {
        self.spec.array().map(|&spec| ArrayDegradation { spec })
    }

    /// Optional battery degradation model (present iff configured).
    #[getter]
    fn battery(&self) -> Option<BatteryDegradation> {
        self.spec.battery().map(|&spec| BatteryDegradation { spec })
    }

    fn __repr__(&self) -> String {
        format!(
            "PowerDegradation(mission_start_et_s={})",
            self.spec.mission_start_et_s()
        )
    }
}

/// One solar panel (wraps the core `power::geometry::PanelSpec`;
/// body-frame unit normal `normal_b`, incidence
/// `max(0, dot(R(q_bi) * normal_b, sun_dir_inertial))`).
#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct Panel {
    pub(crate) spec: PanelSpec,
}

#[pymethods]
impl Panel {
    #[new]
    fn new(name: String, normal_b: [f64; 3], area_m2: f64) -> PyResult<Self> {
        PanelSpec::new(name, normal_b, area_m2)
            .map(|spec| Self { spec })
            .map_err(to_py_err)
    }

    fn __repr__(&self) -> String {
        format!(
            "Panel('{}', area_m2={})",
            self.spec.name(),
            self.spec.area_m2()
        )
    }
}

/// Multi-panel solar array (wraps the core
/// `power::geometry::PanelArraySpec`).
#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct PanelArray {
    pub(crate) spec: PanelArraySpec,
}

#[pymethods]
impl PanelArray {
    #[new]
    fn new(panels: Vec<Panel>) -> PyResult<Self> {
        PanelArraySpec::new(panels.into_iter().map(|panel| panel.spec).collect())
            .map(|spec| Self { spec })
            .map_err(to_py_err)
    }

    fn __repr__(&self) -> String {
        format!("PanelArray(panels={})", self.spec.panels().len())
    }
}

/// One load-timeline source (FROZEN channel names `base` / `modes` /
/// `comms:x` / `payload:y`, single home `power/loads/timeline.rs`).
///
/// FROZEN shape: the class holds one `pub(crate)` closed-enum kind;
/// python builds instances only through the four staticmethods.
#[derive(Debug, Clone)]
pub(crate) enum PowerLoadKind {
    /// Constant base load (channel `base`), W.
    Base { load_w: f64 },
    /// Mode-schedule load (channel `modes`).
    Modes(ModeScheduleSpec),
    /// Comms transmit load for one named transmitter (channel
    /// `comms:x`), scheduled over absolute TDB `et` intervals. The
    /// intervals are stored RAW: `CommsTransmitSource::from_schedule`
    /// needs the subsystem `LoadSpec` to resolve the wattage, so the
    /// lowering happens at compute time
    /// (`crate::modules::power::compute`).
    CommsTransmit {
        transmitter: String,
        schedule: Vec<TimeInterval>,
    },
    /// Payload duty-cycle load (channel `payload:y`).
    PayloadDuty(PayloadDutySource),
}

/// One composable power load for the P5 load timeline.
///
/// DOCUMENTED python-surface deferral: the core
/// `LoadSource::AdcsActuators` source (wheel motor + MTQ coil power
/// from ADCS telemetry) has NO staticmethod here — it needs ADCS
/// telemetry plumbing at the python boundary, deferred past P8.
#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct PowerLoad {
    pub(crate) kind: PowerLoadKind,
}

#[pymethods]
impl PowerLoad {
    /// Plain construction is rejected: build `PowerLoad`s via the four
    /// staticmethods.
    #[new]
    #[pyo3(signature = (*args, **kwargs))]
    fn new(args: &Bound<'_, PyTuple>, kwargs: Option<&Bound<'_, PyDict>>) -> PyResult<Self> {
        let _ = (args, kwargs);
        Err(PyValueError::new_err(
            "PowerLoad cannot be constructed directly: use PowerLoad.base, \
             PowerLoad.mode_schedule, PowerLoad.comms_transmit, or PowerLoad.payload_duty",
        ))
    }

    /// Constant base load (channel `base`), W.
    ///
    /// The wattage is validated by the core load composition
    /// (`LoadTimeline::compose`) at compute time — there is no core
    /// constructor to delegate to here.
    #[staticmethod]
    fn base(load_w: f64) -> Self {
        Self {
            kind: PowerLoadKind::Base { load_w },
        }
    }

    /// Mode-schedule load (channel `modes`): `modes` is a list of
    /// `(mode, load_w)` pairs; `schedule` is a list of
    /// `(mode, start_et_s, end_et_s)` half-open windows (absolute TDB
    /// `et` seconds, non-overlapping — overlap is a validation error).
    #[staticmethod]
    fn mode_schedule(
        modes: Vec<(String, f64)>,
        schedule: Vec<(String, f64, f64)>,
    ) -> PyResult<Self> {
        let windows = schedule
            .into_iter()
            .map(|(mode, start_et_s, end_et_s)| {
                let interval = TimeInterval::new(start_et_s, end_et_s)?;
                ModeWindow::new(mode, interval)
            })
            .collect::<Result<Vec<_>, _>>()
            .map_err(to_py_err)?;
        ModeScheduleSpec::new(modes, windows)
            .map(|spec| Self {
                kind: PowerLoadKind::Modes(spec),
            })
            .map_err(to_py_err)
    }

    /// Comms transmit load (channel `comms:x`): `schedule` is a list of
    /// `(start_et_s, end_et_s)` half-open transmit intervals (absolute
    /// TDB `et` seconds). The intervals are stored RAW — the wattage is
    /// resolved from the subsystem `LoadSpec` at compute time.
    #[staticmethod]
    fn comms_transmit(transmitter: String, schedule: Vec<(f64, f64)>) -> PyResult<Self> {
        let schedule = schedule
            .into_iter()
            .map(|(start_et_s, end_et_s)| TimeInterval::new(start_et_s, end_et_s))
            .collect::<Result<Vec<_>, _>>()
            .map_err(to_py_err)?;
        Ok(Self {
            kind: PowerLoadKind::CommsTransmit {
                transmitter,
                schedule,
            },
        })
    }

    /// Payload duty-cycle load (channel `payload:y`): `windows` is a
    /// list of `(start_et_s, end_et_s)` half-open duty windows
    /// (absolute TDB `et` seconds, disjoint and sorted).
    #[staticmethod]
    fn payload_duty(name: String, power_w: f64, windows: Vec<(f64, f64)>) -> PyResult<Self> {
        let windows = windows
            .into_iter()
            .map(|(start_et_s, end_et_s)| TimeInterval::new(start_et_s, end_et_s))
            .collect::<Result<Vec<_>, _>>()
            .map_err(to_py_err)?;
        PayloadDutySource::new(name, power_w, windows)
            .map(|source| Self {
                kind: PowerLoadKind::PayloadDuty(source),
            })
            .map_err(to_py_err)
    }

    fn __repr__(&self) -> String {
        match &self.kind {
            PowerLoadKind::Base { load_w } => format!("PowerLoad.base({load_w})"),
            PowerLoadKind::Modes(_) => "PowerLoad.mode_schedule(...)".to_string(),
            PowerLoadKind::CommsTransmit { transmitter, .. } => {
                format!("PowerLoad.comms_transmit('{transmitter}', ...)")
            }
            PowerLoadKind::PayloadDuty(source) => {
                format!("PowerLoad.payload_duty('{}', ...)", source.name())
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use pyo3::{prelude::*, types::PyTuple};

    use super::{
        ArrayCircuit, ArrayDegradation, Battery, BatteryCell, BatteryDegradation, BatteryPack,
        Eps, Panel, PowerDegradation, PowerLoad, PowerLoadKind, PowerLoads, PowerSubsystem,
        SolarArray, SolarCell,
    };

    /// Render a `PyErr` message (requires an attached interpreter).
    fn err_message(py: Python<'_>, err: PyErr) -> String {
        err.value(py).to_string()
    }

    fn assert_contains(message: &str, needle: &str) {
        assert!(
            message.contains(needle),
            "error '{message}' should contain '{needle}'"
        );
    }

    fn solar_array() -> SolarArray {
        SolarArray::new(4.0, 0.3, "sun_tracking", None).expect("solar array should build")
    }

    fn battery() -> Battery {
        Battery::new(100.0, 0.8, 0.95, 0.9).expect("battery should build")
    }

    fn loads() -> PowerLoads {
        PowerLoads::new(150.0, Some(vec![("tx-x".to_string(), 45.0)])).expect("loads should build")
    }

    fn electrical() -> super::ElectricalPower {
        let cell = SolarCell::new(2.7, 0.52, 2.4, 0.5, 1361.0, 301.15, 0.0003, -0.006)
            .expect("solar cell should build");
        let circuit = ArrayCircuit::new(20, 8).expect("array circuit should build");
        let battery_cell =
            BatteryCell::new(vec![(0.0, 3.0), (0.5, 3.6), (1.0, 4.2)], 0.02, 3.5, None)
                .expect("battery cell should build");
        let pack = BatteryPack::new(8, 4).expect("battery pack should build");
        let eps = Eps::new("direct_energy_transfer", 0.95, 0.9, None).expect("eps should build");
        super::ElectricalPower::new(cell, circuit, battery_cell, pack, eps, None)
            .expect("electrical spec should build")
    }

    /// MILESTONE KEY TEST (P8 validation delegation): invalid inputs
    /// raise `ValueError` carrying the CORE field-naming message —
    /// validation is delegated, never re-derived at the binding.
    #[test]
    fn power_spec_constructors_delegate_validation_errors() {
        Python::initialize();
        Python::attach(|py| {
            // Invalid battery fraction: charge_efficiency of 0.0 is
            // rejected by the core half-open (0, 1] rule.
            let err = Battery::new(100.0, 0.8, 0.0, 0.9)
                .expect_err("zero charge efficiency should reject");
            assert_contains(&err_message(py, err), "battery charge_efficiency");

            // Non-monotone voc_points: SoC not strictly increasing.
            let err = BatteryCell::new(
                vec![(0.0, 3.0), (0.6, 3.8), (0.4, 3.5), (1.0, 4.2)],
                0.02,
                3.5,
                None,
            )
            .expect_err("non-monotone voc soc should reject");
            assert_contains(
                &err_message(py, err),
                "voc table soc must be strictly increasing",
            );

            // Bad panel normal: not a unit vector.
            let err = Panel::new("px".to_string(), [0.0, 0.0, 2.0], 1.5)
                .expect_err("non-unit panel normal should reject");
            assert_contains(&err_message(py, err), "panel normal_b");
        });
    }

    /// MILESTONE KEY TEST (P8 string enums): every accepted pointing /
    /// fidelity / topology / eclipse-model string constructs; unknown
    /// strings raise `ValueError` listing every accepted value.
    #[test]
    fn pointing_fidelity_topology_eclipse_strings_parse_exhaustively() {
        Python::initialize();
        Python::attach(|py| {
            // Pointing: both accepted strings construct.
            SolarArray::new(4.0, 0.3, "sun_tracking", None).expect("sun_tracking should construct");
            SolarArray::new(4.0, 0.3, "body_fixed_lvlh", Some([0.0, 0.0, 1.0]))
                .expect("body_fixed_lvlh should construct");
            // body_fixed_lvlh REQUIRES normal_lvlh.
            let err = SolarArray::new(4.0, 0.3, "body_fixed_lvlh", None)
                .expect_err("body_fixed_lvlh without normal should reject");
            assert_contains(&err_message(py, err), "requires normal_lvlh");
            // sun_tracking REJECTS a provided normal_lvlh.
            let err = SolarArray::new(4.0, 0.3, "sun_tracking", Some([0.0, 0.0, 1.0]))
                .expect_err("sun_tracking with normal should reject");
            assert_contains(&err_message(py, err), "rejects a provided normal_lvlh");
            // Unknown pointing lists both accepted values.
            let err = SolarArray::new(4.0, 0.3, "nadir", None)
                .expect_err("unknown pointing should reject");
            let message = err_message(py, err);
            assert_contains(&message, "sun_tracking");
            assert_contains(&message, "body_fixed_lvlh");

            // Fidelity: both accepted strings construct (the electrical
            // tier needs the electrical component bundle attached).
            let subsystem = PowerSubsystem::new(
                solar_array(),
                battery(),
                loads(),
                None,
                Some("energy_balance"),
                None,
                None,
            )
            .expect("energy_balance fidelity should construct");
            assert_eq!(subsystem.fidelity(), "energy_balance");
            let subsystem = PowerSubsystem::new(
                solar_array(),
                battery(),
                loads(),
                Some(electrical()),
                Some("electrical"),
                None,
                None,
            )
            .expect("electrical fidelity should construct");
            assert_eq!(subsystem.fidelity(), "electrical");
            // Unknown fidelity lists both accepted values.
            let err = PowerSubsystem::new(
                solar_array(),
                battery(),
                loads(),
                None,
                Some("hi_fi"),
                None,
                None,
            )
            .expect_err("unknown fidelity should reject");
            let message = err_message(py, err);
            assert_contains(&message, "energy_balance");
            assert_contains(&message, "electrical");

            // Topology: both accepted strings construct.
            Eps::new("direct_energy_transfer", 0.95, 0.9, None)
                .expect("direct_energy_transfer should construct");
            Eps::new("peak_power_tracking", 0.95, 0.9, Some(0.97))
                .expect("peak_power_tracking should construct");
            // peak_power_tracking REQUIRES mppt_efficiency.
            let err = Eps::new("peak_power_tracking", 0.95, 0.9, None)
                .expect_err("ppt without mppt efficiency should reject");
            assert_contains(&err_message(py, err), "requires mppt_efficiency");
            // direct_energy_transfer REJECTS one.
            let err = Eps::new("direct_energy_transfer", 0.95, 0.9, Some(0.97))
                .expect_err("det with mppt efficiency should reject");
            assert_contains(&err_message(py, err), "rejects a provided mppt_efficiency");
            // Unknown topology lists both accepted values.
            let err =
                Eps::new("regulated", 0.95, 0.9, None).expect_err("unknown topology should reject");
            let message = err_message(py, err);
            assert_contains(&message, "direct_energy_transfer");
            assert_contains(&message, "peak_power_tracking");

            // Eclipse model: both accepted strings parse; unknown lists
            // every accepted value (the compute-boundary parser).
            crate::modules::power::compute::parse_eclipse_model("cylindrical")
                .expect("cylindrical should parse");
            crate::modules::power::compute::parse_eclipse_model("conical")
                .expect("conical should parse");
            let err = crate::modules::power::compute::parse_eclipse_model("binary")
                .expect_err("unknown eclipse model should reject");
            let message = err_message(py, err);
            assert_contains(&message, "cylindrical");
            assert_contains(&message, "conical");
        });
    }

    /// MILESTONE KEY TEST (P8 load staticmethods): all four
    /// staticmethods build; an overlapping mode schedule rejects; plain
    /// construction rejects, directing to the staticmethods.
    #[test]
    fn power_load_staticmethods_construct_and_reject() {
        Python::initialize();
        Python::attach(|py| {
            let base = PowerLoad::base(12.5);
            assert!(matches!(base.kind, PowerLoadKind::Base { load_w } if load_w == 12.5));

            let modes = PowerLoad::mode_schedule(
                vec![("idle".to_string(), 5.0), ("science".to_string(), 40.0)],
                vec![
                    ("idle".to_string(), 0.0, 100.0),
                    ("science".to_string(), 100.0, 200.0),
                ],
            )
            .expect("mode schedule should build");
            assert!(matches!(modes.kind, PowerLoadKind::Modes(_)));

            let comms = PowerLoad::comms_transmit("tx-x".to_string(), vec![(0.0, 60.0)])
                .expect("comms transmit should build");
            assert!(matches!(comms.kind, PowerLoadKind::CommsTransmit { .. }));

            let payload = PowerLoad::payload_duty("cam".to_string(), 25.0, vec![(10.0, 20.0)])
                .expect("payload duty should build");
            assert!(matches!(payload.kind, PowerLoadKind::PayloadDuty(_)));

            // Overlapping mode schedule rejects through the core
            // disjointness rule.
            let err = PowerLoad::mode_schedule(
                vec![("idle".to_string(), 5.0)],
                vec![
                    ("idle".to_string(), 0.0, 100.0),
                    ("idle".to_string(), 50.0, 150.0),
                ],
            )
            .expect_err("overlapping mode schedule should reject");
            assert_contains(&err_message(py, err), "mode schedule windows");

            // Plain construction rejects, directing to the
            // staticmethods.
            let args = PyTuple::empty(py);
            let err = PowerLoad::new(&args, None)
                .expect_err("plain PowerLoad construction should reject");
            assert_contains(&err_message(py, err), "PowerLoad.base");
        });
    }

    /// MILESTONE KEY TEST (P9 python DTOs): the array variant groups
    /// are mutually exclusive (a violation names both legal groups),
    /// invalid parameters reject with the CORE field-naming messages,
    /// and the getters mirror the spec fields.
    #[test]
    fn degradation_specs_construct_select_variants_and_delegate_validation() {
        Python::initialize();
        Python::attach(|py| {
            // rate_per_year alone selects the annual-rate variant.
            let annual = ArrayDegradation::new(Some(0.02), None, None, None)
                .expect("annual-rate variant should construct");
            assert_eq!(annual.rate_per_year(), Some(0.02));
            assert_eq!(annual.bol_factor(), None);

            // The bol/eol trio selects the anchor variant.
            let bol_eol = ArrayDegradation::new(None, Some(1.0), Some(0.85), Some(15.0))
                .expect("bol/eol variant should construct");
            assert_eq!(bol_eol.rate_per_year(), None);
            assert_eq!(bol_eol.bol_factor(), Some(1.0));
            assert_eq!(bol_eol.eol_factor(), Some(0.85));
            assert_eq!(bol_eol.eol_years(), Some(15.0));

            // NEITHER group, BOTH groups, and a partial trio each
            // reject naming the two legal groups.
            for (rate, bol, eol, years) in [
                (None, None, None, None),
                (Some(0.02), Some(1.0), Some(0.85), Some(15.0)),
                (None, Some(1.0), None, None),
            ] {
                let err = ArrayDegradation::new(rate, bol, eol, years)
                    .expect_err("an illegal parameter combination should reject");
                let message = err_message(py, err);
                assert_contains(&message, "rate_per_year alone");
                assert_contains(&message, "bol_factor + eol_factor + eol_years");
            }

            // A fade rate of exactly 1.0 rejects with the CORE
            // field-naming message (the half-open [0, 1) window).
            let err = ArrayDegradation::new(Some(1.0), None, None, None)
                .expect_err("a unit fade rate should reject");
            assert_contains(&err_message(py, err), "rate_per_year");

            // Battery: None initial_fec resolves to exactly 0.0; a
            // negative one rejects naming the field.
            let battery = BatteryDegradation::new(0.01, 5e-5, None)
                .expect("battery degradation should construct");
            assert_eq!(battery.calendar_fade_per_year(), 0.01);
            assert_eq!(battery.cycle_fade_per_fec(), 5e-5);
            assert_eq!(battery.initial_fec(), 0.0);
            let err = BatteryDegradation::new(0.01, 5e-5, Some(-1.0))
                .expect_err("a negative initial_fec should reject");
            assert_contains(&err_message(py, err), "initial_fec");

            // Whole block: getters mirror; a NaN mission start rejects
            // naming the field; both components None is legal (zero
            // degradation).
            let block = PowerDegradation::new(
                0.0,
                Some(annual),
                Some(BatteryDegradation::new(0.01, 5e-5, Some(120.0)).expect("battery")),
            )
            .expect("degradation block should construct");
            assert_eq!(block.mission_start_et_s(), 0.0);
            assert_eq!(
                block.array().expect("array present").rate_per_year(),
                Some(0.02)
            );
            assert_eq!(block.battery().expect("battery present").initial_fec(), 120.0);
            let err = PowerDegradation::new(f64::NAN, None, None)
                .expect_err("a NaN mission start should reject");
            assert_contains(&err_message(py, err), "mission_start_et_s");
            PowerDegradation::new(0.0, None, None)
                .expect("both components None is legal (zero degradation)");
        });
    }

    /// MILESTONE KEY TEST (P9 subsystem threading): the keyword-only
    /// `degradation` block threads through `with_degradation` — it
    /// rejects on the EnergyBalance tier with the core tier-rule
    /// message and lowers on the Electrical tier.
    #[test]
    fn power_subsystem_threads_degradation_electrical_tier_only() {
        Python::initialize();
        Python::attach(|py| {
            let degradation = || {
                PowerDegradation::new(
                    0.0,
                    Some(
                        ArrayDegradation::new(Some(0.02), None, None, None)
                            .expect("array degradation"),
                    ),
                    None,
                )
                .expect("degradation block")
            };

            // EnergyBalance tier (no electrical block): the core
            // Electrical-tier-only rule rejects.
            let err = PowerSubsystem::new(
                solar_array(),
                battery(),
                loads(),
                None,
                None,
                None,
                Some(degradation()),
            )
            .expect_err("degradation on the energy tier should reject");
            assert_contains(
                &err_message(py, err),
                "mission-life degradation requires",
            );

            // Electrical tier: the block lowers and the core spec
            // carries it.
            let subsystem = PowerSubsystem::new(
                solar_array(),
                battery(),
                loads(),
                Some(electrical()),
                None,
                None,
                Some(degradation()),
            )
            .expect("degraded electrical subsystem should construct");
            assert_eq!(subsystem.fidelity(), "electrical");
            assert!(
                subsystem.spec.degradation().is_some(),
                "the core spec must carry the degradation block"
            );
        });
    }
}
