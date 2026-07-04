//! Power-subsystem argument DTOs (C10): solar array, battery, loads,
//! and the aggregated power subsystem (single home:
//! `native_core::mission::power`).
//!
//! FROZEN conventions: power W, energy Wh, areas m^2, efficiencies and
//! fractions in (0, 1]; the LVLH array normal uses the frozen M4 RSW
//! triad (x radial, y along-track, z orbit-normal). Python names and
//! constructor signatures are FROZEN; every constructor delegates
//! validation to the core spec constructors (never duplicated here) and
//! maps `LeibnizError` via `to_py_err`.

use native_core::mission::power::{
    BatterySpec, LoadSpec, PowerSubsystem as CorePowerSubsystem, SolarArrayPointing, SolarArraySpec,
};
use pyo3::prelude::*;

use crate::support::py_errors::to_py_err;

/// Solar array spec (wraps `native_core::mission::power::SolarArraySpec`).
#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct SolarArray {
    pub(crate) spec: SolarArraySpec,
}

#[pymethods]
impl SolarArray {
    /// Ideal sun tracking: incidence factor exactly 1.0 whenever sunlit.
    #[staticmethod]
    fn sun_tracking(area_m2: f64, cell_efficiency: f64) -> PyResult<Self> {
        SolarArraySpec::new(area_m2, cell_efficiency, SolarArrayPointing::SunTracking)
            .map(|spec| Self { spec })
            .map_err(to_py_err)
    }

    /// Array normal fixed in the LVLH frame (frozen M4 RSW triad).
    #[staticmethod]
    fn body_fixed_lvlh(
        area_m2: f64,
        cell_efficiency: f64,
        normal_lvlh: [f64; 3],
    ) -> PyResult<Self> {
        SolarArraySpec::new(
            area_m2,
            cell_efficiency,
            SolarArrayPointing::BodyFixedLvlh { normal_lvlh },
        )
        .map(|spec| Self { spec })
        .map_err(to_py_err)
    }

    fn __repr__(&self) -> String {
        format!(
            "SolarArray(area_m2={}, cell_efficiency={})",
            self.spec.area_m2(),
            self.spec.cell_efficiency()
        )
    }
}

/// Battery spec (wraps `native_core::mission::power::BatterySpec`).
#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct Battery {
    pub(crate) spec: BatterySpec,
}

#[pymethods]
impl Battery {
    #[new]
    #[pyo3(signature = (capacity_wh, depth_of_discharge_limit, charge_efficiency, discharge_efficiency))]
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

/// Electrical loads spec (wraps `native_core::mission::power::LoadSpec`):
/// a base load plus named per-transmitter transmit loads, W.
#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct Loads {
    pub(crate) spec: LoadSpec,
}

#[pymethods]
impl Loads {
    #[new]
    #[pyo3(signature = (base_load_w, transmit_loads = Vec::new()))]
    fn new(base_load_w: f64, transmit_loads: Vec<(String, f64)>) -> PyResult<Self> {
        LoadSpec::new(base_load_w, transmit_loads)
            .map(|spec| Self { spec })
            .map_err(to_py_err)
    }

    fn __repr__(&self) -> String {
        format!(
            "Loads(base_load_w={}, transmit_loads={})",
            self.spec.base_load_w(),
            self.spec.transmit_loads_w().len()
        )
    }
}

/// Spacecraft power subsystem (wraps
/// `native_core::mission::power::PowerSubsystem`): solar array, battery,
/// loads — gates the transmit (drain) side of the C7 simulation.
#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct PowerSubsystem {
    pub(crate) spec: CorePowerSubsystem,
}

#[pymethods]
impl PowerSubsystem {
    #[new]
    #[pyo3(signature = (solar_array, battery, loads))]
    fn new(solar_array: SolarArray, battery: Battery, loads: Loads) -> PyResult<Self> {
        CorePowerSubsystem::new(solar_array.spec, battery.spec, loads.spec)
            .map(|spec| Self { spec })
            .map_err(to_py_err)
    }

    fn __repr__(&self) -> String {
        format!(
            "PowerSubsystem(capacity_wh={}, base_load_w={})",
            self.spec.battery().capacity_wh(),
            self.spec.loads().base_load_w()
        )
    }
}
