//! Python-facing DTOs for the unified spacecraft-centric simulation API.
//!
//! The native-core surface returns one result per simulated spacecraft. Each
//! result can carry propagation, maneuver, ADCS, and RPO/guidance payloads;
//! comms stays an analysis layer over the completed trajectory.

use std::collections::BTreeMap;

use leibniz_config::dto::{
    adcs::adcs_component_config_from_json, rpo::rpo_component_config_from_json,
};
use native_core::{
    adcs::AocsSimulationResponse,
    dynamics::{maneuvers::types::ManeuverPlan, rpo::RpoSimulationResponse},
    simulation::{
        SimulatedObjectId, SimulatedSpacecraft as CoreSimulatedSpacecraft,
        SimulationRun as CoreSimulationRun, SpacecraftComponentSpec,
    },
};
use pyo3::{
    exceptions::PyValueError,
    prelude::*,
    types::{PyDict, PyList},
};

use crate::{
    support::py_errors::to_py_err,
    types::{
        adcs::result::PyAdcsResult,
        dynamics::trajectory::Trajectory,
        mission::{
            maneuver_plan::PyManeuverPlan,
            spacecraft::{PySpacecraftSpec, PySpacecraftState},
        },
        rpo::result::PyRpoResult,
        runtime::result::{
            AccelerationDiagnostics, ManeuverExecutionReport, PyCacheStats, PyEventOutcome,
            PyProviderCacheStats,
        },
    },
};

#[pyclass(name = "SimulationComponent", from_py_object)]
#[derive(Debug, Clone)]
pub struct SimulationComponentSpec {
    pub(crate) component_type: String,
    pub(crate) id: Option<String>,
    pub(crate) spec_json: Option<String>,
    pub(crate) maneuver_plan: Option<PyManeuverPlan>,
}

#[pymethods]
impl SimulationComponentSpec {
    #[new]
    #[pyo3(signature = (component_type, id = None, spec_json = None, maneuver_plan = None))]
    fn new(
        component_type: String,
        id: Option<String>,
        spec_json: Option<String>,
        maneuver_plan: Option<PyManeuverPlan>,
    ) -> Self {
        Self {
            component_type,
            id,
            spec_json,
            maneuver_plan,
        }
    }

    #[getter]
    fn component_type(&self) -> String {
        self.component_type.clone()
    }

    #[getter]
    fn id(&self) -> Option<String> {
        self.id.clone()
    }

    #[getter]
    fn spec_json(&self) -> Option<String> {
        self.spec_json.clone()
    }

    #[getter]
    fn maneuver_plan(&self) -> Option<PyManeuverPlan> {
        self.maneuver_plan.clone()
    }

    fn __repr__(&self) -> String {
        match &self.id {
            Some(id) => format!(
                "SimulationComponent(type={}, id={})",
                self.component_type, id
            ),
            None => format!("SimulationComponent(type={})", self.component_type),
        }
    }
}

impl SimulationComponentSpec {
    pub(crate) fn into_core(self) -> PyResult<SpacecraftComponentSpec> {
        let component_type = self.component_type.trim().to_ascii_lowercase();
        match component_type.as_str() {
            "trajectory" => {
                let plan = self
                    .maneuver_plan
                    .map(|plan| plan.core_plan().clone())
                    .unwrap_or_else(ManeuverPlan::default);
                SpacecraftComponentSpec::trajectory(
                    self.id.unwrap_or_else(|| "trajectory".to_string()),
                    plan,
                )
                .map_err(to_py_err)
            }
            "adcs" => {
                let spec_json = self.spec_json.ok_or_else(|| {
                    PyValueError::new_err("ADCS simulation component requires spec_json")
                })?;
                let config = adcs_component_config_from_json(&spec_json)
                    .map_err(|err| PyValueError::new_err(err.to_string()))?;
                SpacecraftComponentSpec::adcs(self.id.unwrap_or_else(|| "adcs".to_string()), config)
                    .map_err(to_py_err)
            }
            "rpo" => {
                let spec_json = self.spec_json.ok_or_else(|| {
                    PyValueError::new_err("RPO simulation component requires spec_json")
                })?;
                let config = rpo_component_config_from_json(&spec_json)
                    .map_err(|err| PyValueError::new_err(err.to_string()))?;
                SpacecraftComponentSpec::rpo(self.id.unwrap_or_else(|| "rpo".to_string()), config)
                    .map_err(to_py_err)
            }
            other => Err(PyValueError::new_err(format!(
                "unknown simulation component type '{other}'"
            ))),
        }
    }
}

#[pyclass(name = "SimulationSpacecraft", from_py_object)]
#[derive(Debug, Clone)]
pub struct SimulationSpacecraft {
    pub(crate) id: String,
    pub(crate) spacecraft: PySpacecraftSpec,
    pub(crate) state: PySpacecraftState,
    pub(crate) components: Vec<SimulationComponentSpec>,
}

#[pymethods]
impl SimulationSpacecraft {
    #[new]
    #[pyo3(signature = (id, spacecraft, state, components))]
    fn new(
        id: String,
        spacecraft: PySpacecraftSpec,
        state: PySpacecraftState,
        components: Vec<SimulationComponentSpec>,
    ) -> Self {
        Self {
            id,
            spacecraft,
            state,
            components,
        }
    }

    #[getter]
    fn id(&self) -> String {
        self.id.clone()
    }

    #[getter]
    fn spacecraft(&self) -> PySpacecraftSpec {
        self.spacecraft.clone()
    }

    #[getter]
    fn state(&self) -> PySpacecraftState {
        self.state.clone()
    }

    #[getter]
    fn components(&self) -> Vec<SimulationComponentSpec> {
        self.components.clone()
    }

    fn __repr__(&self) -> String {
        format!("SimulationSpacecraft(id={})", self.id)
    }
}

impl SimulationSpacecraft {
    pub(crate) fn into_core(self) -> PyResult<CoreSimulatedSpacecraft> {
        let components = self
            .components
            .into_iter()
            .map(SimulationComponentSpec::into_core)
            .collect::<PyResult<Vec<_>>>()?;

        CoreSimulatedSpacecraft::new(
            SimulatedObjectId::new(self.id).map_err(to_py_err)?,
            self.spacecraft.to_core()?,
            self.state.to_core()?,
            components,
        )
        .map_err(to_py_err)
    }
}

#[derive(Debug, Clone)]
enum SimulationComponentOutput {
    Adcs(PyAdcsResult),
    Rpo(PyRpoResult),
}

impl SimulationComponentOutput {
    fn to_py(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        match self {
            Self::Adcs(result) => Ok(Py::new(py, result.clone())?.into_any()),
            Self::Rpo(result) => Ok(Py::new(py, result.clone())?.into_any()),
        }
    }

    fn to_dict(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        let output = self.to_py(py)?;
        Ok(output.bind(py).call_method0("to_dict")?.unbind())
    }
}

#[pyclass(name = "SpacecraftSimulationResult", frozen, skip_from_py_object)]
#[derive(Debug, Clone)]
pub struct SpacecraftSimulationResult {
    pub(crate) id: String,
    pub(crate) trajectory: Option<Trajectory>,
    pub(crate) event: Option<PyEventOutcome>,
    pub(crate) maneuver_report: Option<ManeuverExecutionReport>,
    pub(crate) accel_diagnostics: Option<AccelerationDiagnostics>,
    pub(crate) provider_cache_stats: Option<PyProviderCacheStats>,
    pub(crate) egm_cache_stats: Option<PyCacheStats>,
    pub(crate) adcs: Option<PyAdcsResult>,
    pub(crate) rpo: Option<PyRpoResult>,
    components: BTreeMap<String, SimulationComponentOutput>,
}

#[pymethods]
impl SpacecraftSimulationResult {
    #[getter]
    fn id(&self) -> String {
        self.id.clone()
    }

    #[getter]
    fn trajectory(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        match &self.trajectory {
            Some(trajectory) => Ok(Py::new(py, trajectory.clone())?.into_any()),
            None => Ok(py.None()),
        }
    }

    #[getter]
    fn event(&self) -> Option<PyEventOutcome> {
        self.event.clone()
    }

    #[getter]
    fn maneuver_report(&self) -> Option<ManeuverExecutionReport> {
        self.maneuver_report.clone()
    }

    #[getter]
    fn accel_diagnostics(&self) -> Option<AccelerationDiagnostics> {
        self.accel_diagnostics.clone()
    }

    #[getter]
    fn provider_cache_stats(&self) -> Option<PyProviderCacheStats> {
        self.provider_cache_stats.clone()
    }

    #[getter]
    fn egm_cache_stats(&self) -> Option<PyCacheStats> {
        self.egm_cache_stats
    }

    #[getter]
    fn adcs(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        match &self.adcs {
            Some(result) => Ok(Py::new(py, result.clone())?.into_any()),
            None => Ok(py.None()),
        }
    }

    #[getter]
    fn rpo(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        match &self.rpo {
            Some(result) => Ok(Py::new(py, result.clone())?.into_any()),
            None => Ok(py.None()),
        }
    }

    #[getter]
    fn components<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let components = PyDict::new(py);
        for (id, output) in &self.components {
            components.set_item(id, output.to_py(py)?)?;
        }
        Ok(components)
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        let components = PyDict::new(py);
        d.set_item("id", self.id.clone())?;
        if let Some(trajectory) = &self.trajectory {
            let trajectory = Py::new(py, trajectory.clone())?;
            d.set_item("trajectory", trajectory.bind(py).call_method0("to_dict")?)?;
        } else {
            d.set_item("trajectory", py.None())?;
        }
        if let Some(event) = &self.event {
            d.set_item("event", event.to_dict(py)?)?;
        } else {
            d.set_item("event", py.None())?;
        }
        if let Some(report) = &self.maneuver_report {
            d.set_item("maneuver_report", report.to_dict(py)?)?;
        } else {
            d.set_item("maneuver_report", py.None())?;
        }
        if let Some(diag) = &self.accel_diagnostics {
            d.set_item("accel_diagnostics", diag.to_dict(py)?)?;
        } else {
            d.set_item("accel_diagnostics", py.None())?;
        }
        if let Some(stats) = &self.provider_cache_stats {
            d.set_item("provider_cache_stats", stats.to_dict(py)?)?;
        } else {
            d.set_item("provider_cache_stats", py.None())?;
        }
        if let Some(stats) = &self.egm_cache_stats {
            d.set_item("egm_cache_stats", stats.to_dict(py)?)?;
        } else {
            d.set_item("egm_cache_stats", py.None())?;
        }
        if let Some(adcs) = &self.adcs {
            let adcs = Py::new(py, adcs.clone())?;
            let value = adcs.bind(py).call_method0("to_dict")?;
            d.set_item("adcs", &value)?;
        } else {
            d.set_item("adcs", py.None())?;
        }
        if let Some(rpo) = &self.rpo {
            let rpo = Py::new(py, rpo.clone())?;
            let value = rpo.bind(py).call_method0("to_dict")?;
            d.set_item("rpo", &value)?;
        } else {
            d.set_item("rpo", py.None())?;
        }
        for (id, output) in &self.components {
            components.set_item(id, output.to_dict(py)?)?;
        }
        d.set_item("components", components)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "SpacecraftSimulationResult(id={}, points={})",
            self.id,
            self.trajectory
                .as_ref()
                .map(|trajectory| trajectory.inner.n_points())
                .unwrap_or(0)
        )
    }
}

impl SpacecraftSimulationResult {
    fn from_core(run: &native_core::simulation::SpacecraftRun) -> PyResult<Self> {
        let mut components = BTreeMap::new();
        let mut adcs = None;
        let mut rpo = None;
        for (id, output) in run.components() {
            if let Some(response) = output.payload::<AocsSimulationResponse>() {
                let result = PyAdcsResult::from_response(response.clone());
                if adcs.is_none() {
                    adcs = Some(result.clone());
                }
                components.insert(id.clone(), SimulationComponentOutput::Adcs(result));
            } else if let Some(response) = output.payload::<RpoSimulationResponse>() {
                let result = PyRpoResult::from_response(response.clone());
                if rpo.is_none() {
                    rpo = Some(result.clone());
                }
                components.insert(id.clone(), SimulationComponentOutput::Rpo(result));
            }
        }

        Ok(Self {
            id: run.id().as_str().to_string(),
            trajectory: run
                .trajectory()
                .cloned()
                .map(Trajectory::from_core)
                .transpose()?,
            event: run.event().cloned().map(PyEventOutcome::from_core),
            maneuver_report: run
                .maneuver_report()
                .cloned()
                .map(ManeuverExecutionReport::from_core),
            accel_diagnostics: run
                .accel_diagnostics()
                .cloned()
                .map(AccelerationDiagnostics::from_core),
            provider_cache_stats: run
                .provider_cache_stats()
                .cloned()
                .map(PyProviderCacheStats::from_core),
            egm_cache_stats: run.egm_cache_stats().cloned().map(PyCacheStats::from_core),
            adcs,
            rpo,
            components,
        })
    }
}

#[pyclass(name = "SimulationRun", frozen, skip_from_py_object)]
#[derive(Debug, Clone)]
pub struct SimulationRun {
    pub(crate) time_grid_s: Vec<f64>,
    pub(crate) spacecraft: Vec<SpacecraftSimulationResult>,
}

#[pymethods]
impl SimulationRun {
    #[getter]
    fn time_grid_s(&self) -> Vec<f64> {
        self.time_grid_s.clone()
    }

    #[getter]
    fn spacecraft(&self) -> Vec<SpacecraftSimulationResult> {
        self.spacecraft.clone()
    }

    #[getter]
    fn spacecraft_ids(&self) -> Vec<String> {
        self.spacecraft
            .iter()
            .map(|result| result.id.clone())
            .collect()
    }

    fn spacecraft_by_id(&self, id: &str) -> Option<SpacecraftSimulationResult> {
        self.spacecraft
            .iter()
            .find(|result| result.id == id)
            .cloned()
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        let spacecraft = PyList::empty(py);
        for result in &self.spacecraft {
            spacecraft.append(result.to_dict(py)?)?;
        }
        d.set_item("time_grid_s", self.time_grid_s.clone())?;
        d.set_item("spacecraft", spacecraft)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "SimulationRun(time_grid_s={}, spacecraft={})",
            self.time_grid_s.len(),
            self.spacecraft.len()
        )
    }
}

impl SimulationRun {
    pub(crate) fn from_core(run: CoreSimulationRun) -> PyResult<Self> {
        let time_grid_s = run.time_grid_s().to_vec();
        let spacecraft = run
            .spacecraft()
            .iter()
            .map(SpacecraftSimulationResult::from_core)
            .collect::<PyResult<Vec<_>>>()?;
        Ok(Self {
            time_grid_s,
            spacecraft,
        })
    }
}
