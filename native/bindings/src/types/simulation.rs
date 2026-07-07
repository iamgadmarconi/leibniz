//! Python-facing DTOs for the unified spacecraft-centric simulation API.
//!
//! The native-core surface returns one result per simulated spacecraft. Each
//! result can carry propagation, maneuver, ADCS, and RPO/guidance payloads;
//! comms stays an analysis layer over the completed trajectory.

use std::collections::BTreeMap;

use leibniz_config::dto::{
    adcs::adcs_component_config_from_json, lane_dynamics::lane_dynamics_from_json,
    rpo::rpo_component_config_from_json,
};
use native_core::{
    adcs::AocsComponentRunResponse,
    dynamics::{maneuvers::types::ManeuverPlan, rpo::RpoComponentRunResponse},
    simulation::{
        ComponentOutput, SimulatedObjectId, SimulatedSpacecraft as CoreSimulatedSpacecraft,
        SimulationRun as CoreSimulationRun, SpacecraftComponentSpec, StateRecordMetadata,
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
                let spec_json = self
                    .spec_json
                    .ok_or_else(|| PyValueError::new_err("ADCS component requires spec_json"))?;
                let config = adcs_component_config_from_json(&spec_json)
                    .map_err(|err| PyValueError::new_err(err.to_string()))?;
                SpacecraftComponentSpec::adcs(self.id.unwrap_or_else(|| "adcs".to_string()), config)
                    .map_err(to_py_err)
            }
            "rpo" => {
                let spec_json = self
                    .spec_json
                    .ok_or_else(|| PyValueError::new_err("RPO component requires spec_json"))?;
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
    /// JSON string of the frozen lane-dynamics DTO block, when this lane
    /// carries truth dynamics. `None` yields a component-only lane.
    pub(crate) dynamics: Option<String>,
    /// Maneuver plan folded into the lane dynamics spec (only valid on a
    /// scenario-derived dynamics model).
    pub(crate) dynamics_maneuver_plan: Option<PyManeuverPlan>,
}

#[pymethods]
impl SimulationSpacecraft {
    #[new]
    #[pyo3(signature = (id, spacecraft, state, components, dynamics = None, dynamics_maneuver_plan = None))]
    fn new(
        id: String,
        spacecraft: PySpacecraftSpec,
        state: PySpacecraftState,
        components: Vec<SimulationComponentSpec>,
        dynamics: Option<String>,
        dynamics_maneuver_plan: Option<PyManeuverPlan>,
    ) -> Self {
        Self {
            id,
            spacecraft,
            state,
            components,
            dynamics,
            dynamics_maneuver_plan,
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

    #[getter]
    fn dynamics(&self) -> Option<String> {
        self.dynamics.clone()
    }

    #[getter]
    fn dynamics_maneuver_plan(&self) -> Option<PyManeuverPlan> {
        self.dynamics_maneuver_plan.clone()
    }

    fn __repr__(&self) -> String {
        format!(
            "SimulationSpacecraft(id={}, dynamics={})",
            self.id,
            self.dynamics.is_some()
        )
    }
}

impl SimulationSpacecraft {
    pub(crate) fn into_core(self) -> PyResult<CoreSimulatedSpacecraft> {
        let components = self
            .components
            .into_iter()
            .map(SimulationComponentSpec::into_core)
            .collect::<PyResult<Vec<_>>>()?;

        // Lower the dynamics block BEFORE constructing the core object:
        // `CoreSimulatedSpacecraft` validates on construction, and a
        // component-free lane is only valid once its dynamics is attached.
        let dynamics = match self.dynamics {
            None => None,
            Some(dynamics_json) => {
                let mut spec = lane_dynamics_from_json(&dynamics_json)
                    .map_err(|err| PyValueError::new_err(err.to_string()))?;
                if let Some(plan) = self.dynamics_maneuver_plan {
                    if !spec.maneuver_plan.is_empty() {
                        return Err(PyValueError::new_err(
                            "lane dynamics maneuver plan supplied both in the dynamics JSON block \
                             ('maneuvers') and via dynamics_maneuver_plan; provide it in exactly one place",
                        ));
                    }
                    spec.maneuver_plan = plan.core_plan().clone();
                }
                Some(spec)
            }
        };

        CoreSimulatedSpacecraft::new_with_dynamics(
            SimulatedObjectId::new(self.id).map_err(to_py_err)?,
            self.spacecraft.to_core()?,
            self.state.to_core()?,
            components,
            dynamics,
        )
        .map_err(to_py_err)
    }
}

#[derive(Debug, Clone)]
enum SimulationComponentPayload {
    Adcs(PyAdcsResult),
    Rpo(PyRpoResult),
}

impl SimulationComponentPayload {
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

type ComponentPayloadConverter = fn(&ComponentOutput) -> Option<SimulationComponentPayload>;

const COMPONENT_PAYLOAD_CONVERTERS: &[ComponentPayloadConverter] =
    &[convert_adcs_payload, convert_rpo_payload];

fn convert_adcs_payload(output: &ComponentOutput) -> Option<SimulationComponentPayload> {
    output
        .payload::<AocsComponentRunResponse>()
        .map(|response| {
            SimulationComponentPayload::Adcs(PyAdcsResult::from_response(response.clone()))
        })
}

fn convert_rpo_payload(output: &ComponentOutput) -> Option<SimulationComponentPayload> {
    output.payload::<RpoComponentRunResponse>().map(|response| {
        SimulationComponentPayload::Rpo(PyRpoResult::from_response(response.clone()))
    })
}

fn convert_component_payload(output: &ComponentOutput) -> Option<SimulationComponentPayload> {
    COMPONENT_PAYLOAD_CONVERTERS
        .iter()
        .find_map(|converter| converter(output))
}

#[pyclass(name = "SimulationComponentOutput", frozen, skip_from_py_object)]
#[derive(Debug, Clone)]
pub struct SimulationComponentOutput {
    id: String,
    kind: String,
    channel: String,
    payload_type: String,
    payload: SimulationComponentPayload,
}

#[pymethods]
impl SimulationComponentOutput {
    #[getter]
    fn id(&self) -> String {
        self.id.clone()
    }

    #[getter]
    fn kind(&self) -> String {
        self.kind.clone()
    }

    #[getter]
    fn channel(&self) -> String {
        self.channel.clone()
    }

    #[getter]
    fn payload_type(&self) -> String {
        self.payload_type.clone()
    }

    #[getter]
    fn payload(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        self.payload.to_py(py)
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("id", self.id.clone())?;
        d.set_item("kind", self.kind.clone())?;
        d.set_item("channel", self.channel.clone())?;
        d.set_item("payload_type", self.payload_type.clone())?;
        d.set_item("payload", self.payload.to_dict(py)?)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "SimulationComponentOutput(id={}, kind={}, channel={})",
            self.id, self.kind, self.channel
        )
    }
}

#[pyclass(name = "SimulationStateRecord", frozen, skip_from_py_object)]
#[derive(Debug, Clone)]
pub struct SimulationStateRecord {
    channel: String,
    component_id: Option<String>,
    quantity: String,
    payload_type: String,
    producer_component_id: String,
    producer_phase: String,
    tick_index: Option<usize>,
    time_s: Option<f64>,
    history_index: usize,
}

#[pymethods]
impl SimulationStateRecord {
    #[getter]
    fn channel(&self) -> String {
        self.channel.clone()
    }

    #[getter]
    fn component_id(&self) -> Option<String> {
        self.component_id.clone()
    }

    #[getter]
    fn quantity(&self) -> String {
        self.quantity.clone()
    }

    #[getter]
    fn payload_type(&self) -> String {
        self.payload_type.clone()
    }

    #[getter]
    fn producer_component_id(&self) -> String {
        self.producer_component_id.clone()
    }

    #[getter]
    fn producer_phase(&self) -> String {
        self.producer_phase.clone()
    }

    #[getter]
    fn tick_index(&self) -> Option<usize> {
        self.tick_index
    }

    #[getter]
    fn time_s(&self) -> Option<f64> {
        self.time_s
    }

    #[getter]
    fn history_index(&self) -> usize {
        self.history_index
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("channel", self.channel.clone())?;
        d.set_item("component_id", self.component_id.clone())?;
        d.set_item("quantity", self.quantity.clone())?;
        d.set_item("payload_type", self.payload_type.clone())?;
        d.set_item("producer_component_id", self.producer_component_id.clone())?;
        d.set_item("producer_phase", self.producer_phase.clone())?;
        d.set_item("tick_index", self.tick_index)?;
        d.set_item("time_s", self.time_s)?;
        d.set_item("history_index", self.history_index)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "SimulationStateRecord(channel={}, quantity={}, component_id={:?})",
            self.channel, self.quantity, self.component_id
        )
    }
}

impl SimulationStateRecord {
    fn from_core(record: StateRecordMetadata) -> Self {
        let provenance = record.provenance();
        Self {
            channel: record.channel().as_str().to_string(),
            component_id: record.component_id().map(str::to_string),
            quantity: record.quantity().to_string(),
            payload_type: record.payload_type_name().to_string(),
            producer_component_id: provenance.component_id.clone(),
            producer_phase: provenance.phase.as_str().to_string(),
            tick_index: provenance.tick_index,
            time_s: provenance.time_s,
            history_index: record.history_index(),
        }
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
    state_records: Vec<SimulationStateRecord>,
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
    fn components<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let components = PyDict::new(py);
        for (id, output) in &self.components {
            components.set_item(id, Py::new(py, output.clone())?)?;
        }
        Ok(components)
    }

    fn component(&self, id: &str) -> Option<SimulationComponentOutput> {
        self.components.get(id).cloned()
    }

    fn components_by_kind(&self, kind: &str) -> Vec<SimulationComponentOutput> {
        self.components
            .values()
            .filter(|output| output.kind == kind)
            .cloned()
            .collect()
    }

    #[getter]
    fn state_records(&self) -> Vec<SimulationStateRecord> {
        self.state_records.clone()
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        let components = PyDict::new(py);
        let state_records = PyList::empty(py);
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
        for (id, output) in &self.components {
            components.set_item(id, output.to_dict(py)?)?;
        }
        d.set_item("components", components)?;
        for record in &self.state_records {
            state_records.append(record.to_dict(py)?)?;
        }
        d.set_item("state_records", state_records)?;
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
        for (id, output) in run.components() {
            let Some(payload) = convert_component_payload(output) else {
                continue;
            };
            components.insert(
                id.clone(),
                SimulationComponentOutput {
                    id: output.component_id().to_string(),
                    kind: output.kind().as_str().to_string(),
                    channel: output.channel().as_str().to_string(),
                    payload_type: output.payload_type_name().to_string(),
                    payload,
                },
            );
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
            state_records: run
                .state_record_index()
                .into_iter()
                .map(SimulationStateRecord::from_core)
                .collect(),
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
