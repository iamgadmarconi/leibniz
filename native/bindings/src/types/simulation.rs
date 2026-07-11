//! Python-facing DTOs for the unified spacecraft-centric simulation API.
//!
//! The native-core surface returns one result per simulated spacecraft. Each
//! result can carry propagation, maneuver, ADCS, and RPO/guidance payloads;
//! comms stays an analysis layer over the completed trajectory.
//!
//! K6: each result also carries the kernel-authoritative object-state trace
//! (`object_state_samples` / `object_state_array` / `object_state_layout`) —
//! the `SimulationRun` trace is the ONLY consumer surface for authoritative
//! absolute state.
//!
//! FROZEN conventions: scalar-first Hamilton quaternion `[qw, qx, qy, qz]`,
//! body-to-inertial (`v_I = C_BI(q) v_B`); translational km, km/s;
//! rotational SI (rad, rad/s, N*m*s, kg).

use std::{
    collections::BTreeMap,
    sync::{Arc, Mutex},
};

use leibniz_config::dto::{
    adcs::adcs_component_config_from_json, lane_dynamics::lane_dynamics_from_json,
    rpo::rpo_component_config_from_json,
};
use native_core::{
    mission::spacecraft::SpacecraftState as CoreSpacecraftState,
    simulation::{
        ComponentOutput, ObjectStateLayoutDescriptor as CoreObjectStateLayoutDescriptor,
        ObjectStateSample as CoreObjectStateSample, SIMULATION_RUN_SCHEMA_VERSION,
        SimulatedObjectId, SimulatedSpacecraft as CoreSimulatedSpacecraft,
        SimulationRun as CoreSimulationRun, SimulationTransportCopyBudget, SpacecraftComponentSpec,
        StateRecordMetadata,
    },
};
use numpy::{PyArray1, PyArray2};
use pyo3::{exceptions::PyValueError, prelude::*, types::PyDict};

use crate::{
    support::{json_ops::json_value_to_py_dict, py_arrays::flat_to_pyarray2, py_errors::to_py_err},
    types::{
        adcs::result::PyAdcsResult,
        dynamics::trajectory::Trajectory,
        mission::{
            maneuver_plan::PyManeuverPlan,
            spacecraft::{PySpacecraftSpec, PySpacecraftState},
        },
        rpo::result::PyRpoResult,
        runtime::result::{
            AccelerationDiagnostics, ManeuverExecutionReport, PyEventOutcome,
            RigidBodyTorqueDiagnostics,
        },
    },
};

#[pyclass(name = "SimulationComponent", from_py_object)]
#[derive(Debug, Clone)]
pub struct SimulationComponentSpec {
    pub(crate) component_type: String,
    pub(crate) id: Option<String>,
    pub(crate) spec_json: Option<String>,
}

#[pymethods]
impl SimulationComponentSpec {
    #[new]
    #[pyo3(signature = (component_type, id = None, spec_json = None))]
    fn new(component_type: String, id: Option<String>, spec_json: Option<String>) -> Self {
        Self {
            component_type,
            id,
            spec_json,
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
        enum BuiltInComponent {
            Adcs,
            Rpo,
        }

        let component = match self.component_type.trim().to_ascii_lowercase().as_str() {
            "adcs" => BuiltInComponent::Adcs,
            "rpo" => BuiltInComponent::Rpo,
            "trajectory" => {
                return Err(PyValueError::new_err(
                    "trajectory truth belongs in dynamics; explicit trajectory components are not supported",
                ));
            }
            other => {
                return Err(PyValueError::new_err(format!(
                    "unknown simulation component type '{other}'; expected 'adcs' or 'rpo'"
                )));
            }
        };
        match component {
            BuiltInComponent::Adcs => {
                let spec_json = self
                    .spec_json
                    .ok_or_else(|| PyValueError::new_err("ADCS component requires spec_json"))?;
                let config = adcs_component_config_from_json(&spec_json)
                    .map_err(|err| PyValueError::new_err(err.to_string()))?;
                SpacecraftComponentSpec::adcs(self.id.unwrap_or_else(|| "adcs".to_string()), config)
                    .map_err(to_py_err)
            }
            BuiltInComponent::Rpo => {
                let spec_json = self
                    .spec_json
                    .ok_or_else(|| PyValueError::new_err("RPO component requires spec_json"))?;
                let config = rpo_component_config_from_json(&spec_json)
                    .map_err(|err| PyValueError::new_err(err.to_string()))?;
                SpacecraftComponentSpec::rpo(self.id.unwrap_or_else(|| "rpo".to_string()), config)
                    .map_err(to_py_err)
            }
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
    /// JSON string of the required frozen lane-dynamics DTO block.
    pub(crate) dynamics: String,
    /// Maneuver plan folded into the lane dynamics spec (only valid on a
    /// scenario-derived dynamics model).
    pub(crate) dynamics_maneuver_plan: Option<PyManeuverPlan>,
}

#[pymethods]
impl SimulationSpacecraft {
    #[new]
    #[pyo3(signature = (id, spacecraft, state, components, dynamics, dynamics_maneuver_plan = None))]
    fn new(
        id: String,
        spacecraft: PySpacecraftSpec,
        state: PySpacecraftState,
        components: Vec<SimulationComponentSpec>,
        dynamics: String,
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
    fn dynamics(&self) -> String {
        self.dynamics.clone()
    }

    #[getter]
    fn dynamics_maneuver_plan(&self) -> Option<PyManeuverPlan> {
        self.dynamics_maneuver_plan.clone()
    }

    fn __repr__(&self) -> String {
        format!("SimulationSpacecraft(id={}, dynamics=required)", self.id)
    }
}

impl SimulationSpacecraft {
    pub(crate) fn into_core(self) -> PyResult<CoreSimulatedSpacecraft> {
        let components = self
            .components
            .into_iter()
            .map(SimulationComponentSpec::into_core)
            .collect::<PyResult<Vec<_>>>()?;

        let mut dynamics = lane_dynamics_from_json(&self.dynamics)
            .map_err(|err| PyValueError::new_err(err.to_string()))?;
        if let Some(plan) = self.dynamics_maneuver_plan {
            if !dynamics.maneuver_plan.is_empty() {
                return Err(PyValueError::new_err(
                    "lane dynamics maneuver plan supplied both in the dynamics JSON block \
                     ('maneuvers') and via dynamics_maneuver_plan; provide it in exactly one place",
                ));
            }
            dynamics.maneuver_plan = plan.core_plan().clone();
        }

        CoreSimulatedSpacecraft::new(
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
}

fn convert_component_payload(output: &Arc<ComponentOutput>) -> SimulationComponentPayload {
    match output.as_ref() {
        ComponentOutput::Adcs { .. } => SimulationComponentPayload::Adcs(
            PyAdcsResult::from_component_output(Arc::clone(output)),
        ),
        ComponentOutput::Rpo { .. } => {
            SimulationComponentPayload::Rpo(PyRpoResult::from_component_output(Arc::clone(output)))
        }
    }
}

fn convert_component_output(output: Arc<ComponentOutput>) -> SimulationComponentOutput {
    SimulationComponentOutput { output }
}

#[pyclass(name = "SimulationComponentOutput", frozen, skip_from_py_object)]
#[derive(Debug, Clone)]
pub struct SimulationComponentOutput {
    output: Arc<ComponentOutput>,
}

#[pymethods]
impl SimulationComponentOutput {
    #[getter]
    fn id(&self) -> String {
        self.output.component_id().to_string()
    }

    #[getter]
    fn kind(&self) -> String {
        self.output.kind().as_str().to_string()
    }

    #[getter]
    fn channel(&self) -> String {
        self.output.channel().as_str().to_string()
    }

    #[getter]
    fn payload_type(&self) -> String {
        self.output.wire_payload_tag().to_string()
    }

    #[getter]
    fn payload(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        convert_component_payload(&self.output).to_py(py)
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let value = leibniz_config::output::component_output_value(self.output.as_ref())
            .map_err(|error| PyValueError::new_err(error.to_string()))?;
        json_value_to_py_dict(py, &value)
    }

    fn __repr__(&self) -> String {
        format!(
            "SimulationComponentOutput(id={}, kind={}, channel={})",
            self.output.component_id(),
            self.output.kind().as_str(),
            self.output.channel().as_str()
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
    write_stage: String,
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
    fn write_stage(&self) -> String {
        self.write_stage.clone()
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
        d.set_item("write_stage", self.write_stage.clone())?;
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
    fn from_core(record: StateRecordMetadata<'_>) -> Self {
        let provenance = record.provenance();
        Self {
            channel: record.channel().as_str().to_string(),
            component_id: record.component_id().map(str::to_string),
            quantity: record.quantity().to_string(),
            payload_type: record.payload_wire_tag().as_str().to_string(),
            producer_component_id: provenance.component_id.to_string(),
            producer_phase: provenance.phase.as_str().to_string(),
            write_stage: provenance.stage.as_str().to_string(),
            tick_index: provenance.tick_index,
            time_s: provenance.time_s,
            history_index: record.history_index(),
        }
    }
}

/// One kernel-authoritative object-state sample from the lane trace
/// (K6: the `SimulationRun` trace is the ONLY consumer surface for
/// authoritative absolute state).
///
/// Retains the core state through the same immutable allocation as the native
/// run. Python DTOs and flat vectors are materialized only when requested.
///
/// FROZEN conventions: scalar-first Hamilton quaternion `[qw, qx, qy, qz]`,
/// body-to-inertial; translational km, km/s; rotational SI units
/// (rad, rad/s, N*m*s); mass kg.
#[pyclass(name = "SimulationObjectStateSample", frozen, skip_from_py_object)]
#[derive(Debug, Clone)]
pub struct SimulationObjectStateSample {
    sample_index: usize,
    time_s: f64,
    state: Arc<CoreSpacecraftState>,
    layout: CoreObjectStateLayoutDescriptor,
}

#[pymethods]
impl SimulationObjectStateSample {
    /// Monotone sample index on the lane control/output grid.
    #[getter]
    fn sample_index(&self) -> usize {
        self.sample_index
    }

    /// Sample time in simulation-relative seconds on the anchored kernel
    /// grid (`t_start + n * dt`, never accumulated) — the same time axis as
    /// `trajectory.times`. The scenario epoch is NOT folded in; convert to
    /// absolute epochs via the trajectory metadata epoch (`epoch_et`).
    #[getter]
    fn time_s(&self) -> f64 {
        self.time_s
    }

    /// Typed spacecraft state at this sample.
    #[getter]
    fn state(&self) -> PySpacecraftState {
        PySpacecraftState::from_core(self.state.as_ref().clone())
    }

    /// Flat canonical state vector as a plain Python list. Units frozen:
    /// km, km/s, kg; scalar-first Hamilton quaternion `[qw, qx, qy, qz]`,
    /// body-to-inertial; rad/s; N*m*s; rad.
    #[getter]
    fn state_vector(&self) -> Vec<f64> {
        self.state.to_state_vector()
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let sample = CoreObjectStateSample {
            sample_index: self.sample_index,
            time_s: self.time_s,
            state: Arc::clone(&self.state),
        };
        let value = leibniz_config::output::object_state_sample_value(&sample, &self.layout)
            .map_err(|error| PyValueError::new_err(error.to_string()))?;
        json_value_to_py_dict(py, &value)
    }

    fn __repr__(&self) -> String {
        format!(
            "SimulationObjectStateSample(sample_index={}, time_s={})",
            self.sample_index, self.time_s
        )
    }
}

impl SimulationObjectStateSample {
    /// Share one core kernel trace sample without copying its state payload.
    fn from_core(sample: &CoreObjectStateSample, layout: CoreObjectStateLayoutDescriptor) -> Self {
        Self {
            sample_index: sample.sample_index,
            time_s: sample.time_s,
            state: Arc::clone(&sample.state),
            layout,
        }
    }
}

/// Layout descriptor for the flat object-state trace (K6): names the frozen
/// block offsets of the canonical flat vector. A lane has a single truth
/// writer, so every sample of one trace shares this layout.
///
/// Layout names mirror the frozen public state-layout name set of the
/// spacecraft-state binding (`types/mission/spacecraft.rs`):
/// `translational6`, `translational_mass7`, `variational42`,
/// `hamiltonian6`, `rigid_body`, `arbitrary`.
#[derive(Debug, Clone)]
struct ObjectStateLayoutDescriptor {
    inner: CoreObjectStateLayoutDescriptor,
}

impl ObjectStateLayoutDescriptor {
    fn from_core(inner: CoreObjectStateLayoutDescriptor) -> Self {
        Self { inner }
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("name", self.inner.name())?;
        d.set_item("dim", self.inner.dim())?;
        d.set_item("position_offset", self.inner.position_offset())?;
        d.set_item("velocity_offset", self.inner.velocity_offset())?;
        d.set_item("mass_index", self.inner.mass_index())?;
        d.set_item("quat_offset", self.inner.quat_offset())?;
        d.set_item("omega_offset", self.inner.omega_offset())?;
        d.set_item("wheel_offset", self.inner.wheel_offset())?;
        d.set_item("gimbal_offset", self.inner.gimbal_offset())?;
        d.set_item("wheel_count", self.inner.wheel_count())?;
        d.set_item("gimbal_count", self.inner.gimbal_count())?;
        Ok(d)
    }
}

#[derive(Debug)]
struct SharedSimulationRun {
    core: CoreSimulationRun,
    trajectory_cache: Mutex<BTreeMap<usize, Py<Trajectory>>>,
    acceleration_diagnostics_cache: Mutex<BTreeMap<usize, Py<AccelerationDiagnostics>>>,
    torque_diagnostics_cache: Mutex<BTreeMap<usize, Py<RigidBodyTorqueDiagnostics>>>,
}

impl SharedSimulationRun {
    fn canonical_value(&self) -> PyResult<serde_json::Value> {
        leibniz_config::output::simulation_response_value(&self.core)
            .map_err(|error| PyValueError::new_err(error.to_string()))
    }

    fn canonical_json(&self) -> PyResult<String> {
        serde_json::to_string(&self.canonical_value()?)
            .map_err(|error| PyValueError::new_err(error.to_string()))
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let value = self.canonical_value()?;
        json_value_to_py_dict(py, &value)
    }
}

/// Python view of one spacecraft record in a shared immutable native run.
#[pyclass(name = "SpacecraftSimulationResult", frozen, skip_from_py_object)]
#[derive(Debug, Clone)]
pub struct SpacecraftSimulationResult {
    shared: Arc<SharedSimulationRun>,
    index: usize,
}

impl SpacecraftSimulationResult {
    fn core(&self) -> &native_core::simulation::SpacecraftRun {
        &self.shared.core.spacecraft()[self.index]
    }

    fn from_shared(shared: Arc<SharedSimulationRun>, index: usize) -> Self {
        Self { shared, index }
    }

    #[cfg(test)]
    pub(crate) fn trajectory_point_count(&self) -> Option<usize> {
        self.core()
            .trajectory()
            .map(|trajectory| trajectory.n_points())
    }

    #[cfg(test)]
    pub(crate) fn shares_run_storage(&self, run: &SimulationRun) -> bool {
        Arc::ptr_eq(&self.shared, &run.shared)
    }
}

#[pymethods]
impl SpacecraftSimulationResult {
    #[getter]
    pub(crate) fn id(&self) -> String {
        self.core().id().as_str().to_string()
    }

    /// Inclusive time through which this lane's physical state is valid.
    #[getter]
    fn valid_until_s(&self) -> Option<f64> {
        self.core().valid_until_s()
    }

    #[getter]
    fn trajectory(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        if self.core().trajectory().is_none() {
            return Ok(py.None());
        }
        if let Some(cached) = self
            .shared
            .trajectory_cache
            .lock()
            .map_err(|_| PyValueError::new_err("simulation trajectory cache lock poisoned"))?
            .get(&self.index)
        {
            return Ok(cached.clone_ref(py).into_any());
        }
        let trajectory = self
            .core()
            .trajectory()
            .cloned()
            .expect("trajectory presence checked above");
        let object = Py::new(py, Trajectory::from_core(trajectory)?)?;
        self.shared
            .trajectory_cache
            .lock()
            .map_err(|_| PyValueError::new_err("simulation trajectory cache lock poisoned"))?
            .insert(self.index, object.clone_ref(py));
        Ok(object.into_any())
    }

    #[getter]
    fn event(&self) -> Option<PyEventOutcome> {
        self.core().event().cloned().map(PyEventOutcome::from_core)
    }

    #[getter]
    fn maneuver_report(&self) -> Option<ManeuverExecutionReport> {
        self.core()
            .maneuver_report()
            .cloned()
            .map(ManeuverExecutionReport::from_core)
    }

    #[getter]
    fn accel_diagnostics(&self, py: Python<'_>) -> PyResult<Option<Py<AccelerationDiagnostics>>> {
        if self.core().accel_diagnostics().is_none() {
            return Ok(None);
        }
        if let Some(cached) = self
            .shared
            .acceleration_diagnostics_cache
            .lock()
            .map_err(|_| {
                PyValueError::new_err("simulation acceleration-diagnostics cache lock poisoned")
            })?
            .get(&self.index)
        {
            return Ok(Some(cached.clone_ref(py)));
        }
        let diagnostics = self
            .core()
            .accel_diagnostics()
            .cloned()
            .map(AccelerationDiagnostics::from_core)
            .expect("diagnostics presence checked above");
        let object = Py::new(py, diagnostics)?;
        self.shared
            .acceleration_diagnostics_cache
            .lock()
            .map_err(|_| {
                PyValueError::new_err("simulation acceleration-diagnostics cache lock poisoned")
            })?
            .insert(self.index, object.clone_ref(py));
        Ok(Some(object))
    }

    #[getter]
    fn torque_diagnostics(
        &self,
        py: Python<'_>,
    ) -> PyResult<Option<Py<RigidBodyTorqueDiagnostics>>> {
        if self.core().torque_diagnostics().is_none() {
            return Ok(None);
        }
        if let Some(cached) = self
            .shared
            .torque_diagnostics_cache
            .lock()
            .map_err(|_| {
                PyValueError::new_err("simulation torque-diagnostics cache lock poisoned")
            })?
            .get(&self.index)
        {
            return Ok(Some(cached.clone_ref(py)));
        }
        let diagnostics = self
            .core()
            .torque_diagnostics()
            .cloned()
            .map(RigidBodyTorqueDiagnostics::from_core)
            .expect("diagnostics presence checked above");
        let object = Py::new(py, diagnostics)?;
        self.shared
            .torque_diagnostics_cache
            .lock()
            .map_err(|_| {
                PyValueError::new_err("simulation torque-diagnostics cache lock poisoned")
            })?
            .insert(self.index, object.clone_ref(py));
        Ok(Some(object))
    }

    #[getter]
    fn components<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let components = PyDict::new(py);
        for (id, output) in self.core().components_shared() {
            components.set_item(id, Py::new(py, convert_component_output(output))?)?;
        }
        Ok(components)
    }

    fn component(&self, id: &str) -> Option<SimulationComponentOutput> {
        self.core()
            .component_shared(id)
            .map(convert_component_output)
    }

    fn components_by_kind(&self, kind: &str) -> Vec<SimulationComponentOutput> {
        self.core()
            .components_shared()
            .into_values()
            .filter(|output| output.kind().as_str() == kind)
            .map(convert_component_output)
            .collect()
    }

    #[getter]
    fn state_records(&self) -> Vec<SimulationStateRecord> {
        self.core()
            .state_record_index()
            .into_iter()
            .map(SimulationStateRecord::from_core)
            .collect()
    }

    /// Kernel-authoritative object-state samples (K6 trace surface): typed
    /// per-sample record access.
    #[getter]
    fn object_state_samples(&self) -> Vec<SimulationObjectStateSample> {
        let layout = self
            .core()
            .object_state_layout()
            .expect("completed lane with object-state samples has a layout");
        self.core()
            .object_state_samples_iter()
            .map(|sample| SimulationObjectStateSample::from_core(sample, layout.clone()))
            .collect()
    }

    /// Sample times for the object-state trace as a NumPy 1-D array, in
    /// simulation-relative seconds. Active samples land on the shared kernel
    /// grid; an early-ended lane's final sample instead lands at the exact
    /// refined terminal-event epoch. This is the same lane-valid time axis as
    /// `trajectory.times`. The scenario epoch is NOT folded in; convert to
    /// absolute epochs via the trajectory metadata epoch (`epoch_et`).
    #[getter]
    fn object_state_times_s<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_vec(
            py,
            self.core()
                .object_state_samples_iter()
                .map(|sample| sample.time_s)
                .collect(),
        )
    }

    /// Object-state trace as an `(N, dim)` NumPy array (translational km,
    /// km/s; scalar-first Hamilton quaternion; rotational SI); `(0, 0)`
    /// when the trace has zero samples. Allocated on access.
    #[getter]
    fn object_state_array<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyArray2<f64>>> {
        let sample_count = self.core().object_state_sample_count();
        let dim = self
            .core()
            .object_state_layout()
            .map_or(0, |layout| layout.dim());
        let scalar_count = sample_count.checked_mul(dim).ok_or_else(|| {
            PyValueError::new_err(format!(
                "object-state trace for spacecraft '{}' overflows its flat copy shape: {} samples by dimension {dim}",
                self.core().id().as_str(),
                sample_count,
            ))
        })?;
        SimulationTransportCopyBudget::new(scalar_count)
            .validate_default()
            .map_err(|error| PyValueError::new_err(error.to_string()))?;
        let mut flat = Vec::with_capacity(scalar_count);
        let (written_samples, written_dim) = self
            .core()
            .append_object_state_vectors(&mut flat)
            .map_err(|error| PyValueError::new_err(error.to_string()))?;
        debug_assert_eq!((written_samples, written_dim), (sample_count, dim));
        flat_to_pyarray2(py, flat, sample_count, dim)
    }

    /// Layout descriptor naming the flat-state block offsets (keys `name`,
    /// `dim`, `position_offset`, `velocity_offset`, `mass_index`,
    /// `quat_offset`, `omega_offset`, `wheel_offset`, `gimbal_offset`,
    /// `wheel_count`, `gimbal_count`); `None` when there are no samples.
    #[getter]
    fn object_state_layout<'py>(&self, py: Python<'py>) -> PyResult<Option<Bound<'py, PyDict>>> {
        self.core()
            .object_state_layout()
            .map(ObjectStateLayoutDescriptor::from_core)
            .as_ref()
            .map(|layout| layout.to_dict(py))
            .transpose()
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let value = leibniz_config::output::spacecraft_run_value(self.core())
            .map_err(|error| PyValueError::new_err(error.to_string()))?;
        json_value_to_py_dict(py, &value)
    }

    fn __repr__(&self) -> String {
        format!(
            "SpacecraftSimulationResult(id={}, points={})",
            self.core().id().as_str(),
            self.core()
                .trajectory()
                .map(|trajectory| trajectory.n_points())
                .unwrap_or(0)
        )
    }
}

#[pyclass(name = "SimulationRun", frozen, skip_from_py_object)]
#[derive(Debug, Clone)]
pub struct SimulationRun {
    shared: Arc<SharedSimulationRun>,
}

#[pymethods]
impl SimulationRun {
    #[getter]
    fn schema_version(&self) -> String {
        SIMULATION_RUN_SCHEMA_VERSION.to_string()
    }

    #[getter]
    pub(crate) fn time_grid_s(&self) -> Vec<f64> {
        self.shared.core.time_grid_s().to_vec()
    }

    #[getter]
    pub(crate) fn spacecraft(&self) -> Vec<SpacecraftSimulationResult> {
        (0..self.shared.core.spacecraft().len())
            .map(|index| SpacecraftSimulationResult::from_shared(Arc::clone(&self.shared), index))
            .collect()
    }

    #[getter]
    fn spacecraft_ids(&self) -> Vec<String> {
        self.shared
            .core
            .spacecraft()
            .iter()
            .map(|result| result.id().as_str().to_string())
            .collect()
    }

    fn spacecraft_by_id(&self, id: &str) -> Option<SpacecraftSimulationResult> {
        self.shared
            .core
            .spacecraft()
            .iter()
            .position(|result| result.id().as_str() == id)
            .map(|index| SpacecraftSimulationResult::from_shared(Arc::clone(&self.shared), index))
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        self.shared.to_dict(py)
    }

    /// Compact canonical JSON bytes (as UTF-8 text), identical to CLI JSON
    /// rendering for the same run.
    fn to_json(&self) -> PyResult<String> {
        self.shared.canonical_json()
    }

    fn __repr__(&self) -> String {
        format!(
            "SimulationRun(time_grid_s={}, spacecraft={})",
            self.shared.core.time_grid_s().len(),
            self.shared.core.spacecraft().len()
        )
    }
}

impl SimulationRun {
    pub(crate) fn from_core(run: CoreSimulationRun) -> PyResult<Self> {
        Ok(Self {
            shared: Arc::new(SharedSimulationRun {
                core: run,
                trajectory_cache: Mutex::new(BTreeMap::new()),
                acceleration_diagnostics_cache: Mutex::new(BTreeMap::new()),
                torque_diagnostics_cache: Mutex::new(BTreeMap::new()),
            }),
        })
    }

    #[cfg(test)]
    pub(crate) fn materialize_canonical_json(&self) -> PyResult<String> {
        self.shared.canonical_json()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn simulation_component_rejects_trajectory_authoring() {
        Python::initialize();
        let component = SimulationComponentSpec {
            component_type: "trajectory".into(),
            id: Some("trajectory".into()),
            spec_json: None,
        };

        let err = component
            .into_core()
            .expect_err("trajectory truth must not be authored as a component");

        assert!(
            err.to_string()
                .contains("trajectory truth belongs in dynamics"),
            "unexpected error: {err}"
        );
    }
}
