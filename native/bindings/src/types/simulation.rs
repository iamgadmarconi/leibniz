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

use std::collections::BTreeMap;

use leibniz_config::dto::{
    adcs::adcs_component_config_from_json, lane_dynamics::lane_dynamics_from_json,
    rpo::rpo_component_config_from_json,
};
use native_core::{
    adcs::AocsComponentRunResponse,
    dynamics::rpo::RpoComponentRunResponse,
    runtime::state_layout::StateLayout,
    simulation::{
        ComponentOutput, ObjectStateSample as CoreObjectStateSample, SimulatedObjectId,
        SimulatedSpacecraft as CoreSimulatedSpacecraft, SimulationRun as CoreSimulationRun,
        SpacecraftComponentSpec, StateRecordMetadata,
    },
};
use numpy::{PyArray1, PyArray2};
use pyo3::{
    exceptions::PyValueError,
    prelude::*,
    types::{PyDict, PyList},
};

use crate::{
    support::{py_arrays::flat_to_pyarray2, py_errors::to_py_err},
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
                    .unwrap_or_default();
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
            None => {
                if self.dynamics_maneuver_plan.is_some() {
                    return Err(PyValueError::new_err(
                        "dynamics_maneuver_plan requires dynamics=...; a lane without a \
                         dynamics block has no truth propagation to execute the plan",
                    ));
                }
                None
            }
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

/// One kernel-authoritative object-state sample from the lane trace
/// (K6: the `SimulationRun` trace is the ONLY consumer surface for
/// authoritative absolute state).
///
/// Carries the typed [`PySpacecraftState`] plus the canonical flat state
/// vector, precomputed once at marshal time.
///
/// FROZEN conventions: scalar-first Hamilton quaternion `[qw, qx, qy, qz]`,
/// body-to-inertial; translational km, km/s; rotational SI units
/// (rad, rad/s, N*m*s); mass kg.
#[pyclass(name = "SimulationObjectStateSample", frozen, skip_from_py_object)]
#[derive(Debug, Clone)]
pub struct SimulationObjectStateSample {
    sample_index: usize,
    time_s: f64,
    state: PySpacecraftState,
    state_vector: Vec<f64>,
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
        self.state.clone()
    }

    /// Flat canonical state vector as a plain Python list. Units frozen:
    /// km, km/s, kg; scalar-first Hamilton quaternion `[qw, qx, qy, qz]`,
    /// body-to-inertial; rad/s; N*m*s; rad.
    #[getter]
    fn state_vector(&self) -> Vec<f64> {
        self.state_vector.clone()
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("sample_index", self.sample_index)?;
        d.set_item("time_s", self.time_s)?;
        d.set_item("state_vector", self.state_vector.clone())?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "SimulationObjectStateSample(sample_index={}, time_s={})",
            self.sample_index, self.time_s
        )
    }
}

impl SimulationObjectStateSample {
    /// Marshal one core kernel trace sample. The core accessor hands out
    /// references, so the typed state is cloned once here and the canonical
    /// flat vector is precomputed from it.
    fn from_core(sample: &CoreObjectStateSample) -> Self {
        let state = sample.state.clone();
        let state_vector = state.to_state_vector();
        Self {
            sample_index: sample.sample_index,
            time_s: sample.time_s,
            state: PySpacecraftState::from_core(state),
            state_vector,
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
    name: &'static str,
    dim: usize,
    position_offset: Option<usize>,
    velocity_offset: Option<usize>,
    mass_index: Option<usize>,
    quat_offset: Option<usize>,
    omega_offset: Option<usize>,
    wheel_offset: Option<usize>,
    gimbal_offset: Option<usize>,
    wheel_count: usize,
    gimbal_count: usize,
}

impl ObjectStateLayoutDescriptor {
    /// Base descriptor: every offset absent, wheel/gimbal counts zero.
    fn offsets_none(name: &'static str, dim: usize) -> Self {
        Self {
            name,
            dim,
            position_offset: None,
            velocity_offset: None,
            mass_index: None,
            quat_offset: None,
            omega_offset: None,
            wheel_offset: None,
            gimbal_offset: None,
            wheel_count: 0,
            gimbal_count: 0,
        }
    }

    /// Frozen offset table for the canonical flat vector emitted by
    /// `SpacecraftState::to_state_vector`. `vector_len` is only consulted
    /// for `Arbitrary` layouts, whose dimension is not layout-implied.
    fn from_layout(layout: StateLayout, vector_len: usize) -> Self {
        match layout {
            StateLayout::Translational6 => Self {
                position_offset: Some(0),
                velocity_offset: Some(3),
                ..Self::offsets_none("translational6", 6)
            },
            StateLayout::TranslationalMass7 => Self {
                position_offset: Some(0),
                velocity_offset: Some(3),
                mass_index: Some(6),
                ..Self::offsets_none("translational_mass7", 7)
            },
            // Canonical momenta live in the velocity block; the layout name
            // disambiguates them from Cartesian velocity.
            StateLayout::Hamiltonian6 => Self {
                position_offset: Some(0),
                velocity_offset: Some(3),
                ..Self::offsets_none("hamiltonian6", 6)
            },
            // `to_state_vector` emits the 36 variational entries first, then
            // the physical position/velocity blocks.
            StateLayout::Variational42 => Self {
                position_offset: Some(36),
                velocity_offset: Some(39),
                ..Self::offsets_none("variational42", 42)
            },
            StateLayout::RigidBody(layout) => {
                let (position_offset, velocity_offset, mass_index) = if layout.coupled() {
                    (Some(0), Some(3), layout.mass_index())
                } else {
                    (None, None, None)
                };
                Self {
                    position_offset,
                    velocity_offset,
                    mass_index,
                    quat_offset: Some(layout.quat_offset()),
                    omega_offset: Some(layout.omega_offset()),
                    wheel_offset: Some(layout.wheel_offset()),
                    gimbal_offset: Some(layout.gimbal_offset()),
                    wheel_count: layout.wheel_count(),
                    gimbal_count: layout.gimbal_count(),
                    ..Self::offsets_none("rigid_body", layout.dim())
                }
            }
            StateLayout::Arbitrary => Self::offsets_none("arbitrary", vector_len),
        }
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("name", self.name)?;
        d.set_item("dim", self.dim)?;
        d.set_item("position_offset", self.position_offset)?;
        d.set_item("velocity_offset", self.velocity_offset)?;
        d.set_item("mass_index", self.mass_index)?;
        d.set_item("quat_offset", self.quat_offset)?;
        d.set_item("omega_offset", self.omega_offset)?;
        d.set_item("wheel_offset", self.wheel_offset)?;
        d.set_item("gimbal_offset", self.gimbal_offset)?;
        d.set_item("wheel_count", self.wheel_count)?;
        d.set_item("gimbal_count", self.gimbal_count)?;
        Ok(d)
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
    // K6 kernel trace surface: the authoritative object-state history of the
    // lane, marshaled once in `from_core` (typed samples, anchored grid
    // times, row-major flat matrix, and the shared layout descriptor).
    object_state_samples: Vec<SimulationObjectStateSample>,
    object_state_times_s: Vec<f64>,
    object_state_flat: Vec<f64>,
    object_state_dim: usize,
    object_state_layout: Option<ObjectStateLayoutDescriptor>,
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

    /// Kernel-authoritative object-state samples (K6 trace surface): typed
    /// per-sample record access.
    #[getter]
    fn object_state_samples(&self) -> Vec<SimulationObjectStateSample> {
        self.object_state_samples.clone()
    }

    /// Sample times for the object-state trace as a NumPy 1-D array, in
    /// simulation-relative seconds on the anchored kernel grid
    /// (`t_start + n * dt`, bit-exact) — the same time axis as
    /// `trajectory.times`. The scenario epoch is NOT folded in; convert to
    /// absolute epochs via the trajectory metadata epoch (`epoch_et`).
    #[getter]
    fn object_state_times_s<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_vec(py, self.object_state_times_s.clone())
    }

    /// Object-state trace as an `(N, dim)` NumPy array (translational km,
    /// km/s; scalar-first Hamilton quaternion; rotational SI); `(0, 0)`
    /// when the trace has zero samples. Allocated on access.
    #[getter]
    fn object_state_array<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyArray2<f64>>> {
        // Zero samples yield dim 0 and an empty flat vector: a (0, 0) array.
        let rows = self
            .object_state_flat
            .len()
            .checked_div(self.object_state_dim)
            .unwrap_or(0);
        flat_to_pyarray2(
            py,
            self.object_state_flat.clone(),
            rows,
            self.object_state_dim,
        )
    }

    /// Layout descriptor naming the flat-state block offsets (keys `name`,
    /// `dim`, `position_offset`, `velocity_offset`, `mass_index`,
    /// `quat_offset`, `omega_offset`, `wheel_offset`, `gimbal_offset`,
    /// `wheel_count`, `gimbal_count`); `None` when there are no samples.
    #[getter]
    fn object_state_layout<'py>(&self, py: Python<'py>) -> PyResult<Option<Bound<'py, PyDict>>> {
        self.object_state_layout
            .as_ref()
            .map(|layout| layout.to_dict(py))
            .transpose()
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
        let object_state_samples = PyList::empty(py);
        for sample in &self.object_state_samples {
            object_state_samples.append(sample.to_dict(py)?)?;
        }
        d.set_item("object_state_samples", object_state_samples)?;
        if let Some(layout) = &self.object_state_layout {
            d.set_item("object_state_layout", layout.to_dict(py)?)?;
        } else {
            d.set_item("object_state_layout", py.None())?;
        }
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
        let core_samples = run.object_state_samples();
        let mut object_state_samples = Vec::with_capacity(core_samples.len());
        let mut object_state_times_s = Vec::with_capacity(core_samples.len());
        let mut object_state_flat = Vec::new();
        let mut object_state_dim = 0usize;
        let mut object_state_layout = None;
        for sample in core_samples {
            let py_sample = SimulationObjectStateSample::from_core(sample);
            if object_state_layout.is_none() {
                // A lane has a single truth writer, so every sample shares
                // the layout (and flat length) of the first one.
                object_state_dim = py_sample.state_vector.len();
                object_state_layout = Some(ObjectStateLayoutDescriptor::from_layout(
                    sample.state.state_layout(),
                    object_state_dim,
                ));
            } else if py_sample.state_vector.len() != object_state_dim {
                return Err(PyValueError::new_err(format!(
                    "object-state trace for spacecraft '{}' is not rectangular: \
                     sample_index {} has flat-state length {}, expected {}",
                    run.id().as_str(),
                    sample.sample_index,
                    py_sample.state_vector.len(),
                    object_state_dim,
                )));
            }
            object_state_times_s.push(sample.time_s);
            object_state_flat.extend_from_slice(&py_sample.state_vector);
            object_state_samples.push(py_sample);
        }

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
            object_state_samples,
            object_state_times_s,
            object_state_flat,
            object_state_dim,
            object_state_layout,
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

#[cfg(test)]
mod tests {
    use native_core::dynamics::maneuvers::types::ManeuverPlan as CoreManeuverPlan;

    use super::*;

    #[test]
    fn simulation_spacecraft_into_core_rejects_maneuver_plan_without_dynamics() {
        Python::initialize();
        let spacecraft =
            PySpacecraftSpec::from_parts("sat".into(), 500.0, 10.0, 2.2, 1.2, None, None, None)
                .expect("spacecraft spec should build");
        let state = PySpacecraftState::from_parts(
            vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
            "J2000".into(),
            Some(0.0),
            "translational6",
            "physical_cartesian",
            "ephemeris_time",
        )
        .expect("state should build");
        let plan = CoreManeuverPlan::new(Vec::new())
            .map(|validated| validated.into_inner())
            .expect("empty plan should build");
        let lane = SimulationSpacecraft {
            id: "sat".into(),
            spacecraft,
            state,
            components: Vec::new(),
            dynamics: None,
            dynamics_maneuver_plan: Some(PyManeuverPlan::from_core(&plan)),
        };

        let err = lane
            .into_core()
            .expect_err("dynamics_maneuver_plan without dynamics must be rejected, not dropped");

        assert!(
            err.to_string()
                .contains("dynamics_maneuver_plan requires dynamics"),
            "unexpected error: {err}"
        );
    }
}
