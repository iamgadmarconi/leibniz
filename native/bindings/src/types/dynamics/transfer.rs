use std::collections::BTreeMap;

use numpy::PyArray2;
use pyo3::{
    prelude::*,
    types::{PyDict, PyList},
};

use super::trajectory::Trajectory as PyTrajectory;
use crate::types::mission::spacecraft::PySpacecraftState;

#[pyclass(eq, eq_int, from_py_object)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LambertPath {
    Short = 0,
    Long = 1,
}

#[pyclass(eq, eq_int, from_py_object)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LambertBranch {
    Right = 0,
    Left = 1,
}

// ---------------------------------------------------------------------------
// Result types returned from transfer bindings
// ---------------------------------------------------------------------------

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct LambertSolution {
    pub(crate) v1: [f64; 3],
    pub(crate) v2: [f64; 3],
    pub(crate) extremal_distances: [f64; 2],
    pub(crate) solver: String,
    pub(crate) prograde: bool,
    pub(crate) path: String,
    pub(crate) branch: String,
    pub(crate) revolutions: usize,
}

#[pymethods]
impl LambertSolution {
    #[getter]
    fn v1(&self) -> Vec<f64> {
        self.v1.to_vec()
    }
    #[getter]
    fn v2(&self) -> Vec<f64> {
        self.v2.to_vec()
    }
    #[getter]
    fn extremal_distances(&self) -> Vec<f64> {
        self.extremal_distances.to_vec()
    }
    #[getter]
    fn solver(&self) -> &str {
        &self.solver
    }
    #[getter]
    fn prograde(&self) -> bool {
        self.prograde
    }
    #[getter]
    fn path(&self) -> &str {
        &self.path
    }
    #[getter]
    fn branch(&self) -> &str {
        &self.branch
    }
    #[getter]
    fn revolutions(&self) -> usize {
        self.revolutions
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("v1", self.v1.to_vec())?;
        d.set_item("v2", self.v2.to_vec())?;
        d.set_item("extremal_distances", self.extremal_distances.to_vec())?;
        d.set_item("solver", &self.solver)?;
        d.set_item("prograde", self.prograde)?;
        d.set_item("path", &self.path)?;
        d.set_item("branch", &self.branch)?;
        d.set_item("revolutions", self.revolutions)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "LambertSolution(solver={}, path={}, branch={}, revs={})",
            self.solver, self.path, self.branch, self.revolutions,
        )
    }
}

// ---------------------------------------------------------------------------
// LambertTransferSolution — registry-resolved Lambert with body context
// ---------------------------------------------------------------------------

/// Lambert transfer solution with body context.
#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct LambertTransferSolution {
    #[pyo3(get)]
    pub(crate) v1: [f64; 3],
    #[pyo3(get)]
    pub(crate) v2: [f64; 3],
    #[pyo3(get)]
    pub(crate) extremal_distances: [f64; 2],
    #[pyo3(get)]
    pub(crate) solver: String,
    #[pyo3(get)]
    pub(crate) prograde: bool,
    #[pyo3(get)]
    pub(crate) path: String,
    #[pyo3(get)]
    pub(crate) branch: String,
    #[pyo3(get)]
    pub(crate) revolutions: usize,
    #[pyo3(get)]
    pub(crate) departure_body: String,
    #[pyo3(get)]
    pub(crate) arrival_body: String,
    #[pyo3(get)]
    pub(crate) departure_epoch: f64,
    #[pyo3(get)]
    pub(crate) arrival_epoch: f64,
    #[pyo3(get)]
    pub(crate) departure_state: PySpacecraftState,
    #[pyo3(get)]
    pub(crate) arrival_state: PySpacecraftState,
    #[pyo3(get)]
    pub(crate) mu: f64,
    #[pyo3(get)]
    pub(crate) central_body: String,
}

#[pymethods]
impl LambertTransferSolution {
    #[getter]
    fn v_inf_departure(&self) -> Vec<f64> {
        let departure_velocity = self
            .departure_state
            .translational_velocity()
            .expect("Lambert departure states should remain translational");
        [
            self.v1[0] - departure_velocity[0],
            self.v1[1] - departure_velocity[1],
            self.v1[2] - departure_velocity[2],
        ]
        .to_vec()
    }

    #[getter]
    fn v_inf_arrival(&self) -> Vec<f64> {
        let arrival_velocity = self
            .arrival_state
            .translational_velocity()
            .expect("Lambert arrival states should remain translational");
        [
            self.v2[0] - arrival_velocity[0],
            self.v2[1] - arrival_velocity[1],
            self.v2[2] - arrival_velocity[2],
        ]
        .to_vec()
    }

    #[getter]
    fn v_inf_departure_mag(&self) -> f64 {
        let v_inf = self.v_inf_departure();
        (v_inf.iter().map(|value| value * value).sum::<f64>()).sqrt()
    }

    #[getter]
    fn v_inf_arrival_mag(&self) -> f64 {
        let v_inf = self.v_inf_arrival();
        (v_inf.iter().map(|value| value * value).sum::<f64>()).sqrt()
    }

    #[getter]
    fn c3_departure(&self) -> f64 {
        let v_inf = self.v_inf_departure();
        v_inf.iter().map(|value| value * value).sum()
    }

    #[getter]
    fn tof_seconds(&self) -> f64 {
        self.arrival_epoch - self.departure_epoch
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("v1", self.v1.to_vec())?;
        d.set_item("v2", self.v2.to_vec())?;
        d.set_item("extremal_distances", self.extremal_distances.to_vec())?;
        d.set_item("solver", &self.solver)?;
        d.set_item("prograde", self.prograde)?;
        d.set_item("path", &self.path)?;
        d.set_item("branch", &self.branch)?;
        d.set_item("revolutions", self.revolutions)?;
        d.set_item("departure_body", &self.departure_body)?;
        d.set_item("arrival_body", &self.arrival_body)?;
        d.set_item("departure_epoch", self.departure_epoch)?;
        d.set_item("arrival_epoch", self.arrival_epoch)?;
        let departure_state = Py::new(py, self.departure_state.clone())?;
        d.set_item(
            "departure_state",
            departure_state.bind(py).call_method0("to_dict")?,
        )?;
        let arrival_state = Py::new(py, self.arrival_state.clone())?;
        d.set_item(
            "arrival_state",
            arrival_state.bind(py).call_method0("to_dict")?,
        )?;
        d.set_item("mu", self.mu)?;
        d.set_item("central_body", &self.central_body)?;
        d.set_item("v_inf_departure", self.v_inf_departure())?;
        d.set_item("v_inf_arrival", self.v_inf_arrival())?;
        d.set_item("v_inf_departure_mag", self.v_inf_departure_mag())?;
        d.set_item("v_inf_arrival_mag", self.v_inf_arrival_mag())?;
        d.set_item("c3_departure", self.c3_departure())?;
        d.set_item("tof_seconds", self.tof_seconds())?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "LambertTransferSolution(solver={}, path={}, branch={}, revs={}, central_body={})",
            self.solver, self.path, self.branch, self.revolutions, self.central_body,
        )
    }
}

/// Lambert transfer solution with trajectory-backed endpoint context.
#[pyclass(frozen, from_py_object)]
#[derive(Debug, Clone)]
pub struct LambertTrajectoryTransferSolution {
    #[pyo3(get)]
    pub(crate) v1: [f64; 3],
    #[pyo3(get)]
    pub(crate) v2: [f64; 3],
    #[pyo3(get)]
    pub(crate) extremal_distances: [f64; 2],
    #[pyo3(get)]
    pub(crate) solver: String,
    #[pyo3(get)]
    pub(crate) prograde: bool,
    #[pyo3(get)]
    pub(crate) path: String,
    #[pyo3(get)]
    pub(crate) branch: String,
    #[pyo3(get)]
    pub(crate) revolutions: usize,
    #[pyo3(get)]
    pub(crate) departure_epoch: f64,
    #[pyo3(get)]
    pub(crate) arrival_epoch: f64,
    #[pyo3(get)]
    pub(crate) departure_state: PySpacecraftState,
    #[pyo3(get)]
    pub(crate) arrival_state: PySpacecraftState,
    #[pyo3(get)]
    pub(crate) mu: f64,
}

#[pymethods]
impl LambertTrajectoryTransferSolution {
    #[getter]
    fn v_inf_departure(&self) -> Vec<f64> {
        let departure_velocity = self
            .departure_state
            .translational_velocity()
            .expect("Lambert departure states should remain translational");
        [
            self.v1[0] - departure_velocity[0],
            self.v1[1] - departure_velocity[1],
            self.v1[2] - departure_velocity[2],
        ]
        .to_vec()
    }

    #[getter]
    fn v_inf_arrival(&self) -> Vec<f64> {
        let arrival_velocity = self
            .arrival_state
            .translational_velocity()
            .expect("Lambert arrival states should remain translational");
        [
            self.v2[0] - arrival_velocity[0],
            self.v2[1] - arrival_velocity[1],
            self.v2[2] - arrival_velocity[2],
        ]
        .to_vec()
    }

    #[getter]
    fn v_inf_departure_mag(&self) -> f64 {
        let v_inf = self.v_inf_departure();
        (v_inf.iter().map(|value| value * value).sum::<f64>()).sqrt()
    }

    #[getter]
    fn v_inf_arrival_mag(&self) -> f64 {
        let v_inf = self.v_inf_arrival();
        (v_inf.iter().map(|value| value * value).sum::<f64>()).sqrt()
    }

    #[getter]
    fn c3_departure(&self) -> f64 {
        let v_inf = self.v_inf_departure();
        v_inf.iter().map(|value| value * value).sum()
    }

    #[getter]
    fn tof_seconds(&self) -> f64 {
        self.arrival_epoch - self.departure_epoch
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("v1", self.v1.to_vec())?;
        d.set_item("v2", self.v2.to_vec())?;
        d.set_item("extremal_distances", self.extremal_distances.to_vec())?;
        d.set_item("solver", &self.solver)?;
        d.set_item("prograde", self.prograde)?;
        d.set_item("path", &self.path)?;
        d.set_item("branch", &self.branch)?;
        d.set_item("revolutions", self.revolutions)?;
        d.set_item("departure_epoch", self.departure_epoch)?;
        d.set_item("arrival_epoch", self.arrival_epoch)?;
        let departure_state = Py::new(py, self.departure_state.clone())?;
        d.set_item(
            "departure_state",
            departure_state.bind(py).call_method0("to_dict")?,
        )?;
        let arrival_state = Py::new(py, self.arrival_state.clone())?;
        d.set_item(
            "arrival_state",
            arrival_state.bind(py).call_method0("to_dict")?,
        )?;
        d.set_item("mu", self.mu)?;
        d.set_item("v_inf_departure", self.v_inf_departure())?;
        d.set_item("v_inf_arrival", self.v_inf_arrival())?;
        d.set_item("v_inf_departure_mag", self.v_inf_departure_mag())?;
        d.set_item("v_inf_arrival_mag", self.v_inf_arrival_mag())?;
        d.set_item("c3_departure", self.c3_departure())?;
        d.set_item("tof_seconds", self.tof_seconds())?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "LambertTrajectoryTransferSolution(solver={}, path={}, branch={}, revs={})",
            self.solver, self.path, self.branch, self.revolutions,
        )
    }
}

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct FlybyResult {
    pub(crate) body: String,
    pub(crate) v_inf_in: [f64; 3],
    pub(crate) v_inf_mag: f64,
    pub(crate) v_inf_out: [f64; 3],
    pub(crate) turning_angle_rad: f64,
    pub(crate) turning_angle_deg: f64,
    pub(crate) eccentricity: f64,
    pub(crate) semi_major_axis_km: f64,
    pub(crate) periapsis_radius_km: f64,
    pub(crate) periapsis_altitude_km: f64,
    pub(crate) impact_parameter_km: f64,
    pub(crate) beta_rad: f64,
}

#[pymethods]
impl FlybyResult {
    #[getter]
    fn body(&self) -> &str {
        &self.body
    }
    #[getter]
    fn v_inf_in(&self) -> Vec<f64> {
        self.v_inf_in.to_vec()
    }
    #[getter]
    fn v_inf_mag(&self) -> f64 {
        self.v_inf_mag
    }
    #[getter]
    fn v_inf_out(&self) -> Vec<f64> {
        self.v_inf_out.to_vec()
    }
    #[getter]
    fn turning_angle_rad(&self) -> f64 {
        self.turning_angle_rad
    }
    #[getter]
    fn turning_angle_deg(&self) -> f64 {
        self.turning_angle_deg
    }
    #[getter]
    fn eccentricity(&self) -> f64 {
        self.eccentricity
    }
    #[getter]
    fn semi_major_axis_km(&self) -> f64 {
        self.semi_major_axis_km
    }
    #[getter]
    fn periapsis_radius_km(&self) -> f64 {
        self.periapsis_radius_km
    }
    #[getter]
    fn periapsis_altitude_km(&self) -> f64 {
        self.periapsis_altitude_km
    }
    #[getter]
    fn impact_parameter_km(&self) -> f64 {
        self.impact_parameter_km
    }
    #[getter]
    fn beta_rad(&self) -> f64 {
        self.beta_rad
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("body", &self.body)?;
        d.set_item("v_inf_in", self.v_inf_in.to_vec())?;
        d.set_item("v_inf_mag", self.v_inf_mag)?;
        d.set_item("v_inf_out", self.v_inf_out.to_vec())?;
        d.set_item("turning_angle_rad", self.turning_angle_rad)?;
        d.set_item("turning_angle_deg", self.turning_angle_deg)?;
        d.set_item("eccentricity", self.eccentricity)?;
        d.set_item("semi_major_axis_km", self.semi_major_axis_km)?;
        d.set_item("periapsis_radius_km", self.periapsis_radius_km)?;
        d.set_item("periapsis_altitude_km", self.periapsis_altitude_km)?;
        d.set_item("impact_parameter_km", self.impact_parameter_km)?;
        d.set_item("beta_rad", self.beta_rad)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "FlybyResult(v_inf={:.3} km/s, turn={:.2} deg)",
            self.v_inf_mag, self.turning_angle_deg,
        )
    }
}

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct TransferArcSummary {
    pub(crate) state: PySpacecraftState,
    pub(crate) trajectory_index: usize,
    pub(crate) sample_index: Option<usize>,
}

#[pymethods]
impl TransferArcSummary {
    #[getter]
    fn state(&self) -> PySpacecraftState {
        self.state.clone()
    }

    #[getter]
    fn trajectory_index(&self) -> usize {
        self.trajectory_index
    }

    #[getter]
    fn sample_index(&self) -> Option<usize> {
        self.sample_index
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        let state = Py::new(py, self.state.clone())?;
        d.set_item("state", state.bind(py).call_method0("to_dict")?)?;
        d.set_item("trajectory_index", self.trajectory_index)?;
        d.set_item("sample_index", self.sample_index)?;
        Ok(d)
    }
}

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct TransferCandidate {
    pub(crate) kind: String,
    pub(crate) delta_v: f64,
    pub(crate) point2d: Option<[f64; 2]>,
    pub(crate) source: TransferArcSummary,
    pub(crate) target: TransferArcSummary,
}

#[pymethods]
impl TransferCandidate {
    #[getter]
    fn kind(&self) -> &str {
        &self.kind
    }

    #[getter]
    fn delta_v(&self) -> f64 {
        self.delta_v
    }

    #[getter]
    fn point2d(&self) -> Option<Vec<f64>> {
        self.point2d.map(|point| point.to_vec())
    }

    #[getter]
    fn source(&self) -> TransferArcSummary {
        self.source.clone()
    }

    #[getter]
    fn target(&self) -> TransferArcSummary {
        self.target.clone()
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("kind", &self.kind)?;
        d.set_item("delta_v", self.delta_v)?;
        d.set_item("point2d", self.point2d())?;
        d.set_item("source", self.source.to_dict(py)?)?;
        d.set_item("target", self.target.to_dict(py)?)?;
        Ok(d)
    }
}

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct TransferDiagnostics {
    pub(crate) metadata: BTreeMap<String, usize>,
}

#[pymethods]
impl TransferDiagnostics {
    #[getter]
    fn metadata(&self) -> BTreeMap<String, usize> {
        self.metadata.clone()
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("metadata", self.metadata.clone())?;
        Ok(d)
    }
}

#[pyclass(name = "TransferResult", from_py_object)]
#[derive(Debug, Clone)]
pub struct PyTransferResult {
    pub(crate) strategy: String,
    pub(crate) candidates: Vec<TransferCandidate>,
    pub(crate) source_points2d: Vec<[f64; 2]>,
    pub(crate) target_points2d: Vec<[f64; 2]>,
    pub(crate) projection_labels: Option<(String, String)>,
    pub(crate) diagnostics: TransferDiagnostics,
}

#[pymethods]
impl PyTransferResult {
    #[getter]
    fn strategy(&self) -> &str {
        &self.strategy
    }

    #[getter]
    fn candidates(&self) -> Vec<TransferCandidate> {
        self.candidates.clone()
    }

    #[getter]
    fn source_points2d(&self) -> Vec<Vec<f64>> {
        self.source_points2d
            .iter()
            .map(|point| point.to_vec())
            .collect()
    }

    #[getter]
    fn target_points2d(&self) -> Vec<Vec<f64>> {
        self.target_points2d
            .iter()
            .map(|point| point.to_vec())
            .collect()
    }

    #[getter]
    fn projection_labels(&self) -> Option<(String, String)> {
        self.projection_labels.clone()
    }

    #[getter]
    fn diagnostics(&self) -> TransferDiagnostics {
        self.diagnostics.clone()
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        let candidates = PyList::empty(py);
        for candidate in &self.candidates {
            candidates.append(candidate.to_dict(py)?)?;
        }
        d.set_item("strategy", &self.strategy)?;
        d.set_item("candidates", candidates)?;
        d.set_item("source_points2d", self.source_points2d())?;
        d.set_item("target_points2d", self.target_points2d())?;
        d.set_item("projection_labels", self.projection_labels.clone())?;
        d.set_item("diagnostics", self.diagnostics.to_dict(py)?)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "TransferResult(strategy={}, candidates={})",
            self.strategy,
            self.candidates.len()
        )
    }
}

impl TransferArcSummary {
    pub(crate) fn from_core(summary: native_core::dynamics::transfers::TransferArcSummary) -> Self {
        Self {
            state: PySpacecraftState::from_core(summary.state),
            trajectory_index: summary.trajectory_index,
            sample_index: summary.sample_index,
        }
    }
}

impl TransferCandidate {
    pub(crate) fn from_core(
        candidate: native_core::dynamics::transfers::TransferCandidate,
    ) -> Self {
        Self {
            kind: match candidate.kind {
                native_core::dynamics::transfers::TransferKind::Ballistic => {
                    "ballistic".to_string()
                }
                native_core::dynamics::transfers::TransferKind::Impulsive => {
                    "impulsive".to_string()
                }
            },
            delta_v: candidate.delta_v,
            point2d: candidate.point2d,
            source: TransferArcSummary::from_core(candidate.source),
            target: TransferArcSummary::from_core(candidate.target),
        }
    }
}

impl TransferDiagnostics {
    pub(crate) fn from_core(
        diagnostics: native_core::dynamics::transfers::TransferDiagnostics,
    ) -> Self {
        Self {
            metadata: diagnostics.metadata,
        }
    }
}

impl PyTransferResult {
    pub(crate) fn from_core(result: native_core::dynamics::transfers::TransferResult) -> Self {
        Self {
            strategy: result.strategy.as_str().to_string(),
            candidates: result
                .candidates
                .into_iter()
                .map(TransferCandidate::from_core)
                .collect(),
            source_points2d: result.source_points2d,
            target_points2d: result.target_points2d,
            projection_labels: result.projection_labels,
            diagnostics: TransferDiagnostics::from_core(result.diagnostics),
        }
    }
}

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct DeltaVResult {
    pub(crate) delta_v: f64,
    pub(crate) v_inf: f64,
    pub(crate) c3: Option<f64>,
    pub(crate) v_circular: f64,
    pub(crate) v_escape: Option<f64>,
    pub(crate) v_approach: Option<f64>,
    pub(crate) orbit_radius_km: f64,
}

#[pymethods]
impl DeltaVResult {
    #[getter]
    fn delta_v(&self) -> f64 {
        self.delta_v
    }
    #[getter]
    fn v_inf(&self) -> f64 {
        self.v_inf
    }
    #[getter]
    fn c3(&self) -> Option<f64> {
        self.c3
    }
    #[getter]
    fn v_circular(&self) -> f64 {
        self.v_circular
    }
    #[getter]
    fn v_escape(&self) -> Option<f64> {
        self.v_escape
    }
    #[getter]
    fn v_approach(&self) -> Option<f64> {
        self.v_approach
    }
    #[getter]
    fn orbit_radius_km(&self) -> f64 {
        self.orbit_radius_km
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("delta_v", self.delta_v)?;
        d.set_item("v_inf", self.v_inf)?;
        d.set_item("c3", self.c3)?;
        d.set_item("v_circular", self.v_circular)?;
        d.set_item("v_escape", self.v_escape)?;
        d.set_item("v_approach", self.v_approach)?;
        d.set_item("orbit_radius_km", self.orbit_radius_km)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "DeltaVResult(dv={:.4} km/s, v_inf={:.4} km/s)",
            self.delta_v, self.v_inf,
        )
    }
}

// ---------------------------------------------------------------------------
// 1. PorkchopResult
// ---------------------------------------------------------------------------

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct PorkchopResult {
    pub(crate) central_body: Option<String>,
    pub(crate) c3_departure_flat: Vec<f64>,
    pub(crate) v_inf_arrival_flat: Vec<f64>,
    pub(crate) tof_days_flat: Vec<f64>,
    pub(crate) n_departures: usize,
    pub(crate) n_arrivals: usize,
    pub(crate) feasible_count: usize,
    pub(crate) best_departure_index: Option<usize>,
    pub(crate) best_arrival_index: Option<usize>,
    pub(crate) best_c3_departure: Option<f64>,
    pub(crate) best_v_inf_arrival: Option<f64>,
    pub(crate) best_tof_days: Option<f64>,
    pub(crate) departures: Vec<f64>,
    pub(crate) arrivals: Vec<f64>,
    pub(crate) best_departure_epoch: Option<f64>,
    pub(crate) best_arrival_epoch: Option<f64>,
}

#[pymethods]
impl PorkchopResult {
    #[getter]
    fn central_body(&self) -> Option<&str> {
        self.central_body.as_deref()
    }
    #[getter]
    fn c3_departure_grid<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyArray2<f64>>> {
        crate::support::py_arrays::flat_to_pyarray2(
            py,
            self.c3_departure_flat.clone(),
            self.n_arrivals,
            self.n_departures,
        )
    }
    #[getter]
    fn v_inf_arrival_grid<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyArray2<f64>>> {
        crate::support::py_arrays::flat_to_pyarray2(
            py,
            self.v_inf_arrival_flat.clone(),
            self.n_arrivals,
            self.n_departures,
        )
    }
    #[getter]
    fn tof_days_grid<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyArray2<f64>>> {
        crate::support::py_arrays::flat_to_pyarray2(
            py,
            self.tof_days_flat.clone(),
            self.n_arrivals,
            self.n_departures,
        )
    }
    #[getter]
    fn n_departures(&self) -> usize {
        self.n_departures
    }
    #[getter]
    fn n_arrivals(&self) -> usize {
        self.n_arrivals
    }
    #[getter]
    fn feasible_count(&self) -> usize {
        self.feasible_count
    }
    #[getter]
    fn best_departure_index(&self) -> Option<usize> {
        self.best_departure_index
    }
    #[getter]
    fn best_arrival_index(&self) -> Option<usize> {
        self.best_arrival_index
    }
    #[getter]
    fn best_c3_departure(&self) -> Option<f64> {
        self.best_c3_departure
    }
    #[getter]
    fn best_v_inf_arrival(&self) -> Option<f64> {
        self.best_v_inf_arrival
    }
    #[getter]
    fn best_tof_days(&self) -> Option<f64> {
        self.best_tof_days
    }
    #[getter]
    fn departure_epochs(&self) -> Vec<f64> {
        self.departures.clone()
    }
    #[getter]
    fn arrival_epochs(&self) -> Vec<f64> {
        self.arrivals.clone()
    }
    #[getter]
    fn best_departure_epoch(&self) -> Option<f64> {
        self.best_departure_epoch
    }
    #[getter]
    fn best_arrival_epoch(&self) -> Option<f64> {
        self.best_arrival_epoch
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("central_body", self.central_body())?;
        d.set_item("c3_departure_grid", self.c3_departure_grid(py)?)?;
        d.set_item("v_inf_arrival_grid", self.v_inf_arrival_grid(py)?)?;
        d.set_item("tof_days_grid", self.tof_days_grid(py)?)?;
        d.set_item("n_departures", self.n_departures)?;
        d.set_item("n_arrivals", self.n_arrivals)?;
        d.set_item("feasible_count", self.feasible_count)?;
        d.set_item("best_departure_index", self.best_departure_index)?;
        d.set_item("best_arrival_index", self.best_arrival_index)?;
        d.set_item("best_c3_departure", self.best_c3_departure)?;
        d.set_item("best_v_inf_arrival", self.best_v_inf_arrival)?;
        d.set_item("best_tof_days", self.best_tof_days)?;
        d.set_item("departure_epochs", self.departures.clone())?;
        d.set_item("arrival_epochs", self.arrivals.clone())?;
        d.set_item("best_departure_epoch", self.best_departure_epoch)?;
        d.set_item("best_arrival_epoch", self.best_arrival_epoch)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "PorkchopResult(central_body={:?}, departures={}, arrivals={}, feasible={})",
            self.central_body, self.n_departures, self.n_arrivals, self.feasible_count,
        )
    }
}

// ---------------------------------------------------------------------------
// 2. MgaSequenceEnumResult
// ---------------------------------------------------------------------------

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct MgaSequenceEnumResult {
    pub(crate) departure_body: String,
    pub(crate) arrival_body: String,
    pub(crate) flyby_candidates: Vec<String>,
    pub(crate) max_flybys: usize,
    pub(crate) allow_resonant: bool,
    pub(crate) sequences: Vec<Vec<String>>,
    pub(crate) count: usize,
}

#[pymethods]
impl MgaSequenceEnumResult {
    #[getter]
    fn departure_body(&self) -> &str {
        &self.departure_body
    }
    #[getter]
    fn arrival_body(&self) -> &str {
        &self.arrival_body
    }
    #[getter]
    fn flyby_candidates(&self) -> Vec<String> {
        self.flyby_candidates.clone()
    }
    #[getter]
    fn max_flybys(&self) -> usize {
        self.max_flybys
    }
    #[getter]
    fn allow_resonant(&self) -> bool {
        self.allow_resonant
    }
    #[getter]
    fn sequences(&self) -> Vec<Vec<String>> {
        self.sequences.clone()
    }
    #[getter]
    fn count(&self) -> usize {
        self.count
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("departure_body", &self.departure_body)?;
        d.set_item("arrival_body", &self.arrival_body)?;
        d.set_item("flyby_candidates", self.flyby_candidates.clone())?;
        d.set_item("max_flybys", self.max_flybys)?;
        d.set_item("allow_resonant", self.allow_resonant)?;
        d.set_item("sequences", self.sequences.clone())?;
        d.set_item("count", self.count)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!("MgaSequenceEnumResult(count={})", self.count)
    }
}

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct MgaTransferPropagationResult {
    pub(crate) trajectory: PyTrajectory,
    pub(crate) body_ephemeris: Vec<(String, PyTrajectory)>,
    pub(crate) sequence: Vec<String>,
    pub(crate) launch_epoch: f64,
    pub(crate) total_tof_days: f64,
}

#[pymethods]
impl MgaTransferPropagationResult {
    fn serialized_body_ephemeris<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        for (name, trajectory) in &self.body_ephemeris {
            d.set_item(name, trajectory.to_dict(py)?)?;
        }
        Ok(d)
    }

    #[getter]
    fn trajectory(&self) -> PyTrajectory {
        self.trajectory.clone()
    }

    #[getter]
    fn body_ephemeris<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        for (name, trajectory) in &self.body_ephemeris {
            d.set_item(name, Py::new(py, trajectory.clone())?)?;
        }
        Ok(d)
    }

    #[getter]
    fn sequence(&self) -> Vec<String> {
        self.sequence.clone()
    }

    #[getter]
    fn launch_epoch(&self) -> f64 {
        self.launch_epoch
    }

    #[getter]
    fn total_tof_days(&self) -> f64 {
        self.total_tof_days
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        let trajectory = Py::new(py, self.trajectory.clone())?;
        d.set_item("trajectory", trajectory.bind(py).call_method0("to_dict")?)?;
        d.set_item("body_ephemeris", self.serialized_body_ephemeris(py)?)?;
        d.set_item("sequence", self.sequence.clone())?;
        d.set_item("launch_epoch", self.launch_epoch)?;
        d.set_item("total_tof_days", self.total_tof_days)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "MgaTransferPropagationResult(sequence={:?}, tof={:.1}d)",
            self.sequence, self.total_tof_days,
        )
    }
}

/// Lambert transfer with the rendered two-body arc and body ephemeris over
/// the transfer window. Mirrors `MgaTransferPropagationResult` for the
/// single-leg Lambert case.
#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct LambertTransferPropagationResult {
    pub(crate) v1: [f64; 3],
    pub(crate) v2: [f64; 3],
    pub(crate) extremal_distances: [f64; 2],
    pub(crate) solver: String,
    pub(crate) prograde: bool,
    pub(crate) path: String,
    pub(crate) branch: String,
    pub(crate) revolutions: usize,
    pub(crate) departure_body: String,
    pub(crate) arrival_body: String,
    pub(crate) central_body: String,
    pub(crate) mu: f64,
    pub(crate) departure_epoch: f64,
    pub(crate) arrival_epoch: f64,
    pub(crate) departure_state: PySpacecraftState,
    pub(crate) arrival_state: PySpacecraftState,
    pub(crate) trajectory: PyTrajectory,
    pub(crate) body_ephemeris: Vec<(String, PyTrajectory)>,
}

#[pymethods]
impl LambertTransferPropagationResult {
    #[getter]
    fn v1(&self) -> Vec<f64> {
        self.v1.to_vec()
    }
    #[getter]
    fn v2(&self) -> Vec<f64> {
        self.v2.to_vec()
    }
    #[getter]
    fn extremal_distances(&self) -> Vec<f64> {
        self.extremal_distances.to_vec()
    }
    #[getter]
    fn solver(&self) -> &str {
        &self.solver
    }
    #[getter]
    fn prograde(&self) -> bool {
        self.prograde
    }
    #[getter]
    fn path(&self) -> &str {
        &self.path
    }
    #[getter]
    fn branch(&self) -> &str {
        &self.branch
    }
    #[getter]
    fn revolutions(&self) -> usize {
        self.revolutions
    }
    #[getter]
    fn departure_body(&self) -> &str {
        &self.departure_body
    }
    #[getter]
    fn arrival_body(&self) -> &str {
        &self.arrival_body
    }
    #[getter]
    fn central_body(&self) -> &str {
        &self.central_body
    }
    #[getter]
    fn mu(&self) -> f64 {
        self.mu
    }
    #[getter]
    fn departure_epoch(&self) -> f64 {
        self.departure_epoch
    }
    #[getter]
    fn arrival_epoch(&self) -> f64 {
        self.arrival_epoch
    }
    #[getter]
    fn departure_state(&self) -> PySpacecraftState {
        self.departure_state.clone()
    }
    #[getter]
    fn arrival_state(&self) -> PySpacecraftState {
        self.arrival_state.clone()
    }
    #[getter]
    fn trajectory(&self) -> PyTrajectory {
        self.trajectory.clone()
    }
    #[getter]
    fn body_ephemeris<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        for (name, trajectory) in &self.body_ephemeris {
            d.set_item(name, Py::new(py, trajectory.clone())?)?;
        }
        Ok(d)
    }
    #[getter]
    fn tof_seconds(&self) -> f64 {
        self.arrival_epoch - self.departure_epoch
    }
    #[getter]
    fn v_inf_departure(&self) -> Vec<f64> {
        let velocity = self
            .departure_state
            .translational_velocity()
            .expect("Lambert departure states should remain translational");
        [
            self.v1[0] - velocity[0],
            self.v1[1] - velocity[1],
            self.v1[2] - velocity[2],
        ]
        .to_vec()
    }
    #[getter]
    fn v_inf_arrival(&self) -> Vec<f64> {
        let velocity = self
            .arrival_state
            .translational_velocity()
            .expect("Lambert arrival states should remain translational");
        [
            self.v2[0] - velocity[0],
            self.v2[1] - velocity[1],
            self.v2[2] - velocity[2],
        ]
        .to_vec()
    }
    #[getter]
    fn v_inf_departure_mag(&self) -> f64 {
        let v_inf = self.v_inf_departure();
        v_inf.iter().map(|c| c * c).sum::<f64>().sqrt()
    }
    #[getter]
    fn v_inf_arrival_mag(&self) -> f64 {
        let v_inf = self.v_inf_arrival();
        v_inf.iter().map(|c| c * c).sum::<f64>().sqrt()
    }
    #[getter]
    fn c3_departure(&self) -> f64 {
        let v_inf = self.v_inf_departure();
        v_inf.iter().map(|c| c * c).sum()
    }

    fn serialized_body_ephemeris<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        for (name, trajectory) in &self.body_ephemeris {
            d.set_item(name, trajectory.to_dict(py)?)?;
        }
        Ok(d)
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("v1", self.v1.to_vec())?;
        d.set_item("v2", self.v2.to_vec())?;
        d.set_item("extremal_distances", self.extremal_distances.to_vec())?;
        d.set_item("solver", &self.solver)?;
        d.set_item("prograde", self.prograde)?;
        d.set_item("path", &self.path)?;
        d.set_item("branch", &self.branch)?;
        d.set_item("revolutions", self.revolutions)?;
        d.set_item("departure_body", &self.departure_body)?;
        d.set_item("arrival_body", &self.arrival_body)?;
        d.set_item("central_body", &self.central_body)?;
        d.set_item("mu", self.mu)?;
        d.set_item("departure_epoch", self.departure_epoch)?;
        d.set_item("arrival_epoch", self.arrival_epoch)?;
        let departure_state = Py::new(py, self.departure_state.clone())?;
        d.set_item(
            "departure_state",
            departure_state.bind(py).call_method0("to_dict")?,
        )?;
        let arrival_state = Py::new(py, self.arrival_state.clone())?;
        d.set_item(
            "arrival_state",
            arrival_state.bind(py).call_method0("to_dict")?,
        )?;
        let trajectory = Py::new(py, self.trajectory.clone())?;
        d.set_item("trajectory", trajectory.bind(py).call_method0("to_dict")?)?;
        d.set_item("body_ephemeris", self.serialized_body_ephemeris(py)?)?;
        d.set_item("tof_seconds", self.tof_seconds())?;
        d.set_item("v_inf_departure", self.v_inf_departure())?;
        d.set_item("v_inf_arrival", self.v_inf_arrival())?;
        d.set_item("v_inf_departure_mag", self.v_inf_departure_mag())?;
        d.set_item("v_inf_arrival_mag", self.v_inf_arrival_mag())?;
        d.set_item("c3_departure", self.c3_departure())?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "LambertTransferPropagationResult(solver={}, central_body={}, samples={})",
            self.solver,
            self.central_body,
            self.trajectory.inner.n_points(),
        )
    }
}

// ---------------------------------------------------------------------------
// 5. TisserandContour
// ---------------------------------------------------------------------------

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct TisserandContour {
    pub(crate) v_inf: f64,
    pub(crate) r_p_au: Vec<f64>,
    pub(crate) r_a_au: Vec<f64>,
}

#[pymethods]
impl TisserandContour {
    #[getter]
    fn v_inf(&self) -> f64 {
        self.v_inf
    }
    #[getter]
    fn r_p_au(&self) -> Vec<f64> {
        self.r_p_au.clone()
    }
    #[getter]
    fn r_a_au(&self) -> Vec<f64> {
        self.r_a_au.clone()
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("v_inf", self.v_inf)?;
        d.set_item("r_p_au", self.r_p_au.clone())?;
        d.set_item("r_a_au", self.r_a_au.clone())?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!("TisserandContour(v_inf={:.3})", self.v_inf)
    }
}

// ---------------------------------------------------------------------------
// 6. TisserandBodyGrid
// ---------------------------------------------------------------------------

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct TisserandBodyGrid {
    pub(crate) body_id: String,
    pub(crate) color: String,
    pub(crate) contours: Vec<TisserandContour>,
}

#[pymethods]
impl TisserandBodyGrid {
    #[getter]
    fn body_id(&self) -> &str {
        &self.body_id
    }
    #[getter]
    fn color(&self) -> &str {
        &self.color
    }
    #[getter]
    fn contours(&self) -> Vec<TisserandContour> {
        self.contours.clone()
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("body_id", &self.body_id)?;
        d.set_item("color", &self.color)?;
        let contours_list = PyList::empty(py);
        for c in &self.contours {
            contours_list.append(c.to_dict(py)?)?;
        }
        d.set_item("contours", contours_list)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "TisserandBodyGrid(body={}, contours={})",
            self.body_id,
            self.contours.len(),
        )
    }
}

// ---------------------------------------------------------------------------
// 7. MgaDecisionVector
// ---------------------------------------------------------------------------

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct MgaDecisionVector {
    pub(crate) t0: Option<f64>,
    pub(crate) launch_vinf: Option<f64>,
    pub(crate) launch_dir_u: Option<f64>,
    pub(crate) launch_dir_v: Option<f64>,
    pub(crate) tof_days: Vec<f64>,
    pub(crate) alpha: Option<Vec<f64>>,
    pub(crate) periapsis_radius_km: Option<Vec<f64>>,
    pub(crate) gamma_rad: Option<Vec<f64>>,
}

#[pymethods]
impl MgaDecisionVector {
    #[getter]
    fn t0(&self) -> Option<f64> {
        self.t0
    }
    #[getter]
    fn launch_vinf(&self) -> Option<f64> {
        self.launch_vinf
    }
    #[getter]
    fn launch_dir_u(&self) -> Option<f64> {
        self.launch_dir_u
    }
    #[getter]
    fn launch_dir_v(&self) -> Option<f64> {
        self.launch_dir_v
    }
    #[getter]
    fn tof_days(&self) -> Vec<f64> {
        self.tof_days.clone()
    }
    #[getter]
    fn alpha(&self) -> Option<Vec<f64>> {
        self.alpha.clone()
    }
    #[getter]
    fn periapsis_radius_km(&self) -> Option<Vec<f64>> {
        self.periapsis_radius_km.clone()
    }
    #[getter]
    fn gamma_rad(&self) -> Option<Vec<f64>> {
        self.gamma_rad.clone()
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("t0", self.t0)?;
        d.set_item("launch_vinf", self.launch_vinf)?;
        d.set_item("launch_dir_u", self.launch_dir_u)?;
        d.set_item("launch_dir_v", self.launch_dir_v)?;
        d.set_item("tof_days", self.tof_days.clone())?;
        d.set_item("alpha", self.alpha.clone())?;
        d.set_item("periapsis_radius_km", self.periapsis_radius_km.clone())?;
        d.set_item("gamma_rad", self.gamma_rad.clone())?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!("MgaDecisionVector(tof_days={:?})", self.tof_days)
    }
}

// ---------------------------------------------------------------------------
// 8. MgaLeg
// ---------------------------------------------------------------------------

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct MgaLeg {
    pub(crate) departure_body: String,
    pub(crate) arrival_body: String,
    pub(crate) departure_epoch: f64,
    pub(crate) arrival_epoch: f64,
    pub(crate) dsm_epoch: Option<f64>,
    pub(crate) alpha: Option<f64>,
    pub(crate) dsm_state_pre: Option<Vec<f64>>,
    pub(crate) dsm_state_post: Option<Vec<f64>>,
    pub(crate) dsm_delta_v: Option<Vec<f64>>,
    pub(crate) tof_days: f64,
    pub(crate) revolutions: usize,
    pub(crate) path: String,
    pub(crate) branch: String,
    pub(crate) departure_state: Vec<f64>,
    pub(crate) arrival_state: Vec<f64>,
    pub(crate) v_inf_dep: Vec<f64>,
    pub(crate) v_inf_arr: Vec<f64>,
    pub(crate) v_inf_dep_mag: f64,
    pub(crate) v_inf_arr_mag: f64,
    pub(crate) dsm_dv: f64,
    pub(crate) feasible: bool,
}

#[pymethods]
impl MgaLeg {
    #[getter]
    fn departure_body(&self) -> &str {
        &self.departure_body
    }
    #[getter]
    fn arrival_body(&self) -> &str {
        &self.arrival_body
    }
    #[getter]
    fn departure_epoch(&self) -> f64 {
        self.departure_epoch
    }
    #[getter]
    fn arrival_epoch(&self) -> f64 {
        self.arrival_epoch
    }
    #[getter]
    fn dsm_epoch(&self) -> Option<f64> {
        self.dsm_epoch
    }
    #[getter]
    fn alpha(&self) -> Option<f64> {
        self.alpha
    }
    #[getter]
    fn dsm_state_pre(&self) -> Option<Vec<f64>> {
        self.dsm_state_pre.clone()
    }
    #[getter]
    fn dsm_state_post(&self) -> Option<Vec<f64>> {
        self.dsm_state_post.clone()
    }
    #[getter]
    fn dsm_delta_v(&self) -> Option<Vec<f64>> {
        self.dsm_delta_v.clone()
    }
    #[getter]
    fn tof_days(&self) -> f64 {
        self.tof_days
    }
    #[getter]
    fn revolutions(&self) -> usize {
        self.revolutions
    }
    #[getter]
    fn path(&self) -> &str {
        &self.path
    }
    #[getter]
    fn branch(&self) -> &str {
        &self.branch
    }
    #[getter]
    fn departure_state(&self) -> Vec<f64> {
        self.departure_state.clone()
    }
    #[getter]
    fn arrival_state(&self) -> Vec<f64> {
        self.arrival_state.clone()
    }
    #[getter]
    fn v_inf_dep(&self) -> Vec<f64> {
        self.v_inf_dep.clone()
    }
    #[getter]
    fn v_inf_arr(&self) -> Vec<f64> {
        self.v_inf_arr.clone()
    }
    #[getter]
    fn v_inf_dep_mag(&self) -> f64 {
        self.v_inf_dep_mag
    }
    #[getter]
    fn v_inf_arr_mag(&self) -> f64 {
        self.v_inf_arr_mag
    }
    #[getter]
    fn dsm_dv(&self) -> f64 {
        self.dsm_dv
    }
    #[getter]
    fn feasible(&self) -> bool {
        self.feasible
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("departure_body", &self.departure_body)?;
        d.set_item("arrival_body", &self.arrival_body)?;
        d.set_item("departure_epoch", self.departure_epoch)?;
        d.set_item("arrival_epoch", self.arrival_epoch)?;
        d.set_item("dsm_epoch", self.dsm_epoch)?;
        d.set_item("alpha", self.alpha)?;
        d.set_item("dsm_state_pre", self.dsm_state_pre.clone())?;
        d.set_item("dsm_state_post", self.dsm_state_post.clone())?;
        d.set_item("dsm_delta_v", self.dsm_delta_v.clone())?;
        d.set_item("tof_days", self.tof_days)?;
        d.set_item("revolutions", self.revolutions)?;
        d.set_item("path", &self.path)?;
        d.set_item("branch", &self.branch)?;
        d.set_item("departure_state", self.departure_state.clone())?;
        d.set_item("arrival_state", self.arrival_state.clone())?;
        d.set_item("v_inf_dep", self.v_inf_dep.clone())?;
        d.set_item("v_inf_arr", self.v_inf_arr.clone())?;
        d.set_item("v_inf_dep_mag", self.v_inf_dep_mag)?;
        d.set_item("v_inf_arr_mag", self.v_inf_arr_mag)?;
        d.set_item("dsm_dv", self.dsm_dv)?;
        d.set_item("feasible", self.feasible)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "MgaLeg({} -> {}, tof={:.1}d, dsm_dv={:.4})",
            self.departure_body, self.arrival_body, self.tof_days, self.dsm_dv,
        )
    }
}

// ---------------------------------------------------------------------------
// 9. MgaSolutionFlyby
// ---------------------------------------------------------------------------

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct MgaSolutionFlyby {
    pub(crate) body: String,
    pub(crate) body_index: usize,
    pub(crate) epoch: f64,
    pub(crate) body_state: Vec<f64>,
    pub(crate) v_inf_in: Vec<f64>,
    pub(crate) v_inf_out: Vec<f64>,
    pub(crate) v_inf_in_mag: f64,
    pub(crate) v_inf_out_mag: f64,
    pub(crate) periapsis_radius_km: f64,
    pub(crate) periapsis_altitude_km: Option<f64>,
    pub(crate) gamma_rad: Option<f64>,
    pub(crate) delta_v: f64,
    pub(crate) turning_angle_rad: f64,
    pub(crate) turning_angle_deg: f64,
    pub(crate) eccentricity: f64,
    pub(crate) semi_major_axis_km: f64,
    pub(crate) impact_parameter_km: f64,
    pub(crate) feasible: bool,
}

#[pymethods]
impl MgaSolutionFlyby {
    #[getter]
    fn body(&self) -> &str {
        &self.body
    }
    #[getter]
    fn body_index(&self) -> usize {
        self.body_index
    }
    #[getter]
    fn epoch(&self) -> f64 {
        self.epoch
    }
    #[getter]
    fn body_state(&self) -> Vec<f64> {
        self.body_state.clone()
    }
    #[getter]
    fn v_inf_in(&self) -> Vec<f64> {
        self.v_inf_in.clone()
    }
    #[getter]
    fn v_inf_out(&self) -> Vec<f64> {
        self.v_inf_out.clone()
    }
    #[getter]
    fn v_inf_in_mag(&self) -> f64 {
        self.v_inf_in_mag
    }
    #[getter]
    fn v_inf_out_mag(&self) -> f64 {
        self.v_inf_out_mag
    }
    #[getter]
    fn periapsis_radius_km(&self) -> f64 {
        self.periapsis_radius_km
    }
    #[getter]
    fn periapsis_altitude_km(&self) -> Option<f64> {
        self.periapsis_altitude_km
    }
    #[getter]
    fn gamma_rad(&self) -> Option<f64> {
        self.gamma_rad
    }
    #[getter]
    fn delta_v(&self) -> f64 {
        self.delta_v
    }
    #[getter]
    fn turning_angle_rad(&self) -> f64 {
        self.turning_angle_rad
    }
    #[getter]
    fn turning_angle_deg(&self) -> f64 {
        self.turning_angle_deg
    }
    #[getter]
    fn eccentricity(&self) -> f64 {
        self.eccentricity
    }
    #[getter]
    fn semi_major_axis_km(&self) -> f64 {
        self.semi_major_axis_km
    }
    #[getter]
    fn impact_parameter_km(&self) -> f64 {
        self.impact_parameter_km
    }
    #[getter]
    fn feasible(&self) -> bool {
        self.feasible
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("body", &self.body)?;
        d.set_item("body_index", self.body_index)?;
        d.set_item("epoch", self.epoch)?;
        d.set_item("body_state", self.body_state.clone())?;
        d.set_item("v_inf_in", self.v_inf_in.clone())?;
        d.set_item("v_inf_out", self.v_inf_out.clone())?;
        d.set_item("v_inf_in_mag", self.v_inf_in_mag)?;
        d.set_item("v_inf_out_mag", self.v_inf_out_mag)?;
        d.set_item("periapsis_radius_km", self.periapsis_radius_km)?;
        d.set_item("periapsis_altitude_km", self.periapsis_altitude_km)?;
        d.set_item("gamma_rad", self.gamma_rad)?;
        d.set_item("delta_v", self.delta_v)?;
        d.set_item("turning_angle_rad", self.turning_angle_rad)?;
        d.set_item("turning_angle_deg", self.turning_angle_deg)?;
        d.set_item("eccentricity", self.eccentricity)?;
        d.set_item("semi_major_axis_km", self.semi_major_axis_km)?;
        d.set_item("impact_parameter_km", self.impact_parameter_km)?;
        d.set_item("feasible", self.feasible)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "MgaSolutionFlyby(body={}, v_inf={:.3}, turn={:.2}\u{00b0})",
            self.body, self.v_inf_in_mag, self.turning_angle_deg,
        )
    }
}

// ---------------------------------------------------------------------------
// 10. MgaSolution
// ---------------------------------------------------------------------------

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct MgaSolution {
    pub(crate) runtime: native_core::dynamics::transfers::MgaTransferSolution,
    pub(crate) central_body: Option<String>,
    pub(crate) mu_central: Option<f64>,
    pub(crate) trajectory_model: String,
    pub(crate) mission_mode: String,
    pub(crate) feasible: bool,
    pub(crate) total_dv: f64,
    pub(crate) onboard_dv: f64,
    pub(crate) departure_dv: f64,
    pub(crate) arrival_dv: f64,
    pub(crate) total_dsm_dv: f64,
    pub(crate) launch_vinf: f64,
    pub(crate) c3_departure: f64,
    pub(crate) v_inf_arrival: f64,
    pub(crate) launch_epoch: f64,
    pub(crate) tof_days: Vec<f64>,
    pub(crate) total_tof_days: f64,
    pub(crate) encounter_epochs: Option<Vec<f64>>,
    pub(crate) decision: MgaDecisionVector,
    pub(crate) legs: Vec<MgaLeg>,
    pub(crate) flybys: Vec<MgaSolutionFlyby>,
    pub(crate) departure_state: Vec<f64>,
    pub(crate) arrival_state: Vec<f64>,
}

#[pymethods]
impl MgaSolution {
    #[getter]
    fn central_body(&self) -> Option<&str> {
        self.central_body.as_deref()
    }
    #[getter]
    fn mu_central(&self) -> Option<f64> {
        self.mu_central
    }
    #[getter]
    fn trajectory_model(&self) -> &str {
        &self.trajectory_model
    }
    #[getter]
    fn mission_mode(&self) -> &str {
        &self.mission_mode
    }
    #[getter]
    fn feasible(&self) -> bool {
        self.feasible
    }
    #[getter]
    fn total_dv(&self) -> f64 {
        self.total_dv
    }
    #[getter]
    fn onboard_dv(&self) -> f64 {
        self.onboard_dv
    }
    #[getter]
    fn departure_dv(&self) -> f64 {
        self.departure_dv
    }
    #[getter]
    fn arrival_dv(&self) -> f64 {
        self.arrival_dv
    }
    #[getter]
    fn total_dsm_dv(&self) -> f64 {
        self.total_dsm_dv
    }
    #[getter]
    fn launch_vinf(&self) -> f64 {
        self.launch_vinf
    }
    #[getter]
    fn c3_departure(&self) -> f64 {
        self.c3_departure
    }
    #[getter]
    fn v_inf_arrival(&self) -> f64 {
        self.v_inf_arrival
    }
    #[getter]
    fn launch_epoch(&self) -> f64 {
        self.launch_epoch
    }
    #[getter]
    fn tof_days(&self) -> Vec<f64> {
        self.tof_days.clone()
    }
    #[getter]
    fn total_tof_days(&self) -> f64 {
        self.total_tof_days
    }
    #[getter]
    fn encounter_epochs(&self) -> Option<Vec<f64>> {
        self.encounter_epochs.clone()
    }
    #[getter]
    fn decision(&self) -> MgaDecisionVector {
        self.decision.clone()
    }
    #[getter]
    fn legs(&self) -> Vec<MgaLeg> {
        self.legs.clone()
    }
    #[getter]
    fn flybys(&self) -> Vec<MgaSolutionFlyby> {
        self.flybys.clone()
    }
    #[getter]
    fn departure_state(&self) -> Vec<f64> {
        self.departure_state.clone()
    }
    #[getter]
    fn arrival_state(&self) -> Vec<f64> {
        self.arrival_state.clone()
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("central_body", self.central_body())?;
        d.set_item("mu_central", self.mu_central)?;
        d.set_item("trajectory_model", &self.trajectory_model)?;
        d.set_item("mission_mode", &self.mission_mode)?;
        d.set_item("feasible", self.feasible)?;
        d.set_item("total_dv", self.total_dv)?;
        d.set_item("onboard_dv", self.onboard_dv)?;
        d.set_item("departure_dv", self.departure_dv)?;
        d.set_item("arrival_dv", self.arrival_dv)?;
        d.set_item("total_dsm_dv", self.total_dsm_dv)?;
        d.set_item("launch_vinf", self.launch_vinf)?;
        d.set_item("c3_departure", self.c3_departure)?;
        d.set_item("v_inf_arrival", self.v_inf_arrival)?;
        d.set_item("launch_epoch", self.launch_epoch)?;
        d.set_item("tof_days", self.tof_days.clone())?;
        d.set_item("total_tof_days", self.total_tof_days)?;
        d.set_item("encounter_epochs", self.encounter_epochs.clone())?;
        d.set_item("decision", self.decision.to_dict(py)?)?;
        let legs_list = PyList::empty(py);
        for leg in &self.legs {
            legs_list.append(leg.to_dict(py)?)?;
        }
        d.set_item("legs", legs_list)?;
        let flybys_list = PyList::empty(py);
        for fb in &self.flybys {
            flybys_list.append(fb.to_dict(py)?)?;
        }
        d.set_item("flybys", flybys_list)?;
        d.set_item("departure_state", self.departure_state.clone())?;
        d.set_item("arrival_state", self.arrival_state.clone())?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "MgaSolution(central_body={:?}, model={}, dv={:.4}, tof={:.1}d)",
            self.central_body, self.trajectory_model, self.total_dv, self.total_tof_days,
        )
    }
}

// ---------------------------------------------------------------------------
// 11. MgaOptimizeResult
// ---------------------------------------------------------------------------

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct MgaOptimizeResult {
    pub(crate) sequence: Vec<String>,
    pub(crate) central_body: Option<String>,
    pub(crate) mu_central: Option<f64>,
    pub(crate) trajectory_model: String,
    pub(crate) mission_mode: String,
    pub(crate) algorithm_used: String,
    pub(crate) solutions: Vec<MgaSolution>,
    pub(crate) best_dv: f64,
    pub(crate) f_evals: usize,
    pub(crate) family_assignments_considered: usize,
    pub(crate) converged: bool,
}

#[pymethods]
impl MgaOptimizeResult {
    #[getter]
    fn sequence(&self) -> Vec<String> {
        self.sequence.clone()
    }
    #[getter]
    fn central_body(&self) -> Option<&str> {
        self.central_body.as_deref()
    }
    #[getter]
    fn mu_central(&self) -> Option<f64> {
        self.mu_central
    }
    #[getter]
    fn trajectory_model(&self) -> &str {
        &self.trajectory_model
    }
    #[getter]
    fn mission_mode(&self) -> &str {
        &self.mission_mode
    }
    #[getter]
    fn algorithm_used(&self) -> &str {
        &self.algorithm_used
    }
    #[getter]
    fn solutions(&self) -> Vec<MgaSolution> {
        self.solutions.clone()
    }
    #[getter]
    fn best_dv(&self) -> f64 {
        self.best_dv
    }
    #[getter]
    fn f_evals(&self) -> usize {
        self.f_evals
    }
    #[getter]
    fn family_assignments_considered(&self) -> usize {
        self.family_assignments_considered
    }
    #[getter]
    fn converged(&self) -> bool {
        self.converged
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("sequence", self.sequence.clone())?;
        d.set_item("central_body", self.central_body())?;
        d.set_item("mu_central", self.mu_central)?;
        d.set_item("trajectory_model", &self.trajectory_model)?;
        d.set_item("mission_mode", &self.mission_mode)?;
        d.set_item("algorithm_used", &self.algorithm_used)?;
        let solutions_list = PyList::empty(py);
        for sol in &self.solutions {
            solutions_list.append(sol.to_dict(py)?)?;
        }
        d.set_item("solutions", solutions_list)?;
        d.set_item("best_dv", self.best_dv)?;
        d.set_item("f_evals", self.f_evals)?;
        d.set_item(
            "family_assignments_considered",
            self.family_assignments_considered,
        )?;
        d.set_item("converged", self.converged)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "MgaOptimizeResult(central_body={:?}, n={}, best_dv={:.4}, converged={})",
            self.central_body,
            self.solutions.len(),
            self.best_dv,
            self.converged,
        )
    }
}

// ---------------------------------------------------------------------------
// 12. MgaGlobalResult
// ---------------------------------------------------------------------------

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct MgaGlobalResult {
    pub(crate) solutions: Vec<MgaSolution>,
    pub(crate) f_evals: usize,
    pub(crate) family_assignments_considered: usize,
    pub(crate) converged: bool,
    pub(crate) algorithm_used: String,
}

#[pymethods]
impl MgaGlobalResult {
    #[getter]
    fn solutions(&self) -> Vec<MgaSolution> {
        self.solutions.clone()
    }
    #[getter]
    fn f_evals(&self) -> usize {
        self.f_evals
    }
    #[getter]
    fn family_assignments_considered(&self) -> usize {
        self.family_assignments_considered
    }
    #[getter]
    fn converged(&self) -> bool {
        self.converged
    }
    #[getter]
    fn algorithm_used(&self) -> &str {
        &self.algorithm_used
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        let solutions_list = PyList::empty(py);
        for sol in &self.solutions {
            solutions_list.append(sol.to_dict(py)?)?;
        }
        d.set_item("solutions", solutions_list)?;
        d.set_item("f_evals", self.f_evals)?;
        d.set_item(
            "family_assignments_considered",
            self.family_assignments_considered,
        )?;
        d.set_item("converged", self.converged)?;
        d.set_item("algorithm_used", &self.algorithm_used)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "MgaGlobalResult(n={}, converged={})",
            self.solutions.len(),
            self.converged,
        )
    }
}
