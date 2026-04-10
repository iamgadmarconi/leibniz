use numpy::{IntoPyArray, PyArray1, PyArray2, ndarray::Array3};
use pyo3::{
    prelude::*,
    types::{PyDict, PyList},
};

use crate::{
    bindings::{py_arrays::flat_to_pyarray2, py_errors::to_py_err},
    types::{context::PyContext, trajectory::Trajectory},
};

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct ManeuverOutcome {
    pub(crate) command_index: usize,
    pub(crate) kind: String,
    pub(crate) status: String,
    pub(crate) scheduled_epoch_et: Option<f64>,
    pub(crate) executed_epoch_et: Option<f64>,
    pub(crate) delta_v_mps: Option<[f64; 3]>,
    pub(crate) mass_delta_kg: Option<f64>,
    pub(crate) message: Option<String>,
}

#[pymethods]
impl ManeuverOutcome {
    #[getter]
    fn command_index(&self) -> usize {
        self.command_index
    }

    #[getter]
    fn kind(&self) -> String {
        self.kind.clone()
    }

    #[getter]
    fn status(&self) -> String {
        self.status.clone()
    }

    #[getter]
    fn scheduled_epoch_et(&self) -> Option<f64> {
        self.scheduled_epoch_et
    }

    #[getter]
    fn executed_epoch_et(&self) -> Option<f64> {
        self.executed_epoch_et
    }

    #[getter]
    fn delta_v_mps<'py>(&self, py: Python<'py>) -> Option<Bound<'py, PyArray1<f64>>> {
        self.delta_v_mps
            .map(|delta_v| PyArray1::from_vec(py, delta_v.to_vec()))
    }

    #[getter]
    fn mass_delta_kg(&self) -> Option<f64> {
        self.mass_delta_kg
    }

    #[getter]
    fn message(&self) -> Option<String> {
        self.message.clone()
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("command_index", self.command_index)?;
        d.set_item("kind", self.kind.clone())?;
        d.set_item("status", self.status.clone())?;
        d.set_item("scheduled_epoch_et", self.scheduled_epoch_et)?;
        d.set_item("executed_epoch_et", self.executed_epoch_et)?;
        d.set_item("mass_delta_kg", self.mass_delta_kg)?;
        d.set_item("message", self.message.clone())?;
        if self.delta_v_mps.is_some() {
            d.set_item("delta_v_mps", self.delta_v_mps(py))?;
        }
        Ok(d)
    }
}

impl ManeuverOutcome {
    fn from_core(outcome: native_core::propagation::ManeuverOutcome) -> Self {
        Self {
            command_index: outcome.command_index,
            kind: match outcome.kind {
                native_core::propagation::ManeuverOutcomeKind::Impulsive => "impulsive".to_string(),
                native_core::propagation::ManeuverOutcomeKind::Finite => "finite".to_string(),
            },
            status: match outcome.status {
                native_core::propagation::ManeuverOutcomeStatus::Executed => "executed".to_string(),
                native_core::propagation::ManeuverOutcomeStatus::Unresolved => {
                    "unresolved".to_string()
                }
                native_core::propagation::ManeuverOutcomeStatus::Skipped => "skipped".to_string(),
            },
            scheduled_epoch_et: outcome.scheduled_epoch_et,
            executed_epoch_et: outcome.executed_epoch_et,
            delta_v_mps: outcome.delta_v_mps,
            mass_delta_kg: outcome.mass_delta_kg,
            message: outcome.message,
        }
    }
}

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct ManeuverExecutionReport {
    pub(crate) outcomes: Vec<ManeuverOutcome>,
    pub(crate) total_delta_v_mps: f64,
    pub(crate) unresolved_command_count: usize,
}

#[pymethods]
impl ManeuverExecutionReport {
    #[getter]
    fn outcomes(&self) -> Vec<ManeuverOutcome> {
        self.outcomes.clone()
    }

    #[getter]
    fn total_delta_v_mps(&self) -> f64 {
        self.total_delta_v_mps
    }

    #[getter]
    fn unresolved_command_count(&self) -> usize {
        self.unresolved_command_count
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        let outcomes = PyList::empty(py);
        for outcome in &self.outcomes {
            let outcome = Py::new(py, outcome.clone())?;
            outcomes.append(outcome.bind(py).call_method0("to_dict")?)?;
        }
        d.set_item("outcomes", outcomes)?;
        d.set_item("total_delta_v_mps", self.total_delta_v_mps)?;
        d.set_item("unresolved_command_count", self.unresolved_command_count)?;
        Ok(d)
    }
}

impl ManeuverExecutionReport {
    fn from_core(report: native_core::propagation::ManeuverExecutionReport) -> Self {
        Self {
            outcomes: report
                .outcomes
                .into_iter()
                .map(ManeuverOutcome::from_core)
                .collect(),
            total_delta_v_mps: report.total_delta_v_mps,
            unresolved_command_count: report.unresolved_command_count,
        }
    }
}

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct PropagationResult {
    pub(crate) accepted_steps: usize,
    pub(crate) rejected_steps: usize,
    pub(crate) event_hit: bool,
    pub(crate) event_time: Option<f64>,
    pub(crate) event_state: Option<Vec<f64>>,
    pub(crate) event_edge: Option<String>,
    pub(crate) event_value: Option<f64>,
    pub(crate) maneuver_report: Option<ManeuverExecutionReport>,
    pub(crate) accel_diagnostics: Option<AccelerationDiagnostics>,
    pub(crate) resolved_maneuver_epochs: Vec<f64>,
    pub(crate) trajectory: Trajectory,
}

#[pymethods]
impl PropagationResult {
    #[getter]
    fn times<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_vec(py, self.trajectory.inner.times().to_vec())
    }

    #[getter]
    fn states<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyArray2<f64>>> {
        flat_to_pyarray2(
            py,
            self.trajectory.inner.states_flat().to_vec(),
            self.trajectory.inner.n_points(),
            self.trajectory.inner.dim(),
        )
    }

    #[getter]
    fn derivatives<'py>(&self, py: Python<'py>) -> PyResult<Option<Bound<'py, PyArray2<f64>>>> {
        self.trajectory
            .inner
            .derivatives_flat()
            .map(|d| {
                flat_to_pyarray2(
                    py,
                    d.to_vec(),
                    self.trajectory.inner.n_points(),
                    self.trajectory.inner.dim(),
                )
            })
            .transpose()
    }

    #[getter]
    fn accepted_steps(&self) -> usize {
        self.accepted_steps
    }
    #[getter]
    fn rejected_steps(&self) -> usize {
        self.rejected_steps
    }
    #[getter]
    fn event_hit(&self) -> bool {
        self.event_hit
    }
    #[getter]
    fn event_time(&self) -> Option<f64> {
        self.event_time
    }

    #[getter]
    fn event_state<'py>(&self, py: Python<'py>) -> Option<Bound<'py, PyArray1<f64>>> {
        self.event_state
            .as_ref()
            .map(|v| PyArray1::from_vec(py, v.clone()))
    }

    #[getter]
    fn event_edge(&self) -> Option<String> {
        self.event_edge.clone()
    }
    #[getter]
    fn event_value(&self) -> Option<f64> {
        self.event_value
    }

    #[getter]
    fn maneuver_report(&self) -> Option<ManeuverExecutionReport> {
        self.maneuver_report.clone()
    }

    #[getter]
    fn dim(&self) -> usize {
        self.trajectory.inner.dim()
    }

    #[getter]
    fn accel_diagnostics(&self) -> Option<AccelerationDiagnostics> {
        self.accel_diagnostics.clone()
    }

    #[getter]
    fn resolved_maneuver_epochs<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_vec(py, self.resolved_maneuver_epochs.clone())
    }

    #[getter]
    fn trajectory(&self) -> Trajectory {
        self.trajectory.clone()
    }

    /// Escape hatch for JSON serialization in server routes.
    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        let trajectory = Py::new(py, self.trajectory.clone())?;
        d.set_item("trajectory", trajectory.bind(py).call_method0("to_dict")?)?;
        d.set_item("accepted_steps", self.accepted_steps)?;
        d.set_item("rejected_steps", self.rejected_steps)?;
        d.set_item("event_hit", self.event_hit)?;
        d.set_item("event_time", self.event_time)?;
        d.set_item("event_state", self.event_state(py))?;
        d.set_item("event_edge", &self.event_edge)?;
        d.set_item("event_value", self.event_value)?;
        if let Some(report) = &self.maneuver_report {
            d.set_item("maneuver_report", report.to_dict(py)?)?;
        }
        if let Some(diag) = &self.accel_diagnostics {
            d.set_item("accel_diagnostics", diag.to_dict(py)?)?;
        }
        if !self.resolved_maneuver_epochs.is_empty() {
            d.set_item(
                "resolved_maneuver_epochs",
                self.resolved_maneuver_epochs(py),
            )?;
        }
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "PropagationResult(n_points={}, dim={})",
            self.trajectory.inner.n_points(),
            self.trajectory.inner.dim()
        )
    }
}

impl PropagationResult {
    pub(crate) fn from_response(
        resp: native_core::propagation::service::PropagationResponse,
    ) -> Self {
        let accepted_steps = resp.trajectory.metadata().accepted_steps;
        let rejected_steps = resp.trajectory.metadata().rejected_steps;
        let event_hit = resp.event.is_some();
        let event_time = resp.event.as_ref().map(|e| e.time);
        let event_edge = resp.event.as_ref().map(|e| match e.edge {
            native_core::events::EventEdge::Rising => "rising".to_string(),
            native_core::events::EventEdge::Falling => "falling".to_string(),
            native_core::events::EventEdge::AtSurface => "at_surface".to_string(),
        });
        let event_value = resp.event.as_ref().map(|e| e.value);
        let event_state = resp.event.map(|e| e.state);
        Self {
            accepted_steps,
            rejected_steps,
            event_hit,
            event_time,
            event_state,
            event_edge,
            event_value,
            maneuver_report: resp.maneuver_report.map(ManeuverExecutionReport::from_core),
            accel_diagnostics: resp
                .accel_diagnostics
                .map(AccelerationDiagnostics::from_core),
            resolved_maneuver_epochs: resp.resolved_maneuver_epochs,
            trajectory: Trajectory {
                inner: resp.trajectory,
            },
        }
    }
}

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct ManeuverResult {
    pub(crate) propagation: PropagationResult,
    pub(crate) resolved_maneuver_epochs: Vec<f64>,
}

#[pymethods]
impl ManeuverResult {
    #[getter]
    fn times<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        self.propagation.times(py)
    }
    #[getter]
    fn states<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyArray2<f64>>> {
        self.propagation.states(py)
    }
    #[getter]
    fn derivatives<'py>(&self, py: Python<'py>) -> PyResult<Option<Bound<'py, PyArray2<f64>>>> {
        self.propagation.derivatives(py)
    }
    #[getter]
    fn accepted_steps(&self) -> usize {
        self.propagation.accepted_steps
    }
    #[getter]
    fn rejected_steps(&self) -> usize {
        self.propagation.rejected_steps
    }
    #[getter]
    fn event_hit(&self) -> bool {
        self.propagation.event_hit
    }
    #[getter]
    fn event_time(&self) -> Option<f64> {
        self.propagation.event_time
    }
    #[getter]
    fn event_state<'py>(&self, py: Python<'py>) -> Option<Bound<'py, PyArray1<f64>>> {
        self.propagation.event_state(py)
    }
    #[getter]
    fn event_edge(&self) -> Option<String> {
        self.propagation.event_edge.clone()
    }
    #[getter]
    fn event_value(&self) -> Option<f64> {
        self.propagation.event_value
    }
    #[getter]
    fn maneuver_report(&self) -> Option<ManeuverExecutionReport> {
        self.propagation.maneuver_report.clone()
    }
    #[getter]
    fn dim(&self) -> usize {
        self.propagation.trajectory.inner.dim()
    }
    #[getter]
    fn resolved_maneuver_epochs<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_vec(py, self.resolved_maneuver_epochs.clone())
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = self.propagation.to_dict(py)?;
        d.set_item(
            "resolved_maneuver_epochs",
            self.resolved_maneuver_epochs(py),
        )?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "ManeuverResult(n_points={}, n_burns={})",
            self.propagation.trajectory.inner.n_points(),
            self.resolved_maneuver_epochs.len()
        )
    }
}

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct AccelerationDiagnostics {
    pub(crate) term_ids: Vec<String>,
    pub(crate) sample_times: Vec<f64>,
    pub(crate) values_flat: Vec<f64>,
    pub(crate) frame: Option<String>,
}

#[pymethods]
impl AccelerationDiagnostics {
    #[getter]
    fn term_ids(&self) -> Vec<String> {
        self.term_ids.clone()
    }
    #[getter]
    fn frame(&self) -> Option<String> {
        self.frame.clone()
    }
    #[getter]
    fn sample_times<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_vec(py, self.sample_times.clone())
    }
    #[getter]
    fn values_flat<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_vec(py, self.values_flat.clone())
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("units", "model_acceleration_units")?;
        d.set_item("sample_source", "internal_accepted_steps")?;
        d.set_item("term_ids", self.term_ids.clone())?;
        d.set_item("sample_times", self.sample_times(py))?;
        d.set_item("values_flat", self.values_flat(py))?;
        d.set_item("frame", self.frame.clone())?;
        Ok(d)
    }

    /// Return a copy with the frame label set.
    fn with_frame(&self, frame: &str) -> Self {
        AccelerationDiagnostics {
            term_ids: self.term_ids.clone(),
            sample_times: self.sample_times.clone(),
            values_flat: self.values_flat.clone(),
            frame: Some(frame.to_string()),
        }
    }

    /// Rotate all acceleration vectors from `source_frame` to `target_frame`.
    ///
    /// Returns a new `AccelerationDiagnostics` with rotated `values_flat`.
    /// Uses a single SPICE `pxform` call — suited for time-independent
    /// rotations (e.g. J2000 -> ECLIPJ2000).
    #[pyo3(signature = (source_frame, target_frame, epoch_et, ctx))]
    fn to_frame(
        &self,
        source_frame: &str,
        target_frame: &str,
        epoch_et: f64,
        ctx: &PyContext,
    ) -> PyResult<AccelerationDiagnostics> {
        let spice = ctx.inner.spice();
        let rot = spice
            .pxform(source_frame, target_frame, epoch_et)
            .map_err(to_py_err)?;

        let mut rotated = self.values_flat.clone();
        for chunk in rotated.chunks_exact_mut(3) {
            let x = chunk[0];
            let y = chunk[1];
            let z = chunk[2];
            chunk[0] = rot[0][0] * x + rot[0][1] * y + rot[0][2] * z;
            chunk[1] = rot[1][0] * x + rot[1][1] * y + rot[1][2] * z;
            chunk[2] = rot[2][0] * x + rot[2][1] * y + rot[2][2] * z;
        }

        Ok(AccelerationDiagnostics {
            term_ids: self.term_ids.clone(),
            sample_times: self.sample_times.clone(),
            values_flat: rotated,
            frame: Some(target_frame.to_string()),
        })
    }

    #[getter]
    fn n_samples(&self) -> usize {
        self.sample_times.len()
    }

    #[getter]
    fn n_terms(&self) -> usize {
        self.term_ids.len()
    }

    /// Return values reshaped as ``(n_samples, n_terms, 3)`` numpy array.
    fn values_3d<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, pyo3::PyAny>> {
        let n_samples = self.sample_times.len();
        let n_terms = self.term_ids.len();
        let expected = n_samples * n_terms * 3;
        if self.values_flat.len() != expected {
            return Err(pyo3::exceptions::PyValueError::new_err(format!(
                "values_flat length {} does not match n_samples ({}) * n_terms ({}) * 3 = {}",
                self.values_flat.len(),
                n_samples,
                n_terms,
                expected,
            )));
        }
        let arr = Array3::from_shape_vec((n_samples, n_terms, 3), self.values_flat.clone())
            .map_err(|e| pyo3::exceptions::PyValueError::new_err(e.to_string()))?;
        Ok(arr.into_pyarray(py).into_any())
    }

    /// Extract a single term's acceleration vectors as ``(n_samples, 3)``.
    #[pyo3(signature = (term_id))]
    fn term_values<'py>(
        &self,
        py: Python<'py>,
        term_id: &str,
    ) -> PyResult<Bound<'py, PyArray2<f64>>> {
        let n_samples = self.sample_times.len();
        let n_terms = self.term_ids.len();
        let term_idx = self
            .term_ids
            .iter()
            .position(|t| t == term_id)
            .ok_or_else(|| {
                pyo3::exceptions::PyValueError::new_err(format!(
                    "unknown term_id '{term_id}', available: {:?}",
                    self.term_ids
                ))
            })?;

        let expected = n_samples * n_terms * 3;
        if self.values_flat.len() != expected {
            return Err(pyo3::exceptions::PyValueError::new_err(
                "values_flat length inconsistent with n_samples * n_terms * 3",
            ));
        }

        let mut out = Vec::with_capacity(n_samples * 3);
        for i in 0..n_samples {
            let base = i * n_terms * 3 + term_idx * 3;
            out.push(self.values_flat[base]);
            out.push(self.values_flat[base + 1]);
            out.push(self.values_flat[base + 2]);
        }
        flat_to_pyarray2(py, out, n_samples, 3)
    }

    /// Return per-term acceleration vectors as ``{term_id: ndarray(n_samples, 3)}``.
    fn values_by_term<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let n_samples = self.sample_times.len();
        let n_terms = self.term_ids.len();
        let expected = n_samples * n_terms * 3;
        if self.values_flat.len() != expected {
            return Err(pyo3::exceptions::PyValueError::new_err(
                "values_flat length inconsistent with n_samples * n_terms * 3",
            ));
        }

        let dict = PyDict::new(py);
        for (term_idx, term_id) in self.term_ids.iter().enumerate() {
            let mut out = Vec::with_capacity(n_samples * 3);
            for i in 0..n_samples {
                let base = i * n_terms * 3 + term_idx * 3;
                out.extend_from_slice(&self.values_flat[base..base + 3]);
            }
            let arr = flat_to_pyarray2(py, out, n_samples, 3)?;
            dict.set_item(term_id, arr)?;
        }
        Ok(dict)
    }

    fn __repr__(&self) -> String {
        format!("AccelerationDiagnostics(terms={})", self.term_ids.len())
    }
}

impl AccelerationDiagnostics {
    pub(crate) fn from_core(diag: native_core::dynamics::perturbations::AccelDiagnostics) -> Self {
        Self {
            term_ids: diag.term_ids,
            sample_times: diag.sample_times,
            values_flat: diag.values_flat,
            frame: None,
        }
    }
}

// ---------------------------------------------------------------------------
// Batch propagation result
// ---------------------------------------------------------------------------

#[pyclass(frozen, skip_from_py_object)]
#[derive(Debug, Clone)]
pub struct BatchPropagationResult {
    pub(crate) results: Vec<Option<PropagationResult>>,
    pub(crate) errors: Vec<Option<String>>,
    pub(crate) wall_time_ms: f64,
    pub(crate) success_count: usize,
    pub(crate) failure_count: usize,
}

#[pymethods]
impl BatchPropagationResult {
    #[getter]
    fn results(&self) -> Vec<Option<PropagationResult>> {
        self.results.clone()
    }
    #[getter]
    fn errors(&self) -> Vec<Option<String>> {
        self.errors.clone()
    }
    #[getter]
    fn wall_time_ms(&self) -> f64 {
        self.wall_time_ms
    }
    #[getter]
    fn success_count(&self) -> usize {
        self.success_count
    }
    #[getter]
    fn failure_count(&self) -> usize {
        self.failure_count
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let results_list = pyo3::types::PyList::empty(py);
        for r in &self.results {
            match r {
                Some(item) => results_list.append(item.to_dict(py)?)?,
                None => results_list.append(py.None())?,
            }
        }
        let errors_list = pyo3::types::PyList::empty(py);
        for e in &self.errors {
            match e {
                Some(s) => errors_list.append(s)?,
                None => errors_list.append(py.None())?,
            }
        }
        let d = PyDict::new(py);
        d.set_item("results", results_list)?;
        d.set_item("errors", errors_list)?;
        d.set_item("wall_time_ms", self.wall_time_ms)?;
        d.set_item("success_count", self.success_count)?;
        d.set_item("failure_count", self.failure_count)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "BatchPropagationResult(success={}, failure={})",
            self.success_count, self.failure_count
        )
    }
}

// ---------------------------------------------------------------------------
// Trajectory derived quantities
// ---------------------------------------------------------------------------

#[pyclass(frozen, skip_from_py_object)]
#[derive(Debug, Clone)]
pub struct TrajectoryQuantities {
    pub(crate) radius: Vec<f64>,
    pub(crate) speed: Vec<f64>,
    pub(crate) specific_energy: Option<Vec<f64>>,
    pub(crate) angular_momentum_flat: Vec<f64>,
    pub(crate) angular_momentum_magnitude: Vec<f64>,
    pub(crate) n_points: usize,
}

#[pymethods]
impl TrajectoryQuantities {
    #[getter]
    fn radius<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_vec(py, self.radius.clone())
    }
    #[getter]
    fn speed<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_vec(py, self.speed.clone())
    }
    #[getter]
    fn specific_energy<'py>(&self, py: Python<'py>) -> Py<PyAny> {
        match &self.specific_energy {
            Some(v) => PyArray1::from_vec(py, v.clone()).into_any().unbind(),
            None => py.None(),
        }
    }
    #[getter]
    fn angular_momentum<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyArray2<f64>>> {
        flat_to_pyarray2(py, self.angular_momentum_flat.clone(), self.n_points, 3)
    }
    #[getter]
    fn angular_momentum_magnitude<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_vec(py, self.angular_momentum_magnitude.clone())
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("radius", self.radius(py))?;
        d.set_item("speed", self.speed(py))?;
        if self.specific_energy.is_some() {
            d.set_item("specific_energy", self.specific_energy(py))?;
        }
        d.set_item("angular_momentum", self.angular_momentum(py)?)?;
        d.set_item(
            "angular_momentum_magnitude",
            self.angular_momentum_magnitude(py),
        )?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!("TrajectoryQuantities(n_points={})", self.n_points)
    }
}

impl TrajectoryQuantities {
    pub(crate) fn from_core(r: native_core::trajectory::TrajectoryQuantities, n: usize) -> Self {
        Self {
            radius: r.radius,
            speed: r.speed,
            specific_energy: r.specific_energy,
            angular_momentum_flat: r.angular_momentum_flat,
            angular_momentum_magnitude: r.angular_momentum_magnitude,
            n_points: n,
        }
    }
}

// ---------------------------------------------------------------------------
// Model info
// ---------------------------------------------------------------------------

#[pyclass(frozen, skip_from_py_object)]
#[derive(Debug, Clone)]
pub struct ModelInfo {
    pub(crate) id: String,
    pub(crate) name: String,
    pub(crate) dim: usize,
    pub(crate) params: Vec<String>,
    pub(crate) states: Vec<String>,
    pub(crate) description: String,
    pub(crate) input_kind: String,
}

#[pymethods]
impl ModelInfo {
    #[getter]
    fn id(&self) -> &str {
        &self.id
    }
    #[getter]
    fn name(&self) -> &str {
        &self.name
    }
    #[getter]
    fn dim(&self) -> usize {
        self.dim
    }
    #[getter]
    fn params(&self) -> Vec<String> {
        self.params.clone()
    }
    #[getter]
    fn states(&self) -> Vec<String> {
        self.states.clone()
    }
    #[getter]
    fn description(&self) -> &str {
        &self.description
    }
    #[getter]
    fn input_kind(&self) -> &str {
        &self.input_kind
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("id", &self.id)?;
        d.set_item("name", &self.name)?;
        d.set_item("dim", self.dim)?;
        d.set_item("params", self.params.clone())?;
        d.set_item("states", self.states.clone())?;
        d.set_item("description", &self.description)?;
        d.set_item("input_kind", &self.input_kind)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!("ModelInfo(id='{}', dim={})", self.id, self.dim)
    }
}

// ---------------------------------------------------------------------------
// Objective recipe info
// ---------------------------------------------------------------------------

#[pyclass(frozen, skip_from_py_object)]
#[derive(Debug, Clone)]
pub struct ObjectiveRecipeInfo {
    pub(crate) name: String,
    pub(crate) description: String,
    pub(crate) score: f64,
}

#[pymethods]
impl ObjectiveRecipeInfo {
    #[getter]
    fn name(&self) -> &str {
        &self.name
    }
    #[getter]
    fn description(&self) -> &str {
        &self.description
    }
    #[getter]
    fn score(&self) -> f64 {
        self.score
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("name", &self.name)?;
        d.set_item("description", &self.description)?;
        d.set_item("score", self.score)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "ObjectiveRecipeInfo(name='{}', score={:.2})",
            self.name, self.score
        )
    }
}
