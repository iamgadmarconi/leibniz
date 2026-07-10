//! Python-facing DTOs for propagation and maneuver-execution results.
//!
//! Wraps the responses returned by the propagation and maneuver services:
//! single- and batch-propagation responses, per-event outcomes, acceleration
//! diagnostics, cache statistics, and structured error info. These payloads
//! carry ndarray state histories plus scalar metadata back to Python via
//! getters and `to_dict`.

use numpy::{IntoPyArray, PyArray1, PyArray2, ndarray::Array3};
use pyo3::{
    prelude::*,
    types::{PyDict, PyList},
};

use crate::{
    support::{py_arrays::flat_to_pyarray2, py_errors::to_py_err},
    types::runtime::context::PyContext,
};

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct ManeuverOutcome {
    pub(crate) command_index: usize,
    pub(crate) kind: String,
    pub(crate) status: String,
    pub(crate) scheduled_epoch_et: Option<f64>,
    pub(crate) executed_epoch_et: Option<f64>,
    pub(crate) completed_epoch_et: Option<f64>,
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
    fn completed_epoch_et(&self) -> Option<f64> {
        self.completed_epoch_et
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

    pub(crate) fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("command_index", self.command_index)?;
        d.set_item("kind", self.kind.clone())?;
        d.set_item("status", self.status.clone())?;
        d.set_item("scheduled_epoch_et", self.scheduled_epoch_et)?;
        d.set_item("executed_epoch_et", self.executed_epoch_et)?;
        d.set_item("completed_epoch_et", self.completed_epoch_et)?;
        d.set_item("mass_delta_kg", self.mass_delta_kg)?;
        d.set_item("message", self.message.clone())?;
        if self.delta_v_mps.is_some() {
            d.set_item("delta_v_mps", self.delta_v_mps(py))?;
        }
        Ok(d)
    }
}

impl ManeuverOutcome {
    fn from_core(outcome: native_core::dynamics::propagation::ManeuverOutcome) -> Self {
        Self {
            command_index: outcome.command_index,
            kind: match outcome.kind {
                native_core::dynamics::propagation::ManeuverOutcomeKind::Impulsive => {
                    "impulsive".to_string()
                }
                native_core::dynamics::propagation::ManeuverOutcomeKind::Finite => {
                    "finite".to_string()
                }
            },
            status: outcome.status.wire_tag().to_string(),
            scheduled_epoch_et: outcome.scheduled_epoch_et,
            executed_epoch_et: outcome.executed_epoch_et,
            completed_epoch_et: outcome.completed_epoch_et,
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
    pub(crate) executed_delta_v_mps: f64,
    pub(crate) unresolved_command_count: usize,
}

#[pymethods]
impl ManeuverExecutionReport {
    #[getter]
    fn outcomes(&self) -> Vec<ManeuverOutcome> {
        self.outcomes.clone()
    }

    #[getter]
    fn executed_delta_v_mps(&self) -> f64 {
        self.executed_delta_v_mps
    }

    #[getter]
    fn unresolved_command_count(&self) -> usize {
        self.unresolved_command_count
    }

    pub(crate) fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        let outcomes = PyList::empty(py);
        for outcome in &self.outcomes {
            let outcome = Py::new(py, outcome.clone())?;
            outcomes.append(outcome.bind(py).call_method0("to_dict")?)?;
        }
        d.set_item("outcomes", outcomes)?;
        d.set_item("executed_delta_v_mps", self.executed_delta_v_mps)?;
        d.set_item("unresolved_command_count", self.unresolved_command_count)?;
        Ok(d)
    }
}

impl ManeuverExecutionReport {
    pub(crate) fn from_core(
        report: native_core::dynamics::propagation::ManeuverExecutionReport,
    ) -> Self {
        Self {
            outcomes: report
                .outcomes
                .into_iter()
                .map(ManeuverOutcome::from_core)
                .collect(),
            executed_delta_v_mps: report.executed_delta_v_mps,
            unresolved_command_count: report.unresolved_command_count,
        }
    }
}

#[pyclass(name = "EventOutcome", from_py_object)]
#[derive(Debug, Clone)]
pub struct PyEventOutcome {
    pub(crate) time: f64,
    pub(crate) state: Vec<f64>,
    pub(crate) edge: String,
    pub(crate) value: f64,
}

#[pymethods]
impl PyEventOutcome {
    #[getter]
    fn time(&self) -> f64 {
        self.time
    }

    #[getter]
    fn state<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_vec(py, self.state.clone())
    }

    #[getter]
    fn edge(&self) -> String {
        self.edge.clone()
    }

    #[getter]
    fn value(&self) -> f64 {
        self.value
    }

    pub(crate) fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("time", self.time)?;
        d.set_item("state", self.state(py))?;
        d.set_item("edge", self.edge.clone())?;
        d.set_item("value", self.value)?;
        Ok(d)
    }
}

impl PyEventOutcome {
    pub(crate) fn from_core(event: native_core::dynamics::propagation::EventOutcome) -> Self {
        Self {
            time: event.time,
            state: event.state,
            edge: match event.edge {
                native_core::dynamics::events::EventEdge::Rising => "rising".to_string(),
                native_core::dynamics::events::EventEdge::Falling => "falling".to_string(),
                native_core::dynamics::events::EventEdge::AtSurface => "at_surface".to_string(),
            },
            value: event.value,
        }
    }
}

fn vector_diagnostic_shape(
    sample_times: &[f64],
    term_ids: &[String],
    values_flat: &[f64],
) -> PyResult<(usize, usize)> {
    let n_samples = sample_times.len();
    let n_terms = term_ids.len();
    let expected = n_samples
        .checked_mul(n_terms)
        .and_then(|count| count.checked_mul(3))
        .ok_or_else(|| {
            pyo3::exceptions::PyValueError::new_err(
                "diagnostic output dimensions overflow n_samples * n_terms * 3",
            )
        })?;
    if values_flat.len() != expected {
        return Err(pyo3::exceptions::PyValueError::new_err(format!(
            "values_flat length {} does not match n_samples ({n_samples}) * n_terms ({n_terms}) * 3 = {expected}",
            values_flat.len(),
        )));
    }
    Ok((n_samples, n_terms))
}

fn vector_diagnostic_values_3d<'py>(
    py: Python<'py>,
    sample_times: &[f64],
    term_ids: &[String],
    values_flat: &[f64],
) -> PyResult<Bound<'py, pyo3::PyAny>> {
    let (n_samples, n_terms) = vector_diagnostic_shape(sample_times, term_ids, values_flat)?;
    let array = Array3::from_shape_vec((n_samples, n_terms, 3), values_flat.to_vec())
        .map_err(|error| pyo3::exceptions::PyValueError::new_err(error.to_string()))?;
    Ok(array.into_pyarray(py).into_any())
}

fn vector_diagnostic_term_values<'py>(
    py: Python<'py>,
    sample_times: &[f64],
    term_ids: &[String],
    values_flat: &[f64],
    term_id: &str,
) -> PyResult<Bound<'py, PyArray2<f64>>> {
    let (n_samples, n_terms) = vector_diagnostic_shape(sample_times, term_ids, values_flat)?;
    let term_index = term_ids
        .iter()
        .position(|candidate| candidate == term_id)
        .ok_or_else(|| {
            pyo3::exceptions::PyValueError::new_err(format!(
                "unknown term_id '{term_id}', available: {term_ids:?}"
            ))
        })?;
    let mut output = Vec::with_capacity(n_samples * 3);
    for sample_index in 0..n_samples {
        let base = sample_index * n_terms * 3 + term_index * 3;
        output.extend_from_slice(&values_flat[base..base + 3]);
    }
    flat_to_pyarray2(py, output, n_samples, 3)
}

fn vector_diagnostic_values_by_term<'py>(
    py: Python<'py>,
    sample_times: &[f64],
    term_ids: &[String],
    values_flat: &[f64],
) -> PyResult<Bound<'py, PyDict>> {
    let (n_samples, n_terms) = vector_diagnostic_shape(sample_times, term_ids, values_flat)?;
    let output = PyDict::new(py);
    for (term_index, term_id) in term_ids.iter().enumerate() {
        let mut values = Vec::with_capacity(n_samples * 3);
        for sample_index in 0..n_samples {
            let base = sample_index * n_terms * 3 + term_index * 3;
            values.extend_from_slice(&values_flat[base..base + 3]);
        }
        output.set_item(term_id, flat_to_pyarray2(py, values, n_samples, 3)?)?;
    }
    Ok(output)
}

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct AccelerationDiagnostics {
    pub(crate) term_ids: Vec<String>,
    pub(crate) sample_times: Vec<f64>,
    pub(crate) values_flat: Vec<f64>,
    pub(crate) density_provenance: Vec<Option<String>>,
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
    #[getter]
    fn density_provenance(&self) -> Vec<Option<String>> {
        self.density_provenance.clone()
    }

    pub(crate) fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("units", "model_acceleration_units")?;
        d.set_item("sample_source", "propagation_output_samples")?;
        d.set_item("term_ids", self.term_ids.clone())?;
        d.set_item("sample_times", self.sample_times(py))?;
        d.set_item("values_flat", self.values_flat(py))?;
        d.set_item("density_provenance", self.density_provenance.clone())?;
        d.set_item("frame", self.frame.clone())?;
        Ok(d)
    }

    /// Return a copy with the frame label set.
    fn with_frame(&self, frame: &str) -> Self {
        AccelerationDiagnostics {
            term_ids: self.term_ids.clone(),
            sample_times: self.sample_times.clone(),
            values_flat: self.values_flat.clone(),
            density_provenance: self.density_provenance.clone(),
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
        let context = ctx.get();
        let spice = context.spice();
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
            density_provenance: self.density_provenance.clone(),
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
        vector_diagnostic_values_3d(py, &self.sample_times, &self.term_ids, &self.values_flat)
    }

    /// Extract a single term's acceleration vectors as ``(n_samples, 3)``.
    #[pyo3(signature = (term_id))]
    fn term_values<'py>(
        &self,
        py: Python<'py>,
        term_id: &str,
    ) -> PyResult<Bound<'py, PyArray2<f64>>> {
        vector_diagnostic_term_values(
            py,
            &self.sample_times,
            &self.term_ids,
            &self.values_flat,
            term_id,
        )
    }

    /// Return per-term acceleration vectors as ``{term_id: ndarray(n_samples, 3)}``.
    fn values_by_term<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        vector_diagnostic_values_by_term(py, &self.sample_times, &self.term_ids, &self.values_flat)
    }

    fn __repr__(&self) -> String {
        format!("AccelerationDiagnostics(terms={})", self.term_ids.len())
    }
}

impl AccelerationDiagnostics {
    pub(crate) fn from_core(
        diag: native_core::dynamics::dynamics::perturbations::AccelDiagnostics,
    ) -> Self {
        Self::from_core_in_frame(diag, None)
    }

    pub(crate) fn from_core_in_frame(
        diag: native_core::dynamics::dynamics::perturbations::AccelDiagnostics,
        frame: Option<String>,
    ) -> Self {
        let (sample_times, term_ids, values_flat, density_provenance) = diag.into_parts();
        Self {
            term_ids,
            sample_times,
            values_flat,
            density_provenance: density_provenance
                .into_iter()
                .map(|provenance| provenance.map(|value| value.to_string()))
                .collect(),
            frame,
        }
    }
}

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct RigidBodyTorqueDiagnostics {
    pub(crate) term_ids: Vec<String>,
    pub(crate) sample_times: Vec<f64>,
    pub(crate) values_flat: Vec<f64>,
    pub(crate) density_provenance: Vec<Option<String>>,
}

#[pymethods]
impl RigidBodyTorqueDiagnostics {
    #[getter]
    fn term_ids(&self) -> Vec<String> {
        self.term_ids.clone()
    }

    #[getter]
    fn sample_times<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_vec(py, self.sample_times.clone())
    }

    #[getter]
    fn values_flat<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_vec(py, self.values_flat.clone())
    }

    #[getter]
    fn density_provenance(&self) -> Vec<Option<String>> {
        self.density_provenance.clone()
    }

    #[getter]
    fn n_samples(&self) -> usize {
        self.sample_times.len()
    }

    #[getter]
    fn n_terms(&self) -> usize {
        self.term_ids.len()
    }

    fn values_3d<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, pyo3::PyAny>> {
        vector_diagnostic_values_3d(py, &self.sample_times, &self.term_ids, &self.values_flat)
    }

    #[pyo3(signature = (term_id))]
    fn term_values<'py>(
        &self,
        py: Python<'py>,
        term_id: &str,
    ) -> PyResult<Bound<'py, PyArray2<f64>>> {
        vector_diagnostic_term_values(
            py,
            &self.sample_times,
            &self.term_ids,
            &self.values_flat,
            term_id,
        )
    }

    fn values_by_term<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        vector_diagnostic_values_by_term(py, &self.sample_times, &self.term_ids, &self.values_flat)
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let output = PyDict::new(py);
        output.set_item("units", "N*m_body")?;
        output.set_item("sample_source", "propagation_output_samples")?;
        output.set_item("term_ids", self.term_ids.clone())?;
        output.set_item("sample_times", self.sample_times(py))?;
        output.set_item("values_flat", self.values_flat(py))?;
        output.set_item("density_provenance", self.density_provenance.clone())?;
        Ok(output)
    }

    fn __repr__(&self) -> String {
        format!("RigidBodyTorqueDiagnostics(terms={})", self.term_ids.len())
    }
}

impl RigidBodyTorqueDiagnostics {
    pub(crate) fn from_core(
        diagnostics: native_core::dynamics::attitude::torques::TorqueDiagnostics,
    ) -> Self {
        let (sample_times, term_ids, values_flat, density_provenance) = diagnostics.into_parts();
        Self {
            term_ids,
            sample_times,
            values_flat,
            density_provenance: density_provenance
                .into_iter()
                .map(|provenance| provenance.map(|value| value.to_string()))
                .collect(),
        }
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
    pub(crate) fn from_core(
        r: native_core::dynamics::trajectory::TrajectoryQuantities,
        n: usize,
    ) -> Self {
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

#[cfg(test)]
mod tests {
    use native_core::dynamics::propagation::{
        ManeuverOutcome as CoreManeuverOutcome, ManeuverOutcomeKind, ManeuverOutcomeStatus,
    };

    use super::ManeuverOutcome;

    #[test]
    fn maneuver_status_binding_reuses_canonical_wire_tag() {
        for status in [
            ManeuverOutcomeStatus::Executed,
            ManeuverOutcomeStatus::Incomplete,
            ManeuverOutcomeStatus::Unresolved,
            ManeuverOutcomeStatus::Skipped,
        ] {
            let outcome = ManeuverOutcome::from_core(CoreManeuverOutcome {
                command_index: 0,
                kind: ManeuverOutcomeKind::Finite,
                status,
                scheduled_epoch_et: Some(0.0),
                executed_epoch_et: None,
                completed_epoch_et: None,
                delta_v_mps: None,
                mass_delta_kg: None,
                message: None,
            });
            assert_eq!(outcome.status, status.wire_tag());
        }
    }
}
