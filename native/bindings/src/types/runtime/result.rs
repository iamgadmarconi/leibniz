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
    types::{dynamics::trajectory::Trajectory, runtime::context::PyContext},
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
            status: match outcome.status {
                native_core::dynamics::propagation::ManeuverOutcomeStatus::Executed => {
                    "executed".to_string()
                }
                native_core::dynamics::propagation::ManeuverOutcomeStatus::Unresolved => {
                    "unresolved".to_string()
                }
                native_core::dynamics::propagation::ManeuverOutcomeStatus::Skipped => {
                    "skipped".to_string()
                }
            },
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
    pub(crate) fn from_core(
        event: native_core::dynamics::propagation::service::EventOutcome,
    ) -> Self {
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

#[pyclass(name = "CacheStats", from_py_object)]
#[derive(Debug, Clone, Copy)]
pub struct PyCacheStats {
    pub(crate) hits: usize,
    pub(crate) misses: usize,
    pub(crate) evictions: usize,
    pub(crate) entries: usize,
}

#[pymethods]
impl PyCacheStats {
    #[getter]
    fn hits(&self) -> usize {
        self.hits
    }

    #[getter]
    fn misses(&self) -> usize {
        self.misses
    }

    #[getter]
    fn evictions(&self) -> usize {
        self.evictions
    }

    #[getter]
    fn entries(&self) -> usize {
        self.entries
    }

    fn total_lookups(&self) -> usize {
        self.hits + self.misses
    }

    fn hit_rate(&self) -> f64 {
        let total = self.total_lookups();
        if total == 0 {
            0.0
        } else {
            self.hits as f64 / total as f64
        }
    }

    fn miss_rate(&self) -> f64 {
        let total = self.total_lookups();
        if total == 0 {
            0.0
        } else {
            self.misses as f64 / total as f64
        }
    }

    fn is_empty(&self) -> bool {
        self.hits == 0 && self.misses == 0
    }

    // `to_dict` mirrors the Python-facing API name; the borrow is required by
    // the pymethods receiver even though the stats struct is `Copy`.
    #[expect(clippy::wrong_self_convention)]
    pub(crate) fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("hits", self.hits)?;
        d.set_item("misses", self.misses)?;
        d.set_item("evictions", self.evictions)?;
        d.set_item("entries", self.entries)?;
        d.set_item("total_lookups", self.total_lookups())?;
        d.set_item("hit_rate", self.hit_rate())?;
        d.set_item("miss_rate", self.miss_rate())?;
        Ok(d)
    }
}

impl PyCacheStats {
    pub(crate) fn from_core(stats: native_core::dynamics::dynamics::cache::CacheStats) -> Self {
        Self {
            hits: stats.hits,
            misses: stats.misses,
            evictions: stats.evictions,
            entries: stats.entries,
        }
    }
}

#[pyclass(name = "ProviderCacheStats", from_py_object)]
#[derive(Debug, Clone)]
pub struct PyProviderCacheStats {
    pub(crate) sun: Option<PyCacheStats>,
    pub(crate) central_body: Option<PyCacheStats>,
    pub(crate) rotation: Option<PyCacheStats>,
}

#[pymethods]
impl PyProviderCacheStats {
    #[getter]
    fn sun(&self) -> Option<PyCacheStats> {
        self.sun
    }

    #[getter]
    fn central_body(&self) -> Option<PyCacheStats> {
        self.central_body
    }

    #[getter]
    fn rotation(&self) -> Option<PyCacheStats> {
        self.rotation
    }

    pub(crate) fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        if let Some(stats) = self.sun {
            d.set_item("sun", stats.to_dict(py)?)?;
        }
        if let Some(stats) = self.central_body {
            d.set_item("central_body", stats.to_dict(py)?)?;
        }
        if let Some(stats) = self.rotation {
            d.set_item("rotation", stats.to_dict(py)?)?;
        }
        Ok(d)
    }
}

impl PyProviderCacheStats {
    pub(crate) fn from_core(
        stats: native_core::dynamics::dynamics::providers::ProviderCacheStats,
    ) -> Self {
        Self {
            sun: stats.sun.map(PyCacheStats::from_core),
            central_body: stats.central_body.map(PyCacheStats::from_core),
            rotation: stats.rotation.map(PyCacheStats::from_core),
        }
    }
}

#[pyclass(name = "PropagationResponse", from_py_object)]
#[derive(Debug, Clone)]
pub struct PropagationResponse {
    pub(crate) trajectory: Trajectory,
    pub(crate) event: Option<PyEventOutcome>,
    pub(crate) maneuver_report: Option<ManeuverExecutionReport>,
    pub(crate) accel_diagnostics: Option<AccelerationDiagnostics>,
    pub(crate) provider_cache_stats: PyProviderCacheStats,
    pub(crate) egm_cache_stats: PyCacheStats,
}

#[pymethods]
impl PropagationResponse {
    #[getter]
    fn trajectory(&self) -> Trajectory {
        self.trajectory.clone()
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
    fn provider_cache_stats(&self) -> PyProviderCacheStats {
        self.provider_cache_stats.clone()
    }

    #[getter]
    fn egm_cache_stats(&self) -> PyCacheStats {
        self.egm_cache_stats
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        let trajectory = Py::new(py, self.trajectory.clone())?;
        d.set_item("trajectory", trajectory.bind(py).call_method0("to_dict")?)?;
        if let Some(event) = &self.event {
            d.set_item("event", event.to_dict(py)?)?;
        }
        if let Some(report) = &self.maneuver_report {
            d.set_item("maneuver_report", report.to_dict(py)?)?;
        }
        if let Some(diag) = &self.accel_diagnostics {
            d.set_item("accel_diagnostics", diag.to_dict(py)?)?;
        }
        d.set_item(
            "provider_cache_stats",
            self.provider_cache_stats.to_dict(py)?,
        )?;
        d.set_item("egm_cache_stats", self.egm_cache_stats.to_dict(py)?)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        let diag = if self.accel_diagnostics.is_some() {
            "with diagnostics"
        } else {
            "no diagnostics"
        };
        let maneuvers = self
            .maneuver_report
            .as_ref()
            .map(|report| format!(", {} maneuver outcomes", report.outcomes.len()))
            .unwrap_or_default();
        format!(
            "PropagationResponse({} points, {}{})",
            self.trajectory.inner.n_points(),
            diag,
            maneuvers
        )
    }
}

impl PropagationResponse {
    pub(crate) fn from_response(
        resp: native_core::dynamics::propagation::service::PropagationResponse,
    ) -> PyResult<Self> {
        Ok(Self {
            trajectory: Trajectory::from_core(resp.trajectory)?,
            event: resp.event.map(PyEventOutcome::from_core),
            maneuver_report: resp.maneuver_report.map(ManeuverExecutionReport::from_core),
            accel_diagnostics: resp
                .accel_diagnostics
                .map(AccelerationDiagnostics::from_core),
            provider_cache_stats: PyProviderCacheStats::from_core(resp.provider_cache_stats),
            egm_cache_stats: PyCacheStats::from_core(resp.egm_cache_stats),
        })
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

    pub(crate) fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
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
    pub(crate) fn from_core(
        diag: native_core::dynamics::dynamics::perturbations::AccelDiagnostics,
    ) -> Self {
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

#[pyclass(name = "LeibnizErrorInfo", frozen, skip_from_py_object)]
#[derive(Debug, Clone)]
pub struct LeibnizErrorInfo {
    pub(crate) kind: String,
    pub(crate) message: String,
}

#[pymethods]
impl LeibnizErrorInfo {
    #[getter]
    fn kind(&self) -> String {
        self.kind.clone()
    }

    #[getter]
    fn message(&self) -> String {
        self.message.clone()
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("kind", &self.kind)?;
        d.set_item("message", &self.message)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "LeibnizErrorInfo(kind='{}', message='{}')",
            self.kind, self.message
        )
    }

    fn __str__(&self) -> String {
        self.message.clone()
    }
}

impl LeibnizErrorInfo {
    pub(crate) fn from_core(error: native_core::runtime::errors::LeibnizError) -> Self {
        match error {
            native_core::runtime::errors::LeibnizError::Validation(message) => Self {
                kind: "validation".to_string(),
                message,
            },
            native_core::runtime::errors::LeibnizError::Config(message) => Self {
                kind: "config".to_string(),
                message,
            },
            native_core::runtime::errors::LeibnizError::Integration(message) => Self {
                kind: "integration".to_string(),
                message,
            },
            err @ native_core::runtime::errors::LeibnizError::DimensionMismatch { .. } => Self {
                kind: "dimension_mismatch".to_string(),
                message: err.to_string(),
            },
            native_core::runtime::errors::LeibnizError::Runtime(message) => Self {
                kind: "runtime".to_string(),
                message,
            },
            native_core::runtime::errors::LeibnizError::ValueError(message) => Self {
                kind: "value_error".to_string(),
                message,
            },
            native_core::runtime::errors::LeibnizError::External(error) => Self {
                kind: "external".to_string(),
                message: error.to_string(),
            },
        }
    }
}

#[pyclass(name = "BatchItemResult", frozen, skip_from_py_object)]
#[derive(Debug, Clone)]
pub struct BatchItemResult {
    pub(crate) response: Option<PropagationResponse>,
    pub(crate) error: Option<LeibnizErrorInfo>,
}

#[pymethods]
impl BatchItemResult {
    #[getter]
    fn response(&self) -> Option<PropagationResponse> {
        self.response.clone()
    }

    #[getter]
    fn error(&self) -> Option<LeibnizErrorInfo> {
        self.error.clone()
    }

    fn is_ok(&self) -> bool {
        self.response.is_some()
    }

    fn is_err(&self) -> bool {
        self.error.is_some()
    }

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        if let Some(response) = &self.response {
            d.set_item("response", response.to_dict(py)?)?;
        }
        if let Some(error) = &self.error {
            d.set_item("error", error.to_dict(py)?)?;
        } else {
            d.set_item("error", py.None())?;
        }
        Ok(d)
    }

    fn __repr__(&self) -> String {
        match (&self.response, &self.error) {
            (Some(_), None) => "BatchItemResult(ok)".to_string(),
            (None, Some(error)) => {
                format!("BatchItemResult(err={}): {}", error.kind, error.message)
            }
            _ => "BatchItemResult(empty)".to_string(),
        }
    }
}

#[pyclass(name = "BatchPropagationResponse", frozen, skip_from_py_object)]
#[derive(Debug, Clone)]
pub struct BatchPropagationResponse {
    pub(crate) results: Vec<BatchItemResult>,
    pub(crate) wall_time_ms: f64,
    pub(crate) success_count: usize,
    pub(crate) failure_count: usize,
}

#[pymethods]
impl BatchPropagationResponse {
    #[getter]
    fn results(&self) -> Vec<BatchItemResult> {
        self.results.clone()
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
        for item in &self.results {
            results_list.append(item.to_dict(py)?)?;
        }
        let d = PyDict::new(py);
        d.set_item("results", results_list)?;
        d.set_item("wall_time_ms", self.wall_time_ms)?;
        d.set_item("success_count", self.success_count)?;
        d.set_item("failure_count", self.failure_count)?;
        Ok(d)
    }

    fn __repr__(&self) -> String {
        format!(
            "BatchPropagationResponse(success={}, failure={})",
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
