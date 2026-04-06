use numpy::{PyArray1, PyArray2};
use pyo3::{prelude::*, types::PyDict};

use native_core::spice::SpiceBackend;

use crate::bindings::py_arrays::flat_to_pyarray2;
use crate::bindings::py_errors::to_py_err;
use crate::types::trajectory::Trajectory;

#[pyclass(from_py_object)]
#[derive(Debug, Clone)]
pub struct PropagationResult {
    pub(crate) times: Vec<f64>,
    pub(crate) states_flat: Vec<f64>,
    pub(crate) derivatives_flat: Vec<f64>,
    pub(crate) dim: usize,
    pub(crate) accepted_steps: usize,
    pub(crate) rejected_steps: usize,
    pub(crate) event_hit: bool,
    pub(crate) event_time: Option<f64>,
    pub(crate) event_state: Option<Vec<f64>>,
    pub(crate) accel_diagnostics: Option<AccelerationDiagnostics>,
    pub(crate) resolved_maneuver_epochs: Vec<f64>,
    pub(crate) trajectory: Option<Trajectory>,
}

#[pymethods]
impl PropagationResult {
    #[getter]
    fn times<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_vec(py, self.times.clone())
    }

    #[getter]
    fn states<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyArray2<f64>>> {
        let n_pts = self.times.len();
        flat_to_pyarray2(py, self.states_flat.clone(), n_pts, self.dim)
    }

    #[getter]
    fn derivatives<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyArray2<f64>>> {
        let n_pts = self.times.len();
        flat_to_pyarray2(py, self.derivatives_flat.clone(), n_pts, self.dim)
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
    fn dim(&self) -> usize {
        self.dim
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
    fn trajectory(&self) -> Option<Trajectory> {
        self.trajectory.clone()
    }

    /// Escape hatch for JSON serialization in server routes.
    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("times", self.times(py))?;
        d.set_item("states", self.states(py)?)?;
        d.set_item("derivatives", self.derivatives(py)?)?;
        d.set_item("accepted_steps", self.accepted_steps)?;
        d.set_item("rejected_steps", self.rejected_steps)?;
        d.set_item("event_hit", self.event_hit)?;
        d.set_item("event_time", self.event_time)?;
        d.set_item("event_state", self.event_state(py))?;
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
            self.times.len(),
            self.dim
        )
    }
}

impl PropagationResult {
    pub(crate) fn from_response(
        resp: native_core::propagation::service::PropagationResponse,
    ) -> Self {
        let dim = resp.trajectory.dim();
        let accepted_steps = resp.trajectory.metadata().accepted_steps;
        let rejected_steps = resp.trajectory.metadata().rejected_steps;
        let times = resp.trajectory.times().to_vec();
        let states_flat = resp.trajectory.states_flat().to_vec();
        Self {
            dim,
            accepted_steps,
            rejected_steps,
            event_hit: resp.event_hit,
            event_time: resp.event_time,
            event_state: resp.event_state,
            times,
            states_flat,
            derivatives_flat: resp.derivatives_flat,
            accel_diagnostics: resp
                .accel_diagnostics
                .map(AccelerationDiagnostics::from_core),
            resolved_maneuver_epochs: resp.resolved_maneuver_epochs,
            trajectory: Some(Trajectory { inner: resp.trajectory }),
        }
    }

    pub(crate) fn from_integration_result(
        result: native_core::integrators::IntegrationResult,
        accel_diagnostics: Option<native_core::dynamics::perturbations::AccelDiagnostics>,
    ) -> Self {
        Self {
            dim: result.dim,
            accepted_steps: result.accepted_steps,
            rejected_steps: result.rejected_steps,
            event_hit: result.event_hit,
            event_time: result.event_time,
            event_state: result.event_state,
            times: result.times,
            states_flat: result.states_flat,
            derivatives_flat: result.derivatives_flat,
            accel_diagnostics: accel_diagnostics.map(AccelerationDiagnostics::from_core),
            resolved_maneuver_epochs: Vec::new(),
            trajectory: None,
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
    fn derivatives<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyArray2<f64>>> {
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
    fn dim(&self) -> usize {
        self.propagation.dim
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
            self.propagation.times.len(),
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
}

#[pymethods]
impl AccelerationDiagnostics {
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

    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let d = PyDict::new(py);
        d.set_item("units", "model_acceleration_units")?;
        d.set_item("sample_source", "internal_accepted_steps")?;
        d.set_item("term_ids", self.term_ids.clone())?;
        d.set_item("sample_times", self.sample_times(py))?;
        d.set_item("values_flat", self.values_flat(py))?;
        Ok(d)
    }

    /// Rotate all acceleration vectors from `source_frame` to `target_frame`.
    ///
    /// Returns a new `AccelerationDiagnostics` with rotated `values_flat`.
    /// Uses a single SPICE `pxform` call — suited for time-independent
    /// rotations (e.g. J2000 -> ECLIPJ2000).
    fn to_frame(
        &self,
        source_frame: &str,
        target_frame: &str,
        epoch_et: f64,
    ) -> PyResult<AccelerationDiagnostics> {
        let spice = native_core::spice::global_native_spice().map_err(to_py_err)?;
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
        })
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
        }
    }
}
