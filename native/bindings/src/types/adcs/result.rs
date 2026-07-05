//! `#[pyclass]` wrapper for closed-loop AOCS simulation results.
//!
//! [`PyAdcsResult`] wraps `native_core::adcs::AocsSimulationResponse` and
//! exposes the frozen SoA telemetry (`analysis/adcs`), navigation telemetry
//! (`adcs/simulation/nav_telemetry.rs`), and event records to Python.
//! Array getters allocate NumPy arrays on access; optional channels follow
//! the FROZEN empty-equals-absent convention — an empty underlying `Vec`
//! surfaces as Python `None`, never a zero-length array. Per-wheel
//! channels reshape the sample-major flat vectors
//! (`[sample * wheel_count + wheel]`) into `n x wheel_count` matrices.
//! Event getters return Python lists of plain dicts.
//!
//! FROZEN conventions: scalar-first Hamilton quaternion `[qw, qx, qy, qz]`,
//! body-to-inertial; rotational SI units (rad, rad/s, N*m, N*m*s).

use native_core::adcs::AocsSimulationResponse;
use numpy::{PyArray1, PyArray2};
use pyo3::{
    exceptions::PyValueError,
    prelude::*,
    types::{PyDict, PyList},
};

use crate::{support::py_arrays::flat_to_pyarray2, types::runtime::result::LeibnizErrorInfo};

/// Reshape a sample-major flat per-wheel channel into one row per sample
/// (`cols = wheel_count` entries each). Returns `None` when `cols` is zero
/// or the flat length is not an exact multiple of `cols`.
pub(crate) fn reshape_sample_major(flat: &[f64], cols: usize) -> Option<Vec<Vec<f64>>> {
    if cols == 0 || !flat.len().is_multiple_of(cols) {
        return None;
    }
    Some(flat.chunks_exact(cols).map(<[f64]>::to_vec).collect())
}

/// Allocate an `n x N` NumPy array from fixed-width sample rows.
fn rows_to_pyarray2<'py, const N: usize>(
    py: Python<'py>,
    rows: &[[f64; N]],
) -> PyResult<Bound<'py, PyArray2<f64>>> {
    let flat: Vec<f64> = rows.iter().flat_map(|row| row.iter().copied()).collect();
    flat_to_pyarray2(py, flat, rows.len(), N)
}

/// Optional-channel variant of [`rows_to_pyarray2`]: empty equals absent
/// (the frozen convention), so an empty channel returns `None`.
fn optional_rows_to_pyarray2<'py, const N: usize>(
    py: Python<'py>,
    rows: &[[f64; N]],
) -> PyResult<Option<Bound<'py, PyArray2<f64>>>> {
    if rows.is_empty() {
        Ok(None)
    } else {
        rows_to_pyarray2(py, rows).map(Some)
    }
}

/// Reshape an optional sample-major flat per-wheel channel into an
/// `n x wheel_count` NumPy array (`None` when the channel is absent).
fn wheel_channel<'py>(
    py: Python<'py>,
    name: &str,
    flat: &[f64],
    wheel_count: usize,
) -> PyResult<Option<Bound<'py, PyArray2<f64>>>> {
    if flat.is_empty() {
        return Ok(None);
    }
    let rows = reshape_sample_major(flat, wheel_count).ok_or_else(|| {
        PyValueError::new_err(format!(
            "{name}: flat length {} is not a whole number of samples for \
             wheel_count {wheel_count}",
            flat.len(),
        ))
    })?;
    PyArray2::from_vec2(py, &rows)
        .map(Some)
        .map_err(|err| PyValueError::new_err(err.to_string()))
}

/// Closed-loop AOCS simulation result (returned by `simulate_adcs`;
/// `simulate_adcs_batch` carries one on each successful
/// [`PyAdcsBatchItem`]).
#[pyclass(skip_from_py_object)]
#[derive(Debug, Clone)]
pub struct PyAdcsResult {
    pub(crate) inner: AocsSimulationResponse,
}

impl PyAdcsResult {
    /// Wrap a core simulation response.
    pub(crate) fn from_response(inner: AocsSimulationResponse) -> Self {
        Self { inner }
    }
}

#[pymethods]
impl PyAdcsResult {
    /// Telemetry sample times, seconds (`n` entries: one per control tick
    /// plus the terminal sample).
    #[getter]
    fn times_s<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_vec(py, self.inner.telemetry.times_s.clone())
    }

    /// True body-to-inertial attitude per sample, `n x 4` scalar-first
    /// Hamilton.
    #[getter]
    fn q_true<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyArray2<f64>>> {
        rows_to_pyarray2(py, &self.inner.telemetry.q_true_bi)
    }

    /// Reference (commanded) attitude per sample, `n x 4` scalar-first
    /// Hamilton.
    #[getter]
    fn q_ref<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyArray2<f64>>> {
        rows_to_pyarray2(py, &self.inner.telemetry.q_ref_bi)
    }

    /// True body angular rate per sample, `n x 3` rad/s.
    #[getter]
    fn omega_true<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyArray2<f64>>> {
        rows_to_pyarray2(py, &self.inner.telemetry.omega_true_b_rad_s)
    }

    /// Reference body angular rate per sample, `n x 3` rad/s; `None` when
    /// absent.
    #[getter]
    fn omega_ref<'py>(&self, py: Python<'py>) -> PyResult<Option<Bound<'py, PyArray2<f64>>>> {
        optional_rows_to_pyarray2(py, &self.inner.telemetry.omega_ref_b_rad_s)
    }

    /// Commanded body control torque per sample, `n x 3` N*m; `None` when
    /// absent.
    #[getter]
    fn torque_cmd<'py>(&self, py: Python<'py>) -> PyResult<Option<Bound<'py, PyArray2<f64>>>> {
        optional_rows_to_pyarray2(py, &self.inner.telemetry.torque_cmd_b_nm)
    }

    /// Achieved body control torque per sample, `n x 3` N*m; `None` when
    /// absent.
    #[getter]
    fn torque_achieved<'py>(&self, py: Python<'py>) -> PyResult<Option<Bound<'py, PyArray2<f64>>>> {
        optional_rows_to_pyarray2(py, &self.inner.telemetry.torque_achieved_b_nm)
    }

    /// Per-wheel momentum, `n x wheel_count` N*m*s (reshaped from the
    /// sample-major flat channel); `None` when absent.
    #[getter]
    fn wheel_momentum<'py>(&self, py: Python<'py>) -> PyResult<Option<Bound<'py, PyArray2<f64>>>> {
        wheel_channel(
            py,
            "wheel_momentum",
            &self.inner.telemetry.wheel_momentum_nms,
            self.inner.telemetry.wheel_count,
        )
    }

    /// Per-wheel torque, `n x wheel_count` N*m (reshaped from the
    /// sample-major flat channel); `None` when absent.
    #[getter]
    fn wheel_torque<'py>(&self, py: Python<'py>) -> PyResult<Option<Bound<'py, PyArray2<f64>>>> {
        wheel_channel(
            py,
            "wheel_torque",
            &self.inner.telemetry.wheel_torque_nm,
            self.inner.telemetry.wheel_count,
        )
    }

    /// Number of reaction wheels (columns of the per-wheel matrices).
    #[getter]
    fn wheel_count(&self) -> usize {
        self.inner.telemetry.wheel_count
    }

    /// Final truth state in the canonical flat layout order
    /// `[r(3), v(3)] [m] [q(4), omega(3)] [h_wheels(N)] [delta_gimbals(M)]`
    /// (attitude-only layouts drop the translational and mass blocks).
    #[getter]
    fn final_state(&self) -> Vec<f64> {
        self.inner.final_state_flat.clone()
    }

    /// Final simulation time, seconds.
    #[getter]
    fn t_final_s(&self) -> f64 {
        self.inner.t_final_s
    }

    /// Master determinism seed the run used.
    #[getter]
    fn seed(&self) -> u64 {
        self.inner.seed
    }

    /// Navigation telemetry tick times, seconds (`m` entries: one per
    /// control tick, no terminal row).
    #[getter]
    fn nav_times_s<'py>(&self, py: Python<'py>) -> Bound<'py, PyArray1<f64>> {
        PyArray1::from_vec(py, self.inner.nav.times_s.clone())
    }

    /// Estimated body-to-inertial attitude per tick, `m x 4` scalar-first
    /// Hamilton.
    #[getter]
    fn q_est<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyArray2<f64>>> {
        rows_to_pyarray2(py, &self.inner.nav.q_est_bi)
    }

    /// Estimated body angular rate per tick, `m x 3` rad/s.
    #[getter]
    fn omega_est<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyArray2<f64>>> {
        rows_to_pyarray2(py, &self.inner.nav.omega_est_b_rad_s)
    }

    /// Estimated gyro bias per tick, `m x 3` rad/s; `None` when the
    /// estimator carries no covariance (empty-equals-absent).
    #[getter]
    fn bias_est<'py>(&self, py: Python<'py>) -> PyResult<Option<Bound<'py, PyArray2<f64>>>> {
        optional_rows_to_pyarray2(py, &self.inner.nav.bias_est_rad_s)
    }

    /// Error-state covariance diagonal per tick, `m x 6` (attitude xyz
    /// then gyro-bias xyz); `None` when the estimator carries no
    /// covariance (empty-equals-absent).
    #[getter]
    fn cov_diag<'py>(&self, py: Python<'py>) -> PyResult<Option<Bound<'py, PyArray2<f64>>>> {
        optional_rows_to_pyarray2(py, &self.inner.nav.cov_diag)
    }

    /// True attitude error (rotation vector, estimate vs truth) per tick,
    /// `m x 3` rad; `None` when the estimator carries no covariance (the
    /// channel is part of the covariance family: empty-equals-absent).
    #[getter]
    fn attitude_err<'py>(&self, py: Python<'py>) -> PyResult<Option<Bound<'py, PyArray2<f64>>>> {
        optional_rows_to_pyarray2(py, &self.inner.nav.attitude_err_rad)
    }

    /// Normalized estimation error squared per tick (`m` entries); `None`
    /// when the estimator carries no covariance (empty-equals-absent).
    #[getter]
    fn nees<'py>(&self, py: Python<'py>) -> Option<Bound<'py, PyArray1<f64>>> {
        if self.inner.nav.nees.is_empty() {
            None
        } else {
            Some(PyArray1::from_vec(py, self.inner.nav.nees.clone()))
        }
    }

    /// Attitude-mode transitions as a list of dicts with keys `time_s`,
    /// `from_mode`, `to_mode`.
    #[getter]
    fn mode_transitions<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyList>> {
        let list = PyList::empty(py);
        for record in &self.inner.telemetry.mode_transitions {
            let entry = PyDict::new(py);
            entry.set_item("time_s", record.time_s)?;
            entry.set_item("from_mode", &record.from_mode)?;
            entry.set_item("to_mode", &record.to_mode)?;
            list.append(entry)?;
        }
        Ok(list)
    }

    /// Momentum desaturation events as a list of dicts with keys
    /// `start_time_s`, `end_time_s`, `delta_momentum_nms`.
    #[getter]
    fn desat_events<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyList>> {
        let list = PyList::empty(py);
        for record in &self.inner.telemetry.desat_events {
            let entry = PyDict::new(py);
            entry.set_item("start_time_s", record.start_time_s)?;
            entry.set_item("end_time_s", record.end_time_s)?;
            entry.set_item("delta_momentum_nms", record.delta_momentum_nms)?;
            list.append(entry)?;
        }
        Ok(list)
    }

    /// Sensor dropouts as a list of dicts mirroring the core
    /// `SensorDropoutRecord` fields: `t_s`, `sensor`.
    #[getter]
    fn dropouts<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyList>> {
        let list = PyList::empty(py);
        for record in &self.inner.nav.dropouts {
            let entry = PyDict::new(py);
            entry.set_item("t_s", record.t_s)?;
            entry.set_item("sensor", &record.sensor)?;
            list.append(entry)?;
        }
        Ok(list)
    }

    /// The full result payload as one dict. Array channels keep the same
    /// NumPy representation as the individual getters.
    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let out = PyDict::new(py);
        out.set_item("times_s", self.times_s(py))?;
        out.set_item("q_true", self.q_true(py)?)?;
        out.set_item("q_ref", self.q_ref(py)?)?;
        out.set_item("omega_true", self.omega_true(py)?)?;
        out.set_item("omega_ref", self.omega_ref(py)?)?;
        out.set_item("torque_cmd", self.torque_cmd(py)?)?;
        out.set_item("torque_achieved", self.torque_achieved(py)?)?;
        out.set_item("wheel_momentum", self.wheel_momentum(py)?)?;
        out.set_item("wheel_torque", self.wheel_torque(py)?)?;
        out.set_item("wheel_count", self.wheel_count())?;
        out.set_item("final_state", self.final_state())?;
        out.set_item("t_final_s", self.t_final_s())?;
        out.set_item("seed", self.seed())?;
        out.set_item("nav_times_s", self.nav_times_s(py))?;
        out.set_item("q_est", self.q_est(py)?)?;
        out.set_item("omega_est", self.omega_est(py)?)?;
        out.set_item("bias_est", self.bias_est(py)?)?;
        out.set_item("cov_diag", self.cov_diag(py)?)?;
        out.set_item("attitude_err", self.attitude_err(py)?)?;
        out.set_item("nees", self.nees(py))?;
        out.set_item("mode_transitions", self.mode_transitions(py)?)?;
        out.set_item("desat_events", self.desat_events(py)?)?;
        out.set_item("dropouts", self.dropouts(py)?)?;
        Ok(out)
    }
}

/// One item of a `simulate_adcs_batch` sweep: exactly one of `result`
/// (the completed simulation) or `error` (the captured per-item failure)
/// is set.
///
/// Mirrors the frozen `BatchPropagationService` binding precedent
/// (`types/runtime/result.rs::BatchItemResult`): the core batch captures
/// per-item failures in a per-item result enum, never propagating them
/// across items, so the binding must surface per-item response/error
/// records instead of raising — one bad seed in a Monte Carlo sweep must
/// never discard the other completed results.
#[pyclass(frozen, skip_from_py_object)]
#[derive(Debug, Clone)]
pub struct PyAdcsBatchItem {
    pub(crate) result: Option<PyAdcsResult>,
    pub(crate) error: Option<LeibnizErrorInfo>,
}

#[pymethods]
impl PyAdcsBatchItem {
    /// The completed simulation result; `None` when the item failed.
    #[getter]
    fn result(&self) -> Option<PyAdcsResult> {
        self.result.clone()
    }

    /// The captured per-item failure (kind + message); `None` on success.
    #[getter]
    fn error(&self) -> Option<LeibnizErrorInfo> {
        self.error.clone()
    }

    fn is_ok(&self) -> bool {
        self.result.is_some()
    }

    fn is_err(&self) -> bool {
        self.error.is_some()
    }

    fn __repr__(&self) -> String {
        match (&self.result, &self.error) {
            (Some(_), None) => "PyAdcsBatchItem(ok)".to_string(),
            (None, Some(error)) => {
                format!("PyAdcsBatchItem(err={}): {}", error.kind, error.message)
            }
            _ => "PyAdcsBatchItem(empty)".to_string(),
        }
    }
}

impl PyAdcsBatchItem {
    /// Wrap one core batch item result.
    pub(crate) fn from_core(item: native_core::adcs::AdcsBatchItemResult) -> Self {
        match item {
            native_core::adcs::AdcsBatchItemResult::Ok(response) => Self {
                result: Some(PyAdcsResult::from_response(response)),
                error: None,
            },
            native_core::adcs::AdcsBatchItemResult::Err(error) => Self {
                result: None,
                error: Some(LeibnizErrorInfo::from_core(error)),
            },
        }
    }
}

#[cfg(test)]
mod tests {
    use super::reshape_sample_major;

    #[test]
    fn wheel_flat_reshapes_sample_major_rows_exactly() {
        // 2 samples, 3 wheels: flat [1..6] reshapes to [1,2,3] and [4,5,6].
        let rows = reshape_sample_major(&[1.0, 2.0, 3.0, 4.0, 5.0, 6.0], 3)
            .expect("a whole number of samples reshapes");
        assert_eq!(rows, vec![vec![1.0, 2.0, 3.0], vec![4.0, 5.0, 6.0]]);
    }

    #[test]
    fn wheel_flat_reshape_rejects_ragged_and_zero_column_inputs() {
        assert!(
            reshape_sample_major(&[1.0, 2.0, 3.0, 4.0], 3).is_none(),
            "a ragged flat length must be rejected",
        );
        assert!(
            reshape_sample_major(&[1.0], 0).is_none(),
            "zero columns must be rejected",
        );
        assert_eq!(
            reshape_sample_major(&[], 3),
            Some(Vec::new()),
            "an empty flat channel reshapes to zero rows",
        );
    }
}
