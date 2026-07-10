//! `#[pyclass]` wrapper for closed-loop AOCS component results.
//!
//! [`PyAdcsResult`] wraps `native_core::adcs::AocsComponentRunResponse` and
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

use std::{ops::Deref, sync::Arc};

use native_core::{
    adcs::{AocsComponentRunResponse, SensorTelemetry, SensorTelemetryData},
    simulation::ComponentOutput,
};
use numpy::{PyArray1, PyArray2};
use pyo3::{
    exceptions::PyValueError,
    prelude::*,
    types::{PyDict, PyList},
};

use crate::support::{json_ops::json_value_to_py_dict, py_arrays::flat_to_pyarray2};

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

/// Shape raw per-sensor measurement channels into the frozen Python list
/// of dicts (one per configured sensor: `id`, `kind`, `times_s`, `valid`
/// NumPy arrays, plus exactly the kind-specific measurement arrays).
///
/// SHARED between `PyAdcsResult::sensors` and `PyRpoResult::sensors` so
/// the RPO chaser's raw sensor telemetry surfaces with the IDENTICAL
/// dict/NumPy shape by construction.
pub(crate) fn sensor_channels_to_pylist<'py>(
    py: Python<'py>,
    sensors: &[SensorTelemetry],
) -> PyResult<Bound<'py, PyList>> {
    let list = PyList::empty(py);
    for sensor in sensors {
        let entry = PyDict::new(py);
        entry.set_item("id", &sensor.id)?;
        entry.set_item("kind", sensor.kind.as_str())?;
        entry.set_item("times_s", PyArray1::from_vec(py, sensor.times_s.clone()))?;
        entry.set_item("valid", PyArray1::from_vec(py, sensor.valid.clone()))?;
        match &sensor.data {
            SensorTelemetryData::Gyro { omega_meas_b_rad_s } => {
                entry.set_item(
                    "omega_meas_b_rad_s",
                    rows_to_pyarray2(py, omega_meas_b_rad_s)?,
                )?;
            }
            SensorTelemetryData::StarTracker { q_meas_bi } => {
                entry.set_item("q_meas_bi", rows_to_pyarray2(py, q_meas_bi)?)?;
            }
            SensorTelemetryData::Magnetometer { b_meas_b_t } => {
                entry.set_item("b_meas_b_t", rows_to_pyarray2(py, b_meas_b_t)?)?;
            }
            SensorTelemetryData::SunSensor { sun_meas_b } => {
                entry.set_item("sun_meas_b", rows_to_pyarray2(py, sun_meas_b)?)?;
            }
            SensorTelemetryData::Orbit {
                r_meas_i_km,
                v_meas_i_km_s,
            } => {
                entry.set_item("r_meas_i_km", rows_to_pyarray2(py, r_meas_i_km)?)?;
                entry.set_item("v_meas_i_km_s", rows_to_pyarray2(py, v_meas_i_km_s)?)?;
            }
        }
        list.append(entry)?;
    }
    Ok(list)
}

/// Closed-loop AOCS component result carried by unified simulation
/// per-spacecraft outputs.
#[pyclass(skip_from_py_object)]
#[derive(Debug, Clone)]
pub struct PyAdcsResult {
    inner: SharedAdcsResponse,
}

#[derive(Debug, Clone)]
struct SharedAdcsResponse(Arc<ComponentOutput>);

impl Deref for SharedAdcsResponse {
    type Target = AocsComponentRunResponse;

    fn deref(&self) -> &Self::Target {
        self.0
            .as_adcs()
            .expect("SharedAdcsResponse must hold an ADCS component output")
    }
}

impl PyAdcsResult {
    /// Share a core component output without cloning its telemetry buffers.
    pub(crate) fn from_component_output(output: Arc<ComponentOutput>) -> Self {
        debug_assert!(output.as_adcs().is_some());
        Self {
            inner: SharedAdcsResponse(output),
        }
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

    /// Commanded TOTAL body-frame magnetorquer dipole per sample, `n x 3`
    /// A*m^2; `None` when absent (no magnetorquers configured).
    #[getter]
    fn mtq_dipole_cmd<'py>(&self, py: Python<'py>) -> PyResult<Option<Bound<'py, PyArray2<f64>>>> {
        optional_rows_to_pyarray2(py, &self.inner.telemetry.mtq_dipole_cmd_b_a_m2)
    }

    /// Raw per-sensor measurement telemetry as a list of dicts, one per
    /// configured sensor: `id`, `kind` (`gyro` / `star_tracker` /
    /// `magnetometer` / `sun_sensor` / `orbit`), `times_s` (due control
    /// ticks, seconds), `valid` (per-row bool; false = the due sample
    /// dropped out and the measurement row repeats the last valid value —
    /// gate on `valid`; for sensors sampling faster than the control tick
    /// each row reflects ONLY the tick-boundary sub-sample, while the
    /// `dropouts` ledger records every sub-sample dropout, so the two can
    /// disagree — reconcile dropout statistics against `dropouts`), plus
    /// the kind-specific measurement arrays:
    /// gyro `omega_meas_b_rad_s` (`n x 3` rad/s), star tracker `q_meas_bi`
    /// (`n x 4` scalar-first Hamilton), magnetometer `b_meas_b_t`
    /// (`n x 3` tesla), sun sensor `sun_meas_b` (`n x 3` unit body
    /// direction), orbit `r_meas_i_km` / `v_meas_i_km_s` (`n x 3` km,
    /// km/s). Empty list = no sensors configured.
    #[getter]
    fn sensors<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyList>> {
        sensor_channels_to_pylist(py, &self.inner.sensors)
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

    /// Attitude-only terminal convenience block, the suffix of the canonical
    /// flat layout: `[q(4), omega(3), h_wheels(N), delta_gimbals(M)]`
    /// (scalar-first Hamilton, body-to-inertial; rad/s; N*m*s; rad).
    ///
    /// K6 (frozen convention 7): renamed from `final_state` when the
    /// translational r/v (and mass) prefix was deleted, so stale
    /// `final_state[:3]`-as-position readers break loudly instead of
    /// silently reading quaternion components; authoritative absolute state
    /// lives on `SpacecraftSimulationResult.object_state_samples`.
    #[getter]
    fn final_attitude(&self) -> Vec<f64> {
        self.inner.final_attitude_flat.clone()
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

    /// Attitude-mode transitions including the commanded quaternions on both
    /// sides of the transition.
    #[getter]
    fn mode_transitions<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyList>> {
        let list = PyList::empty(py);
        for record in &self.inner.telemetry.mode_transitions {
            let entry = PyDict::new(py);
            entry.set_item("time_s", record.time_s)?;
            entry.set_item("from_mode", &record.from_mode)?;
            entry.set_item("to_mode", &record.to_mode)?;
            entry.set_item("q_from_bi", record.q_from_bi)?;
            entry.set_item("q_to_bi", record.q_to_bi)?;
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

    /// Estimator measurement-update diagnostics, including innovations,
    /// innovation covariance diagonals, NIS, and gate outcomes.
    #[getter]
    fn estimator_updates<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyList>> {
        let list = PyList::empty(py);
        for record in &self.inner.nav.update_records {
            let entry = PyDict::new(py);
            entry.set_item("t_s", record.t_s)?;
            entry.set_item("sensor", &record.sensor)?;
            entry.set_item("innovation", &record.innovation)?;
            entry.set_item("s_diag", &record.s_diag)?;
            entry.set_item("nis", record.nis)?;
            entry.set_item("accepted", record.accepted)?;
            list.append(entry)?;
        }
        Ok(list)
    }

    /// Canonical component payload. This is the same serialized view used by
    /// CLI JSON and `SimulationRun.to_dict`.
    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let value = leibniz_config::output::adcs::adcs_response_value(&self.inner)
            .map_err(|error| PyValueError::new_err(error.to_string()))?;
        json_value_to_py_dict(py, &value)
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
