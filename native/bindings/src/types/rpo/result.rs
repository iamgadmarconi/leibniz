//! `#[pyclass]` wrapper for closed-loop RPO component-run results (M9, owned
//! by the rpo-python-facade package).
//!
//! [`PyRpoResult`] wraps `native_core::dynamics::rpo::RpoComponentRunResponse`
//! and exposes the frozen RPO relative-motion telemetry, the embedded
//! chaser FSW attitude channels, the executed-burn ledger, and the phase
//! transitions to Python. Getters return plain Python lists (floats,
//! nested lists, ints) — the NumPy conversion lives in the Python facade
//! (`python/src/leibniz/api/mission/rpo.py`), mirroring the house rule
//! that array policy stays out of the binding for this surface. ONE
//! deliberate exception: `sensors` reuses the shared ADCS builder
//! (`types/adcs/result.rs::sensor_channels_to_pylist`, dicts of NumPy
//! arrays) so the RPO chaser's raw sensor telemetry is byte-for-byte the
//! same shape as `PyAdcsResult.sensors`.
//!
//! FROZEN conventions: scalar-first Hamilton quaternion `[qw, qx, qy, qz]`,
//! body-to-inertial; translational km, km/s; rotational SI; target LVLH
//! relative order `[x, y, z, vx, vy, vz]`.
//!
//! K6 DECIDED (frozen, do not re-litigate): the LVLH relative-state series
//! (`position_lvlh_km`, `velocity_lvlh_km_s`) are KEPT as derived nav
//! telemetry — relative navigation products derived from truth for
//! analysis, not an authoritative state channel. Authoritative absolute
//! state lives only on the kernel `SimulationRun` trace surface.

use native_core::dynamics::rpo::{
    BurnKind, BurnRecord, ExitReason, PhaseTransitionRecord, RpoComponentRunResponse, RpoRunOutcome,
};
use pyo3::{
    prelude::*,
    types::{PyDict, PyList},
};

use crate::types::adcs::result::sensor_channels_to_pylist;

/// Frozen outcome string for [`RpoRunOutcome`]: one of
/// `"sequence_complete"`, `"span_complete"`, `"aborted"`.
fn outcome_str(outcome: &RpoRunOutcome) -> &'static str {
    match outcome {
        RpoRunOutcome::SequenceComplete => "sequence_complete",
        RpoRunOutcome::SpanComplete => "span_complete",
        RpoRunOutcome::Aborted { .. } => "aborted",
        // M10 scaffold mappings (final Python surface is package work).
        RpoRunOutcome::Captured { .. } => "captured",
        RpoRunOutcome::KozViolation { .. } => "koz_violation",
    }
}

/// Frozen burn-kind string: `"impulse"` or `"velocity_match"`.
fn kind_str(kind: &BurnKind) -> &'static str {
    match kind {
        BurnKind::Impulse => "impulse",
        BurnKind::VelocityMatch => "velocity_match",
        BurnKind::RcsFinite => "rcs_finite",
    }
}

/// Human-readable exit-reason string: `"rule_satisfied:{index}"`,
/// `"phase_timeout"`, or `"dv_budget_exceeded"`.
fn reason_str(reason: &ExitReason) -> String {
    match reason {
        ExitReason::RuleSatisfied { rule_index } => format!("rule_satisfied:{rule_index}"),
        ExitReason::PhaseTimeout => "phase_timeout".to_string(),
        ExitReason::DvBudgetExceeded => "dv_budget_exceeded".to_string(),
        ExitReason::SafetyViolation { condition_id } => {
            format!("safety_violation:{condition_id}")
        }
    }
}

/// One burn-ledger entry as a Python dict (keys `t_s`, `phase_index`,
/// `phase_name`, `kind`, `dv_lvlh_km_s`, `dv_inertial_km_s`,
/// `dv_mag_km_s`).
fn burn_dict<'py>(py: Python<'py>, record: &BurnRecord) -> PyResult<Bound<'py, PyDict>> {
    let entry = PyDict::new(py);
    entry.set_item("t_s", record.t_s)?;
    entry.set_item("phase_index", record.phase_index)?;
    entry.set_item("phase_name", &record.phase_name)?;
    entry.set_item("kind", kind_str(&record.kind))?;
    entry.set_item("dv_lvlh_km_s", record.dv_lvlh_km_s)?;
    entry.set_item("dv_inertial_km_s", record.dv_inertial_km_s)?;
    entry.set_item("dv_mag_km_s", record.dv_mag_km_s)?;
    Ok(entry)
}

/// One phase-transition record as a Python dict (keys `t_s`, `from_phase`,
/// `to_phase`, `reason`).
fn transition_dict<'py>(
    py: Python<'py>,
    record: &PhaseTransitionRecord,
) -> PyResult<Bound<'py, PyDict>> {
    let entry = PyDict::new(py);
    entry.set_item("t_s", record.t_s)?;
    entry.set_item("from_phase", &record.from_phase)?;
    entry.set_item("to_phase", &record.to_phase)?;
    entry.set_item("reason", reason_str(&record.reason))?;
    Ok(entry)
}

/// Closed-loop RPO component-run result carried by unified simulation
/// per-spacecraft outputs.
///
/// The LVLH relative-state series exposed here are derived nav telemetry
/// (KEPT per the frozen K6 decision): relative navigation products derived
/// from truth for analysis, not an authoritative state channel.
#[pyclass(frozen, skip_from_py_object)]
#[derive(Debug, Clone)]
pub(crate) struct PyRpoResult {
    /// Wrapped core response.
    pub(crate) inner: RpoComponentRunResponse,
}

impl PyRpoResult {
    /// Wrap a core component-run response.
    pub(crate) fn from_response(inner: RpoComponentRunResponse) -> Self {
        Self { inner }
    }
}

#[pymethods]
impl PyRpoResult {
    /// Telemetry sample times, seconds (`n` entries: one per control tick
    /// plus the terminal sample).
    #[getter]
    fn times_s(&self) -> Vec<f64> {
        self.inner.telemetry.times_s.clone()
    }

    /// Chaser position relative to the target, target LVLH, km
    /// (`n x 3` nested lists). Derived nav telemetry (KEPT per the frozen
    /// K6 decision): a relative navigation product derived from truth for
    /// analysis, not an authoritative state channel.
    #[getter]
    fn position_lvlh_km(&self) -> Vec<[f64; 3]> {
        self.inner.telemetry.rel_position_lvlh_km.clone()
    }

    /// Chaser velocity relative to the target, target LVLH, km/s
    /// (`n x 3` nested lists). Derived nav telemetry (KEPT per the frozen
    /// K6 decision): a relative navigation product derived from truth for
    /// analysis, not an authoritative state channel.
    #[getter]
    fn velocity_lvlh_km_s(&self) -> Vec<[f64; 3]> {
        self.inner.telemetry.rel_velocity_lvlh_km_s.clone()
    }

    /// Chaser-to-target range per sample, km.
    #[getter]
    fn range_km(&self) -> Vec<f64> {
        self.inner.telemetry.range_km.clone()
    }

    /// Range rate per sample, km/s (positive opening).
    #[getter]
    fn range_rate_km_s(&self) -> Vec<f64> {
        self.inner.telemetry.range_rate_km_s.clone()
    }

    /// Index of the RPO phase active at each sample (`n` ints).
    #[getter]
    fn phase_index(&self) -> Vec<usize> {
        self.inner.telemetry.active_phase.clone()
    }

    /// True chaser body-to-inertial attitude per sample, `n x 4`
    /// scalar-first Hamilton (from the embedded FSW telemetry).
    #[getter]
    fn q_true_bi(&self) -> Vec<[f64; 4]> {
        self.inner.adcs.q_true_bi.clone()
    }

    /// Reference (commanded) chaser attitude per sample, `n x 4`
    /// scalar-first Hamilton (from the embedded FSW telemetry).
    #[getter]
    fn q_ref_bi(&self) -> Vec<[f64; 4]> {
        self.inner.adcs.q_ref_bi.clone()
    }

    /// Raw per-sensor measurement telemetry of the chaser's configured
    /// attitude sensors: the IDENTICAL dict/NumPy list shape as
    /// `PyAdcsResult.sensors` (shared builder — an intentional exception
    /// to this surface's plain-list rule so the two components' sensor
    /// payloads never diverge): one dict per sensor with `id`, `kind`
    /// (`gyro` / `star_tracker` / `magnetometer` / `sun_sensor` /
    /// `orbit`), `times_s` (due control ticks, seconds), `valid` (per-row
    /// bool; false = the due sample dropped out and the measurement row
    /// repeats the last valid value — gate on `valid`), plus the
    /// kind-specific measurement arrays (gyro `omega_meas_b_rad_s` rad/s,
    /// star tracker `q_meas_bi` scalar-first Hamilton body-to-inertial,
    /// magnetometer `b_meas_b_t` tesla, sun sensor `sun_meas_b` unit body
    /// direction, orbit `r_meas_i_km` / `v_meas_i_km_s` km, km/s).
    /// Empty list = no sensors configured.
    #[getter]
    fn sensors<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyList>> {
        sensor_channels_to_pylist(py, &self.inner.sensors)
    }

    /// How the run ended: `"sequence_complete"`, `"span_complete"`, or
    /// `"aborted"` (frozen string set).
    #[getter]
    fn outcome(&self) -> &'static str {
        outcome_str(&self.inner.outcome)
    }

    /// Human-readable abort reason; `None` unless `outcome` is
    /// `"aborted"`.
    #[getter]
    fn abort_reason(&self) -> Option<String> {
        match &self.inner.outcome {
            RpoRunOutcome::Aborted { reason } => Some(reason.clone()),
            _ => None,
        }
    }

    /// Total commanded delta-v magnitude, km/s.
    #[getter]
    fn total_dv_km_s(&self) -> f64 {
        self.inner.total_dv_km_s
    }

    /// Master determinism seed the run used.
    #[getter]
    fn seed(&self) -> u64 {
        self.inner.seed
    }

    /// Final simulation time, seconds.
    #[getter]
    fn t_final_s(&self) -> f64 {
        self.inner.t_final_s
    }

    /// Executed-burn ledger, chronological: dicts with keys `t_s`,
    /// `phase_index`, `phase_name`, `kind` (`"impulse"` or
    /// `"velocity_match"`), `dv_lvlh_km_s`, `dv_inertial_km_s`,
    /// `dv_mag_km_s`.
    #[getter]
    fn burns<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyList>> {
        let list = PyList::empty(py);
        for record in &self.inner.burns {
            list.append(burn_dict(py, record)?)?;
        }
        Ok(list)
    }

    /// Phase transitions, chronological: dicts with keys `t_s`,
    /// `from_phase`, `to_phase`, `reason`.
    #[getter]
    fn phase_transitions<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyList>> {
        let list = PyList::empty(py);
        for record in &self.inner.transitions {
            list.append(transition_dict(py, record)?)?;
        }
        Ok(list)
    }

    /// The full result payload as one plain dict (the house passthrough
    /// idiom): every getter above under its own key.
    fn to_dict<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        let out = PyDict::new(py);
        out.set_item("times_s", self.times_s())?;
        out.set_item("position_lvlh_km", self.position_lvlh_km())?;
        out.set_item("velocity_lvlh_km_s", self.velocity_lvlh_km_s())?;
        out.set_item("range_km", self.range_km())?;
        out.set_item("range_rate_km_s", self.range_rate_km_s())?;
        out.set_item("phase_index", self.phase_index())?;
        out.set_item("q_true_bi", self.q_true_bi())?;
        out.set_item("q_ref_bi", self.q_ref_bi())?;
        out.set_item("sensors", self.sensors(py)?)?;
        out.set_item("outcome", self.outcome())?;
        out.set_item("abort_reason", self.abort_reason())?;
        out.set_item("total_dv_km_s", self.total_dv_km_s())?;
        out.set_item("seed", self.seed())?;
        out.set_item("t_final_s", self.t_final_s())?;
        out.set_item("burns", self.burns(py)?)?;
        out.set_item("phase_transitions", self.phase_transitions(py)?)?;
        Ok(out)
    }

    fn __repr__(&self) -> String {
        format!(
            "PyRpoResult(outcome='{}', samples={}, burns={}, total_dv_km_s={})",
            self.outcome(),
            self.inner.telemetry.len(),
            self.inner.burns.len(),
            self.inner.total_dv_km_s,
        )
    }
}
