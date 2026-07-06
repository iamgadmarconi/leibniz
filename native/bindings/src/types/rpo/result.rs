//! `#[pyclass]` wrapper for closed-loop RPO simulation results (M9, owned
//! by the rpo-python-facade package).
//!
//! [`PyRpoResult`] wraps `native_core::dynamics::rpo::RpoSimulationResponse`
//! and exposes the frozen RPO relative-motion telemetry, the embedded
//! chaser FSW attitude channels, the executed-burn ledger, and the phase
//! transitions to Python. Getters return plain Python lists (floats,
//! nested lists, ints) — the NumPy conversion lives in the Python facade
//! (`python/src/leibniz/api/mission/rpo.py`), mirroring the house rule
//! that array policy stays out of the binding for this surface.
//!
//! FROZEN conventions: scalar-first Hamilton quaternion `[qw, qx, qy, qz]`,
//! body-to-inertial; translational km, km/s; rotational SI; target LVLH
//! relative order `[x, y, z, vx, vy, vz]`.

use native_core::dynamics::rpo::{
    BurnKind, BurnRecord, CaptureSummary, ExitReason, PhaseTransitionRecord, RpoRunOutcome,
    RpoSimulationResponse, SafetyEventKind, SafetyEventRecord, ViolationPolicy,
};
use pyo3::{
    prelude::*,
    types::{PyDict, PyList},
};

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

/// Snake_case violation-policy string for a [`ViolationPolicy`].
fn policy_str(policy: ViolationPolicy) -> &'static str {
    match policy {
        ViolationPolicy::Log => "log",
        ViolationPolicy::Abort => "abort",
        ViolationPolicy::Terminate => "terminate",
    }
}

/// Snake_case event-kind string for a [`SafetyEventKind`].
fn safety_event_kind_str(kind: SafetyEventKind) -> &'static str {
    match kind {
        SafetyEventKind::BoundaryCrossing => "boundary_crossing",
        SafetyEventKind::ArmedEventHit => "armed_event_hit",
        SafetyEventKind::PassiveAbortPredicted => "passive_abort_predicted",
        SafetyEventKind::RangeCrossing => "range_crossing",
    }
}

/// One burn-ledger entry as a Python dict (keys `t_s`, `phase_index`,
/// `phase_name`, `kind`, `dv_lvlh_km_s`, `dv_inertial_km_s`,
/// `dv_mag_km_s`, `duration_s`).
fn burn_dict<'py>(py: Python<'py>, record: &BurnRecord) -> PyResult<Bound<'py, PyDict>> {
    let entry = PyDict::new(py);
    entry.set_item("t_s", record.t_s)?;
    entry.set_item("phase_index", record.phase_index)?;
    entry.set_item("phase_name", &record.phase_name)?;
    entry.set_item("kind", kind_str(&record.kind))?;
    entry.set_item("dv_lvlh_km_s", record.dv_lvlh_km_s)?;
    entry.set_item("dv_inertial_km_s", record.dv_inertial_km_s)?;
    entry.set_item("dv_mag_km_s", record.dv_mag_km_s)?;
    entry.set_item("duration_s", record.duration_s)?;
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

/// One safety-event record as a Python dict.
fn safety_event_dict<'py>(
    py: Python<'py>,
    record: &SafetyEventRecord,
) -> PyResult<Bound<'py, PyDict>> {
    let entry = PyDict::new(py);
    entry.set_item("t_s", record.t_s)?;
    entry.set_item("condition_index", record.condition_index)?;
    entry.set_item("condition_id", &record.condition_id)?;
    entry.set_item("margin", record.margin)?;
    entry.set_item("policy", policy_str(record.policy))?;
    entry.set_item("kind", safety_event_kind_str(record.kind))?;
    Ok(entry)
}

/// Capture detector summary as a Python dict.
fn capture_dict<'py>(py: Python<'py>, capture: &CaptureSummary) -> PyResult<Bound<'py, PyDict>> {
    let entry = PyDict::new(py);
    entry.set_item("captured", capture.captured)?;
    entry.set_item("t_capture_s", capture.t_capture_s)?;
    entry.set_item("hold_entry_t_s", capture.hold_entry_t_s)?;
    entry.set_item("last_violated", &capture.last_violated)?;
    Ok(entry)
}

/// Embedded chaser attitude telemetry as a Python dict.
fn attitude_telemetry_dict<'py>(
    py: Python<'py>,
    response: &RpoSimulationResponse,
) -> PyResult<Bound<'py, PyDict>> {
    let telemetry = &response.adcs;
    let out = PyDict::new(py);
    out.set_item("times_s", telemetry.times_s.clone())?;
    out.set_item("q_true_bi", telemetry.q_true_bi.clone())?;
    out.set_item("q_ref_bi", telemetry.q_ref_bi.clone())?;
    out.set_item("omega_true_b_rad_s", telemetry.omega_true_b_rad_s.clone())?;
    out.set_item("omega_ref_b_rad_s", telemetry.omega_ref_b_rad_s.clone())?;
    out.set_item("torque_cmd_b_nm", telemetry.torque_cmd_b_nm.clone())?;
    out.set_item(
        "torque_achieved_b_nm",
        telemetry.torque_achieved_b_nm.clone(),
    )?;
    out.set_item("wheel_count", telemetry.wheel_count)?;
    out.set_item("wheel_momentum_nms", telemetry.wheel_momentum_nms.clone())?;
    out.set_item("wheel_torque_nm", telemetry.wheel_torque_nm.clone())?;
    Ok(out)
}

/// Embedded navigation telemetry as a Python dict.
fn nav_telemetry_dict<'py>(
    py: Python<'py>,
    response: &RpoSimulationResponse,
) -> PyResult<Bound<'py, PyDict>> {
    let nav = &response.nav;
    let out = PyDict::new(py);
    out.set_item("times_s", nav.times_s.clone())?;
    out.set_item("q_est_bi", nav.q_est_bi.clone())?;
    out.set_item("omega_est_b_rad_s", nav.omega_est_b_rad_s.clone())?;
    out.set_item("bias_est_rad_s", nav.bias_est_rad_s.clone())?;
    out.set_item("cov_diag", nav.cov_diag.clone())?;
    out.set_item("attitude_err_rad", nav.attitude_err_rad.clone())?;
    out.set_item("nees", nav.nees.clone())?;

    let updates = PyList::empty(py);
    for record in &nav.update_records {
        let entry = PyDict::new(py);
        entry.set_item("t_s", record.t_s)?;
        entry.set_item("sensor", &record.sensor)?;
        entry.set_item("innovation", &record.innovation)?;
        entry.set_item("s_diag", &record.s_diag)?;
        entry.set_item("nis", record.nis)?;
        entry.set_item("accepted", record.accepted)?;
        updates.append(entry)?;
    }
    out.set_item("update_records", updates)?;

    let dropouts = PyList::empty(py);
    for record in &nav.dropouts {
        let entry = PyDict::new(py);
        entry.set_item("t_s", record.t_s)?;
        entry.set_item("sensor", &record.sensor)?;
        dropouts.append(entry)?;
    }
    out.set_item("dropouts", dropouts)?;
    Ok(out)
}

/// Closed-loop RPO simulation result carried by unified simulation
/// per-spacecraft outputs.
#[pyclass(frozen, skip_from_py_object)]
#[derive(Debug, Clone)]
pub(crate) struct PyRpoResult {
    /// Wrapped core response.
    pub(crate) inner: RpoSimulationResponse,
}

impl PyRpoResult {
    /// Wrap a core simulation response.
    pub(crate) fn from_response(inner: RpoSimulationResponse) -> Self {
        Self { inner }
    }
}

#[cfg(test)]
mod tests {
    use native_core::{
        adcs::NavTelemetry, analysis::adcs::AdcsTelemetryView, dynamics::rpo::RpoTelemetry,
    };
    use pyo3::{
        Python,
        types::{PyAnyMethods, PyDictMethods, PyList},
    };

    use super::*;

    fn synthetic_captured_response() -> RpoSimulationResponse {
        RpoSimulationResponse {
            telemetry: RpoTelemetry {
                times_s: vec![0.0, 2.0],
                rel_position_lvlh_km: vec![[0.0, -0.5, 0.0], [0.0, -0.1, 0.0]],
                rel_velocity_lvlh_km_s: vec![[0.0, 0.0, 0.0], [0.0, 0.01, 0.0]],
                range_km: vec![0.5, 0.1],
                range_rate_km_s: vec![0.0, -0.01],
                active_phase: vec![0, 0],
                target_r_i_km: vec![[7000.0, 0.0, 0.0], [6999.0, 10.0, 0.0]],
                target_v_i_km_s: vec![[0.0, 7.5, 0.0], [-0.01, 7.5, 0.0]],
                chaser_r_i_km: vec![[7000.0, -0.5, 0.0], [6999.0, 9.9, 0.0]],
                chaser_v_i_km_s: vec![[0.0, 7.5, 0.0], [-0.01, 7.51, 0.0]],
                port_axial_offset_m: vec![0.5, 0.1],
                port_lateral_offset_m: vec![0.02, 0.01],
                port_closing_rate_m_s: vec![0.0, 0.2],
                port_misalignment_rad: vec![0.01, 0.005],
                port_roll_error_rad: vec![0.02, 0.01],
                passive_abort_margin: vec![1.0, 0.4],
                safety_condition_ids: vec!["koz[0]".to_string()],
                safety_margins_flat: vec![0.2, -0.1],
            },
            adcs: AdcsTelemetryView {
                times_s: vec![0.0, 2.0],
                q_true_bi: vec![[1.0, 0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]],
                q_ref_bi: vec![[1.0, 0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]],
                omega_true_b_rad_s: vec![[0.0, 0.0, 0.0], [0.0, 0.0, 0.0]],
                omega_ref_b_rad_s: Vec::new(),
                torque_cmd_b_nm: Vec::new(),
                torque_achieved_b_nm: Vec::new(),
                wheel_count: 0,
                wheel_momentum_nms: Vec::new(),
                wheel_torque_nm: Vec::new(),
                mode_transitions: Vec::new(),
                desat_events: Vec::new(),
            },
            nav: NavTelemetry {
                times_s: vec![0.0],
                q_est_bi: vec![[1.0, 0.0, 0.0, 0.0]],
                omega_est_b_rad_s: vec![[0.0, 0.0, 0.0]],
                bias_est_rad_s: Vec::new(),
                cov_diag: Vec::new(),
                attitude_err_rad: Vec::new(),
                nees: Vec::new(),
                update_records: Vec::new(),
                dropouts: Vec::new(),
            },
            burns: vec![BurnRecord {
                t_s: 2.0,
                phase_index: 0,
                phase_name: "approach".to_string(),
                kind: BurnKind::RcsFinite,
                dv_lvlh_km_s: [0.0, 0.001, 0.0],
                dv_inertial_km_s: [0.0, 0.001, 0.0],
                dv_mag_km_s: 0.001,
                duration_s: 12.5,
            }],
            transitions: vec![PhaseTransitionRecord {
                t_s: 2.0,
                from_phase: "approach".to_string(),
                to_phase: "approach".to_string(),
                reason: ExitReason::RuleSatisfied { rule_index: 0 },
            }],
            safety_events: vec![SafetyEventRecord {
                t_s: 2.0,
                condition_index: 0,
                condition_id: "koz[0]".to_string(),
                margin: -0.1,
                policy: ViolationPolicy::Terminate,
                kind: SafetyEventKind::BoundaryCrossing,
            }],
            capture: Some(CaptureSummary {
                captured: true,
                t_capture_s: Some(2.0),
                hold_entry_t_s: Some(0.0),
                last_violated: Some("lateral".to_string()),
            }),
            outcome: RpoRunOutcome::Captured { t_capture_s: 2.0 },
            total_dv_km_s: 0.001,
            final_chaser_state_flat: vec![1.0, 2.0, 3.0],
            t_final_s: 2.0,
            seed: 42,
        }
    }

    #[test]
    fn to_dict_preserves_m10_capture_safety_and_optional_channels() {
        Python::attach(|py| {
            let result = PyRpoResult::from_response(synthetic_captured_response());
            let dict = result.to_dict(py).expect("result should serialize");

            let outcome = dict
                .get_item("outcome")
                .expect("lookup should not fail")
                .expect("outcome should be present")
                .extract::<String>()
                .expect("outcome should be a string");
            assert_eq!(outcome, "captured");

            let t_capture = dict
                .get_item("t_capture_s")
                .expect("lookup should not fail")
                .expect("capture time should be present")
                .extract::<f64>()
                .expect("capture time should be a float");
            assert_eq!(t_capture, 2.0);

            let burns = dict
                .get_item("burns")
                .expect("lookup should not fail")
                .expect("burns should be present")
                .cast_into::<PyList>()
                .expect("burns should be a list");
            let burn = burns
                .get_item(0)
                .expect("burn should be present")
                .cast_into::<pyo3::types::PyDict>()
                .expect("burn should be a dict");
            let duration = burn
                .get_item("duration_s")
                .expect("lookup should not fail")
                .expect("burn duration should be present")
                .extract::<f64>()
                .expect("burn duration should be a float");
            assert_eq!(duration, 12.5);

            let safety_events = dict
                .get_item("safety_events")
                .expect("lookup should not fail")
                .expect("safety events should be present")
                .cast_into::<PyList>()
                .expect("safety_events should be a list");
            let event = safety_events
                .get_item(0)
                .expect("event should be present")
                .cast_into::<pyo3::types::PyDict>()
                .expect("event should be a dict");
            let policy = event
                .get_item("policy")
                .expect("lookup should not fail")
                .expect("policy should be present")
                .extract::<String>()
                .expect("policy should be a string");
            assert_eq!(policy, "terminate");

            let port_offsets = dict
                .get_item("port_axial_offset_m")
                .expect("lookup should not fail")
                .expect("port offsets should be present")
                .extract::<Vec<f64>>()
                .expect("port offsets should be a float list");
            assert_eq!(port_offsets, vec![0.5, 0.1]);

            let attitude = dict
                .get_item("attitude_telemetry")
                .expect("lookup should not fail")
                .expect("attitude telemetry should be present")
                .cast_into::<pyo3::types::PyDict>()
                .expect("attitude telemetry should be a dict");
            assert!(
                attitude
                    .contains("omega_true_b_rad_s")
                    .expect("contains should not fail"),
                "full attitude telemetry should include angular rates"
            );

            let nav = dict
                .get_item("nav")
                .expect("lookup should not fail")
                .expect("nav telemetry should be present")
                .cast_into::<pyo3::types::PyDict>()
                .expect("nav telemetry should be a dict");
            assert!(
                nav.contains("q_est_bi").expect("contains should not fail"),
                "navigation telemetry should include estimator states"
            );
        });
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
    /// (`n x 3` nested lists).
    #[getter]
    fn position_lvlh_km(&self) -> Vec<[f64; 3]> {
        self.inner.telemetry.rel_position_lvlh_km.clone()
    }

    /// Chaser velocity relative to the target, target LVLH, km/s
    /// (`n x 3` nested lists).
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

    /// How the run ended: `"sequence_complete"`, `"span_complete"`, or
    /// `"aborted"` (frozen string set).
    #[getter]
    fn outcome(&self) -> &'static str {
        outcome_str(&self.inner.outcome)
    }

    /// Human-readable outcome detail: abort reason for `"aborted"` or the
    /// violated condition id for `"koz_violation"`.
    #[getter]
    fn outcome_reason(&self) -> Option<String> {
        match &self.inner.outcome {
            RpoRunOutcome::Aborted { reason } => Some(reason.clone()),
            RpoRunOutcome::KozViolation { condition_id, .. } => Some(condition_id.clone()),
            _ => None,
        }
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

    /// Capture time, seconds; `None` unless `outcome` is `"captured"`.
    #[getter]
    fn t_capture_s(&self) -> Option<f64> {
        match &self.inner.outcome {
            RpoRunOutcome::Captured { t_capture_s } => Some(*t_capture_s),
            _ => None,
        }
    }

    /// Safety violation time, seconds; `None` unless `outcome` is
    /// `"koz_violation"`.
    #[getter]
    fn t_violation_s(&self) -> Option<f64> {
        match &self.inner.outcome {
            RpoRunOutcome::KozViolation { t_violation_s, .. } => Some(*t_violation_s),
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

    /// Safety events, chronological: dicts with keys `t_s`,
    /// `condition_index`, `condition_id`, `margin`, `policy`, and `kind`.
    #[getter]
    fn safety_events<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyList>> {
        let list = PyList::empty(py);
        for record in &self.inner.safety_events {
            list.append(safety_event_dict(py, record)?)?;
        }
        Ok(list)
    }

    /// Capture detector summary, or `None` when no docking config was declared.
    #[getter]
    fn capture(&self, py: Python<'_>) -> PyResult<Py<PyAny>> {
        match &self.inner.capture {
            Some(capture) => Ok(capture_dict(py, capture)?.into_any().unbind()),
            None => Ok(py.None()),
        }
    }

    /// Target inertial position per sample, km.
    #[getter]
    fn target_r_i_km(&self) -> Vec<[f64; 3]> {
        self.inner.telemetry.target_r_i_km.clone()
    }

    /// Target inertial velocity per sample, km/s.
    #[getter]
    fn target_v_i_km_s(&self) -> Vec<[f64; 3]> {
        self.inner.telemetry.target_v_i_km_s.clone()
    }

    /// Chaser inertial position per sample, km.
    #[getter]
    fn chaser_r_i_km(&self) -> Vec<[f64; 3]> {
        self.inner.telemetry.chaser_r_i_km.clone()
    }

    /// Chaser inertial velocity per sample, km/s.
    #[getter]
    fn chaser_v_i_km_s(&self) -> Vec<[f64; 3]> {
        self.inner.telemetry.chaser_v_i_km_s.clone()
    }

    /// Port-to-port axial offset per sample, meters; empty when absent.
    #[getter]
    fn port_axial_offset_m(&self) -> Vec<f64> {
        self.inner.telemetry.port_axial_offset_m.clone()
    }

    /// Port-to-port lateral offset per sample, meters; empty when absent.
    #[getter]
    fn port_lateral_offset_m(&self) -> Vec<f64> {
        self.inner.telemetry.port_lateral_offset_m.clone()
    }

    /// Port-to-port closing rate per sample, m/s; empty when absent.
    #[getter]
    fn port_closing_rate_m_s(&self) -> Vec<f64> {
        self.inner.telemetry.port_closing_rate_m_s.clone()
    }

    /// Port boresight misalignment per sample, rad; empty when absent.
    #[getter]
    fn port_misalignment_rad(&self) -> Vec<f64> {
        self.inner.telemetry.port_misalignment_rad.clone()
    }

    /// Roll error about the target port boresight per sample, rad; empty when absent.
    #[getter]
    fn port_roll_error_rad(&self) -> Vec<f64> {
        self.inner.telemetry.port_roll_error_rad.clone()
    }

    /// Passive-abort minimum CW-coast margin per sample, km; empty when absent.
    #[getter]
    fn passive_abort_margin(&self) -> Vec<f64> {
        self.inner.telemetry.passive_abort_margin.clone()
    }

    /// Safety condition ids in the per-row safety-margin column order.
    #[getter]
    fn safety_condition_ids(&self) -> Vec<String> {
        self.inner.telemetry.safety_condition_ids.clone()
    }

    /// Sample-major positive-safe safety margins; empty when absent.
    #[getter]
    fn safety_margins_flat(&self) -> Vec<f64> {
        self.inner.telemetry.safety_margins_flat.clone()
    }

    /// Final chaser truth state in the canonical flat layout order.
    #[getter]
    fn final_chaser_state_flat(&self) -> Vec<f64> {
        self.inner.final_chaser_state_flat.clone()
    }

    /// Embedded chaser attitude telemetry.
    #[getter]
    fn attitude_telemetry<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        attitude_telemetry_dict(py, &self.inner)
    }

    /// Embedded navigation telemetry.
    #[getter]
    fn nav<'py>(&self, py: Python<'py>) -> PyResult<Bound<'py, PyDict>> {
        nav_telemetry_dict(py, &self.inner)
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
        out.set_item("outcome", self.outcome())?;
        out.set_item("outcome_reason", self.outcome_reason())?;
        out.set_item("abort_reason", self.abort_reason())?;
        out.set_item("t_capture_s", self.t_capture_s())?;
        out.set_item("t_violation_s", self.t_violation_s())?;
        out.set_item("total_dv_km_s", self.total_dv_km_s())?;
        out.set_item("seed", self.seed())?;
        out.set_item("t_final_s", self.t_final_s())?;
        out.set_item("burns", self.burns(py)?)?;
        out.set_item("phase_transitions", self.phase_transitions(py)?)?;
        out.set_item("safety_events", self.safety_events(py)?)?;
        out.set_item("capture", self.capture(py)?)?;
        out.set_item("target_r_i_km", self.target_r_i_km())?;
        out.set_item("target_v_i_km_s", self.target_v_i_km_s())?;
        out.set_item("chaser_r_i_km", self.chaser_r_i_km())?;
        out.set_item("chaser_v_i_km_s", self.chaser_v_i_km_s())?;
        out.set_item("port_axial_offset_m", self.port_axial_offset_m())?;
        out.set_item("port_lateral_offset_m", self.port_lateral_offset_m())?;
        out.set_item("port_closing_rate_m_s", self.port_closing_rate_m_s())?;
        out.set_item("port_misalignment_rad", self.port_misalignment_rad())?;
        out.set_item("port_roll_error_rad", self.port_roll_error_rad())?;
        out.set_item("passive_abort_margin", self.passive_abort_margin())?;
        out.set_item("safety_condition_ids", self.safety_condition_ids())?;
        out.set_item("safety_margins_flat", self.safety_margins_flat())?;
        out.set_item("final_chaser_state_flat", self.final_chaser_state_flat())?;
        out.set_item("attitude_telemetry", self.attitude_telemetry(py)?)?;
        out.set_item("nav", self.nav(py)?)?;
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
