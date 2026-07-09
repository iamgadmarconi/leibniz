//! Serializable response DTOs for the RPO component nested under `simulate`.
//!
//! Reads the core response's public fields into serde DTOs and surfaces
//! per-sample rows through `OperationOutput.rows` for ndjson emission. The
//! chaser attitude telemetry summary reuses the ADCS `TelemetryDto` shape
//! (empty-equals-absent convention preserved); the RPO relative-motion telemetry
//! becomes the ndjson rows, one per sample, with the delta-v keys added on burn
//! samples.

use native_core::dynamics::rpo::{
    BurnKind, ExitReason, RpoComponentRunResponse, RpoRunOutcome, SafetyEventKind, ViolationPolicy,
};
use serde::Serialize;
use serde_json::{Value, json};

use super::adcs::SensorDto;
use crate::{error::CliError, registry::OperationOutput};

/// Chaser attitude telemetry channels (frozen `AdcsTelemetryView` SoA
/// contract, `analysis/adcs/telemetry.rs`; the same shape as the ADCS component
/// telemetry body). Per-wheel flat channels are sample-major
/// (`[sample * wheel_count + wheel]`); optional channels follow the frozen
/// empty-equals-absent convention.
#[derive(Debug, Serialize)]
struct TelemetryDto {
    /// Sample times, seconds.
    times_s: Vec<f64>,
    /// True body-to-inertial quaternion per sample, scalar-first Hamilton.
    q_true_bi: Vec<[f64; 4]>,
    /// Reference (commanded) attitude per sample.
    q_ref_bi: Vec<[f64; 4]>,
    /// True body angular rate per sample, rad/s.
    omega_true_b_rad_s: Vec<[f64; 3]>,
    /// Reference body angular rate per sample, rad/s (empty = absent).
    omega_ref_b_rad_s: Vec<[f64; 3]>,
    /// Commanded body control torque per sample, N*m (empty = absent).
    torque_cmd_b_nm: Vec<[f64; 3]>,
    /// Achieved body control torque per sample, N*m (empty = absent).
    torque_achieved_b_nm: Vec<[f64; 3]>,
    /// Commanded TOTAL body-frame magnetorquer dipole per sample, A*m^2
    /// (empty = absent — no magnetorquers configured).
    mtq_dipole_cmd_b_a_m2: Vec<[f64; 3]>,
    /// Number of reaction wheels (columns of the flat wheel channels).
    wheel_count: usize,
    /// Per-wheel momentum, N*m*s, sample-major flat (empty = absent).
    wheel_momentum_nms: Vec<f64>,
    /// Per-wheel torque, N*m, sample-major flat (empty = absent).
    wheel_torque_nm: Vec<f64>,
}

/// One executed burn (delta-v ledger entry).
#[derive(Debug, Serialize)]
struct BurnDto {
    /// Burn time (tick boundary), seconds.
    t_s: f64,
    /// Name of the RPO phase that commanded the burn.
    phase: String,
    /// How the burn was realized (`impulse`, `velocity_match`, or
    /// `rcs_finite`).
    kind: &'static str,
    /// Commanded delta-v in target LVLH axes, km/s.
    dv_lvlh_km_s: [f64; 3],
    /// Applied delta-v on inertial axes, km/s.
    dv_inertial_km_s: [f64; 3],
    /// Delta-v magnitude, km/s.
    dv_mag_km_s: f64,
    /// Burn duration, seconds (`0.0` for the instantaneous kinds; the
    /// planned whole-tick duration for `rcs_finite` entries).
    duration_s: f64,
}

/// One recorded safety event (M10).
#[derive(Debug, Serialize)]
struct SafetyEventDto {
    /// Event time, seconds.
    t_s: f64,
    /// Frozen condition id (`koz[i]` / `corridor[i]` / `closing_rate[i]`
    /// / `range_crossing[i]` / `passive_abort`).
    condition_id: String,
    /// Positive-safe margin at the event time.
    margin: f64,
    /// The condition's violation policy (`log`, `abort`, `terminate`).
    policy: &'static str,
    /// How the event was produced (`boundary_crossing`,
    /// `armed_event_hit`, `passive_abort_predicted`, `range_crossing`).
    kind: &'static str,
}

/// Capture summary (M10; present when a docking config was declared).
#[derive(Debug, Serialize)]
struct CaptureSummaryDto {
    /// True when the hold completed and capture latched.
    captured: bool,
    /// Capture time (hold completion), seconds (`null` while not
    /// captured).
    t_capture_s: Option<f64>,
    /// Time the current (or completing) continuous hold began, seconds.
    hold_entry_t_s: Option<f64>,
    /// Id of the most recently violated capture criterion, if any.
    last_violated: Option<String>,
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
fn kind_str(kind: SafetyEventKind) -> &'static str {
    match kind {
        SafetyEventKind::BoundaryCrossing => "boundary_crossing",
        SafetyEventKind::ArmedEventHit => "armed_event_hit",
        SafetyEventKind::PassiveAbortPredicted => "passive_abort_predicted",
        SafetyEventKind::RangeCrossing => "range_crossing",
    }
}

/// One phase transition recorded by the sequencer.
#[derive(Debug, Serialize)]
struct PhaseTransitionDto {
    /// Transition time, seconds.
    t_s: f64,
    /// Name of the phase exited.
    from_phase: String,
    /// Name of the phase entered (equal to `from_phase` on the terminal
    /// completion record).
    to_phase: String,
    /// Why the phase exited (tagged object).
    reason: Value,
}

/// Final relative state: the last RPO telemetry row.
#[derive(Debug, Serialize)]
struct FinalRelativeStateDto {
    /// Sample time, seconds.
    t_s: f64,
    /// Chaser position relative to the target, target LVLH, km.
    position_lvlh_km: [f64; 3],
    /// Chaser velocity relative to the target, target LVLH, km/s.
    velocity_lvlh_km_s: [f64; 3],
    /// Chaser-to-target range, km.
    range_km: f64,
    /// Range rate, km/s (positive opening).
    range_rate_km_s: f64,
    /// Index of the RPO phase active at the final sample.
    phase_index: usize,
}

/// Navigation summary counts (one nav row per control tick).
#[derive(Debug, Serialize)]
struct NavSummaryDto {
    /// Number of control ticks run (the nav telemetry row count).
    tick_count: usize,
    /// Number of estimator updates over the run.
    update_count: usize,
    /// Number of sensor dropouts over the run.
    dropout_count: usize,
}

/// Full RPO component response body.
#[derive(Debug, Serialize)]
struct RpoResponseDto {
    /// Master determinism seed the run used.
    seed: u64,
    /// Final simulation time, seconds.
    t_final_s: f64,
    /// How the run ended: `sequence_complete`, `span_complete`,
    /// `aborted`, `captured`, or `koz_violation`.
    outcome: &'static str,
    /// Human-readable abort reason (present when `outcome` is `aborted`)
    /// or the violated condition id (when `outcome` is `koz_violation`).
    #[serde(skip_serializing_if = "Option::is_none")]
    outcome_reason: Option<String>,
    /// Capture time, seconds (present only when `outcome` is `captured`).
    #[serde(skip_serializing_if = "Option::is_none")]
    t_capture_s: Option<f64>,
    /// Safety violation time, seconds (present only when `outcome` is
    /// `koz_violation`).
    #[serde(skip_serializing_if = "Option::is_none")]
    t_violation_s: Option<f64>,
    /// Total commanded delta-v magnitude, km/s.
    total_dv_km_s: f64,
    /// Executed-burn ledger, chronological.
    burns: Vec<BurnDto>,
    /// Phase transitions, chronological.
    phase_transitions: Vec<PhaseTransitionDto>,
    /// Safety event records, chronological (`[]` when none fired).
    safety_events: Vec<SafetyEventDto>,
    /// Frozen safety condition ids in the per-row `safety_margins` column
    /// order (skipped when no safety conditions were declared).
    #[serde(skip_serializing_if = "Vec::is_empty")]
    safety_condition_ids: Vec<String>,
    /// Capture summary (skipped when no docking config was declared).
    #[serde(skip_serializing_if = "Option::is_none")]
    capture: Option<CaptureSummaryDto>,
    /// Final relative state (the last RPO telemetry row).
    final_relative_state: FinalRelativeStateDto,
    /// Chaser attitude telemetry summary (frozen adcs telemetry shape).
    attitude_telemetry: TelemetryDto,
    /// Navigation summary counts.
    nav: NavSummaryDto,
    /// Raw per-sensor measurement telemetry of the chaser's configured
    /// attitude sensors, one entry per sensor (empty = no sensors
    /// configured). EXACTLY the ADCS component's per-sensor shape
    /// (`output/adcs.rs` `SensorDto`: same keys, kind strings, and units);
    /// JSON body ONLY — sensor rows sit on per-sensor due-tick grids, not
    /// the RPO sample grid, so they never join the ndjson rows.
    sensors: Vec<SensorDto>,
}

/// Serialize an [`ExitReason`] as a tagged JSON object.
fn exit_reason_json(reason: &ExitReason) -> Value {
    match reason {
        ExitReason::RuleSatisfied { rule_index } => {
            json!({ "type": "rule_satisfied", "rule_index": rule_index })
        }
        ExitReason::PhaseTimeout => json!({ "type": "phase_timeout" }),
        ExitReason::DvBudgetExceeded => json!({ "type": "dv_budget_exceeded" }),
        ExitReason::SafetyViolation { condition_id } => {
            json!({ "type": "safety_violation", "condition_id": condition_id })
        }
    }
}

/// Shape a core RPO component response into a nested output (JSON body plus
/// per-sample ndjson rows).
///
/// The JSON body additionally carries `sensors` — the chaser's raw
/// per-sensor measurement telemetry in EXACTLY the ADCS component's
/// per-sensor shape (shared `SensorDto`); body only, never ndjson rows
/// (sensor rows sit on per-sensor due-tick grids).
///
/// The ndjson rows carry one object per RPO telemetry sample with the
/// frozen keys (`i`, `t_s`, `position_lvlh_km`, `velocity_lvlh_km_s`,
/// `range_km`, `range_rate_km_s`, `phase_index`); samples coinciding with
/// executed burns additionally carry `dv_lvlh_km_s` and `dv_mag_km_s`
/// (component-summed / magnitude-summed when several burns share a tick).
/// When the M10 port channels are recorded (docking configured) every row
/// additionally carries `port_axial_offset_m`, `port_lateral_offset_m`,
/// `port_closing_rate_m_s`, `port_misalignment_rad`, and
/// `port_roll_error_rad`; when the passive-abort screen is configured
/// every row carries `passive_abort_margin`; when safety conditions are
/// declared every row carries `safety_margins` (positive-safe, one entry
/// per condition in the JSON body's `safety_condition_ids` order — the
/// continuously recorded corridor / KOZ / rate-envelope margin channels).
pub fn build_rpo_output(response: RpoComponentRunResponse) -> Result<OperationOutput, CliError> {
    let telemetry = &response.telemetry;
    if telemetry.is_empty() {
        return Err(CliError::runtime(
            "RPO component produced no telemetry samples (the recorder \
             guarantees at least the terminal sample)",
        ));
    }

    // Rows: one per RPO telemetry sample; burn samples carry the delta-v
    // keys. Burns are chronological and land exactly on tick times, so a
    // single forward cursor pairs them with rows.
    let has_port_channels = !telemetry.port_axial_offset_m.is_empty();
    let has_passive_abort = !telemetry.passive_abort_margin.is_empty();
    // Sample-major flat margins: row i holds columns
    // [i * condition_count, (i + 1) * condition_count).
    let safety_condition_count = telemetry.safety_condition_ids.len();
    let mut rows: Vec<Value> = Vec::with_capacity(telemetry.len());
    let mut burn_cursor = 0usize;
    for (i, &t) in telemetry.times_s.iter().enumerate() {
        let mut row = json!({
            "i": i,
            "t_s": t,
            "position_lvlh_km": telemetry.rel_position_lvlh_km[i],
            "velocity_lvlh_km_s": telemetry.rel_velocity_lvlh_km_s[i],
            "range_km": telemetry.range_km[i],
            "range_rate_km_s": telemetry.range_rate_km_s[i],
            "phase_index": telemetry.active_phase[i],
        });
        if has_port_channels {
            let fields = row.as_object_mut().expect("row is a JSON object");
            fields.insert(
                "port_axial_offset_m".into(),
                json!(telemetry.port_axial_offset_m[i]),
            );
            fields.insert(
                "port_lateral_offset_m".into(),
                json!(telemetry.port_lateral_offset_m[i]),
            );
            fields.insert(
                "port_closing_rate_m_s".into(),
                json!(telemetry.port_closing_rate_m_s[i]),
            );
            fields.insert(
                "port_misalignment_rad".into(),
                json!(telemetry.port_misalignment_rad[i]),
            );
            fields.insert(
                "port_roll_error_rad".into(),
                json!(telemetry.port_roll_error_rad[i]),
            );
        }
        if has_passive_abort {
            let fields = row.as_object_mut().expect("row is a JSON object");
            fields.insert(
                "passive_abort_margin".into(),
                json!(telemetry.passive_abort_margin[i]),
            );
        }
        if safety_condition_count > 0 {
            let start = i * safety_condition_count;
            let margins = telemetry
                .safety_margins_flat
                .get(start..start + safety_condition_count)
                .ok_or_else(|| {
                    CliError::runtime(format!(
                        "RPO component telemetry safety_margins_flat is shorter \
                         than sample {i} times {safety_condition_count} \
                         conditions (validated telemetry cannot reach this)",
                    ))
                })?;
            let fields = row.as_object_mut().expect("row is a JSON object");
            fields.insert("safety_margins".into(), json!(margins));
        }
        let mut dv_lvlh = [0.0f64; 3];
        let mut dv_mag = 0.0f64;
        let mut burned = false;
        while burn_cursor < response.burns.len() && response.burns[burn_cursor].t_s <= t {
            let burn = &response.burns[burn_cursor];
            if burn.t_s == t {
                for (axis, component) in dv_lvlh.iter_mut().zip(burn.dv_lvlh_km_s) {
                    *axis += component;
                }
                dv_mag += burn.dv_mag_km_s;
                burned = true;
            }
            burn_cursor += 1;
        }
        if burned {
            let fields = row.as_object_mut().expect("row is a JSON object");
            fields.insert("dv_lvlh_km_s".into(), json!(dv_lvlh));
            fields.insert("dv_mag_km_s".into(), json!(dv_mag));
        }
        rows.push(row);
    }

    let last = telemetry.len() - 1;
    let final_relative_state = FinalRelativeStateDto {
        t_s: telemetry.times_s[last],
        position_lvlh_km: telemetry.rel_position_lvlh_km[last],
        velocity_lvlh_km_s: telemetry.rel_velocity_lvlh_km_s[last],
        range_km: telemetry.range_km[last],
        range_rate_km_s: telemetry.range_rate_km_s[last],
        phase_index: telemetry.active_phase[last],
    };

    let mut t_capture_s = None;
    let mut t_violation_s = None;
    let (outcome, outcome_reason) = match &response.outcome {
        RpoRunOutcome::SequenceComplete => ("sequence_complete", None),
        RpoRunOutcome::SpanComplete => ("span_complete", None),
        RpoRunOutcome::Aborted { reason } => ("aborted", Some(reason.clone())),
        RpoRunOutcome::Captured { t_capture_s: t } => {
            t_capture_s = Some(*t);
            ("captured", None)
        }
        RpoRunOutcome::KozViolation {
            condition_id,
            t_violation_s: t,
        } => {
            t_violation_s = Some(*t);
            ("koz_violation", Some(condition_id.clone()))
        }
    };

    let adcs = &response.adcs;
    let dto = RpoResponseDto {
        seed: response.seed,
        t_final_s: response.t_final_s,
        outcome,
        outcome_reason,
        t_capture_s,
        t_violation_s,
        total_dv_km_s: response.total_dv_km_s,
        burns: response
            .burns
            .iter()
            .map(|burn| BurnDto {
                t_s: burn.t_s,
                phase: burn.phase_name.clone(),
                kind: match burn.kind {
                    BurnKind::Impulse => "impulse",
                    BurnKind::VelocityMatch => "velocity_match",
                    BurnKind::RcsFinite => "rcs_finite",
                },
                dv_lvlh_km_s: burn.dv_lvlh_km_s,
                dv_inertial_km_s: burn.dv_inertial_km_s,
                dv_mag_km_s: burn.dv_mag_km_s,
                duration_s: burn.duration_s,
            })
            .collect(),
        phase_transitions: response
            .transitions
            .iter()
            .map(|transition| PhaseTransitionDto {
                t_s: transition.t_s,
                from_phase: transition.from_phase.clone(),
                to_phase: transition.to_phase.clone(),
                reason: exit_reason_json(&transition.reason),
            })
            .collect(),
        safety_events: response
            .safety_events
            .iter()
            .map(|event| SafetyEventDto {
                t_s: event.t_s,
                condition_id: event.condition_id.clone(),
                margin: event.margin,
                policy: policy_str(event.policy),
                kind: kind_str(event.kind),
            })
            .collect(),
        safety_condition_ids: telemetry.safety_condition_ids.clone(),
        capture: response.capture.as_ref().map(|capture| CaptureSummaryDto {
            captured: capture.captured,
            t_capture_s: capture.t_capture_s,
            hold_entry_t_s: capture.hold_entry_t_s,
            last_violated: capture.last_violated.clone(),
        }),
        final_relative_state,
        attitude_telemetry: TelemetryDto {
            times_s: adcs.times_s.clone(),
            q_true_bi: adcs.q_true_bi.clone(),
            q_ref_bi: adcs.q_ref_bi.clone(),
            omega_true_b_rad_s: adcs.omega_true_b_rad_s.clone(),
            omega_ref_b_rad_s: adcs.omega_ref_b_rad_s.clone(),
            torque_cmd_b_nm: adcs.torque_cmd_b_nm.clone(),
            torque_achieved_b_nm: adcs.torque_achieved_b_nm.clone(),
            mtq_dipole_cmd_b_a_m2: adcs.mtq_dipole_cmd_b_a_m2.clone(),
            wheel_count: adcs.wheel_count,
            wheel_momentum_nms: adcs.wheel_momentum_nms.clone(),
            wheel_torque_nm: adcs.wheel_torque_nm.clone(),
        },
        nav: NavSummaryDto {
            tick_count: response.nav.times_s.len(),
            update_count: response.nav.update_records.len(),
            dropout_count: response.nav.dropouts.len(),
        },
        sensors: response.sensors.iter().map(SensorDto::from_core).collect(),
    };

    let json = serde_json::to_value(&dto).map_err(CliError::from)?;
    Ok(OperationOutput {
        json,
        rows: Some(rows),
    })
}

#[cfg(test)]
mod tests {
    use native_core::{
        adcs::{SensorKind, SensorTelemetry, SensorTelemetryData},
        analysis::adcs::AdcsTelemetryView,
        dynamics::rpo::{RpoTelemetry, SafetyEventRecord},
    };

    use super::*;

    /// Sorted key list of a JSON object.
    fn sorted_keys(value: &Value) -> Vec<&str> {
        let mut keys: Vec<&str> = value
            .as_object()
            .expect("JSON object")
            .keys()
            .map(String::as_str)
            .collect();
        keys.sort_unstable();
        keys
    }

    /// Gyro + star-tracker chaser sensor channels (the RPO mirror of the
    /// ADCS sensors fixture: one valid gyro row, one dropped-out star row
    /// holding the identity seed).
    fn chaser_sensors() -> Vec<SensorTelemetry> {
        vec![
            SensorTelemetry {
                id: "imu".to_string(),
                kind: SensorKind::Gyro,
                times_s: vec![0.0],
                valid: vec![true],
                data: SensorTelemetryData::Gyro {
                    omega_meas_b_rad_s: vec![[0.011, 0.0, 0.0]],
                },
            },
            SensorTelemetry {
                id: "st".to_string(),
                kind: SensorKind::StarTracker,
                times_s: vec![0.0],
                valid: vec![false],
                data: SensorTelemetryData::StarTracker {
                    q_meas_bi: vec![[1.0, 0.0, 0.0, 0.0]],
                },
            },
        ]
    }

    /// A synthetic Captured response with one RcsFinite burn, one safety
    /// event, and full port channels shapes into the frozen M10 JSON:
    /// outcome `captured` with `t_capture_s`, burn kind `rcs_finite` with
    /// `duration_s`, one safety event, a capture summary, and rows carrying
    /// the port and passive-abort keys.
    #[test]
    fn captured_response_with_port_channels_shapes_the_m10_output() {
        use native_core::dynamics::rpo::{CaptureSummary, ViolationPolicy};

        let telemetry = RpoTelemetry {
            times_s: vec![0.0, 2.0],
            rel_position_lvlh_km: vec![[0.0, -0.5, 0.0], [0.0, -0.4, 0.0]],
            rel_velocity_lvlh_km_s: vec![[0.0, 0.05, 0.0], [0.0, 0.05, 0.0]],
            range_km: vec![0.5, 0.4],
            range_rate_km_s: vec![-0.05, -0.05],
            active_phase: vec![0, 0],
            target_r_i_km: vec![[7000.0, 0.0, 0.0]; 2],
            target_v_i_km_s: vec![[0.0, 7.5, 0.0]; 2],
            chaser_r_i_km: vec![[7000.0, -0.5, 0.0], [7000.0, -0.4, 0.0]],
            chaser_v_i_km_s: vec![[0.0, 7.55, 0.0]; 2],
            port_axial_offset_m: vec![500.0, 400.0],
            port_lateral_offset_m: vec![0.5, 0.4],
            port_closing_rate_m_s: vec![0.05, 0.04],
            port_misalignment_rad: vec![0.02, 0.01],
            port_roll_error_rad: vec![-0.01, -0.005],
            passive_abort_margin: vec![0.3, 0.2],
            safety_condition_ids: vec!["koz[0]".to_string()],
            safety_margins_flat: vec![0.3, 0.2],
        };
        let burn = native_core::dynamics::rpo::BurnRecord {
            t_s: 2.0,
            phase_index: 0,
            phase_name: "approach".to_string(),
            kind: BurnKind::RcsFinite,
            dv_lvlh_km_s: [0.0, 0.001, 0.0],
            dv_inertial_km_s: [0.0, 0.001, 0.0],
            dv_mag_km_s: 0.001,
            duration_s: 12.5,
        };
        let event = SafetyEventRecord {
            t_s: 2.0,
            condition_index: 0,
            condition_id: "koz[0]".to_string(),
            margin: 0.2,
            policy: ViolationPolicy::Log,
            kind: SafetyEventKind::RangeCrossing,
        };
        let response = RpoComponentRunResponse {
            telemetry,
            adcs: AdcsTelemetryView::default(),
            nav: Default::default(),
            sensors: chaser_sensors(),
            burns: vec![burn],
            transitions: vec![],
            safety_events: vec![event],
            capture: Some(CaptureSummary {
                captured: true,
                t_capture_s: Some(2.0),
                hold_entry_t_s: Some(0.0),
                last_violated: Some("lateral".to_string()),
            }),
            outcome: RpoRunOutcome::Captured { t_capture_s: 2.0 },
            total_dv_km_s: 0.001,
            t_final_s: 2.0,
            seed: 7,
        };

        let output = build_rpo_output(response).expect("synthetic response shapes");
        let body = &output.json;

        // Outcome mapping: captured + t_capture_s, no reason / violation
        // time keys.
        assert_eq!(body["outcome"], "captured");
        assert_eq!(body["t_capture_s"], 2.0);
        assert!(body.get("outcome_reason").is_none());
        assert!(body.get("t_violation_s").is_none());

        // Burn ledger: kind rcs_finite carrying the planned duration.
        let burns = body["burns"].as_array().expect("burns array");
        assert_eq!(burns.len(), 1);
        assert_eq!(burns[0]["kind"], "rcs_finite");
        assert_eq!(burns[0]["duration_s"], 12.5);

        // Safety events: one record with the frozen strings.
        let events = body["safety_events"].as_array().expect("events array");
        assert_eq!(events.len(), 1);
        assert_eq!(events[0]["condition_id"], "koz[0]");
        assert_eq!(events[0]["margin"], 0.2);
        assert_eq!(events[0]["policy"], "log");
        assert_eq!(events[0]["kind"], "range_crossing");

        // Capture summary present.
        assert_eq!(body["capture"]["captured"], true);
        assert_eq!(body["capture"]["t_capture_s"], 2.0);
        assert_eq!(body["capture"]["hold_entry_t_s"], 0.0);
        assert_eq!(body["capture"]["last_violated"], "lateral");

        // The attitude telemetry summary reuses the frozen ADCS telemetry
        // shape, including the commanded-dipole channel (empty = absent
        // serializes as []).
        assert_eq!(
            body["attitude_telemetry"]["mtq_dipole_cmd_b_a_m2"],
            serde_json::json!([]),
            "attitude_telemetry must carry the mtq_dipole_cmd_b_a_m2 key",
        );

        // PINNED sensors block on the RPO body: EXACTLY the ADCS
        // component's per-sensor shape (shared SensorDto) — the common
        // keys (`id`, `kind`, `times_s`, `valid`) plus exactly the
        // kind-specific measurement family, with the frozen kind strings.
        let sensors = body["sensors"].as_array().expect("sensors array");
        assert_eq!(sensors.len(), 2);
        let gyro = &sensors[0];
        assert_eq!(gyro["id"], "imu");
        assert_eq!(gyro["kind"], "gyro");
        let mut expected_gyro = vec!["id", "kind", "times_s", "valid", "omega_meas_b_rad_s"];
        expected_gyro.sort_unstable();
        assert_eq!(sorted_keys(gyro), expected_gyro);
        assert_eq!(gyro["valid"], serde_json::json!([true]));
        assert_eq!(
            gyro["omega_meas_b_rad_s"],
            serde_json::json!([[0.011, 0.0, 0.0]]),
        );
        let star = &sensors[1];
        assert_eq!(star["id"], "st");
        assert_eq!(star["kind"], "star_tracker");
        let mut expected_star = vec!["id", "kind", "times_s", "valid", "q_meas_bi"];
        expected_star.sort_unstable();
        assert_eq!(sorted_keys(star), expected_star);
        assert_eq!(star["valid"], serde_json::json!([false]));
        assert_eq!(
            star["q_meas_bi"],
            serde_json::json!([[1.0, 0.0, 0.0, 0.0]]),
            "the dropped-out star row holds the identity seed",
        );

        // The declared safety condition ids surface in the JSON body (the
        // per-row safety_margins column order).
        assert_eq!(
            body["safety_condition_ids"],
            serde_json::json!(["koz[0]"]),
            "safety_condition_ids must surface in the response body",
        );

        // Rows carry the frozen M9 keys plus the M10 port, passive-abort,
        // and safety-margin keys.
        let rows = output.rows.as_ref().expect("rows present");
        assert_eq!(rows.len(), 2);
        for (index, row) in rows.iter().enumerate() {
            for key in [
                "i",
                "t_s",
                "position_lvlh_km",
                "velocity_lvlh_km_s",
                "range_km",
                "range_rate_km_s",
                "phase_index",
                "port_axial_offset_m",
                "port_lateral_offset_m",
                "port_closing_rate_m_s",
                "port_misalignment_rad",
                "port_roll_error_rad",
                "passive_abort_margin",
                "safety_margins",
            ] {
                assert!(
                    row.get(key).is_some(),
                    "row {index} is missing the key '{key}'",
                );
            }
        }
        assert_eq!(rows[1]["port_axial_offset_m"], 400.0);
        assert_eq!(rows[1]["passive_abort_margin"], 0.2);
        // The sample-major flat margin channel unflattens onto the rows
        // (one entry per condition, in safety_condition_ids order).
        assert_eq!(rows[0]["safety_margins"], serde_json::json!([0.3]));
        assert_eq!(rows[1]["safety_margins"], serde_json::json!([0.2]));
        // The burn sample carries the delta-v keys.
        assert_eq!(rows[1]["dv_mag_km_s"], 0.001);
    }

    /// A M9-shaped response (no port channels, no passive abort, no safety
    /// events, no capture) keeps the frozen M9 row keys untouched and
    /// serializes `safety_events` as `[]` with `capture` skipped.
    #[test]
    fn m9_shaped_response_keeps_the_frozen_row_keys_untouched() {
        let telemetry = RpoTelemetry {
            times_s: vec![0.0],
            rel_position_lvlh_km: vec![[0.0, -0.5, 0.0]],
            rel_velocity_lvlh_km_s: vec![[0.0, 0.0, 0.0]],
            range_km: vec![0.5],
            range_rate_km_s: vec![0.0],
            active_phase: vec![0],
            target_r_i_km: vec![[7000.0, 0.0, 0.0]],
            target_v_i_km_s: vec![[0.0, 7.5, 0.0]],
            chaser_r_i_km: vec![[7000.0, -0.5, 0.0]],
            chaser_v_i_km_s: vec![[0.0, 7.5, 0.0]],
            ..Default::default()
        };
        let response = RpoComponentRunResponse {
            telemetry,
            adcs: AdcsTelemetryView::default(),
            nav: Default::default(),
            sensors: vec![],
            burns: vec![],
            transitions: vec![],
            safety_events: vec![],
            capture: None,
            outcome: RpoRunOutcome::SpanComplete,
            total_dv_km_s: 0.0,
            t_final_s: 0.0,
            seed: 1,
        };
        let output = build_rpo_output(response).expect("M9-shaped response shapes");
        assert_eq!(output.json["outcome"], "span_complete");
        assert!(output.json.get("capture").is_none());
        assert!(output.json.get("t_capture_s").is_none());
        assert!(
            output.json.get("safety_condition_ids").is_none(),
            "safety_condition_ids must be skipped when no conditions were declared",
        );
        assert_eq!(
            output.json["safety_events"],
            serde_json::json!([]),
            "safety_events must serialize as an empty array",
        );
        assert_eq!(
            output.json["sensors"],
            serde_json::json!([]),
            "no chaser sensors must serialize as an empty sensors array",
        );
        let row = &output.rows.as_ref().expect("rows present")[0];
        let mut keys: Vec<&str> = row
            .as_object()
            .expect("row object")
            .keys()
            .map(String::as_str)
            .collect();
        keys.sort_unstable();
        let mut expected = vec![
            "i",
            "t_s",
            "position_lvlh_km",
            "velocity_lvlh_km_s",
            "range_km",
            "range_rate_km_s",
            "phase_index",
        ];
        expected.sort_unstable();
        assert_eq!(
            keys, expected,
            "the frozen M9 row keys must stay untouched (no extra keys)",
        );
    }
}
