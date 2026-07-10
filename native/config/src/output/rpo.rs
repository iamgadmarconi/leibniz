//! Serializable response DTOs for the RPO component nested under `simulate`.
//!
//! The canonical JSON builder mirrors every core response field and reuses the
//! ADCS telemetry/navigation DTOs for the embedded chaser FSW record. The
//! optional NDJSON row projection is generated separately from the RPO
//! relative-motion series, with delta-v keys added on burn samples.

use native_core::dynamics::rpo::{
    BurnKind, ExitReason, RpoComponentRunResponse, RpoRunOutcome, RpoTelemetry, SafetyEventKind,
    ViolationPolicy,
};
use serde::Serialize;
use serde_json::{Value, json};

use super::adcs::{NavDto, SensorDto, TelemetryDto as AdcsTelemetryDto, nav_dto, telemetry_dto};
use crate::{
    error::CliError,
    registry::{OperationOutput, OutputProjection},
};

/// Complete RPO relative-motion telemetry SoA.
#[derive(Debug, Serialize)]
struct RpoTelemetryDto {
    times_s: Vec<f64>,
    rel_position_lvlh_km: Vec<[f64; 3]>,
    rel_velocity_lvlh_km_s: Vec<[f64; 3]>,
    range_km: Vec<f64>,
    range_rate_km_s: Vec<f64>,
    active_phase: Vec<usize>,
    target_r_i_km: Vec<[f64; 3]>,
    target_v_i_km_s: Vec<[f64; 3]>,
    chaser_r_i_km: Vec<[f64; 3]>,
    chaser_v_i_km_s: Vec<[f64; 3]>,
    port_axial_offset_m: Vec<f64>,
    port_lateral_offset_m: Vec<f64>,
    port_closing_rate_m_s: Vec<f64>,
    port_misalignment_rad: Vec<f64>,
    port_roll_error_rad: Vec<f64>,
    passive_abort_margin: Vec<Option<f64>>,
    safety_condition_ids: Vec<String>,
    safety_margins_flat: Vec<f64>,
}

/// One executed burn (delta-v ledger entry).
#[derive(Debug, Serialize)]
struct BurnDto {
    /// Burn time (tick boundary), seconds.
    t_s: f64,
    /// Index of the phase that commanded the burn.
    phase_index: usize,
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
    /// Index of the condition in the declared safety-condition list.
    condition_index: usize,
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

/// Provenance of the target attitude and angular rate consumed by RPO.
#[derive(Debug, Serialize)]
struct TargetAttitudeProvenanceDto {
    /// Stable source label.
    source: &'static str,
    /// Target simulation object id.
    object_id: String,
    /// Scripted override mode, present only for a scripted source.
    #[serde(skip_serializing_if = "Option::is_none")]
    mode: Option<String>,
}

/// Full RPO component response body.
#[derive(Debug, Serialize)]
struct RpoResponseDto {
    /// Target attitude/rate source selected by this run.
    target_attitude_provenance: TargetAttitudeProvenanceDto,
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
    /// Complete relative-motion telemetry.
    telemetry: RpoTelemetryDto,
    /// Executed-burn ledger, chronological.
    burns: Vec<BurnDto>,
    /// Phase transitions, chronological.
    phase_transitions: Vec<PhaseTransitionDto>,
    /// Safety event records, chronological (`[]` when none fired).
    safety_events: Vec<SafetyEventDto>,
    /// Capture summary (skipped when no docking config was declared).
    #[serde(skip_serializing_if = "Option::is_none")]
    capture: Option<CaptureSummaryDto>,
    /// Final relative state (the last RPO telemetry row).
    final_relative_state: FinalRelativeStateDto,
    /// Complete chaser attitude telemetry using the exact ADCS schema.
    adcs: AdcsTelemetryDto,
    /// Complete chaser navigation telemetry using the exact ADCS schema.
    nav: NavDto,
    /// Raw per-sensor measurement telemetry of the chaser's configured
    /// attitude sensors, one entry per sensor (empty = no sensors
    /// configured). This reuses the ADCS component's exact per-sensor
    /// schema. Sensor rows have their own due-tick grids and therefore do
    /// not join the optional RPO row projection.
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

/// The optional NDJSON rows carry one object per RPO telemetry sample with the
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
fn rpo_telemetry_dto(telemetry: &RpoTelemetry) -> RpoTelemetryDto {
    RpoTelemetryDto {
        times_s: telemetry.times_s.clone(),
        rel_position_lvlh_km: telemetry.rel_position_lvlh_km.clone(),
        rel_velocity_lvlh_km_s: telemetry.rel_velocity_lvlh_km_s.clone(),
        range_km: telemetry.range_km.clone(),
        range_rate_km_s: telemetry.range_rate_km_s.clone(),
        active_phase: telemetry.active_phase.clone(),
        target_r_i_km: telemetry.target_r_i_km.clone(),
        target_v_i_km_s: telemetry.target_v_i_km_s.clone(),
        chaser_r_i_km: telemetry.chaser_r_i_km.clone(),
        chaser_v_i_km_s: telemetry.chaser_v_i_km_s.clone(),
        port_axial_offset_m: telemetry.port_axial_offset_m.clone(),
        port_lateral_offset_m: telemetry.port_lateral_offset_m.clone(),
        port_closing_rate_m_s: telemetry.port_closing_rate_m_s.clone(),
        port_misalignment_rad: telemetry.port_misalignment_rad.clone(),
        port_roll_error_rad: telemetry.port_roll_error_rad.clone(),
        passive_abort_margin: telemetry.passive_abort_margin.clone(),
        safety_condition_ids: telemetry.safety_condition_ids.clone(),
        safety_margins_flat: telemetry.safety_margins_flat.clone(),
    }
}

fn rpo_response_dto(response: &RpoComponentRunResponse) -> Result<RpoResponseDto, CliError> {
    let telemetry = &response.telemetry;
    if telemetry.is_empty() {
        return Err(CliError::runtime(
            "RPO component produced no telemetry samples (the recorder guarantees at least the terminal sample)",
        ));
    }
    let last = telemetry.len() - 1;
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

    Ok(RpoResponseDto {
        target_attitude_provenance: TargetAttitudeProvenanceDto {
            source: response.target_attitude_provenance.source(),
            object_id: response.target_attitude_provenance.object_id().to_string(),
            mode: response
                .target_attitude_provenance
                .scripted_mode()
                .map(str::to_string),
        },
        seed: response.seed,
        t_final_s: response.t_final_s,
        outcome,
        outcome_reason,
        t_capture_s,
        t_violation_s,
        total_dv_km_s: response.total_dv_km_s,
        telemetry: rpo_telemetry_dto(telemetry),
        burns: response
            .burns
            .iter()
            .map(|burn| BurnDto {
                t_s: burn.t_s,
                phase_index: burn.phase_index,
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
                condition_index: event.condition_index,
                condition_id: event.condition_id.clone(),
                margin: event.margin,
                policy: policy_str(event.policy),
                kind: kind_str(event.kind),
            })
            .collect(),
        capture: response.capture.as_ref().map(|capture| CaptureSummaryDto {
            captured: capture.captured,
            t_capture_s: capture.t_capture_s,
            hold_entry_t_s: capture.hold_entry_t_s,
            last_violated: capture.last_violated.clone(),
        }),
        final_relative_state: FinalRelativeStateDto {
            t_s: telemetry.times_s[last],
            position_lvlh_km: telemetry.rel_position_lvlh_km[last],
            velocity_lvlh_km_s: telemetry.rel_velocity_lvlh_km_s[last],
            range_km: telemetry.range_km[last],
            range_rate_km_s: telemetry.range_rate_km_s[last],
            phase_index: telemetry.active_phase[last],
        },
        adcs: telemetry_dto(&response.adcs),
        nav: nav_dto(&response.nav),
        sensors: response.sensors.iter().map(SensorDto::from_core).collect(),
    })
}

/// Canonical, lossless RPO component payload shared by all transports.
pub fn rpo_response_value(response: &RpoComponentRunResponse) -> Result<Value, CliError> {
    serde_json::to_value(rpo_response_dto(response)?).map_err(CliError::from)
}

pub(crate) fn validate_rpo_rows(response: &RpoComponentRunResponse) -> Result<(), CliError> {
    let telemetry = &response.telemetry;
    if telemetry.is_empty() {
        return Err(CliError::runtime(
            "RPO component produced no telemetry samples (the recorder guarantees at least the terminal sample)",
        ));
    }
    telemetry.validate().map_err(CliError::from)
}

/// Number of rows in the optional RPO projection.
pub(crate) fn rpo_row_count(response: &RpoComponentRunResponse) -> usize {
    response.telemetry.len()
}

/// Construct one optional RPO row without materializing the surrounding row
/// stream. `burn_cursor` is source-local state and makes burn aggregation
/// linear across successive calls.
pub(crate) fn rpo_row(
    response: &RpoComponentRunResponse,
    i: usize,
    burn_cursor: &mut usize,
) -> Result<Value, CliError> {
    let telemetry = &response.telemetry;
    let has_port_channels = !telemetry.port_axial_offset_m.is_empty();
    let has_passive_abort = !telemetry.passive_abort_margin.is_empty();
    let safety_condition_count = telemetry.safety_condition_ids.len();
    let t = telemetry.times_s[i];
    let mut fields = serde_json::Map::with_capacity(15);
    fields.insert("i".into(), json!(i));
    fields.insert("t_s".into(), json!(t));
    fields.insert(
        "position_lvlh_km".into(),
        json!(telemetry.rel_position_lvlh_km[i]),
    );
    fields.insert(
        "velocity_lvlh_km_s".into(),
        json!(telemetry.rel_velocity_lvlh_km_s[i]),
    );
    fields.insert("range_km".into(), json!(telemetry.range_km[i]));
    fields.insert(
        "range_rate_km_s".into(),
        json!(telemetry.range_rate_km_s[i]),
    );
    fields.insert("phase_index".into(), json!(telemetry.active_phase[i]));
    if has_port_channels {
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
            .ok_or_else(|| CliError::runtime(format!(
                "RPO component telemetry safety_margins_flat is shorter than sample {i} times {safety_condition_count} conditions"
            )))?;
        fields.insert("safety_margins".into(), json!(margins));
    }
    let mut dv_lvlh = [0.0; 3];
    let mut dv_mag = 0.0;
    let mut burned = false;
    while *burn_cursor < response.burns.len() && response.burns[*burn_cursor].t_s <= t {
        let burn = &response.burns[*burn_cursor];
        if burn.t_s == t {
            for (axis, component) in dv_lvlh.iter_mut().zip(burn.dv_lvlh_km_s) {
                *axis += component;
            }
            dv_mag += burn.dv_mag_km_s;
            burned = true;
        }
        *burn_cursor += 1;
    }
    if burned {
        fields.insert("dv_lvlh_km_s".into(), json!(dv_lvlh));
        fields.insert("dv_mag_km_s".into(), json!(dv_mag));
    }
    Ok(Value::Object(fields))
}

/// Optional RPO row projection, generated independently from canonical JSON.
pub fn rpo_rows(response: &RpoComponentRunResponse) -> Result<Vec<Value>, CliError> {
    validate_rpo_rows(response)?;
    let mut burn_cursor = 0;
    (0..rpo_row_count(response))
        .map(|i| rpo_row(response, i, &mut burn_cursor))
        .collect()
}

pub fn build_rpo_output(
    response: RpoComponentRunResponse,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    match projection {
        OutputProjection::CanonicalJson => {
            rpo_response_value(&response).map(OperationOutput::single)
        }
        OutputProjection::NdjsonRows => {
            rpo_rows(&response).map(|rows| OperationOutput::row_stream(true, rows))
        }
    }
}

#[cfg(test)]
mod tests {
    use native_core::{
        adcs::{
            EstimatorUpdateRecord, NavTelemetry, SensorDropoutRecord, SensorKind, SensorTelemetry,
            SensorTelemetryData,
        },
        analysis::adcs::{AdcsTelemetryView, ModeTransitionRecord},
        dynamics::rpo::{PhaseTransitionRecord, RpoTelemetry, SafetyEventRecord},
    };

    use super::*;

    fn both_projections(response: RpoComponentRunResponse) -> OperationOutput {
        let mut canonical = build_rpo_output(response.clone(), OutputProjection::CanonicalJson)
            .expect("canonical output");
        let rows = build_rpo_output(response, OutputProjection::NdjsonRows).expect("row output");
        assert!(canonical.rows.is_none());
        canonical.rows = rows.rows;
        canonical
    }

    fn sorted_keys(value: &Value) -> Vec<&str> {
        let mut keys = value
            .as_object()
            .expect("JSON object")
            .keys()
            .map(String::as_str)
            .collect::<Vec<_>>();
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
            passive_abort_margin: vec![Some(0.3), None],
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
            target_attitude_provenance:
                native_core::dynamics::rpo::RpoTargetAttitudeProvenance::ScriptedOverride {
                    object_id: "target".to_string(),
                    mode: "lvlh_hold".to_string(),
                },
            telemetry,
            adcs: AdcsTelemetryView {
                mode_transitions: vec![ModeTransitionRecord {
                    time_s: 1.0,
                    from_mode: "hold".into(),
                    to_mode: "dock".into(),
                    q_from_bi: [0.1, 0.2, 0.3, 0.4],
                    q_to_bi: [0.5, 0.6, 0.7, 0.8],
                }],
                ..Default::default()
            },
            nav: NavTelemetry {
                update_records: vec![EstimatorUpdateRecord {
                    t_s: 1.0,
                    sensor: "star".into(),
                    innovation: vec![41.0],
                    s_diag: vec![42.0],
                    nis: 43.0,
                    accepted: true,
                }],
                dropouts: vec![SensorDropoutRecord {
                    t_s: 1.5,
                    sensor: "gyro".into(),
                }],
                ..Default::default()
            },
            sensors: chaser_sensors(),
            burns: vec![burn],
            transitions: vec![PhaseTransitionRecord {
                t_s: 2.0,
                from_phase: "approach".into(),
                to_phase: "capture".into(),
                reason: ExitReason::RuleSatisfied { rule_index: 4 },
            }],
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

        let output = both_projections(response);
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
        assert_eq!(burns[0]["phase_index"], 0);
        assert_eq!(burns[0]["duration_s"], 12.5);

        // Safety events: one record with the frozen strings.
        let events = body["safety_events"].as_array().expect("events array");
        assert_eq!(events.len(), 1);
        assert_eq!(events[0]["condition_index"], 0);
        assert_eq!(events[0]["condition_id"], "koz[0]");
        assert_eq!(events[0]["margin"], 0.2);
        assert_eq!(events[0]["policy"], "log");
        assert_eq!(events[0]["kind"], "range_crossing");

        // Capture summary present.
        assert_eq!(body["capture"]["captured"], true);
        assert_eq!(body["capture"]["t_capture_s"], 2.0);
        assert_eq!(body["capture"]["hold_entry_t_s"], 0.0);
        assert_eq!(body["capture"]["last_violated"], "lateral");
        // The embedded ADCS telemetry uses the canonical ADCS schema,
        // including the commanded-dipole channel (empty = absent serializes
        // as []).
        assert_eq!(
            body["adcs"]["mtq_dipole_cmd_b_a_m2"],
            serde_json::json!([]),
            "embedded ADCS telemetry must carry the mtq_dipole_cmd_b_a_m2 key",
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
            body["target_attitude_provenance"],
            serde_json::json!({
                "source": "scripted_override",
                "object_id": "target",
                "mode": "lvlh_hold",
            }),
        );

        // Every RPO telemetry channel, including inertial and port channels,
        // has a canonical JSON home.
        assert_eq!(
            sorted_keys(&body["telemetry"]),
            [
                "active_phase",
                "chaser_r_i_km",
                "chaser_v_i_km_s",
                "passive_abort_margin",
                "port_axial_offset_m",
                "port_closing_rate_m_s",
                "port_lateral_offset_m",
                "port_misalignment_rad",
                "port_roll_error_rad",
                "range_km",
                "range_rate_km_s",
                "rel_position_lvlh_km",
                "rel_velocity_lvlh_km_s",
                "safety_condition_ids",
                "safety_margins_flat",
                "target_r_i_km",
                "target_v_i_km_s",
                "times_s",
            ]
        );
        assert_eq!(
            body["telemetry"]["safety_condition_ids"],
            serde_json::json!(["koz[0]"]),
            "safety_condition_ids must surface in the response body",
        );
        assert_eq!(body["telemetry"]["target_r_i_km"][1][0], 7000.0);
        assert_eq!(body["adcs"]["mode_transitions"][0]["q_to_bi"][3], 0.8);
        assert_eq!(body["nav"]["update_records"][0]["nis"], 43.0);
        assert_eq!(body["nav"]["dropouts"][0]["sensor"], "gyro");
        assert_eq!(
            body["phase_transitions"][0]["reason"],
            serde_json::json!({"type": "rule_satisfied", "rule_index": 4})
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
        assert_eq!(rows[1]["passive_abort_margin"], Value::Null);
        // The sample-major flat margin channel unflattens onto the rows
        // (one entry per condition, in safety_condition_ids order).
        assert_eq!(rows[0]["safety_margins"], serde_json::json!([0.3]));
        assert_eq!(rows[1]["safety_margins"], serde_json::json!([0.2]));
        assert_eq!(
            body["telemetry"]["passive_abort_margin"][1],
            Value::Null,
            "a configured screen with no active keep-out zone is explicit null"
        );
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
            target_attitude_provenance:
                native_core::dynamics::rpo::RpoTargetAttitudeProvenance::AuthoritativeObjectState {
                    object_id: "target".to_string(),
                },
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
        let output = both_projections(response);
        assert_eq!(output.json["outcome"], "span_complete");
        assert_eq!(
            output.json["target_attitude_provenance"],
            serde_json::json!({
                "source": "authoritative_object_state",
                "object_id": "target",
            }),
        );
        assert!(output.json.get("capture").is_none());
        assert!(output.json.get("t_capture_s").is_none());
        assert_eq!(
            output.json["telemetry"]["safety_condition_ids"],
            serde_json::json!([]),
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
