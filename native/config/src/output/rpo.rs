//! Serializable response DTOs for the `simulate-rpo` operation (owned by
//! the rpo-config-transport package).
//!
//! Mirrors the house pattern of `output/adcs.rs` (`build_adcs_output`):
//! read the core response's public fields into serde DTOs and surface
//! per-sample rows through `OperationOutput.rows` for ndjson emission.
//! The chaser attitude telemetry summary reuses the frozen adcs
//! `TelemetryDto` shape (empty-equals-absent convention preserved); the
//! RPO relative-motion telemetry becomes the ndjson rows, one per sample,
//! with the delta-v keys added on burn samples.

use native_core::dynamics::rpo::{BurnKind, ExitReason, RpoRunOutcome, RpoSimulationResponse};
use serde::Serialize;
use serde_json::{Value, json};

use crate::{error::CliError, registry::OperationOutput};

/// Chaser attitude telemetry channels (frozen `AdcsTelemetryView` SoA
/// contract, `analysis/adcs/telemetry.rs`; the SAME shape as the
/// `simulate-adcs` telemetry body). Per-wheel flat channels are
/// sample-major (`[sample * wheel_count + wheel]`); optional channels
/// follow the frozen empty-equals-absent convention.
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
    /// How the burn was realized (`impulse` or `velocity_match`).
    kind: &'static str,
    /// Commanded delta-v in target LVLH axes, km/s.
    dv_lvlh_km_s: [f64; 3],
    /// Applied delta-v on inertial axes, km/s.
    dv_inertial_km_s: [f64; 3],
    /// Delta-v magnitude, km/s.
    dv_mag_km_s: f64,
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

/// Full `simulate-rpo` response body.
#[derive(Debug, Serialize)]
struct RpoResponseDto {
    /// Always `true` on success.
    ok: bool,
    /// Operation name (`"simulate-rpo"`).
    operation: &'static str,
    /// Master determinism seed the run used.
    seed: u64,
    /// Final simulation time, seconds.
    t_final_s: f64,
    /// How the run ended: `sequence_complete`, `span_complete`, or
    /// `aborted`.
    outcome: &'static str,
    /// Human-readable abort reason (present only when `outcome` is
    /// `aborted`).
    #[serde(skip_serializing_if = "Option::is_none")]
    outcome_reason: Option<String>,
    /// Total commanded delta-v magnitude, km/s.
    total_dv_km_s: f64,
    /// Executed-burn ledger, chronological.
    burns: Vec<BurnDto>,
    /// Phase transitions, chronological.
    phase_transitions: Vec<PhaseTransitionDto>,
    /// Final relative state (the last RPO telemetry row).
    final_relative_state: FinalRelativeStateDto,
    /// Chaser attitude telemetry summary (frozen adcs telemetry shape).
    attitude_telemetry: TelemetryDto,
    /// Navigation summary counts.
    nav: NavSummaryDto,
}

/// Serialize an [`ExitReason`] as a tagged JSON object.
fn exit_reason_json(reason: &ExitReason) -> Value {
    match reason {
        ExitReason::RuleSatisfied { rule_index } => {
            json!({ "type": "rule_satisfied", "rule_index": rule_index })
        }
        ExitReason::PhaseTimeout => json!({ "type": "phase_timeout" }),
        ExitReason::DvBudgetExceeded => json!({ "type": "dv_budget_exceeded" }),
    }
}

/// Shape a core RPO simulation response into the operation output (JSON
/// body plus per-sample ndjson rows).
///
/// The ndjson rows carry one object per RPO telemetry sample with the
/// frozen keys (`i`, `t_s`, `position_lvlh_km`, `velocity_lvlh_km_s`,
/// `range_km`, `range_rate_km_s`, `phase_index`); samples coinciding with
/// executed burns additionally carry `dv_lvlh_km_s` and `dv_mag_km_s`
/// (component-summed / magnitude-summed when several burns share a tick).
pub fn build_rpo_output(response: RpoSimulationResponse) -> Result<OperationOutput, CliError> {
    let telemetry = &response.telemetry;
    if telemetry.is_empty() {
        return Err(CliError::runtime(
            "simulate-rpo produced no telemetry samples (the recorder \
             guarantees at least the terminal sample)",
        ));
    }

    // Rows: one per RPO telemetry sample; burn samples carry the delta-v
    // keys. Burns are chronological and land exactly on tick times, so a
    // single forward cursor pairs them with rows.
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

    let (outcome, outcome_reason) = match &response.outcome {
        RpoRunOutcome::SequenceComplete => ("sequence_complete", None),
        RpoRunOutcome::SpanComplete => ("span_complete", None),
        RpoRunOutcome::Aborted { reason } => ("aborted", Some(reason.clone())),
    };

    let adcs = &response.adcs;
    let dto = RpoResponseDto {
        ok: true,
        operation: "simulate-rpo",
        seed: response.seed,
        t_final_s: response.t_final_s,
        outcome,
        outcome_reason,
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
                },
                dv_lvlh_km_s: burn.dv_lvlh_km_s,
                dv_inertial_km_s: burn.dv_inertial_km_s,
                dv_mag_km_s: burn.dv_mag_km_s,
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
        final_relative_state,
        attitude_telemetry: TelemetryDto {
            times_s: adcs.times_s.clone(),
            q_true_bi: adcs.q_true_bi.clone(),
            q_ref_bi: adcs.q_ref_bi.clone(),
            omega_true_b_rad_s: adcs.omega_true_b_rad_s.clone(),
            omega_ref_b_rad_s: adcs.omega_ref_b_rad_s.clone(),
            torque_cmd_b_nm: adcs.torque_cmd_b_nm.clone(),
            torque_achieved_b_nm: adcs.torque_achieved_b_nm.clone(),
            wheel_count: adcs.wheel_count,
            wheel_momentum_nms: adcs.wheel_momentum_nms.clone(),
            wheel_torque_nm: adcs.wheel_torque_nm.clone(),
        },
        nav: NavSummaryDto {
            tick_count: response.nav.times_s.len(),
            update_count: response.nav.update_records.len(),
            dropout_count: response.nav.dropouts.len(),
        },
    };

    let json = serde_json::to_value(&dto).map_err(CliError::from)?;
    Ok(OperationOutput {
        json,
        rows: Some(rows),
    })
}
