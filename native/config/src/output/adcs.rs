//! Serializable response DTOs for the `simulate-adcs` operation (owned by
//! the adcs-config-transport package).
//!
//! Mirrors the house pattern of `output/mod.rs`
//! (`build_propagation_output`): read the core response's public fields
//! into serde DTOs and surface per-sample rows through
//! `OperationOutput.rows` for ndjson emission. Optional telemetry channels
//! follow the frozen empty-equals-absent convention: an empty channel is
//! serialized as an empty array in the JSON body and OMITTED from the
//! ndjson rows.

use native_core::adcs::AocsSimulationResponse;
use serde::Serialize;
use serde_json::{Value, json};

use crate::{error::CliError, registry::OperationOutput};

/// Telemetry channels (frozen `AdcsTelemetryView` SoA contract,
/// `analysis/adcs/telemetry.rs`). Per-wheel flat channels are sample-major
/// (`[sample * wheel_count + wheel]`).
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

/// One guidance mode transition.
#[derive(Debug, Serialize)]
struct ModeTransitionDto {
    /// Transition time, seconds.
    time_s: f64,
    /// Mode name before the transition.
    from_mode: String,
    /// Mode name after the transition.
    to_mode: String,
}

/// One momentum desaturation event.
#[derive(Debug, Serialize)]
struct DesatEventDto {
    /// Desaturation start time, seconds.
    start_time_s: f64,
    /// Desaturation end time, seconds.
    end_time_s: f64,
    /// Total wheel momentum removed, N*m*s.
    delta_momentum_nms: f64,
}

/// Navigation telemetry (one row per control tick, no terminal row;
/// covariance-family channels empty = absent per the frozen convention).
#[derive(Debug, Serialize)]
struct NavDto {
    /// Control tick times, seconds.
    times_s: Vec<f64>,
    /// Estimated body-to-inertial quaternion per tick.
    q_est_bi: Vec<[f64; 4]>,
    /// Estimated body angular rate per tick, rad/s.
    omega_est_b_rad_s: Vec<[f64; 3]>,
    /// Estimated gyro bias per tick, rad/s (empty = absent).
    bias_est_rad_s: Vec<[f64; 3]>,
    /// Error-state covariance diagonal per tick (empty = absent).
    cov_diag: Vec<[f64; 6]>,
    /// True attitude error per tick, rad (empty = absent).
    attitude_err_rad: Vec<[f64; 3]>,
    /// Normalized estimation error squared per tick (empty = absent).
    nees: Vec<f64>,
    /// Number of sensor dropouts over the run.
    dropout_count: usize,
}

/// Full `simulate-adcs` response body.
#[derive(Debug, Serialize)]
struct AdcsResponseDto {
    /// Always `true` on success.
    ok: bool,
    /// Operation name (`"simulate-adcs"`).
    operation: &'static str,
    /// Master determinism seed the run used.
    seed: u64,
    /// Final simulation time, seconds.
    t_final_s: f64,
    /// Final truth state in the canonical flat layout order.
    final_state_flat: Vec<f64>,
    /// Number of control ticks run (the nav telemetry row count).
    tick_count: usize,
    /// Telemetry channels.
    telemetry: TelemetryDto,
    /// Guidance mode transitions.
    mode_transitions: Vec<ModeTransitionDto>,
    /// Momentum desaturation events.
    desat_events: Vec<DesatEventDto>,
    /// Navigation telemetry.
    nav: NavDto,
}

/// Shape a closed-loop AOCS simulation response into an operation output.
///
/// The JSON body carries the full telemetry SoA; the ndjson rows carry one
/// object per telemetry sample with the required channels (`i`, `t`,
/// `q_true`, `omega_true`, `q_ref`) plus each optional channel ONLY when
/// it is present (frozen empty-equals-absent convention). Per-wheel
/// momentum and torque rows carry `wheel_count` values sliced from the
/// sample-major flat channels.
pub fn build_adcs_output(response: AocsSimulationResponse) -> Result<OperationOutput, CliError> {
    let telemetry = &response.telemetry;
    let wheel_count = telemetry.wheel_count;

    let mut rows: Vec<Value> = Vec::with_capacity(telemetry.times_s.len());
    for (i, &t) in telemetry.times_s.iter().enumerate() {
        let mut row = json!({
            "i": i,
            "t": t,
            "q_true": telemetry.q_true_bi[i],
            "omega_true": telemetry.omega_true_b_rad_s[i],
            "q_ref": telemetry.q_ref_bi[i],
        });
        let fields = row.as_object_mut().expect("row is a JSON object");
        if !telemetry.omega_ref_b_rad_s.is_empty() {
            fields.insert("omega_ref".into(), json!(telemetry.omega_ref_b_rad_s[i]));
        }
        if !telemetry.torque_cmd_b_nm.is_empty() {
            fields.insert("torque_cmd".into(), json!(telemetry.torque_cmd_b_nm[i]));
        }
        if !telemetry.torque_achieved_b_nm.is_empty() {
            fields.insert(
                "torque_achieved".into(),
                json!(telemetry.torque_achieved_b_nm[i]),
            );
        }
        if !telemetry.wheel_momentum_nms.is_empty() {
            let momenta = &telemetry.wheel_momentum_nms[i * wheel_count..(i + 1) * wheel_count];
            fields.insert("wheel_momentum".into(), json!(momenta));
        }
        if !telemetry.wheel_torque_nm.is_empty() {
            let torques = &telemetry.wheel_torque_nm[i * wheel_count..(i + 1) * wheel_count];
            fields.insert("wheel_torque".into(), json!(torques));
        }
        rows.push(row);
    }

    let dto = AdcsResponseDto {
        ok: true,
        operation: "simulate-adcs",
        seed: response.seed,
        t_final_s: response.t_final_s,
        final_state_flat: response.final_state_flat.clone(),
        tick_count: response.nav.times_s.len(),
        telemetry: TelemetryDto {
            times_s: telemetry.times_s.clone(),
            q_true_bi: telemetry.q_true_bi.clone(),
            q_ref_bi: telemetry.q_ref_bi.clone(),
            omega_true_b_rad_s: telemetry.omega_true_b_rad_s.clone(),
            omega_ref_b_rad_s: telemetry.omega_ref_b_rad_s.clone(),
            torque_cmd_b_nm: telemetry.torque_cmd_b_nm.clone(),
            torque_achieved_b_nm: telemetry.torque_achieved_b_nm.clone(),
            wheel_count,
            wheel_momentum_nms: telemetry.wheel_momentum_nms.clone(),
            wheel_torque_nm: telemetry.wheel_torque_nm.clone(),
        },
        mode_transitions: telemetry
            .mode_transitions
            .iter()
            .map(|transition| ModeTransitionDto {
                time_s: transition.time_s,
                from_mode: transition.from_mode.clone(),
                to_mode: transition.to_mode.clone(),
            })
            .collect(),
        desat_events: telemetry
            .desat_events
            .iter()
            .map(|event| DesatEventDto {
                start_time_s: event.start_time_s,
                end_time_s: event.end_time_s,
                delta_momentum_nms: event.delta_momentum_nms,
            })
            .collect(),
        nav: NavDto {
            times_s: response.nav.times_s.clone(),
            q_est_bi: response.nav.q_est_bi.clone(),
            omega_est_b_rad_s: response.nav.omega_est_b_rad_s.clone(),
            bias_est_rad_s: response.nav.bias_est_rad_s.clone(),
            cov_diag: response.nav.cov_diag.clone(),
            attitude_err_rad: response.nav.attitude_err_rad.clone(),
            nees: response.nav.nees.clone(),
            dropout_count: response.nav.dropouts.len(),
        },
    };

    let json = serde_json::to_value(&dto).map_err(CliError::from)?;
    Ok(OperationOutput {
        json,
        rows: Some(rows),
    })
}
