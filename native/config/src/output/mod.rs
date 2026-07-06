//! Serializable response DTOs for config operation results.
//!
//! `native-core` result types carry no serde derives, so we mirror them here by
//! reading their public getters/fields. The trajectory is reshaped into rows of
//! length `dim()` via `state_at_index`, alongside the times and frame/metadata
//! mirrors. `propagate` uses the single-spacecraft view, while `simulate` keeps
//! the unified per-spacecraft result shape. The same per-sample rows are
//! surfaced through `OperationOutput.rows` for ndjson emission.

pub mod adcs;
pub mod assess;
pub mod rpo;

use native_core::{
    dynamics::{
        dynamics::perturbations::AccelDiagnostics,
        propagation::{
            EventOutcome, ManeuverExecutionReport, ManeuverOutcome, ManeuverOutcomeKind,
            ManeuverOutcomeStatus, PropagationResponse,
        },
        trajectory::Trajectory,
    },
    environment::frames::{Frame, FrameOrigin},
    simulation::SimulationRun,
};
use serde::Serialize;
use serde_json::{Value, json};

use crate::{error::CliError, registry::OperationOutput};

/// Top-level success envelope for `propagate`.
#[derive(Debug, Serialize)]
pub struct ResponseDto {
    /// Always `true` on success (per the IO contract).
    pub ok: bool,
    /// The operation that produced this response.
    pub operation: &'static str,
    /// Reshaped trajectory.
    pub trajectory: TrajectoryDto,
    /// Located/terminal event, when one fired.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub event: Option<EventDto>,
    /// Maneuver execution report, when a plan was applied.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub maneuver_report: Option<ManeuverReportDto>,
    /// Per-term acceleration diagnostics, when requested.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub accel_diagnostics: Option<AccelDiagnosticsDto>,
}

/// Top-level success envelope for unified `simulate`.
#[derive(Debug, Serialize)]
pub struct SimulationResponseDto {
    /// Always `true` on success.
    pub ok: bool,
    /// The operation that produced this response.
    pub operation: &'static str,
    /// Number of spacecraft results in this run.
    pub spacecraft_count: usize,
    /// Per-spacecraft telemetry, in request order.
    pub spacecraft: Vec<SpacecraftRunDto>,
}

/// Per-spacecraft simulation output.
#[derive(Debug, Serialize)]
pub struct SpacecraftRunDto {
    /// Stable spacecraft id from the request.
    pub id: String,
    /// Propagated trajectory for this spacecraft.
    pub trajectory: TrajectoryDto,
    /// Maneuver execution report, when a plan was executed.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub maneuver_report: Option<ManeuverReportDto>,
    /// ADCS/AOCS component telemetry, when this object included ADCS.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub adcs: Option<Value>,
    /// RPO/guidance component telemetry, when this object included RPO.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub rpo: Option<Value>,
}

/// Mirror of a [`Trajectory`]: times, per-sample state rows, frame and metadata.
#[derive(Debug, Serialize)]
pub struct TrajectoryDto {
    /// Number of samples.
    pub n_points: usize,
    /// State-vector dimension per sample.
    pub dim: usize,
    /// Sample times (propagation time scale).
    pub times: Vec<f64>,
    /// State rows, each of length `dim`.
    pub states: Vec<Vec<f64>>,
    /// Reference frame (origin + axes).
    pub frame: FrameDto,
    /// Non-frame metadata.
    pub metadata: TrajectoryMetadataDto,
}

/// Mirror of [`Frame`] (origin + axes), reduced to display strings.
#[derive(Debug, Serialize)]
pub struct FrameDto {
    /// Origin kind tag (`central_body`, `system_barycenter`, `opaque`, `sun`).
    pub origin_kind: &'static str,
    /// Origin display string.
    pub origin: String,
    /// Axes display string.
    pub axes: String,
}

/// Mirror of [`native_core::dynamics::trajectory::TrajectoryMetadata`].
#[derive(Debug, Serialize)]
pub struct TrajectoryMetadataDto {
    /// Ephemeris-time epoch, when dimensional.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub epoch_et: Option<f64>,
    /// State layout (debug-rendered enum name).
    pub state_layout: String,
    /// Accepted integrator steps.
    pub accepted_steps: usize,
    /// Rejected integrator steps.
    pub rejected_steps: usize,
}

/// Mirror of [`EventOutcome`].
#[derive(Debug, Serialize)]
pub struct EventDto {
    /// Event epoch.
    pub time: f64,
    /// State at the event.
    pub state: Vec<f64>,
    /// Zero-crossing edge (`rising`, `falling`, `at_surface`).
    pub edge: &'static str,
    /// Switching-function value at the refined event time.
    pub value: f64,
}

/// Mirror of [`ManeuverExecutionReport`].
#[derive(Debug, Serialize)]
pub struct ManeuverReportDto {
    /// Per-command outcomes.
    pub outcomes: Vec<ManeuverOutcomeDto>,
    /// Total executed delta-V magnitude (m/s).
    pub executed_delta_v_mps: f64,
    /// Number of commands that could not be resolved.
    pub unresolved_command_count: usize,
}

/// Mirror of [`ManeuverOutcome`].
#[derive(Debug, Serialize)]
pub struct ManeuverOutcomeDto {
    /// Index of the command in the plan.
    pub command_index: usize,
    /// Kind tag (`impulsive`, `finite`).
    pub kind: &'static str,
    /// Status tag (`executed`, `unresolved`, `skipped`).
    pub status: &'static str,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub scheduled_epoch_et: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub executed_epoch_et: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub completed_epoch_et: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub delta_v_mps: Option<[f64; 3]>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub mass_delta_kg: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub message: Option<String>,
}

/// Mirror of [`AccelDiagnostics`].
#[derive(Debug, Serialize)]
pub struct AccelDiagnosticsDto {
    /// Sample times.
    pub sample_times: Vec<f64>,
    /// Per-term identifiers.
    pub term_ids: Vec<String>,
    /// Flattened term acceleration values (row-major over samples x terms x 3).
    pub values_flat: Vec<f64>,
}

fn frame_dto(frame: &Frame) -> FrameDto {
    let origin_kind = match &frame.origin {
        FrameOrigin::CentralBody(_) => "central_body",
        FrameOrigin::SystemBarycenter { .. } => "system_barycenter",
        FrameOrigin::Opaque(_) => "opaque",
        FrameOrigin::Sun => "sun",
        // `FrameOrigin` is `#[non_exhaustive]`; future origins are reported as "other".
        _ => "other",
    };
    FrameDto {
        origin_kind,
        origin: frame.origin.to_string(),
        axes: frame.axes.to_string(),
    }
}

pub(crate) fn trajectory_dto(trajectory: &Trajectory) -> Result<TrajectoryDto, CliError> {
    let n_points = trajectory.n_points();
    let dim = trajectory.dim();
    let times = trajectory.times().to_vec();

    let mut states = Vec::with_capacity(n_points);
    for i in 0..n_points {
        let row = trajectory
            .state_at_index(i)
            .map_err(|e| CliError::from(e).at("/result/trajectory"))?;
        states.push(row.to_vec());
    }

    let metadata = trajectory.metadata();
    Ok(TrajectoryDto {
        n_points,
        dim,
        times,
        states,
        frame: frame_dto(trajectory.frame()),
        metadata: TrajectoryMetadataDto {
            epoch_et: metadata.epoch_et,
            state_layout: format!("{:?}", metadata.state_layout),
            accepted_steps: metadata.accepted_steps,
            rejected_steps: metadata.rejected_steps,
        },
    })
}

fn edge_str(edge: native_core::dynamics::events::EventEdge) -> &'static str {
    use native_core::dynamics::events::EventEdge;
    match edge {
        EventEdge::Rising => "rising",
        EventEdge::Falling => "falling",
        EventEdge::AtSurface => "at_surface",
    }
}

fn event_dto(event: &EventOutcome) -> EventDto {
    EventDto {
        time: event.time,
        state: event.state.clone(),
        edge: edge_str(event.edge),
        value: event.value,
    }
}

fn outcome_kind_str(kind: ManeuverOutcomeKind) -> &'static str {
    match kind {
        ManeuverOutcomeKind::Impulsive => "impulsive",
        ManeuverOutcomeKind::Finite => "finite",
    }
}

fn outcome_status_str(status: ManeuverOutcomeStatus) -> &'static str {
    match status {
        ManeuverOutcomeStatus::Executed => "executed",
        ManeuverOutcomeStatus::Unresolved => "unresolved",
        ManeuverOutcomeStatus::Skipped => "skipped",
    }
}

fn outcome_dto(outcome: &ManeuverOutcome) -> ManeuverOutcomeDto {
    ManeuverOutcomeDto {
        command_index: outcome.command_index,
        kind: outcome_kind_str(outcome.kind),
        status: outcome_status_str(outcome.status),
        scheduled_epoch_et: outcome.scheduled_epoch_et,
        executed_epoch_et: outcome.executed_epoch_et,
        completed_epoch_et: outcome.completed_epoch_et,
        delta_v_mps: outcome.delta_v_mps,
        mass_delta_kg: outcome.mass_delta_kg,
        message: outcome.message.clone(),
    }
}

fn maneuver_report_dto(report: &ManeuverExecutionReport) -> ManeuverReportDto {
    ManeuverReportDto {
        outcomes: report.outcomes.iter().map(outcome_dto).collect(),
        executed_delta_v_mps: report.executed_delta_v_mps,
        unresolved_command_count: report.unresolved_command_count,
    }
}

fn accel_diagnostics_dto(diag: &AccelDiagnostics) -> AccelDiagnosticsDto {
    AccelDiagnosticsDto {
        sample_times: diag.sample_times.clone(),
        term_ids: diag.term_ids.clone(),
        values_flat: diag.values_flat.clone(),
    }
}

/// Build an [`OperationOutput`] from a [`PropagationResponse`].
///
/// The full object goes in `OperationOutput.json`; per-sample trajectory rows
/// (each `{i, t, state}`) populate `OperationOutput.rows` for ndjson output.
pub fn build_propagation_output(
    response: PropagationResponse,
) -> Result<OperationOutput, CliError> {
    let trajectory = trajectory_dto(&response.trajectory)?;

    // Per-sample rows for ndjson: index, time, and the state vector.
    let rows: Vec<Value> = trajectory
        .times
        .iter()
        .zip(trajectory.states.iter())
        .enumerate()
        .map(|(i, (t, state))| json!({ "i": i, "t": t, "state": state }))
        .collect();

    let dto = ResponseDto {
        ok: true,
        operation: "propagate",
        trajectory,
        event: response.event.as_ref().map(event_dto),
        maneuver_report: response.maneuver_report.as_ref().map(maneuver_report_dto),
        accel_diagnostics: response
            .accel_diagnostics
            .as_ref()
            .map(accel_diagnostics_dto),
    };

    let json = serde_json::to_value(&dto).map_err(CliError::from)?;
    Ok(OperationOutput {
        json,
        rows: Some(rows),
    })
}

fn trajectory_rows(spacecraft_id: Option<&str>, trajectory: &TrajectoryDto) -> Vec<Value> {
    trajectory
        .times
        .iter()
        .zip(trajectory.states.iter())
        .enumerate()
        .map(|(i, (t, state))| match spacecraft_id {
            Some(id) => json!({ "spacecraft_id": id, "i": i, "t": t, "state": state }),
            None => json!({ "i": i, "t": t, "state": state }),
        })
        .collect()
}

fn nested_component_output(
    spacecraft_id: &str,
    component: &'static str,
    mut output: OperationOutput,
    rows: &mut Vec<Value>,
) -> Result<Value, CliError> {
    if let Some(component_rows) = output.rows.take() {
        for mut row in component_rows {
            if let Value::Object(fields) = &mut row {
                fields.insert("spacecraft_id".into(), json!(spacecraft_id));
                fields.insert("component".into(), json!(component));
            }
            rows.push(row);
        }
    }
    if let Value::Object(fields) = &mut output.json {
        fields.remove("ok");
        fields.remove("operation");
    }
    Ok(output.json)
}

/// Build the canonical `simulate` output from a unified core run.
pub fn build_simulation_output(run: SimulationRun) -> Result<OperationOutput, CliError> {
    let mut rows = Vec::new();
    let mut spacecraft = Vec::with_capacity(run.spacecraft().len());

    for object in run.spacecraft() {
        let id = object.id().as_str().to_string();
        let trajectory = trajectory_dto(object.trajectory())?;
        rows.extend(trajectory_rows(Some(&id), &trajectory));
        let adcs = object
            .adcs()
            .cloned()
            .map(adcs::build_adcs_output)
            .transpose()?
            .map(|output| nested_component_output(&id, "adcs", output, &mut rows))
            .transpose()?;
        let rpo = object
            .rpo()
            .cloned()
            .map(rpo::build_rpo_output)
            .transpose()?
            .map(|output| nested_component_output(&id, "rpo", output, &mut rows))
            .transpose()?;
        spacecraft.push(SpacecraftRunDto {
            id,
            trajectory,
            maneuver_report: object.maneuver_report().map(maneuver_report_dto),
            adcs,
            rpo,
        });
    }

    let dto = SimulationResponseDto {
        ok: true,
        operation: "simulate",
        spacecraft_count: spacecraft.len(),
        spacecraft,
    };
    let json = serde_json::to_value(&dto).map_err(CliError::from)?;
    Ok(OperationOutput {
        json,
        rows: Some(rows),
    })
}

/// Build the existing single-spacecraft `propagate` output shape from a
/// unified core simulation run.
pub fn build_propagation_output_from_simulation(
    run: SimulationRun,
) -> Result<OperationOutput, CliError> {
    let [object] = run.spacecraft() else {
        return Err(CliError::runtime(format!(
            "propagate expected exactly one spacecraft result, got {}",
            run.spacecraft().len()
        ))
        .at("/result/spacecraft"));
    };

    let trajectory = trajectory_dto(object.trajectory())?;
    let rows = trajectory_rows(None, &trajectory);
    let dto = ResponseDto {
        ok: true,
        operation: "propagate",
        trajectory,
        event: None,
        maneuver_report: object.maneuver_report().map(maneuver_report_dto),
        accel_diagnostics: None,
    };
    let json = serde_json::to_value(&dto).map_err(CliError::from)?;
    Ok(OperationOutput {
        json,
        rows: Some(rows),
    })
}
