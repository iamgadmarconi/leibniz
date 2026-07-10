//! Serializable response DTOs for config operation results.
//!
//! `native-core` result types carry no serde derives, so we mirror them here by
//! reading their public getters/fields. The trajectory is reshaped into rows of
//! length `dim()` via `state_at_index`, alongside the times and frame/metadata
//! mirrors. The unified `simulate` response keeps the per-spacecraft result
//! shape. Its canonical JSON and NDJSON rows are independent projections so a
//! caller materializes only the selected transport shape.

pub mod adcs;
pub mod assess;
pub mod rpo;

use std::collections::BTreeMap;

use native_core::{
    dynamics::{
        dynamics::perturbations::AccelDiagnostics,
        propagation::{
            EventOutcome, ManeuverExecutionReport, ManeuverOutcome, ManeuverOutcomeKind,
        },
        trajectory::Trajectory,
    },
    environment::frames::{Frame, FrameOrigin},
    mission::spacecraft::{FrameSemantics, SpacecraftState, TimeTag},
    simulation::{
        ComponentOutput, ObjectStateLayoutDescriptor, ObjectStateSample, SimulationRun,
        SpacecraftRun, StateRecordMetadata,
    },
};
use serde::Serialize;
use serde_json::{Value, json};

use crate::{
    error::CliError,
    registry::{OperationOutput, OutputProjection},
};

/// Top-level success envelope for unified `simulate`.
#[derive(Debug, Serialize)]
pub struct SimulationResponseDto {
    /// Always `true` on success.
    pub ok: bool,
    /// The operation that produced this response.
    pub operation: &'static str,
    /// Number of spacecraft results in this run.
    pub spacecraft_count: usize,
    /// Complete transport-neutral run record, flattened for the existing CLI
    /// response envelope.
    #[serde(flatten)]
    pub run: SimulationRunDto,
}

/// Complete, versioned serialized form of one [`SimulationRun`].
///
/// This record contains no CLI success/operation metadata and is therefore
/// shared unchanged by every transport projection.
#[derive(Debug, Serialize)]
pub struct SimulationRunDto {
    /// Version of the complete serialized [`SimulationRun`] contract.
    pub schema_version: &'static str,
    /// Canonical run schedule. A spacecraft that terminates early reports its
    /// shorter physical span through `valid_until_s`; peers retain this grid.
    pub time_grid_s: Vec<f64>,
    /// Per-spacecraft telemetry, in request order.
    pub spacecraft: Vec<SpacecraftRunDto>,
}

/// Per-spacecraft simulation output.
#[derive(Debug, Serialize)]
pub struct SpacecraftRunDto {
    /// Stable spacecraft id from the request.
    pub id: String,
    /// Inclusive time through which this lane's physical state is valid.
    pub valid_until_s: Option<f64>,
    /// Propagated trajectory produced by this spacecraft's lane dynamics.
    pub trajectory: Option<TrajectoryDto>,
    /// Located/terminal event, when one fired.
    pub event: Option<EventDto>,
    /// Maneuver execution report, when a plan was executed.
    pub maneuver_report: Option<ManeuverReportDto>,
    /// Per-term acceleration diagnostics, when requested.
    pub accel_diagnostics: Option<AccelDiagnosticsDto>,
    /// Per-term body-frame torque diagnostics, when requested.
    pub torque_diagnostics: Option<TorqueDiagnosticsDto>,
    /// Metadata and provenance for every committed kernel state record.
    pub state_records: Vec<StateRecordDto>,
    /// Authoritative typed object-state history for this lane.
    pub object_state_samples: Vec<ObjectStateSampleDto>,
    /// Stable block layout shared by every authoritative state sample.
    pub object_state_layout: ObjectStateLayoutDto,
    /// Component telemetry keyed by component id.
    pub components: BTreeMap<String, Value>,
}

/// Generic component output envelope keyed by component id.
#[derive(Debug, Serialize)]
pub struct ComponentOutputDto {
    /// Stable component id from the request.
    pub id: String,
    /// Stable component family.
    pub kind: &'static str,
    /// Primary state channel written by this output.
    pub channel: &'static str,
    /// Stable wire tag for the payload stored by the kernel.
    pub payload_type: String,
    /// Component-native serialized output payload.
    pub payload: Value,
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
    /// State-derivative rows, when retained by the integrator.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub derivatives: Option<Vec<Vec<f64>>>,
    /// Stable unit-system tag (`dimensional_km`, `nondimensional`, `unknown`).
    pub units: &'static str,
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
    /// Stable state-layout tag.
    pub state_layout: &'static str,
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
    /// Status tag (`executed`, `incomplete`, `unresolved`, `skipped`).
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
    /// Stable unit policy for every acceleration vector.
    pub units: &'static str,
    /// Stable source of diagnostic samples.
    pub sample_source: &'static str,
    /// Sample times.
    pub sample_times: Vec<f64>,
    /// Per-term identifiers.
    pub term_ids: Vec<String>,
    /// Flattened term acceleration values (row-major over samples x terms x 3).
    pub values_flat: Vec<f64>,
    /// Sample-major, term-major atmosphere-density provenance.
    pub density_provenance: Vec<Option<String>>,
    /// Optional display-frame annotation. Core run diagnostics are emitted in
    /// their trajectory frame and therefore leave this transport annotation
    /// unset.
    pub frame: Option<String>,
}

/// Mirror of rigid-body [`native_core::dynamics::attitude::torques::TorqueDiagnostics`].
#[derive(Debug, Serialize)]
pub struct TorqueDiagnosticsDto {
    /// Stable unit policy for every body-frame torque vector.
    pub units: &'static str,
    /// Stable source of diagnostic samples.
    pub sample_source: &'static str,
    /// Sample times.
    pub sample_times: Vec<f64>,
    /// Per-term identifiers.
    pub term_ids: Vec<String>,
    /// Sample-major, term-major xyz triplets.
    pub values_flat: Vec<f64>,
    /// Sample-major, term-major density-source provenance.
    pub density_provenance: Vec<Option<String>>,
}

/// Stable descriptor of one authoritative object-state vector.
#[derive(Debug, Clone, Serialize)]
pub struct ObjectStateLayoutDto {
    pub name: &'static str,
    pub dim: usize,
    pub position_offset: Option<usize>,
    pub velocity_offset: Option<usize>,
    pub mass_index: Option<usize>,
    pub quat_offset: Option<usize>,
    pub omega_offset: Option<usize>,
    pub wheel_offset: Option<usize>,
    pub gimbal_offset: Option<usize>,
    pub wheel_count: usize,
    pub gimbal_count: usize,
}

/// Tagged time carried by one typed object state.
#[derive(Debug, Serialize)]
pub struct ObjectStateTimeDto {
    pub kind: &'static str,
    pub value: f64,
}

/// Exact frame name and semantics carried by one typed object state.
#[derive(Debug, Serialize)]
pub struct ObjectStateFrameDto {
    pub name: String,
    pub semantics: &'static str,
}

/// Typed object state embedded in an authoritative trace sample.
#[derive(Debug, Serialize)]
pub struct TypedObjectStateDto {
    pub time: ObjectStateTimeDto,
    pub frame: ObjectStateFrameDto,
    pub layout: &'static str,
    pub state_vector: Vec<f64>,
}

/// One authoritative lane state sample.
#[derive(Debug, Serialize)]
pub struct ObjectStateSampleDto {
    pub sample_index: usize,
    pub time_s: f64,
    pub state: TypedObjectStateDto,
}

/// One generic state-record metadata entry with write provenance.
#[derive(Debug, Serialize)]
pub struct StateRecordDto {
    pub channel: &'static str,
    pub component_id: Option<String>,
    pub quantity: String,
    pub payload_type: String,
    pub producer_component_id: String,
    pub producer_phase: &'static str,
    pub write_stage: &'static str,
    pub tick_index: Option<usize>,
    pub time_s: Option<f64>,
    pub history_index: usize,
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
    let derivatives = trajectory.derivatives_flat().map(|flat| {
        flat.chunks_exact(dim)
            .map(<[f64]>::to_vec)
            .collect::<Vec<_>>()
    });

    let metadata = trajectory.metadata();
    Ok(TrajectoryDto {
        n_points,
        dim,
        times,
        states,
        derivatives,
        frame: frame_dto(trajectory.frame()),
        units: trajectory.units().wire_tag(),
        metadata: TrajectoryMetadataDto {
            epoch_et: metadata.epoch_et,
            state_layout: metadata.state_layout.wire_tag(),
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

fn outcome_dto(outcome: &ManeuverOutcome) -> ManeuverOutcomeDto {
    ManeuverOutcomeDto {
        command_index: outcome.command_index,
        kind: outcome_kind_str(outcome.kind),
        status: outcome.status.wire_tag(),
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
        units: "model_acceleration_units",
        sample_source: "propagation_output_samples",
        sample_times: diag.sample_times().to_vec(),
        term_ids: diag.term_ids().to_vec(),
        values_flat: diag.values_flat().to_vec(),
        density_provenance: diag
            .density_provenance()
            .iter()
            .map(|provenance| provenance.as_ref().map(ToString::to_string))
            .collect(),
        frame: None,
    }
}

fn torque_diagnostics_dto(
    diagnostics: &native_core::dynamics::attitude::torques::TorqueDiagnostics,
) -> TorqueDiagnosticsDto {
    TorqueDiagnosticsDto {
        units: "N*m_body",
        sample_source: "propagation_output_samples",
        sample_times: diagnostics.sample_times().to_vec(),
        term_ids: diagnostics.term_ids().to_vec(),
        values_flat: diagnostics.values_flat().to_vec(),
        density_provenance: diagnostics
            .density_provenance()
            .iter()
            .map(|provenance| provenance.as_ref().map(ToString::to_string))
            .collect(),
    }
}

fn object_state_layout_dto(layout: &ObjectStateLayoutDescriptor) -> ObjectStateLayoutDto {
    ObjectStateLayoutDto {
        name: layout.name(),
        dim: layout.dim(),
        position_offset: layout.position_offset(),
        velocity_offset: layout.velocity_offset(),
        mass_index: layout.mass_index(),
        quat_offset: layout.quat_offset(),
        omega_offset: layout.omega_offset(),
        wheel_offset: layout.wheel_offset(),
        gimbal_offset: layout.gimbal_offset(),
        wheel_count: layout.wheel_count(),
        gimbal_count: layout.gimbal_count(),
    }
}

pub(crate) fn time_tag_dto(time: &TimeTag) -> ObjectStateTimeDto {
    match time {
        TimeTag::EphemerisTime(value) => ObjectStateTimeDto {
            kind: "ephemeris_time",
            value: *value,
        },
        TimeTag::RelativeSeconds(value) => ObjectStateTimeDto {
            kind: "relative_seconds",
            value: *value,
        },
        TimeTag::Nondimensional(value) => ObjectStateTimeDto {
            kind: "nondimensional",
            value: *value,
        },
    }
}

pub(crate) fn frame_semantics_str(semantics: FrameSemantics) -> &'static str {
    match semantics {
        FrameSemantics::PhysicalCartesian => "physical_cartesian",
        FrameSemantics::RotatingNondimensional => "rotating_nondimensional",
        FrameSemantics::HamiltonianCanonical => "hamiltonian_canonical",
    }
}

fn typed_object_state_dto(
    state: &SpacecraftState,
    layout: &ObjectStateLayoutDescriptor,
    state_vector: Vec<f64>,
) -> TypedObjectStateDto {
    TypedObjectStateDto {
        time: time_tag_dto(state.time()),
        frame: ObjectStateFrameDto {
            name: state.frame().name().to_string(),
            semantics: frame_semantics_str(state.frame().semantics()),
        },
        layout: layout.name(),
        state_vector,
    }
}

fn object_state_sample_dto(
    sample: &ObjectStateSample,
    layout: &ObjectStateLayoutDescriptor,
) -> Result<ObjectStateSampleDto, CliError> {
    let state_vector = sample.state.to_state_vector();
    if state_vector.len() != layout.dim() {
        return Err(CliError::config(format!(
            "object-state sample {} has vector dimension {}, expected {} from lane layout '{}'",
            sample.sample_index,
            state_vector.len(),
            layout.dim(),
            layout.name(),
        ))
        .at("/result/object_state_samples"));
    }
    Ok(ObjectStateSampleDto {
        sample_index: sample.sample_index,
        time_s: sample.time_s,
        state: typed_object_state_dto(&sample.state, layout, state_vector),
    })
}

/// Canonical value for one authoritative object-state sample. Typed bindings
/// call this helper so the value-bearing vector has one transport home.
pub fn object_state_sample_value(
    sample: &ObjectStateSample,
    layout: &ObjectStateLayoutDescriptor,
) -> Result<Value, CliError> {
    serde_json::to_value(object_state_sample_dto(sample, layout)?).map_err(CliError::from)
}

fn state_record_dto(record: StateRecordMetadata<'_>) -> StateRecordDto {
    let provenance = record.provenance();
    StateRecordDto {
        channel: record.channel().as_str(),
        component_id: record.component_id().map(str::to_string),
        quantity: record.quantity().to_string(),
        payload_type: record.payload_wire_tag().as_str().to_string(),
        producer_component_id: provenance.component_id.to_string(),
        producer_phase: provenance.phase.as_str(),
        write_stage: provenance.stage.as_str(),
        tick_index: provenance.tick_index,
        time_s: provenance.time_s,
        history_index: record.history_index(),
    }
}

fn authoritative_state_trace_dtos(
    object: &SpacecraftRun,
) -> Result<
    (
        Vec<StateRecordDto>,
        Vec<ObjectStateSampleDto>,
        ObjectStateLayoutDto,
    ),
    CliError,
> {
    let object_id = object.id().as_str();
    let layout = object.object_state_layout().ok_or_else(|| {
        CliError::config(format!(
            "completed simulation lane '{object_id}' has no authoritative object-state samples"
        ))
        .at("/result/object_state_samples")
    })?;
    let mut object_state_samples = Vec::with_capacity(object.object_state_sample_count());
    for (expected_index, sample) in object.object_state_samples_iter().enumerate() {
        if sample.sample_index != expected_index {
            return Err(CliError::config(format!(
                "simulation lane '{object_id}' object-state sample index {} is not aligned with history position {expected_index}",
                sample.sample_index,
            ))
            .at("/result/object_state_samples"));
        }
        object_state_samples.push(object_state_sample_dto(sample, &layout)?);
    }

    let state_records: Vec<_> = object.state_record_index().map(state_record_dto).collect();
    let object_state_records: Vec<_> = state_records
        .iter()
        .filter(|record| record.channel == "object_state" && record.quantity == "object_state")
        .collect();
    if object_state_records.len() != object_state_samples.len()
        || object_state_records
            .iter()
            .enumerate()
            .any(|(index, record)| record.history_index != index)
    {
        return Err(CliError::config(format!(
            "simulation lane '{object_id}' authoritative samples and object-state provenance records are not one-to-one"
        ))
        .at("/result/state_records"));
    }

    Ok((
        state_records,
        object_state_samples,
        object_state_layout_dto(&layout),
    ))
}

fn render_component_payload(component: &ComponentOutput) -> Result<Value, CliError> {
    match component {
        ComponentOutput::Adcs { response, .. } => adcs::adcs_response_value(response),
        ComponentOutput::Rpo { response, .. } => rpo::rpo_response_value(response),
    }
}

/// Canonical component envelope reused by config, CLI, and typed bindings.
pub fn component_output_value(component: &ComponentOutput) -> Result<Value, CliError> {
    let payload = render_component_payload(component)?;
    let mut envelope = serde_json::Map::with_capacity(5);
    envelope.insert(
        "id".into(),
        Value::String(component.component_id().to_string()),
    );
    envelope.insert(
        "kind".into(),
        Value::String(component.kind().as_str().to_string()),
    );
    envelope.insert(
        "channel".into(),
        Value::String(component.channel().as_str().to_string()),
    );
    envelope.insert(
        "payload_type".into(),
        Value::String(component.wire_payload_tag().to_string()),
    );
    // Move the already-materialized payload tree into its envelope. Calling
    // `serde_json::to_value` on an envelope containing a `Value` would clone
    // the entire telemetry tree once more.
    envelope.insert("payload".into(), payload);
    Ok(Value::Object(envelope))
}

fn spacecraft_run_dto(object: &SpacecraftRun) -> Result<SpacecraftRunDto, CliError> {
    let id = object.id().as_str().to_string();
    let trajectory = object.trajectory().map(trajectory_dto).transpose()?;
    let mut components = BTreeMap::new();
    for (component_id, component) in object.components() {
        let value = component_output_value(component)?;
        components.insert(component_id.clone(), value);
    }
    let (state_records, object_state_samples, object_state_layout) =
        authoritative_state_trace_dtos(object)?;
    Ok(SpacecraftRunDto {
        id,
        valid_until_s: object.valid_until_s(),
        trajectory,
        event: object.event().map(event_dto),
        maneuver_report: object.maneuver_report().map(maneuver_report_dto),
        accel_diagnostics: object.accel_diagnostics().map(accel_diagnostics_dto),
        torque_diagnostics: object.torque_diagnostics().map(torque_diagnostics_dto),
        state_records,
        object_state_samples,
        object_state_layout,
        components,
    })
}

/// Canonical transport value for one spacecraft result without materializing
/// the complete multi-lane run envelope.
pub fn spacecraft_run_value(object: &SpacecraftRun) -> Result<Value, CliError> {
    serde_json::to_value(spacecraft_run_dto(object)?).map_err(CliError::from)
}

fn build_simulation_response_dto(run: &SimulationRun) -> Result<SimulationResponseDto, CliError> {
    let spacecraft = run
        .spacecraft()
        .iter()
        .map(spacecraft_run_dto)
        .collect::<Result<Vec<_>, _>>()?;

    Ok(SimulationResponseDto {
        ok: true,
        operation: "simulate",
        spacecraft_count: spacecraft.len(),
        run: SimulationRunDto {
            schema_version: run.schema_version(),
            time_grid_s: run.time_grid_s().to_vec(),
            spacecraft,
        },
    })
}

enum SimulationRowSource<'a> {
    Trajectory {
        spacecraft_id: &'a str,
        trajectory: &'a Trajectory,
    },
    Component {
        spacecraft_id: &'a str,
        component: &'a ComponentOutput,
    },
}

impl SimulationRowSource<'_> {
    fn row_count(&self) -> usize {
        match self {
            Self::Trajectory { trajectory, .. } => trajectory.n_points(),
            Self::Component { component, .. } => match component {
                ComponentOutput::Adcs { response, .. } => adcs::adcs_row_count(response),
                ComponentOutput::Rpo { response, .. } => rpo::rpo_row_count(response),
            },
        }
    }
}

/// Allocation-bounded iterator over unified-simulation NDJSON rows.
///
/// Construction retains only one small source descriptor per trajectory and
/// component. Each call to [`Iterator::next`] constructs one row from the
/// borrowed typed run; callers can serialize and drop that row before asking
/// for the next one.
pub struct SimulationRowIter<'a> {
    sources: Vec<SimulationRowSource<'a>>,
    source_index: usize,
    row_index: usize,
    rpo_burn_cursor: usize,
    remaining: usize,
}

impl<'a> SimulationRowIter<'a> {
    /// Build a row iterator after validating component row invariants.
    pub fn new(run: &'a SimulationRun) -> Result<Self, CliError> {
        let mut sources = Vec::new();
        for object in run.spacecraft() {
            let spacecraft_id = object.id().as_str();
            if let Some(trajectory) = object.trajectory() {
                sources.push(SimulationRowSource::Trajectory {
                    spacecraft_id,
                    trajectory,
                });
            }
            for component in object.components().into_values() {
                match component {
                    ComponentOutput::Adcs { response, .. } => {
                        adcs::validate_adcs_rows(response)?;
                    }
                    ComponentOutput::Rpo { response, .. } => {
                        rpo::validate_rpo_rows(response)?;
                    }
                }
                sources.push(SimulationRowSource::Component {
                    spacecraft_id,
                    component,
                });
            }
        }
        let remaining = sources.iter().map(SimulationRowSource::row_count).sum();
        Ok(Self {
            sources,
            source_index: 0,
            row_index: 0,
            rpo_burn_cursor: 0,
            remaining,
        })
    }

    fn finish_source(&mut self) {
        self.source_index += 1;
        self.row_index = 0;
        self.rpo_burn_cursor = 0;
    }

    fn add_component_identity(
        mut row: Value,
        spacecraft_id: &str,
        component_id: &str,
    ) -> Result<Value, CliError> {
        let fields = row.as_object_mut().ok_or_else(|| {
            CliError::runtime("simulation component row projection produced a non-object value")
        })?;
        fields.insert("spacecraft_id".into(), json!(spacecraft_id));
        fields.insert("component".into(), json!(component_id));
        Ok(row)
    }
}

impl Iterator for SimulationRowIter<'_> {
    type Item = Result<Value, CliError>;

    fn next(&mut self) -> Option<Self::Item> {
        loop {
            let source = self.sources.get(self.source_index)?;
            if self.row_index >= source.row_count() {
                self.finish_source();
                continue;
            }

            let row_index = self.row_index;
            self.row_index += 1;
            self.remaining -= 1;
            let row = match source {
                SimulationRowSource::Trajectory {
                    spacecraft_id,
                    trajectory,
                } => trajectory
                    .state_at_index(row_index)
                    .map(|state| {
                        json!({
                            "spacecraft_id": spacecraft_id,
                            "i": row_index,
                            "t": trajectory.times()[row_index],
                            "state": state,
                        })
                    })
                    .map_err(|error| CliError::from(error).at("/result/trajectory")),
                SimulationRowSource::Component {
                    spacecraft_id,
                    component,
                } => {
                    let component_id = component.component_id();
                    let value = match component {
                        ComponentOutput::Adcs { response, .. } => {
                            Ok(adcs::adcs_row(response, row_index))
                        }
                        ComponentOutput::Rpo { response, .. } => {
                            rpo::rpo_row(response, row_index, &mut self.rpo_burn_cursor)
                        }
                    };
                    value.and_then(|row| {
                        Self::add_component_identity(row, spacecraft_id, component_id)
                    })
                }
            };
            return Some(row);
        }
    }

    fn size_hint(&self) -> (usize, Option<usize>) {
        (self.remaining, Some(self.remaining))
    }
}

impl ExactSizeIterator for SimulationRowIter<'_> {}

/// Serialize the complete, versioned [`SimulationRun`] record used by both
/// the CLI/config and native/Python adapters.
pub fn simulation_response_value(run: &SimulationRun) -> Result<Value, CliError> {
    let dto = build_simulation_response_dto(run)?;
    serde_json::to_value(dto).map_err(CliError::from)
}

/// Build only the selected `simulate` projection from a unified core run.
pub fn build_simulation_output(
    run: SimulationRun,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    match projection {
        OutputProjection::CanonicalJson => {
            simulation_response_value(&run).map(OperationOutput::single)
        }
        OutputProjection::NdjsonRows => {
            SimulationRowIter::new(&run)?;
            Ok(OperationOutput::simulation_row_stream(run))
        }
    }
}

#[cfg(test)]
mod tests {
    use native_core::{
        dynamics::{
            dynamics::context::UnitSystem,
            propagation::{ManeuverOutcome, ManeuverOutcomeKind, ManeuverOutcomeStatus},
            trajectory::{Trajectory, TrajectoryMetadata},
        },
        environment::frames::Frame,
        runtime::state_layout::StateLayout,
    };

    use super::{outcome_dto, trajectory_dto};

    fn trajectory(units: UnitSystem) -> Trajectory {
        Trajectory::new(
            vec![0.0, 1.0],
            vec![
                1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0, 11.0, 12.0,
            ],
            6,
            Frame::body_j2000("earth"),
            units,
            TrajectoryMetadata {
                epoch_et: if units == UnitSystem::DimensionalKm {
                    Some(0.0)
                } else {
                    None
                },
                state_layout: StateLayout::Translational6,
                accepted_steps: 2,
                rejected_steps: 0,
            },
            None,
        )
        .expect("fixture trajectory is valid")
    }

    #[test]
    fn dimensional_and_nondimensional_trajectories_keep_explicit_units() {
        let dimensional = trajectory_dto(&trajectory(UnitSystem::DimensionalKm))
            .expect("dimensional trajectory serializes");
        let nondimensional = trajectory_dto(&trajectory(UnitSystem::Nondimensional))
            .expect("nondimensional trajectory serializes");
        assert_eq!(dimensional.units, "dimensional_km");
        assert_eq!(nondimensional.units, "nondimensional");
        assert_eq!(dimensional.metadata.state_layout, "translational6");
        assert_eq!(nondimensional.metadata.state_layout, "translational6");
    }

    #[test]
    fn maneuver_status_transport_reuses_canonical_wire_tag() {
        for status in [
            ManeuverOutcomeStatus::Executed,
            ManeuverOutcomeStatus::Incomplete,
            ManeuverOutcomeStatus::Unresolved,
            ManeuverOutcomeStatus::Skipped,
        ] {
            let outcome = ManeuverOutcome {
                command_index: 0,
                kind: ManeuverOutcomeKind::Finite,
                status,
                scheduled_epoch_et: Some(0.0),
                executed_epoch_et: None,
                completed_epoch_et: None,
                delta_v_mps: None,
                mass_delta_kg: None,
                message: None,
            };
            assert_eq!(outcome_dto(&outcome).status, status.wire_tag());
        }
    }
}
