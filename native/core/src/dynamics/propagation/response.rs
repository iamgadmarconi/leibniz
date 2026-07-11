//! Response building logic extracted from the propagation service.
//!
//! Contains `ResponseBuilder` for assembling the final
//! `PropagationResponse` and trajectory/maneuver report construction
//! helpers.

use super::{
    event_dispatch::EventAction,
    service::{
        EventOutcome, ManeuverExecutionReport, ManeuverOutcome, ManeuverOutcomeKind,
        ManeuverOutcomeStatus, PreparedCommandOutcome, PreparedExecutionPlan,
        PreparedRuntimeCommand, PropagationResponse,
    },
};
use crate::{
    dynamics::{
        dynamics::context::StateFrame,
        integrators::{IntegrationResult, RefinedEventHit},
        trajectory::{Trajectory, TrajectoryMetadata},
    },
    environment::frames::{Frame, FrameAxes, FrameOrigin},
    runtime::errors::LeibnizResult,
};

// ── Trajectory and report construction helpers ──────────────────────────────

/// Build a `Frame` from the dynamics context and the prepared frame origin.
pub(crate) fn build_frame_from_context(
    ctx: &crate::dynamics::dynamics::DynamicsContext,
    origin: super::service::PreparedFrameOrigin,
) -> Frame {
    let origin = origin.into_frame_origin();
    let axes = match ctx.frame {
        StateFrame::InertialCartesian(axes) => FrameAxes::Inertial(axes),
        StateFrame::Cr3bpRotating => match &origin {
            FrameOrigin::SystemBarycenter { primary, secondary } => FrameAxes::Synodic {
                primary: primary.clone(),
                secondary: secondary.clone(),
            },
            _ => FrameAxes::Unknown,
        },
        StateFrame::Unknown => FrameAxes::Unknown,
    };
    Frame::new(origin, axes)
}

pub(crate) fn should_resample_maneuver_output_to_grid(
    trajectory: &Trajectory,
    t_eval: &[f64],
) -> bool {
    t_eval.len() >= 2 && trajectory.times() != t_eval
}

// ── Delta-V conversion helpers ──────────────────────────────────────────────

fn delta_v_vector_mps(delta_v_kmps: [f64; 3]) -> [f64; 3] {
    delta_v_kmps.map(|component| component * 1000.0)
}

fn delta_v_scalar_mps(delta_v_kmps: f64) -> f64 {
    delta_v_kmps * 1000.0
}

// ── Maneuver report assembly ────────────────────────────────────────────────

fn maneuver_outcome_kind(command: &PreparedRuntimeCommand) -> ManeuverOutcomeKind {
    match command {
        PreparedRuntimeCommand::Impulsive(_) => ManeuverOutcomeKind::Impulsive,
        PreparedRuntimeCommand::Finite(_) => ManeuverOutcomeKind::Finite,
    }
}

fn maneuver_scheduled_epoch_et(command: &PreparedRuntimeCommand) -> Option<f64> {
    match command.trigger() {
        super::service::PreparedBurnTrigger::Epoch(epoch) => Some(*epoch),
        super::service::PreparedBurnTrigger::Event(_) => None,
    }
}

pub(crate) fn build_maneuver_report(
    execution_plan: &PreparedExecutionPlan,
    command_outcomes: &[PreparedCommandOutcome],
) -> ManeuverExecutionReport {
    let mut outcomes = Vec::with_capacity(execution_plan.commands().len());
    let mut executed_delta_v_mps = 0.0;
    let mut unresolved_command_count = 0usize;

    for (command, outcome) in execution_plan
        .commands()
        .iter()
        .zip(command_outcomes.iter())
    {
        let command_index = command.command_index();
        let kind = maneuver_outcome_kind(command);
        let scheduled_epoch_et = maneuver_scheduled_epoch_et(command);
        let (
            status,
            executed_epoch_et,
            completed_epoch_et,
            delta_v_mps,
            mass_delta_kg,
            message,
            delta_v_contrib_mps,
        ) = match outcome {
            PreparedCommandOutcome::ImpulsiveExecuted { burn, epoch } => (
                ManeuverOutcomeStatus::Executed,
                Some(*epoch),
                Some(*epoch),
                Some(delta_v_vector_mps(burn.delta_v)),
                None,
                None,
                delta_v_scalar_mps(burn.magnitude()),
            ),
            PreparedCommandOutcome::FiniteBurn(segment) => {
                let (status, completed_epoch_et, message) = if segment.completed {
                    (
                        ManeuverOutcomeStatus::Executed,
                        Some(segment.end_epoch),
                        None,
                    )
                } else {
                    (
                        ManeuverOutcomeStatus::Incomplete,
                        None,
                        Some(format!(
                            "finite burn reached request deadline {} before satisfying its completion condition",
                            segment.end_epoch
                        )),
                    )
                };
                (
                    status,
                    Some(segment.start_epoch),
                    completed_epoch_et,
                    None,
                    Some(-segment.fuel_consumed_kg),
                    message,
                    segment.executed_delta_v_mps,
                )
            }
            PreparedCommandOutcome::Unresolved { message } => {
                unresolved_command_count += 1;
                (
                    ManeuverOutcomeStatus::Unresolved,
                    None,
                    None,
                    None,
                    None,
                    message.clone(),
                    0.0,
                )
            }
            PreparedCommandOutcome::Skipped { message } => (
                ManeuverOutcomeStatus::Skipped,
                None,
                None,
                None,
                None,
                message.clone(),
                0.0,
            ),
        };
        executed_delta_v_mps += delta_v_contrib_mps;
        outcomes.push(ManeuverOutcome {
            command_index,
            kind,
            status,
            scheduled_epoch_et,
            executed_epoch_et,
            completed_epoch_et,
            delta_v_mps,
            mass_delta_kg,
            message,
        });
    }

    ManeuverExecutionReport {
        outcomes,
        executed_delta_v_mps,
        unresolved_command_count,
    }
}

/// Convert scheduler-relative maneuver times into the absolute ET values
/// promised by [`ManeuverOutcome`].
fn anchor_maneuver_report_epochs(
    mut report: ManeuverExecutionReport,
    epoch_et: Option<f64>,
) -> ManeuverExecutionReport {
    let Some(epoch_et) = epoch_et else {
        return report;
    };

    for outcome in &mut report.outcomes {
        outcome.scheduled_epoch_et = outcome.scheduled_epoch_et.map(|time| epoch_et + time);
        outcome.executed_epoch_et = outcome.executed_epoch_et.map(|time| epoch_et + time);
        outcome.completed_epoch_et = outcome.completed_epoch_et.map(|time| epoch_et + time);
    }
    report
}

// ── Accumulator types ──────────────────────────────────────────────────────

/// An accumulated integration segment for response assembly.
/// Wraps IntegrationResult with segment metadata.
/// Per target spec: exactly 3 fields.
#[derive(Debug, Clone)]
pub(crate) struct IntegrationSegment {
    /// The raw integration result for this segment.
    pub(crate) result: IntegrationResult,
    pub(crate) segment_index: usize,
    pub(crate) is_burn_segment: bool,
}

impl PartialEq for IntegrationSegment {
    fn eq(&self, other: &Self) -> bool {
        self.segment_index == other.segment_index
            && self.is_burn_segment == other.is_burn_segment
            && self.result.dim == other.result.dim
            && self.result.times == other.result.times
            && self.result.states_flat == other.result.states_flat
    }
}

/// Internal event record accumulated during the integration loop.
///
/// This is NOT the same as `EventOutcome` (service.rs:37), which is the
/// public response type. `build()` converts the last terminal
/// `EventRecord` into `Option<EventOutcome>` for the response.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct EventRecord {
    /// Index into the EventDispatcher's locator list.
    pub(crate) event_index: usize,
    /// Complete validated result of event refinement.
    pub(crate) hit: RefinedEventHit,
    /// What the propagator did after detecting this event.
    pub(crate) action_taken: EventAction,
}

impl EventRecord {
    fn to_outcome(&self) -> EventOutcome {
        EventOutcome {
            time: self.hit.epoch(),
            state: self.hit.state().to_vec(),
            edge: self.hit.edge(),
            value: self.hit.value(),
        }
    }
}

// ── Segment stitching ───────────────────────────────────────────────────────

/// Stitch multiple integration segments into a single [`IntegrationResult`].
///
/// This is the single source of truth for segment-stitching semantics
/// (overlap-handling boundary replacement, non-monotonic detection, event
/// propagation). Both response assembly ([`ResponseBuilder::build`]) and
/// diagnostics stitching in `service.rs` route through it so the two
/// consumers cannot drift apart.
///
/// # Errors
/// Returns a validation error when the slice is empty, when segment
/// dimensions disagree, or when segment time bounds are non-monotonic.
pub(crate) fn stitch_integration_segments(
    segments: &[IntegrationSegment],
) -> LeibnizResult<IntegrationResult> {
    if segments.is_empty() {
        return Err(crate::runtime::errors::LeibnizError::validation(
            "cannot stitch zero segments",
        ));
    }

    let first = &segments[0].result;
    let dim = first.dim;
    let mut times: Vec<f64> = Vec::new();
    let mut states_flat: Vec<f64> = Vec::new();
    let mut derivatives_flat: Vec<f64> = Vec::new();
    let mut accepted_steps = 0usize;
    let mut rejected_steps = 0usize;
    let mut event = None;

    for segment in segments {
        let r = &segment.result;
        if r.dim != dim {
            return Err(crate::runtime::errors::LeibnizError::validation(format!(
                "segment dimension mismatch: expected {dim}, got {}",
                r.dim
            )));
        }

        // Handle overlapping boundary points between segments
        let row_offset: usize = match (times.last().copied(), r.times.first().copied()) {
            (Some(prev), Some(curr)) if (curr - prev).abs() <= 1.0e-12 => {
                // Overlapping boundary: replace the last row
                let state_start = states_flat.len().saturating_sub(dim);
                if r.states_flat.len() >= dim {
                    states_flat[state_start..].copy_from_slice(&r.states_flat[..dim]);
                }
                let deriv_start = derivatives_flat.len().saturating_sub(dim);
                if r.derivatives_flat.len() >= dim {
                    derivatives_flat[deriv_start..].copy_from_slice(&r.derivatives_flat[..dim]);
                }
                1
            }
            (Some(prev), Some(curr)) if curr < prev => {
                return Err(crate::runtime::errors::LeibnizError::validation(format!(
                    "segment stitching found non-monotonic times: {prev} then {curr}"
                )));
            }
            _ => 0,
        };

        if row_offset < r.times.len() {
            times.extend(r.times.iter().skip(row_offset));
            states_flat.extend(r.states_flat.iter().skip(row_offset * dim));
            derivatives_flat.extend(r.derivatives_flat.iter().skip(row_offset * dim));
        }

        accepted_steps += r.accepted_steps;
        rejected_steps += r.rejected_steps;
        if r.event.is_some() {
            event = r.event.clone();
        }
    }

    Ok(IntegrationResult {
        dim,
        times,
        states_flat,
        derivatives_flat,
        internal_times: None,
        internal_states_flat: None,
        accepted_steps,
        rejected_steps,
        event,
    })
}

// ── ResponseBuilder ─────────────────────────────────────────────────────────

/// Assembles a `PropagationResponse` from accumulated runtime data.
///
/// Architecture decision: extracted from run_prepared() to isolate the
/// accumulated trajectory and maneuver data from the orchestration inputs
/// that are now supplied at build time.
///
/// Per target spec, the builder accumulates:
/// - `segments`: integration segments with metadata
/// - `maneuver_report`: the assembled maneuver execution report
/// - `accel_diagnostics`: optional acceleration diagnostics
/// - `torque_diagnostics`: optional rigid-body torque diagnostics
/// - `event_log`: internal event records
pub(crate) struct ResponseBuilder {
    segments: Vec<IntegrationSegment>,
    maneuver_report: Option<ManeuverExecutionReport>,
    accel_diagnostics: Option<crate::dynamics::dynamics::perturbations::AccelDiagnostics>,
    torque_diagnostics: Option<crate::dynamics::attitude::torques::TorqueDiagnostics>,
    event_log: Vec<EventRecord>,
}

impl ResponseBuilder {
    pub(crate) fn new() -> Self {
        Self {
            segments: Vec::new(),
            maneuver_report: None,
            accel_diagnostics: None,
            torque_diagnostics: None,
            event_log: Vec::new(),
        }
    }

    /// Push a completed integration segment into the accumulator.
    pub(crate) fn push_segment(&mut self, segment: IntegrationSegment) {
        self.segments.push(segment);
    }

    /// Set the already-assembled maneuver execution report.
    pub(crate) fn set_maneuver_report(&mut self, report: ManeuverExecutionReport) {
        self.maneuver_report = Some(report);
    }

    /// Override the acceleration diagnostics instead of computing them
    /// from the integration result.
    pub(crate) fn set_diagnostics(
        &mut self,
        diag: crate::dynamics::dynamics::perturbations::AccelDiagnostics,
    ) {
        self.accel_diagnostics = Some(diag);
    }

    pub(crate) fn set_torque_diagnostics(
        &mut self,
        diagnostics: crate::dynamics::attitude::torques::TorqueDiagnostics,
    ) {
        self.torque_diagnostics = Some(diagnostics);
    }

    /// Push a detected event record.
    pub(crate) fn push_event(&mut self, event: EventRecord) {
        self.event_log.push(event);
    }

    /// Access accumulated segments for diagnostics computation.
    pub(crate) fn segments(&self) -> &[IntegrationSegment] {
        &self.segments
    }

    /// Access the accumulated event records.
    ///
    /// Test-only: lets sibling propagation tests assert on the recorded
    /// per-event follow-up action produced by the `coast_to` enrichment
    /// wiring.
    #[cfg(test)]
    pub(crate) fn events(&self) -> &[EventRecord] {
        &self.event_log
    }

    /// Assemble the final `PropagationResponse` from accumulated segments
    /// using trajectory metadata, frame, and unit system.
    ///
    /// Per target spec: `metadata`, `frame`, and `units` are constructed
    /// by `run_prepared()` from the `PreparedPropagation`'s internal
    /// fields (all private).
    pub(crate) fn build(
        self,
        mut metadata: TrajectoryMetadata,
        frame: Frame,
        units: crate::dynamics::dynamics::context::UnitSystem,
    ) -> LeibnizResult<PropagationResponse> {
        let Self {
            segments,
            maneuver_report,
            accel_diagnostics,
            torque_diagnostics,
            event_log,
        } = self;
        if segments.is_empty() {
            return Err(crate::runtime::errors::LeibnizError::validation(
                "propagation response requires at least one recorded integration segment",
            ));
        }

        // Validate segment ordering
        for pair in segments.windows(2) {
            let t_end_prev = pair[0].result.times.last().copied().unwrap_or(f64::NAN);
            let t_start_next = pair[1].result.times.first().copied().unwrap_or(f64::NAN);
            if t_start_next + 1.0e-12 < t_end_prev {
                return Err(crate::runtime::errors::LeibnizError::validation(
                    "propagation response received non-monotonic segment time bounds",
                ));
            }
        }

        let logged_event = Self::logged_event_outcome(&event_log);

        // Stitch all segment results into a single combined result
        let stitched = stitch_integration_segments(&segments)?;
        metadata.accepted_steps = stitched.accepted_steps;
        metadata.rejected_steps = stitched.rejected_steps;

        let maneuver_report =
            maneuver_report.map(|report| anchor_maneuver_report_epochs(report, metadata.epoch_et));
        let trajectory = Trajectory::new(
            stitched.times,
            stitched.states_flat,
            stitched.dim,
            frame,
            units,
            metadata,
            Some(stitched.derivatives_flat),
        )?;

        Ok(PropagationResponse {
            trajectory,
            event: logged_event,
            maneuver_report,
            accel_diagnostics,
            torque_diagnostics,
        })
    }

    fn logged_event_outcome(events: &[EventRecord]) -> Option<EventOutcome> {
        let logged = events
            .iter()
            .rev()
            .find(|event| matches!(event.action_taken, EventAction::Stop))
            .or_else(|| events.last())?;
        Some(logged.to_outcome())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        dynamics::{dynamics::context::UnitSystem, trajectory::TrajectoryMetadata},
        environment::frames::{Frame, FrameAxes, FrameOrigin, InertialAxes},
    };

    fn sample_result() -> IntegrationResult {
        IntegrationResult {
            dim: 6,
            times: vec![0.0, 10.0],
            states_flat: vec![
                7000.0, 0.0, 0.0, 0.0, 7.5, 0.0, 7100.0, 0.0, 0.0, 0.0, 7.4, 0.0,
            ],
            derivatives_flat: vec![0.0; 12],
            internal_times: None,
            internal_states_flat: None,
            accepted_steps: 8,
            rejected_steps: 0,
            event: None,
        }
    }

    fn test_metadata() -> TrajectoryMetadata {
        TrajectoryMetadata {
            epoch_et: None,
            state_layout: crate::dynamics::dynamics::context::StateLayout::Translational6,
            accepted_steps: 8,
            rejected_steps: 0,
        }
    }

    fn test_frame() -> Frame {
        Frame::new(
            FrameOrigin::Opaque("TEST".into()),
            FrameAxes::Inertial(InertialAxes::J2000),
        )
    }

    fn test_units() -> UnitSystem {
        UnitSystem::DimensionalKm
    }

    #[test]
    fn build_requires_recorded_segments() {
        let builder = ResponseBuilder::new();

        let error = match builder.build(test_metadata(), test_frame(), test_units()) {
            Ok(_) => panic!("builder should reject an empty segment log"),
            Err(error) => error,
        };

        assert!(
            error
                .to_string()
                .contains("at least one recorded integration segment"),
            "unexpected error: {error}"
        );
    }

    #[test]
    fn build_assembles_single_segment() {
        let mut builder = ResponseBuilder::new();
        builder.push_segment(IntegrationSegment {
            result: sample_result(),
            segment_index: 0,
            is_burn_segment: false,
        });

        let response = builder
            .build(test_metadata(), test_frame(), test_units())
            .expect("builder should assemble a response");

        assert!(response.event.is_none());
        assert!(response.maneuver_report.is_none());
    }

    #[test]
    fn build_reports_stitched_solver_step_totals() {
        let mut first = sample_result();
        first.accepted_steps = 5;
        first.rejected_steps = 1;
        let mut second = sample_result();
        second.times = vec![10.0, 20.0];
        second.accepted_steps = 7;
        second.rejected_steps = 2;

        let mut builder = ResponseBuilder::new();
        builder.push_segment(IntegrationSegment {
            result: first,
            segment_index: 0,
            is_burn_segment: false,
        });
        builder.push_segment(IntegrationSegment {
            result: second,
            segment_index: 1,
            is_burn_segment: false,
        });

        let response = builder
            .build(test_metadata(), test_frame(), test_units())
            .expect("builder should assemble a multi-segment response");

        assert_eq!(response.trajectory.metadata().accepted_steps, 12);
        assert_eq!(response.trajectory.metadata().rejected_steps, 3);
    }

    #[test]
    fn build_anchors_all_maneuver_outcome_epochs_to_metadata_epoch() {
        let mut builder = ResponseBuilder::new();
        builder.push_segment(IntegrationSegment {
            result: sample_result(),
            segment_index: 0,
            is_burn_segment: false,
        });
        builder.set_maneuver_report(ManeuverExecutionReport {
            outcomes: vec![ManeuverOutcome {
                command_index: 0,
                kind: ManeuverOutcomeKind::Finite,
                status: ManeuverOutcomeStatus::Executed,
                scheduled_epoch_et: Some(2.0),
                executed_epoch_et: Some(3.0),
                completed_epoch_et: Some(4.0),
                delta_v_mps: None,
                mass_delta_kg: Some(-1.0),
                message: None,
            }],
            executed_delta_v_mps: 0.0,
            unresolved_command_count: 0,
        });
        let mut metadata = test_metadata();
        metadata.epoch_et = Some(1_000.0);

        let response = builder
            .build(metadata, test_frame(), test_units())
            .expect("builder should assemble an anchored response");
        let outcome = &response
            .maneuver_report
            .expect("maneuver report should be retained")
            .outcomes[0];

        assert_eq!(
            (
                outcome.scheduled_epoch_et,
                outcome.executed_epoch_et,
                outcome.completed_epoch_et,
            ),
            (Some(1_002.0), Some(1_003.0), Some(1_004.0))
        );
    }

    #[test]
    fn build_prefers_last_terminal_logged_event() {
        let mut builder = ResponseBuilder::new();
        builder.push_segment(IntegrationSegment {
            result: sample_result(),
            segment_index: 0,
            is_burn_segment: false,
        });
        builder.push_event(EventRecord {
            event_index: 0,
            hit: RefinedEventHit::new(
                6,
                4.0,
                vec![1.0; 6],
                crate::dynamics::events::EventEdge::Rising,
                1.0e-14,
            )
            .unwrap(),
            action_taken: EventAction::Continue,
        });
        builder.push_event(EventRecord {
            event_index: 0,
            hit: RefinedEventHit::new(
                6,
                6.0,
                vec![2.0; 6],
                crate::dynamics::events::EventEdge::Falling,
                -1.0e-14,
            )
            .unwrap(),
            action_taken: EventAction::Stop,
        });

        let response = builder
            .build(test_metadata(), test_frame(), test_units())
            .expect("builder should assemble a response");

        let event = response
            .event
            .expect("logged event should surface on the response");
        assert_eq!(event.time, 6.0);
        assert_eq!(event.edge, crate::dynamics::events::EventEdge::Falling);
        assert_eq!(event.state, vec![2.0; 6]);
        assert_eq!(event.value, -1.0e-14);
    }

    #[test]
    fn response_module_stays_focused_on_response_assembly() {
        let source = include_str!("response.rs");
        let production_source = source.split("#[cfg(test)]").next().unwrap_or(source);

        assert!(
            !production_source.contains("pub(crate) struct RuntimeHistory"),
            "response assembly should not own execution-loop history accumulation"
        );
        assert!(
            !production_source.contains("fn segment_output_grid("),
            "response assembly should not own runtime segment grid construction"
        );
    }

    #[test]
    fn response_builder_has_spec_fields() {
        let source = include_str!("response.rs");
        let production_source = source.split("#[cfg(test)]").next().unwrap_or(source);

        assert!(
            production_source.contains("maneuver_report: Option<ManeuverExecutionReport>"),
            "ResponseBuilder should hold the assembled maneuver report"
        );
        assert!(
            production_source.contains("event_log: Vec<EventRecord>"),
            "ResponseBuilder should have event_log field per spec"
        );
        // The dead maneuver-outcome accumulation path must be gone: the report is
        // attached exclusively through set_maneuver_report.
        assert!(
            !production_source.contains("maneuver_outcomes: Vec<ManeuverOutcome>"),
            "ResponseBuilder should not carry the dead maneuver_outcomes accumulator"
        );
        assert!(
            !production_source.contains("fn push_maneuver_outcome"),
            "the dead push_maneuver_outcome accumulation entry point should be removed"
        );
    }

    #[test]
    fn event_record_owns_one_atomic_refined_hit_instead_of_split_metadata() {
        let source = include_str!("response.rs");
        let production_source = source.split("#[cfg(test)]").next().unwrap_or(source);

        assert!(
            production_source.contains("pub(crate) event_index: usize"),
            "EventRecord should have event_index field per spec"
        );
        assert!(
            production_source.contains("pub(crate) hit: RefinedEventHit"),
            "EventRecord should own the complete validated refinement result"
        );
        assert!(
            !production_source.contains("pub(crate) direction: i32"),
            "event direction must not drift outside the atomic RefinedEventHit edge"
        );
    }

    #[test]
    fn integration_segment_has_exactly_three_fields() {
        let source = include_str!("response.rs");
        let production_source = source.split("#[cfg(test)]").next().unwrap_or(source);

        assert!(
            production_source.contains("pub(crate) result: IntegrationResult"),
            "IntegrationSegment should have result field per spec"
        );
        assert!(
            production_source.contains("pub(crate) segment_index: usize"),
            "IntegrationSegment should have segment_index field per spec"
        );
        assert!(
            production_source.contains("pub(crate) is_burn_segment: bool"),
            "IntegrationSegment should have is_burn_segment field per spec"
        );
        // Must NOT have legacy fields
        assert!(
            !production_source.contains("pub(crate) t_start: f64"),
            "IntegrationSegment should not have t_start field per spec"
        );
        assert!(
            !production_source.contains("pub(crate) t_end: f64"),
            "IntegrationSegment should not have t_end field per spec"
        );
        assert!(
            !production_source.contains("pub(crate) accepted_steps: usize"),
            "IntegrationSegment should not have accepted_steps field per spec"
        );
        assert!(
            !production_source.contains("pub(crate) rejected_steps: usize"),
            "IntegrationSegment should not have rejected_steps field per spec"
        );
        assert!(
            !production_source.contains("pub(crate) event_hit: bool"),
            "IntegrationSegment should not have event_hit field per spec"
        );
    }

    #[test]
    fn legacy_build_removed() {
        let source = include_str!("response.rs");
        let production_source = source.split("#[cfg(test)]").next().unwrap_or(source);

        assert!(
            !production_source.contains("fn build_from_metadata("),
            "build_from_metadata should be renamed to build per spec"
        );
        assert!(
            !production_source.contains("diagnostics: super::diagnostics::DiagnosticsOptions"),
            "legacy build should not accept DiagnosticsOptions parameter"
        );
        assert!(
            !production_source
                .contains("output_sampling: crate::dynamics::propagation::options::OutputSampling"),
            "legacy build should not accept OutputSampling parameter"
        );
    }
}
