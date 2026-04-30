//! Response building logic extracted from the propagation service.
//!
//! Contains `ResponseBuilder` for assembling the final
//! `PropagationResponse` and trajectory/maneuver report construction
//! helpers.

use super::{
    event_dispatch::EventAction,
    service::{
        EventOutcome, ManeuverExecutionReport, ManeuverOutcome, ManeuverOutcomeKind,
        ManeuverOutcomeStatus, PreparedCommandOutcome, PreparedExecutionPlan, PreparedFrameOrigin,
        PreparedRuntimeCommand, PropagationResponse,
    },
};
use crate::{
    dynamics::{
        dynamics::{PropagationDynamics, context::StateFrame},
        integrators::IntegrationResult,
        trajectory::{Trajectory, TrajectoryMetadata},
    },
    environment::{
        frames::{Frame, FrameAxes, FrameOrigin, InertialAxes},
        gravity::gravity_coeff_cache_snapshot,
    },
    runtime::errors::LeibnizResult,
};

// ── Trajectory and report construction helpers ──────────────────────────────

/// Consume an `IntegrationResult`, moving times/states/derivatives into a
/// `Trajectory` and returning the remaining fields.
pub(crate) fn build_trajectory_owned(
    result: IntegrationResult,
    model: &dyn PropagationDynamics,
    epoch_et: Option<f64>,
    origin: PreparedFrameOrigin,
) -> LeibnizResult<(Trajectory, Option<EventOutcome>)> {
    let ctx = model.context();
    let origin = origin.into_frame_origin();
    let event = if result.event_hit {
        Some(EventOutcome {
            time: result.event_time.unwrap_or(f64::NAN),
            state: result.event_state.unwrap_or_default(),
            edge: result
                .event_edge
                .unwrap_or(crate::dynamics::events::EventEdge::AtSurface),
            value: result.event_value.unwrap_or(f64::NAN),
        })
    } else {
        None
    };
    let axes = match ctx.frame {
        StateFrame::InertialCartesian => FrameAxes::Inertial(InertialAxes::J2000),
        StateFrame::Cr3bpRotating => match &origin {
            FrameOrigin::SystemBarycenter { primary, secondary } => FrameAxes::Synodic {
                primary: primary.clone(),
                secondary: secondary.clone(),
            },
            _ => FrameAxes::Synodic {
                primary: "unknown".into(),
                secondary: "unknown".into(),
            },
        },
        StateFrame::Unknown => FrameAxes::Unknown,
    };
    let frame = Frame::new(origin, axes);
    let trajectory = Trajectory::new(
        result.times,
        result.states_flat,
        result.dim,
        frame,
        ctx.units,
        TrajectoryMetadata {
            epoch_et,
            state_layout: ctx.state_layout,
            accepted_steps: result.accepted_steps,
            rejected_steps: result.rejected_steps,
        },
        Some(result.derivatives_flat),
    )?;
    Ok((trajectory, event))
}

/// Build a `Frame` from the dynamics context and the prepared frame origin.
pub(crate) fn build_frame_from_context(
    ctx: &crate::dynamics::dynamics::DynamicsContext,
    origin: super::service::PreparedFrameOrigin,
) -> Frame {
    let origin = origin.into_frame_origin();
    let axes = match ctx.frame {
        StateFrame::InertialCartesian => FrameAxes::Inertial(InertialAxes::J2000),
        StateFrame::Cr3bpRotating => match &origin {
            FrameOrigin::SystemBarycenter { primary, secondary } => FrameAxes::Synodic {
                primary: primary.clone(),
                secondary: secondary.clone(),
            },
            _ => FrameAxes::Synodic {
                primary: "unknown".into(),
                secondary: "unknown".into(),
            },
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
            PreparedCommandOutcome::FiniteExecuted(segment) => {
                let dim = segment.result.dim;
                let n_states = segment.result.times.len();
                let start_state = if segment.result.states_flat.len() >= dim {
                    &segment.result.states_flat[..dim]
                } else {
                    &segment.result.states_flat
                };
                let end_state =
                    if n_states >= 1 && segment.result.states_flat.len() >= n_states * dim {
                        &segment.result.states_flat[(n_states - 1) * dim..n_states * dim]
                    } else {
                        start_state
                    };
                let achieved_delta_v = if start_state.len() >= 6 && end_state.len() >= 6 {
                    delta_v_scalar_mps(crate::math::numerics::math::norm3([
                        end_state[3] - start_state[3],
                        end_state[4] - start_state[4],
                        end_state[5] - start_state[5],
                    ]))
                } else {
                    0.0
                };
                (
                    ManeuverOutcomeStatus::Executed,
                    segment.result.times.first().copied(),
                    Some(segment.end_epoch),
                    None,
                    Some(-segment.fuel_consumed_kg),
                    None,
                    achieved_delta_v,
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
    /// Epoch (ET seconds) at the refined event crossing.
    pub(crate) epoch_et: f64,
    /// Full state vector at the event epoch (owned, not sliced).
    pub(crate) state: Vec<f64>,
    /// Zero-crossing direction: +1 rising, -1 falling, 0 unknown.
    pub(crate) direction: i32,
    /// What the propagator did after detecting this event.
    pub(crate) action_taken: EventAction,
}

impl EventRecord {
    fn to_outcome(&self) -> EventOutcome {
        let edge = match self.direction {
            1 => crate::dynamics::events::EventEdge::Rising,
            -1 => crate::dynamics::events::EventEdge::Falling,
            _ => crate::dynamics::events::EventEdge::AtSurface,
        };
        EventOutcome {
            time: self.epoch_et,
            state: self.state.clone(),
            edge,
            value: 0.0,
        }
    }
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
/// - `maneuver_outcomes`: individual maneuver outcomes
/// - `accel_diagnostics`: optional acceleration diagnostics
/// - `event_log`: internal event records
pub(crate) struct ResponseBuilder {
    segments: Vec<IntegrationSegment>,
    maneuver_outcomes: Vec<ManeuverOutcome>,
    maneuver_report: Option<ManeuverExecutionReport>,
    accel_diagnostics: Option<crate::dynamics::dynamics::perturbations::AccelDiagnostics>,
    event_log: Vec<EventRecord>,
}

impl ResponseBuilder {
    pub(crate) fn new() -> Self {
        Self {
            segments: Vec::new(),
            maneuver_outcomes: Vec::new(),
            maneuver_report: None,
            accel_diagnostics: None,
            event_log: Vec::new(),
        }
    }

    /// Push a completed integration segment into the accumulator.
    pub(crate) fn push_segment(&mut self, segment: IntegrationSegment) {
        self.segments.push(segment);
    }

    /// Push a maneuver outcome.
    pub(crate) fn push_maneuver_outcome(&mut self, outcome: ManeuverOutcome) {
        self.maneuver_outcomes.push(outcome);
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

    /// Push a detected event record.
    pub(crate) fn push_event(&mut self, event: EventRecord) {
        self.event_log.push(event);
    }

    /// Access accumulated segments for diagnostics computation.
    pub(crate) fn segments(&self) -> &[IntegrationSegment] {
        &self.segments
    }

    /// Assemble the final `PropagationResponse` from accumulated segments
    /// using trajectory metadata, frame, and unit system.
    ///
    /// Per target spec: `metadata`, `frame`, and `units` are constructed
    /// by `run_prepared()` from the `PreparedPropagation`'s internal
    /// fields (all private).
    pub(crate) fn build(
        self,
        metadata: TrajectoryMetadata,
        frame: Frame,
        units: crate::dynamics::dynamics::context::UnitSystem,
    ) -> LeibnizResult<PropagationResponse> {
        let Self {
            segments,
            maneuver_outcomes,
            maneuver_report,
            accel_diagnostics,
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
        let maneuver_report = maneuver_report.or_else(|| {
            if maneuver_outcomes.is_empty() {
                None
            } else {
                let executed_delta_v_mps = maneuver_outcomes
                    .iter()
                    .filter_map(|o| o.total_delta_v_magnitude())
                    .sum();
                let unresolved_command_count = maneuver_outcomes
                    .iter()
                    .filter(|o| o.status == ManeuverOutcomeStatus::Unresolved)
                    .count();
                Some(ManeuverExecutionReport {
                    outcomes: maneuver_outcomes,
                    executed_delta_v_mps,
                    unresolved_command_count,
                })
            }
        });

        // Stitch all segment results into a single combined result
        let stitched = Self::stitch_segments(&segments)?;

        let trajectory = Trajectory::new(
            stitched.times,
            stitched.states_flat,
            stitched.dim,
            frame,
            units,
            metadata,
            Some(stitched.derivatives_flat),
        )?;

        let provider_cache_stats = Default::default();
        let egm_cache_stats = gravity_coeff_cache_snapshot().stats;

        Ok(PropagationResponse {
            trajectory,
            event: logged_event,
            maneuver_report,
            accel_diagnostics,
            provider_cache_stats,
            egm_cache_stats,
        })
    }

    /// Stitch multiple segment results into a single IntegrationResult.
    fn stitch_segments(segments: &[IntegrationSegment]) -> LeibnizResult<IntegrationResult> {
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
        let mut event_hit = false;
        let mut event_time = None;
        let mut event_state = None;
        let mut event_edge = None;
        let mut event_value = None;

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
            if r.event_hit {
                event_hit = true;
                event_time = r.event_time;
                event_state = r.event_state.clone();
                event_edge = r.event_edge;
                event_value = r.event_value;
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
            event_hit,
            event_time,
            event_state,
            event_edge,
            event_value,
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
            event_hit: false,
            event_time: None,
            event_state: None,
            event_edge: None,
            event_value: None,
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
    fn build_prefers_last_terminal_logged_event() {
        let mut builder = ResponseBuilder::new();
        builder.push_segment(IntegrationSegment {
            result: sample_result(),
            segment_index: 0,
            is_burn_segment: false,
        });
        builder.push_event(EventRecord {
            event_index: 0,
            epoch_et: 4.0,
            state: vec![1.0; 6],
            direction: 1,
            action_taken: EventAction::Continue,
        });
        builder.push_event(EventRecord {
            event_index: 0,
            epoch_et: 6.0,
            state: vec![2.0; 6],
            direction: -1,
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
            production_source.contains("maneuver_outcomes: Vec<ManeuverOutcome>"),
            "ResponseBuilder should have maneuver_outcomes field per spec"
        );
        assert!(
            production_source.contains("event_log: Vec<EventRecord>"),
            "ResponseBuilder should have event_log field per spec"
        );
        assert!(
            production_source.contains("fn push_maneuver_outcome"),
            "ResponseBuilder should have push_maneuver_outcome method per spec"
        );
    }

    #[test]
    fn event_record_has_spec_fields() {
        let source = include_str!("response.rs");
        let production_source = source.split("#[cfg(test)]").next().unwrap_or(source);

        assert!(
            production_source.contains("pub(crate) event_index: usize"),
            "EventRecord should have event_index field per spec"
        );
        assert!(
            production_source.contains("pub(crate) direction: i32"),
            "EventRecord should have direction field per spec"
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
