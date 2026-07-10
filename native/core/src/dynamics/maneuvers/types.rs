//! Maneuver types for impulsive and future finite-burn trajectory planning.
use std::sync::Arc;

use super::guidance::SharedGuidanceLaw;
pub use crate::dynamics::events::CrossingDirection;
use crate::{
    environment::bodies::IntoBodyRegistryKey,
    math::numerics::math::norm3,
    mission::scenario::BodyRegistryKey,
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        validation::{
            Validatable, Validated, require_all_finite, require_finite, require_positive_finite,
        },
    },
};

/// Reference frame in which a burn's delta-V is specified.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum BurnFrame {
    /// Delta-V in the integration (inertial) frame.
    #[default]
    Inertial,
    /// Delta-V in the LVLH (RSW) frame: [R=radial, S=along-track, W=cross-track].
    Lvlh,
    /// Delta-V in the VNB frame: [V=velocity, N=normal, B=binormal].
    Vnb,
}

// ---------------------------------------------------------------------------
// Event-based trigger types
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum EventBodyRef {
    Index(usize),
    Name(BodyRegistryKey),
}

impl EventBodyRef {
    pub fn index(index: usize) -> Self {
        Self::Index(index)
    }

    pub fn name(name: impl IntoBodyRegistryKey) -> Self {
        Self::Name(name.into_body_registry_key())
    }

    fn referenced_body_id(&self) -> LeibnizResult<Option<BodyRegistryKey>> {
        match self {
            Self::Index(_) => Ok(None),
            Self::Name(name) => Ok(Some(name.clone())),
        }
    }

    fn resolve_index(&self, body_order: &[BodyRegistryKey]) -> LeibnizResult<Self> {
        match self {
            Self::Index(index) => body_order.get(*index).cloned().map(Self::Name).ok_or_else(
                || {
                    LeibnizError::validation(format!(
                        "maneuver event body index {index} is outside scenario body_ids length {}",
                        body_order.len()
                    ))
                },
            ),
            Self::Name(name) => Ok(Self::Name(name.clone())),
        }
    }
}

/// Symbolic origin for an apsis, node, plane, anomaly, or radius event.
///
/// Bare orbital [`EventCondition`] variants retain the documented
/// [`CentralBody`](Self::CentralBody) default. Use [`Body`](Self::Body) when
/// the event is defined around another prepared body in the same scenario,
/// such as lunar periapsis in an Earth-centered Earth-Moon propagation.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub enum OrbitalEventFrameRef {
    /// Resolve the scenario's declared central body.
    #[default]
    CentralBody,
    /// Resolve one explicit body from the scenario body registry/order.
    Body(EventBodyRef),
}

impl OrbitalEventFrameRef {
    pub fn body(body: impl IntoBodyRegistryKey) -> Self {
        Self::Body(EventBodyRef::name(body))
    }

    fn body_ref(&self) -> Option<&EventBodyRef> {
        match self {
            Self::CentralBody => None,
            Self::Body(body) => Some(body),
        }
    }

    fn collect_referenced_body_ids(&self, out: &mut Vec<BodyRegistryKey>) -> LeibnizResult<()> {
        if let Some(body_id) = self
            .body_ref()
            .map(EventBodyRef::referenced_body_id)
            .transpose()?
            .flatten()
        {
            out.push(body_id);
        }
        Ok(())
    }

    fn resolve_index(&self, body_order: &[BodyRegistryKey]) -> LeibnizResult<Self> {
        Ok(match self {
            Self::CentralBody => Self::CentralBody,
            Self::Body(body) => Self::Body(body.resolve_index(body_order)?),
        })
    }
}

/// Orbital event conditions that can trigger a burn.
///
/// Bare apsis, node, plane-crossing, true-anomaly, and radius conditions are
/// evaluated around the scenario's declared central body. Wrap one with
/// [`EventCondition::in_orbital_frame`] to select another body explicitly.
#[derive(Debug, Clone, PartialEq)]
pub enum EventCondition {
    // --- Tier 1: Apsidal and nodal events ---
    /// Central-body periapsis passage (radial velocity crosses zero, negative → positive).
    Periapsis,
    /// Central-body apoapsis passage (radial velocity crosses zero, positive → negative).
    Apoapsis,
    /// Ascending node crossing (z crosses zero, negative → positive).
    AscendingNode,
    /// Descending node crossing (z crosses zero, positive → negative).
    DescendingNode,
    /// Crossing of an arbitrary inertial plane through the event-frame origin.
    /// `normal` need not be normalized, but must be finite and non-zero.
    PlaneCrossing { normal: [f64; 3] },

    // --- Tier 2: Threshold crossings ---
    /// True-anomaly crossing. Angle in degrees.
    TrueAnomaly { angle_deg: f64 },
    /// Radius crossing in km from the selected orbital-event body.
    Radius {
        radius_km: f64,
        direction: CrossingDirection,
    },

    // --- Tier 3: Multi-body events ---
    /// Closest approach to a body (d/dt(distance) crosses zero, negative → positive).
    ClosestApproach { body: EventBodyRef },
    /// Entry into a body's sphere of influence (distance drops below threshold).
    SoiEntry { body: EventBodyRef },
    /// Exit from a body's sphere of influence (distance rises above threshold).
    SoiExit { body: EventBodyRef },
    /// Entry into eclipse behind a body (shadow factor drops below 0.5).
    EclipseEntry {
        occulting_body: EventBodyRef,
        sun: EventBodyRef,
    },
    /// Exit from eclipse (shadow factor rises above 0.5).
    EclipseExit {
        occulting_body: EventBodyRef,
        sun: EventBodyRef,
    },
    /// Evaluate one orbital condition in an explicit immutable body frame.
    ///
    /// Only the apsis, node, plane-crossing, true-anomaly, and radius variants
    /// may be wrapped. Bare variants mean [`OrbitalEventFrameRef::CentralBody`].
    InOrbitalFrame {
        condition: Box<EventCondition>,
        frame: OrbitalEventFrameRef,
    },
}

impl EventCondition {
    /// Bind an orbital event to one explicit frame for its complete search.
    ///
    /// Passing [`OrbitalEventFrameRef::CentralBody`] canonicalizes to the bare
    /// event variant. Multi-body events already carry their own body references
    /// and therefore cannot be wrapped.
    pub fn in_orbital_frame(self, frame: OrbitalEventFrameRef) -> LeibnizResult<Self> {
        if !self.is_unframed_orbital() {
            return Err(LeibnizError::validation(
                "an explicit orbital event frame may wrap only an apsis, node, plane-crossing, true-anomaly, or radius condition",
            ));
        }
        Ok(match frame {
            OrbitalEventFrameRef::CentralBody => self,
            frame => Self::InOrbitalFrame {
                condition: Box::new(self),
                frame,
            },
        })
    }

    /// Bind an orbital event to a named non-central body.
    pub fn about_body(self, body: impl IntoBodyRegistryKey) -> LeibnizResult<Self> {
        self.in_orbital_frame(OrbitalEventFrameRef::body(body))
    }

    pub(crate) fn is_unframed_orbital(&self) -> bool {
        matches!(
            self,
            Self::Periapsis
                | Self::Apoapsis
                | Self::AscendingNode
                | Self::DescendingNode
                | Self::PlaneCrossing { .. }
                | Self::TrueAnomaly { .. }
                | Self::Radius { .. }
        )
    }

    /// Return the target body reference for conditions that reference a specific body.
    pub fn target_body_ref(&self) -> Option<&EventBodyRef> {
        match self {
            Self::ClosestApproach { body } => Some(body),
            Self::SoiEntry { body } => Some(body),
            Self::SoiExit { body } => Some(body),
            Self::EclipseEntry { occulting_body, .. } => Some(occulting_body),
            Self::EclipseExit { occulting_body, .. } => Some(occulting_body),
            Self::InOrbitalFrame {
                frame: OrbitalEventFrameRef::Body(body),
                ..
            } => Some(body),
            _ => None,
        }
    }

    pub(crate) fn collect_referenced_body_ids(
        &self,
        out: &mut Vec<BodyRegistryKey>,
    ) -> LeibnizResult<()> {
        match self {
            Self::ClosestApproach { body } | Self::SoiEntry { body } | Self::SoiExit { body } => {
                if let Some(body_id) = body.referenced_body_id()? {
                    out.push(body_id);
                }
            }
            Self::EclipseEntry {
                occulting_body,
                sun,
                ..
            }
            | Self::EclipseExit {
                occulting_body,
                sun,
                ..
            } => {
                if let Some(body_id) = occulting_body.referenced_body_id()? {
                    out.push(body_id);
                }
                if let Some(body_id) = sun.referenced_body_id()? {
                    out.push(body_id);
                }
            }
            Self::InOrbitalFrame { condition, frame } => {
                frame.collect_referenced_body_ids(out)?;
                condition.collect_referenced_body_ids(out)?;
            }
            Self::Periapsis
            | Self::Apoapsis
            | Self::AscendingNode
            | Self::DescendingNode
            | Self::PlaneCrossing { .. }
            | Self::TrueAnomaly { .. }
            | Self::Radius { .. } => {}
        }
        Ok(())
    }

    fn resolve_body_indices(&self, body_order: &[BodyRegistryKey]) -> LeibnizResult<Self> {
        Ok(match self {
            Self::ClosestApproach { body } => Self::ClosestApproach {
                body: body.resolve_index(body_order)?,
            },
            Self::SoiEntry { body } => Self::SoiEntry {
                body: body.resolve_index(body_order)?,
            },
            Self::SoiExit { body } => Self::SoiExit {
                body: body.resolve_index(body_order)?,
            },
            Self::EclipseEntry {
                occulting_body,
                sun,
            } => Self::EclipseEntry {
                occulting_body: occulting_body.resolve_index(body_order)?,
                sun: sun.resolve_index(body_order)?,
            },
            Self::EclipseExit {
                occulting_body,
                sun,
            } => Self::EclipseExit {
                occulting_body: occulting_body.resolve_index(body_order)?,
                sun: sun.resolve_index(body_order)?,
            },
            Self::InOrbitalFrame { condition, frame } => Self::InOrbitalFrame {
                condition: Box::new(condition.resolve_body_indices(body_order)?),
                frame: frame.resolve_index(body_order)?,
            },
            other => other.clone(),
        })
    }
}

/// Specification of an event-based burn trigger.
#[derive(Debug, Clone, PartialEq)]
pub struct EventTrigger {
    /// The event condition to detect.
    pub condition: EventCondition,
    /// Which occurrence to fire on (1 = first, 2 = second, etc.).
    pub occurrence: u32,
    /// Optional time window `[t_min, t_max]` restricting the search.
    pub window: Option<[f64; 2]>,
    /// Offset in seconds applied after the event is detected.
    /// Allows patterns like "burn 30 seconds after periapsis".
    pub offset: f64,
}

/// How a burn's application time is determined.
#[derive(Debug, Clone, PartialEq)]
pub enum BurnTrigger {
    /// Absolute epoch (seconds from t0). Original behavior.
    Epoch(f64),
    /// Triggered by an orbital event.
    Event(EventTrigger),
}

/// Specification of a single impulsive burn.
#[derive(Debug, Clone, PartialEq)]
pub enum FrameOriginRef {
    /// Use the integration frame origin directly.
    IntegrationOrigin,
    /// Use the scenario's central body.
    CentralBody,
    /// Use a named body resolved during preparation.
    Body(BodyRegistryKey),
}

/// Complete frame specification for a burn's delta-V vector.
#[derive(Debug, Clone, PartialEq)]
pub struct FrameReference {
    /// Basis directions in which the delta-V is expressed.
    pub basis: BurnFrame,
    /// Origin used to compute the relative state for local orbital frames.
    pub origin: FrameOriginRef,
}

impl Default for FrameReference {
    fn default() -> Self {
        Self {
            basis: BurnFrame::Inertial,
            origin: FrameOriginRef::IntegrationOrigin,
        }
    }
}

impl FrameReference {
    pub fn new(basis: BurnFrame, origin: FrameOriginRef) -> Self {
        Self { basis, origin }
    }

    pub fn integration_origin(basis: BurnFrame) -> Self {
        Self::new(basis, FrameOriginRef::IntegrationOrigin)
    }

    fn collect_referenced_body_ids(&self, out: &mut Vec<BodyRegistryKey>) -> LeibnizResult<()> {
        if let FrameOriginRef::Body(name) = &self.origin {
            out.push(name.clone());
        }
        Ok(())
    }
}

/// Specification of a single impulsive burn.
#[derive(Debug, Clone, PartialEq)]
pub struct ImpulsiveBurnSpec {
    /// How the burn time is determined.
    pub trigger: BurnTrigger,
    /// Delta-V vector (km/s).
    pub delta_v: [f64; 3],
    /// Complete frame specification for `delta_v`.
    pub frame: FrameReference,
}

impl ImpulsiveBurnSpec {
    /// Create a burn at a fixed epoch with inertial frame.
    pub fn new(epoch: f64, delta_v: [f64; 3]) -> Self {
        Self {
            trigger: BurnTrigger::Epoch(epoch),
            delta_v,
            frame: FrameReference::integration_origin(BurnFrame::Inertial),
        }
    }

    /// Create a burn at a fixed epoch with a specified frame.
    pub fn with_frame(epoch: f64, delta_v: [f64; 3], frame: BurnFrame) -> Self {
        Self {
            trigger: BurnTrigger::Epoch(epoch),
            delta_v,
            frame: FrameReference::integration_origin(frame),
        }
    }

    /// Create a burn triggered by an orbital event.
    pub fn event_triggered(trigger: EventTrigger, delta_v: [f64; 3], frame: BurnFrame) -> Self {
        Self {
            trigger: BurnTrigger::Event(trigger),
            delta_v,
            frame: FrameReference::integration_origin(frame),
        }
    }

    /// Return the explicit epoch for epoch-triggered burns.
    pub fn epoch(&self) -> Option<f64> {
        match &self.trigger {
            BurnTrigger::Epoch(epoch) => Some(*epoch),
            BurnTrigger::Event(_) => None,
        }
    }

    /// Delta-V magnitude (km/s).
    pub fn magnitude(&self) -> f64 {
        norm3(self.delta_v)
    }

    /// True if this burn's trigger is a fixed epoch.
    pub fn is_epoch_trigger(&self) -> bool {
        matches!(self.trigger, BurnTrigger::Epoch(_))
    }

    /// True if this burn's trigger is event-based.
    pub fn is_event_trigger(&self) -> bool {
        matches!(self.trigger, BurnTrigger::Event(_))
    }
}

#[derive(Debug, Clone, PartialEq)]
pub enum FiniteBurnDuration {
    FixedSeconds(f64),
    UntilEvent(EventCondition),
    UntilDepletion,
}

#[derive(Debug, Clone)]
pub struct FiniteBurnSpec {
    pub thruster_throttles: Vec<(String, f64)>,
    pub trigger: BurnTrigger,
    pub duration: FiniteBurnDuration,
    pub frame: FrameReference,
    pub guidance: SharedGuidanceLaw,
}

impl PartialEq for FiniteBurnSpec {
    fn eq(&self, other: &Self) -> bool {
        self.thruster_throttles == other.thruster_throttles
            && self.trigger == other.trigger
            && self.duration == other.duration
            && self.frame == other.frame
            && Arc::ptr_eq(&self.guidance, &other.guidance)
    }
}

/// A single command in a maneuver plan.
#[derive(Debug, Clone, PartialEq)]
pub enum ManeuverCommand {
    /// Instantaneous velocity change.
    Impulsive(ImpulsiveBurnSpec),
    /// Continuous thrust over a duration with an associated guidance law.
    Finite(FiniteBurnSpec),
    // LowThrust(LowThrustSpec),
}

impl ManeuverCommand {
    pub fn as_impulsive(&self) -> Option<&ImpulsiveBurnSpec> {
        match self {
            Self::Impulsive(burn) => Some(burn),
            Self::Finite(_) => None,
        }
    }

    pub fn is_impulsive(&self) -> bool {
        matches!(self, Self::Impulsive(_))
    }

    pub fn as_finite(&self) -> Option<&FiniteBurnSpec> {
        match self {
            Self::Impulsive(_) => None,
            Self::Finite(burn) => Some(burn),
        }
    }

    pub fn is_finite(&self) -> bool {
        matches!(self, Self::Finite(_))
    }

    fn fixed_epoch(&self) -> Option<f64> {
        match self {
            Self::Impulsive(burn) => burn.epoch(),
            Self::Finite(burn) => match &burn.trigger {
                BurnTrigger::Epoch(epoch) => Some(*epoch),
                BurnTrigger::Event(_) => None,
            },
        }
    }

    fn deterministic_end_epoch(&self) -> Option<f64> {
        match self {
            Self::Impulsive(burn) => burn.epoch(),
            Self::Finite(burn) => match (&burn.trigger, &burn.duration) {
                (BurnTrigger::Epoch(epoch), FiniteBurnDuration::FixedSeconds(duration)) => {
                    Some(*epoch + *duration)
                }
                _ => None,
            },
        }
    }
}

/// A planned sequence of maneuver commands.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ManeuverPlan {
    commands: Vec<ManeuverCommand>,
}

pub const MAX_MANEUVER_COMMANDS: usize = 10_000;
/// Includes the public 1,000-point simulation grid (999 scheduler intervals),
/// two command boundaries, and the default 100,000-step integrator budget.
pub const MAX_MANEUVER_EXECUTION_WORK: usize = 100_100_000;
/// Maximum dense-output rows retained by one incremental finite-burn chunk.
///
/// The propagation runtime clamps its per-chunk output grid to this ceiling;
/// simulation preflight uses the same value to account for every scheduler-
/// bounded burn chunk before execution.
pub const MAX_FINITE_BURN_DENSE_ROWS_PER_SEGMENT: usize = 64;
/// Minimum dense-output rows used by one maneuver event-search scan.
pub const MIN_MANEUVER_EVENT_SEARCH_ROWS_PER_SEGMENT: usize = 10;

/// Conservative scheduler-bounded execution shape for one maneuver plan.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ManeuverExecutionEstimate {
    execution_tick_count: usize,
    command_count: usize,
    integration_repetition_count: usize,
    retained_segment_count: usize,
    finite_burn_segment_count: usize,
    impulsive_segment_count: usize,
    event_search_segment_count: usize,
    event_refinement_repetition_count: usize,
}

impl ManeuverExecutionEstimate {
    pub const fn execution_tick_count(self) -> usize {
        self.execution_tick_count
    }

    pub const fn command_count(self) -> usize {
        self.command_count
    }

    pub const fn integration_repetition_count(self) -> usize {
        self.integration_repetition_count
    }

    pub const fn retained_segment_count(self) -> usize {
        self.retained_segment_count
    }

    pub const fn finite_burn_segment_count(self) -> usize {
        self.finite_burn_segment_count
    }

    pub const fn impulsive_segment_count(self) -> usize {
        self.impulsive_segment_count
    }

    pub const fn event_search_segment_count(self) -> usize {
        self.event_search_segment_count
    }

    pub const fn event_refinement_repetition_count(self) -> usize {
        self.event_refinement_repetition_count
    }
}

/// Shared allocation and segmented-propagation budget for maneuver plans.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ManeuverPlanWorkBudget;

impl ManeuverPlanWorkBudget {
    pub fn validate_command_count(self, command_count: usize) -> LeibnizResult<()> {
        if command_count > MAX_MANEUVER_COMMANDS {
            return Err(LeibnizError::validation(format!(
                "maneuver command count {command_count} exceeds ceiling {MAX_MANEUVER_COMMANDS}"
            )));
        }
        Ok(())
    }

    pub fn estimate_execution(
        self,
        commands: &[ManeuverCommand],
        execution_tick_count: usize,
    ) -> LeibnizResult<ManeuverExecutionEstimate> {
        self.validate_command_count(commands.len())?;
        if execution_tick_count == 0 {
            return Err(LeibnizError::validation(
                "maneuver execution tick count must be greater than zero",
            ));
        }

        let command_count = commands.len();
        let finite_burn_count = commands
            .iter()
            .filter(|command| command.is_finite())
            .count();
        let event_trigger_count = commands.iter().try_fold(0usize, |count, command| {
            let event_trigger = usize::from(match command {
                ManeuverCommand::Impulsive(burn) => burn.is_event_trigger(),
                ManeuverCommand::Finite(burn) => matches!(&burn.trigger, BurnTrigger::Event(_)),
            });
            count.checked_add(event_trigger).ok_or_else(|| {
                LeibnizError::validation("maneuver event-trigger count arithmetic overflowed")
            })
        })?;

        self.estimate_counts(
            command_count,
            finite_burn_count,
            event_trigger_count,
            execution_tick_count,
        )
    }

    /// Estimate a DTO-declared plan whose supported grammar contains only
    /// fixed-epoch impulsive commands.
    pub fn estimate_epoch_impulsive_execution(
        self,
        command_count: usize,
        execution_tick_count: usize,
    ) -> LeibnizResult<ManeuverExecutionEstimate> {
        self.validate_command_count(command_count)?;
        self.estimate_counts(command_count, 0, 0, execution_tick_count)
    }

    fn estimate_counts(
        self,
        command_count: usize,
        finite_burn_count: usize,
        event_trigger_count: usize,
        execution_tick_count: usize,
    ) -> LeibnizResult<ManeuverExecutionEstimate> {
        if execution_tick_count == 0 {
            return Err(LeibnizError::validation(
                "maneuver execution tick count must be greater than zero",
            ));
        }
        if finite_burn_count > command_count {
            return Err(LeibnizError::validation(
                "maneuver finite-burn count cannot exceed command count",
            ));
        }
        let impulsive_count = command_count - finite_burn_count;

        // Scheduler intervals form the base retained integration partition.
        // A command can introduce at most two additional boundaries (its
        // application/start and completion), including the one-row segment
        // retained for an impulse.
        let retained_segment_count = command_count
            .checked_mul(2)
            .and_then(|transitions| execution_tick_count.checked_add(transitions))
            .ok_or_else(|| {
                LeibnizError::validation("maneuver retained-segment count arithmetic overflowed")
            })?;
        // Finite-burn intervals partition the same scheduler timeline. Across
        // the run there can be at most one boundary-crossing chunk per tick,
        // plus one terminal chunk for each finite command.
        let finite_burn_segment_count = if finite_burn_count == 0 {
            0
        } else {
            execution_tick_count
                .checked_add(finite_burn_count)
                .ok_or_else(|| {
                    LeibnizError::validation(
                        "maneuver finite-burn segment count arithmetic overflowed",
                    )
                })?
        };
        // Event searches retain their one authoritative integrated span. Those
        // spans partition scheduler intervals and can add one terminal span at
        // each event-trigger transition.
        let event_search_segment_count = if event_trigger_count == 0 {
            0
        } else {
            execution_tick_count
                .checked_add(event_trigger_count)
                .ok_or_else(|| {
                    LeibnizError::validation(
                        "maneuver event-search segment count arithmetic overflowed",
                    )
                })?
        };
        // A located trigger is refined once inside its detected bracket. The
        // search span itself is not re-integrated.
        let event_refinement_repetition_count = event_trigger_count;
        let integration_repetition_count = retained_segment_count
            .checked_add(event_refinement_repetition_count)
            .ok_or_else(|| {
                LeibnizError::validation(
                    "maneuver integration-repetition count arithmetic overflowed",
                )
            })?;

        Ok(ManeuverExecutionEstimate {
            execution_tick_count,
            command_count,
            integration_repetition_count,
            retained_segment_count,
            finite_burn_segment_count,
            impulsive_segment_count: impulsive_count,
            event_search_segment_count,
            event_refinement_repetition_count,
        })
    }

    pub fn validate_execution(
        self,
        estimate: ManeuverExecutionEstimate,
        maximum_integration_steps: usize,
    ) -> LeibnizResult<usize> {
        self.validate_execution_with_limit(
            estimate,
            maximum_integration_steps,
            MAX_MANEUVER_EXECUTION_WORK,
        )
    }

    pub fn validate_execution_with_limit(
        self,
        estimate: ManeuverExecutionEstimate,
        integration_step_work: usize,
        maximum_work: usize,
    ) -> LeibnizResult<usize> {
        if estimate.command_count == 0 {
            return Ok(0);
        }
        if integration_step_work == 0 {
            return Err(LeibnizError::validation(
                "maneuver execution requires positive integration-step work",
            ));
        }
        if maximum_work == 0 {
            return Err(LeibnizError::validation(
                "maneuver execution-work ceiling must be greater than zero",
            ));
        }
        // The caller canonicalizes adaptive run-wide step pools versus
        // repeated fixed-step grids. Segment/command handling then contributes
        // additional linear scheduler work.
        let work = integration_step_work
            .checked_add(estimate.integration_repetition_count)
            .and_then(|value| value.checked_add(estimate.command_count))
            .ok_or_else(|| {
                LeibnizError::validation("maneuver execution-work arithmetic overflowed")
            })?;
        if work > maximum_work {
            return Err(LeibnizError::validation(format!(
                "maneuver execution work {work} exceeds configured ceiling {maximum_work}"
            )));
        }
        Ok(work)
    }
}

impl ManeuverPlan {
    pub fn new(commands: Vec<ManeuverCommand>) -> LeibnizResult<Validated<Self>> {
        Self { commands }.validate()
    }

    pub fn is_empty(&self) -> bool {
        self.commands.is_empty()
    }

    pub fn len(&self) -> usize {
        self.commands.len()
    }

    pub fn commands(&self) -> &[ManeuverCommand] {
        &self.commands
    }

    /// Whether execution needs the maneuver subsystem's event authority.
    ///
    /// Event-triggered commands search for their trigger surface, while every
    /// finite burn owns a completion/depletion event channel. The current
    /// integrator supports one event authority per span, so propagation-level
    /// locators must be rejected before execution when this returns true.
    pub(crate) fn requires_event_authority(&self) -> bool {
        self.commands.iter().any(|command| match command {
            ManeuverCommand::Impulsive(burn) => burn.is_event_trigger(),
            ManeuverCommand::Finite(_) => true,
        })
    }

    pub fn validate_execution_work(
        &self,
        maximum_integration_steps: usize,
    ) -> LeibnizResult<usize> {
        let estimate = self.execution_estimate(1)?;
        ManeuverPlanWorkBudget.validate_execution(estimate, maximum_integration_steps)
    }

    pub fn validate_incremental_execution_work(
        &self,
        execution_tick_count: usize,
        maximum_integration_steps: usize,
    ) -> LeibnizResult<usize> {
        self.validate_incremental_execution_work_with_limit(
            execution_tick_count,
            maximum_integration_steps,
            MAX_MANEUVER_EXECUTION_WORK,
        )
    }

    pub fn validate_incremental_execution_work_with_limit(
        &self,
        execution_tick_count: usize,
        maximum_integration_steps: usize,
        maximum_work: usize,
    ) -> LeibnizResult<usize> {
        let estimate = self.execution_estimate(execution_tick_count)?;
        ManeuverPlanWorkBudget.validate_execution_with_limit(
            estimate,
            maximum_integration_steps,
            maximum_work,
        )
    }

    pub fn execution_estimate(
        &self,
        execution_tick_count: usize,
    ) -> LeibnizResult<ManeuverExecutionEstimate> {
        ManeuverPlanWorkBudget.estimate_execution(&self.commands, execution_tick_count)
    }

    /// Conservative retained-segment count for one direct, unscheduled run.
    pub(crate) fn maximum_integration_segments(&self) -> LeibnizResult<usize> {
        Ok(self.execution_estimate(1)?.retained_segment_count())
    }

    pub fn impulsive_burns(&self) -> impl Iterator<Item = &ImpulsiveBurnSpec> {
        self.commands
            .iter()
            .filter_map(ManeuverCommand::as_impulsive)
    }

    pub(crate) fn impulsive_delta_v_sum_km_s(&self) -> f64 {
        self.impulsive_burns()
            .map(ImpulsiveBurnSpec::magnitude)
            .sum()
    }

    pub(crate) fn referenced_body_ids(&self) -> LeibnizResult<Vec<BodyRegistryKey>> {
        let mut body_ids = Vec::new();
        for command in &self.commands {
            command.collect_referenced_body_ids(&mut body_ids)?;
        }
        Ok(body_ids)
    }

    /// Resolve legacy positional body references once at the validated
    /// request boundary. Runtime preparation thereafter uses stable symbolic
    /// body identities and never depends on a filtered provider ordering.
    pub(crate) fn resolve_body_indices(
        &self,
        body_order: &[BodyRegistryKey],
    ) -> LeibnizResult<Self> {
        Ok(Self {
            commands: self
                .commands
                .iter()
                .map(|command| command.resolve_body_indices(body_order))
                .collect::<LeibnizResult<Vec<_>>>()?,
        })
    }

    /// Copy of this plan with absolute-axis fixed times shifted by `-shift_s`:
    /// burn trigger epochs and event-trigger search windows that ride the
    /// absolute `et` axis. Durations and post-event offsets are time DELTAS
    /// and stay unchanged. Relative-axis times (O(mission span)) pass through
    /// — see [`crate::dynamics::propagation::time_axis::is_absolute_axis_time`].
    ///
    /// Part of the FROZEN input time-axis normalization
    /// (`dynamics/propagation/time_axis.rs`): every request with a non-zero
    /// epoch anchor selectively rebases absolute plan times, independently
    /// of whether `t_eval` arrived on the absolute or relative axis. `span_s`
    /// is the epoch-relative grid span, used to detect and REJECT payload
    /// times that are ambiguous under the magnitude heuristic (a time within
    /// one span of both axis origins — see
    /// [`crate::dynamics::propagation::time_axis::is_ambiguous_axis_time`])
    /// instead of silently misclassifying them. A selective shift preserves
    /// command ordering for realistic inputs, so a validated plan stays
    /// valid.
    pub(crate) fn rebased_by_s(&self, shift_s: f64, span_s: f64) -> LeibnizResult<Self> {
        Ok(Self {
            commands: self
                .commands
                .iter()
                .map(|command| command.rebased_by_s(shift_s, span_s))
                .collect::<LeibnizResult<Vec<_>>>()?,
        })
    }
}

impl BurnTrigger {
    /// Time-axis rebase: absolute-axis fixed epochs and event search windows
    /// shift by `-shift_s`; relative-axis times and the post-detection
    /// `offset` (a delta) are unchanged. Errors when a fixed epoch or window
    /// bound is ambiguous under the magnitude heuristic for the given
    /// `span_s` (see [`ManeuverPlan::rebased_by_s`]), and when a rebased
    /// event window would no longer satisfy `t_min < t_max`.
    fn rebased_by_s(&self, shift_s: f64, span_s: f64) -> LeibnizResult<Self> {
        use crate::dynamics::propagation::time_axis::rebase_time_checked;
        match self {
            Self::Epoch(epoch) => Ok(Self::Epoch(rebase_time_checked(
                *epoch,
                shift_s,
                span_s,
                "maneuver burn epoch",
            )?)),
            Self::Event(trigger) => {
                let window = trigger
                    .window
                    .map(|[t_min, t_max]| {
                        let t_min =
                            rebase_time_checked(t_min, shift_s, span_s, "event window bound")?;
                        let t_max =
                            rebase_time_checked(t_max, shift_s, span_s, "event window bound")?;
                        if t_min >= t_max {
                            return Err(LeibnizError::validation(format!(
                                "time-axis normalization inverted the event window: rebased \
                                 bounds [{t_min}, {t_max}] no longer satisfy t_min < t_max \
                                 (shift {shift_s} s); author event window bounds on ONE axis \
                                 (epoch-relative seconds recommended)"
                            )));
                        }
                        Ok([t_min, t_max])
                    })
                    .transpose()?;
                Ok(Self::Event(EventTrigger {
                    window,
                    ..trigger.clone()
                }))
            }
        }
    }
}

impl ManeuverCommand {
    /// Time-axis rebase over the command's trigger (see
    /// [`ManeuverPlan::rebased_by_s`]).
    fn rebased_by_s(&self, shift_s: f64, span_s: f64) -> LeibnizResult<Self> {
        Ok(match self {
            Self::Impulsive(burn) => Self::Impulsive(ImpulsiveBurnSpec {
                trigger: burn.trigger.rebased_by_s(shift_s, span_s)?,
                ..burn.clone()
            }),
            Self::Finite(burn) => Self::Finite(FiniteBurnSpec {
                trigger: burn.trigger.rebased_by_s(shift_s, span_s)?,
                ..burn.clone()
            }),
        })
    }
}

impl BurnTrigger {
    fn collect_referenced_body_ids(&self, out: &mut Vec<BodyRegistryKey>) -> LeibnizResult<()> {
        if let Self::Event(trigger) = self {
            trigger.condition.collect_referenced_body_ids(out)?;
        }
        Ok(())
    }

    fn resolve_body_indices(&self, body_order: &[BodyRegistryKey]) -> LeibnizResult<Self> {
        Ok(match self {
            Self::Epoch(epoch) => Self::Epoch(*epoch),
            Self::Event(trigger) => Self::Event(EventTrigger {
                condition: trigger.condition.resolve_body_indices(body_order)?,
                ..trigger.clone()
            }),
        })
    }
}

impl ManeuverCommand {
    fn collect_referenced_body_ids(&self, out: &mut Vec<BodyRegistryKey>) -> LeibnizResult<()> {
        match self {
            Self::Impulsive(burn) => {
                burn.trigger.collect_referenced_body_ids(out)?;
                burn.frame.collect_referenced_body_ids(out)?;
            }
            Self::Finite(burn) => {
                burn.trigger.collect_referenced_body_ids(out)?;
                if let FiniteBurnDuration::UntilEvent(condition) = &burn.duration {
                    condition.collect_referenced_body_ids(out)?;
                }
                burn.frame.collect_referenced_body_ids(out)?;
            }
        }
        Ok(())
    }

    fn resolve_body_indices(&self, body_order: &[BodyRegistryKey]) -> LeibnizResult<Self> {
        Ok(match self {
            Self::Impulsive(burn) => Self::Impulsive(ImpulsiveBurnSpec {
                trigger: burn.trigger.resolve_body_indices(body_order)?,
                ..burn.clone()
            }),
            Self::Finite(burn) => Self::Finite(FiniteBurnSpec {
                trigger: burn.trigger.resolve_body_indices(body_order)?,
                duration: match &burn.duration {
                    FiniteBurnDuration::UntilEvent(condition) => {
                        FiniteBurnDuration::UntilEvent(condition.resolve_body_indices(body_order)?)
                    }
                    other => other.clone(),
                },
                ..burn.clone()
            }),
        })
    }
}

impl Validatable for ManeuverPlan {
    fn validate(self) -> LeibnizResult<Validated<Self>> {
        ManeuverPlanWorkBudget.validate_command_count(self.commands.len())?;
        for (index, command) in self.commands.iter().enumerate() {
            match command {
                ManeuverCommand::Impulsive(burn) => validate_impulsive_burn(index, burn)?,
                ManeuverCommand::Finite(burn) => validate_finite_burn(index, burn)?,
            }
        }
        validate_command_order(&self.commands)?;

        Ok(Validated::new(self))
    }
}

fn validate_command_order(commands: &[ManeuverCommand]) -> LeibnizResult<()> {
    let mut last_fixed_epoch: Option<f64> = None;
    let mut active_segment_end: Option<f64> = None;
    for (index, command) in commands.iter().enumerate() {
        let Some(epoch) = command.fixed_epoch() else {
            if let Some(segment_end) = command.deterministic_end_epoch() {
                active_segment_end = Some(
                    active_segment_end.map_or(segment_end, |current| current.max(segment_end)),
                );
            }
            continue;
        };
        if let Some(previous_epoch) = last_fixed_epoch
            && epoch < previous_epoch
        {
            return Err(LeibnizError::validation(format!(
                "maneuver command {index} epoch is out of order"
            )));
        }
        if let Some(segment_end) = active_segment_end
            && epoch < segment_end - 1.0e-12
        {
            return Err(LeibnizError::validation(format!(
                "maneuver command {index} starts at epoch {epoch}, which overlaps an earlier active segment ending at {segment_end}"
            )));
        }
        last_fixed_epoch = Some(epoch);
        if let Some(segment_end) = command.deterministic_end_epoch() {
            active_segment_end =
                Some(active_segment_end.map_or(segment_end, |current| current.max(segment_end)));
        }
    }
    Ok(())
}

fn validate_impulsive_burn(index: usize, burn: &ImpulsiveBurnSpec) -> LeibnizResult<()> {
    require_all_finite(&burn.delta_v, &format!("maneuver command {index} delta_v"))?;
    validate_trigger(index, &burn.trigger)?;
    validate_frame_reference(index, &burn.frame)?;
    Ok(())
}

fn validate_trigger(index: usize, trigger: &BurnTrigger) -> LeibnizResult<()> {
    match trigger {
        BurnTrigger::Epoch(epoch) => {
            require_finite(*epoch, &format!("maneuver command {index} epoch"))?;
            if *epoch < 0.0 {
                return Err(LeibnizError::validation(format!(
                    "maneuver command {index} epoch must be finite and non-negative"
                )));
            }
        }
        BurnTrigger::Event(trigger) => {
            if trigger.occurrence < 1 {
                return Err(LeibnizError::validation(format!(
                    "maneuver command {index} occurrence must be >= 1"
                )));
            }
            validate_event_condition(index, &trigger.condition)?;
            require_finite(
                *&trigger.offset,
                &format!("maneuver command {index} offset"),
            )?;
            if trigger.offset < 0.0 {
                return Err(LeibnizError::validation(format!(
                    "maneuver command {index} post-event offset must be non-negative"
                )));
            }
            if let Some([start, end]) = trigger.window {
                require_finite(start, &format!("maneuver command {index} window start"))?;
                require_finite(end, &format!("maneuver command {index} window end"))?;
                if end <= start {
                    return Err(LeibnizError::validation(format!(
                        "maneuver command {index} window end must be greater than start"
                    )));
                }
            }
        }
    }
    Ok(())
}

fn validate_event_condition(index: usize, condition: &EventCondition) -> LeibnizResult<()> {
    match condition {
        EventCondition::Periapsis
        | EventCondition::Apoapsis
        | EventCondition::AscendingNode
        | EventCondition::DescendingNode => {}
        EventCondition::PlaneCrossing { normal } => {
            if normal.iter().any(|component| !component.is_finite())
                || normal
                    .iter()
                    .map(|component| component * component)
                    .sum::<f64>()
                    <= 0.0
            {
                return Err(LeibnizError::validation(format!(
                    "maneuver command {index} plane normal must be finite and non-zero"
                )));
            }
        }
        EventCondition::TrueAnomaly { angle_deg } => {
            require_finite(
                *angle_deg,
                &format!("maneuver command {index} true anomaly target"),
            )?;
        }
        EventCondition::Radius { radius_km, .. } => {
            require_positive_finite(
                *radius_km,
                &format!("maneuver command {index} radius target"),
            )?;
        }
        EventCondition::ClosestApproach { body }
        | EventCondition::SoiEntry { body }
        | EventCondition::SoiExit { body } => {
            validate_event_body_ref(index, "body", body)?;
        }
        EventCondition::EclipseEntry {
            occulting_body,
            sun,
        }
        | EventCondition::EclipseExit {
            occulting_body,
            sun,
        } => {
            validate_event_body_ref(index, "occulting body", occulting_body)?;
            validate_event_body_ref(index, "sun", sun)?;
        }
        EventCondition::InOrbitalFrame { condition, frame } => {
            if !condition.is_unframed_orbital() {
                return Err(LeibnizError::validation(format!(
                    "maneuver command {index} explicit orbital frame must wrap exactly one unframed apsis, node, plane-crossing, true-anomaly, or radius condition"
                )));
            }
            if let OrbitalEventFrameRef::Body(body) = frame {
                validate_event_body_ref(index, "orbital event body", body)?;
            }
            validate_event_condition(index, condition)?;
        }
    }
    Ok(())
}

fn validate_event_body_ref(
    _index: usize,
    _label: &str,
    body_ref: &EventBodyRef,
) -> LeibnizResult<()> {
    match body_ref {
        EventBodyRef::Index(_) => Ok(()),
        EventBodyRef::Name(_) => Ok(()),
    }
}

fn validate_frame_reference(_index: usize, frame: &FrameReference) -> LeibnizResult<()> {
    match &frame.origin {
        FrameOriginRef::IntegrationOrigin | FrameOriginRef::CentralBody => {}
        FrameOriginRef::Body(_) => {}
    }

    Ok(())
}

fn validate_finite_burn(index: usize, burn: &FiniteBurnSpec) -> LeibnizResult<()> {
    if burn.thruster_throttles.is_empty() {
        return Err(LeibnizError::validation(format!(
            "maneuver command {index} finite burn must include at least one thruster throttle"
        )));
    }

    validate_trigger(index, &burn.trigger)?;
    validate_frame_reference(index, &burn.frame)?;

    for (thruster_index, (thruster_name, throttle)) in burn.thruster_throttles.iter().enumerate() {
        if thruster_name.trim().is_empty() {
            return Err(LeibnizError::validation(format!(
                "maneuver command {index} finite burn thruster {thruster_index} name must not be empty"
            )));
        }
        require_finite(
            *throttle,
            &format!("maneuver command {index} finite burn throttle {thruster_index}"),
        )?;
        if !(0.0..=1.0).contains(throttle) {
            return Err(LeibnizError::validation(format!(
                "maneuver command {index} finite burn throttle {thruster_index} must be in [0.0, 1.0]"
            )));
        }
    }
    if !burn
        .thruster_throttles
        .iter()
        .any(|(_, throttle)| *throttle > 0.0)
    {
        return Err(LeibnizError::validation(format!(
            "maneuver command {index} finite burn must command at least one positive thruster throttle"
        )));
    }
    burn.guidance.validate().map_err(|error| {
        LeibnizError::validation(format!(
            "maneuver command {index} finite guidance is invalid: {error}"
        ))
    })?;

    match &burn.duration {
        FiniteBurnDuration::FixedSeconds(seconds) => require_positive_finite(
            *seconds,
            &format!("maneuver command {index} finite burn duration"),
        )?,
        FiniteBurnDuration::UntilEvent(condition) => validate_event_condition(index, condition)?,
        FiniteBurnDuration::UntilDepletion => {}
    }

    Ok(())
}

impl PartialEq<BurnFrame> for FrameReference {
    fn eq(&self, other: &BurnFrame) -> bool {
        self.basis == *other
    }
}

impl PartialEq<FrameReference> for BurnFrame {
    fn eq(&self, other: &FrameReference) -> bool {
        *self == other.basis
    }
}

#[cfg(test)]
mod tests {
    use std::sync::Arc;

    use super::*;
    use crate::dynamics::maneuvers::guidance::{FixedGuidance, GuidanceCommand, GuidanceLaw};

    #[test]
    fn maneuver_plan_budget_uses_one_run_wide_step_pool_and_rejects_low_override() {
        ManeuverPlanWorkBudget
            .validate_command_count(MAX_MANEUVER_COMMANDS)
            .expect("documented command maximum should validate");
        assert!(
            ManeuverPlanWorkBudget
                .validate_command_count(MAX_MANEUVER_COMMANDS + 1)
                .is_err()
        );

        let plan = ManeuverPlan {
            commands: vec![ManeuverCommand::Finite(finite_burn_spec(
                1.0,
                FiniteBurnDuration::FixedSeconds(10_000.0),
            ))],
        };
        let maximum_steps = 10_000_000;
        let exact = plan
            .execution_estimate(1_000)
            .expect("one thousand ticks should fit structural arithmetic");
        assert_eq!(exact.integration_repetition_count(), 1_002);
        assert_eq!(exact.retained_segment_count(), 1_002);
        assert_eq!(exact.finite_burn_segment_count(), 1_001);
        let work = ManeuverPlanWorkBudget
            .validate_execution(exact, maximum_steps)
            .expect("default run-wide step pool must admit a 1,000-tick maneuver run");
        assert_eq!(work, 10_001_003);
        let error = ManeuverPlanWorkBudget
            .validate_execution_with_limit(exact, maximum_steps, work - 1)
            .expect_err("an explicit maneuver-work cap below the estimate must reject");
        assert!(error.to_string().contains("configured ceiling"));
        ManeuverPlanWorkBudget
            .validate_execution_with_limit(exact, maximum_steps, work)
            .expect("the exact explicit maneuver-work cap must validate");
        assert!(plan.execution_estimate(usize::MAX).is_err());
    }

    #[test]
    fn default_simulation_grid_and_integrator_budget_admit_one_maneuver() {
        let estimate = ManeuverPlanWorkBudget
            .estimate_epoch_impulsive_execution(1, 999)
            .expect("default simulation maneuver shape should validate");

        ManeuverPlanWorkBudget
            .validate_execution(estimate, 100_000)
            .expect("public simulation defaults must fit the maneuver work ceiling");
    }

    #[test]
    fn default_simulation_grid_and_integrator_budget_admit_one_event_maneuver() {
        let plan = ManeuverPlan {
            commands: vec![ManeuverCommand::Impulsive(
                ImpulsiveBurnSpec::event_triggered(
                    EventTrigger {
                        condition: EventCondition::Periapsis,
                        occurrence: 1,
                        window: None,
                        offset: 0.0,
                    },
                    [0.0, 0.001, 0.0],
                    BurnFrame::Inertial,
                ),
            )],
        };
        let estimate = plan
            .execution_estimate(999)
            .expect("default event-maneuver shape should validate");

        assert_eq!(estimate.integration_repetition_count(), 1_002);
        ManeuverPlanWorkBudget
            .validate_execution(estimate, 100_000)
            .expect("public simulation defaults must fit one event-triggered maneuver");
    }

    #[test]
    fn event_search_is_one_retained_tick_span_plus_one_command_refinement() {
        let plan = ManeuverPlan {
            commands: vec![ManeuverCommand::Impulsive(
                ImpulsiveBurnSpec::event_triggered(
                    EventTrigger {
                        condition: EventCondition::Periapsis,
                        occurrence: 1,
                        window: None,
                        offset: 0.0,
                    },
                    [0.0, 0.001, 0.0],
                    BurnFrame::Inertial,
                ),
            )],
        };

        let estimate = plan
            .execution_estimate(10)
            .expect("event-triggered execution shape should validate");

        assert_eq!(estimate.retained_segment_count(), 12);
        assert_eq!(estimate.event_search_segment_count(), 11);
        assert_eq!(estimate.event_refinement_repetition_count(), 1);
        assert_eq!(estimate.integration_repetition_count(), 13);
    }

    #[derive(Debug)]
    struct InvalidGuidance;

    impl GuidanceLaw for InvalidGuidance {
        fn validate(&self) -> LeibnizResult<()> {
            Err(LeibnizError::validation(
                "test guidance configuration is invalid",
            ))
        }

        fn evaluate(&self, _t: f64, _state: &[f64]) -> LeibnizResult<GuidanceCommand> {
            GuidanceCommand::new([1.0, 0.0, 0.0], 0.5)
        }
    }

    #[test]
    fn fixed_epoch_burn_defaults_to_integration_origin() {
        let burn = ImpulsiveBurnSpec::new(120.0, [0.1, 0.0, 0.0]);

        assert_eq!(burn.frame.basis, BurnFrame::Inertial);
        assert_eq!(burn.frame.origin, FrameOriginRef::IntegrationOrigin);
    }

    #[test]
    fn frame_reference_keeps_custom_basis_and_origin() {
        let burn = ImpulsiveBurnSpec::with_frame(120.0, [0.0, 0.1, 0.0], BurnFrame::Vnb);

        assert_eq!(
            burn.frame,
            FrameReference {
                basis: BurnFrame::Vnb,
                origin: FrameOriginRef::IntegrationOrigin,
            }
        );
    }

    #[test]
    fn impulsive_burn_debug_output_stays_symbolic() {
        let burn = ImpulsiveBurnSpec::new(120.0, [0.0, 0.1, 0.0]);

        let debug = format!("{burn:?}");

        assert!(debug.contains("trigger"));
        assert!(debug.contains("delta_v"));
        assert!(debug.contains("frame"));
        assert!(
            !debug.contains("resolved_epoch"),
            "declarative maneuver grammar must not expose runtime-only resolved epochs: {debug}"
        );
    }

    #[test]
    fn maneuver_command_impulsive_accessors_round_trip() {
        let burn = ImpulsiveBurnSpec::new(10.0, [0.0, 0.1, 0.0]);
        let command = ManeuverCommand::Impulsive(burn.clone());

        assert!(command.is_impulsive());
        assert_eq!(command.as_impulsive(), Some(&burn));
    }

    fn finite_burn_spec(throttle: f64, duration: FiniteBurnDuration) -> FiniteBurnSpec {
        FiniteBurnSpec {
            thruster_throttles: vec![("main".to_string(), throttle)],
            trigger: BurnTrigger::Epoch(30.0),
            duration,
            frame: FrameReference::integration_origin(BurnFrame::Vnb),
            guidance: Arc::new(
                FixedGuidance::new([1.0, 0.0, 0.0], 0.5).expect("fixed guidance should build"),
            ),
        }
    }

    #[test]
    fn validated_request_body_order_can_canonicalize_event_indices_once() {
        let plan = ManeuverPlan {
            commands: vec![ManeuverCommand::Impulsive(
                ImpulsiveBurnSpec::event_triggered(
                    EventTrigger {
                        condition: EventCondition::ClosestApproach {
                            body: EventBodyRef::Index(1),
                        },
                        occurrence: 1,
                        window: None,
                        offset: 0.0,
                    },
                    [0.0, 0.001, 0.0],
                    BurnFrame::Inertial,
                ),
            )],
        };
        let body_order = [
            BodyRegistryKey::from_static("earth"),
            BodyRegistryKey::from_static("moon"),
        ];

        let resolved = plan
            .resolve_body_indices(&body_order)
            .expect("in-range body index should resolve");
        let ManeuverCommand::Impulsive(burn) = &resolved.commands()[0] else {
            panic!("expected impulsive burn");
        };
        let BurnTrigger::Event(trigger) = &burn.trigger else {
            panic!("expected event trigger");
        };
        assert_eq!(
            trigger.condition,
            EventCondition::ClosestApproach {
                body: EventBodyRef::Name(BodyRegistryKey::from_static("moon")),
            }
        );

        let error = plan
            .resolve_body_indices(&body_order[..1])
            .expect_err("out-of-range body index must fail before provider resolution");
        assert!(error.to_string().contains("outside scenario body_ids"));
    }

    #[test]
    fn maneuver_plan_wraps_impulsive_burns_as_commands() {
        let burns = vec![
            ImpulsiveBurnSpec::new(10.0, [0.0, 0.1, 0.0]),
            ImpulsiveBurnSpec::new(20.0, [0.0, 0.2, 0.0]),
        ];

        let validated = ManeuverPlan::new(
            burns
                .clone()
                .into_iter()
                .map(ManeuverCommand::Impulsive)
                .collect(),
        )
        .expect("burn-based plan should validate");
        let plan = validated.into_inner();

        assert_eq!(plan.len(), 2);
        assert_eq!(
            plan.commands(),
            &[
                ManeuverCommand::Impulsive(burns[0].clone()),
                ManeuverCommand::Impulsive(burns[1].clone()),
            ]
        );
        assert_eq!(plan.impulsive_burns().cloned().collect::<Vec<_>>(), burns,);
    }

    #[test]
    fn maneuver_plan_new_validates_and_computes_impulsive_delta_v_sum() {
        let validated = ManeuverPlan::new(vec![
            ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(10.0, [3.0, 4.0, 0.0])),
            ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(20.0, [0.0, 0.0, 12.0])),
        ])
        .expect("plan should validate");
        let plan = validated.into_inner();

        assert_eq!(plan.impulsive_delta_v_sum_km_s(), 17.0);
    }

    #[test]
    fn maneuver_plan_validation_accepts_mixed_impulsive_and_finite_commands() {
        let validated = ManeuverPlan::new(vec![
            ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(10.0, [0.0, 0.1, 0.0])),
            ManeuverCommand::Finite(finite_burn_spec(
                0.5,
                FiniteBurnDuration::FixedSeconds(45.0),
            )),
        ])
        .expect("mixed maneuver plan should validate");
        let plan = validated.into_inner();

        assert_eq!(plan.len(), 2);
        assert!(matches!(plan.commands()[1], ManeuverCommand::Finite(_)));
    }

    #[test]
    fn maneuver_plan_validation_rejects_non_finite_delta_v() {
        let err = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(
            10.0,
            [f64::NAN, 0.0, 0.0],
        ))])
        .expect_err("non-finite delta-v should fail");

        assert!(err.to_string().contains("delta_v"));
    }

    #[test]
    fn maneuver_plan_validation_rejects_negative_epoch() {
        let err = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(
            -1.0,
            [0.0, 0.1, 0.0],
        ))])
        .expect_err("negative epoch should fail");

        assert!(err.to_string().contains("non-negative"));
    }

    #[test]
    fn maneuver_plan_validation_rejects_out_of_order_fixed_epochs() {
        let err = ManeuverPlan::new(vec![
            ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(20.0, [0.0, 0.1, 0.0])),
            ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(10.0, [0.0, 0.1, 0.0])),
        ])
        .expect_err("out-of-order fixed epochs should fail");

        assert!(err.to_string().contains("out of order"));
    }

    #[test]
    fn maneuver_plan_validation_rejects_out_of_order_fixed_epochs_across_command_kinds() {
        let mut finite = finite_burn_spec(0.5, FiniteBurnDuration::FixedSeconds(20.0));
        finite.trigger = BurnTrigger::Epoch(20.0);

        let err = ManeuverPlan::new(vec![
            ManeuverCommand::Finite(finite),
            ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(10.0, [0.0, 0.1, 0.0])),
        ])
        .expect_err("out-of-order fixed epochs across command kinds should fail");

        assert!(err.to_string().contains("out of order"));
    }

    #[test]
    fn maneuver_plan_validation_rejects_fixed_epoch_overlap_from_finite_duration() {
        let err = ManeuverPlan::new(vec![
            ManeuverCommand::Finite(finite_burn_spec(
                0.5,
                FiniteBurnDuration::FixedSeconds(20.0),
            )),
            ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(40.0, [0.0, 0.1, 0.0])),
        ])
        .expect_err("fixed epoch during an active finite burn should fail");

        assert!(err.to_string().contains("overlaps"));
    }

    #[test]
    fn maneuver_plan_validation_rejects_invalid_event_occurrence() {
        let err = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(
            ImpulsiveBurnSpec::event_triggered(
                EventTrigger {
                    condition: EventCondition::Apoapsis,
                    occurrence: 0,
                    window: None,
                    offset: 0.0,
                },
                [0.0, 0.1, 0.0],
                BurnFrame::Inertial,
            ),
        )])
        .expect_err("event occurrence zero should fail");

        assert!(err.to_string().contains("occurrence"));
    }

    #[test]
    fn maneuver_plan_validation_rejects_retrocausal_event_offset() {
        let err = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(
            ImpulsiveBurnSpec::event_triggered(
                EventTrigger {
                    condition: EventCondition::Apoapsis,
                    occurrence: 1,
                    window: None,
                    offset: -1.0,
                },
                [0.0, 0.1, 0.0],
                BurnFrame::Inertial,
            ),
        )])
        .expect_err("post-event offsets must not schedule burns before detection");

        assert!(err.to_string().contains("post-event offset"));
    }

    #[test]
    fn maneuver_plan_validation_rejects_non_finite_true_anomaly_event_condition() {
        let err = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(
            ImpulsiveBurnSpec::event_triggered(
                EventTrigger {
                    condition: EventCondition::TrueAnomaly {
                        angle_deg: f64::NAN,
                    },
                    occurrence: 1,
                    window: None,
                    offset: 0.0,
                },
                [0.0, 0.1, 0.0],
                BurnFrame::Inertial,
            ),
        )])
        .expect_err("non-finite true-anomaly targets should fail");

        assert!(err.to_string().contains("true anomaly"));
    }

    #[test]
    fn maneuver_plan_validation_rejects_non_positive_radius_event_condition() {
        let err = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(
            ImpulsiveBurnSpec::event_triggered(
                EventTrigger {
                    condition: EventCondition::Radius {
                        radius_km: 0.0,
                        direction: CrossingDirection::Either,
                    },
                    occurrence: 1,
                    window: None,
                    offset: 0.0,
                },
                [0.0, 0.1, 0.0],
                BurnFrame::Inertial,
            ),
        )])
        .expect_err("non-positive radius targets should fail");

        assert!(err.to_string().contains("radius"));
    }

    #[test]
    fn maneuver_plan_validation_rejects_degenerate_plane_crossing_normal() {
        let err = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(
            ImpulsiveBurnSpec::event_triggered(
                EventTrigger {
                    condition: EventCondition::PlaneCrossing { normal: [0.0; 3] },
                    occurrence: 1,
                    window: None,
                    offset: 0.0,
                },
                [0.0, 0.1, 0.0],
                BurnFrame::Inertial,
            ),
        )])
        .expect_err("a plane crossing requires a finite non-zero normal");

        assert!(err.to_string().contains("plane normal"));
    }

    #[test]
    fn event_body_identity_rejects_empty_before_plan_construction() {
        let err = BodyRegistryKey::new("   ")
            .expect_err("empty named body references must be unconstructable");

        assert!(err.to_string().contains("non-empty"));
    }

    #[test]
    fn maneuver_plan_validation_rejects_empty_finite_thruster_list() {
        let err = ManeuverPlan::new(vec![ManeuverCommand::Finite(FiniteBurnSpec {
            thruster_throttles: Vec::new(),
            trigger: BurnTrigger::Epoch(15.0),
            duration: FiniteBurnDuration::FixedSeconds(20.0),
            frame: FrameReference::integration_origin(BurnFrame::Inertial),
            guidance: Arc::new(
                FixedGuidance::new([1.0, 0.0, 0.0], 0.5).expect("fixed guidance should build"),
            ),
        })])
        .expect_err("finite burn without thrusters should fail");

        assert!(err.to_string().contains("thruster"));
    }

    #[test]
    fn maneuver_plan_validation_rejects_out_of_range_finite_throttle() {
        let err = ManeuverPlan::new(vec![ManeuverCommand::Finite(finite_burn_spec(
            1.5,
            FiniteBurnDuration::FixedSeconds(20.0),
        ))])
        .expect_err("finite burn throttle above one should fail");

        assert!(err.to_string().contains("throttle"));
    }

    #[test]
    fn maneuver_plan_validation_rejects_all_zero_finite_thruster_throttles() {
        let err = ManeuverPlan::new(vec![ManeuverCommand::Finite(finite_burn_spec(
            0.0,
            FiniteBurnDuration::FixedSeconds(20.0),
        ))])
        .expect_err("finite burn must command at least one thruster");

        assert!(err.to_string().contains("positive thruster throttle"));
    }

    #[test]
    fn maneuver_plan_validation_delegates_to_guidance_contract() {
        let mut burn = finite_burn_spec(0.5, FiniteBurnDuration::FixedSeconds(20.0));
        burn.guidance = Arc::new(InvalidGuidance);

        let err = ManeuverPlan::new(vec![ManeuverCommand::Finite(burn)])
            .expect_err("invalid extensible guidance must fail plan validation");

        assert!(
            err.to_string()
                .contains("test guidance configuration is invalid")
        );
    }

    #[test]
    fn maneuver_plan_validation_rejects_non_positive_finite_duration() {
        let err = ManeuverPlan::new(vec![ManeuverCommand::Finite(finite_burn_spec(
            0.5,
            FiniteBurnDuration::FixedSeconds(0.0),
        ))])
        .expect_err("finite burn duration must be positive");

        assert!(err.to_string().contains("duration"));
    }

    #[test]
    fn named_frame_origin_rejects_empty_body_at_identity_boundary() {
        let err = BodyRegistryKey::new("")
            .expect_err("finite-burn frame origins must reject an empty body identity");

        assert!(err.to_string().contains("non-empty"));
    }
}
