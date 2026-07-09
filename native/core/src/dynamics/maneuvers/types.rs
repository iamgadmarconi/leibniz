//! Maneuver types for impulsive and future finite-burn trajectory planning.
use std::sync::Arc;

use super::guidance::SharedGuidanceLaw;
use crate::{
    math::numerics::math::norm3,
    mission::scenario::BodyId,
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

/// Direction of a threshold crossing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CrossingDirection {
    /// Detect crossings in either direction.
    Either,
    /// Value increasing through threshold.
    Ascending,
    /// Value decreasing through threshold.
    Descending,
}

impl CrossingDirection {
    /// Convert to the integrator direction convention: 0 = either, +1 = ascending, -1 = descending.
    pub fn to_direction_int(self) -> i32 {
        match self {
            Self::Either => 0,
            Self::Ascending => 1,
            Self::Descending => -1,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum EventBodyRef {
    Index(usize),
    Name(String),
}

impl EventBodyRef {
    pub fn index(index: usize) -> Self {
        Self::Index(index)
    }

    pub fn name(name: impl Into<String>) -> Self {
        Self::Name(name.into())
    }

    fn referenced_body_id(&self) -> LeibnizResult<Option<BodyId>> {
        match self {
            Self::Index(_) => Ok(None),
            Self::Name(name) => Ok(Some(BodyId::new(name.clone())?)),
        }
    }
}

/// Orbital event conditions that can trigger a burn.
#[derive(Debug, Clone, PartialEq)]
pub enum EventCondition {
    // --- Tier 1: Apsidal and nodal events ---
    /// Periapsis passage (radial velocity crosses zero, negative → positive).
    Periapsis,
    /// Apoapsis passage (radial velocity crosses zero, positive → negative).
    Apoapsis,
    /// Ascending node crossing (z crosses zero, negative → positive).
    AscendingNode,
    /// Descending node crossing (z crosses zero, positive → negative).
    DescendingNode,

    // --- Tier 2: Threshold crossings ---
    /// True anomaly crossing. Angle in radians.
    TrueAnomaly { angle_deg: f64 },
    /// Radius/altitude crossing (km from origin or frame_origin).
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
}

impl EventCondition {
    /// Return the target body reference for conditions that reference a specific body.
    pub fn target_body_ref(&self) -> Option<&EventBodyRef> {
        match self {
            Self::ClosestApproach { body } => Some(body),
            Self::SoiEntry { body } => Some(body),
            Self::SoiExit { body } => Some(body),
            Self::EclipseEntry { occulting_body, .. } => Some(occulting_body),
            Self::EclipseExit { occulting_body, .. } => Some(occulting_body),
            _ => None,
        }
    }

    pub(crate) fn collect_referenced_body_ids(&self, out: &mut Vec<BodyId>) -> LeibnizResult<()> {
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
            Self::Periapsis
            | Self::Apoapsis
            | Self::AscendingNode
            | Self::DescendingNode
            | Self::TrueAnomaly { .. }
            | Self::Radius { .. } => {}
        }
        Ok(())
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
    Body(String),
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

    fn collect_referenced_body_ids(&self, out: &mut Vec<BodyId>) -> LeibnizResult<()> {
        if let FrameOriginRef::Body(name) = &self.origin {
            out.push(BodyId::new(name.clone())?);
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

    pub(crate) fn referenced_body_ids(&self) -> LeibnizResult<Vec<BodyId>> {
        let mut body_ids = Vec::new();
        for command in &self.commands {
            command.collect_referenced_body_ids(&mut body_ids)?;
        }
        Ok(body_ids)
    }

    /// Copy of this plan with absolute-axis fixed times shifted by `-shift_s`:
    /// burn trigger epochs and event-trigger search windows that ride the
    /// absolute `et` axis. Durations and post-event offsets are time DELTAS
    /// and stay unchanged. Relative-axis times (O(mission span)) pass through
    /// — see [`crate::dynamics::propagation::time_axis::is_absolute_axis_time`].
    ///
    /// Part of the FROZEN input time-axis normalization
    /// (`dynamics/propagation/time_axis.rs`): when `t_eval` was absolute,
    /// only co-absolute plan times rebase with it. `span_s` is the
    /// epoch-relative grid span, used to detect and REJECT payload times
    /// that are ambiguous under the magnitude heuristic (a time within one
    /// span of both axis origins — see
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
    fn collect_referenced_body_ids(&self, out: &mut Vec<BodyId>) -> LeibnizResult<()> {
        if let Self::Event(trigger) = self {
            trigger.condition.collect_referenced_body_ids(out)?;
        }
        Ok(())
    }
}

impl ManeuverCommand {
    fn collect_referenced_body_ids(&self, out: &mut Vec<BodyId>) -> LeibnizResult<()> {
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
}

impl Validatable for ManeuverPlan {
    fn validate(self) -> LeibnizResult<Validated<Self>> {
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
    }
    Ok(())
}

fn validate_event_body_ref(
    index: usize,
    label: &str,
    body_ref: &EventBodyRef,
) -> LeibnizResult<()> {
    match body_ref {
        EventBodyRef::Index(_) => Ok(()),
        EventBodyRef::Name(name) => {
            if name.trim().is_empty() {
                return Err(LeibnizError::validation(format!(
                    "maneuver command {index} {label} must not be empty"
                )));
            }
            Ok(())
        }
    }
}

fn validate_frame_reference(index: usize, frame: &FrameReference) -> LeibnizResult<()> {
    match &frame.origin {
        FrameOriginRef::IntegrationOrigin | FrameOriginRef::CentralBody => {}
        FrameOriginRef::Body(name) => {
            if name.trim().is_empty() {
                return Err(LeibnizError::validation(format!(
                    "maneuver command {index} frame origin body must not be empty"
                )));
            }
        }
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
    use crate::dynamics::maneuvers::guidance::FixedGuidance;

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
            guidance: Arc::new(FixedGuidance {
                direction: [1.0, 0.0, 0.0],
                throttle,
            }),
        }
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
    fn maneuver_plan_validation_rejects_empty_named_event_body_reference() {
        let err = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(
            ImpulsiveBurnSpec::event_triggered(
                EventTrigger {
                    condition: EventCondition::SoiEntry {
                        body: EventBodyRef::name("   "),
                    },
                    occurrence: 1,
                    window: None,
                    offset: 0.0,
                },
                [0.0, 0.1, 0.0],
                BurnFrame::Inertial,
            ),
        )])
        .expect_err("empty named body references should fail");

        assert!(err.to_string().contains("body"));
    }

    #[test]
    fn maneuver_plan_validation_rejects_empty_finite_thruster_list() {
        let err = ManeuverPlan::new(vec![ManeuverCommand::Finite(FiniteBurnSpec {
            thruster_throttles: Vec::new(),
            trigger: BurnTrigger::Epoch(15.0),
            duration: FiniteBurnDuration::FixedSeconds(20.0),
            frame: FrameReference::integration_origin(BurnFrame::Inertial),
            guidance: Arc::new(FixedGuidance {
                direction: [1.0, 0.0, 0.0],
                throttle: 0.5,
            }),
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
    fn maneuver_plan_validation_rejects_non_positive_finite_duration() {
        let err = ManeuverPlan::new(vec![ManeuverCommand::Finite(finite_burn_spec(
            0.5,
            FiniteBurnDuration::FixedSeconds(0.0),
        ))])
        .expect_err("finite burn duration must be positive");

        assert!(err.to_string().contains("duration"));
    }

    #[test]
    fn maneuver_plan_validation_rejects_empty_named_frame_origin_for_finite_burns() {
        let mut burn = finite_burn_spec(0.5, FiniteBurnDuration::FixedSeconds(20.0));
        burn.frame = FrameReference::new(BurnFrame::Vnb, FrameOriginRef::Body(String::new()));

        let err = ManeuverPlan::new(vec![ManeuverCommand::Finite(burn)])
            .expect_err("finite burn with an empty frame-origin body should fail");

        assert!(err.to_string().contains("frame origin body"));
    }
}
