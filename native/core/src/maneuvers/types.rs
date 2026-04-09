/// Maneuver types for impulsive and future finite-burn trajectory planning.
use crate::dynamics::DynamicsModel;
use crate::{
    errors::{LeibnizError, LeibnizResult},
    integrators::IntegrationResult,
    numerics::math::norm3,
    validation::{Validatable, Validated, require_all_finite, require_finite},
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
    SoiEntry {
        body: EventBodyRef,
        soi_radius_km: f64,
    },
    /// Exit from a body's sphere of influence (distance rises above threshold).
    SoiExit {
        body: EventBodyRef,
        soi_radius_km: f64,
    },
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
            Self::SoiEntry { body, .. } => Some(body),
            Self::SoiExit { body, .. } => Some(body),
            Self::EclipseEntry { occulting_body, .. } => Some(occulting_body),
            Self::EclipseExit { occulting_body, .. } => Some(occulting_body),
            _ => None,
        }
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
    /// Epoch resolved during propagation (filled for event-triggered burns).
    pub resolved_epoch: Option<f64>,
}

impl ImpulsiveBurnSpec {
    /// Create a burn at a fixed epoch (backwards-compatible constructor).
    pub fn new(epoch: f64, delta_v: [f64; 3]) -> Self {
        Self {
            trigger: BurnTrigger::Epoch(epoch),
            delta_v,
            frame: FrameReference::integration_origin(BurnFrame::Inertial),
            resolved_epoch: Some(epoch),
        }
    }

    /// Create a burn at a fixed epoch with a specified frame.
    pub fn with_frame(epoch: f64, delta_v: [f64; 3], frame: BurnFrame) -> Self {
        Self {
            trigger: BurnTrigger::Epoch(epoch),
            delta_v,
            frame: FrameReference::integration_origin(frame),
            resolved_epoch: Some(epoch),
        }
    }

    /// Create a burn triggered by an orbital event.
    pub fn event_triggered(trigger: EventTrigger, delta_v: [f64; 3], frame: BurnFrame) -> Self {
        Self {
            trigger: BurnTrigger::Event(trigger),
            delta_v,
            frame: FrameReference::integration_origin(frame),
            resolved_epoch: None,
        }
    }

    /// Return the epoch if already known (fixed or resolved).
    pub fn epoch(&self) -> Option<f64> {
        self.resolved_epoch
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

/// A single command in a maneuver plan.
#[derive(Debug, Clone, PartialEq)]
pub enum ManeuverCommand {
    /// Instantaneous velocity change.
    Impulsive(ImpulsiveBurnSpec),
    // Future variants:
    // Finite(FiniteBurnSpec),
    // LowThrust(LowThrustSpec),
}

impl ManeuverCommand {
    pub fn as_impulsive(&self) -> Option<&ImpulsiveBurnSpec> {
        match self {
            Self::Impulsive(burn) => Some(burn),
        }
    }

    pub fn is_impulsive(&self) -> bool {
        matches!(self, Self::Impulsive(_))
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

    pub fn from_burns(burns: Vec<ImpulsiveBurnSpec>) -> Self {
        Self {
            commands: burns
                .iter()
                .cloned()
                .map(ManeuverCommand::Impulsive)
                .collect(),
        }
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

    pub fn total_delta_v(&self) -> f64 {
        self.impulsive_burns()
            .map(ImpulsiveBurnSpec::magnitude)
            .sum()
    }
}

impl Validatable for ManeuverPlan {
    fn validate(self) -> LeibnizResult<Validated<Self>> {
        for (index, command) in self.commands.iter().enumerate() {
            match command {
                ManeuverCommand::Impulsive(burn) => validate_impulsive_burn(index, burn)?,
            }
        }

        Ok(Validated::new(self))
    }
}

fn validate_impulsive_burn(index: usize, burn: &ImpulsiveBurnSpec) -> LeibnizResult<()> {
    require_all_finite(&burn.delta_v, &format!("maneuver command {index} delta_v"))?;
    require_optional_epoch(index, burn)?;
    validate_trigger(index, &burn.trigger)?;
    validate_frame_reference(index, &burn.frame)?;
    Ok(())
}

fn require_optional_epoch(index: usize, burn: &ImpulsiveBurnSpec) -> LeibnizResult<()> {
    if let Some(epoch) = burn.resolved_epoch {
        require_finite(epoch, &format!("maneuver command {index} resolved_epoch"))?;
    }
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

/// A single leg of a propagated maneuver trajectory (between two burns).
#[derive(Debug, Clone, PartialEq)]
pub struct ManeuverLeg {
    /// Time points (seconds) for this leg.
    pub times: Vec<f64>,
    /// Flattened state vectors (length = times.len() * dim).
    pub states_flat: Vec<f64>,
}

/// Result of propagating a trajectory with maneuvers.
#[derive(Debug, Clone, PartialEq)]
pub struct ManeuverTrajectory {
    /// Trajectory legs between burns.
    pub legs: Vec<ManeuverLeg>,
    /// Burns that were applied (with resolved_epoch filled in).
    pub burns: Vec<ImpulsiveBurnSpec>,
    /// Total delta-V (km/s).
    pub total_delta_v: f64,
    /// State vector after all propagation and burns are applied.
    pub final_state: Vec<f64>,
    /// Whether an event was detected during propagation.
    pub event_hit: bool,
    /// Time at which the event was detected (if any).
    pub event_time: Option<f64>,
    /// State at the event crossing (if any).
    pub event_state: Option<Vec<f64>>,
    /// Edge direction of the event crossing (if any).
    pub event_edge: Option<crate::events::EventEdge>,
    /// Switching function value at the event crossing (if any).
    pub event_value: Option<f64>,
    /// Indices of burns whose event triggers were never resolved.
    pub unresolved_burns: Vec<usize>,
}

impl ManeuverTrajectory {
    /// Convert to IntegrationResult for compatibility with integrator output format.
    pub fn to_integration_result(&self, model: &dyn DynamicsModel) -> IntegrationResult {
        let dim = model.dim();
        let mut times = Vec::new();
        let mut states_flat = Vec::new();
        let mut derivatives_flat = Vec::new();
        let mut out = vec![0.0; dim];

        for leg in &self.legs {
            for (i, &t) in leg.times.iter().enumerate() {
                times.push(t);
                let state_start = i * dim;
                let state_end = state_start + dim;
                let state = &leg.states_flat[state_start..state_end];
                states_flat.extend_from_slice(state);
                if model.rhs(t, state, &mut out).is_ok() {
                    derivatives_flat.extend_from_slice(&out);
                } else {
                    derivatives_flat.extend(std::iter::repeat_n(0.0, dim));
                }
            }
        }

        IntegrationResult {
            dim,
            times,
            states_flat,
            derivatives_flat,
            internal_times: None,
            internal_states_flat: None,
            accepted_steps: 0,
            rejected_steps: 0,
            event_hit: self.event_hit,
            event_time: self.event_time,
            event_state: self.event_state.clone(),
            event_edge: self.event_edge,
            event_value: self.event_value,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::validation::Validatable;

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
    fn maneuver_command_impulsive_accessors_round_trip() {
        let burn = ImpulsiveBurnSpec::new(10.0, [0.0, 0.1, 0.0]);
        let command = ManeuverCommand::Impulsive(burn.clone());

        assert!(command.is_impulsive());
        assert_eq!(command.as_impulsive(), Some(&burn));
    }

    #[test]
    fn maneuver_plan_wraps_impulsive_burns_as_commands() {
        let burns = vec![
            ImpulsiveBurnSpec::new(10.0, [0.0, 0.1, 0.0]),
            ImpulsiveBurnSpec::new(20.0, [0.0, 0.2, 0.0]),
        ];

        let validated = ManeuverPlan::from_burns(burns.clone())
            .validate()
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
    fn maneuver_plan_new_validates_and_computes_total_delta_v() {
        let validated = ManeuverPlan::new(vec![
            ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(10.0, [3.0, 4.0, 0.0])),
            ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(20.0, [0.0, 0.0, 12.0])),
        ])
        .expect("plan should validate");
        let plan = validated.into_inner();

        assert_eq!(plan.total_delta_v(), 17.0);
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
}
