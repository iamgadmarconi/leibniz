/// Maneuver types for impulsive and future finite-burn trajectory planning.
use crate::dynamics::DynamicsModel;
use crate::{integrators::IntegrationResult, numerics::math::norm3};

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

/// Classification of a maneuver.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ManeuverKind {
    Impulsive,
    /// Reserved for future implementation.
    FiniteBurn,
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
    ClosestApproach { body_index: usize },
    /// Entry into a body's sphere of influence (distance drops below threshold).
    SoiEntry {
        body_index: usize,
        soi_radius_km: f64,
    },
    /// Exit from a body's sphere of influence (distance rises above threshold).
    SoiExit {
        body_index: usize,
        soi_radius_km: f64,
    },
    /// Entry into eclipse behind a body (shadow factor drops below 0.5).
    EclipseEntry {
        occulting_body_index: usize,
        sun_index: usize,
    },
    /// Exit from eclipse (shadow factor rises above 0.5).
    EclipseExit {
        occulting_body_index: usize,
        sun_index: usize,
    },
}

impl EventCondition {
    /// Return the target body index for conditions that reference a specific body.
    /// Used to compute LVLH/VNB frame origin relative to the correct body.
    pub fn target_body_index(&self) -> Option<usize> {
        match self {
            Self::ClosestApproach { body_index } => Some(*body_index),
            Self::SoiEntry { body_index, .. } => Some(*body_index),
            Self::SoiExit { body_index, .. } => Some(*body_index),
            Self::EclipseEntry {
                occulting_body_index,
                ..
            } => Some(*occulting_body_index),
            Self::EclipseExit {
                occulting_body_index,
                ..
            } => Some(*occulting_body_index),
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
pub struct ImpulsiveBurnSpec {
    /// How the burn time is determined.
    pub trigger: BurnTrigger,
    /// Delta-V vector (km/s).
    pub delta_v: [f64; 3],
    /// Reference frame for `delta_v`.
    pub frame: BurnFrame,
    /// Position + velocity `[x, y, z, vx, vy, vz]` of the reference body at the
    /// burn epoch. Used to compute relative state for LVLH/VNB in n-body mode.
    /// Defaults to zero (correct when the integration frame is body-centered).
    pub frame_origin: [f64; 6],
    /// Body name for deferred VNB/LVLH frame resolution. When set, the
    /// propagator can look up the body state at execution time instead of
    /// relying on the pre-baked `frame_origin`.
    pub frame_body: Option<String>,
    /// Epoch resolved during propagation (filled for event-triggered burns).
    pub resolved_epoch: Option<f64>,
}

impl ImpulsiveBurnSpec {
    /// Create a burn at a fixed epoch (backwards-compatible constructor).
    pub fn new(epoch: f64, delta_v: [f64; 3]) -> Self {
        Self {
            trigger: BurnTrigger::Epoch(epoch),
            delta_v,
            frame: BurnFrame::Inertial,
            frame_origin: [0.0; 6],
            frame_body: None,
            resolved_epoch: Some(epoch),
        }
    }

    /// Create a burn at a fixed epoch with a specified frame.
    pub fn with_frame(epoch: f64, delta_v: [f64; 3], frame: BurnFrame) -> Self {
        Self {
            trigger: BurnTrigger::Epoch(epoch),
            delta_v,
            frame,
            frame_origin: [0.0; 6],
            frame_body: None,
            resolved_epoch: Some(epoch),
        }
    }

    /// Create a burn triggered by an orbital event.
    pub fn event_triggered(trigger: EventTrigger, delta_v: [f64; 3], frame: BurnFrame) -> Self {
        Self {
            trigger: BurnTrigger::Event(trigger),
            delta_v,
            frame,
            frame_origin: [0.0; 6],
            frame_body: None,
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

/// A planned sequence of impulsive burns.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct ManeuverPlan {
    /// Ordered list of burns.
    pub burns: Vec<ImpulsiveBurnSpec>,
    /// Total delta-V magnitude (km/s), sum of individual burn magnitudes.
    pub total_delta_v: f64,
}

impl ManeuverPlan {
    pub fn new(burns: Vec<ImpulsiveBurnSpec>) -> Self {
        Self::from_burns(burns)
    }

    pub fn from_burns(burns: Vec<ImpulsiveBurnSpec>) -> Self {
        let total_delta_v = burns.iter().map(|b| b.magnitude()).sum();
        Self {
            burns,
            total_delta_v,
        }
    }

    pub fn is_empty(&self) -> bool {
        self.burns.is_empty()
    }

    pub fn len(&self) -> usize {
        self.burns.len()
    }

    pub fn burns(&self) -> &[ImpulsiveBurnSpec] {
        &self.burns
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
