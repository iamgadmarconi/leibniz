/// Maneuver types for impulsive and future finite-burn trajectory planning.

/// Classification of a maneuver.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ManeuverKind {
    Impulsive,
    /// Reserved for future implementation.
    FiniteBurn,
}

/// Specification of a single impulsive burn.
#[derive(Debug, Clone, PartialEq)]
pub struct ImpulsiveBurnSpec {
    /// Epoch of the burn (seconds, in propagation time).
    pub epoch: f64,
    /// Delta-V vector (km/s) in the dynamics frame.
    pub delta_v: [f64; 3],
}

impl ImpulsiveBurnSpec {
    pub fn new(epoch: f64, delta_v: [f64; 3]) -> Self {
        Self { epoch, delta_v }
    }

    /// Delta-V magnitude (km/s).
    pub fn magnitude(&self) -> f64 {
        let [dx, dy, dz] = self.delta_v;
        (dx * dx + dy * dy + dz * dz).sqrt()
    }
}

/// A planned sequence of impulsive burns.
#[derive(Debug, Clone, PartialEq)]
pub struct ManeuverPlan {
    /// Ordered list of burns.
    pub burns: Vec<ImpulsiveBurnSpec>,
    /// Total delta-V magnitude (km/s), sum of individual burn magnitudes.
    pub total_delta_v: f64,
}

impl ManeuverPlan {
    pub fn from_burns(burns: Vec<ImpulsiveBurnSpec>) -> Self {
        let total_delta_v = burns.iter().map(|b| b.magnitude()).sum();
        Self {
            burns,
            total_delta_v,
        }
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
    /// Burns that were applied.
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
}
