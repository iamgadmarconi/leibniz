/// Maneuver types for impulsive and future finite-burn trajectory planning.
use crate::dynamics::DynamicsModel;
use crate::integrators::IntegrationResult;
use crate::math::norm3;

/// Reference frame in which a burn's delta-V is specified.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BurnFrame {
    /// Delta-V in the integration (inertial) frame.
    Inertial,
    /// Delta-V in the LVLH (RSW) frame: [R=radial, S=along-track, W=cross-track].
    Lvlh,
    /// Delta-V in the VNB frame: [V=velocity, N=normal, B=binormal].
    Vnb,
}

impl Default for BurnFrame {
    fn default() -> Self {
        Self::Inertial
    }
}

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
    /// Delta-V vector (km/s).
    pub delta_v: [f64; 3],
    /// Reference frame for `delta_v`.
    pub frame: BurnFrame,
    /// Position + velocity `[x, y, z, vx, vy, vz]` of the reference body at the
    /// burn epoch. Used to compute relative state for LVLH/VNB in n-body mode.
    /// Defaults to zero (correct when the integration frame is body-centered).
    pub frame_origin: [f64; 6],
}

impl ImpulsiveBurnSpec {
    pub fn new(epoch: f64, delta_v: [f64; 3]) -> Self {
        Self {
            epoch,
            delta_v,
            frame: BurnFrame::Inertial,
            frame_origin: [0.0; 6],
        }
    }

    pub fn with_frame(epoch: f64, delta_v: [f64; 3], frame: BurnFrame) -> Self {
        Self {
            epoch,
            delta_v,
            frame,
            frame_origin: [0.0; 6],
        }
    }

    /// Delta-V magnitude (km/s).
    pub fn magnitude(&self) -> f64 {
        norm3(self.delta_v)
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
                    derivatives_flat.extend(std::iter::repeat(0.0).take(dim));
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
        }
    }
}
