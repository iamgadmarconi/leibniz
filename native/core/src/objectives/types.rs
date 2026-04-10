/// Types for objective-based maneuver planning.
///
/// An *objective* is a declarative description of what the user wants to achieve
/// (e.g., "raise apoapsis to 42 164 km"). The planning system decomposes it into
/// concrete impulsive burns via recipes and solvers.
use std::sync::Arc;

use crate::{
    errors::{LeibnizError, LeibnizResult},
    integrators::IntegratorConfig,
    maneuvers::types::{
        BurnFrame, BurnTrigger, EventCondition, FrameOriginRef, ImpulsiveBurnSpec, ManeuverCommand,
        ManeuverPlan,
    },
    numerics::math::{add3, join_state, split_pos_vel},
    optimization::types::TerminationReason,
    transfers::{kepler::propagate_kep, mga::BodyEphemerisTable},
};

// ---------------------------------------------------------------------------
// Supporting enums and structs
// ---------------------------------------------------------------------------

/// Specify a distance as either altitude above the central body or absolute radius.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum AltitudeOrRadius {
    Altitude(f64),
    Radius(f64),
}

impl AltitudeOrRadius {
    /// Resolve to an absolute radius given the central body's equatorial radius.
    pub fn to_radius(&self, body_radius: f64) -> f64 {
        match self {
            Self::Altitude(alt) => body_radius + alt,
            Self::Radius(r) => *r,
        }
    }
}

/// Where to perform a circularization burn.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CircularizeLocation {
    Apoapsis,
    Periapsis,
    /// Let the optimizer choose.
    Optimal,
}

/// How to determine a reference body's orbital elements.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum EpochRef {
    /// Evaluate body elements at a fixed epoch (ET seconds).
    Fixed(f64),
    /// Evaluate at the optimizer-chosen maneuver time.
    AtManeuver,
}

/// Time window for body-relative objectives.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TimeWindow {
    pub earliest: f64,
    pub latest: f64,
}

/// Specify departure energy as C3 or V-infinity.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum C3OrVinf {
    C3(f64),
    VInfinity(f64),
}

impl C3OrVinf {
    pub fn to_c3(&self) -> f64 {
        match self {
            Self::C3(c3) => *c3,
            Self::VInfinity(v) => v * v,
        }
    }

    pub fn to_vinf(&self) -> f64 {
        match self {
            Self::C3(c3) => c3.sqrt(),
            Self::VInfinity(v) => *v,
        }
    }
}

/// Orbital element representation system.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ElementRepr {
    Keplerian,
    Equinoctial,
}

/// Which orbital element to target.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OrbitalElement {
    // Keplerian
    SemiMajorAxis,
    Eccentricity,
    Inclination,
    Raan,
    ArgPeriapsis,
    TrueAnomaly,
    // Equinoctial
    SemiLatusRectum,
    H,
    K,
    P,
    Q,
}

/// A single element target: which element and what value.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ElementTarget {
    pub element: OrbitalElement,
    pub value: f64,
}

/// Departure direction constraints for escape maneuvers.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DepartureDirection {
    pub declination_deg: Option<f64>,
    pub raan_deg: Option<f64>,
}

/// Per-leg specification for a multi-body tour.
#[derive(Debug, Clone, PartialEq)]
pub struct TourLeg {
    pub body: String,
    pub arrival: ArrivalType,
    pub window: TimeWindow,
}

/// What happens when arriving at a body in a tour.
#[derive(Debug, Clone, PartialEq)]
pub enum ArrivalType {
    Flyby { periapsis_km: f64 },
    Rendezvous,
    OrbitInsertion { orbit: Vec<ElementTarget> },
}

// ---------------------------------------------------------------------------
// Wait conditions for sequencing
// ---------------------------------------------------------------------------

/// Condition that gates the next step in a mission script.
#[derive(Debug, Clone, PartialEq)]
pub enum WaitCondition {
    /// Wait for the Nth occurrence of an orbital event.
    Event {
        event: EventCondition,
        occurrence: u32,
    },
    /// Coast for a fixed duration (seconds).
    Duration(f64),
    /// Coast until an absolute epoch (seconds from t0).
    Epoch(f64),
}

// ---------------------------------------------------------------------------
// The main objective enum
// ---------------------------------------------------------------------------

/// Declarative description of what the user wants to achieve.
#[derive(Debug, Clone, PartialEq)]
pub enum ManeuverObjective {
    // --- Tier 1: Element targeting ---
    SetApoapsis {
        target: AltitudeOrRadius,
    },
    SetPeriapsis {
        target: AltitudeOrRadius,
    },
    SetSemiMajorAxis {
        target_km: f64,
    },
    SetEccentricity {
        target: f64,
    },
    SetInclination {
        target_deg: f64,
    },
    SetRaan {
        target_deg: f64,
    },
    SetArgPeriapsis {
        target_deg: f64,
    },
    SetPeriod {
        target_seconds: f64,
    },
    Circularize {
        at: CircularizeLocation,
    },
    TargetOrbit {
        targets: Vec<ElementTarget>,
        repr: ElementRepr,
    },

    // --- Tier 2: Standard transfers ---
    HohmannTransfer {
        target: AltitudeOrRadius,
    },
    BiEllipticTransfer {
        target: AltitudeOrRadius,
        intermediate: AltitudeOrRadius,
    },
    PhasingManeuver {
        target_phase_deg: f64,
        n_revs: Option<u32>,
    },
    GeneralTransfer {
        target_orbit: Vec<ElementTarget>,
    },

    // --- Tier 3: Body-relative ---
    MatchElement {
        body: String,
        element: OrbitalElement,
        epoch_ref: EpochRef,
    },
    MatchPlane {
        body: String,
        epoch_ref: EpochRef,
    },
    CoplanarTransfer {
        body: String,
        epoch_ref: EpochRef,
    },
    Rendezvous {
        body: String,
        window: TimeWindow,
    },
    Flyby {
        body: String,
        periapsis_km: f64,
        window: TimeWindow,
    },
    OrbitInsertion {
        body: String,
        target_orbit: Vec<ElementTarget>,
        window: TimeWindow,
    },

    // --- Tier 4: Escape/Capture ---
    Escape {
        energy: C3OrVinf,
        direction: Option<DepartureDirection>,
    },
    Capture {
        target_orbit: Vec<ElementTarget>,
    },

    // --- Conditions ---
    /// Wait for a condition before the next objective in a sequence.
    WaitFor {
        condition: WaitCondition,
    },

    // --- Composite ---
    Sequence {
        objectives: Vec<ManeuverObjective>,
    },
    MultiBodyTour {
        legs: Vec<TourLeg>,
    },
}

// ---------------------------------------------------------------------------
// Planning context and constraints
// ---------------------------------------------------------------------------

/// Dynamics mode the simulation is running in.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum DynamicsMode {
    TwoBody { mu: f64 },
    Cr3bp { mu_star: f64 },
    NBody,
}

/// Everything the planner needs to formulate an optimization problem.
#[derive(Debug, Clone)]
pub struct PreparedPlanningContext {
    /// Current spacecraft state [x, y, z, vx, vy, vz] (km, km/s).
    pub state: [f64; 6],
    /// Current epoch (ET seconds).
    pub epoch: f64,
    /// Central body gravitational parameter (km^3/s^2).
    pub mu: f64,
    /// Dynamics mode.
    pub dynamics_mode: DynamicsMode,
    /// Integrator configuration for trajectory propagation.
    pub integrator: IntegratorConfig,
    /// Planning window prepared for time-varying body access.
    pub planning_window: TimeWindow,
    /// Pre-computed body ephemerides for body-relative objectives.
    /// Wrapped in `Arc` so cloning the context (e.g. when threading state
    /// through planning steps) is cheap even with large ephemeris tables.
    pub body_ephemerides: Option<Arc<Vec<BodyEphemerisTable>>>,
    /// Central body equatorial radius (km), for altitude ↔ radius conversion.
    pub central_body_radius: Option<f64>,
}

impl PreparedPlanningContext {
    /// Resolve an `AltitudeOrRadius` to an absolute radius.
    /// Falls back to treating altitude as radius if `central_body_radius` is not set.
    pub fn resolve_radius(&self, aor: &AltitudeOrRadius) -> f64 {
        aor.to_radius(self.central_body_radius.unwrap_or(0.0))
    }

    /// Advance the context state through a prior maneuver plan using Keplerian
    /// propagation.
    ///
    /// Only impulsive commands with fully-resolved inertial semantics are
    /// supported here. Unsupported prior commands fail explicitly rather than
    /// being silently degraded.
    pub fn advance_through_plan(&mut self, plan: &ManeuverPlan) -> LeibnizResult<()> {
        if plan.is_empty() {
            return Ok(());
        }

        let mut resolved_burns = Vec::new();
        for (index, command) in plan.commands().iter().enumerate() {
            let burn = match command {
                ManeuverCommand::Impulsive(burn) => burn,
                ManeuverCommand::Finite(_) => {
                    return Err(LeibnizError::validation(format!(
                        "prior maneuver command {index} is finite-burn and is not yet supported by planning context advancement"
                    )));
                }
            };

            if burn.frame.basis != BurnFrame::Inertial {
                return Err(LeibnizError::validation(format!(
                    "prior maneuver command {index} uses a non-inertial burn frame that planning context advancement does not support"
                )));
            }
            if burn.frame.origin != FrameOriginRef::IntegrationOrigin {
                return Err(LeibnizError::validation(format!(
                    "prior maneuver command {index} uses a non-integration frame origin that planning context advancement does not support"
                )));
            }

            let epoch = match &burn.trigger {
                BurnTrigger::Epoch(epoch) => *epoch,
                BurnTrigger::Event(_) => {
                    return Err(LeibnizError::validation(format!(
                        "prior maneuver command {index} is event-triggered and is not yet supported by planning context advancement"
                    )));
                }
            };

            resolved_burns.push((burn.clone(), epoch));
        }

        resolved_burns.sort_by(|a, b| {
            let ea = a.1;
            let eb = b.1;
            ea.partial_cmp(&eb).unwrap_or(std::cmp::Ordering::Equal)
        });

        let (mut r, mut v) = split_pos_vel(&self.state);
        let mut t = self.epoch;

        for (burn, burn_epoch) in &resolved_burns {
            let burn_epoch = *burn_epoch;

            let dt = burn_epoch - t;
            if dt > 1.0e-10 {
                let (r_new, v_new) = propagate_kep(r, v, dt, self.mu);
                r = r_new;
                v = v_new;
                t = burn_epoch;
            }

            v = add3(v, burn.delta_v);
        }

        let (r_final, v_final) = propagate_kep(r, v, 1.0, self.mu);

        self.state = join_state(r_final, v_final);
        self.epoch = t + 1.0;
        Ok(())
    }

    /// Look up a body ephemeris table by name.
    pub fn find_body(&self, name: &str) -> Option<&BodyEphemerisTable> {
        self.body_ephemerides
            .as_ref()
            .and_then(|tables| tables.iter().find(|t| t.body_id == name))
    }
}

pub type PlanningContext = PreparedPlanningContext;

/// Hint for how the optimizer should handle burn timing.
#[derive(Debug, Clone, PartialEq)]
pub enum BurnTimingHint {
    /// Optimizer picks the optimal timing.
    Free,
    /// Constrain the burn to occur at a specific event.
    AtEvent(EventCondition),
    /// Soft constraint: burn should occur near the given epoch.
    NearEpoch { epoch: f64, tolerance_s: f64 },
    /// Hard constraint: burn must occur within this window.
    WithinWindow(TimeWindow),
}

/// User-specified constraints on the objective solution.
#[derive(Debug, Clone, PartialEq)]
pub struct ObjectiveConstraints {
    pub max_burns: Option<u32>,
    pub max_total_dv_km_s: Option<f64>,
    pub time_window: Option<TimeWindow>,
    pub burn_timing: BurnTimingHint,
    /// Run primer vector refinement on the solution to check and improve
    /// fuel-optimality. Only applied when the plan has ≥2 burns.
    pub primer_refine: bool,
}

impl Default for ObjectiveConstraints {
    fn default() -> Self {
        Self {
            max_burns: None,
            max_total_dv_km_s: None,
            time_window: None,
            burn_timing: BurnTimingHint::Free,
            primer_refine: false,
        }
    }
}

/// Solver strategy selection.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SolverStrategy {
    /// System picks the best approach for the objective + dynamics mode.
    #[default]
    Auto,
    /// Force analytical solution only (error if unavailable).
    Analytical,
    /// Local NLP (SQP).
    Local,
    /// Global search (DE) → local refinement (SQP).
    Global,
    /// Basin hopping (MBH) → local refinement (SQP).
    Hybrid,
}

// ---------------------------------------------------------------------------
// Output types
// ---------------------------------------------------------------------------

/// Diagnostics about the solver run.
#[derive(Debug, Clone)]
pub struct SolverDiagnostics {
    pub iterations: usize,
    pub f_evals: usize,
    pub termination: TerminationReason,
    pub constraint_violation: f64,
}

/// Structured output from transfer solvers — departure/arrival characterization.
///
/// Populated by escape, Lambert, and capture solvers. Other solvers leave it `None`.
#[derive(Debug, Clone, Default)]
pub struct TransferMetadata {
    /// Departure v-infinity vector (km/s), body-relative.
    pub v_inf_departure: Option<[f64; 3]>,
    /// Arrival v-infinity vector (km/s), body-relative.
    pub v_inf_arrival: Option<[f64; 3]>,
    /// Departure C3 (km²/s²).
    pub c3_departure: Option<f64>,
    /// Arrival v-infinity magnitude (km/s).
    pub v_inf_arrival_mag: Option<f64>,
    /// Declination of launch asymptote (radians).
    pub dla: Option<f64>,
    /// Right ascension of launch asymptote (radians).
    pub rla: Option<f64>,
    /// Departure hyperbola eccentricity.
    pub e_departure: Option<f64>,
    /// Arrival B-plane coordinates.
    pub b_plane: Option<BPlaneInfo>,
}

/// B-plane coordinates for transfer metadata output.
///
/// Separate from `flyby::BPlane` to avoid coupling transfer output types
/// to the internal flyby geometry module. Fields are identical by design.
#[derive(Debug, Clone, Copy)]
pub struct BPlaneInfo {
    /// B dot T component (km).
    pub b_t: f64,
    /// B dot R component (km).
    pub b_r: f64,
    /// Impact parameter magnitude (km).
    pub b_mag: f64,
    /// B-plane angle (radians), atan2(b_r, b_t).
    pub theta: f64,
}

/// Result of completing a single recipe step.
#[derive(Debug, Clone)]
pub struct StepResult {
    pub label: String,
    pub burns: Vec<ImpulsiveBurnSpec>,
    pub delta_v: f64,
    pub final_state: [f64; 6],
    pub final_epoch: f64,
    /// Transfer characterization data (C3, DLA, RLA, v_inf, B-plane).
    /// Populated by escape, Lambert, and capture solvers; `None` otherwise.
    pub metadata: Option<TransferMetadata>,
}

/// Structured report for objective planning.
#[derive(Debug, Clone)]
pub struct PlanningReport {
    pub total_delta_v: f64,
    pub converged: bool,
    pub recipe_used: String,
    pub steps_completed: Vec<StepResult>,
    pub diagnostics: Option<SolverDiagnostics>,
    pub primer_refined: bool,
    pub element_targets: Option<Vec<ElementTarget>>,
    pub capture_body: Option<String>,
}

/// Complete result of objective planning.
#[derive(Debug, Clone)]
pub struct PlanningResult {
    /// Canonical executable maneuver plan.
    pub plan: ManeuverPlan,
    /// Planning metadata and provenance.
    pub report: PlanningReport,
}
