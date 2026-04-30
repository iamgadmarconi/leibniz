/// Types for objective-based maneuver planning.
///
/// An *objective* is a declarative description of what the user wants to achieve
/// (e.g., "raise apoapsis to 42 164 km"). The planning system decomposes it into
/// concrete impulsive burns via recipes and solvers.
use std::{fmt, sync::Arc};

use crate::{
    dynamics::{
        dynamics::{ModelSpec, n_body::NBody, providers::EnvironmentQuery},
        integrators::IntegratorConfig,
        maneuvers::types::{
            EventBodyRef, EventCondition, ImpulsiveBurnSpec, ManeuverCommand, ManeuverPlan,
        },
        propagation::SharedPropagationContext,
    },
    environment::bodies::CelestialBody,
    math::optimization::types::TerminationReason,
    mission::scenario::BodyId,
    runtime::errors::LeibnizResult,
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

impl WaitCondition {
    fn collect_referenced_body_ids(&self, out: &mut Vec<BodyId>) -> LeibnizResult<()> {
        if let Self::Event { event, .. } = self {
            event.collect_referenced_body_ids(out)?;
        }
        Ok(())
    }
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

impl ManeuverObjective {
    pub(crate) fn referenced_body_ids(&self) -> LeibnizResult<Vec<BodyId>> {
        let mut body_ids = Vec::new();
        self.collect_referenced_body_ids(&mut body_ids)?;
        Ok(body_ids)
    }

    fn collect_referenced_body_ids(&self, out: &mut Vec<BodyId>) -> LeibnizResult<()> {
        match self {
            Self::MatchElement { body, .. }
            | Self::MatchPlane { body, .. }
            | Self::CoplanarTransfer { body, .. }
            | Self::Rendezvous { body, .. }
            | Self::Flyby { body, .. }
            | Self::OrbitInsertion { body, .. } => out.push(BodyId::new(body.clone())?),
            Self::WaitFor { condition } => condition.collect_referenced_body_ids(out)?,
            Self::Sequence { objectives } => {
                for objective in objectives {
                    objective.collect_referenced_body_ids(out)?;
                }
            }
            Self::MultiBodyTour { legs } => {
                for leg in legs {
                    out.push(BodyId::new(leg.body.clone())?);
                }
            }
            Self::SetApoapsis { .. }
            | Self::SetPeriapsis { .. }
            | Self::SetSemiMajorAxis { .. }
            | Self::SetEccentricity { .. }
            | Self::SetInclination { .. }
            | Self::SetRaan { .. }
            | Self::SetArgPeriapsis { .. }
            | Self::SetPeriod { .. }
            | Self::Circularize { .. }
            | Self::TargetOrbit { .. }
            | Self::HohmannTransfer { .. }
            | Self::BiEllipticTransfer { .. }
            | Self::PhasingManeuver { .. }
            | Self::GeneralTransfer { .. }
            | Self::Escape { .. }
            | Self::Capture { .. } => {}
        }
        Ok(())
    }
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

pub(crate) struct PreparedPlanningBody<'a> {
    provider: &'a Arc<crate::dynamics::dynamics::perturbations::ephemeris::EphemerisProvider>,
    body: &'a CelestialBody,
    time_origin_epoch: f64,
}

impl PreparedPlanningBody<'_> {
    pub(crate) fn mu(&self) -> f64 {
        self.body.mu_km3_s2
    }

    pub(crate) fn state_at(&self, epoch_et: f64) -> [f64; 6] {
        self.provider.state_at(epoch_et - self.time_origin_epoch)
    }
}

/// Everything the planner needs to formulate an optimization problem.
#[derive(Clone)]
pub(crate) struct PreparedPlanningContext {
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
    /// Canonical model identity for repeated propagation reuse.
    pub(crate) model_spec: ModelSpec,
    /// Scenario epoch used as the relative-time origin for prepared body access.
    /// Canonical prepared environment projection for planning.
    pub(crate) time_origin_epoch: f64,
    /// Central body equatorial radius (km), for altitude ↔ radius conversion.
    pub(crate) environment: Arc<dyn EnvironmentQuery>,
}

impl fmt::Debug for PreparedPlanningContext {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter
            .debug_struct("PreparedPlanningContext")
            .field("state", &self.state)
            .field("epoch", &self.epoch)
            .field("mu", &self.mu)
            .field("dynamics_mode", &self.dynamics_mode)
            .field("integrator", &self.integrator)
            .field("planning_window", &self.planning_window)
            .field("model_spec", &self.model_spec)
            .field("time_origin_epoch", &self.time_origin_epoch)
            .finish_non_exhaustive()
    }
}

impl PreparedPlanningContext {
    pub(crate) fn model_spec(&self) -> &ModelSpec {
        &self.model_spec
    }

    pub(crate) fn shared_propagation_context(&self) -> SharedPropagationContext {
        SharedPropagationContext::from_resolved(self.environment.clone(), self.model_spec.clone())
    }

    /// Resolve an `AltitudeOrRadius` to an absolute radius.
    pub fn resolve_radius(
        &self,
        aor: &AltitudeOrRadius,
    ) -> crate::runtime::errors::LeibnizResult<f64> {
        let central_body_radius = self.central_body_radius().ok_or_else(|| {
            crate::runtime::errors::LeibnizError::validation(
                "prepared planning context is missing central-body radius metadata",
            )
        })?;
        Ok(aor.to_radius(central_body_radius))
    }

    pub fn central_body_radius(&self) -> Option<f64> {
        self.environment.central_body().map(|body| body.radius_km)
    }

    pub fn has_body(&self, name: &str) -> bool {
        self.environment.body_provider_by_name(name).is_some()
    }

    pub(crate) fn find_body(&self, name: &str) -> Option<PreparedPlanningBody<'_>> {
        Some(PreparedPlanningBody {
            provider: self.environment.body_provider_by_name(name)?,
            body: self.environment.resolved_body_by_name(name)?,
            time_origin_epoch: self.time_origin_epoch,
        })
    }

    pub fn body_state(&self, name: &str, epoch_et: f64) -> Option<[f64; 6]> {
        let sample_time = self.relative_time(epoch_et);
        self.environment
            .body_provider_by_name(name)
            .map(|provider| provider.state_at(sample_time))
    }

    pub fn body_position(&self, name: &str, epoch_et: f64) -> Option<[f64; 3]> {
        let sample_time = self.relative_time(epoch_et);
        self.environment
            .body_provider_by_name(name)
            .map(|provider| provider.position_at(sample_time))
    }

    pub fn body_velocity(&self, name: &str, epoch_et: f64) -> Option<[f64; 3]> {
        let sample_time = self.relative_time(epoch_et);
        self.environment
            .body_provider_by_name(name)
            .map(|provider| provider.velocity_at(sample_time))
    }

    pub fn body_mu(&self, name: &str) -> Option<f64> {
        self.environment
            .resolved_body_by_name(name)
            .map(|body| body.mu_km3_s2)
    }

    pub fn body_radius(&self, name: &str) -> Option<f64> {
        self.environment
            .resolved_body_by_name(name)
            .map(|body| body.radius_km)
    }

    pub fn body_soi_radius(&self, name: &str) -> Option<f64> {
        self.environment.soi_radius_km_by_name(name)
    }

    pub fn minimum_flyby_radius(&self, name: &str) -> Option<f64> {
        self.environment
            .resolved_body_by_name(name)
            .map(|body| body.radius_km + body.physical.min_flyby_altitude_km)
    }

    pub(crate) fn body_state_by_ref(
        &self,
        body_ref: &EventBodyRef,
        epoch_et: f64,
    ) -> Option<[f64; 6]> {
        let sample_time = self.relative_time(epoch_et);
        match body_ref {
            EventBodyRef::Index(index) => self
                .environment
                .body_order()
                .get(*index)
                .and_then(|body_id| self.environment.body_provider(body_id))
                .map(|provider| provider.state_at(sample_time)),
            EventBodyRef::Name(name) => self
                .environment
                .body_provider_by_name(name)
                .map(|provider| provider.state_at(sample_time)),
        }
    }

    pub(crate) fn body_radius_by_ref(&self, body_ref: &EventBodyRef) -> Option<f64> {
        match body_ref {
            EventBodyRef::Index(index) => self
                .environment
                .body_order()
                .get(*index)
                .and_then(|body_id| self.environment.resolved_body(body_id))
                .map(|body| body.radius_km),
            EventBodyRef::Name(name) => self.body_radius(name),
        }
    }

    pub(crate) fn body_soi_radius_by_ref(&self, body_ref: &EventBodyRef) -> Option<f64> {
        match body_ref {
            EventBodyRef::Index(index) => self
                .environment
                .body_order()
                .get(*index)
                .and_then(|body_id| self.environment.soi_radius_km(body_id)),
            EventBodyRef::Name(name) => self.body_soi_radius(name),
        }
    }

    pub(crate) fn build_nbody_model(
        &self,
        start_epoch_et: f64,
        end_epoch_et: f64,
    ) -> crate::runtime::errors::LeibnizResult<Option<NBody>> {
        let Some(ephemeris) = self.environment.nbody_ephemeris() else {
            return Ok(None);
        };

        let start_rel = self.relative_time(start_epoch_et);
        let end_rel = self.relative_time(end_epoch_et);
        if !start_rel.is_finite() || !end_rel.is_finite() || end_rel <= start_rel {
            return Err(crate::runtime::errors::LeibnizError::validation(
                "prepared n-body planning intervals must be finite and increasing",
            ));
        }

        let data_start = *ephemeris.sample_times_rel.first().ok_or_else(|| {
            crate::runtime::errors::LeibnizError::runtime(
                "prepared n-body environment is missing sample times",
            )
        })?;
        let data_end = *ephemeris.sample_times_rel.last().ok_or_else(|| {
            crate::runtime::errors::LeibnizError::runtime(
                "prepared n-body environment is missing sample times",
            )
        })?;
        let clamped_start = start_rel.max(data_start);
        let clamped_end = end_rel.min(data_end);
        if clamped_end <= clamped_start {
            return Err(crate::runtime::errors::LeibnizError::validation(
                "prepared n-body body access does not overlap the requested planning interval",
            ));
        }

        let mut sample_times_rel: Vec<f64> = ephemeris
            .sample_times_rel
            .iter()
            .copied()
            .filter(|time| *time > clamped_start && *time < clamped_end)
            .collect();
        sample_times_rel.insert(0, clamped_start);
        if sample_times_rel
            .last()
            .copied()
            .is_none_or(|time| (time - clamped_end).abs() > 1.0e-12)
        {
            sample_times_rel.push(clamped_end);
        }

        let mut positions =
            Vec::with_capacity(ephemeris.n_third_bodies * sample_times_rel.len() * 3);
        for (index, body_id) in ephemeris.body_ids.iter().enumerate() {
            if ephemeris.central_body_index == Some(index) {
                continue;
            }
            let provider = self
                .environment
                .body_provider_by_name(body_id)
                .ok_or_else(|| {
                    crate::runtime::errors::LeibnizError::runtime(format!(
                        "prepared n-body planning environment is missing body provider for '{body_id}'"
                    ))
                })?;
            for sample_time in &sample_times_rel {
                positions.extend_from_slice(&provider.position_at(*sample_time));
            }
        }

        Ok(Some(NBody::new(
            ephemeris.central_mu,
            &ephemeris.third_body_mus,
            Arc::<[f64]>::from(positions),
            Arc::<[f64]>::from(
                sample_times_rel
                    .into_iter()
                    .map(|time| time - clamped_start)
                    .collect::<Vec<_>>(),
            ),
        )?))
    }

    fn relative_time(&self, epoch_et: f64) -> f64 {
        epoch_et - self.time_origin_epoch
    }
}

pub(crate) type PlanningContext = PreparedPlanningContext;

#[cfg(test)]
mod architecture_tests {
    #[test]
    fn prepared_planning_context_stores_erased_environment_and_model_identity() {
        let source = include_str!("types.rs");
        let production_surface = source.split("#[cfg(test)]").next().unwrap_or(source);

        assert!(
            production_surface.contains("environment: Arc<dyn EnvironmentQuery>"),
            "prepared planning context should store Arc<dyn EnvironmentQuery>",
        );
        assert!(
            production_surface.contains("model_spec: ModelSpec"),
            "prepared planning context should cache canonical model identity"
        );
        assert!(
            production_surface.contains("fn model_spec(&self) -> &ModelSpec"),
            "prepared planning context should expose cached model identity"
        );
        assert!(
            production_surface
                .contains("fn shared_propagation_context(&self) -> SharedPropagationContext"),
            "prepared planning context should expose a reusable shared propagation context"
        );
        assert!(
            !production_surface.contains("ResolvedEnvironment"),
            "prepared planning context production surface should not store ResolvedEnvironment",
        );
    }
}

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

impl BurnTimingHint {
    fn collect_referenced_body_ids(&self, out: &mut Vec<BodyId>) -> LeibnizResult<()> {
        if let Self::AtEvent(event) = self {
            event.collect_referenced_body_ids(out)?;
        }
        Ok(())
    }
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

impl ObjectiveConstraints {
    pub(crate) fn referenced_body_ids(&self) -> LeibnizResult<Vec<BodyId>> {
        let mut body_ids = Vec::new();
        self.burn_timing
            .collect_referenced_body_ids(&mut body_ids)?;
        Ok(body_ids)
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
    pub plan: ManeuverPlan,
    pub delta_v: f64,
    pub final_state: [f64; 6],
    pub final_epoch: f64,
    /// Transfer characterization data (C3, DLA, RLA, v_inf, B-plane).
    /// Populated by escape, Lambert, and capture solvers; `None` otherwise.
    pub metadata: Option<TransferMetadata>,
}

impl StepResult {
    pub(crate) fn from_plan(
        label: impl Into<String>,
        plan: ManeuverPlan,
        final_state: [f64; 6],
        final_epoch: f64,
        metadata: Option<TransferMetadata>,
    ) -> Self {
        let delta_v = plan.impulsive_delta_v_sum_km_s();
        Self {
            label: label.into(),
            plan,
            delta_v,
            final_state,
            final_epoch,
            metadata,
        }
    }

    pub(crate) fn from_impulsive_burns(
        label: impl Into<String>,
        burns: impl IntoIterator<Item = ImpulsiveBurnSpec>,
        final_state: [f64; 6],
        final_epoch: f64,
        metadata: Option<TransferMetadata>,
    ) -> LeibnizResult<Self> {
        let plan = ManeuverPlan::new(burns.into_iter().map(ManeuverCommand::Impulsive).collect())?
            .into_inner();
        Ok(Self::from_plan(
            label,
            plan,
            final_state,
            final_epoch,
            metadata,
        ))
    }

    pub fn command_count(&self) -> usize {
        self.plan.len()
    }
}

/// Structured report for objective planning.
#[derive(Debug, Clone)]
pub struct PlanningReport {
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
