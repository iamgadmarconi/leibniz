//! Mirror DTOs for the planning domain (`plan`, `list-recipes`).
//!
//! These mirror [`native_core::mission::objectives`]: the objective enum, its
//! supporting value types, solver strategy, and user constraints. As with every
//! DTO in this crate they do only string-enum parsing; all structural
//! validation is delegated to the core validated constructors.
//!
//! The `plan` / `list-recipes` request surface additionally carries the same
//! spacecraft + initial-state + scenario inputs as `propagate` (so the planner
//! can build its runtime [`Context`](native_core::runtime::context::Context)),
//! plus an optional prior maneuver plan (reusing the shared
//! [`ManeuverPlanDto`](crate::dto::maneuvers::ManeuverPlanDto)).

use serde::{Deserialize, Deserializer};

use crate::dto::{
    deserialize_bounded_vec,
    maneuvers::{EventConditionDto, ManeuverPlanDto},
    scenario::ScenarioSpecDto,
    spacecraft::SpacecraftDto,
    state::SpacecraftStateDto,
};

fn deserialize_element_targets<'de, D>(deserializer: D) -> Result<Vec<ElementTargetDto>, D::Error>
where
    D: Deserializer<'de>,
{
    deserialize_bounded_vec::<
        _,
        _,
        { native_core::mission::objectives::MAX_OBJECTIVE_ELEMENT_TARGETS },
    >(deserializer)
}

fn deserialize_objective_children<'de, D>(
    deserializer: D,
) -> Result<Vec<ManeuverObjectiveDto>, D::Error>
where
    D: Deserializer<'de>,
{
    deserialize_bounded_vec::<_, _, { native_core::mission::objectives::MAX_OBJECTIVE_TREE_NODES }>(
        deserializer,
    )
}

fn deserialize_tour_legs<'de, D>(deserializer: D) -> Result<Vec<TourLegDto>, D::Error>
where
    D: Deserializer<'de>,
{
    deserialize_bounded_vec::<_, _, { native_core::mission::objectives::MAX_OBJECTIVE_TREE_LEAVES }>(
        deserializer,
    )
}

#[cfg(feature = "schema")]
fn schema_element_targets(
    generator: &mut schemars::r#gen::SchemaGenerator,
) -> schemars::schema::Schema {
    crate::dto::bounded_vec_schema::<
        ElementTargetDto,
        { native_core::mission::objectives::MAX_OBJECTIVE_ELEMENT_TARGETS },
    >(generator)
}

#[cfg(feature = "schema")]
fn schema_objective_children(
    generator: &mut schemars::r#gen::SchemaGenerator,
) -> schemars::schema::Schema {
    crate::dto::bounded_vec_schema::<
        ManeuverObjectiveDto,
        { native_core::mission::objectives::MAX_OBJECTIVE_TREE_NODES },
    >(generator)
}

#[cfg(feature = "schema")]
fn schema_tour_legs(generator: &mut schemars::r#gen::SchemaGenerator) -> schemars::schema::Schema {
    crate::dto::bounded_vec_schema::<
        TourLegDto,
        { native_core::mission::objectives::MAX_OBJECTIVE_TREE_LEAVES },
    >(generator)
}

// ── Top-level request ─────────────────────────────────────────────────────────

/// Top-level mirror DTO for the `plan` and `list-recipes` operations.
///
/// Lowers to a [`PlanningRequest`](native_core::mission::objectives::PlanningRequest)
/// via [`crate::operations::planning`]. The `objective` describes what to
/// achieve; `constraints` and `solver` shape the search; the spacecraft /
/// initial-state / scenario block supplies the dynamical context; and
/// `prior_plan` advances the state through already-committed burns.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct PlanningDto {
    /// The maneuver objective to achieve.
    pub objective: ManeuverObjectiveDto,
    /// User constraints on the solution (burn budget, timing, refinement).
    #[serde(default)]
    pub constraints: ObjectiveConstraintsDto,
    /// Solver strategy selection. Defaults to `auto`.
    #[serde(default)]
    pub solver: SolverStrategyDto,
    /// Spacecraft physical properties.
    pub spacecraft: SpacecraftDto,
    /// Initial spacecraft state.
    pub initial_state: SpacecraftStateDto,
    /// Dynamics scenario (model, frame, bodies, perturbations).
    pub scenario: ScenarioSpecDto,
    /// Optional prior maneuver plan, executed to advance the planning state
    /// before the new objective is solved.
    #[serde(default)]
    pub prior_plan: Option<ManeuverPlanDto>,
}

// ── Solver strategy ───────────────────────────────────────────────────────────

/// Mirror of [`native_core::mission::objectives::SolverStrategy`].
///
/// The prompt lists `optimize | sample | hybrid` as the public solver knobs;
/// those map onto the core's `Local` (SQP), `Global` (DE→SQP), and `Hybrid`
/// (MBH→SQP) strategies respectively. `auto` and `analytical` are also exposed
/// since they are plain core variants.
#[derive(Debug, Clone, Copy, Default, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum SolverStrategyDto {
    /// System picks the best approach for the objective + dynamics mode.
    #[default]
    Auto,
    /// Force analytical solution only (error if unavailable).
    Analytical,
    /// Local NLP (SQP).
    Optimize,
    /// Global search (DE) → local refinement (SQP).
    Sample,
    /// Basin hopping (MBH) → local refinement (SQP).
    Hybrid,
}

// ── Constraints ───────────────────────────────────────────────────────────────

/// Mirror of [`native_core::mission::objectives::ObjectiveConstraints`].
#[derive(Debug, Clone, Default, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct ObjectiveConstraintsDto {
    /// Maximum number of impulsive burns in the plan.
    #[serde(default)]
    pub max_burns: Option<u32>,
    /// Maximum total delta-V budget (km/s).
    #[serde(default)]
    pub max_total_dv_km_s: Option<f64>,
    /// Optional hard time window for the maneuver(s).
    #[serde(default)]
    pub time_window: Option<TimeWindowDto>,
    /// Burn timing hint. Defaults to `free`.
    #[serde(default)]
    pub burn_timing: BurnTimingHintDto,
    /// Run primer-vector refinement on the solution (requires >=2 burns).
    #[serde(default)]
    pub primer_refine: bool,
}

/// Mirror of [`native_core::mission::objectives::BurnTimingHint`].
#[derive(Debug, Clone, Default, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum BurnTimingHintDto {
    /// Optimizer picks the timing.
    #[default]
    Free,
    /// Constrain the burn to occur at a specific orbital event.
    AtEvent { event: EventConditionDto },
    /// Soft constraint: burn should occur near the given epoch.
    NearEpoch { epoch_s: f64, tolerance_s: f64 },
    /// Hard constraint: burn must occur within this window.
    WithinWindow { window: TimeWindowDto },
}

// ── Supporting value types ────────────────────────────────────────────────────

/// Mirror of [`native_core::mission::objectives::TimeWindow`].
#[derive(Debug, Clone, Copy, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct TimeWindowDto {
    pub earliest_s: f64,
    pub latest_s: f64,
}

/// Mirror of [`native_core::mission::objectives::AltitudeOrRadius`].
#[derive(Debug, Clone, Copy, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum AltitudeOrRadiusDto {
    /// Altitude above the central body's equatorial radius (km).
    Altitude { km: f64 },
    /// Absolute radius from the central body (km).
    Radius { km: f64 },
}

/// Mirror of [`native_core::mission::objectives::CircularizeLocation`].
#[derive(Debug, Clone, Copy, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum CircularizeLocationDto {
    Apoapsis,
    Periapsis,
    /// Let the optimizer choose.
    Optimal,
}

/// Mirror of [`native_core::mission::objectives::EpochRef`].
#[derive(Debug, Clone, Copy, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum EpochRefDto {
    /// Evaluate reference body elements at a fixed epoch (ET seconds).
    Fixed { epoch_et_s: f64 },
    /// Evaluate at the optimizer-chosen maneuver time.
    AtManeuver,
}

/// Mirror of [`native_core::mission::objectives::C3OrVinf`].
#[derive(Debug, Clone, Copy, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum C3OrVinfDto {
    /// Characteristic energy (km^2/s^2).
    C3 { km2_s2: f64 },
    /// Hyperbolic excess velocity magnitude (km/s).
    VInfinity { kms: f64 },
}

/// Mirror of [`native_core::mission::objectives::ElementRepr`].
#[derive(Debug, Clone, Copy, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum ElementReprDto {
    Keplerian,
    Equinoctial,
}

/// Mirror of [`native_core::mission::objectives::OrbitalElement`].
#[derive(Debug, Clone, Copy, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum OrbitalElementDto {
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

/// Mirror of [`native_core::mission::objectives::ElementTarget`].
#[derive(Debug, Clone, Copy, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct ElementTargetDto {
    pub element: OrbitalElementDto,
    pub value: f64,
}

/// Mirror of [`native_core::mission::objectives::DepartureDirection`].
#[derive(Debug, Clone, Copy, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct DepartureDirectionDto {
    #[serde(default)]
    pub declination_deg: Option<f64>,
    #[serde(default)]
    pub raan_deg: Option<f64>,
}

/// Mirror of [`native_core::mission::objectives::ArrivalType`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum ArrivalTypeDto {
    Flyby {
        periapsis_km: f64,
    },
    Rendezvous,
    OrbitInsertion {
        #[serde(deserialize_with = "deserialize_element_targets")]
        #[cfg_attr(feature = "schema", schemars(schema_with = "schema_element_targets"))]
        orbit: Vec<ElementTargetDto>,
    },
}

/// Mirror of [`native_core::mission::objectives::TourLeg`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct TourLegDto {
    pub body: String,
    pub arrival: ArrivalTypeDto,
    pub window: TimeWindowDto,
}

/// Mirror of [`native_core::mission::objectives::WaitCondition`].
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum WaitConditionDto {
    /// Wait for the Nth occurrence of an orbital event.
    Event {
        event: EventConditionDto,
        occurrence: u32,
    },
    /// Coast for a fixed duration (seconds).
    Duration { seconds: f64 },
    /// Coast until an absolute epoch (seconds from t0).
    Epoch { epoch_s: f64 },
}

// ── The objective enum ────────────────────────────────────────────────────────

/// Mirror of [`native_core::mission::objectives::ManeuverObjective`].
///
/// Internally tagged on `type`. The prompt's headline objective vocabulary
/// (`match_element | match_plane | coplanar_transfer | rendezvous | flyby |
/// orbit_insertion | wait_for | multi_body_tour | sequence`) is covered here,
/// along with the remaining element-targeting, transfer, and escape/capture
/// variants that the core enum exposes as plain data.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum ManeuverObjectiveDto {
    // --- Tier 1: Element targeting ---
    SetApoapsis {
        target: AltitudeOrRadiusDto,
    },
    SetPeriapsis {
        target: AltitudeOrRadiusDto,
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
        at: CircularizeLocationDto,
    },
    TargetOrbit {
        #[serde(deserialize_with = "deserialize_element_targets")]
        #[cfg_attr(feature = "schema", schemars(schema_with = "schema_element_targets"))]
        targets: Vec<ElementTargetDto>,
        repr: ElementReprDto,
    },

    // --- Tier 2: Standard transfers ---
    HohmannTransfer {
        target: AltitudeOrRadiusDto,
    },
    BiEllipticTransfer {
        target: AltitudeOrRadiusDto,
        intermediate: AltitudeOrRadiusDto,
    },
    PhasingManeuver {
        target_phase_deg: f64,
        #[serde(default)]
        n_revs: Option<u32>,
    },
    GeneralTransfer {
        #[serde(deserialize_with = "deserialize_element_targets")]
        #[cfg_attr(feature = "schema", schemars(schema_with = "schema_element_targets"))]
        target_orbit: Vec<ElementTargetDto>,
    },

    // --- Tier 3: Body-relative ---
    MatchElement {
        body: String,
        element: OrbitalElementDto,
        epoch_ref: EpochRefDto,
    },
    MatchPlane {
        body: String,
        epoch_ref: EpochRefDto,
    },
    CoplanarTransfer {
        body: String,
        epoch_ref: EpochRefDto,
    },
    Rendezvous {
        body: String,
        window: TimeWindowDto,
    },
    Flyby {
        body: String,
        periapsis_km: f64,
        window: TimeWindowDto,
    },
    OrbitInsertion {
        body: String,
        #[serde(deserialize_with = "deserialize_element_targets")]
        #[cfg_attr(feature = "schema", schemars(schema_with = "schema_element_targets"))]
        target_orbit: Vec<ElementTargetDto>,
        window: TimeWindowDto,
    },

    // --- Tier 4: Escape / Capture ---
    Escape {
        energy: C3OrVinfDto,
        #[serde(default)]
        direction: Option<DepartureDirectionDto>,
    },
    Capture {
        body: String,
        #[serde(deserialize_with = "deserialize_element_targets")]
        #[cfg_attr(feature = "schema", schemars(schema_with = "schema_element_targets"))]
        target_orbit: Vec<ElementTargetDto>,
    },

    // --- Conditions ---
    WaitFor {
        condition: WaitConditionDto,
    },

    // --- Composite ---
    Sequence {
        #[serde(deserialize_with = "deserialize_objective_children")]
        #[cfg_attr(
            feature = "schema",
            schemars(schema_with = "schema_objective_children")
        )]
        objectives: Vec<ManeuverObjectiveDto>,
    },
    MultiBodyTour {
        #[serde(deserialize_with = "deserialize_tour_legs")]
        #[cfg_attr(feature = "schema", schemars(schema_with = "schema_tour_legs"))]
        legs: Vec<TourLegDto>,
    },
}
