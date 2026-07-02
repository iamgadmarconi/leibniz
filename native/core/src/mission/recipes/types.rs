/// Recipe domain types: the decomposition language for objective-based planning.
///
/// A *recipe* encodes domain knowledge about how to achieve an orbital mechanics
/// objective. It decomposes a high-level goal into an ordered sequence of
/// `RecipeStep`s, each of which the planner translates into a concrete
/// optimization sub-problem.
use crate::runtime::errors::LeibnizResult;
use crate::{
    dynamics::maneuvers::types::EventCondition,
    mission::objectives::types::{
        ElementTarget, ManeuverObjective, PlanningContext, TimeWindow, TourLeg,
    },
};

// ---------------------------------------------------------------------------
// define_recipe! macro
// ---------------------------------------------------------------------------

/// Generates a recipe struct with associated constants for name, description,
/// and base score.
///
/// `Recipe` must stay object-safe (recipes are stored as `Box<dyn Recipe>`), so
/// the trivial `name`/`description`/`score` methods cannot be default trait
/// methods backed by associated constants. Instead, each recipe's `impl Recipe`
/// block invokes [`recipe_meta_methods!`] to emit those three one-liner methods
/// from these constants, leaving only `matches()` and `decompose()` to be
/// hand-written per recipe.
macro_rules! define_recipe {
    ($name:ident, $display:expr, $desc:expr, $score:expr) => {
        pub(crate) struct $name;

        impl $name {
            pub(crate) const NAME: &'static str = $display;
            pub(crate) const DESCRIPTION: &'static str = $desc;
            pub(crate) const BASE_SCORE: f64 = $score;
        }
    };
}

/// Emits the trivial `Recipe` accessor methods (`name`, `description`, `score`)
/// that delegate to the recipe's `NAME`/`DESCRIPTION`/`BASE_SCORE` constants.
///
/// Invoke this inside an `impl Recipe for MyRecipe { ... }` block. A recipe with
/// a context-dependent suitability can hand-write `score()` instead of calling
/// this macro (the macro is all-or-nothing for the trio).
macro_rules! recipe_meta_methods {
    () => {
        fn name(&self) -> &'static str {
            Self::NAME
        }
        fn description(&self) -> &'static str {
            Self::DESCRIPTION
        }
        fn score(
            &self,
            _objective: &$crate::mission::objectives::types::ManeuverObjective,
            _context: &$crate::mission::objectives::types::PlanningContext,
        ) -> f64 {
            Self::BASE_SCORE
        }
    };
}

pub(crate) use define_recipe;
pub(crate) use recipe_meta_methods;

// ---------------------------------------------------------------------------
// Recipe trait
// ---------------------------------------------------------------------------

/// A recipe converts a `ManeuverObjective` into concrete planning steps.
///
/// Multiple recipes may apply to the same objective type. The registry selects
/// the best one via `score()`. All five methods are required: `name`,
/// `description`, `matches`, `score`, and `decompose`. The three trivial
/// accessors are emitted by [`recipe_meta_methods!`] from the constants declared
/// via [`define_recipe!`], so each recipe file only spells out `matches()` and
/// `decompose()`.
pub(crate) trait Recipe: Send + Sync {
    /// Human-readable name (e.g., "Hohmann transfer").
    fn name(&self) -> &'static str;

    /// Short description shown in the UI.
    fn description(&self) -> &'static str;

    /// Does this recipe handle the given objective in the given context?
    fn matches(&self, objective: &ManeuverObjective, context: &PlanningContext) -> bool;

    /// Suitability score in [0, 1]. Higher wins when multiple recipes match.
    fn score(&self, objective: &ManeuverObjective, context: &PlanningContext) -> f64;

    /// Decompose the objective into an ordered list of steps.
    fn decompose(
        &self,
        objective: &ManeuverObjective,
        context: &PlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>>;
}

// ---------------------------------------------------------------------------
// Recipe step types
// ---------------------------------------------------------------------------

/// A single step in a recipe's decomposition.
#[derive(Debug, Clone)]
pub struct RecipeStep {
    /// What this step does.
    pub kind: StepKind,
    /// Human-readable label (e.g., "Departure burn at periapsis").
    pub label: String,
    /// Optional constraints on this step.
    pub constraints: StepConstraints,
}

impl RecipeStep {
    pub fn coast(until: CoastUntil, label: impl Into<String>) -> Self {
        Self {
            kind: StepKind::Coast { until },
            label: label.into(),
            constraints: StepConstraints::default(),
        }
    }

    pub fn lambert(
        target_position: Option<[f64; 3]>,
        target_velocity: Option<[f64; 3]>,
        tof_bounds: [f64; 2],
        label: impl Into<String>,
    ) -> Self {
        Self {
            kind: StepKind::LambertArc {
                target_position,
                target_velocity,
                tof_bounds,
                max_revolutions: 0,
                prograde: true,
            },
            label: label.into(),
            constraints: StepConstraints::default(),
        }
    }

    pub fn sequence(objectives: Vec<ManeuverObjective>, label: impl Into<String>) -> Self {
        Self {
            kind: StepKind::Sequence { objectives },
            label: label.into(),
            constraints: StepConstraints::default(),
        }
    }
}

/// What a step asks the planner to do.
#[derive(Debug, Clone)]
pub enum StepKind {
    /// Propagate (no burn) until a condition is met.
    Coast { until: CoastUntil },

    /// Optimize burn(s) to hit orbital element targets.
    ElementTarget {
        targets: Vec<ElementTarget>,
        max_burns: usize,
    },

    /// Compute a Lambert arc between two positions.
    LambertArc {
        /// Target position (km). `None` means "to be filled by planner from body ephemeris".
        target_position: Option<[f64; 3]>,
        /// Target velocity for arrival matching. `None` if not constrained.
        target_velocity: Option<[f64; 3]>,
        /// Bounds on time-of-flight (seconds).
        tof_bounds: [f64; 2],
        /// Maximum number of complete revolutions to search. `0` = auto-detect.
        max_revolutions: usize,
        /// Prograde transfer direction.
        prograde: bool,
    },

    /// Analytical Hohmann transfer (delegates to `maneuvers::impulsive`).
    AnalyticalHohmann { target_radius: f64 },

    /// Analytical bi-elliptic transfer.
    AnalyticalBiElliptic {
        target_radius: f64,
        intermediate_radius: f64,
    },

    /// Analytical plane change at a node.
    AnalyticalPlaneChange { delta_inclination_rad: f64 },

    /// Analytical full plane change to match a target orbital plane.
    /// The target is specified as the orbit-normal unit vector of the desired plane.
    MatchPlane { target_h_hat: [f64; 3] },

    /// Direct tangential burn computed from vis-viva.
    /// Used for simple single-element targets (apoapsis, periapsis, SMA, period)
    /// where the analytical solution is a prograde/retrograde burn at the current point.
    TangentialBurn { target_sma: f64 },

    /// Direct circularization burn at the current point.
    CircularizeBurn,

    /// Escape burn targeting a specific C3.
    Escape {
        c3: f64,
        direction: Option<[f64; 3]>,
        /// Departure body name for VNB frame_origin resolution.
        body: Option<String>,
    },

    /// Capture/insertion burn(s).
    Capture {
        /// Inbound V-infinity vector. `None` means "computed from prior step".
        v_inf: Option<[f64; 3]>,
        target_elements: Vec<ElementTarget>,
        /// Target body name for frame/mu switching. When set, the planner
        /// converts to body-relative coordinates and uses the body's mu.
        body: Option<String>,
    },

    /// Delegate to the MGA optimizer (for multi-body tours).
    MgaTour { legs: Vec<TourLeg> },

    /// Scan a parameter range (e.g., departure epoch grid for Lambert).
    Scan {
        variable: ScanVariable,
        bounds: [f64; 2],
        resolution: usize,
    },

    /// Nested objective sequence. The planner recursively resolves each
    /// sub-objective and threads state between them.
    Sequence { objectives: Vec<ManeuverObjective> },
}

/// What to wait for in a coast step.
#[derive(Debug, Clone)]
pub enum CoastUntil {
    /// Wait for the Nth occurrence of an orbital event.
    /// The `u32` is the occurrence count (1 = first, 2 = second, etc.).
    Event(EventCondition, u32),
    /// Wait for a fixed duration (seconds).
    Duration(f64),
    /// Wait until a fixed epoch (seconds).
    Epoch(f64),
}

/// What parameter to scan.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ScanVariable {
    DepartureEpoch,
    ArrivalEpoch,
    TimeOfFlight,
}

/// Constraints on a single recipe step.
#[derive(Debug, Clone, Default)]
pub struct StepConstraints {
    pub time_window: Option<TimeWindow>,
    pub max_dv: Option<f64>,
}

// ---------------------------------------------------------------------------
// Recipe info (for list_applicable)
// ---------------------------------------------------------------------------

/// Summary of an available recipe, returned by registry queries.
#[derive(Debug, Clone)]
pub struct RecipeInfo {
    pub name: String,
    pub description: String,
    pub score: f64,
}
