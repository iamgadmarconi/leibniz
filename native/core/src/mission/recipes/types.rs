/// Recipe domain types: the decomposition language for objective-based planning.
///
/// A *recipe* encodes domain knowledge about how to achieve an orbital mechanics
/// objective. It decomposes a high-level goal into an ordered sequence of
/// `RecipeStep`s, each of which the planner translates into a concrete
/// optimization sub-problem.
use crate::runtime::errors::LeibnizResult;
use crate::{
    dynamics::maneuvers::types::EventCondition,
    environment::bodies::BodyRegistryKey,
    mission::objectives::types::{
        ElementTarget, EncounterTarget, ManeuverObjective, PreparedPlanningContext,
        SelectedBallisticEncounter, SelectedEncounter,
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
            _context: &$crate::mission::objectives::types::PreparedPlanningContext,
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
    fn matches(&self, objective: &ManeuverObjective, context: &PreparedPlanningContext) -> bool;

    /// Suitability score in [0, 1]. Higher wins when multiple recipes match.
    fn score(&self, objective: &ManeuverObjective, context: &PreparedPlanningContext) -> f64;

    /// Decompose the objective into an ordered list of steps.
    fn decompose(
        &self,
        objective: &ManeuverObjective,
        context: &PreparedPlanningContext,
    ) -> LeibnizResult<Vec<RecipeStep>>;
}

// ---------------------------------------------------------------------------
// Recipe step types
// ---------------------------------------------------------------------------

/// A single step in a recipe's decomposition.
#[derive(Debug, Clone)]
pub(crate) struct RecipeStep {
    /// What this step does.
    pub kind: StepKind,
}

impl RecipeStep {
    pub(crate) fn coast(until: CoastUntil) -> Self {
        Self {
            kind: StepKind::Coast { until },
        }
    }

    pub(crate) fn lambert(selected_encounter: SelectedEncounter) -> Self {
        Self {
            kind: StepKind::LambertArc {
                selected_encounter,
                max_revolutions: 0,
                prograde: true,
            },
        }
    }

    pub(crate) fn ballistic_flyby(selected_encounter: SelectedBallisticEncounter) -> Self {
        Self {
            kind: StepKind::BallisticEncounter {
                selected_encounter,
                completion: BallisticEncounterCompletion::Flyby,
            },
        }
    }

    pub(crate) fn ballistic_insertion(
        selected_encounter: SelectedBallisticEncounter,
        target_elements: Vec<ElementTarget>,
    ) -> Self {
        Self {
            kind: StepKind::BallisticEncounter {
                selected_encounter,
                completion: BallisticEncounterCompletion::OrbitInsertion { target_elements },
            },
        }
    }

    pub(crate) fn sequence(objectives: Vec<ManeuverObjective>) -> Self {
        Self {
            kind: StepKind::Sequence { objectives },
        }
    }
}

/// What a step asks the planner to do.
#[derive(Debug, Clone)]
pub(crate) enum StepKind {
    /// Propagate (no burn) until a condition is met.
    Coast { until: CoastUntil },

    /// Optimize burn(s) to hit orbital element targets.
    ElementTarget {
        targets: Vec<ElementTarget>,
        max_burns: usize,
    },

    /// Compute a Lambert arc between two positions.
    LambertArc {
        /// Exact selected departure, encounter epoch, and handoff state.
        selected_encounter: SelectedEncounter,
        /// Maximum number of complete revolutions to search. `0` = auto-detect.
        max_revolutions: usize,
        /// Prograde transfer direction.
        prograde: bool,
    },

    /// Resolve and execute an unpowered hyperbolic encounter. The Lambert
    /// boundary solve owns the B-plane orientation; only an explicit orbit
    /// insertion completion may add an arrival maneuver.
    BallisticEncounter {
        selected_encounter: SelectedBallisticEncounter,
        completion: BallisticEncounterCompletion,
    },

    /// Analytical Hohmann transfer executed by the mission objective solver.
    AnalyticalHohmann { target_radius: f64 },

    /// Analytical bi-elliptic transfer.
    AnalyticalBiElliptic {
        target_radius: f64,
        intermediate_radius: f64,
    },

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
        body: Option<BodyRegistryKey>,
    },

    /// Capture/insertion burn(s).
    Capture {
        /// The same target that governed the incoming encounter leg.
        encounter: EncounterTarget,
        target_elements: Vec<ElementTarget>,
    },

    /// Nested objective sequence. The planner recursively resolves each
    /// sub-objective and threads state between them.
    Sequence { objectives: Vec<ManeuverObjective> },
}

/// Requested action after reaching one resolved ballistic periapsis.
#[derive(Debug, Clone)]
pub(crate) enum BallisticEncounterCompletion {
    /// End at the unpowered periapsis handoff without an arrival command.
    Flyby,
    /// Let the capture solver own the physical periapsis insertion burn(s).
    OrbitInsertion { target_elements: Vec<ElementTarget> },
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
