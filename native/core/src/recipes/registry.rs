use super::{
    body::{
        CoplanarTransferRecipe, FlybyRecipe, MatchElementRecipe, MatchPlaneRecipe,
        OrbitInsertionRecipe, RendezvousRecipe,
    },
    composite::{MultiBodyTourRecipe, SequenceRecipe},
    element::{
        CircularizeRecipe, SetApoapsisRecipe, SetArgPeriapsisRecipe, SetEccentricityRecipe,
        SetInclinationRecipe, SetPeriapsisRecipe, SetPeriodRecipe, SetRaanRecipe,
        SetSemiMajorAxisRecipe, TargetOrbitRecipe,
    },
    escape_capture::{CaptureRecipe, EscapeRecipe},
    transfer::{
        BiEllipticTransferRecipe, GeneralTransferRecipe, HohmannTransferRecipe,
        PhasingManeuverRecipe,
    },
    types::{Recipe, RecipeInfo},
    wait::WaitForRecipe,
};
/// Recipe registry: stores, matches, and ranks recipes for objectives.
use crate::objectives::types::{ManeuverObjective, PlanningContext};

/// Extension surface for mission-planning recipes.
pub struct RecipeRegistry {
    recipes: Vec<Box<dyn Recipe>>,
}

impl RecipeRegistry {
    /// Create a new registry pre-populated with all built-in recipes.
    pub fn new() -> Self {
        let mut reg = Self {
            recipes: Vec::new(),
        };
        reg.register_builtins();
        reg
    }

    /// Register a custom recipe.
    pub fn register(&mut self, recipe: Box<dyn Recipe>) {
        self.recipes.push(recipe);
    }

    /// Find the best-scoring recipe for the given objective and context.
    pub fn resolve<'a>(
        &'a self,
        objective: &ManeuverObjective,
        context: &PlanningContext,
    ) -> Option<(&'a dyn Recipe, f64)> {
        self.recipes
            .iter()
            .filter(|r| r.matches(objective, context))
            .map(|r| (r.as_ref(), r.score(objective, context)))
            .max_by(|a, b| a.1.partial_cmp(&b.1).unwrap_or(std::cmp::Ordering::Equal))
    }

    /// List all applicable recipes with their scores, sorted descending.
    pub fn list_applicable(
        &self,
        objective: &ManeuverObjective,
        context: &PlanningContext,
    ) -> Vec<RecipeInfo> {
        let mut infos: Vec<RecipeInfo> = self
            .recipes
            .iter()
            .filter(|r| r.matches(objective, context))
            .map(|r| RecipeInfo {
                name: r.name().to_string(),
                description: r.description().to_string(),
                score: r.score(objective, context),
            })
            .collect();
        infos.sort_by(|a, b| {
            b.score
                .partial_cmp(&a.score)
                .unwrap_or(std::cmp::Ordering::Equal)
        });
        infos
    }

    fn register_builtins(&mut self) {
        // Tier 1: Element targeting
        self.recipes.push(Box::new(SetApoapsisRecipe));
        self.recipes.push(Box::new(SetPeriapsisRecipe));
        self.recipes.push(Box::new(SetSemiMajorAxisRecipe));
        self.recipes.push(Box::new(SetEccentricityRecipe));
        self.recipes.push(Box::new(SetInclinationRecipe));
        self.recipes.push(Box::new(SetRaanRecipe));
        self.recipes.push(Box::new(SetArgPeriapsisRecipe));
        self.recipes.push(Box::new(SetPeriodRecipe));
        self.recipes.push(Box::new(CircularizeRecipe));
        self.recipes.push(Box::new(TargetOrbitRecipe));

        // Tier 2: Transfers
        self.recipes.push(Box::new(HohmannTransferRecipe));
        self.recipes.push(Box::new(BiEllipticTransferRecipe));
        self.recipes.push(Box::new(PhasingManeuverRecipe));
        self.recipes.push(Box::new(GeneralTransferRecipe));

        // Tier 3: Body-relative
        self.recipes.push(Box::new(MatchElementRecipe));
        self.recipes.push(Box::new(MatchPlaneRecipe));
        self.recipes.push(Box::new(CoplanarTransferRecipe));
        self.recipes.push(Box::new(RendezvousRecipe));
        self.recipes.push(Box::new(FlybyRecipe));
        self.recipes.push(Box::new(OrbitInsertionRecipe));

        // Tier 4: Escape / capture
        self.recipes.push(Box::new(EscapeRecipe));
        self.recipes.push(Box::new(CaptureRecipe));

        // Conditions
        self.recipes.push(Box::new(WaitForRecipe));

        // Composite
        self.recipes.push(Box::new(SequenceRecipe));
        self.recipes.push(Box::new(MultiBodyTourRecipe));
    }
}

impl Default for RecipeRegistry {
    fn default() -> Self {
        Self::new()
    }
}
