/// Recipe registry: stores, matches, and ranks recipes for objectives.
///
/// Architecture decision: self-registration pattern. Each domain module
/// (element, transfer, body, escape_capture, wait, composite) owns a
/// `register()` function that registers its recipes. Adding a new recipe
/// to an existing domain requires zero edits to this file.
use super::types::{Recipe, RecipeInfo};
use crate::mission::objectives::types::{ManeuverObjective, PreparedPlanningContext};

/// Internal registry of built-in mission-planning recipes.
pub(crate) struct RecipeRegistry {
    recipes: Vec<Box<dyn Recipe>>,
}

impl RecipeRegistry {
    /// Create a new registry pre-populated with all built-in recipes.
    ///
    /// Each domain module registers its own recipes via self-registration.
    /// To add a new recipe to an existing domain, add one line to that
    /// domain's `register()` function -- this file stays untouched.
    pub(crate) fn new() -> Self {
        let mut reg = Self {
            recipes: Vec::new(),
        };
        super::element::register(&mut reg);
        super::transfer::register(&mut reg);
        super::body::register(&mut reg);
        super::escape_capture::register(&mut reg);
        super::wait::register(&mut reg);
        super::composite::register(&mut reg);
        reg
    }

    /// Register a single recipe into the registry.
    pub(crate) fn register(&mut self, recipe: Box<dyn Recipe>) {
        self.recipes.push(recipe);
    }

    /// Find the best-scoring recipe for the given objective and context.
    pub(crate) fn resolve<'a>(
        &'a self,
        objective: &ManeuverObjective,
        context: &PreparedPlanningContext,
    ) -> Option<(&'a dyn Recipe, f64)> {
        self.recipes
            .iter()
            .filter(|r| r.matches(objective, context))
            .map(|r| (r.as_ref(), r.score(objective, context)))
            .max_by(|a, b| a.1.partial_cmp(&b.1).unwrap_or(std::cmp::Ordering::Equal))
    }

    /// List all applicable recipes with their scores, sorted descending.
    pub(crate) fn list_applicable(
        &self,
        objective: &ManeuverObjective,
        context: &PreparedPlanningContext,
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
}

impl Default for RecipeRegistry {
    fn default() -> Self {
        Self::new()
    }
}
