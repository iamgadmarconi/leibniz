use native_core::mission::recipes::types::RecipeInfo;
use pyo3::{
    prelude::*,
    types::{PyAny, PyModule},
};

use crate::{
    support::py_errors::to_py_err,
    types::{
        mission::{
            maneuver_plan::PyManeuverPlan,
            objective_spec::{PyManeuverObjective, PyObjectiveConstraints, PySolverStrategy},
            objectives::PyPlanningResult,
            scenario_spec::PyScenarioSpec,
            spacecraft::{PySpacecraftSpec, PySpacecraftState},
        },
        runtime::{context::PyContext, result::ObjectiveRecipeInfo},
    },
};

fn objective_recipe_infos_to_python(
    py: Python<'_>,
    recipes: Vec<RecipeInfo>,
) -> PyResult<Py<PyAny>> {
    let out: Vec<ObjectiveRecipeInfo> = recipes
        .iter()
        .map(|info| ObjectiveRecipeInfo {
            name: info.name.clone(),
            description: info.description.clone(),
            score: info.score,
        })
        .collect();

    Ok(out.into_pyobject(py)?.into_any().unbind())
}

#[pyfunction]
#[expect(
    clippy::too_many_arguments,
    reason = "The Python-visible signature is a stable transport contract and keeps each validated field explicit."
)]
fn plan_objective(
    py: Python<'_>,
    scenario: PyRef<'_, PyScenarioSpec>,
    spacecraft: PySpacecraftSpec,
    state: PySpacecraftState,
    prior_plan: Option<PyManeuverPlan>,
    objective: PyRef<'_, PyManeuverObjective>,
    constraints: Option<PyRef<'_, PyObjectiveConstraints>>,
    strategy: Option<PySolverStrategy>,
    ctx: &PyContext,
) -> PyResult<PyPlanningResult> {
    let objective = objective.inner.clone();
    let constraints = constraints
        .map(|value| value.inner.clone())
        .unwrap_or_default();
    let strategy = strategy.unwrap_or(PySolverStrategy::Auto).to_core();
    let scenario = scenario.clone_ref().to_core()?;
    let spacecraft = spacecraft.to_core()?;
    let initial_state = state.to_core()?;
    let prior_plan = prior_plan
        .as_ref()
        .map(|plan| plan.core_plan().clone())
        .unwrap_or_default();
    let ctx = ctx.get();
    let result = py
        .detach(move || {
            let request =
                native_core::mission::objectives::PlanningRequest::from_scenario_spec_with_spacecraft_state(
                    objective,
                    constraints,
                    strategy,
                    scenario,
                    spacecraft,
                    initial_state,
                    prior_plan,
                    ctx,
                )?;
            native_core::mission::objectives::PlanningService::plan(&request)
        })
        .map_err(to_py_err)?;

    Ok(PyPlanningResult::from_core(&result))
}

#[pyfunction]
fn list_available_recipes(
    py: Python<'_>,
    scenario: PyRef<'_, PyScenarioSpec>,
    spacecraft: PySpacecraftSpec,
    state: PySpacecraftState,
    prior_plan: Option<PyManeuverPlan>,
    objective: PyRef<'_, PyManeuverObjective>,
    ctx: &PyContext,
) -> PyResult<Py<PyAny>> {
    let objective = objective.inner.clone();
    let scenario = scenario.clone_ref().to_core()?;
    let spacecraft = spacecraft.to_core()?;
    let initial_state = state.to_core()?;
    let prior_plan = prior_plan
        .as_ref()
        .map(|plan| plan.core_plan().clone())
        .unwrap_or_default();
    let ctx = ctx.get();
    let recipes = py
        .detach(move || {
            let request =
                native_core::mission::objectives::PlanningRequest::from_scenario_spec_with_spacecraft_state(
                    objective,
                    native_core::mission::objectives::types::ObjectiveConstraints::default(),
                    native_core::mission::objectives::types::SolverStrategy::Auto,
                    scenario,
                    spacecraft,
                    initial_state,
                    prior_plan,
                    ctx,
                )?;
            native_core::mission::objectives::PlanningService::list_available_recipes(&request)
        })
        .map_err(to_py_err)?;

    objective_recipe_infos_to_python(py, recipes)
}

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add(
        "MAX_OBJECTIVE_TREE_NODES",
        native_core::mission::objectives::MAX_OBJECTIVE_TREE_NODES,
    )?;
    m.add(
        "MAX_OBJECTIVE_TREE_LEAVES",
        native_core::mission::objectives::MAX_OBJECTIVE_TREE_LEAVES,
    )?;
    m.add_function(wrap_pyfunction!(plan_objective, m)?)?;
    m.add_function(wrap_pyfunction!(list_available_recipes, m)?)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    #[test]
    fn objective_bindings_execute_through_planning_service_boundary() {
        let source = include_str!("objectives.rs");
        let production_surface = source.split("#[cfg(test)]").next().unwrap_or(source);

        assert!(
            production_surface
                .contains("native_core::mission::objectives::PlanningService::plan(&request)"),
            "objective bindings should execute through PlanningService::plan"
        );
        assert!(
            production_surface.contains(
                "native_core::mission::objectives::PlanningService::list_available_recipes(&request)"
            ),
            "objective bindings should list recipes through PlanningService"
        );
    }
}
