use native_core::recipes::types::RecipeInfo;
use pyo3::{
    prelude::*,
    types::{PyAny, PyModule},
};

use crate::{
    bindings::py_errors::to_py_err,
    types::{
        context::PyContext,
        maneuver_plan::PyManeuverPlan,
        objective_spec::{PyManeuverObjective, PyObjectiveConstraints, PySolverStrategy},
        objectives::ObjectivePlanResult,
        result::ObjectiveRecipeInfo,
        scenario_spec::PyScenarioSpec,
        spacecraft::{PySpacecraftSpec, PySpacecraftState},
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
) -> PyResult<ObjectivePlanResult> {
    let objective = objective.inner.clone();
    let constraints = constraints
        .map(|value| value.inner.clone())
        .unwrap_or_default();
    let strategy = strategy.unwrap_or(PySolverStrategy::Auto).to_core();
    let scenario = scenario.clone_ref(py).to_core_scenario(py)?;
    let spacecraft = spacecraft.to_core_spacecraft()?;
    let initial_state = state.to_core_state()?;
    let prior_plan = prior_plan
        .as_ref()
        .map(|plan| plan.core_plan().clone())
        .unwrap_or_default();
    let ctx = ctx.inner;
    let result = py
        .detach(move || {
            native_core::objectives::PlanningRequest::from_scenario_spec_with_spacecraft_state(
                objective,
                constraints,
                strategy,
                scenario,
                spacecraft,
                initial_state,
                prior_plan,
                ctx,
            )?
            .plan()
        })
        .map_err(to_py_err)?;

    Ok(ObjectivePlanResult::from_core(&result))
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
    let scenario = scenario.clone_ref(py).to_core_scenario(py)?;
    let spacecraft = spacecraft.to_core_spacecraft()?;
    let initial_state = state.to_core_state()?;
    let prior_plan = prior_plan
        .as_ref()
        .map(|plan| plan.core_plan().clone())
        .unwrap_or_default();
    let ctx = ctx.inner;
    let recipes = py
        .detach(move || {
            Ok::<_, native_core::errors::LeibnizError>(
                native_core::objectives::PlanningRequest::from_scenario_spec_with_spacecraft_state(
                    objective,
                    native_core::objectives::types::ObjectiveConstraints::default(),
                    native_core::objectives::types::SolverStrategy::Auto,
                    scenario,
                    spacecraft,
                    initial_state,
                    prior_plan,
                    ctx,
                )?
                .list_available_recipes(),
            )
        })
        .map_err(to_py_err)?;

    objective_recipe_infos_to_python(py, recipes)
}

pub fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(plan_objective, m)?)?;
    m.add_function(wrap_pyfunction!(list_available_recipes, m)?)?;
    Ok(())
}
