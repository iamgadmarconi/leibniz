use native_core::recipes::types::RecipeInfo;
use pyo3::{
    prelude::*,
    types::{PyAny, PyModule},
};

use crate::{
    bindings::py_errors::to_py_err,
    types::{
        context::PyContext,
        objective_spec::{PyManeuverObjective, PyObjectiveConstraints, PySolverStrategy},
        objectives::ObjectivePlanResult,
        planning_request::PyPlanningRequest,
        result::ObjectiveRecipeInfo,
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
    request: PyRef<'_, PyPlanningRequest>,
    objective: PyRef<'_, PyManeuverObjective>,
    constraints: Option<PyRef<'_, PyObjectiveConstraints>>,
    strategy: Option<PySolverStrategy>,
    ctx: &PyContext,
) -> PyResult<ObjectivePlanResult> {
    let transport = request.to_transport(py)?;
    let objective = objective.inner.clone();
    let constraints = constraints
        .map(|value| value.inner.clone())
        .unwrap_or_default();
    let strategy = strategy.unwrap_or(PySolverStrategy::Auto).to_core();
    let ctx = ctx.inner;
    let result = py
        .detach(move || {
            transport
                .into_core_request(objective, constraints, strategy, ctx)?
                .plan()
        })
        .map_err(to_py_err)?;

    Ok(ObjectivePlanResult::from_core(&result))
}

#[pyfunction]
fn list_available_recipes(
    py: Python<'_>,
    request: PyRef<'_, PyPlanningRequest>,
    objective: PyRef<'_, PyManeuverObjective>,
    ctx: &PyContext,
) -> PyResult<Py<PyAny>> {
    let transport = request.to_transport(py)?;
    let objective = objective.inner.clone();
    let ctx = ctx.inner;
    let recipes = py
        .detach(move || {
            Ok::<_, native_core::errors::LeibnizError>(
                transport
                    .into_core_request(
                        objective,
                        native_core::objectives::types::ObjectiveConstraints::default(),
                        native_core::objectives::types::SolverStrategy::Auto,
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
