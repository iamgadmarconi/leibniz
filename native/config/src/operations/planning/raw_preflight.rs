//! Borrowed JSON preflight for recursive planning objectives.
//!
//! `PlanningDto` is recursive. Deserializing it before checking the aggregate
//! tree shape would allocate every typed node and recurse through the complete
//! payload before the domain budget could reject it. This module walks the
//! already-owned envelope `Value` iteratively, borrows every child, and applies
//! the canonical core budget before typed DTO deserialization or backend
//! classification.

use native_core::{
    mission::objectives::{ObjectiveTreeBudget, SolverStrategy},
    runtime::errors::LeibnizError,
};
use serde_json::Value;

use crate::error::CliError;

const OBJECTIVE_PATH: &str = "/spec/objective";

#[derive(Debug, Default)]
struct ObjectiveShape {
    node_count: usize,
    leaf_work_count: usize,
    max_depth: usize,
    element_target_count: usize,
    solver_work_count: usize,
}

impl ObjectiveShape {
    fn validate(&self) -> Result<ObjectiveTreeBudget, CliError> {
        ObjectiveTreeBudget::try_new_with_work(
            self.node_count,
            self.leaf_work_count,
            self.max_depth,
            self.element_target_count,
            self.solver_work_count,
        )
        .map_err(objective_error)
    }

    fn validate_projected_nodes(
        &self,
        projected_nodes: usize,
        projected_depth: usize,
    ) -> Result<(), CliError> {
        ObjectiveTreeBudget::try_new_with_work(
            projected_nodes,
            self.leaf_work_count,
            projected_depth,
            self.element_target_count,
            self.solver_work_count,
        )
        .map(drop)
        .map_err(objective_error)
    }

    fn charge_leaf_work(&mut self, amount: usize) -> Result<(), CliError> {
        self.leaf_work_count = checked_add(
            self.leaf_work_count,
            amount,
            "objective JSON tree leaf work overflowed usize",
        )?;
        self.validate().map(drop)
    }

    fn charge_targets(&mut self, target_count: usize) -> Result<(), CliError> {
        ObjectiveTreeBudget::validate_element_target_count(target_count)
            .map_err(objective_error)?;
        self.element_target_count = checked_add(
            self.element_target_count,
            target_count,
            "objective JSON tree element-target count overflowed usize",
        )?;
        self.validate().map(drop)
    }

    fn charge_element_solver(
        &mut self,
        burn_count: usize,
        target_count: usize,
        strategy: Option<SolverStrategy>,
    ) -> Result<(), CliError> {
        let Some(strategy) = strategy else {
            return Ok(());
        };
        let (_, work) =
            ObjectiveTreeBudget::element_solver_work(burn_count, target_count, strategy)
                .map_err(objective_error)?;
        self.solver_work_count = checked_add(
            self.solver_work_count,
            work,
            "objective JSON tree solver-work count overflowed usize",
        )?;
        self.validate().map(drop)
    }

    fn charge_targeting_payload(
        &mut self,
        target_count: usize,
        burn_count: usize,
        strategy: Option<SolverStrategy>,
    ) -> Result<(), CliError> {
        self.charge_targets(target_count)?;
        self.charge_element_solver(burn_count, target_count, strategy)
    }
}

fn objective_error(error: LeibnizError) -> CliError {
    CliError::from(error).at(OBJECTIVE_PATH)
}

fn checked_add(left: usize, right: usize, message: &str) -> Result<usize, CliError> {
    left.checked_add(right)
        .ok_or_else(|| objective_error(LeibnizError::validation(message)))
}

fn field_array<'a>(value: &'a Value, field: &str) -> Option<&'a Vec<Value>> {
    value.as_object()?.get(field)?.as_array()
}

fn type_tag(value: &Value) -> Option<&str> {
    value.as_object()?.get("type")?.as_str()
}

fn selected_strategy(spec: &Value) -> Option<SolverStrategy> {
    match spec.as_object()?.get("solver") {
        None => Some(SolverStrategy::Auto),
        Some(Value::String(strategy)) if strategy == "auto" => Some(SolverStrategy::Auto),
        Some(Value::String(strategy)) if strategy == "analytical" => {
            Some(SolverStrategy::Analytical)
        }
        Some(Value::String(strategy)) if matches!(strategy.as_str(), "optimize" | "local") => {
            Some(SolverStrategy::Local)
        }
        Some(Value::String(strategy)) if matches!(strategy.as_str(), "sample" | "global") => {
            Some(SolverStrategy::Global)
        }
        Some(Value::String(strategy)) if strategy == "hybrid" => Some(SolverStrategy::Hybrid),
        // The typed DTO remains authoritative for an invalid enum spelling.
        Some(_) => None,
    }
}

fn charge_regular_node(
    shape: &mut ObjectiveShape,
    objective: &Value,
    objective_type: Option<&str>,
    strategy: Option<SolverStrategy>,
) -> Result<(), CliError> {
    shape.charge_leaf_work(1)?;
    let Some(objective_type) = objective_type else {
        return Ok(());
    };

    match objective_type {
        "set_eccentricity" => shape.charge_element_solver(1, 1, strategy),
        "set_raan" => shape.charge_element_solver(2, 4, strategy),
        "set_arg_periapsis" => shape.charge_element_solver(2, 5, strategy),
        "target_orbit" => {
            let Some(targets) = field_array(objective, "targets") else {
                return Ok(());
            };
            let burns = if targets.len() <= 2 { 1 } else { 2 };
            shape.charge_targeting_payload(targets.len(), burns, strategy)
        }
        "general_transfer" => {
            let Some(targets) = field_array(objective, "target_orbit") else {
                return Ok(());
            };
            let burns = if targets.len() <= 3 { 2 } else { 3 };
            shape.charge_targeting_payload(targets.len(), burns, strategy)
        }
        "match_element" => {
            match objective
                .as_object()
                .and_then(|object| object.get("element"))
                .and_then(Value::as_str)
            {
                Some("eccentricity") => shape.charge_element_solver(2, 3, strategy),
                Some("arg_periapsis") => shape.charge_element_solver(2, 4, strategy),
                _ => Ok(()),
            }
        }
        "orbit_insertion" | "capture" => {
            let Some(targets) = field_array(objective, "target_orbit") else {
                return Ok(());
            };
            shape.charge_targeting_payload(targets.len(), 2, strategy)
        }
        _ => Ok(()),
    }
}

fn charge_tour(
    shape: &mut ObjectiveShape,
    objective: &Value,
    strategy: Option<SolverStrategy>,
) -> Result<(), CliError> {
    let Some(legs) = field_array(objective, "legs") else {
        // A malformed field is still the typed deserializer's responsibility.
        return Ok(());
    };
    ObjectiveTreeBudget::validate_tour_width(legs.len()).map_err(objective_error)?;
    shape.charge_leaf_work(legs.len())?;
    for leg in legs {
        let Some(arrival) = leg.as_object().and_then(|object| object.get("arrival")) else {
            continue;
        };
        if type_tag(arrival) != Some("orbit_insertion") {
            continue;
        }
        let Some(targets) = field_array(arrival, "orbit") else {
            continue;
        };
        shape.charge_targeting_payload(targets.len(), 2, strategy)?;
    }
    Ok(())
}

/// Validate a planning objective's complete borrowed JSON shape before the
/// recursive DTO is allocated.
pub(super) fn preflight_planning_spec(spec: &Value) -> Result<(), CliError> {
    let Some(root) = spec.as_object().and_then(|object| object.get("objective")) else {
        // Preserve serde's precise missing-field/type error.
        return Ok(());
    };
    if !root.is_object() {
        return Ok(());
    }

    let strategy = selected_strategy(spec);
    let mut shape = ObjectiveShape::default();
    let mut pending = vec![(root, 1usize)];

    while let Some((objective, depth)) = pending.pop() {
        shape.node_count = checked_add(
            shape.node_count,
            1,
            "objective JSON tree node count overflowed usize",
        )?;
        shape.max_depth = shape.max_depth.max(depth);
        shape.validate().map(drop)?;

        let objective_type = type_tag(objective);
        if objective_type == Some("sequence") {
            let Some(children) = field_array(objective, "objectives") else {
                // Preserve serde's precise field-shape error.
                continue;
            };
            ObjectiveTreeBudget::validate_sequence_width(children.len())
                .map_err(objective_error)?;
            let child_depth = depth.checked_add(1).ok_or_else(|| {
                objective_error(LeibnizError::validation(
                    "objective JSON tree depth overflowed usize",
                ))
            })?;
            let projected_nodes = shape
                .node_count
                .checked_add(pending.len())
                .and_then(|count| count.checked_add(children.len()))
                .ok_or_else(|| {
                    objective_error(LeibnizError::validation(
                        "objective JSON tree pending node count overflowed usize",
                    ))
                })?;
            shape.validate_projected_nodes(projected_nodes, child_depth)?;
            pending.extend(children.iter().rev().map(|child| (child, child_depth)));
        } else if objective_type == Some("multi_body_tour") {
            charge_tour(&mut shape, objective, strategy)?;
        } else {
            charge_regular_node(&mut shape, objective, objective_type, strategy)?;
        }
    }

    shape.validate().map(drop)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use native_core::mission::objectives::{
        MAX_OBJECTIVE_SOLVER_WORK, MAX_OBJECTIVE_TREE_DEPTH, MAX_OBJECTIVE_TREE_NODES,
        ObjectiveTreeBudget, SolverStrategy,
    };
    use serde_json::json;

    use super::*;

    fn leaf() -> Value {
        json!({"type": "set_apoapsis", "target": {"type": "radius", "km": 7000.0}})
    }

    fn nested_objective(depth: usize, inner: Value) -> Value {
        (1..depth).fold(
            inner,
            |child, _| json!({"type": "sequence", "objectives": [child]}),
        )
    }

    #[test]
    fn aggregate_node_limit_is_enforced_before_typed_deserialization() {
        let exact_children: Vec<Value> =
            (0..MAX_OBJECTIVE_TREE_NODES - 1).map(|_| leaf()).collect();
        let exact = json!({
            "objective": {"type": "sequence", "objectives": exact_children}
        });
        preflight_planning_spec(&exact).expect("exact node ceiling should pass");

        let excessive_children: Vec<Value> =
            (0..MAX_OBJECTIVE_TREE_NODES).map(|_| leaf()).collect();
        let excessive = json!({
            "objective": {"type": "sequence", "objectives": excessive_children}
        });
        let error = preflight_planning_spec(&excessive)
            .expect_err("root plus MAX children must exceed the aggregate node ceiling");
        assert_eq!(error.path.as_deref(), Some(OBJECTIVE_PATH));
        assert!(error.message.contains("node count"), "{}", error.message);
    }

    #[test]
    fn depth_limit_is_checked_iteratively() {
        let exact = json!({
            "objective": nested_objective(
                MAX_OBJECTIVE_TREE_DEPTH,
                json!({
                    "type": "rendezvous",
                    "body": "moon",
                    "window": {"earliest_s": 0.0, "latest_s": 1.0}
                }),
            )
        });
        preflight_planning_spec(&exact).expect("exact depth ceiling should pass");

        let excessive = json!({
            "objective": nested_objective(MAX_OBJECTIVE_TREE_DEPTH + 1, leaf())
        });
        let error = preflight_planning_spec(&excessive)
            .expect_err("depth above the canonical ceiling must fail iteratively");
        assert_eq!(error.path.as_deref(), Some(OBJECTIVE_PATH));
        assert!(error.message.contains("depth"), "{}", error.message);
    }

    #[test]
    fn selected_strategy_solver_work_is_charged_on_raw_nodes() {
        let per_leaf = ObjectiveTreeBudget::element_solver_work(1, 1, SolverStrategy::Hybrid)
            .expect("one hybrid element solve has bounded work")
            .1;
        let exact_leaf_count = MAX_OBJECTIVE_SOLVER_WORK / per_leaf;
        let exact = json!({
            "solver": "hybrid",
            "objective": {
                "type": "sequence",
                "objectives": (0..exact_leaf_count)
                    .map(|_| json!({"type": "set_eccentricity", "target": 0.1}))
                    .collect::<Vec<_>>()
            }
        });
        preflight_planning_spec(&exact).expect("largest whole-leaf work below ceiling should pass");

        let excessive = json!({
            "solver": "hybrid",
            "objective": {
                "type": "sequence",
                "objectives": (0..=exact_leaf_count)
                    .map(|_| json!({"type": "set_eccentricity", "target": 0.1}))
                    .collect::<Vec<_>>()
            }
        });
        let error = preflight_planning_spec(&excessive)
            .expect_err("one additional hybrid leaf must exceed aggregate solver work");
        assert_eq!(error.path.as_deref(), Some(OBJECTIVE_PATH));
        assert!(error.message.contains("solver work"), "{}", error.message);
    }
}
