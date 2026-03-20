use super::domain::MgaTrajectoryModel;
use super::family::{LambertFamily, MgaLambertMode};
use super::model_mga::evaluate_mga_trajectory;
use super::model_mgadsm::evaluate_mgadsm_trajectory;
use super::problem::{MgaEvaluationWorkspace, MgaKernelProblem};
use super::provider::MgaStateProvider;
use super::results::MgaResult;
use super::variables::MgaVariables;

/// Evaluate a full MGA-family trajectory for the given continuous variables
/// and kernel problem definition.
pub fn evaluate(
    vars: &MgaVariables,
    problem: &MgaKernelProblem,
    provider: &dyn MgaStateProvider,
    workspace: &mut MgaEvaluationWorkspace,
    launch_vinf_cap: Option<f64>,
) -> MgaResult {
    match problem.trajectory_model {
        MgaTrajectoryModel::Mgadsm => {
            evaluate_mgadsm_trajectory(vars, problem, provider, workspace)
        }
        MgaTrajectoryModel::Mga => {
            evaluate_mga_trajectory(vars, problem, provider, workspace, launch_vinf_cap)
        }
    }
}

pub(super) fn build_encounter_epochs(vars: &MgaVariables) -> Option<Vec<f64>> {
    let mut encounter_epochs = Vec::with_capacity(vars.tof.len() + 1);
    encounter_epochs.push(vars.t0.raw());
    let mut epoch = vars.t0.raw();
    for tof in &vars.tof {
        if !tof.is_finite() || **tof <= 0.0 {
            return None;
        }
        epoch += tof.raw();
        encounter_epochs.push(epoch);
    }
    Some(encounter_epochs)
}

pub(super) fn has_valid_assigned_families(problem: &MgaKernelProblem, n_legs: usize) -> bool {
    match &problem.lambert_mode {
        MgaLambertMode::GeometryDerived => true,
        MgaLambertMode::AssignedFamilies(families) => families.len() == n_legs,
    }
}

pub(super) fn leg_family_for(
    problem: &MgaKernelProblem,
    leg_index: usize,
) -> Option<LambertFamily> {
    match &problem.lambert_mode {
        MgaLambertMode::GeometryDerived => None,
        MgaLambertMode::AssignedFamilies(families) => Some(families[leg_index]),
    }
}

#[cfg(test)]
#[path = "model_tests.rs"]
mod tests;
