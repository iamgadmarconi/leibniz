use super::types::{ImpulsiveBurnSpec, ManeuverCommand, ManeuverPlan};
/// Trajectory optimization: find optimal impulsive burn parameters to reach
/// a target state while minimizing total delta-V.
///
/// Uses the SQP solver from `crate::optimization` with finite-difference
/// gradients. Decision variables are `[t_1, dvx_1, dvy_1, dvz_1, ...]` for
/// each burn.
use crate::dynamics::{AccelDiagnosticsProvider, DynamicsModel};
use crate::{
    errors::{LeibnizError, LeibnizResult},
    integrators::IntegratorConfig,
    numerics::math::norm3,
    optimization::{Bounds, LocalSolver, NlpProblem},
    propagation::{
        DiagnosticsOptions, EventOptions, PropagationService, request::NativeEventConfig,
    },
};

const PROPAGATION_STEPS: usize = 100;
const INFEASIBLE_PENALTY: f64 = 1.0e10;

struct BorrowedPropagationModel<'a> {
    model: &'a (dyn DynamicsModel + Sync),
}

impl DynamicsModel for BorrowedPropagationModel<'_> {
    fn name(&self) -> &'static str {
        self.model.name()
    }

    fn dim(&self) -> usize {
        self.model.dim()
    }

    fn rhs(&self, t: f64, y: &[f64], dy: &mut [f64]) -> LeibnizResult<()> {
        self.model.rhs(t, y, dy)
    }

    fn context(&self) -> crate::dynamics::DynamicsContext {
        self.model.context()
    }
}

impl AccelDiagnosticsProvider for BorrowedPropagationModel<'_> {}

fn propagate_final_state(
    model: &(dyn DynamicsModel + Sync),
    y0: &[f64],
    plan: &ManeuverPlan,
    t_end: f64,
    integrator: IntegratorConfig,
) -> LeibnizResult<Vec<f64>> {
    let prepared = PropagationService::prepare_custom_model(
        Box::new(BorrowedPropagationModel { model }),
        y0.to_vec(),
        super::primer::primer_output_grid(plan, [0.0, t_end], PROPAGATION_STEPS),
        integrator,
        NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
        DiagnosticsOptions::default(),
        plan.clone(),
    )?;
    let response = PropagationService::run(prepared)?;
    response.trajectory.interpolate_at(t_end)
}

fn build_burns(x: &[f64], n_burns: usize) -> Vec<ImpulsiveBurnSpec> {
    (0..n_burns)
        .map(|i| ImpulsiveBurnSpec::new(x[4 * i], [x[4 * i + 1], x[4 * i + 2], x[4 * i + 3]]))
        .collect()
}

/// Optimize a maneuver sequence to reach a target state.
///
/// Minimizes total delta-V (sum of burn magnitudes) subject to the constraint
/// that the propagated final state matches `target_state` for all components
/// where `target_mask` is `true`.
///
/// `model`: dynamics model for propagation
/// `y0`: initial state vector
/// `target_state`: desired final state (same dimension as model)
/// `target_mask`: which components of the final state to constrain
/// `initial_burn_epochs`: initial guess for burn epochs (seconds)
/// `t_end`: end time of the propagation window (seconds)
/// `integrator`: integrator configuration for propagation
/// `solver`: local optimizer (e.g. `SqpSolver`, or `MbhSolver` for global search)
pub fn optimize_maneuvers(
    model: &(dyn DynamicsModel + Sync),
    y0: &[f64],
    target_state: &[f64],
    target_mask: &[bool],
    initial_burn_epochs: &[f64],
    t_end: f64,
    integrator: IntegratorConfig,
    solver: &dyn LocalSolver,
) -> LeibnizResult<ManeuverPlan> {
    let n_burns = initial_burn_epochs.len();
    if n_burns == 0 {
        return Err(LeibnizError::validation(
            "at least one burn epoch is required",
        ));
    }
    let dim = model.dim();
    if target_state.len() != dim {
        return Err(LeibnizError::validation(format!(
            "target_state length ({}) must match model dimension ({dim})",
            target_state.len()
        )));
    }
    if target_mask.len() != dim {
        return Err(LeibnizError::validation(format!(
            "target_mask length ({}) must match model dimension ({dim})",
            target_mask.len()
        )));
    }

    let n_constrained = target_mask.iter().filter(|&&m| m).count();
    if n_constrained == 0 {
        return Err(LeibnizError::validation(
            "at least one target_mask component must be true",
        ));
    }

    let n_vars = 4 * n_burns;

    // Initial guess: epochs from input, delta-V = 0
    let mut x0 = vec![0.0; n_vars];
    for (i, &epoch) in initial_burn_epochs.iter().enumerate() {
        x0[4 * i] = epoch;
    }

    // Bounds: epoch in [0, t_end], delta-V unbounded
    let mut bounds = Vec::with_capacity(n_vars);
    for _ in 0..n_burns {
        bounds.push(Bounds::new(0.0, t_end));
        bounds.push(Bounds::unbounded());
        bounds.push(Bounds::unbounded());
        bounds.push(Bounds::unbounded());
    }

    // Owned copies for capture by closures
    let y0_owned = y0.to_vec();
    let target_owned = target_state.to_vec();
    let mask_owned = target_mask.to_vec();

    // Objective: total delta-V (sum of magnitudes)
    let objective = move |x: &[f64]| -> f64 {
        (0..n_burns)
            .map(|i| norm3([x[4 * i + 1], x[4 * i + 2], x[4 * i + 3]]))
            .sum()
    };

    // Equality constraints: final state components must match target
    let constraints = move |x: &[f64]| -> Vec<f64> {
        let burns = build_burns(x, n_burns);
        let plan =
            match ManeuverPlan::new(burns.into_iter().map(ManeuverCommand::Impulsive).collect()) {
                Ok(validated) => validated.into_inner(),
                Err(_) => return vec![INFEASIBLE_PENALTY; n_constrained],
            };
        match propagate_final_state(model, &y0_owned, &plan, t_end, integrator) {
            Ok(fs) => mask_owned
                .iter()
                .enumerate()
                .filter(|(_, m)| **m)
                .map(|(i, _)| fs[i] - target_owned[i])
                .collect(),
            Err(_) => vec![INFEASIBLE_PENALTY; n_constrained],
        }
    };

    let mut problem = NlpProblem {
        n: n_vars,
        f: Box::new(objective),
        c_eq: Box::new(constraints),
        m_eq: n_constrained,
        c_ineq: Box::new(|_: &[f64]| vec![]),
        m_ineq: 0,
        bounds,
    };

    let result = solver.solve_local(&mut problem, &x0);
    let burns = build_burns(&result.x, n_burns);
    ManeuverPlan::new(burns.into_iter().map(ManeuverCommand::Impulsive).collect())
        .map(|validated| validated.into_inner())
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        dynamics::two_body::TwoBody,
        integrators::{IntegratorConfig, IntegratorMethod},
        optimization::{SqpOptions, SqpSolver},
    };

    const MU_EARTH: f64 = 398_600.4418;

    fn test_integrator() -> IntegratorConfig {
        IntegratorConfig {
            method: IntegratorMethod::Dop853,
            order: 0,
            rtol: 1.0e-10,
            atol: 1.0e-12,
            max_step: f64::INFINITY,
            min_step: 1.0e-15,
            max_steps: 100_000,
        }
    }

    #[test]
    fn optimizer_finds_velocity_correction() {
        let r = 7000.0;
        let v_c = (MU_EARTH / r).sqrt();
        let model = TwoBody::new(MU_EARTH);

        let y0 = [r, 0.0, 0.0, 0.0, v_c, 0.0];
        let target_dv = 0.1;
        let target_state = [0.0, 0.0, 0.0, 0.0, v_c + target_dv, 0.0];
        // Only constrain vy
        let target_mask = [false, false, false, false, true, false];

        let sqp = SqpSolver {
            options: SqpOptions {
                max_iterations: 50,
                ..SqpOptions::default()
            },
        };

        let result = optimize_maneuvers(
            &model,
            &y0,
            &target_state,
            &target_mask,
            &[0.0],
            1.0,
            test_integrator(),
            &sqp,
        );

        assert!(result.is_ok(), "optimizer failed: {:?}", result.err());
        let plan = result.unwrap();
        assert_eq!(plan.impulsive_burns().count(), 1);
        assert!(
            plan.total_delta_v() > 0.01 && plan.total_delta_v() < 1.0,
            "ΔV out of expected range: {}",
            plan.total_delta_v()
        );
    }

    #[test]
    fn optimizer_rejects_empty_burns() {
        let model = TwoBody::new(MU_EARTH);
        let y0 = [7000.0, 0.0, 0.0, 0.0, 7.5, 0.0];
        let sqp = SqpSolver {
            options: SqpOptions::default(),
        };
        let result = optimize_maneuvers(
            &model,
            &y0,
            &y0,
            &[true; 6],
            &[],
            100.0,
            test_integrator(),
            &sqp,
        );
        assert!(result.is_err());
    }
}
