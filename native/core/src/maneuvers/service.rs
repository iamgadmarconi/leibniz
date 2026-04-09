use super::{
    impulsive, optimizer, primer, sequence,
    types::{ManeuverPlan, ManeuverTrajectory},
};
/// Orchestration entry point for the maneuvers module.
use crate::dynamics::DynamicsModel;
use crate::{
    errors::LeibnizResult,
    integrators::{EventFn, IntegratorConfig},
    optimization::LocalSolver,
    propagation::EventOptions,
};

pub struct ManeuverOrchestrator;

impl ManeuverOrchestrator {
    /// Plan a Hohmann transfer between two coplanar circular orbits.
    pub fn plan_hohmann(r1: f64, r2: f64, mu: f64) -> LeibnizResult<ManeuverPlan> {
        impulsive::hohmann_transfer(r1, r2, mu)
    }

    /// Plan a bi-elliptic transfer via an intermediate radius.
    pub fn plan_bielliptic(r1: f64, r2: f64, r_b: f64, mu: f64) -> LeibnizResult<ManeuverPlan> {
        impulsive::bielliptic_transfer(r1, r2, r_b, mu)
    }

    /// Plan a pure inclination change at the ascending node.
    pub fn plan_plane_change(v: f64, delta_inclination: f64) -> LeibnizResult<ManeuverPlan> {
        impulsive::plane_change(v, delta_inclination)
    }

    /// Plan a general two-impulse transfer using the Lambert solver.
    pub fn plan_lambert_transfer(
        r1: [f64; 3],
        v1: [f64; 3],
        r2: [f64; 3],
        v2: [f64; 3],
        tof: f64,
        mu: f64,
    ) -> LeibnizResult<ManeuverPlan> {
        impulsive::general_two_impulse(r1, v1, r2, v2, tof, mu)
    }

    /// Execute a maneuver plan by propagating the trajectory with burns.
    pub fn execute(
        model: &dyn DynamicsModel,
        y0: &[f64],
        plan: &ManeuverPlan,
        t_span: [f64; 2],
        integrator: IntegratorConfig,
        steps_per_segment: usize,
        event: Option<EventFn<'_>>,
        event_options: EventOptions,
    ) -> LeibnizResult<ManeuverTrajectory> {
        let burns = plan.impulsive_burns().cloned().collect::<Vec<_>>();
        sequence::propagate_with_maneuvers(
            model,
            y0,
            &burns,
            t_span,
            integrator,
            steps_per_segment,
            event,
            event_options,
        )
    }

    /// Optimize a maneuver sequence to reach a target state with minimum delta-V.
    pub fn optimize(
        model: &dyn DynamicsModel,
        y0: &[f64],
        target_state: &[f64],
        target_mask: &[bool],
        initial_burn_epochs: &[f64],
        t_end: f64,
        integrator: IntegratorConfig,
        solver: &dyn LocalSolver,
    ) -> LeibnizResult<ManeuverPlan> {
        optimizer::optimize_maneuvers(
            model,
            y0,
            target_state,
            target_mask,
            initial_burn_epochs,
            t_end,
            integrator,
            solver,
        )
    }

    /// Analyze a trajectory for fuel-optimality using primer vector theory.
    pub fn analyze_primer(
        model: &dyn DynamicsModel,
        trajectory: &ManeuverTrajectory,
        spec: &primer::PrimerAnalysisSpec,
    ) -> LeibnizResult<primer::PrimerAnalysisResult> {
        primer::analyze_primer(model, trajectory, spec)
    }

    /// Iteratively optimize a trajectory using primer vector theory.
    pub fn optimize_primer(
        model: &dyn DynamicsModel,
        y0: &[f64],
        initial_plan: &ManeuverPlan,
        t_span: [f64; 2],
        spec: &primer::PrimerOptimizationSpec,
    ) -> LeibnizResult<primer::PrimerOptimizationResult> {
        primer::optimize_primer(model, y0, initial_plan, t_span, spec)
    }
}
