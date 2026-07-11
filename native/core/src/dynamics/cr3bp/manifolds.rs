use std::f64::consts::PI;

use super::{
    budget::{Cr3bpWorkBudget, ManifoldGridPlan},
    equilibria::Cr3bpLibrationPointId,
    families::{
        CorrectedInitialCondition, Cr3bpPeriodicOrbitFamily, Cr3bpZenith, OrbitFamilySeedRequest,
        corrected_initial_condition,
    },
    systems::Cr3bpDynamicSystem,
};
use crate::{
    dynamics::{
        dynamics::{
            DynamicsModel, DynamicsState, TimeReversal, VariationalState42,
            cr3bp::{Cr3bp, Cr3bpVariational},
        },
        integrators::{IntegrationResult, IntegratorConfig, IntegratorMethod},
        propagation::EventOptions,
        trajectory::{Trajectory, TrajectoryMetadata},
        transfers::manifold::TrajectoryTimeDirection,
    },
    environment::frames::{Frame, FrameAxes, FrameOrigin},
    math::{
        linalg,
        numerics::math::{add_scaled6, mul_mat6_vec6},
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Cr3bpManifoldDirection {
    Positive,
    Negative,
}

impl Cr3bpManifoldDirection {
    pub fn sign(self) -> f64 {
        match self {
            Self::Positive => 1.0,
            Self::Negative => -1.0,
        }
    }

    pub fn as_str(self) -> &'static str {
        match self {
            Self::Positive => "positive",
            Self::Negative => "negative",
        }
    }
}

/// Integrator family used to propagate manifold trajectories.
///
/// This replaces the previous stringly-typed selector: every variant is
/// handled exhaustively in [`integrator_config`], so unknown values can no
/// longer silently fall through to DOP853.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Cr3bpManifoldIntegrator {
    /// Fixed-step Runge-Kutta; the concrete order is taken from
    /// [`Cr3bpManifoldRequest::order`] and must be exactly 4, 6, or 8.
    Fixed,
    /// Adaptive DOP853.
    Adaptive,
    /// Symplectic family. Generic CR3BP RHS propagation cannot execute this
    /// polynomial-Hamiltonian-only algorithm, so requests are rejected.
    Symplectic,
}

#[derive(Debug, Clone)]
pub struct Cr3bpManifoldRequest {
    pub system: Cr3bpDynamicSystem,
    pub family: Cr3bpPeriodicOrbitFamily,
    pub libration_point: Cr3bpLibrationPointId,
    pub amplitude_x: Option<f64>,
    pub amplitude_z: Option<f64>,
    pub zenith: Cr3bpZenith,
    pub target_jacobi: Option<f64>,
    pub stable: bool,
    pub direction: Cr3bpManifoldDirection,
    pub step: f64,
    pub integration_fraction: f64,
    pub eigenvector_index: usize,
    pub displacement: f64,
    pub dt: f64,
    pub method: Cr3bpManifoldIntegrator,
    pub order: u8,
    pub propagation_steps: usize,
}

#[derive(Debug, Clone)]
pub struct Cr3bpManifoldResult {
    pub corrected_orbit: CorrectedInitialCondition,
    pub trajectories: Vec<Trajectory>,
    pub success_rate: f64,
    pub time_direction: TrajectoryTimeDirection,
    /// Exact algorithm executed for every variational and branch propagation.
    pub integrator: IntegratorMethod,
}

pub(crate) fn generate_manifold(
    request: Cr3bpManifoldRequest,
) -> LeibnizResult<Cr3bpManifoldResult> {
    let grid_plan = preflight_manifold_request(&request)?;
    let integrator = integrator_config(&request)?;
    let corrected = corrected_initial_condition(OrbitFamilySeedRequest {
        mu: request.system.mu.raw(),
        family: request.family,
        libration_point: request.libration_point,
        amplitude_x: request.amplitude_x,
        amplitude_y: None,
        amplitude_z: request.amplitude_z,
        zenith: request.zenith,
        target_jacobi: request.target_jacobi,
    })?;
    let fractions = sample_fractions(grid_plan, request.step)?;
    let orbit_times = variational_sample_times(&fractions, corrected.period_nd)?;
    preflight_integrator_feasibility(&request, grid_plan, &orbit_times)?;
    let mut variational_samples = propagate_variational_samples(
        request.system.mu.raw(),
        corrected.initial_state,
        &orbit_times,
        integrator,
    )?;
    let monodromy_sample = variational_samples.pop().ok_or_else(|| {
        LeibnizError::runtime("variational propagation returned no full-period sample")
    })?;
    let monodromy = sample_stm(&monodromy_sample)?;
    let eigenvector =
        select_manifold_eigenvector(monodromy, request.stable, request.eigenvector_index)?;
    let branch_duration = request.integration_fraction * 2.0 * PI;
    let branch_times = sample_times(grid_plan, branch_duration)?;
    let time_direction = if request.stable {
        TrajectoryTimeDirection::Backward
    } else {
        TrajectoryTimeDirection::Forward
    };

    let mut trajectories = Vec::new();
    trajectories
        .try_reserve_exact(grid_plan.fraction_count())
        .map_err(|error| {
            LeibnizError::runtime(format!(
                "failed to reserve {} validated CR3BP manifold branches: {error}",
                grid_plan.fraction_count()
            ))
        })?;
    for sample in &variational_samples {
        let state = physical_state(sample)?;
        let stm = sample_stm(sample)?;
        let transported = normalize_manifold_direction(
            "STM-transported manifold direction",
            mul_mat6_vec6(&stm, &eigenvector),
        )?;
        let perturbed = add_scaled6(
            state,
            &transported,
            request.direction.sign() * request.displacement,
        );
        let trajectory = propagate_branch(
            request.system.mu.raw(),
            &request.system,
            perturbed,
            &branch_times,
            request.stable,
            integrator,
        )?;
        trajectories.push(trajectory);
    }

    let success_rate = if fractions.is_empty() {
        0.0
    } else {
        trajectories.len() as f64 / fractions.len() as f64
    };
    Ok(Cr3bpManifoldResult {
        corrected_orbit: corrected,
        trajectories,
        success_rate,
        time_direction,
        integrator: integrator.method,
    })
}

pub(crate) fn preflight_manifold_request(
    request: &Cr3bpManifoldRequest,
) -> LeibnizResult<ManifoldGridPlan> {
    validate_request(request)?;
    // Resolve the algorithm during preflight as well, so a two-sided search
    // cannot execute its first branch before discovering that the second
    // requested an unsupported algorithm.
    let integrator = integrator_config(request)?;
    let branch_duration = request.integration_fraction * 2.0 * PI;
    if !branch_duration.is_finite() || branch_duration <= 0.0 {
        return Err(LeibnizError::validation(
            "manifold branch duration must be finite and positive",
        ));
    }
    let plan = Cr3bpWorkBudget::default().preflight_manifold(
        request.step,
        branch_duration,
        request.dt,
        request.propagation_steps,
    )?;
    if matches!(
        integrator.method,
        IntegratorMethod::Rk4 | IntegratorMethod::Rk6 | IntegratorMethod::Rk8
    ) {
        let required_steps = plan.branch_interval_count().max(plan.fraction_count());
        validate_fixed_step_budget(request, required_steps)?;
    } else if integrator.method == IntegratorMethod::Dop853 {
        validate_adaptive_step_budget(request, plan.branch_interval_count())?;
    }
    Ok(plan)
}

fn validate_request(request: &Cr3bpManifoldRequest) -> LeibnizResult<()> {
    if !request.step.is_finite() || request.step <= 0.0 || request.step > 1.0 {
        return Err(LeibnizError::validation(
            "step must be finite and in (0, 1]",
        ));
    }
    if !request.integration_fraction.is_finite() || request.integration_fraction <= 0.0 {
        return Err(LeibnizError::validation(
            "integration_fraction must be finite and > 0",
        ));
    }
    if request.eigenvector_index == 0 {
        return Err(LeibnizError::validation("eigenvector_index must be >= 1"));
    }
    if !request.displacement.is_finite() || request.displacement <= 0.0 {
        return Err(LeibnizError::validation(
            "displacement must be finite and > 0",
        ));
    }
    if !request.dt.is_finite() || request.dt <= 0.0 {
        return Err(LeibnizError::validation("dt must be finite and > 0"));
    }
    if request.propagation_steps == 0 {
        return Err(LeibnizError::validation("propagation_steps must be > 0"));
    }
    Ok(())
}

fn preflight_integrator_feasibility(
    request: &Cr3bpManifoldRequest,
    plan: ManifoldGridPlan,
    orbit_times: &[f64],
) -> LeibnizResult<()> {
    match request.method {
        Cr3bpManifoldIntegrator::Adaptive => {
            let orbit_period = *orbit_times.last().ok_or_else(|| {
                LeibnizError::validation("CR3BP variational grid must contain a full-period time")
            })?;
            let orbit_steps = minimum_max_step_intervals(orbit_period, request.dt)?;
            let required_steps = orbit_steps.max(plan.branch_interval_count());
            validate_adaptive_step_budget(request, required_steps)
        }
        Cr3bpManifoldIntegrator::Fixed => {
            let orbit_steps = fixed_variational_interval_count(orbit_times, request.dt)?;
            let required_steps = orbit_steps.max(plan.branch_interval_count());
            validate_fixed_step_budget(request, required_steps)
        }
        Cr3bpManifoldIntegrator::Symplectic => Ok(()),
    }
}

fn validate_adaptive_step_budget(
    request: &Cr3bpManifoldRequest,
    required_steps: usize,
) -> LeibnizResult<()> {
    if required_steps > request.propagation_steps {
        return Err(LeibnizError::validation(format!(
            "adaptive CR3BP manifold integration requires at least {required_steps} accepted steps because max_step=dt={}, exceeding propagation_steps={}; increase propagation_steps or dt",
            request.dt, request.propagation_steps
        )));
    }
    Ok(())
}

fn validate_fixed_step_budget(
    request: &Cr3bpManifoldRequest,
    required_steps: usize,
) -> LeibnizResult<()> {
    if required_steps > request.propagation_steps {
        return Err(LeibnizError::validation(format!(
            "fixed CR3BP manifold integration requires {required_steps} integration steps to keep every step <= dt={}, exceeding propagation_steps={}; increase propagation_steps or dt",
            request.dt, request.propagation_steps
        )));
    }
    Ok(())
}

fn minimum_max_step_intervals(span: f64, max_step: f64) -> LeibnizResult<usize> {
    if !span.is_finite() || span <= 0.0 {
        return Err(LeibnizError::validation(
            "CR3BP manifold integration span must be finite and positive",
        ));
    }
    let raw_count = (span / max_step).ceil();
    if !raw_count.is_finite() || raw_count < 1.0 || raw_count > usize::MAX as f64 {
        return Err(LeibnizError::validation(
            "CR3BP manifold minimum step count is not finite and representable",
        ));
    }
    let mut count = raw_count;
    if raw_count > 1.0 {
        let previous = raw_count - 1.0;
        if previous * max_step >= span {
            count = previous;
        }
    }
    Ok(count as usize)
}

fn fixed_variational_interval_count(times: &[f64], max_step: f64) -> LeibnizResult<usize> {
    if times.is_empty() {
        return Err(LeibnizError::validation(
            "CR3BP fixed variational grid must not be empty",
        ));
    }
    let mut count = 0usize;
    for window in times.windows(2) {
        let span = window[1] - window[0];
        let intervals = minimum_max_step_intervals(span, max_step)?;
        count = count.checked_add(intervals).ok_or_else(|| {
            LeibnizError::validation("CR3BP fixed variational step-count arithmetic overflow")
        })?;
    }
    Ok(count)
}

fn sample_fractions(plan: ManifoldGridPlan, step: f64) -> LeibnizResult<Vec<f64>> {
    let count = plan.fraction_count();
    let mut fractions = Vec::new();
    fractions.try_reserve_exact(count).map_err(|error| {
        LeibnizError::runtime(format!(
            "failed to reserve {count} validated CR3BP manifold seed fractions: {error}"
        ))
    })?;
    for index in 0..count {
        let value = index as f64 * step;
        if !value.is_finite() || value < 0.0 || value >= 1.0 {
            return Err(LeibnizError::validation(format!(
                "CR3BP manifold seed-fraction grid produced invalid value {value} at index {index}"
            )));
        }
        if fractions.last().is_some_and(|previous| value <= *previous) {
            return Err(LeibnizError::validation(format!(
                "CR3BP manifold seed-fraction grid does not progress at index {index}"
            )));
        }
        fractions.push(value);
    }
    Ok(fractions)
}

fn variational_sample_times(fractions: &[f64], period: f64) -> LeibnizResult<Vec<f64>> {
    if !period.is_finite() || period <= 0.0 {
        return Err(LeibnizError::validation(
            "corrected CR3BP orbit period must be finite and positive",
        ));
    }
    let count = fractions.len().checked_add(1).ok_or_else(|| {
        LeibnizError::validation("CR3BP variational sample-count arithmetic overflow")
    })?;
    let mut times = Vec::new();
    times.try_reserve_exact(count).map_err(|error| {
        LeibnizError::runtime(format!(
            "failed to reserve {count} validated CR3BP variational samples: {error}"
        ))
    })?;
    for (index, fraction) in fractions.iter().copied().enumerate() {
        let time = fraction * period;
        if !time.is_finite() || time < 0.0 || time >= period {
            return Err(LeibnizError::validation(format!(
                "CR3BP variational seed time {time} at index {index} must lie in [0, {period})"
            )));
        }
        if times.last().is_some_and(|previous| time <= *previous) {
            return Err(LeibnizError::validation(format!(
                "CR3BP variational seed-time grid does not progress at index {index}"
            )));
        }
        times.push(time);
    }
    times.push(period);
    Ok(times)
}

fn sample_times(plan: ManifoldGridPlan, duration: f64) -> LeibnizResult<Vec<f64>> {
    let intervals = plan.branch_interval_count();
    let count = plan.branch_sample_count();
    let mut times = Vec::new();
    times.try_reserve_exact(count).map_err(|error| {
        LeibnizError::runtime(format!(
            "failed to reserve {count} validated CR3BP manifold branch samples: {error}"
        ))
    })?;
    for index in 0..count {
        let time = if index == intervals {
            duration
        } else {
            duration * (index as f64 / intervals as f64)
        };
        if !time.is_finite() || times.last().is_some_and(|previous| time <= *previous) {
            return Err(LeibnizError::validation(format!(
                "CR3BP manifold branch grid does not progress at index {index}"
            )));
        }
        times.push(time);
    }
    Ok(times)
}

fn integrator_config(request: &Cr3bpManifoldRequest) -> LeibnizResult<IntegratorConfig> {
    let method = match request.method {
        Cr3bpManifoldIntegrator::Fixed => match request.order {
            4 => IntegratorMethod::Rk4,
            6 => IntegratorMethod::Rk6,
            8 => IntegratorMethod::Rk8,
            order => {
                return Err(LeibnizError::validation(format!(
                    "fixed CR3BP manifold integration supports only orders 4, 6, and 8, got {order}"
                )));
            }
        },
        Cr3bpManifoldIntegrator::Adaptive => {
            if request.order != 8 {
                return Err(LeibnizError::validation(format!(
                    "adaptive CR3BP manifold integration is DOP853 and requires order 8, got {}",
                    request.order
                )));
            }
            IntegratorMethod::Dop853
        }
        Cr3bpManifoldIntegrator::Symplectic => {
            return Err(LeibnizError::validation(
                "symplectic CR3BP manifold integration is unsupported because the registered symplectic algorithm requires a prepared polynomial Hamiltonian",
            ));
        }
    };
    Ok(IntegratorConfig {
        method,
        order: request.order,
        rtol: 1.0e-10,
        atol: 1.0e-10,
        max_step: request.dt,
        min_step: request.dt.min(1.0e-12),
        max_steps: request.propagation_steps,
    })
}

fn propagate_variational_samples(
    mu: f64,
    initial_state: [f64; 6],
    t_eval: &[f64],
    integrator: IntegratorConfig,
) -> LeibnizResult<Vec<[f64; 42]>> {
    let y0 = Cr3bpVariational::initial_state(&initial_state).to_vec();
    let prepared = crate::dynamics::dynamics::cr3bp::prepare_variational_runtime(mu)?;
    let mut rhs = |t: f64, y: &[f64], out: &mut [f64]| prepared.model.rhs(t, y, out);
    if integrator.method.is_fixed_step() {
        return propagate_fixed_variational_samples(
            &mut rhs,
            &y0,
            t_eval,
            integrator.order,
            integrator.max_step,
        );
    }
    let result = crate::dynamics::integrators::dispatch(
        integrator,
        &mut rhs,
        &y0,
        t_eval,
        false,
        None,
        &EventOptions::default(),
    )?;
    unpack_states::<42>(&result.states_flat)
}

fn propagate_fixed_variational_samples(
    rhs: &mut crate::dynamics::integrators::RhsCallback<'_>,
    y0: &[f64],
    t_eval: &[f64],
    order: u8,
    max_step: f64,
) -> LeibnizResult<Vec<[f64; 42]>> {
    if t_eval.is_empty() {
        return Err(LeibnizError::validation(
            "CR3BP fixed variational grid must not be empty",
        ));
    }
    if y0.len() != 42 {
        return Err(LeibnizError::dimension_mismatch(
            "CR3BP fixed variational state",
            42,
            y0.len(),
        ));
    }
    let stage_count = match order {
        4 => 4,
        6 => 7,
        8 => 13,
        _ => {
            return Err(LeibnizError::validation(
                "fixed CR3BP manifold integration supports only orders 4, 6, and 8",
            ));
        }
    };
    let mut states = Vec::new();
    states.try_reserve_exact(t_eval.len()).map_err(|error| {
        LeibnizError::runtime(format!(
            "failed to reserve {} CR3BP fixed variational samples: {error}",
            t_eval.len()
        ))
    })?;
    let mut current = y0.to_vec();
    let mut initial = [0.0; 42];
    initial.copy_from_slice(&current);
    states.push(initial);

    let mut k_flat = vec![0.0; stage_count * current.len()];
    let mut y_stage = vec![0.0; current.len()];
    let mut y_out = vec![0.0; current.len()];
    for window in t_eval.windows(2) {
        let start = window[0];
        let target = window[1];
        let intervals = minimum_max_step_intervals(target - start, max_step)?;
        for index in 0..intervals {
            let time = start + (target - start) * index as f64 / intervals as f64;
            let next_time = if index + 1 == intervals {
                target
            } else {
                start + (target - start) * (index + 1) as f64 / intervals as f64
            };
            crate::dynamics::integrators::fixed::advance_fixed_step(
                rhs,
                time,
                &current,
                next_time - time,
                order,
                &mut k_flat,
                &mut y_stage,
                &mut y_out,
            )?;
            if y_out.iter().any(|value| !value.is_finite()) {
                return Err(LeibnizError::integration(
                    "fixed CR3BP variational integration produced a non-finite state",
                ));
            }
            std::mem::swap(&mut current, &mut y_out);
        }
        let mut sample = [0.0; 42];
        sample.copy_from_slice(&current);
        states.push(sample);
    }
    Ok(states)
}

fn propagate_branch(
    mu: f64,
    system: &Cr3bpDynamicSystem,
    y0: [f64; 6],
    t_eval: &[f64],
    reversed_time: bool,
    integrator: IntegratorConfig,
) -> LeibnizResult<Trajectory> {
    if reversed_time {
        let model = TimeReversal::new(Cr3bp::new(
            crate::runtime::units::Cr3bpMassRatio::new(mu)?,
            None,
        )?);
        let mut rhs = |t: f64, y: &[f64], out: &mut [f64]| model.rhs(t, y, out);
        let result = crate::dynamics::integrators::dispatch(
            integrator,
            &mut rhs,
            &y0,
            t_eval,
            false,
            None,
            &EventOptions::default(),
        )?;
        build_cr3bp_trajectory(result, &model, system)
    } else {
        let prepared = crate::dynamics::dynamics::cr3bp::prepare_runtime(mu, None)?;
        let mut rhs = |t: f64, y: &[f64], out: &mut [f64]| prepared.model.rhs(t, y, out);
        let result = crate::dynamics::integrators::dispatch(
            integrator,
            &mut rhs,
            &y0,
            t_eval,
            false,
            None,
            &EventOptions::default(),
        )?;
        build_cr3bp_trajectory(result, prepared.model.as_ref(), system)
    }
}

fn build_cr3bp_trajectory(
    result: IntegrationResult,
    model: &dyn DynamicsModel,
    system: &Cr3bpDynamicSystem,
) -> LeibnizResult<Trajectory> {
    let context = model.context();
    let frame = Frame::new(
        FrameOrigin::SystemBarycenter {
            primary: system.primary.clone(),
            secondary: system.secondary.clone(),
        },
        FrameAxes::Synodic {
            primary: system.primary.clone(),
            secondary: system.secondary.clone(),
        },
    );
    Trajectory::new(
        result.times,
        result.states_flat,
        result.dim,
        frame,
        context.units,
        TrajectoryMetadata {
            epoch_et: None,
            state_layout: context.state_layout,
            accepted_steps: result.accepted_steps,
            rejected_steps: result.rejected_steps,
        },
        Some(result.derivatives_flat),
    )
}

fn sample_stm(sample: &[f64; 42]) -> LeibnizResult<[f64; 36]> {
    let state = VariationalState42::decode(sample)?;
    let (_, stm) = state.split();
    Ok(*stm)
}

fn physical_state(sample: &[f64; 42]) -> LeibnizResult<[f64; 6]> {
    let state = VariationalState42::decode(sample)?;
    let (base, _) = state.split();
    Ok([
        base.position[0],
        base.position[1],
        base.position[2],
        base.velocity[0],
        base.velocity[1],
        base.velocity[2],
    ])
}

fn select_manifold_eigenvector(
    monodromy: [f64; 36],
    stable: bool,
    index_1_based: usize,
) -> LeibnizResult<[f64; 6]> {
    let eig = linalg::eigenvalue_decomposition(&monodromy, 1.0e-6, true)?;
    let indices = if stable {
        &eig.stable_idx
    } else {
        &eig.unstable_idx
    };
    let mut real_indices = Vec::new();
    for &idx in indices {
        let column = &eig.eigenvectors[idx * 6..(idx + 1) * 6];
        if column
            .iter()
            .all(|value| value.re.is_finite() && value.im.is_finite() && value.im.abs() < 1.0e-8)
        {
            real_indices.push(idx);
        }
    }
    let chosen = *real_indices
        .get(index_1_based - 1)
        .ok_or_else(|| {
            LeibnizError::validation(format!(
                "requested {} manifold eigenvector {index_1_based} is unavailable; {} finite real vectors exist",
                if stable { "stable" } else { "unstable" },
                real_indices.len()
            ))
        })?;
    let mut out = [0.0; 6];
    for (row, value) in eig.eigenvectors[chosen * 6..(chosen + 1) * 6]
        .iter()
        .enumerate()
    {
        out[row] = value.re;
    }
    normalize_manifold_direction("selected manifold eigenvector", out)
}

fn normalize_manifold_direction(label: &str, mut direction: [f64; 6]) -> LeibnizResult<[f64; 6]> {
    if direction.iter().any(|value| !value.is_finite()) {
        return Err(LeibnizError::runtime(format!(
            "{label} contains a non-finite component"
        )));
    }
    let magnitude = direction
        .iter()
        .fold(0.0_f64, |norm, value| norm.hypot(*value));
    if !magnitude.is_finite() || magnitude <= 1.0e-14 {
        return Err(LeibnizError::runtime(format!(
            "{label} has zero or degenerate magnitude"
        )));
    }
    for value in &mut direction {
        *value /= magnitude;
    }
    if direction.iter().any(|value| !value.is_finite()) {
        return Err(LeibnizError::runtime(format!(
            "{label} normalization produced a non-finite component"
        )));
    }
    Ok(direction)
}

fn unpack_states<const N: usize>(flat: &[f64]) -> LeibnizResult<Vec<[f64; N]>> {
    if !flat.len().is_multiple_of(N) {
        return Err(LeibnizError::Runtime(format!(
            "state history length {} is not divisible by {}",
            flat.len(),
            N
        )));
    }
    Ok(flat
        .chunks_exact(N)
        .map(|chunk| {
            let mut out = [0.0; N];
            out.copy_from_slice(chunk);
            out
        })
        .collect())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        dynamics::{cr3bp::Cr3bpDynamicSystem, dynamics::context::UnitSystem},
        runtime::{state_layout::StateLayout, units::GravitationalParameterKm3S2},
    };

    fn grav(value: f64) -> GravitationalParameterKm3S2 {
        GravitationalParameterKm3S2::new(value)
            .expect("test gravitational parameter should be valid")
    }

    fn sample_request() -> Cr3bpManifoldRequest {
        Cr3bpManifoldRequest {
            system: Cr3bpDynamicSystem::new(
                "earth".into(),
                "moon".into(),
                grav(398600.435507),
                grav(4902.800066),
                384400.0,
            )
            .expect("dynamic system should build"),
            family: Cr3bpPeriodicOrbitFamily::Lyapunov,
            libration_point: Cr3bpLibrationPointId::L1,
            amplitude_x: Some(0.01),
            amplitude_z: None,
            zenith: Cr3bpZenith::Northern,
            target_jacobi: None,
            stable: false,
            direction: Cr3bpManifoldDirection::Positive,
            step: 0.5,
            integration_fraction: 0.1,
            eigenvector_index: 1,
            displacement: 1.0e-6,
            dt: 1.0e-2,
            method: Cr3bpManifoldIntegrator::Adaptive,
            order: 8,
            propagation_steps: 1_000,
        }
    }

    fn corrected_orbit(request: &Cr3bpManifoldRequest) -> CorrectedInitialCondition {
        corrected_initial_condition(OrbitFamilySeedRequest {
            mu: request.system.mu.raw(),
            family: request.family,
            libration_point: request.libration_point,
            amplitude_x: request.amplitude_x,
            amplitude_y: None,
            amplitude_z: request.amplitude_z,
            zenith: request.zenith,
            target_jacobi: request.target_jacobi,
        })
        .expect("test periodic orbit should correct")
    }

    fn full_period_monodromy(
        request: &Cr3bpManifoldRequest,
        corrected: &CorrectedInitialCondition,
    ) -> [f64; 36] {
        let plan = preflight_manifold_request(request).expect("test request should preflight");
        let fractions = sample_fractions(plan, request.step).expect("seed grid should build");
        let times = variational_sample_times(&fractions, corrected.period_nd)
            .expect("variational grid should include one full period");
        preflight_integrator_feasibility(request, plan, &times)
            .expect("test integrator budget should cover one period");
        let samples = propagate_variational_samples(
            request.system.mu.raw(),
            corrected.initial_state,
            &times,
            integrator_config(request).expect("test integrator should configure"),
        )
        .expect("variational orbit should propagate");
        sample_stm(
            samples
                .last()
                .expect("variational orbit should include the full-period sample"),
        )
        .expect("full-period STM should decode")
    }

    fn vector_norm(values: &[f64]) -> f64 {
        values
            .iter()
            .fold(0.0_f64, |magnitude, value| magnitude.hypot(*value))
    }

    fn state_separation(left: &[f64], right: &[f64]) -> f64 {
        left.iter()
            .zip(right)
            .fold(0.0_f64, |magnitude, (left, right)| {
                magnitude.hypot(left - right)
            })
    }

    fn first_branch_growth(stable: bool) -> f64 {
        let mut request = sample_request();
        request.stable = stable;
        request.integration_fraction = 0.5;
        let result = generate_manifold(request.clone()).expect("test manifold should generate");
        let branch = result
            .trajectories
            .first()
            .expect("test manifold should contain its zero-phase branch");
        let nominal = propagate_branch(
            request.system.mu.raw(),
            &request.system,
            result.corrected_orbit.initial_state,
            branch.times(),
            stable,
            integrator_config(&request).expect("test integrator should configure"),
        )
        .expect("nominal comparison orbit should propagate");
        let initial = state_separation(
            branch
                .state_at_index(0)
                .expect("branch should contain its initial state"),
            nominal
                .state_at_index(0)
                .expect("nominal orbit should contain its initial state"),
        );
        let final_index = branch.n_points() - 1;
        let final_separation = state_separation(
            branch
                .state_at_index(final_index)
                .expect("branch should contain its final state"),
            nominal
                .state_at_index(final_index)
                .expect("nominal orbit should contain its final state"),
        );
        final_separation / initial
    }

    #[test]
    fn manifold_integrator_selection_never_substitutes_algorithms() {
        let mut request = sample_request();
        for (order, expected) in [
            (4, IntegratorMethod::Rk4),
            (6, IntegratorMethod::Rk6),
            (8, IntegratorMethod::Rk8),
        ] {
            request.method = Cr3bpManifoldIntegrator::Fixed;
            request.order = order;
            assert_eq!(integrator_config(&request).unwrap().method, expected);
        }

        request.order = 5;
        let error = integrator_config(&request)
            .expect_err("unsupported fixed orders must not be replaced with RK8");
        assert!(error.to_string().contains("orders 4, 6, and 8"));

        request.method = Cr3bpManifoldIntegrator::Adaptive;
        request.order = 8;
        assert_eq!(
            integrator_config(&request).unwrap().method,
            IntegratorMethod::Dop853
        );
        request.order = 6;
        let error = integrator_config(&request)
            .expect_err("adaptive requests must not report a caller-selected false order");
        assert!(error.to_string().contains("requires order 8"));

        request.method = Cr3bpManifoldIntegrator::Symplectic;
        request.order = 8;
        let error =
            integrator_config(&request).expect_err("symplectic must not silently execute DOP853");
        assert!(error.to_string().contains("symplectic"));
    }

    #[test]
    fn manifold_rejects_unavailable_or_degenerate_eigenvector_without_first_or_zero_fallback() {
        let mut monodromy = [0.0; 36];
        for (index, value) in [4.0, 3.0, 2.0, 1.0, -1.0, 0.5].into_iter().enumerate() {
            monodromy[index * 6 + index] = value;
        }
        let unavailable = select_manifold_eigenvector(monodromy, true, 2)
            .expect_err("requesting a second stable vector must not select the first");
        assert!(unavailable.to_string().contains("is unavailable"));

        let zero = normalize_manifold_direction("test manifold direction", [0.0; 6]);
        assert!(zero.is_err(), "zero direction must not remain unperturbed");

        let mut nonfinite = [0.0; 6];
        nonfinite[2] = f64::NAN;
        assert!(
            normalize_manifold_direction("test manifold direction", nonfinite).is_err(),
            "non-finite direction must not enter STM transport"
        );
    }

    #[test]
    fn manifold_rejects_degenerate_direction_after_stm_transport() {
        let transported = mul_mat6_vec6(&[0.0; 36], &[1.0, 0.0, 0.0, 0.0, 0.0, 0.0]);

        assert!(
            normalize_manifold_direction("STM-transported manifold direction", transported)
                .is_err()
        );
    }

    #[test]
    fn adaptive_manifold_rejects_step_limit_that_cannot_reach_endpoint() {
        let mut request = sample_request();
        request.dt = 1.0e-3;
        request.integration_fraction = 0.5;
        request.propagation_steps = 500;

        let error = preflight_manifold_request(&request)
            .expect_err("a mathematically insufficient max-step budget must fail preflight");

        assert!(
            error
                .to_string()
                .contains("requires at least 3142 accepted steps because max_step=dt=0.001"),
            "unexpected error: {error}"
        );
    }

    #[test]
    fn fixed_manifold_preflight_counts_last_seed_to_full_period_interval() {
        let mut request = sample_request();
        request.method = Cr3bpManifoldIntegrator::Fixed;
        request.order = 8;
        request.dt = 1.0;
        request.integration_fraction = 1.0e-3;
        request.propagation_steps = 1;

        let error = preflight_manifold_request(&request)
            .expect_err("two seed-to-period intervals cannot fit in a one-step budget");

        assert!(
            error.to_string().contains("requires 2 integration steps"),
            "unexpected error: {error}"
        );
    }

    #[test]
    fn full_period_monodromy_is_independent_of_seed_phase_step() {
        let coarse_request = sample_request();
        let corrected = corrected_orbit(&coarse_request);
        let coarse = full_period_monodromy(&coarse_request, &corrected);
        let mut fine_request = coarse_request;
        fine_request.step = 0.2;
        let fine = full_period_monodromy(&fine_request, &corrected);
        let maximum_difference = coarse
            .iter()
            .zip(fine)
            .map(|(coarse, fine)| (coarse - fine).abs())
            .fold(0.0_f64, f64::max);

        assert!(
            maximum_difference < 1.0e-11,
            "full-period monodromy changed with seed step by {maximum_difference:e}"
        );
    }

    #[test]
    fn dt_bounded_fixed_monodromy_matches_adaptive_full_period_solution() {
        let adaptive_request = sample_request();
        let corrected = corrected_orbit(&adaptive_request);
        let adaptive = full_period_monodromy(&adaptive_request, &corrected);
        let mut fixed_request = adaptive_request;
        fixed_request.method = Cr3bpManifoldIntegrator::Fixed;
        fixed_request.order = 8;
        let fixed = full_period_monodromy(&fixed_request, &corrected);
        let maximum_difference = adaptive
            .iter()
            .zip(fixed)
            .map(|(adaptive, fixed)| (adaptive - fixed).abs())
            .fold(0.0_f64, f64::max);

        assert!(
            maximum_difference < 1.0e-6,
            "dt-bounded fixed monodromy differs from adaptive by {maximum_difference:e}"
        );
    }

    #[test]
    fn forward_monodromy_distinguishes_contracting_stable_floquet_direction() {
        let request = sample_request();
        let corrected = corrected_orbit(&request);
        let monodromy = full_period_monodromy(&request, &corrected);
        let direction = select_manifold_eigenvector(monodromy, true, 1)
            .expect("corrected orbit should have a real stable direction");
        let mapped_norm = vector_norm(&mul_mat6_vec6(&monodromy, &direction));

        assert!(
            mapped_norm < 1.0,
            "stable Floquet direction expanded forward by {mapped_norm:e}"
        );
    }

    #[test]
    fn forward_monodromy_distinguishes_expanding_unstable_floquet_direction() {
        let request = sample_request();
        let corrected = corrected_orbit(&request);
        let monodromy = full_period_monodromy(&request, &corrected);
        let direction = select_manifold_eigenvector(monodromy, false, 1)
            .expect("corrected orbit should have a real unstable direction");
        let mapped_norm = vector_norm(&mul_mat6_vec6(&monodromy, &direction));

        assert!(
            mapped_norm > 1.0,
            "unstable Floquet direction contracted forward by {mapped_norm:e}"
        );
    }

    #[test]
    fn stable_manifold_branch_expands_when_propagated_backward() {
        let growth = first_branch_growth(true);

        assert!(
            growth > 1.25,
            "stable branch separation grew by only {growth:e} backward in time"
        );
    }

    #[test]
    fn unstable_manifold_branch_expands_when_propagated_forward() {
        let growth = first_branch_growth(false);

        assert!(
            growth > 2.0,
            "unstable branch separation grew by only {growth:e} forward in time"
        );
    }

    #[test]
    fn manifold_generation_returns_canonical_trajectory_history() {
        let result = generate_manifold(sample_request()).unwrap();
        assert_eq!(result.trajectories.len(), 2);
        let trajectory = &result.trajectories[0];
        assert_eq!(trajectory.units(), UnitSystem::Nondimensional);
        assert_eq!(
            trajectory.metadata().state_layout,
            StateLayout::Translational6
        );
        assert!(trajectory.frame().is_synodic());
        assert!(trajectory.n_points() >= 2);
        assert_eq!(result.integrator, IntegratorMethod::Dop853);
    }
}
