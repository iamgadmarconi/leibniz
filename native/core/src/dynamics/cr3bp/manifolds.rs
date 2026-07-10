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
    let mut orbit_times = Vec::new();
    orbit_times
        .try_reserve_exact(fractions.len())
        .map_err(|error| {
            LeibnizError::runtime(format!(
                "failed to reserve {} validated CR3BP variational samples: {error}",
                fractions.len()
            ))
        })?;
    orbit_times.extend(
        fractions
            .iter()
            .map(|fraction| fraction * corrected.period_nd),
    );
    let variational_samples = propagate_variational_samples(
        request.system.mu.raw(),
        corrected.initial_state,
        &orbit_times,
        request.stable,
        integrator,
    )?;
    let monodromy = final_monodromy(&variational_samples)?;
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
        let required_steps = plan
            .branch_interval_count()
            .max(plan.fraction_count().saturating_sub(1));
        if required_steps > request.propagation_steps {
            return Err(LeibnizError::validation(format!(
                "fixed CR3BP manifold grid requires {required_steps} integration steps, exceeding propagation_steps={}",
                request.propagation_steps
            )));
        }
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
    reversed_time: bool,
    integrator: IntegratorConfig,
) -> LeibnizResult<Vec<[f64; 42]>> {
    let y0 = Cr3bpVariational::initial_state(&initial_state).to_vec();
    if reversed_time {
        let model = TimeReversal::new(Cr3bpVariational::new(
            crate::runtime::units::Cr3bpMassRatio::new(mu)?,
        ));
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
        unpack_states::<42>(&result.states_flat)
    } else {
        let prepared = crate::dynamics::dynamics::cr3bp::prepare_variational_runtime(mu)?;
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
        unpack_states::<42>(&result.states_flat)
    }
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

fn final_monodromy(samples: &[[f64; 42]]) -> LeibnizResult<[f64; 36]> {
    let last = samples.last().ok_or_else(|| {
        LeibnizError::Runtime("variational propagation returned no samples".into())
    })?;
    sample_stm(last)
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
            propagation_steps: 200,
        }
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
    fn manifold_generation_returns_canonical_trajectory_history() {
        let result = generate_manifold(sample_request()).unwrap();
        assert!(!result.trajectories.is_empty());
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
