use std::f64::consts::PI;

use super::{
    equilibria::Cr3bpLibrationPointId,
    families::{
        CorrectedInitialCondition, Cr3bpPeriodicOrbitFamily, Cr3bpZenith, OrbitFamilySeedRequest,
        corrected_initial_condition,
    },
    systems::Cr3bpSystemDescriptor,
};
use crate::{
    dynamics::{
        AccelDiagnosticsProvider, DynamicsContext, DynamicsModel, DynamicsState,
        VariationalState42,
        cr3bp::{Cr3bp, Cr3bpVariational},
    },
    errors::{LeibnizError, LeibnizResult},
    integrators::{IntegrationResult, IntegratorConfig, IntegratorMethod},
    linalg,
    numerics::math::{add_scaled6, mul_mat6_vec6, normalize6},
    propagation::{self, EventOptions},
    trajectory::{Frame, FrameAxes, FrameOrigin, Trajectory, TrajectoryMetadata},
    transfers::manifold::TrajectoryTimeDirection,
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

#[derive(Debug, Clone, Copy)]
pub struct Cr3bpManifoldRequest {
    pub system: Cr3bpSystemDescriptor,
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
    pub method: &'static str,
    pub order: u8,
    pub propagation_steps: usize,
}

#[derive(Debug, Clone)]
pub struct Cr3bpManifoldResult {
    pub corrected_orbit: CorrectedInitialCondition,
    pub trajectories: Vec<Trajectory>,
    pub success_rate: f64,
    pub time_direction: TrajectoryTimeDirection,
}

pub fn generate_manifold(request: Cr3bpManifoldRequest) -> LeibnizResult<Cr3bpManifoldResult> {
    validate_request(&request)?;
    let corrected = corrected_initial_condition(OrbitFamilySeedRequest {
        mu: request.system.mu,
        family: request.family,
        libration_point: request.libration_point,
        amplitude_x: request.amplitude_x,
        amplitude_y: None,
        amplitude_z: request.amplitude_z,
        zenith: request.zenith,
        target_jacobi: request.target_jacobi,
    })?;
    let fractions = sample_fractions(request.step);
    let orbit_times: Vec<f64> = fractions
        .iter()
        .map(|fraction| fraction * corrected.period_nd)
        .collect();
    let variational_samples = propagate_variational_samples(
        request.system.mu,
        corrected.initial_state,
        &orbit_times,
        request,
    )?;
    let monodromy = final_monodromy(&variational_samples)?;
    let eigenvector =
        select_manifold_eigenvector(monodromy, request.stable, request.eigenvector_index)?;
    let branch_duration = request.integration_fraction * 2.0 * PI;
    let branch_times = sample_times(branch_duration, request.dt);
    let time_direction = if request.stable {
        TrajectoryTimeDirection::Backward
    } else {
        TrajectoryTimeDirection::Forward
    };

    let mut trajectories = Vec::new();
    for sample in &variational_samples {
        let state = physical_state(sample)?;
        let stm = sample_stm(sample)?;
        let transported = normalize6(mul_mat6_vec6(&stm, &eigenvector));
        let perturbed = add_scaled6(
            state,
            &transported,
            request.direction.sign() * request.displacement,
        );
        let trajectory = propagate_branch(
            request.system.mu,
            perturbed,
            &branch_times,
            request.stable,
            request,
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
    })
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

fn sample_fractions(step: f64) -> Vec<f64> {
    let mut fractions = Vec::new();
    let mut value = 0.0;
    while value < 1.0 - 1.0e-12 {
        fractions.push(value);
        value += step;
    }
    if fractions.is_empty() {
        fractions.push(0.0);
    }
    fractions
}

fn sample_times(tf: f64, dt: f64) -> Vec<f64> {
    let n = (tf / dt).ceil().max(1.0) as usize;
    (0..=n).map(|i| tf * i as f64 / n as f64).collect()
}

fn integrator_config(request: Cr3bpManifoldRequest) -> IntegratorConfig {
    let method = match request.method {
        "fixed" => match request.order {
            4 => IntegratorMethod::Rk4,
            6 => IntegratorMethod::Rk6,
            _ => IntegratorMethod::Rk8,
        },
        "adaptive" => IntegratorMethod::Dop853,
        "symplectic" => IntegratorMethod::Dop853,
        _ => IntegratorMethod::Dop853,
    };
    IntegratorConfig {
        method,
        order: request.order,
        rtol: 1.0e-10,
        atol: 1.0e-10,
        max_step: request.dt.max(1.0e-6),
        min_step: 1.0e-12,
        max_steps: propagation::MAX_INTEGRATOR_STEPS.min(1_000_000),
    }
}

fn propagate_variational_samples(
    mu: f64,
    initial_state: [f64; 6],
    t_eval: &[f64],
    request: Cr3bpManifoldRequest,
) -> LeibnizResult<Vec<[f64; 42]>> {
    let prepared = crate::dynamics::cr3bp::prepare_variational_runtime(mu)?;
    let y0 = Cr3bpVariational::initial_state(&initial_state).to_vec();
    let mut rhs = |t: f64, y: &[f64], out: &mut [f64]| prepared.model.rhs(t, y, out);
    let result = crate::integrators::dispatch(
        integrator_config(request),
        &mut rhs,
        &y0,
        t_eval,
        false,
        None,
        &EventOptions::default(),
    )?;
    unpack_states::<42>(&result.states_flat)
}

fn propagate_branch(
    mu: f64,
    y0: [f64; 6],
    t_eval: &[f64],
    reversed_time: bool,
    request: Cr3bpManifoldRequest,
) -> LeibnizResult<Trajectory> {
    if reversed_time {
        let model = TimeReversedCr3bp { mu };
        let mut rhs = |t: f64, y: &[f64], out: &mut [f64]| model.rhs(t, y, out);
        let result = crate::integrators::dispatch(
            integrator_config(request),
            &mut rhs,
            &y0,
            t_eval,
            false,
            None,
            &EventOptions::default(),
        )?;
        build_cr3bp_trajectory(result, &model, &request.system)
    } else {
        let prepared = crate::dynamics::cr3bp::prepare_runtime(mu, None)?;
        let mut rhs = |t: f64, y: &[f64], out: &mut [f64]| prepared.model.rhs(t, y, out);
        let result = crate::integrators::dispatch(
            integrator_config(request),
            &mut rhs,
            &y0,
            t_eval,
            false,
            None,
            &EventOptions::default(),
        )?;
        build_cr3bp_trajectory(result, prepared.model.as_ref(), &request.system)
    }
}

fn build_cr3bp_trajectory(
    result: IntegrationResult,
    model: &dyn DynamicsModel,
    system: &Cr3bpSystemDescriptor,
) -> LeibnizResult<Trajectory> {
    let context = model.context();
    let frame = Frame::new(
        FrameOrigin::SystemBarycenter {
            primary: system.primary.to_string(),
            secondary: system.secondary.to_string(),
        },
        FrameAxes::Synodic {
            primary: system.primary.to_string(),
            secondary: system.secondary.to_string(),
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
    let eig = linalg::eigenvalue_decomposition(&monodromy, 1.0e-6, true);
    let indices = if stable {
        eig.stable_idx
    } else {
        eig.unstable_idx
    };
    let mut real_indices = Vec::new();
    for idx in indices {
        let column = &eig.eigenvectors[idx * 6..(idx + 1) * 6];
        if column.iter().all(|value| value.im.abs() < 1.0e-8) {
            real_indices.push(idx);
        }
    }
    let chosen = *real_indices
        .get(index_1_based - 1)
        .or_else(|| real_indices.first())
        .ok_or_else(|| LeibnizError::Runtime("no real manifold eigenvector available".into()))?;
    let mut out = [0.0; 6];
    for (row, value) in eig.eigenvectors[chosen * 6..(chosen + 1) * 6]
        .iter()
        .enumerate()
    {
        out[row] = value.re;
    }
    Ok(normalize6(out))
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

#[derive(Debug, Clone, Copy)]
struct TimeReversedCr3bp {
    mu: f64,
}

impl DynamicsModel for TimeReversedCr3bp {
    fn as_any(&self) -> &dyn std::any::Any {
        self
    }

    fn name(&self) -> &'static str {
        "cr3bp_time_reversed"
    }

    fn dim(&self) -> usize {
        6
    }

    fn rhs(&self, t: f64, y: &[f64], dy: &mut [f64]) -> LeibnizResult<()> {
        let model = Cr3bp::new(self.mu, None);
        model.rhs(t, y, dy)?;
        for value in &mut dy[..6] {
            *value = -*value;
        }
        Ok(())
    }

    fn context(&self) -> DynamicsContext {
        DynamicsContext::cr3bp_rotating(None)
    }
}

impl AccelDiagnosticsProvider for TimeReversedCr3bp {}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        cr3bp::{Cr3bpSystemDescriptor, Cr3bpSystemId},
        dynamics::context::UnitSystem,
        state_layout::StateLayout,
    };

    const MU: f64 = 0.012150585609624;

    #[test]
    fn manifold_generation_returns_canonical_trajectory_history() {
        let result = generate_manifold(Cr3bpManifoldRequest {
            system: Cr3bpSystemDescriptor {
                id: Cr3bpSystemId::EarthMoon,
                primary: "earth",
                secondary: "moon",
                mu_primary: 398600.435507,
                mu_secondary: 4902.800066,
                mu: MU,
                distance_scale_km: 384400.0,
            },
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
            method: "adaptive",
            order: 8,
            propagation_steps: 200,
        })
        .unwrap();
        assert!(!result.trajectories.is_empty());
        let trajectory = &result.trajectories[0];
        assert_eq!(trajectory.units(), UnitSystem::Nondimensional);
        assert_eq!(
            trajectory.metadata().state_layout,
            StateLayout::Translational6
        );
        assert!(trajectory.frame().is_synodic());
        assert!(trajectory.n_points() >= 2);
    }
}
