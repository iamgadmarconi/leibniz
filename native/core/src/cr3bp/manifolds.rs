use std::f64::consts::PI;

use crate::dynamics::cr3bp::{Cr3bp, Cr3bpVariational};
use crate::dynamics::{
    AccelDiagnosticsProvider, DynamicsContext, DynamicsModel, PropagationDynamics,
};
use crate::errors::{LeibnizError, LeibnizResult};
use crate::integrators::{IntegratorConfig, IntegratorMethod};
use crate::propagation::events::EventOptions;
use crate::propagation::request::{NativeEventConfig, PropagationRequest};
use crate::propagation::service::PropagationService;
use crate::transfers::manifold::{TrajectoryStateSamples, TrajectoryTimeDirection};
use crate::{linalg, propagation};

use super::equilibria::Cr3bpLibrationPointId;
use super::families::{
    CorrectedInitialCondition, Cr3bpPeriodicOrbitFamily, Cr3bpZenith, OrbitFamilySeedRequest,
    corrected_initial_condition,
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
    pub mu: f64,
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
pub struct GeneratedTrajectory {
    pub id: String,
    pub samples: TrajectoryStateSamples,
}

#[derive(Debug, Clone)]
pub struct Cr3bpManifoldResult {
    pub corrected_orbit: CorrectedInitialCondition,
    pub trajectories: Vec<GeneratedTrajectory>,
    pub success_rate: f64,
    pub time_direction: TrajectoryTimeDirection,
}

pub fn generate_manifold(request: Cr3bpManifoldRequest) -> LeibnizResult<Cr3bpManifoldResult> {
    validate_request(&request)?;
    let corrected = corrected_initial_condition(OrbitFamilySeedRequest {
        mu: request.mu,
        family: request.family,
        libration_point: request.libration_point,
        amplitude_x: request.amplitude_x,
        amplitude_z: request.amplitude_z,
        zenith: request.zenith,
        target_jacobi: request.target_jacobi,
    })?;
    let fractions = sample_fractions(request.step);
    let orbit_times: Vec<f64> = fractions
        .iter()
        .map(|fraction| fraction * corrected.period_nd)
        .collect();
    let variational_samples =
        propagate_variational_samples(request.mu, corrected.initial_state, &orbit_times, request)?;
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
    for (index, sample) in variational_samples.iter().enumerate() {
        let state = physical_state(sample)?;
        let stm = sample_stm(sample)?;
        let transported = normalize(mat_vec_mul(&stm, &eigenvector));
        let perturbed = add_scaled(
            state,
            &transported,
            request.direction.sign() * request.displacement,
        );
        let samples = propagate_branch(
            request.mu,
            perturbed,
            &branch_times,
            request.stable,
            request,
        )?;
        trajectories.push(GeneratedTrajectory {
            id: format!("M{}", index + 1),
            samples,
        });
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
    let model = Box::new(VariationalPropagationModel {
        inner: Cr3bpVariational::new(mu),
    });
    let y0 = Cr3bpVariational::initial_state(&initial_state).to_vec();
    let req = PropagationRequest::from_custom_model_unvalidated(
        model,
        y0,
        t_eval.to_vec(),
        integrator_config(request),
        NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
    )?;
    let result = PropagationService::run(req)?;
    unpack_states::<42>(&result.result.states_flat)
}

fn propagate_branch(
    mu: f64,
    y0: [f64; 6],
    t_eval: &[f64],
    reversed_time: bool,
    request: Cr3bpManifoldRequest,
) -> LeibnizResult<TrajectoryStateSamples> {
    let model: Box<dyn PropagationDynamics> = if reversed_time {
        Box::new(TimeReversedCr3bp { mu })
    } else {
        Box::new(Cr3bp::new(mu, None))
    };
    let req = PropagationRequest::from_custom_model_unvalidated(
        model,
        y0.to_vec(),
        t_eval.to_vec(),
        integrator_config(request),
        NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
    )?;
    let result = PropagationService::run(req)?;
    Ok(TrajectoryStateSamples {
        times: result.result.times,
        states: unpack_states::<6>(&result.result.states_flat)?,
    })
}

fn final_monodromy(samples: &[[f64; 42]]) -> LeibnizResult<[f64; 36]> {
    let last = samples.last().ok_or_else(|| {
        LeibnizError::Runtime("variational propagation returned no samples".into())
    })?;
    let mut monodromy = [0.0; 36];
    monodromy.copy_from_slice(&last[..36]);
    Ok(monodromy)
}

fn sample_stm(sample: &[f64; 42]) -> LeibnizResult<[f64; 36]> {
    let mut stm = [0.0; 36];
    stm.copy_from_slice(&sample[..36]);
    Ok(stm)
}

fn physical_state(sample: &[f64; 42]) -> LeibnizResult<[f64; 6]> {
    let mut state = [0.0; 6];
    state.copy_from_slice(&sample[36..42]);
    Ok(state)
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
    Ok(normalize(out))
}

fn mat_vec_mul(matrix: &[f64; 36], vector: &[f64; 6]) -> [f64; 6] {
    let mut out = [0.0; 6];
    for row in 0..6 {
        for col in 0..6 {
            out[row] += matrix[row * 6 + col] * vector[col];
        }
    }
    out
}

fn normalize(mut vector: [f64; 6]) -> [f64; 6] {
    let norm = vector.iter().map(|value| value * value).sum::<f64>().sqrt();
    if norm > 0.0 {
        for value in &mut vector {
            *value /= norm;
        }
    }
    vector
}

fn add_scaled(state: [f64; 6], direction: &[f64; 6], scale: f64) -> [f64; 6] {
    let mut out = state;
    for i in 0..6 {
        out[i] += scale * direction[i];
    }
    out
}

fn unpack_states<const N: usize>(flat: &[f64]) -> LeibnizResult<Vec<[f64; N]>> {
    if flat.len() % N != 0 {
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

#[derive(Debug, Clone)]
struct VariationalPropagationModel {
    inner: Cr3bpVariational,
}

impl DynamicsModel for VariationalPropagationModel {
    fn name(&self) -> &'static str {
        self.inner.name()
    }

    fn dim(&self) -> usize {
        self.inner.dim()
    }

    fn rhs(&self, t: f64, y: &[f64], dy: &mut [f64]) -> LeibnizResult<()> {
        self.inner.rhs(t, y, dy)
    }

    fn context(&self) -> DynamicsContext {
        self.inner.context()
    }
}

impl AccelDiagnosticsProvider for VariationalPropagationModel {}

#[cfg(test)]
mod tests {
    use super::*;

    const MU: f64 = 0.012150585609624;

    #[test]
    fn manifold_generation_runs_for_simple_lyapunov_case() {
        let result = generate_manifold(Cr3bpManifoldRequest {
            mu: MU,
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
    }
}
