use super::{
    bounds::MgaVariableBounds,
    constraints::{MgaConstraintDefinition, validate_constraints_for_mission},
    domain::{MgaMissionMode, MgaOptimizeOptions, MgaTrajectoryModel},
    ephemeris::BodyEphemerisTable,
    family::MgaLambertMode,
    model,
    provider::{ExactStateProvider, SharedStateProvider},
    results::MgaResult,
    sequence::SequenceSpec,
    variables::{MgaVariableLayout, MgaVariables},
};
use crate::{
    runtime::errors::{LeibnizError, LeibnizResult},
    math::optimization::{Bounds, OptimizationProblem},
    runtime::units::AltitudeKm,
};

#[derive(Debug, Clone)]
pub struct MgaCustomTargetSpec {
    pub body_id: String,
    pub keplerian: [f64; 6],
    pub epoch: f64,
    pub mu: f64,
    pub radius_km: f64,
    pub min_flyby_altitude_km: f64,
}

#[derive(Debug, Clone, Copy)]
pub struct MgaTimeToAusConfig {
    pub au_distance: f64,
    pub dv_total_limit: f64,
    pub dv_onboard_limit: f64,
}

#[derive(Debug, Clone)]
pub struct MgaKernelProblem {
    pub trajectory_model: MgaTrajectoryModel,
    pub mission_mode: MgaMissionMode,
    pub sequence: SequenceSpec,
    pub departure_altitude_km: AltitudeKm,
    pub arrival_altitude_km: AltitudeKm,
    pub arrival_eccentricity: f64,
    pub mu_central: f64,
    pub custom_target: Option<MgaCustomTargetSpec>,
    pub time_to_aus: Option<MgaTimeToAusConfig>,
    pub lambert_mode: MgaLambertMode,
}

impl MgaKernelProblem {
    pub fn n_legs(&self) -> usize {
        self.sequence.n_legs()
    }

    pub fn n_flybys(&self) -> usize {
        self.sequence.n_flybys()
    }

    pub fn required_turning_events(&self) -> usize {
        if matches!(self.mission_mode, MgaMissionMode::TimeToAus) {
            self.n_flybys() + 1
        } else {
            self.n_flybys()
        }
    }
}

#[derive(Debug, Clone)]
pub struct MgaEvaluationWorkspace {
    pub body_states: Vec<[f64; 6]>,
    pub dv_breakdown: Vec<f64>,
    pub vrelin_vec: Vec<f64>,
}

impl MgaEvaluationWorkspace {
    pub fn for_problem(problem: &MgaKernelProblem) -> Self {
        let n_bodies = problem.sequence.body_indices.len();
        Self {
            body_states: vec![[0.0; 6]; n_bodies],
            dv_breakdown: vec![0.0; n_bodies],
            vrelin_vec: vec![0.0; problem.sequence.n_flybys()],
        }
    }
}

#[derive(Clone)]
pub struct MgaProblemDefinition {
    pub kernel: MgaKernelProblem,
    pub variable_bounds: MgaVariableBounds,
    pub constraints: MgaConstraintDefinition,
    pub provider: SharedStateProvider,
}

impl MgaProblemDefinition {
    pub fn from_explicit_ephemeris(
        sequence: SequenceSpec,
        options: MgaOptimizeOptions,
        variable_bounds: MgaVariableBounds,
        constraints: MgaConstraintDefinition,
        ephemeris: Vec<BodyEphemerisTable>,
        custom_target: Option<MgaCustomTargetSpec>,
    ) -> LeibnizResult<Self> {
        let mut kernel: MgaKernelProblem = (sequence, options).into();
        kernel.custom_target = custom_target.clone();
        let provider: SharedStateProvider =
            std::sync::Arc::new(ExactStateProvider::new(ephemeris, custom_target));
        Self::new(kernel, variable_bounds, constraints, provider)
    }

    pub fn new(
        kernel: MgaKernelProblem,
        variable_bounds: MgaVariableBounds,
        constraints: MgaConstraintDefinition,
        provider: SharedStateProvider,
    ) -> LeibnizResult<Self> {
        variable_bounds.validate(&kernel.sequence)?;
        validate_constraints_for_mission(&kernel, &constraints)?;
        if matches!(kernel.trajectory_model, MgaTrajectoryModel::Mgadsm) {
            let expected_turning_events = kernel.required_turning_events();
            if variable_bounds.rp.len() != expected_turning_events
                || variable_bounds.gamma.len() != expected_turning_events
            {
                return Err(LeibnizError::validation(format!(
                    "expected {expected_turning_events} periapsis/gamma bounds for mission mode {}, got {} and {}",
                    kernel.mission_mode.as_str(),
                    variable_bounds.rp.len(),
                    variable_bounds.gamma.len(),
                )));
            }
        }
        Ok(Self {
            kernel,
            variable_bounds,
            constraints,
            provider,
        })
    }

    pub fn n_variables(&self) -> usize {
        MgaVariables::n_variables_with_layout(self.variable_layout())
    }

    pub fn variable_layout(&self) -> MgaVariableLayout {
        self.variable_bounds.layout(self.kernel.sequence.n_legs())
    }

    pub fn flat_bounds(&self) -> Vec<Bounds> {
        self.variable_bounds.as_flat_bounds()
    }

    pub fn initial_guess(&self) -> Vec<f64> {
        self.variable_bounds.build_initial_guess()
    }

    pub fn evaluate_flat(&self, x: &[f64]) -> MgaResult {
        let vars = MgaVariables::from_flat_with_layout(x, self.variable_layout());
        let mut workspace = MgaEvaluationWorkspace::for_problem(&self.kernel);
        model::evaluate(
            &vars,
            &self.kernel,
            self.provider.as_ref(),
            &mut workspace,
            Some(self.variable_bounds.launch_vinf.upper),
        )
    }
}

impl OptimizationProblem for MgaProblemDefinition {
    fn dimension(&self) -> usize {
        Self::n_variables(self)
    }

    fn bounds(&self) -> Vec<Bounds> {
        Self::flat_bounds(self)
    }

    fn initial_guess(&self) -> Vec<f64> {
        Self::initial_guess(self)
    }

    fn objective(&self, x: &[f64]) -> f64 {
        let result = Self::evaluate_flat(self, x);
        if result.feasible {
            result.total_dv + self.constraints.penalty_cost(&result)
        } else {
            1.0e8
        }
    }

    fn n_inequality_constraints(&self) -> usize {
        self.constraints.n_inequality_constraints()
    }

    fn inequality_constraints(&self, x: &[f64]) -> Vec<f64> {
        self.constraints.values(&Self::evaluate_flat(self, x))
    }
}

impl From<(SequenceSpec, MgaOptimizeOptions)> for MgaKernelProblem {
    fn from(value: (SequenceSpec, MgaOptimizeOptions)) -> Self {
        let (sequence, options) = value;
        Self {
            trajectory_model: options.trajectory_model,
            mission_mode: options.mission_mode,
            sequence,
            departure_altitude_km: options.departure_altitude_km,
            arrival_altitude_km: options.arrival_altitude_km,
            arrival_eccentricity: options.arrival_eccentricity,
            mu_central: options.mu_central,
            custom_target: None,
            time_to_aus: None,
            lambert_mode: MgaLambertMode::GeometryDerived,
        }
    }
}
