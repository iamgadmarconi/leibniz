use super::{
    bounds::MgaVariableBounds,
    constraints::{MgaConstraintDefinition, validate_constraints_for_mission},
    domain::{MgaMissionMode, MgaOptimizeOptions, MgaTrajectoryModel},
    ephemeris::BodyEphemerisTable,
    family::MgaLambertMode,
    model,
    provider::{SharedStateProvider, create_state_provider},
    results::MgaResult,
    sequence::SequenceSpec,
    variables::{MgaVariableLayout, MgaVariables},
};
use crate::{
    math::optimization::{Bounds, OptimizationProblem},
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        units::AltitudeKm,
    },
};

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
    pub(crate) kernel: MgaKernelProblem,
    pub(crate) variable_bounds: MgaVariableBounds,
    pub(crate) constraints: MgaConstraintDefinition,
    pub(crate) provider: SharedStateProvider,
    variable_layout: MgaVariableLayout,
}

impl MgaProblemDefinition {
    pub fn from_explicit_ephemeris(
        sequence: SequenceSpec,
        options: MgaOptimizeOptions,
        variable_bounds: MgaVariableBounds,
        constraints: MgaConstraintDefinition,
        ephemeris: Vec<BodyEphemerisTable>,
    ) -> LeibnizResult<Self> {
        let kernel: MgaKernelProblem = (sequence, options).into();
        let provider: SharedStateProvider = create_state_provider(ephemeris);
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
        validate_body_gravity_roles(&kernel, provider.as_ref())?;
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
        let variable_layout = variable_bounds.layout(kernel.sequence.n_legs())?;
        Ok(Self {
            kernel,
            variable_bounds,
            constraints,
            provider,
            variable_layout,
        })
    }

    pub fn n_variables(&self) -> usize {
        self.variable_layout.n_variables()
    }

    pub fn kernel(&self) -> &MgaKernelProblem {
        &self.kernel
    }

    pub fn variable_bounds(&self) -> &MgaVariableBounds {
        &self.variable_bounds
    }

    pub fn constraints(&self) -> &MgaConstraintDefinition {
        &self.constraints
    }

    pub fn provider(&self) -> &SharedStateProvider {
        &self.provider
    }

    pub fn variable_layout(&self) -> MgaVariableLayout {
        self.variable_layout
    }

    pub fn flat_bounds(&self) -> Vec<Bounds> {
        self.variable_bounds.as_flat_bounds(self.variable_layout)
    }

    pub fn initial_guess(&self) -> Vec<f64> {
        self.variable_bounds
            .build_initial_guess(self.variable_layout)
    }

    pub fn evaluate_flat(&self, x: &[f64]) -> LeibnizResult<MgaResult> {
        let vars = MgaVariables::from_flat_with_layout(x, self.variable_layout())?;
        let bounds = self.flat_bounds();
        if let Some((index, value)) =
            x.iter().copied().enumerate().find(|(index, value)| {
                *value < bounds[*index].lower || *value > bounds[*index].upper
            })
        {
            return Err(LeibnizError::validation(format!(
                "MGA decision {index}={value} lies outside [{}, {}]",
                bounds[index].lower, bounds[index].upper
            )));
        }
        let mut workspace = MgaEvaluationWorkspace::for_problem(&self.kernel);
        Ok(model::evaluate(
            &vars,
            &self.kernel,
            self.provider.as_ref(),
            &mut workspace,
            Some(self.variable_bounds.launch_vinf.upper),
        ))
    }
}

fn validate_body_gravity_roles(
    kernel: &MgaKernelProblem,
    provider: &dyn super::provider::MgaStateProvider,
) -> LeibnizResult<()> {
    let last_position = kernel
        .sequence
        .body_indices
        .len()
        .checked_sub(1)
        .ok_or_else(|| {
            LeibnizError::validation("MGA sequence must contain a departure and arrival body")
        })?;
    for (position, body_index) in kernel.sequence.body_indices.iter().copied().enumerate() {
        let body = provider.body(body_index)?;
        let role = if position == 0 {
            "departure"
        } else if position < last_position {
            "flyby"
        } else {
            "arrival"
        };
        let arrival_uses_gravity = matches!(
            kernel.mission_mode,
            MgaMissionMode::OrbitInsertion
                | MgaMissionMode::TotalDvOrbitInsertion
                | MgaMissionMode::TimeToAus
        );
        let requires_positive_mu =
            position == 0 || position < last_position || arrival_uses_gravity;
        if requires_positive_mu && (!body.mu().is_finite() || body.mu() <= 0.0) {
            return Err(LeibnizError::validation(format!(
                "MGA {role} body '{}' requires a finite positive gravitational parameter",
                body.body_id()
            )));
        }
    }
    Ok(())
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
        let Ok(result) = Self::evaluate_flat(self, x) else {
            return f64::INFINITY;
        };
        if result.is_feasible() {
            let objective = result.total_delta_v() + self.constraints.penalty_cost(&result);
            if objective.is_finite() {
                objective
            } else {
                f64::INFINITY
            }
        } else {
            1.0e8
        }
    }

    fn n_inequality_constraints(&self) -> usize {
        self.constraints.n_inequality_constraints()
    }

    fn inequality_constraints(&self, x: &[f64]) -> Vec<f64> {
        match Self::evaluate_flat(self, x) {
            Ok(result) => self.constraints.values(&result),
            Err(_) => vec![f64::INFINITY; self.n_inequality_constraints()],
        }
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
            time_to_aus: None,
            lambert_mode: MgaLambertMode::GeometryDerived,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::environment::bodies::BodyRegistryKey;

    fn body(id: &str, mu: f64) -> BodyEphemerisTable {
        BodyEphemerisTable::new(
            BodyRegistryKey::new(id).expect("test body key should validate"),
            mu,
            1.0,
            0.0,
            vec![0.0, 1.0],
            vec![0.0; 6],
            vec![0.0; 6],
        )
        .expect("test ephemeris should validate")
    }

    fn problem(
        bodies: Vec<BodyEphemerisTable>,
        mission_mode: MgaMissionMode,
    ) -> LeibnizResult<MgaProblemDefinition> {
        let sequence = SequenceSpec {
            body_indices: (0..bodies.len()).collect(),
        };
        let bounds = MgaVariableBounds::for_sequence(
            MgaTrajectoryModel::Mga,
            &sequence,
            &bodies,
            [0.0, 0.0],
            [0.0, 10.0],
            [0.0, 1.0],
            [0.0, 1.0],
            [0.1, 1.0],
            None,
            None,
            None,
            None,
        )?;
        MgaProblemDefinition::from_explicit_ephemeris(
            sequence,
            MgaOptimizeOptions {
                trajectory_model: MgaTrajectoryModel::Mga,
                mission_mode,
                ..MgaOptimizeOptions::default()
            },
            bounds,
            MgaConstraintDefinition::default(),
            bodies,
        )
    }

    #[test]
    fn zero_mu_terminal_is_valid_for_rendezvous_and_asteroid_modes() {
        let rendezvous = problem(
            vec![body("earth", 398_600.0), body("target", 0.0)],
            MgaMissionMode::Rendezvous,
        );
        let asteroid = problem(
            vec![body("earth", 398_600.0), body("ast_1", 0.0)],
            MgaMissionMode::AsteroidTarget,
        );

        assert!(rendezvous.is_ok() && asteroid.is_ok());
    }

    #[test]
    fn zero_mu_is_rejected_for_departure_flyby_and_insertion_roles() {
        let departure = problem(
            vec![body("earth", 0.0), body("target", 1.0)],
            MgaMissionMode::Rendezvous,
        );
        let flyby = problem(
            vec![
                body("earth", 398_600.0),
                body("flyby", 0.0),
                body("target", 1.0),
            ],
            MgaMissionMode::Rendezvous,
        );
        let insertion = problem(
            vec![body("earth", 398_600.0), body("target", 0.0)],
            MgaMissionMode::OrbitInsertion,
        );

        assert!(departure.is_err() && flyby.is_err() && insertion.is_err());
    }
}
