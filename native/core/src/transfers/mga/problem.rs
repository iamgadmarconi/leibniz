use std::f64::consts::PI;
use std::sync::Arc;

use crate::errors::{LeibnizError, LeibnizResult};
use crate::optimization::{Bounds, OptimizationProblem};

use super::model;
use super::types::{
    BodyEphemerisTable, LambertFamily, MgaDsmResult, MgaDsmVariables, MgaMissionMode,
    MgaOptimizeOptions, MgaTrajectoryModel, MgaVariableLayout, SequenceSpec,
};

#[derive(Debug, Clone)]
pub struct MgaCustomTargetSpec {
    pub body_id: String,
    pub keplerian: [f64; 6],
    pub epoch_et: f64,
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
pub enum MgaLambertMode {
    Reference,
    AssignedFamilies(Vec<LambertFamily>),
}

impl Default for MgaLambertMode {
    fn default() -> Self {
        Self::Reference
    }
}

#[derive(Debug, Clone)]
pub struct MgaKernelProblem {
    pub trajectory_model: MgaTrajectoryModel,
    pub mission_mode: MgaMissionMode,
    pub sequence: SequenceSpec,
    pub departure_altitude_km: f64,
    pub arrival_altitude_km: f64,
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
            dv_breakdown: vec![0.0; problem.sequence.body_indices.len()],
            vrelin_vec: vec![0.0; problem.sequence.n_flybys()],
        }
    }
}

pub trait MgaStateProvider: Send + Sync {
    fn body(&self, idx: usize) -> LeibnizResult<&BodyEphemerisTable>;
    fn state_at(&self, idx: usize, et: f64) -> LeibnizResult<[f64; 6]>;
}

#[derive(Debug, Clone)]
pub struct TableStateProvider {
    pub bodies: Vec<BodyEphemerisTable>,
}

impl TableStateProvider {
    pub fn new(bodies: Vec<BodyEphemerisTable>) -> Self {
        Self { bodies }
    }
}

impl MgaStateProvider for TableStateProvider {
    fn body(&self, idx: usize) -> LeibnizResult<&BodyEphemerisTable> {
        self.bodies
            .get(idx)
            .ok_or_else(|| LeibnizError::validation(format!("body index {idx} is out of range")))
    }

    fn state_at(&self, idx: usize, et: f64) -> LeibnizResult<[f64; 6]> {
        Ok(self.body(idx)?.state_at(et))
    }
}

#[derive(Debug, Clone)]
pub struct MgadsmVariableBounds {
    pub trajectory_model: MgaTrajectoryModel,
    pub t0: Bounds,
    pub launch_vinf: Bounds,
    pub launch_dir_u: Bounds,
    pub launch_dir_v: Bounds,
    pub tof: Vec<Bounds>,
    pub alpha: Vec<Bounds>,
    pub rp: Vec<Bounds>,
    pub gamma: Vec<Bounds>,
}

impl MgadsmVariableBounds {
    pub fn for_sequence(
        trajectory_model: MgaTrajectoryModel,
        sequence: &SequenceSpec,
        ephemeris: &[BodyEphemerisTable],
        t0_bounds: [f64; 2],
        launch_vinf_bounds: [f64; 2],
        launch_dir_u_bounds: [f64; 2],
        launch_dir_v_bounds: [f64; 2],
        tof_bounds: [f64; 2],
        tof_bounds_per_leg: Option<&[[f64; 2]]>,
        alpha_bounds_per_leg: Option<&[[f64; 2]]>,
        rp_bounds_per_flyby: Option<&[[f64; 2]]>,
        gamma_bounds_per_flyby: Option<&[[f64; 2]]>,
    ) -> LeibnizResult<Self> {
        let n_legs = sequence.n_legs();
        let n_flybys = sequence.n_flybys();

        let tof = match tof_bounds_per_leg {
            Some(bounds) => bounds
                .iter()
                .copied()
                .map(pair_to_bounds)
                .collect::<LeibnizResult<Vec<_>>>()?,
            None => vec![pair_to_bounds(tof_bounds)?; n_legs],
        };
        let alpha = if matches!(trajectory_model, MgaTrajectoryModel::Mgadsm) {
            match alpha_bounds_per_leg {
                Some(bounds) => bounds
                    .iter()
                    .copied()
                    .map(pair_to_bounds)
                    .collect::<LeibnizResult<Vec<_>>>()?,
                None => vec![Bounds::new(0.01, 0.99); n_legs],
            }
        } else {
            vec![]
        };
        let rp = if matches!(trajectory_model, MgaTrajectoryModel::Mgadsm) {
            match rp_bounds_per_flyby {
                Some(bounds) => bounds
                    .iter()
                    .copied()
                    .map(pair_to_bounds)
                    .collect::<LeibnizResult<Vec<_>>>()?,
                None => {
                    let mut out = Vec::with_capacity(n_flybys);
                    for i in 0..n_flybys {
                        let flyby_body_idx = sequence.body_indices[i + 1];
                        let body = ephemeris.get(flyby_body_idx).ok_or_else(|| {
                            LeibnizError::validation(format!(
                                "flyby body index {} is out of ephemeris range",
                                flyby_body_idx
                            ))
                        })?;
                        let r_p_min = body.radius_km + body.min_flyby_altitude_km;
                        let r_p_max = body.radius_km * 100.0;
                        out.push(Bounds::new(r_p_min, r_p_max));
                    }
                    out
                }
            }
        } else {
            vec![]
        };
        let gamma = if matches!(trajectory_model, MgaTrajectoryModel::Mgadsm) {
            match gamma_bounds_per_flyby {
                Some(bounds) => bounds
                    .iter()
                    .copied()
                    .map(pair_to_bounds)
                    .collect::<LeibnizResult<Vec<_>>>()?,
                None => vec![Bounds::new(-PI, PI); n_flybys],
            }
        } else {
            vec![]
        };

        let out = Self {
            trajectory_model,
            t0: pair_to_bounds(t0_bounds)?,
            launch_vinf: pair_to_bounds(launch_vinf_bounds)?,
            launch_dir_u: pair_to_bounds(launch_dir_u_bounds)?,
            launch_dir_v: pair_to_bounds(launch_dir_v_bounds)?,
            tof,
            alpha,
            rp,
            gamma,
        };
        out.validate(sequence)?;
        Ok(out)
    }

    pub fn validate(&self, sequence: &SequenceSpec) -> LeibnizResult<()> {
        let n_legs = sequence.n_legs();
        if self.tof.len() != n_legs {
            return Err(LeibnizError::validation(format!(
                "expected {n_legs} per-leg TOF bounds, got {}",
                self.tof.len()
            )));
        }
        if matches!(self.trajectory_model, MgaTrajectoryModel::Mgadsm) && self.alpha.len() != n_legs
        {
            return Err(LeibnizError::validation(format!(
                "expected {n_legs} per-leg alpha bounds, got {}",
                self.alpha.len()
            )));
        }
        if self.rp.len() != self.gamma.len() {
            return Err(LeibnizError::validation(format!(
                "periapsis/gamma bound counts must match, got {} and {}",
                self.rp.len(),
                self.gamma.len()
            )));
        }

        validate_bounds("launch epoch", self.t0)?;
        validate_bounds("launch v-infinity", self.launch_vinf)?;
        validate_bounds("launch_dir_u", self.launch_dir_u)?;
        validate_bounds("launch_dir_v", self.launch_dir_v)?;
        validate_bound_list("tof", &self.tof)?;
        if matches!(self.trajectory_model, MgaTrajectoryModel::Mgadsm) {
            validate_bound_list("alpha", &self.alpha)?;
            validate_bound_list("periapsis radius", &self.rp)?;
            validate_bound_list("gamma", &self.gamma)?;
        }
        Ok(())
    }

    pub fn as_flat_bounds(&self) -> Vec<Bounds> {
        let layout = self.layout(self.tof.len());
        let mut bounds = Vec::with_capacity(layout.n_variables());
        bounds.push(self.t0);
        if layout.includes_launch() {
            bounds.push(self.launch_vinf);
            bounds.push(self.launch_dir_u);
            bounds.push(self.launch_dir_v);
        }
        bounds.extend(self.tof.iter().copied());
        if layout.includes_alpha() {
            bounds.extend(self.alpha.iter().copied());
        }
        bounds.extend(self.rp.iter().copied());
        bounds.extend(self.gamma.iter().copied());
        bounds
    }

    pub fn build_initial_guess(&self) -> Vec<f64> {
        let layout = self.layout(self.tof.len());
        let mut x0 = Vec::with_capacity(layout.n_variables());
        x0.push(midpoint(self.t0));
        if layout.includes_launch() {
            x0.push(midpoint(self.launch_vinf));
            x0.push(midpoint(self.launch_dir_u));
            x0.push(midpoint(self.launch_dir_v));
        }
        x0.extend(self.tof.iter().copied().map(midpoint));
        if layout.includes_alpha() {
            x0.extend(self.alpha.iter().copied().map(midpoint));
        }
        x0.extend(self.rp.iter().copied().map(midpoint));
        x0.extend(self.gamma.iter().copied().map(midpoint));
        x0
    }

    pub fn layout(&self, n_legs: usize) -> MgaVariableLayout {
        MgaVariableLayout::new(self.trajectory_model, n_legs, self.rp.len(), self.gamma.len())
    }
}

#[derive(Debug, Clone, Default)]
pub struct MgaConstraintDefinition {
    pub total_tof_bounds: Option<[f64; 2]>,
    pub max_c3: Option<f64>,
    pub max_arrival_vinf: Option<f64>,
}

impl MgaConstraintDefinition {
    pub fn n_inequality_constraints(&self) -> usize {
        let mut n = 0;
        if self.max_c3.is_some() {
            n += 1;
        }
        if self.max_arrival_vinf.is_some() {
            n += 1;
        }
        if let Some([lo, hi]) = self.total_tof_bounds {
            if lo.is_finite() {
                n += 1;
            }
            if hi.is_finite() {
                n += 1;
            }
        }
        n
    }

    pub fn penalty_cost(&self, result: &MgaDsmResult) -> f64 {
        let mut cost = 0.0;
        if let Some(c3_max) = self.max_c3 {
            if result.c3_departure > c3_max {
                cost += 1000.0 * (result.c3_departure - c3_max);
            }
        }
        if let Some(vinf_max) = self.max_arrival_vinf {
            if result.v_inf_arrival > vinf_max {
                cost += 1000.0 * (result.v_inf_arrival - vinf_max);
            }
        }
        if let Some([tof_lo, tof_hi]) = self.total_tof_bounds {
            let total_tof = result.decision.tof.iter().sum::<f64>();
            if tof_lo.is_finite() && total_tof < tof_lo {
                cost += 1000.0 * (tof_lo - total_tof);
            }
            if tof_hi.is_finite() && total_tof > tof_hi {
                cost += 1000.0 * (total_tof - tof_hi);
            }
        }
        cost
    }

    pub fn values(&self, result: &MgaDsmResult) -> Vec<f64> {
        let mut constraints = Vec::with_capacity(self.n_inequality_constraints());
        if let Some(c3_max) = self.max_c3 {
            constraints.push(result.c3_departure - c3_max);
        }
        if let Some(vinf_max) = self.max_arrival_vinf {
            constraints.push(result.v_inf_arrival - vinf_max);
        }
        if let Some([tof_lo, tof_hi]) = self.total_tof_bounds {
            let total_tof = result.decision.tof.iter().sum::<f64>();
            if tof_lo.is_finite() {
                constraints.push(tof_lo - total_tof);
            }
            if tof_hi.is_finite() {
                constraints.push(total_tof - tof_hi);
            }
        }
        constraints
    }
}

#[derive(Clone)]
pub struct MgaProblemDefinition {
    pub kernel: MgaKernelProblem,
    pub variable_bounds: MgadsmVariableBounds,
    pub constraints: MgaConstraintDefinition,
    pub provider: SharedStateProvider,
}

impl MgaProblemDefinition {
    pub fn new(
        kernel: MgaKernelProblem,
        variable_bounds: MgadsmVariableBounds,
        constraints: MgaConstraintDefinition,
        provider: SharedStateProvider,
    ) -> LeibnizResult<Self> {
        variable_bounds.validate(&kernel.sequence)?;
        validate_constraints_for_mission(&kernel, &constraints)?;
        if matches!(kernel.trajectory_model, MgaTrajectoryModel::Mgadsm) {
            let expected_turning_events = if matches!(kernel.mission_mode, MgaMissionMode::TimeToAus)
            {
                kernel.sequence.n_flybys() + 1
            } else {
                kernel.sequence.n_flybys()
            };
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
        MgaDsmVariables::n_variables_with_layout(self.variable_layout())
    }

    pub fn variable_layout(&self) -> MgaVariableLayout {
        self.variable_bounds.layout(
            self.kernel.sequence.n_legs(),
        )
    }

    pub fn flat_bounds(&self) -> Vec<Bounds> {
        self.variable_bounds.as_flat_bounds()
    }

    pub fn initial_guess(&self) -> Vec<f64> {
        self.variable_bounds.build_initial_guess()
    }

    pub fn evaluate_flat(&self, x: &[f64]) -> MgaDsmResult {
        let vars = MgaDsmVariables::from_flat_with_layout(x, self.variable_layout());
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
        MgaProblemDefinition::n_variables(self)
    }

    fn bounds(&self) -> Vec<Bounds> {
        MgaProblemDefinition::flat_bounds(self)
    }

    fn initial_guess(&self) -> Vec<f64> {
        MgaProblemDefinition::initial_guess(self)
    }

    fn objective(&self, x: &[f64]) -> f64 {
        let result = MgaProblemDefinition::evaluate_flat(self, x);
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
        self.constraints
            .values(&MgaProblemDefinition::evaluate_flat(self, x))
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
            lambert_mode: MgaLambertMode::Reference,
        }
    }
}

pub type SharedStateProvider = Arc<dyn MgaStateProvider>;

fn validate_bounds(label: &str, bounds: Bounds) -> LeibnizResult<()> {
    if !bounds.lower.is_finite() || !bounds.upper.is_finite() {
        return Err(LeibnizError::validation(format!(
            "{label} bounds must be finite"
        )));
    }
    if bounds.lower > bounds.upper {
        return Err(LeibnizError::validation(format!(
            "{label} lower bound exceeds upper bound"
        )));
    }
    Ok(())
}

fn validate_bound_list(label: &str, bounds: &[Bounds]) -> LeibnizResult<()> {
    for (idx, bound) in bounds.iter().copied().enumerate() {
        validate_bounds(&format!("{label}[{idx}]"), bound)?;
    }
    Ok(())
}

fn pair_to_bounds(pair: [f64; 2]) -> LeibnizResult<Bounds> {
    let bounds = Bounds::new(pair[0], pair[1]);
    validate_bounds("bound pair", bounds)?;
    Ok(bounds)
}

fn midpoint(bounds: Bounds) -> f64 {
    (bounds.lower + bounds.upper) * 0.5
}

fn validate_constraints_for_mission(
    kernel: &MgaKernelProblem,
    constraints: &MgaConstraintDefinition,
) -> LeibnizResult<()> {
    if matches!(kernel.trajectory_model, MgaTrajectoryModel::Mga)
        && matches!(kernel.mission_mode, MgaMissionMode::TimeToAus)
    {
        return Err(LeibnizError::validation(
            "plain MGA does not support time2AUs mission mode",
        ));
    }
    if matches!(kernel.mission_mode, MgaMissionMode::TimeToAus) {
        if kernel.time_to_aus.is_none() {
            return Err(LeibnizError::validation(
                "time_to_aus configuration is required for time2AUs mission mode",
            ));
        }
        if kernel.sequence.n_flybys() == 0 {
            return Err(LeibnizError::validation(
                "time2AUs mission mode requires at least one flyby body",
            ));
        }
        if kernel.sequence.body_indices.len() < 2 {
            return Err(LeibnizError::validation(
                "time2AUs mission mode requires a valid sequence",
            ));
        }
        if kernel.sequence.n_legs() < 2 {
            return Err(LeibnizError::validation(
                "time2AUs mission mode requires at least two trajectory legs",
            ));
        }
    }
    if constraints.total_tof_bounds.is_some_and(|bounds| {
        bounds[0].is_finite() && bounds[1].is_finite() && bounds[0] > bounds[1]
    }) {
        return Err(LeibnizError::validation(
            "total TOF lower bound exceeds upper bound",
        ));
    }
    Ok(())
}
