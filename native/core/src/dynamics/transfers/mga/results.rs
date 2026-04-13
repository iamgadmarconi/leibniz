use super::{
    domain::{MgaMissionMode, MgaTrajectoryModel},
    family::LambertFamily,
    variables::MgaVariables,
};

/// Result of a single leg in the patched-conic MGA event chain.
#[derive(Debug, Clone)]
pub struct MgaLegResult {
    pub departure_epoch: f64,
    pub arrival_epoch: f64,
    pub dsm_epoch: f64,
    pub tof_seconds: f64,
    pub alpha: f64,
    pub family: LambertFamily,
    pub departure_state: [f64; 6],
    pub dsm_state_pre: [f64; 6],
    pub dsm_state_post: [f64; 6],
    pub arrival_state: [f64; 6],
    pub v_inf_dep: [f64; 3],
    pub v_inf_arr: [f64; 3],
    pub dsm_delta_v: [f64; 3],
    pub dsm_dv_mag: f64,
    pub feasible: bool,
}

/// Result of a flyby patch between adjacent legs.
#[derive(Debug, Clone)]
pub struct MgaFlybyResult {
    pub epoch: f64,
    pub body_index: usize,
    pub body_state: [f64; 6],
    pub v_inf_in: [f64; 3],
    pub v_inf_out: [f64; 3],
    pub periapsis_radius: f64,
    pub gamma: f64,
    pub delta_v: f64,
    pub turning_angle: f64,
    pub eccentricity: f64,
    pub semi_major_axis: f64,
    pub impact_parameter: f64,
    pub feasible: bool,
}

/// Result of evaluating a full MGA-family trajectory.
#[derive(Debug, Clone)]
pub struct MgaResult {
    pub trajectory_model: MgaTrajectoryModel,
    pub total_dv: f64,
    pub onboard_dv: f64,
    pub departure_dv: f64,
    pub arrival_dv: f64,
    pub total_dsm_dv: f64,
    pub total_flyby_dv: f64,
    pub launch_vinf: f64,
    pub c3_departure: f64,
    pub v_inf_arrival: f64,
    pub mission_mode: MgaMissionMode,
    pub legs: Vec<MgaLegResult>,
    pub flybys: Vec<MgaFlybyResult>,
    pub feasible: bool,
    pub t0: f64,
    pub encounter_epochs: Vec<f64>,
    pub departure_state: [f64; 6],
    pub arrival_state: [f64; 6],
    pub dv_breakdown: Vec<f64>,
    pub vrelin_vec: Vec<f64>,
    pub decision: MgaVariables,
}

impl MgaResult {
    /// Total delta-v for the trajectory (km/s).
    ///
    /// Returns the pre-computed `total_dv` field, which is the aggregate
    /// of all leg DSMs, flyby assists, and departure/arrival maneuvers.
    pub fn total_delta_v(&self) -> f64 {
        self.total_dv
    }

    /// Whether the entire trajectory is feasible.
    ///
    /// Returns the pre-computed `feasible` field, which is the conjunction
    /// of all leg and flyby feasibility checks at construction time.
    pub fn is_feasible(&self) -> bool {
        self.feasible
    }
}
