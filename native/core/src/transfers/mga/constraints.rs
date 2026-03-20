use crate::errors::{LeibnizError, LeibnizResult};

use super::domain::{MgaMissionMode, MgaTrajectoryModel};
use super::problem::MgaKernelProblem;
use super::results::MgaResult;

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

    pub fn penalty_cost(&self, result: &MgaResult) -> f64 {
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
            let total_tof = result.decision.tof.iter().map(|v| v.raw()).sum::<f64>();
            if tof_lo.is_finite() && total_tof < tof_lo {
                cost += 1000.0 * (tof_lo - total_tof);
            }
            if tof_hi.is_finite() && total_tof > tof_hi {
                cost += 1000.0 * (total_tof - tof_hi);
            }
        }
        cost
    }

    pub fn values(&self, result: &MgaResult) -> Vec<f64> {
        let mut constraints = Vec::with_capacity(self.n_inequality_constraints());
        if let Some(c3_max) = self.max_c3 {
            constraints.push(result.c3_departure - c3_max);
        }
        if let Some(vinf_max) = self.max_arrival_vinf {
            constraints.push(result.v_inf_arrival - vinf_max);
        }
        if let Some([tof_lo, tof_hi]) = self.total_tof_bounds {
            let total_tof = result.decision.tof.iter().map(|v| v.raw()).sum::<f64>();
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

pub(crate) fn validate_constraints_for_mission(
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
