use native_core::{
    dynamics::transfers::{MgaTransferSolution, mga::MgaCustomTargetSpec},
    math::numerics::math::norm3,
};
use pyo3::{exceptions::PyValueError, prelude::*, types::PyDict};

use crate::types::dynamics::transfer::{MgaDecisionVector, MgaLeg, MgaSolution, MgaSolutionFlyby};

pub(super) fn parse_custom_target_spec(dict: &Bound<'_, PyDict>) -> PyResult<MgaCustomTargetSpec> {
    let body_id: String = dict
        .get_item("body_id")?
        .map(|value| value.extract())
        .transpose()?
        .unwrap_or_else(|| "custom_target".to_string());
    let epoch: f64 = dict
        .get_item("epoch")?
        .ok_or_else(|| PyValueError::new_err("custom_target missing 'epoch'"))?
        .extract()?;
    let keplerian_vec: Vec<f64> = dict
        .get_item("keplerian")?
        .ok_or_else(|| PyValueError::new_err("custom_target missing 'keplerian'"))?
        .extract()?;
    if keplerian_vec.len() != 6 {
        return Err(PyValueError::new_err(
            "custom_target.keplerian must have exactly 6 elements",
        ));
    }
    let mut keplerian = [0.0_f64; 6];
    for (idx, value) in keplerian_vec.into_iter().enumerate() {
        if !value.is_finite() {
            return Err(PyValueError::new_err(
                "custom_target.keplerian must contain only finite values",
            ));
        }
        keplerian[idx] = value;
    }
    let mu: f64 = dict
        .get_item("mu")?
        .map(|value| value.extract())
        .transpose()?
        .unwrap_or(0.0);
    let radius_km: f64 = dict
        .get_item("radius_km")?
        .map(|value| value.extract())
        .transpose()?
        .unwrap_or(0.0);
    let min_flyby_altitude_km: f64 = dict
        .get_item("min_flyby_altitude_km")?
        .map(|value| value.extract())
        .transpose()?
        .unwrap_or(0.0);

    Ok(MgaCustomTargetSpec {
        body_id: super::transfers::normalize_body_id(&body_id),
        keplerian,
        epoch,
        mu,
        radius_km,
        min_flyby_altitude_km,
    })
}

pub(super) fn build_mga_solution(solution: &MgaTransferSolution) -> MgaSolution {
    let is_mgadsm = matches!(
        solution.trajectory_model,
        native_core::dynamics::transfers::mga::MgaTrajectoryModel::Mgadsm
    );

    let decision = if is_mgadsm {
        MgaDecisionVector {
            t0: solution.decision.t0,
            launch_vinf: solution.decision.launch_vinf,
            launch_dir_u: solution.decision.launch_dir_u,
            launch_dir_v: solution.decision.launch_dir_v,
            tof_days: solution.decision.tof_days.clone(),
            alpha: solution.decision.alpha.clone(),
            periapsis_radius_km: solution.decision.periapsis_radius_km.clone(),
            gamma_rad: solution.decision.gamma_rad.clone(),
        }
    } else {
        MgaDecisionVector {
            t0: solution.decision.t0,
            launch_vinf: None,
            launch_dir_u: None,
            launch_dir_v: None,
            tof_days: solution.decision.tof_days.clone(),
            alpha: None,
            periapsis_radius_km: None,
            gamma_rad: None,
        }
    };

    let legs: Vec<MgaLeg> = solution
        .legs
        .iter()
        .map(|leg| MgaLeg {
            departure_body: leg.departure_body.clone(),
            arrival_body: leg.arrival_body.clone(),
            departure_epoch: leg.departure_epoch,
            arrival_epoch: leg.arrival_epoch,
            dsm_epoch: leg.dsm_epoch,
            alpha: leg.alpha,
            dsm_state_pre: leg
                .dsm_state_pre
                .as_ref()
                .map(|state| state.to_state_vector()),
            dsm_state_post: leg
                .dsm_state_post
                .as_ref()
                .map(|state| state.to_state_vector()),
            dsm_delta_v: leg.dsm_delta_v.map(|delta_v| delta_v.to_vec()),
            tof_days: leg.tof_days,
            revolutions: leg.revolutions,
            path: leg.path.as_str().to_owned(),
            branch: leg.branch.as_str().to_owned(),
            departure_state: leg.departure_state.to_state_vector(),
            arrival_state: leg.arrival_state.to_state_vector(),
            v_inf_dep: leg.v_inf_dep.to_vec(),
            v_inf_arr: leg.v_inf_arr.to_vec(),
            v_inf_dep_mag: norm3(leg.v_inf_dep),
            v_inf_arr_mag: norm3(leg.v_inf_arr),
            dsm_dv: leg.dsm_dv,
            feasible: leg.feasible,
        })
        .collect();

    let flybys: Vec<MgaSolutionFlyby> = solution
        .flybys
        .iter()
        .map(|flyby| MgaSolutionFlyby {
            body: flyby.body_id.clone(),
            body_index: flyby.body_index,
            epoch: flyby.epoch,
            body_state: flyby.body_state.to_state_vector(),
            v_inf_in: flyby.v_inf_in.to_vec(),
            v_inf_out: flyby.v_inf_out.to_vec(),
            v_inf_in_mag: norm3(flyby.v_inf_in),
            v_inf_out_mag: norm3(flyby.v_inf_out),
            periapsis_radius_km: flyby.periapsis_radius_km,
            periapsis_altitude_km: None,
            gamma_rad: flyby.gamma_rad,
            delta_v: flyby.delta_v,
            turning_angle_rad: flyby.turning_angle_rad,
            turning_angle_deg: flyby.turning_angle_rad.to_degrees(),
            eccentricity: flyby.eccentricity,
            semi_major_axis_km: flyby.semi_major_axis_km,
            impact_parameter_km: flyby.impact_parameter_km,
            feasible: flyby.feasible,
        })
        .collect();

    MgaSolution {
        runtime: solution.clone(),
        central_body: Some(solution.central_body.clone()),
        mu_central: Some(solution.mu),
        trajectory_model: solution.trajectory_model.as_str().to_owned(),
        mission_mode: solution.mission_mode.as_str().to_owned(),
        feasible: solution.feasible,
        total_dv: solution.total_dv,
        onboard_dv: solution.onboard_dv,
        departure_dv: solution.departure_dv,
        arrival_dv: solution.arrival_dv,
        total_dsm_dv: solution.total_dsm_dv,
        launch_vinf: solution.launch_vinf,
        c3_departure: solution.c3_departure,
        v_inf_arrival: solution.v_inf_arrival,
        launch_epoch: solution.launch_epoch,
        tof_days: solution.tof_days.clone(),
        total_tof_days: solution.total_tof_days,
        encounter_epochs: Some(solution.encounter_epochs.clone()),
        decision,
        legs,
        flybys,
        departure_state: solution.departure_state.to_state_vector(),
        arrival_state: solution.arrival_state.to_state_vector(),
    }
}

#[cfg(test)]
mod tests {
    use pyo3::{
        Python,
        types::{PyDict, PyDictMethods},
    };

    use super::parse_custom_target_spec;

    #[test]
    fn parse_custom_target_spec_normalizes_body_id() {
        Python::initialize();
        Python::attach(|py| {
            let target = PyDict::new(py);
            target.set_item("body_id", "Custom_Target").unwrap();
            target.set_item("epoch", 1234.5).unwrap();
            target
                .set_item("keplerian", vec![1.0, 0.1, 2.0, 3.0, 4.0, 5.0])
                .unwrap();
            target.set_item("mu", 7.0).unwrap();
            target.set_item("radius_km", 8.0).unwrap();
            target.set_item("min_flyby_altitude_km", 9.0).unwrap();

            let spec = parse_custom_target_spec(&target).expect("custom target should parse");
            assert_eq!(spec.body_id, "custom_target");
            assert_eq!(spec.epoch, 1234.5);
            assert_eq!(spec.keplerian, [1.0, 0.1, 2.0, 3.0, 4.0, 5.0]);
            assert_eq!(spec.mu, 7.0);
            assert_eq!(spec.radius_km, 8.0);
            assert_eq!(spec.min_flyby_altitude_km, 9.0);
        });
    }
}
