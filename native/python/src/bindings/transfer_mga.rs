use native_core::{
    numerics::math::norm3,
    transfers::mga::{MgaCustomTargetSpec, MgaResult},
};
use pyo3::{exceptions::PyValueError, prelude::*, types::PyDict};

use crate::types::transfer::{MgaDecisionVector, MgaLeg, MgaSolution, MgaSolutionFlyby};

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

pub(super) fn build_mga_solution(
    result: &MgaResult,
    sequence_body_ids: &[String],
    feasible: bool,
    central_body: Option<&str>,
    mu_central: Option<f64>,
) -> MgaSolution {
    let is_mgadsm = matches!(
        result.trajectory_model,
        native_core::transfers::mga::MgaTrajectoryModel::Mgadsm
    );

    let tof_days: Vec<f64> = result
        .decision
        .tof
        .iter()
        .map(|tof| tof.raw() / 86_400.0)
        .collect();
    let total_tof_days = tof_days.iter().sum::<f64>();

    let decision = if is_mgadsm {
        MgaDecisionVector {
            t0: Some(result.decision.t0.raw()),
            launch_vinf: Some(result.decision.launch_vinf.raw()),
            launch_dir_u: Some(result.decision.launch_dir_u),
            launch_dir_v: Some(result.decision.launch_dir_v),
            tof_days: tof_days.clone(),
            alpha: Some(result.decision.alpha.clone()),
            periapsis_radius_km: Some(result.decision.rp.iter().map(|v| v.raw()).collect()),
            gamma_rad: Some(result.decision.gamma.clone()),
        }
    } else {
        MgaDecisionVector {
            t0: Some(result.decision.t0.raw()),
            launch_vinf: None,
            launch_dir_u: None,
            launch_dir_v: None,
            tof_days: tof_days.clone(),
            alpha: None,
            periapsis_radius_km: None,
            gamma_rad: None,
        }
    };

    let legs: Vec<MgaLeg> = result
        .legs
        .iter()
        .enumerate()
        .map(|(idx, leg)| {
            let (dsm_epoch, alpha, dsm_state_pre, dsm_state_post, dsm_delta_v) = if is_mgadsm {
                (
                    Some(leg.dsm_epoch),
                    Some(leg.alpha),
                    Some(leg.dsm_state_pre.to_vec()),
                    Some(leg.dsm_state_post.to_vec()),
                    Some(leg.dsm_delta_v.to_vec()),
                )
            } else {
                (None, None, None, None, None)
            };
            MgaLeg {
                departure_body: sequence_body_ids.get(idx).cloned().unwrap_or_default(),
                arrival_body: sequence_body_ids.get(idx + 1).cloned().unwrap_or_default(),
                departure_epoch: leg.departure_epoch,
                arrival_epoch: leg.arrival_epoch,
                dsm_epoch,
                alpha,
                dsm_state_pre,
                dsm_state_post,
                dsm_delta_v,
                tof_days: leg.tof_seconds / 86_400.0,
                revolutions: leg.family.revolutions,
                path: leg.family.path.as_str().to_owned(),
                branch: leg.family.branch.as_str().to_owned(),
                departure_state: leg.departure_state.to_vec(),
                arrival_state: leg.arrival_state.to_vec(),
                v_inf_dep: leg.v_inf_dep.to_vec(),
                v_inf_arr: leg.v_inf_arr.to_vec(),
                v_inf_dep_mag: norm3(leg.v_inf_dep),
                v_inf_arr_mag: norm3(leg.v_inf_arr),
                dsm_dv: leg.dsm_dv_mag,
                feasible: leg.feasible,
            }
        })
        .collect();

    let flybys: Vec<MgaSolutionFlyby> = result
        .flybys
        .iter()
        .enumerate()
        .map(|(idx, flyby)| {
            let body_id = sequence_body_ids.get(idx + 1).cloned().unwrap_or_default();
            let gamma_rad = if is_mgadsm { Some(flyby.gamma) } else { None };
            MgaSolutionFlyby {
                body: body_id,
                body_index: flyby.body_index,
                epoch: flyby.epoch,
                body_state: flyby.body_state.to_vec(),
                v_inf_in: flyby.v_inf_in.to_vec(),
                v_inf_out: flyby.v_inf_out.to_vec(),
                v_inf_in_mag: norm3(flyby.v_inf_in),
                v_inf_out_mag: norm3(flyby.v_inf_out),
                periapsis_radius_km: flyby.periapsis_radius,
                periapsis_altitude_km: None,
                gamma_rad,
                delta_v: flyby.delta_v,
                turning_angle_rad: flyby.turning_angle,
                turning_angle_deg: flyby.turning_angle.to_degrees(),
                eccentricity: flyby.eccentricity,
                semi_major_axis_km: flyby.semi_major_axis,
                impact_parameter_km: flyby.impact_parameter,
                feasible: flyby.feasible,
            }
        })
        .collect();

    MgaSolution {
        central_body: central_body.map(ToOwned::to_owned),
        mu_central,
        trajectory_model: match result.trajectory_model {
            native_core::transfers::mga::MgaTrajectoryModel::Mgadsm => "mgadsm".to_owned(),
            native_core::transfers::mga::MgaTrajectoryModel::Mga => "mga".to_owned(),
        },
        mission_mode: result.mission_mode.as_str().to_owned(),
        feasible,
        total_dv: result.total_dv,
        onboard_dv: result.onboard_dv,
        departure_dv: result.departure_dv,
        arrival_dv: result.arrival_dv,
        total_dsm_dv: result.total_dsm_dv,
        launch_vinf: result.launch_vinf,
        c3_departure: result.c3_departure,
        v_inf_arrival: result.v_inf_arrival,
        launch_epoch: result.t0,
        tof_days,
        total_tof_days,
        encounter_epochs: Some(result.encounter_epochs.clone()),
        decision,
        legs,
        flybys,
        departure_state: result.departure_state.to_vec(),
        arrival_state: result.arrival_state.to_vec(),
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
