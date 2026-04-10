use native_core::{
    numerics::math::norm3,
    transfers::mga::{BodyEphemerisTable, MgaCustomTargetSpec, MgaResult, SequenceSpec},
};
use pyo3::{
    exceptions::PyValueError,
    prelude::*,
    types::{PyDict, PyList},
};

use crate::{
    bindings::body_ephemeris::py_dict_to_body_ephemeris_table,
    types::transfer::{MgaDecisionVector, MgaLeg, MgaSolution, MgaSolutionFlyby},
};

pub(super) fn parse_ephemeris_tables(
    py_list: &Bound<'_, PyList>,
) -> PyResult<Vec<BodyEphemerisTable>> {
    let mut tables = Vec::with_capacity(py_list.len());
    for item in py_list.iter() {
        let d: &Bound<'_, PyDict> = item.cast()?;
        tables.push(py_dict_to_body_ephemeris_table(d)?);
    }
    Ok(tables)
}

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

pub(super) fn sequence_from_names(
    sequence: Vec<String>,
    ephemeris: &[BodyEphemerisTable],
    custom_target_body_id: Option<&str>,
) -> PyResult<(SequenceSpec, Vec<String>)> {
    let normalized: Vec<String> = sequence
        .into_iter()
        .map(|body| super::transfers::normalize_body_id(&body))
        .collect();
    if normalized.len() < 2 {
        return Err(PyValueError::new_err(
            "sequence must have at least 2 bodies",
        ));
    }

    let mut index_by_body = std::collections::HashMap::with_capacity(ephemeris.len() + 1);
    for (idx, table) in ephemeris.iter().enumerate() {
        index_by_body.insert(super::transfers::normalize_body_id(&table.body_id), idx);
    }
    if let Some(custom_target_body_id) = custom_target_body_id {
        index_by_body.insert(
            super::transfers::normalize_body_id(custom_target_body_id),
            ephemeris.len(),
        );
        index_by_body.insert("custom_target".to_string(), ephemeris.len());
    }

    let mut body_indices = Vec::with_capacity(normalized.len());
    for body in &normalized {
        let idx = index_by_body.get(body).copied().ok_or_else(|| {
            PyValueError::new_err(format!(
                "sequence body '{body}' missing from ephemeris tables"
            ))
        })?;
        body_indices.push(idx);
    }

    Ok((SequenceSpec { body_indices }, normalized))
}

pub(super) fn sequence_from_indices(
    body_indices: Vec<usize>,
    ephemeris: &[BodyEphemerisTable],
    custom_target_body_id: Option<&str>,
) -> PyResult<(SequenceSpec, Vec<String>)> {
    if body_indices.len() < 2 {
        return Err(PyValueError::new_err(
            "sequence must have at least 2 bodies",
        ));
    }

    let mut body_ids = Vec::with_capacity(body_indices.len());
    for &idx in &body_indices {
        if let Some(table) = ephemeris.get(idx) {
            body_ids.push(super::transfers::normalize_body_id(&table.body_id));
            continue;
        }
        if idx == ephemeris.len() && custom_target_body_id.is_some() {
            body_ids.push(
                custom_target_body_id
                    .map(super::transfers::normalize_body_id)
                    .unwrap_or_else(|| "custom_target".to_string()),
            );
            continue;
        }
        return Err(PyValueError::new_err(format!(
            "sequence body index {idx} is out of range"
        )));
    }

    Ok((SequenceSpec { body_indices }, body_ids))
}

pub(super) fn build_mga_solution(
    result: &MgaResult,
    sequence_body_ids: &[String],
    ephemeris: &[BodyEphemerisTable],
    feasible: bool,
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
            let fallback_body = ephemeris
                .get(flyby.body_index)
                .map(|body| super::transfers::normalize_body_id(&body.body_id))
                .unwrap_or_default();
            let body_id = sequence_body_ids
                .get(idx + 1)
                .cloned()
                .unwrap_or(fallback_body);
            let periapsis_altitude = ephemeris
                .get(flyby.body_index)
                .map(|body| flyby.periapsis_radius - body.radius_km);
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
                periapsis_altitude_km: periapsis_altitude,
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
    use native_core::transfers::mga::BodyEphemerisTable;
    use pyo3::{
        Python,
        types::{PyDict, PyDictMethods, PyList, PyListMethods},
    };

    use super::{parse_custom_target_spec, parse_ephemeris_tables, sequence_from_names};

    #[test]
    fn parse_ephemeris_tables_rejects_missing_soi_radius_km_for_real_bodies() {
        Python::initialize();
        Python::attach(|py| {
            let table = PyDict::new(py);
            table.set_item("body_id", "earth").unwrap();
            table.set_item("mu", 398_600.4418).unwrap();
            table.set_item("radius_km", 6_378.1366).unwrap();
            table.set_item("min_flyby_altitude_km", 300.0).unwrap();

            let tables = PyList::empty(py);
            tables.append(&table).unwrap();

            let err = parse_ephemeris_tables(&tables)
                .expect_err("real body tables must require soi_radius_km");
            assert!(
                err.to_string().contains("soi_radius_km"),
                "unexpected error: {err}"
            );
        });
    }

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

    #[test]
    fn sequence_from_names_maps_custom_target_to_virtual_slot() {
        let ephemeris = vec![BodyEphemerisTable {
            body_id: "earth".into(),
            mu: 398_600.4418,
            radius_km: 6_378.1366,
            soi_radius_km: 924_000.0,
            min_flyby_altitude_km: 300.0,
            times: vec![],
            positions: vec![],
            velocities: vec![],
        }];

        let (sequence, body_ids) = sequence_from_names(
            vec!["earth".into(), "custom_target".into()],
            &ephemeris,
            Some("custom_target"),
        )
        .expect("custom target should resolve as a distinct sequence slot");

        assert_eq!(
            body_ids,
            vec!["earth".to_string(), "custom_target".to_string()]
        );
        assert_eq!(sequence.body_indices, vec![0, 1]);
    }
}
