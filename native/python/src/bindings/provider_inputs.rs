use std::sync::Arc;

use numpy::PyReadonlyArray1;
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;

use crate::bindings::py_arrays::read_vec1_bounded;
use native_core::dynamics::providers::{
    MAX_PROVIDER_SAMPLE_POINTS, ProviderBundleSpec, ProviderCapability, ProviderKey, ProviderSpec,
    SampledRotationProviderSpec, SampledVectorProviderSpec,
};

fn read_provider_series(
    value_label: &str,
    values: PyReadonlyArray1<'_, f64>,
    time_label: &str,
    times: PyReadonlyArray1<'_, f64>,
    component_stride: usize,
) -> PyResult<(Arc<[f64]>, Arc<[f64]>)> {
    let values = read_vec1_bounded(
        value_label,
        values,
        true,
        MAX_PROVIDER_SAMPLE_POINTS * component_stride,
    )?;
    let times = read_vec1_bounded(time_label, times, true, MAX_PROVIDER_SAMPLE_POINTS)?;
    Ok((Arc::<[f64]>::from(values), Arc::<[f64]>::from(times)))
}

pub(crate) fn make_optional_provider_spec(
    positions: Option<PyReadonlyArray1<'_, f64>>,
    times: Option<PyReadonlyArray1<'_, f64>>,
    name: &str,
) -> PyResult<Option<SampledVectorProviderSpec>> {
    match (positions, times) {
        (Some(p), Some(t)) => {
            let (positions, times) = read_provider_series(
                &format!("{name}_positions"),
                p,
                &format!("{name}_sample_times"),
                t,
                3,
            )?;
            Ok(Some(SampledVectorProviderSpec::new(positions, times)))
        }
        (None, None) => Ok(None),
        _ => Err(PyValueError::new_err(format!(
            "{name}: positions and times must both be provided or both omitted"
        ))),
    }
}

pub(crate) fn make_optional_rotation_provider_spec(
    matrices: Option<PyReadonlyArray1<'_, f64>>,
    times: Option<PyReadonlyArray1<'_, f64>>,
    name: &str,
) -> PyResult<Option<SampledRotationProviderSpec>> {
    match (matrices, times) {
        (Some(m), Some(t)) => {
            let (matrices, times) = read_provider_series(
                &format!("{name}_matrices"),
                m,
                &format!("{name}_sample_times"),
                t,
                9,
            )?;
            Ok(Some(SampledRotationProviderSpec::new(matrices, times)))
        }
        (None, None) => Ok(None),
        _ => Err(PyValueError::new_err(format!(
            "{name}: matrices and times must both be provided or both omitted"
        ))),
    }
}

pub(crate) fn make_nbody_provider_spec(
    positions: Arc<[f64]>,
    times: Arc<[f64]>,
    n_samples: usize,
    n_bodies: usize,
    body_index: Option<usize>,
    role: ProviderKey,
) -> PyResult<Option<SampledVectorProviderSpec>> {
    let Some(body_index) = body_index else {
        return Ok(None);
    };
    if body_index >= n_bodies {
        return Err(PyValueError::new_err(format!(
            "{} index out of range",
            role.as_str()
        )));
    }
    let start = body_index * n_samples * 3;
    Ok(Some(
        SampledVectorProviderSpec::new(positions, times).with_offset(start),
    ))
}

fn native_provider_spec_for_key<'py>(
    key: ProviderKey,
    positions: Option<PyReadonlyArray1<'py, f64>>,
    times: Option<PyReadonlyArray1<'py, f64>>,
    matrices: Option<PyReadonlyArray1<'py, f64>>,
    matrix_times: Option<PyReadonlyArray1<'py, f64>>,
) -> PyResult<Option<ProviderSpec>> {
    match key.descriptor().capability {
        ProviderCapability::VectorTrajectory => {
            Ok(make_optional_provider_spec(positions, times, key.as_str())?
                .map(ProviderSpec::Vector))
        }
        ProviderCapability::RotationMatrixSeries => {
            Ok(
                make_optional_rotation_provider_spec(matrices, matrix_times, key.as_str())?
                    .map(ProviderSpec::Rotation),
            )
        }
    }
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn build_nbody_provider_bundle(
    positions: Arc<[f64]>,
    times: Arc<[f64]>,
    n_samples: usize,
    n_bodies: usize,
    sun_body_index: Option<usize>,
    central_body_index: Option<usize>,
    rot_matrices_flat: Option<PyReadonlyArray1<'_, f64>>,
    rot_sample_times: Option<PyReadonlyArray1<'_, f64>>,
) -> PyResult<ProviderBundleSpec> {
    let mut providers = ProviderBundleSpec::default();
    let mut rot_matrices_flat = rot_matrices_flat;
    let mut rot_sample_times = rot_sample_times;
    for key in ProviderKey::supported() {
        let spec = match key.descriptor().capability {
            ProviderCapability::VectorTrajectory => {
                let body_index = match key {
                    ProviderKey::Sun => sun_body_index,
                    ProviderKey::CentralBody => central_body_index,
                    ProviderKey::Rotation => None,
                };
                make_nbody_provider_spec(
                    positions.clone(),
                    times.clone(),
                    n_samples,
                    n_bodies,
                    body_index,
                    key,
                )?
                .map(ProviderSpec::Vector)
            }
            ProviderCapability::RotationMatrixSeries => native_provider_spec_for_key(
                key,
                None,
                None,
                rot_matrices_flat.take(),
                rot_sample_times.take(),
            )?,
        };
        if let Some(spec) = spec {
            providers.insert(key, spec);
        }
    }
    Ok(providers)
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn build_provider_bundle(
    sun_positions_flat: Option<PyReadonlyArray1<'_, f64>>,
    sun_sample_times: Option<PyReadonlyArray1<'_, f64>>,
    central_body_positions_flat: Option<PyReadonlyArray1<'_, f64>>,
    central_body_sample_times: Option<PyReadonlyArray1<'_, f64>>,
    rot_matrices_flat: Option<PyReadonlyArray1<'_, f64>>,
    rot_sample_times: Option<PyReadonlyArray1<'_, f64>>,
) -> PyResult<ProviderBundleSpec> {
    let mut providers = ProviderBundleSpec::default();
    let mut sun_positions_flat = sun_positions_flat;
    let mut sun_sample_times = sun_sample_times;
    let mut central_body_positions_flat = central_body_positions_flat;
    let mut central_body_sample_times = central_body_sample_times;
    let mut rot_matrices_flat = rot_matrices_flat;
    let mut rot_sample_times = rot_sample_times;

    for key in ProviderKey::supported() {
        let spec = match key {
            ProviderKey::Sun => native_provider_spec_for_key(
                key,
                sun_positions_flat.take(),
                sun_sample_times.take(),
                None,
                None,
            )?,
            ProviderKey::CentralBody => native_provider_spec_for_key(
                key,
                central_body_positions_flat.take(),
                central_body_sample_times.take(),
                None,
                None,
            )?,
            ProviderKey::Rotation => native_provider_spec_for_key(
                key,
                None,
                None,
                rot_matrices_flat.take(),
                rot_sample_times.take(),
            )?,
        };
        if let Some(spec) = spec {
            providers.insert(key, spec);
        }
    }
    Ok(providers)
}
