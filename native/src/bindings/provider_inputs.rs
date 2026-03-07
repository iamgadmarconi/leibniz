use std::sync::Arc;

use numpy::PyReadonlyArray1;
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;

use crate::bindings::py_arrays::read_vec1_bounded;
use crate::dynamics::providers::{
    MAX_PROVIDER_SAMPLE_POINTS, ProviderBundleSpec, SampledRotationProviderSpec,
    SampledVectorProviderSpec, VectorProviderRole,
};

pub(crate) fn make_optional_provider_spec(
    positions: Option<PyReadonlyArray1<'_, f64>>,
    times: Option<PyReadonlyArray1<'_, f64>>,
    name: &str,
) -> PyResult<Option<SampledVectorProviderSpec>> {
    match (positions, times) {
        (Some(p), Some(t)) => {
            let positions = read_vec1_bounded(
                &format!("{name}_positions"),
                p,
                true,
                MAX_PROVIDER_SAMPLE_POINTS * 3,
            )?;
            let times = read_vec1_bounded(
                &format!("{name}_sample_times"),
                t,
                true,
                MAX_PROVIDER_SAMPLE_POINTS,
            )?;
            Ok(Some(SampledVectorProviderSpec::new(
                Arc::<[f64]>::from(positions),
                Arc::<[f64]>::from(times),
            )))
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
            let matrices = read_vec1_bounded(
                &format!("{name}_matrices"),
                m,
                true,
                MAX_PROVIDER_SAMPLE_POINTS * 9,
            )?;
            let times = read_vec1_bounded(
                &format!("{name}_sample_times"),
                t,
                true,
                MAX_PROVIDER_SAMPLE_POINTS,
            )?;
            Ok(Some(SampledRotationProviderSpec::new(
                Arc::<[f64]>::from(matrices),
                Arc::<[f64]>::from(times),
            )))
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
    role: VectorProviderRole,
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

pub(crate) fn build_provider_bundle(
    sun_positions_flat: Option<PyReadonlyArray1<'_, f64>>,
    sun_sample_times: Option<PyReadonlyArray1<'_, f64>>,
    central_body_positions_flat: Option<PyReadonlyArray1<'_, f64>>,
    central_body_sample_times: Option<PyReadonlyArray1<'_, f64>>,
    rot_matrices_flat: Option<PyReadonlyArray1<'_, f64>>,
    rot_sample_times: Option<PyReadonlyArray1<'_, f64>>,
) -> PyResult<ProviderBundleSpec> {
    let mut providers = ProviderBundleSpec::default();
    if let Some(spec) = make_optional_provider_spec(sun_positions_flat, sun_sample_times, "sun")? {
        providers.insert_vector(VectorProviderRole::Sun, spec);
    }
    if let Some(spec) = make_optional_provider_spec(
        central_body_positions_flat,
        central_body_sample_times,
        "central_body",
    )? {
        providers.insert_vector(VectorProviderRole::CentralBody, spec);
    }
    providers.rotation =
        make_optional_rotation_provider_spec(rot_matrices_flat, rot_sample_times, "rotation")?;
    Ok(providers)
}
