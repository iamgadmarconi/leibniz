use std::sync::Arc;

use numpy::PyReadonlyArray1;
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;

use crate::bindings::py_arrays::read_vec1_bounded;
use native_core::dynamics::providers::{
    MAX_PROVIDER_SAMPLE_POINTS, ProviderBundleSpec, ProviderCapability, ProviderDescriptor,
    ProviderKey, ProviderSpec, SampledRotationProviderSpec, SampledVectorProviderSpec,
    supported_provider_descriptors,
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

fn native_provider_spec_for_descriptor<'py>(
    descriptor: &ProviderDescriptor,
    positions: Option<PyReadonlyArray1<'py, f64>>,
    times: Option<PyReadonlyArray1<'py, f64>>,
    matrices: Option<PyReadonlyArray1<'py, f64>>,
    matrix_times: Option<PyReadonlyArray1<'py, f64>>,
) -> PyResult<Option<ProviderSpec>> {
    match descriptor.capability {
        ProviderCapability::VectorTrajectory => {
            Ok(
                make_optional_provider_spec(positions, times, descriptor.id)?
                    .map(ProviderSpec::Vector),
            )
        }
        ProviderCapability::RotationMatrixSeries => {
            Ok(
                make_optional_rotation_provider_spec(matrices, matrix_times, descriptor.id)?
                    .map(ProviderSpec::Rotation),
            )
        }
    }
}

struct NativeProviderInputs<'py> {
    sun_positions_flat: Option<PyReadonlyArray1<'py, f64>>,
    sun_sample_times: Option<PyReadonlyArray1<'py, f64>>,
    central_body_positions_flat: Option<PyReadonlyArray1<'py, f64>>,
    central_body_sample_times: Option<PyReadonlyArray1<'py, f64>>,
    rot_matrices_flat: Option<PyReadonlyArray1<'py, f64>>,
    rot_sample_times: Option<PyReadonlyArray1<'py, f64>>,
}

impl<'py> NativeProviderInputs<'py> {
    fn take_arrays(
        &mut self,
        descriptor: &ProviderDescriptor,
    ) -> (
        Option<PyReadonlyArray1<'py, f64>>,
        Option<PyReadonlyArray1<'py, f64>>,
        Option<PyReadonlyArray1<'py, f64>>,
        Option<PyReadonlyArray1<'py, f64>>,
    ) {
        match descriptor.key {
            ProviderKey::Sun => (
                self.sun_positions_flat.take(),
                self.sun_sample_times.take(),
                None,
                None,
            ),
            ProviderKey::CentralBody => (
                self.central_body_positions_flat.take(),
                self.central_body_sample_times.take(),
                None,
                None,
            ),
            ProviderKey::Rotation => (
                None,
                None,
                self.rot_matrices_flat.take(),
                self.rot_sample_times.take(),
            ),
        }
    }
}

struct NbodyProviderInputs<'py> {
    sun_body_index: Option<usize>,
    central_body_index: Option<usize>,
    rot_matrices_flat: Option<PyReadonlyArray1<'py, f64>>,
    rot_sample_times: Option<PyReadonlyArray1<'py, f64>>,
}

impl<'py> NbodyProviderInputs<'py> {
    fn body_index(&self, key: ProviderKey) -> Option<usize> {
        match key {
            ProviderKey::Sun => self.sun_body_index,
            ProviderKey::CentralBody => self.central_body_index,
            ProviderKey::Rotation => None,
        }
    }

    fn take_rotation_arrays(
        &mut self,
    ) -> (
        Option<PyReadonlyArray1<'py, f64>>,
        Option<PyReadonlyArray1<'py, f64>>,
    ) {
        (self.rot_matrices_flat.take(), self.rot_sample_times.take())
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
    let mut inputs = NbodyProviderInputs {
        sun_body_index,
        central_body_index,
        rot_matrices_flat,
        rot_sample_times,
    };
    for descriptor in supported_provider_descriptors() {
        let spec = match descriptor.capability {
            ProviderCapability::VectorTrajectory => {
                let body_index = inputs.body_index(descriptor.key);
                make_nbody_provider_spec(
                    positions.clone(),
                    times.clone(),
                    n_samples,
                    n_bodies,
                    body_index,
                    descriptor.key,
                )?
                .map(ProviderSpec::Vector)
            }
            ProviderCapability::RotationMatrixSeries => {
                let (matrices, matrix_times) = inputs.take_rotation_arrays();
                native_provider_spec_for_descriptor(descriptor, None, None, matrices, matrix_times)?
            }
        };
        if let Some(spec) = spec {
            providers.insert(descriptor.key, spec);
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
    let mut inputs = NativeProviderInputs {
        sun_positions_flat,
        sun_sample_times,
        central_body_positions_flat,
        central_body_sample_times,
        rot_matrices_flat,
        rot_sample_times,
    };

    for descriptor in supported_provider_descriptors() {
        let (positions, times, matrices, matrix_times) = inputs.take_arrays(descriptor);
        let spec = native_provider_spec_for_descriptor(
            descriptor,
            positions,
            times,
            matrices,
            matrix_times,
        )?;
        if let Some(spec) = spec {
            providers.insert(descriptor.key, spec);
        }
    }
    Ok(providers)
}
