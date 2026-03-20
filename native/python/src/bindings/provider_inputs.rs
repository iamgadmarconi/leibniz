use std::sync::Arc;

use numpy::PyReadonlyArray1;
use pyo3::exceptions::PyValueError;
use pyo3::prelude::*;

use crate::bindings::py_arrays::read_vec1_bounded;
use crate::bindings::py_errors::to_py_err;
use native_core::dynamics::providers::{
    MAX_PROVIDER_SAMPLE_POINTS, ProviderBundleSpec, ProviderCapability, ProviderDescriptor,
    ProviderKey, ProviderSpec, SampledRotationProviderSpec, SampledVectorProviderSpec,
    supported_provider_descriptors,
};
use native_core::spice::global_native_spice;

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

#[expect(clippy::too_many_arguments)]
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

#[expect(clippy::too_many_arguments)]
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

const SPICE_PROVIDER_SAMPLES: usize = 200;

/// Build sun and central-body vector providers by querying SPICE directly.
///
/// The Sun's position is computed relative to `central_body_spice_id` at
/// uniformly spaced times over `[t0, tf]` (relative to `epoch`).
/// The central body is at the origin by definition.
pub(crate) fn build_provider_bundle_from_spice(
    central_body_spice_id: &str,
    epoch: f64,
    t0: f64,
    tf: f64,
) -> PyResult<ProviderBundleSpec> {
    let n = SPICE_PROVIDER_SAMPLES;

    let sample_times_rel: Vec<f64> = if n <= 1 {
        vec![t0]
    } else {
        (0..n)
            .map(|i| t0 + (tf - t0) * (i as f64) / ((n - 1) as f64))
            .collect()
    };
    let sample_times: Vec<f64> = sample_times_rel.iter().map(|&t| epoch + t).collect();
    let times_arc = Arc::<[f64]>::from(sample_times_rel);

    // Heliocentric frame: central body is the Sun. SPICE cannot compute the Sun
    // state with respect to the Sun; the Sun is at the origin of this frame.
    let id = central_body_spice_id.trim();
    if id == "10" || id.eq_ignore_ascii_case("sun") {
        let zeros = vec![0.0f64; n * 3];
        let mut providers = ProviderBundleSpec::default();
        providers.insert(
            ProviderKey::Sun,
            ProviderSpec::Vector(SampledVectorProviderSpec::new(
                Arc::<[f64]>::from(zeros.clone()),
                times_arc.clone(),
            )),
        );
        providers.insert(
            ProviderKey::CentralBody,
            ProviderSpec::Vector(SampledVectorProviderSpec::new(
                Arc::<[f64]>::from(zeros),
                times_arc,
            )),
        );
        return Ok(providers);
    }

    let spice = global_native_spice().map_err(to_py_err)?;

    // Sun position relative to central body (position only)
    let sun_states = spice
        .spkezr_batch(
            "10",
            &sample_times,
            "ECLIPJ2000",
            "NONE",
            central_body_spice_id,
        )
        .map_err(to_py_err)?;
    let mut sun_positions_flat = Vec::with_capacity(n * 3);
    for state in &sun_states {
        sun_positions_flat.extend_from_slice(&state[..3]);
    }

    let mut providers = ProviderBundleSpec::default();
    providers.insert(
        ProviderKey::Sun,
        ProviderSpec::Vector(SampledVectorProviderSpec::new(
            Arc::<[f64]>::from(sun_positions_flat),
            times_arc.clone(),
        )),
    );
    providers.insert(
        ProviderKey::CentralBody,
        ProviderSpec::Vector(SampledVectorProviderSpec::new(
            Arc::<[f64]>::from(vec![0.0f64; n * 3]),
            times_arc,
        )),
    );

    Ok(providers)
}
