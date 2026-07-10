use native_core::{
    dynamics::dynamics::{
        StateLayout,
        perturbations::{AccelDiagnostics, AccelDiagnosticsShape},
    },
    environment::frames::{
        FrameService, MAX_FRAME_TIME_SAMPLES, MAX_FRAME_TRAJECTORY_STATES, validate_len_limit,
    },
};
use pyo3::{
    exceptions::{PyIndexError, PyKeyError, PyTypeError, PyValueError},
    prelude::*,
    types::{PyAny, PyDict, PyList},
};

use crate::{
    modules::environment::frame_input::extract_frame_params, support::py_errors::to_py_err,
    types::runtime::context::PyContext,
};

type AccelDictValues<'py> = (
    Bound<'py, PyAny>,
    Bound<'py, PyAny>,
    Bound<'py, PyAny>,
    Option<Bound<'py, PyAny>>,
);

struct ParsedAccelDiagnostics {
    diagnostics: AccelDiagnostics,
    density_provenance: Vec<Option<String>>,
}

fn accel_dict_values<'py>(dict: &Bound<'py, PyDict>) -> PyResult<AccelDictValues<'py>> {
    let sample_times_value = dict
        .get_item("sample_times")?
        .ok_or_else(|| PyKeyError::new_err("sample_times"))?;
    let term_ids_value = dict
        .get_item("term_ids")?
        .ok_or_else(|| PyKeyError::new_err("term_ids"))?;
    let values_flat_value = dict
        .get_item("values_flat")?
        .ok_or_else(|| PyKeyError::new_err("values_flat"))?;
    let density_provenance_value = dict
        .get_item("density_provenance")?
        .filter(|value| !value.is_none());
    Ok((
        sample_times_value,
        term_ids_value,
        values_flat_value,
        density_provenance_value,
    ))
}

fn accel_dict_shape(dict: &Bound<'_, PyDict>) -> PyResult<AccelDiagnosticsShape> {
    let (sample_times_value, term_ids_value, values_flat_value, density_provenance_value) =
        accel_dict_values(dict)?;
    AccelDiagnosticsShape::new(
        sample_times_value.len()?,
        term_ids_value.len()?,
        values_flat_value.len()?,
        density_provenance_value
            .as_ref()
            .map(|value| value.len())
            .transpose()?
            .unwrap_or(0),
    )
    .map_err(to_py_err)
}

fn validate_accel_source_frame(dict: &Bound<'_, PyDict>, expected: &str) -> PyResult<()> {
    let Some(value) = dict.get_item("frame")? else {
        return Ok(());
    };
    let Some(frame) = value.extract::<Option<String>>()? else {
        return Ok(());
    };
    if frame.eq_ignore_ascii_case(expected) {
        Ok(())
    } else {
        Err(PyValueError::new_err(format!(
            "acceleration diagnostics frame '{frame}' does not match declared source frame '{expected}'"
        )))
    }
}

/// Parse a Python dict into an AccelDiagnostics struct.
fn parse_accel_dict(dict: &Bound<'_, PyDict>) -> PyResult<ParsedAccelDiagnostics> {
    let (sample_times_value, term_ids_value, values_flat_value, density_provenance_value) =
        accel_dict_values(dict)?;
    accel_dict_shape(dict)?;
    let sample_times: Vec<f64> = sample_times_value.extract()?;
    let term_ids: Vec<String> = term_ids_value.extract()?;
    let values_flat: Vec<f64> = values_flat_value.extract()?;
    let density_provenance = density_provenance_value
        .map(|value| value.extract::<Vec<Option<String>>>())
        .transpose()?
        .unwrap_or_default();
    let diagnostics = AccelDiagnostics::try_new(sample_times, term_ids, values_flat, Vec::new())
        .map_err(to_py_err)?;
    Ok(ParsedAccelDiagnostics {
        diagnostics,
        density_provenance,
    })
}

/// Convert core AccelDiagnostics to typed PyO3 AccelerationDiagnostics.
fn pack_accel_result(
    diag: &AccelDiagnostics,
    frame: &str,
    density_provenance: Vec<Option<String>>,
) -> crate::types::runtime::result::AccelerationDiagnostics {
    let mut result = crate::types::runtime::result::AccelerationDiagnostics::from_core_in_frame(
        diag.clone(),
        Some(frame.to_owned()),
    );
    result.density_provenance = density_provenance;
    result
}

fn preflight_reference_states(
    reference_states: &Bound<'_, PyAny>,
    trajectory_time_count: usize,
) -> PyResult<(usize, usize, usize)> {
    let state_count = reference_states.len()?;
    validate_len_limit(
        "reference_states rows",
        state_count,
        MAX_FRAME_TRAJECTORY_STATES,
    )
    .map_err(to_py_err)?;
    if state_count != trajectory_time_count {
        return Err(PyValueError::new_err(format!(
            "reference_states row count {state_count} does not match trajectory_times count {trajectory_time_count}"
        )));
    }

    let translational_width = StateLayout::Translational6.expected_dim().ok_or_else(|| {
        PyValueError::new_err("canonical translational state layout has no fixed width")
    })?;
    for index in 0..state_count {
        let row_width = reference_states.get_item(index)?.len()?;
        if row_width < translational_width {
            return Err(PyValueError::new_err(format!(
                "reference_states[{index}] requires at least {translational_width} position/velocity components, got {row_width}"
            )));
        }
    }
    let scalar_count = state_count
        .checked_mul(translational_width)
        .ok_or_else(|| {
            PyValueError::new_err("reference_states scalar-count arithmetic overflow")
        })?;
    Ok((state_count, translational_width, scalar_count))
}

fn extract_reference_states(
    reference_states: &Bound<'_, PyAny>,
    state_count: usize,
    translational_width: usize,
    scalar_count: usize,
) -> PyResult<Vec<Vec<f64>>> {
    let mut states = Vec::with_capacity(state_count);
    let mut copied_scalars = 0usize;
    for row_index in 0..state_count {
        let row = reference_states.get_item(row_index)?;
        let mut state = Vec::with_capacity(translational_width);
        for component_index in 0..translational_width {
            state.push(row.get_item(component_index)?.extract::<f64>()?);
            copied_scalars += 1;
        }
        states.push(state);
    }
    debug_assert_eq!(copied_scalars, scalar_count);
    Ok(states)
}

/// Reframe acceleration diagnostics for all trajectories to the target frame.
///
/// Rotation matrices are computed **once** from the shared frame context and
/// applied to every trajectory's diagnostics.  For LVLH the reference
/// trajectory (``reference_index``) defines the frame orientation.
///
/// Each entry in ``diagnostics_list`` is either a dict with keys
/// ``sample_times``, ``term_ids``, ``values_flat`` or ``None``.
/// Returns a list of the same length with reframed dicts (or ``None``).
#[pyfunction]
#[pyo3(signature = (
    diagnostics_list,
    frame_type,
    reference_body,
    sample_times,
    trajectory_states_list,
    trajectory_times,
    ctx,
    frame_params = None,
    reference_index = 0,
))]
#[expect(
    clippy::too_many_arguments,
    reason = "The Python-visible signature is a stable transport contract and keeps each validated field explicit."
)]
fn reframe_accel_diagnostics<'py>(
    py: Python<'py>,
    diagnostics_list: &Bound<'py, PyList>,
    frame_type: &str,
    reference_body: &str,
    sample_times: &Bound<'py, PyAny>,
    trajectory_states_list: &Bound<'py, PyList>,
    trajectory_times: &Bound<'py, PyAny>,
    ctx: &PyContext,
    frame_params: Option<&Bound<'py, PyDict>>,
    reference_index: usize,
) -> PyResult<Vec<Option<crate::types::runtime::result::AccelerationDiagnostics>>> {
    let batch_budget = native_core::dynamics::dynamics::perturbations::AccelDiagnosticsBatchBudget;
    batch_budget
        .validate_entry_count(diagnostics_list.len())
        .map_err(to_py_err)?;

    if (trajectory_states_list.is_empty() && reference_index != 0)
        || (!trajectory_states_list.is_empty() && reference_index >= trajectory_states_list.len())
    {
        return Err(PyIndexError::new_err(format!(
            "reference_index {reference_index} is out of range for {} trajectories",
            trajectory_states_list.len()
        )));
    }

    let mut vector_counts = Vec::with_capacity(diagnostics_list.len());
    for index in 0..diagnostics_list.len() {
        let item = diagnostics_list.get_item(index)?;
        if item.is_none() {
            vector_counts.push(0);
            continue;
        }
        let dict: Bound<'py, PyDict> = item.cast_into().map_err(|_| {
            PyTypeError::new_err(format!("diagnostics_list[{index}] must be a dict or None"))
        })?;
        validate_accel_source_frame(&dict, "ECLIPJ2000")?;
        vector_counts.push(accel_dict_shape(&dict)?.vector_count());
    }
    batch_budget
        .validate_vector_counts(vector_counts)
        .map_err(to_py_err)?;

    let sample_count = sample_times.len()?;
    validate_len_limit("sample_times", sample_count, MAX_FRAME_TIME_SAMPLES).map_err(to_py_err)?;
    if sample_count == 0 {
        return Err(PyValueError::new_err(
            "sample_times must contain at least one epoch",
        ));
    }
    let trajectory_time_count = trajectory_times.len()?;
    validate_len_limit(
        "trajectory_times",
        trajectory_time_count,
        MAX_FRAME_TRAJECTORY_STATES,
    )
    .map_err(to_py_err)?;

    let reference_states_value = if trajectory_states_list.is_empty() {
        None
    } else {
        let item = trajectory_states_list.get_item(reference_index)?;
        (!item.is_none()).then_some(item)
    };
    let reference_state_shape = if let Some(reference_states_value) = &reference_states_value {
        Some(preflight_reference_states(
            reference_states_value,
            trajectory_time_count,
        )?)
    } else if trajectory_time_count != 0 {
        return Err(PyValueError::new_err(
            "trajectory_times must be empty when no reference trajectory is supplied",
        ));
    } else {
        None
    };

    let sample_times: Vec<f64> = sample_times.extract()?;
    let trajectory_times: Vec<f64> = trajectory_times.extract()?;
    let ref_states = reference_states_value
        .zip(reference_state_shape)
        .map(
            |(value, (state_count, translational_width, scalar_count))| {
                extract_reference_states(&value, state_count, translational_width, scalar_count)
            },
        )
        .transpose()?;

    let ctx = ctx.get();
    let frame_params_map = extract_frame_params(frame_params)?;

    // Parse all diagnostics up-front (GIL held).
    let parsed: Vec<Option<ParsedAccelDiagnostics>> = (0..diagnostics_list.len())
        .map(|i| {
            let item = diagnostics_list.get_item(i)?;
            if item.is_none() {
                return Ok(None);
            }
            let dict: Bound<'py, PyDict> = item.cast_into().map_err(|_| {
                PyTypeError::new_err(format!("diagnostics_list[{i}] must be a dict or None"))
            })?;
            parse_accel_dict(&dict).map(Some)
        })
        .collect::<PyResult<_>>()?;
    let (parsed, density_provenance): (Vec<Option<AccelDiagnostics>>, Vec<Option<Vec<_>>>) = parsed
        .into_iter()
        .map(|entry| match entry {
            Some(parsed) => (Some(parsed.diagnostics), Some(parsed.density_provenance)),
            None => (None, None),
        })
        .unzip();

    let frame_type = frame_type.to_owned();
    let output_frame = frame_type.clone();
    let reference_body = reference_body.to_owned();

    // GIL released: SPICE queries + batch reframe computation.
    let results = py
        .detach(move || {
            FrameService::reframe_accel_diagnostics(
                &ctx,
                &frame_type,
                &reference_body,
                &frame_params_map,
                &sample_times,
                &parsed,
                ref_states.as_deref(),
                ref_states.as_ref().map(|_| trajectory_times.as_slice()),
            )
        })
        .map_err(to_py_err)?;

    // Pack results as typed objects.
    Ok(results
        .iter()
        .zip(density_provenance)
        .map(|(result, provenance)| {
            result.as_ref().map(|diagnostics| {
                pack_accel_result(
                    diagnostics,
                    &output_frame,
                    provenance.expect("present diagnostics retain their validated provenance"),
                )
            })
        })
        .collect())
}

/// Rotate acceleration diagnostics using a constant frame rotation.
///
/// Computes the rotation matrix from ``from_frame`` to ``to_frame`` at
/// ``epoch`` once, then applies it to every sample.  Use this for
/// fixed-orientation frame pairs such as J2000 → ECLIPJ2000.
#[pyfunction]
#[pyo3(signature = (diagnostics, from_frame, to_frame, epoch, ctx))]
fn reframe_accel_spice_constant<'py>(
    py: Python<'py>,
    diagnostics: &Bound<'py, PyDict>,
    from_frame: &str,
    to_frame: &str,
    epoch: f64,
    ctx: &PyContext,
) -> PyResult<crate::types::runtime::result::AccelerationDiagnostics> {
    validate_accel_source_frame(diagnostics, from_frame)?;
    let parsed = parse_accel_dict(diagnostics)?;
    let density_provenance = parsed.density_provenance;
    let diag = parsed.diagnostics;
    let ctx = ctx.get();
    let from_frame = from_frame.to_owned();
    let to_frame = to_frame.to_owned();
    let output_frame = to_frame.clone();
    let result = py
        .detach(move || {
            FrameService::reframe_constant_accel_diagnostics(
                &ctx,
                &diag,
                &from_frame,
                &to_frame,
                epoch,
            )
        })
        .map_err(to_py_err)?;
    Ok(pack_accel_result(
        &result,
        &output_frame,
        density_provenance,
    ))
}

pub(crate) fn register(m: &Bound<'_, PyModule>) -> PyResult<()> {
    m.add_function(wrap_pyfunction!(reframe_accel_diagnostics, m)?)?;
    m.add_function(wrap_pyfunction!(reframe_accel_spice_constant, m)?)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use pyo3::{
        prelude::*,
        types::{PyDict, PyList},
    };

    use super::{
        extract_reference_states, pack_accel_result, parse_accel_dict, preflight_reference_states,
        validate_accel_source_frame,
    };

    #[test]
    fn source_routes_accel_reframe_through_frame_service() {
        let source = include_str!("accel_reframe.rs");

        let frame_parse = ["Frame::", "parse"].concat();
        let build_bundle = ["build_frame_", "bundle"].concat();
        let batch_helper = ["batch_", "reframe_", "accel_", "diagnostics"].concat();
        let constant_helper = ["reframe_", "accel_", "constant"].concat();

        assert!(
            source.contains("FrameService::reframe_accel_diagnostics"),
            "binding should call the canonical frame service boundary",
        );
        assert!(
            source.contains("FrameService::reframe_constant_accel_diagnostics"),
            "constant accel reframe should call the canonical frame service boundary",
        );
        assert!(
            !source.contains(&frame_parse),
            "binding should not parse frames directly",
        );
        assert!(
            !source.contains(&build_bundle),
            "binding should not build frame bundles directly",
        );
        assert!(
            !source.contains(&batch_helper),
            "binding should not call deep accel reframe helpers directly",
        );
        assert!(
            !source.contains(&constant_helper),
            "binding should not call the constant accel helper directly",
        );
    }

    #[test]
    fn batch_shape_is_rejected_before_diagnostic_copy_or_context_access() {
        let source = include_str!("accel_reframe.rs");
        let batch = source
            .split("fn reframe_accel_diagnostics")
            .nth(1)
            .and_then(|body| body.split("fn reframe_accel_spice_constant").next())
            .expect("batch binding source should be present");
        let aggregate_preflight = batch
            .find("validate_vector_counts")
            .expect("aggregate vector preflight should be present");
        let parse = batch
            .find("parse_accel_dict")
            .expect("diagnostic parser should be present");
        let context = batch
            .find("ctx.get()")
            .expect("context access should be present");

        assert!(aggregate_preflight < parse);
        assert!(aggregate_preflight < context);
    }

    #[test]
    fn diagnostic_dict_round_trip_preserves_provenance_and_frame_truth() {
        Python::initialize();
        Python::attach(|py| {
            let provenance = "opaque:custom-density-source ☃";
            let diagnostics = PyDict::new(py);
            diagnostics.set_item("sample_times", vec![0.0]).unwrap();
            diagnostics.set_item("term_ids", vec!["drag"]).unwrap();
            diagnostics
                .set_item("values_flat", vec![1.0, 2.0, 3.0])
                .unwrap();
            diagnostics
                .set_item("density_provenance", vec![Some(provenance)])
                .unwrap();
            diagnostics.set_item("frame", "ECLIPJ2000").unwrap();

            validate_accel_source_frame(&diagnostics, "eclipj2000")
                .expect("frame comparison should be case-insensitive");
            let parsed = parse_accel_dict(&diagnostics).expect("diagnostics should parse");
            assert!(parsed.diagnostics.density_provenance().is_empty());
            assert_eq!(parsed.density_provenance, vec![Some(provenance.to_owned())]);

            let packed = pack_accel_result(&parsed.diagnostics, "lvlh", parsed.density_provenance);
            assert_eq!(packed.frame.as_deref(), Some("lvlh"));
            assert_eq!(packed.density_provenance, vec![Some(provenance.to_owned())]);
        });
    }

    #[test]
    fn diagnostic_dict_rejects_mismatched_frame_but_preserves_unknown_provenance() {
        Python::initialize();
        Python::attach(|py| {
            let diagnostics = PyDict::new(py);
            diagnostics.set_item("sample_times", vec![0.0]).unwrap();
            diagnostics.set_item("term_ids", vec!["drag"]).unwrap();
            diagnostics
                .set_item("values_flat", vec![1.0, 2.0, 3.0])
                .unwrap();
            diagnostics
                .set_item("density_provenance", vec![Some("primary:unknown")])
                .unwrap();
            diagnostics.set_item("frame", "J2000").unwrap();

            assert!(validate_accel_source_frame(&diagnostics, "ECLIPJ2000").is_err());
            let parsed = parse_accel_dict(&diagnostics).expect("opaque metadata should be valid");
            assert_eq!(
                parsed.density_provenance,
                vec![Some("primary:unknown".to_owned())]
            );
        });
    }

    #[test]
    fn reference_state_preflight_accepts_wider_rows_and_copies_only_translational_prefix() {
        Python::initialize();
        Python::attach(|py| {
            let states = PyList::new(
                py,
                [
                    (0..7).map(f64::from).collect::<Vec<_>>(),
                    (10..52).map(f64::from).collect::<Vec<_>>(),
                ],
            )
            .unwrap();
            let (row_count, width, scalar_count) =
                preflight_reference_states(states.as_any(), 2).expect("valid shape");
            assert_eq!(row_count, 2);
            assert_eq!(scalar_count, row_count * width);

            let copied = extract_reference_states(states.as_any(), row_count, width, scalar_count)
                .expect("valid translational prefix");
            assert_eq!(
                copied,
                vec![
                    vec![0.0, 1.0, 2.0, 3.0, 4.0, 5.0],
                    vec![10.0, 11.0, 12.0, 13.0, 14.0, 15.0]
                ]
            );

            let short = PyList::new(py, [vec![0.0; 5]]).unwrap();
            assert!(preflight_reference_states(short.as_any(), 1).is_err());
        });
    }
}
