//! Validated multi-epoch SPICE state operations.

use super::SpiceBackend;
use crate::{
    dynamics::dynamics::sampled::SampledSeries,
    runtime::errors::{LeibnizError, LeibnizResult},
};

fn validate_state_transforms(
    transforms: Vec<[[f64; 6]; 6]>,
    expected_len: usize,
) -> LeibnizResult<Vec<[[f64; 6]; 6]>> {
    if transforms.len() != expected_len {
        return Err(LeibnizError::validation(format!(
            "SPICE state-transform batch matrix count ({}) does not match epoch count ({expected_len})",
            transforms.len()
        )));
    }
    if transforms
        .iter()
        .flat_map(|matrix| matrix.iter().flat_map(|row| row.iter()))
        .any(|value| !value.is_finite())
    {
        return Err(LeibnizError::validation(
            "SPICE state-transform batch contains a non-finite matrix value",
        ));
    }
    Ok(transforms)
}

fn apply_state_transform(matrix: &[[f64; 6]; 6], state: &[f64; 6]) -> [f64; 6] {
    std::array::from_fn(|row| {
        let mut value = 0.0;
        for column in 0..6 {
            value += matrix[row][column] * state[column];
        }
        value
    })
}

/// Rotate body-centered state samples at their individual epochs, then add
/// the central body's heliocentric SPICE state.
///
/// The input and every backend batch response obey one exact-cardinality
/// contract. When frames differ, one 6x6 state transform is requested and
/// applied per epoch; a transform sampled at the first epoch is never reused
/// for a later rotating-frame sample. Identical frame names are the only
/// string-level case that proves an identity transform and skips the batch.
///
/// # Errors
///
/// Returns an error before any SPICE call when input times/states are empty,
/// non-finite, non-monotonic, or have unequal lengths. Backend transform and
/// ephemeris batches must return exactly one finite sample per input epoch.
pub fn offset_to_heliocentric_batch<B: SpiceBackend + ?Sized>(
    spice: &B,
    states: &[[f64; 6]],
    times: &[f64],
    central_body: &str,
    input_frame: &str,
    output_frame: &str,
) -> LeibnizResult<Vec<[f64; 6]>> {
    let input = SampledSeries::new(times.to_vec(), states.to_vec(), "heliocentric offset input")?;

    let transforms = if input_frame == output_frame {
        None
    } else {
        Some(validate_state_transforms(
            spice.sxform_batch(input_frame, output_frame, input.times())?,
            input.len(),
        )?)
    };
    let central_body_states = SampledSeries::new(
        input.times().to_vec(),
        spice.spkezr_batch(central_body, input.times(), output_frame, "NONE", "10")?,
        "central-body SPICE ephemeris",
    )?;

    let mut output = Vec::with_capacity(input.len());
    for index in 0..input.len() {
        let state = input.samples().get(index).ok_or_else(|| {
            LeibnizError::runtime("validated heliocentric offset input lost a sample")
        })?;
        let rotated = match &transforms {
            Some(matrices) => apply_state_transform(
                matrices.get(index).ok_or_else(|| {
                    LeibnizError::runtime("validated SPICE state-transform batch lost a matrix")
                })?,
                state,
            ),
            None => *state,
        };
        let central_body_state = central_body_states.samples().get(index).ok_or_else(|| {
            LeibnizError::runtime("validated central-body SPICE ephemeris lost a sample")
        })?;
        let offset_state =
            std::array::from_fn(|component| rotated[component] + central_body_state[component]);
        if offset_state.iter().any(|value| !value.is_finite()) {
            return Err(LeibnizError::runtime(format!(
                "heliocentric offset produced a non-finite state at sample {index}"
            )));
        }
        output.push(offset_state);
    }
    Ok(output)
}
