//! Shared interpolation helpers for frame engines.
//!
//! The numerics layer owns the generic interpolation primitives. This module
//! adapts them to the frame-engine use cases so the rotating-frame engines can
//! share bracket semantics and avoid embedding interpolation details directly.

use crate::{
    environment::frames::validate_frame_epochs,
    runtime::errors::{LeibnizError, LeibnizResult},
};

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct BracketIndex {
    pub lo: usize,
    pub hi: usize,
    pub frac: f64,
}

/// Build interpolation brackets for explicit epochs inside the closed knot
/// interval. Out-of-range queries fail instead of clamping to an endpoint.
pub(super) fn precompute_brackets(
    query_times: &[f64],
    knot_times: &[f64],
) -> LeibnizResult<Vec<BracketIndex>> {
    validate_frame_epochs(
        "frame interpolation query epochs",
        query_times,
        query_times.len(),
    )?;
    validate_frame_epochs(
        "frame interpolation knot epochs",
        knot_times,
        knot_times.len(),
    )?;
    if knot_times.is_empty() {
        return Err(LeibnizError::ValueError(
            "frame interpolation requires at least one knot".into(),
        ));
    }

    let first = knot_times[0];
    let last = knot_times[knot_times.len() - 1];
    query_times
        .iter()
        .copied()
        .map(|time| {
            if time < first || time > last {
                return Err(LeibnizError::ValueError(format!(
                    "frame interpolation query epoch {time} lies outside closed knot interval [{first}, {last}]"
                )));
            }
            if knot_times.len() == 1 {
                return Ok(BracketIndex {
                    lo: 0,
                    hi: 0,
                    frac: 0.0,
                });
            }
            match knot_times.binary_search_by(|epoch| epoch.total_cmp(&time)) {
                Ok(index) if index == knot_times.len() - 1 => Ok(BracketIndex {
                    lo: index - 1,
                    hi: index,
                    frac: 1.0,
                }),
                Ok(index) => Ok(BracketIndex {
                    lo: index,
                    hi: index + 1,
                    frac: 0.0,
                }),
                Err(upper) => {
                    let lower = upper.checked_sub(1).ok_or_else(|| {
                        LeibnizError::Runtime(
                            "validated frame interpolation lost its lower bracket".into(),
                        )
                    })?;
                    Ok(BracketIndex {
                        lo: lower,
                        hi: upper,
                        frac: (time - knot_times[lower])
                            / (knot_times[upper] - knot_times[lower]),
                    })
                }
            }
        })
        .collect()
}

pub(super) fn lerp_state(bracket: &BracketIndex, states_flat: &[f64], dim: usize, out: &mut [f64]) {
    debug_assert!(out.len() >= dim);
    let lo = bracket.lo * dim;
    let hi = bracket.hi * dim;
    let g = 1.0 - bracket.frac;
    for j in 0..dim {
        out[j] = states_flat[lo + j] * g + states_flat[hi + j] * bracket.frac;
    }
}

#[cfg(test)]
mod tests {
    use super::{BracketIndex, lerp_state, precompute_brackets};

    #[test]
    fn brackets_snap_to_exact_knot() {
        let brackets = precompute_brackets(&[10.0], &[0.0, 10.0, 20.0]).unwrap();
        assert_eq!(
            brackets,
            vec![BracketIndex {
                lo: 1,
                hi: 2,
                frac: 0.0,
            }]
        );
    }

    #[test]
    fn brackets_interpolate_between_knots() {
        let brackets = precompute_brackets(&[5.0], &[0.0, 10.0, 20.0]).unwrap();
        assert_eq!(
            brackets,
            vec![BracketIndex {
                lo: 0,
                hi: 1,
                frac: 0.5,
            }]
        );
    }

    #[test]
    fn brackets_reject_queries_outside_closed_interval() {
        assert!(precompute_brackets(&[-5.0], &[0.0, 10.0, 20.0]).is_err());
        assert!(precompute_brackets(&[25.0], &[0.0, 10.0, 20.0]).is_err());
    }

    #[test]
    fn brackets_handle_exact_single_knot_only() {
        let brackets = precompute_brackets(&[0.0], &[0.0]).unwrap();
        assert_eq!(
            brackets,
            vec![BracketIndex {
                lo: 0,
                hi: 0,
                frac: 0.0,
            }]
        );
        assert!(precompute_brackets(&[1.0], &[0.0]).is_err());
    }

    #[test]
    fn state_lerp_uses_bracket_fields() {
        let bracket = BracketIndex {
            lo: 0,
            hi: 1,
            frac: 0.25,
        };
        let states_flat = [0.0, 10.0, 20.0, 40.0, 50.0, 60.0];
        let mut state = [0.0; 3];
        lerp_state(&bracket, &states_flat, 3, &mut state);
        assert_eq!(state, [10.0, 20.0, 30.0]);
    }
}
