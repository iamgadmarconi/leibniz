//! Shared interpolation helpers for frame engines.
//!
//! The numerics layer owns the generic interpolation primitives. This module
//! adapts them to the frame-engine use cases so the rotating-frame engines can
//! share bracket semantics and avoid embedding interpolation details directly.

use crate::math::numerics::interpolation::{
    lerp_mat3 as raw_lerp_mat3, lerp_vec3 as raw_lerp_vec3,
    precompute_brackets as raw_precompute_brackets,
};

#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct BracketIndex {
    pub lo: usize,
    pub hi: usize,
    pub frac: f64,
}

pub(super) fn precompute_brackets(query_times: &[f64], knot_times: &[f64]) -> Vec<BracketIndex> {
    if query_times.is_empty() || knot_times.is_empty() {
        return Vec::new();
    }

    let last = knot_times.len() - 1;
    raw_precompute_brackets(knot_times, query_times)
        .into_iter()
        .map(|(lo, frac)| BracketIndex {
            lo,
            hi: (lo + 1).min(last),
            frac,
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

pub(super) fn lerp_vec3(bracket: &BracketIndex, vectors: &[[f64; 3]]) -> [f64; 3] {
    raw_lerp_vec3(&vectors[bracket.lo], &vectors[bracket.hi], bracket.frac)
}

pub(super) fn lerp_rotation(
    bracket: &BracketIndex,
    rotations: &[[[f64; 3]; 3]],
    out: &mut [[f64; 3]; 3],
) {
    *out = raw_lerp_mat3(&rotations[bracket.lo], &rotations[bracket.hi], bracket.frac);
}

#[cfg(test)]
mod tests {
    use super::{BracketIndex, lerp_rotation, lerp_state, precompute_brackets};

    #[test]
    fn brackets_snap_to_exact_knot() {
        let brackets = precompute_brackets(&[10.0], &[0.0, 10.0, 20.0]);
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
        let brackets = precompute_brackets(&[5.0], &[0.0, 10.0, 20.0]);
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
    fn brackets_clamp_at_boundaries() {
        let brackets = precompute_brackets(&[-5.0, 25.0], &[0.0, 10.0, 20.0]);
        assert_eq!(
            brackets,
            vec![
                BracketIndex {
                    lo: 0,
                    hi: 1,
                    frac: 0.0,
                },
                BracketIndex {
                    lo: 1,
                    hi: 2,
                    frac: 1.0,
                },
            ]
        );
    }

    #[test]
    fn brackets_handle_single_knot() {
        let brackets = precompute_brackets(&[-5.0, 0.0, 5.0], &[0.0]);
        assert_eq!(
            brackets,
            vec![
                BracketIndex {
                    lo: 0,
                    hi: 0,
                    frac: 0.0,
                },
                BracketIndex {
                    lo: 0,
                    hi: 0,
                    frac: 0.0,
                },
                BracketIndex {
                    lo: 0,
                    hi: 0,
                    frac: 1.0,
                },
            ]
        );
    }

    #[test]
    fn state_and_rotation_lerp_use_bracket_fields() {
        let bracket = BracketIndex {
            lo: 0,
            hi: 1,
            frac: 0.25,
        };
        let states_flat = [0.0, 10.0, 20.0, 40.0, 50.0, 60.0];
        let mut state = [0.0; 3];
        lerp_state(&bracket, &states_flat, 3, &mut state);
        assert_eq!(state, [10.0, 20.0, 30.0]);

        let rotations = [
            [[0.0, 0.0, 0.0], [0.0, 2.0, 0.0], [0.0, 0.0, 4.0]],
            [[4.0, 0.0, 0.0], [0.0, 6.0, 0.0], [0.0, 0.0, 8.0]],
        ];
        let mut rotation = [[0.0; 3]; 3];
        lerp_rotation(&bracket, &rotations, &mut rotation);
        assert_eq!(rotation[0][0], 1.0);
        assert_eq!(rotation[1][1], 3.0);
        assert_eq!(rotation[2][2], 5.0);
    }
}
