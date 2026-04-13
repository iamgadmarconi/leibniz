use std::collections::{BTreeMap, HashMap};

use crate::{
    math::numerics::math::{norm3, sub3},
    mission::spacecraft::{FrameSpec, SpacecraftState, TimeTag},
    runtime::errors::LeibnizResult,
};

/// Squared distance between two 2D points (for comparison with radius_squared).
#[inline]
fn dist_sq_2d(a: [f64; 2], b: [f64; 2]) -> f64 {
    norm3([a[0] - b[0], a[1] - b[1], 0.0]).powi(2)
}
use crate::dynamics::transfers::types::{
    TransferArcSummary, TransferCandidate, TransferDiagnostics, TransferKind,
};

#[derive(Debug, Clone)]
pub(crate) struct ManifoldConnectionsBackendRequest {
    pub source_points: Vec<[f64; 2]>,
    pub target_points: Vec<[f64; 2]>,
    pub source_states: Vec<[f64; 6]>,
    pub target_states: Vec<[f64; 6]>,
    pub source_times: Vec<f64>,
    pub target_times: Vec<f64>,
    pub source_frame_names: Vec<String>,
    pub target_frame_names: Vec<String>,
    pub source_trajectory_indices: Vec<usize>,
    pub target_trajectory_indices: Vec<usize>,
    pub eps2d: f64,
    pub delta_v_tol: f64,
    pub ballistic_tol: f64,
}

#[derive(Debug, Clone)]
pub(crate) struct ManifoldConnectionsBackendResponse {
    pub candidates: Vec<TransferCandidate>,
    pub diagnostics: TransferDiagnostics,
}

#[derive(Debug, Clone, Copy)]
struct RefinedPair {
    point2d: [f64; 2],
    source_index0: usize,
    source_index1: usize,
    target_index0: usize,
    target_index1: usize,
    sval: f64,
    tval: f64,
    valid: bool,
}

pub(crate) fn run_backend(
    request: &ManifoldConnectionsBackendRequest,
) -> LeibnizResult<ManifoldConnectionsBackendResponse> {
    if request.source_points.is_empty() || request.target_points.is_empty() {
        return Ok(ManifoldConnectionsBackendResponse {
            candidates: Vec::new(),
            diagnostics: TransferDiagnostics::default(),
        });
    }

    let pairs_arr = radius_pairs_2d(
        &request.source_points,
        &request.target_points,
        request.eps2d,
    );
    if pairs_arr.is_empty() {
        return Ok(ManifoldConnectionsBackendResponse {
            candidates: Vec::new(),
            diagnostics: TransferDiagnostics::default(),
        });
    }

    let pairs = mutual_best_pairs(&pairs_arr, &request.source_points, &request.target_points);
    if pairs.is_empty() {
        return Ok(ManifoldConnectionsBackendResponse {
            candidates: Vec::new(),
            diagnostics: TransferDiagnostics::default(),
        });
    }

    let source_nn = nearest_neighbor_2d(&request.source_points);
    let target_nn = nearest_neighbor_2d(&request.target_points);
    let refined = refine_pairs_on_section(
        &request.source_points,
        &request.target_points,
        &pairs,
        &source_nn,
        &target_nn,
    );

    let mut candidates = Vec::new();
    for (pair_index, pair) in pairs.iter().enumerate() {
        let source_idx = pair[0];
        let target_idx = pair[1];
        let refined_pair = refined[pair_index];

        let (source_state, target_state, source_time, target_time, point2d) = if refined_pair.valid
            && refined_pair.source_index0 != refined_pair.source_index1
            && refined_pair.target_index0 != refined_pair.target_index1
        {
            (
                lerp_state(
                    &request.source_states[refined_pair.source_index0],
                    &request.source_states[refined_pair.source_index1],
                    refined_pair.sval,
                ),
                lerp_state(
                    &request.target_states[refined_pair.target_index0],
                    &request.target_states[refined_pair.target_index1],
                    refined_pair.tval,
                ),
                lerp_scalar(
                    request.source_times[refined_pair.source_index0],
                    request.source_times[refined_pair.source_index1],
                    refined_pair.sval,
                ),
                lerp_scalar(
                    request.target_times[refined_pair.target_index0],
                    request.target_times[refined_pair.target_index1],
                    refined_pair.tval,
                ),
                refined_pair.point2d,
            )
        } else {
            (
                request.source_states[source_idx],
                request.target_states[target_idx],
                request.source_times[source_idx],
                request.target_times[target_idx],
                request.source_points[source_idx],
            )
        };

        let delta_v = velocity_delta_norm(&source_state, &target_state);
        if delta_v > request.delta_v_tol {
            continue;
        }

        candidates.push(TransferCandidate {
            kind: if delta_v <= request.ballistic_tol {
                TransferKind::Ballistic
            } else {
                TransferKind::Impulsive
            },
            delta_v,
            point2d: Some(point2d),
            source: TransferArcSummary {
                state: spacecraft_state_from_section_hit(
                    source_state,
                    source_time,
                    &request.source_frame_names[source_idx],
                )?,
                trajectory_index: request.source_trajectory_indices[source_idx],
                sample_index: Some(source_idx),
            },
            target: TransferArcSummary {
                state: spacecraft_state_from_section_hit(
                    target_state,
                    target_time,
                    &request.target_frame_names[target_idx],
                )?,
                trajectory_index: request.target_trajectory_indices[target_idx],
                sample_index: Some(target_idx),
            },
        });
    }

    candidates.sort_by(|left, right| left.delta_v.total_cmp(&right.delta_v));

    let mut metadata = BTreeMap::new();
    metadata.insert("pairs_considered".to_string(), pairs_arr.len());
    metadata.insert("accepted".to_string(), candidates.len());

    Ok(ManifoldConnectionsBackendResponse {
        candidates,
        diagnostics: TransferDiagnostics { metadata },
    })
}

fn spacecraft_state_from_section_hit(
    state: [f64; 6],
    time: f64,
    frame_name: &str,
) -> LeibnizResult<SpacecraftState> {
    SpacecraftState::translational(
        TimeTag::Nondimensional(time),
        FrameSpec::rotating_nondimensional(frame_name.to_string()),
        [state[0], state[1], state[2]],
        [state[3], state[4], state[5]],
    )
}

fn radius_pairs_2d(query: &[[f64; 2]], reference: &[[f64; 2]], radius: f64) -> Vec<[usize; 2]> {
    let radius_squared = radius * radius;
    let mut pairs = Vec::new();
    for (i, query_point) in query.iter().enumerate() {
        for (j, reference_point) in reference.iter().enumerate() {
            if dist_sq_2d(*query_point, *reference_point) <= radius_squared {
                pairs.push([i, j]);
            }
        }
    }
    pairs
}

fn mutual_best_pairs(
    pairs: &[[usize; 2]],
    source_points: &[[f64; 2]],
    target_points: &[[f64; 2]],
) -> Vec<[usize; 2]> {
    let mut best_for_source: HashMap<usize, (f64, usize)> = HashMap::new();
    let mut best_for_target: HashMap<usize, (f64, usize)> = HashMap::new();

    for pair in pairs {
        let source_idx = pair[0];
        let target_idx = pair[1];
        let distance_squared = dist_sq_2d(source_points[source_idx], target_points[target_idx]);

        match best_for_source.get(&source_idx) {
            Some((best_distance, _)) if *best_distance <= distance_squared => {}
            _ => {
                best_for_source.insert(source_idx, (distance_squared, target_idx));
            }
        }
        match best_for_target.get(&target_idx) {
            Some((best_distance, _)) if *best_distance <= distance_squared => {}
            _ => {
                best_for_target.insert(target_idx, (distance_squared, source_idx));
            }
        }
    }

    let mut filtered = Vec::new();
    for (&source_idx, &(source_distance, target_idx)) in &best_for_source {
        if let Some(&(target_distance, matched_source_idx)) = best_for_target.get(&target_idx)
            && matched_source_idx == source_idx
            && source_distance == target_distance
        {
            filtered.push([source_idx, target_idx]);
        }
    }
    filtered
}

fn nearest_neighbor_2d(points: &[[f64; 2]]) -> Vec<usize> {
    let mut neighbors = vec![usize::MAX; points.len()];
    for (i, point) in points.iter().enumerate() {
        let mut best_distance = f64::INFINITY;
        let mut best_index = usize::MAX;
        for (j, other) in points.iter().enumerate() {
            if i == j {
                continue;
            }
            let distance_squared = dist_sq_2d(*point, *other);
            if distance_squared < best_distance {
                best_distance = distance_squared;
                best_index = j;
            }
        }
        neighbors[i] = best_index;
    }
    neighbors
}

fn refine_pairs_on_section(
    source_points: &[[f64; 2]],
    target_points: &[[f64; 2]],
    pairs: &[[usize; 2]],
    source_nn: &[usize],
    target_nn: &[usize],
) -> Vec<RefinedPair> {
    let mut refined = Vec::with_capacity(pairs.len());
    for pair in pairs {
        let source_idx = pair[0];
        let target_idx = pair[1];
        let source_neighbor = source_nn[source_idx];
        let target_neighbor = target_nn[target_idx];

        if source_neighbor == usize::MAX
            || target_neighbor == usize::MAX
            || source_neighbor == source_idx
            || target_neighbor == target_idx
        {
            refined.push(RefinedPair {
                point2d: source_points[source_idx],
                source_index0: source_idx,
                source_index1: source_idx,
                target_index0: target_idx,
                target_index1: target_idx,
                sval: 0.0,
                tval: 0.0,
                valid: false,
            });
            continue;
        }

        let (sval, tval, source_point, target_point) = closest_points_on_segments_2d(
            source_points[source_idx],
            source_points[source_neighbor],
            target_points[target_idx],
            target_points[target_neighbor],
        );

        refined.push(RefinedPair {
            point2d: [
                0.5 * (source_point[0] + target_point[0]),
                0.5 * (source_point[1] + target_point[1]),
            ],
            source_index0: source_idx,
            source_index1: source_neighbor,
            target_index0: target_idx,
            target_index1: target_neighbor,
            sval,
            tval,
            valid: true,
        });
    }
    refined
}

fn closest_points_on_segments_2d(
    source_start: [f64; 2],
    source_end: [f64; 2],
    target_start: [f64; 2],
    target_end: [f64; 2],
) -> (f64, f64, [f64; 2], [f64; 2]) {
    let ux = source_end[0] - source_start[0];
    let uy = source_end[1] - source_start[1];
    let vx = target_end[0] - target_start[0];
    let vy = target_end[1] - target_start[1];
    let wx = source_start[0] - target_start[0];
    let wy = source_start[1] - target_start[1];

    let a = ux * ux + uy * uy;
    let b = ux * vx + uy * vy;
    let c = vx * vx + vy * vy;
    let d = ux * wx + uy * wy;
    let e = vx * wx + vy * wy;

    let denominator = a * c - b * b;
    let mut s = 0.0;
    let mut t = 0.0;
    if denominator > 0.0 {
        s = (b * e - c * d) / denominator;
        t = (a * e - b * d) / denominator;
    }

    if s < 0.0 {
        s = 0.0;
        if c > 0.0 {
            t = e / c;
        }
    } else if s > 1.0 {
        s = 1.0;
        if c > 0.0 {
            t = (e + b) / c;
        }
    }

    if t < 0.0 {
        t = 0.0;
        if a > 0.0 {
            s = (-d / a).clamp(0.0, 1.0);
        }
    } else if t > 1.0 {
        t = 1.0;
        if a > 0.0 {
            s = ((b - d) / a).clamp(0.0, 1.0);
        }
    }

    let source_point = [source_start[0] + s * ux, source_start[1] + s * uy];
    let target_point = [target_start[0] + t * vx, target_start[1] + t * vy];
    (s, t, source_point, target_point)
}

fn lerp_state(start: &[f64; 6], end: &[f64; 6], alpha: f64) -> [f64; 6] {
    let mut out = [0.0; 6];
    for index in 0..6 {
        out[index] = (1.0 - alpha) * start[index] + alpha * end[index];
    }
    out
}

fn lerp_scalar(start: f64, end: f64, alpha: f64) -> f64 {
    (1.0 - alpha) * start + alpha * end
}

fn velocity_delta_norm(source_state: &[f64; 6], target_state: &[f64; 6]) -> f64 {
    let v_src = [source_state[3], source_state[4], source_state[5]];
    let v_tgt = [target_state[3], target_state[4], target_state[5]];
    norm3(sub3(v_src, v_tgt))
}

#[cfg(test)]
mod tests {
    use super::{ManifoldConnectionsBackendRequest, run_backend};
    use crate::dynamics::transfers::types::TransferKind;

    #[test]
    fn backend_finds_ballistic_candidate_from_close_sections() {
        let request = ManifoldConnectionsBackendRequest {
            source_points: vec![[0.0, 0.0], [1.0, 0.0]],
            target_points: vec![[0.01, 0.0], [2.0, 0.0]],
            source_states: vec![
                [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
                [1.0, 0.0, 0.0, 0.0, 1.5, 0.0],
            ],
            target_states: vec![
                [0.01, 0.0, 0.0, 0.0, 1.0 + 1.0e-9, 0.0],
                [2.0, 0.0, 0.0, 0.0, 3.0, 0.0],
            ],
            source_times: vec![0.0, 1.0],
            target_times: vec![0.0, 1.0],
            source_frame_names: vec!["EM_ROT".into(), "EM_ROT".into()],
            target_frame_names: vec!["EM_ROT".into(), "EM_ROT".into()],
            source_trajectory_indices: vec![0, 0],
            target_trajectory_indices: vec![1, 1],
            eps2d: 0.05,
            delta_v_tol: 1.0e-3,
            ballistic_tol: 1.0e-6,
        };
        let response = run_backend(&request).unwrap();
        assert_eq!(response.candidates.len(), 1);
        assert_eq!(response.candidates[0].kind, TransferKind::Ballistic);
        assert_eq!(
            response
                .diagnostics
                .metadata
                .get("pairs_considered")
                .copied(),
            Some(1)
        );
    }
}
