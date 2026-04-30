use crate::{
    dynamics::{
        events::{MapSection, SectionHit, SurfaceEvent, event_crossed},
        integrators::utils::hermite_eval_dense,
    },
    math::numerics::interpolation::{hermite_derivative_scalar, hermite_scalar},
    runtime::errors::{LeibnizError, LeibnizResult},
};

const STATE_DIM: usize = 6;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SampleInterpolation {
    Linear,
    Cubic,
}

#[derive(Debug, Clone, Copy)]
pub struct SynodicDetectionSpec {
    pub projection: [usize; 2],
    pub interpolation: SampleInterpolation,
    pub segment_refine: usize,
    pub tol_on_surface: f64,
    pub dedup_time_tol: f64,
    pub dedup_point_tol: f64,
    pub max_hits_per_trajectory: Option<usize>,
    pub newton_max_iter: usize,
}

impl Default for SynodicDetectionSpec {
    fn default() -> Self {
        Self {
            projection: [1, 4], // (y, vy)
            interpolation: SampleInterpolation::Linear,
            segment_refine: 0,
            tol_on_surface: 1.0e-12,
            dedup_time_tol: 1.0e-9,
            dedup_point_tol: 1.0e-12,
            max_hits_per_trajectory: None,
            newton_max_iter: 4,
        }
    }
}

impl SynodicDetectionSpec {
    pub fn validate(self) -> LeibnizResult<Self> {
        for &idx in &self.projection {
            if idx >= STATE_DIM {
                return Err(LeibnizError::validation(format!(
                    "projection index {idx} is out of range for 6D synodic states"
                )));
            }
        }
        if !self.tol_on_surface.is_finite() || self.tol_on_surface < 0.0 {
            return Err(LeibnizError::validation(
                "tol_on_surface must be finite and >= 0",
            ));
        }
        if !self.dedup_time_tol.is_finite() || self.dedup_time_tol < 0.0 {
            return Err(LeibnizError::validation(
                "dedup_time_tol must be finite and >= 0",
            ));
        }
        if !self.dedup_point_tol.is_finite() || self.dedup_point_tol < 0.0 {
            return Err(LeibnizError::validation(
                "dedup_point_tol must be finite and >= 0",
            ));
        }
        Ok(self)
    }
}

#[derive(Debug, Clone, Copy)]
pub struct TrajectorySamples<'a> {
    pub times: &'a [f64],
    pub states: &'a [[f64; STATE_DIM]],
    pub trajectory_index: usize,
}

#[derive(Debug, Clone, Copy)]
struct CandidateHit {
    seg_order: usize,
    time: f64,
    state: [f64; STATE_DIM],
}

fn direction_code(event: &SurfaceEvent) -> i32 {
    match event.direction() {
        Some(v) => i32::from(v),
        None => 0,
    }
}

fn project_state(state: &[f64; STATE_DIM], projection: [usize; 2]) -> [f64; 2] {
    [state[projection[0]], state[projection[1]]]
}

fn compute_event_values(
    event: &SurfaceEvent,
    times: &[f64],
    states: &[[f64; STATE_DIM]],
) -> LeibnizResult<Vec<f64>> {
    if times.len() != states.len() {
        return Err(LeibnizError::validation(
            "times and states must have the same length",
        ));
    }
    Ok(times
        .iter()
        .zip(states.iter())
        .map(|(&t, y)| event.eval(t, y))
        .collect())
}

fn on_surface_indices(g_all: &[f64], tol: f64, direction: i32) -> Vec<usize> {
    if g_all.len() < 2 {
        return Vec::new();
    }
    let mut out = Vec::new();
    for k in 0..(g_all.len() - 1) {
        let gk = g_all[k];
        if gk.abs() >= tol {
            continue;
        }
        let accept = match direction {
            0 => true,
            1 => {
                let cond_next = g_all[k + 1] >= 0.0;
                let cond_prev = k > 0 && g_all[k - 1] <= 0.0;
                cond_next || cond_prev
            }
            _ => {
                let cond_next = g_all[k + 1] <= 0.0;
                let cond_prev = k > 0 && g_all[k - 1] >= 0.0;
                cond_next || cond_prev
            }
        };
        if accept {
            out.push(k);
        }
    }
    out
}

fn crossing_indices_and_alpha(
    g0: &[f64],
    g1: &[f64],
    on_mask: &[bool],
    direction: i32,
) -> (Vec<usize>, Vec<f64>) {
    let mut idx = Vec::new();
    let mut alpha = Vec::new();

    for k in 0..g0.len() {
        if on_mask[k] {
            continue;
        }
        if !event_crossed(g0[k], g1[k], direction) {
            continue;
        }
        idx.push(k);
        let denom = g0[k] - g1[k];
        let a = if denom == 0.0 {
            0.5
        } else {
            (g0[k] / denom).clamp(0.0, 1.0)
        };
        alpha.push(a);
    }
    (idx, alpha)
}

fn scalar_segment_slopes(times: &[f64], values: &[f64], k: usize) -> Option<(f64, f64)> {
    if k + 1 >= times.len() {
        return None;
    }
    let dt_seg = times[k + 1] - times[k];
    if dt_seg <= 0.0 {
        return None;
    }
    let d0 = if k > 0 {
        let denom = times[k + 1] - times[k - 1];
        if denom == 0.0 {
            return None;
        }
        (values[k + 1] - values[k - 1]) / denom
    } else {
        (values[k + 1] - values[k]) / dt_seg
    };
    let d1 = if (k + 2) < times.len() {
        let denom = times[k + 2] - times[k];
        if denom == 0.0 {
            return None;
        }
        (values[k + 2] - values[k]) / denom
    } else {
        (values[k + 1] - values[k]) / dt_seg
    };
    Some((d0, d1))
}

fn state_segment_slopes(
    times: &[f64],
    states: &[[f64; STATE_DIM]],
    k: usize,
) -> Option<([f64; STATE_DIM], [f64; STATE_DIM])> {
    if k == 0 || (k + 2) >= times.len() {
        return None;
    }
    let denom0 = times[k + 1] - times[k - 1];
    let denom1 = times[k + 2] - times[k];
    if denom0 == 0.0 || denom1 == 0.0 {
        return None;
    }
    let mut d0 = [0.0; STATE_DIM];
    let mut d1 = [0.0; STATE_DIM];
    for i in 0..STATE_DIM {
        d0[i] = (states[k + 1][i] - states[k - 1][i]) / denom0;
        d1[i] = (states[k + 2][i] - states[k][i]) / denom1;
    }
    Some((d0, d1))
}

fn linear_candidate(
    times: &[f64],
    states: &[[f64; STATE_DIM]],
    k: usize,
    alpha: f64,
) -> CandidateHit {
    let t = (1.0 - alpha) * times[k] + alpha * times[k + 1];
    let mut state = [0.0; STATE_DIM];
    for i in 0..STATE_DIM {
        state[i] = states[k][i] + alpha * (states[k + 1][i] - states[k][i]);
    }
    CandidateHit {
        seg_order: k,
        time: t,
        state,
    }
}

fn cubic_candidate(
    times: &[f64],
    states: &[[f64; STATE_DIM]],
    g_all: &[f64],
    k: usize,
    alpha: f64,
    s_min: f64,
    s_max: f64,
    max_iter: usize,
) -> CandidateHit {
    let dt = times[k + 1] - times[k];
    let mut s = alpha;

    if let Some((dg0, dg1)) = scalar_segment_slopes(times, g_all, k) {
        for _ in 0..max_iter {
            let f = hermite_scalar(s, g_all[k], g_all[k + 1], dg0, dg1, dt);
            let df = hermite_derivative_scalar(s, g_all[k], g_all[k + 1], dg0, dg1, dt);
            if df == 0.0 {
                break;
            }
            s -= f / df;
            if s <= s_min {
                s = s_min;
                break;
            }
            if s >= s_max {
                s = s_max;
                break;
            }
        }
    }

    let t = (1.0 - s) * times[k] + s * times[k + 1];
    let mut state = [0.0; STATE_DIM];
    if let Some((dx0, dx1)) = state_segment_slopes(times, states, k) {
        hermite_eval_dense(&states[k], &dx0, &states[k + 1], &dx1, s, dt, &mut state);
    } else {
        for i in 0..STATE_DIM {
            state[i] = states[k][i] + s * (states[k + 1][i] - states[k][i]);
        }
    }

    CandidateHit {
        seg_order: k,
        time: t,
        state,
    }
}

fn order_and_dedup_hits(
    mut candidates: Vec<CandidateHit>,
    projection: [usize; 2],
    dedup_time_tol: f64,
    dedup_point_tol: f64,
    max_hits_per_trajectory: Option<usize>,
    trajectory_index: usize,
) -> Vec<SectionHit> {
    candidates.sort_by(|a, b| {
        a.seg_order
            .cmp(&b.seg_order)
            .then_with(|| a.time.total_cmp(&b.time))
    });

    let mut hits: Vec<SectionHit> = Vec::with_capacity(candidates.len());
    for cand in candidates {
        let point2d = project_state(&cand.state, projection);
        if let Some(prev) = hits.last() {
            if (cand.time - prev.time).abs() <= dedup_time_tol {
                continue;
            }
            let du = point2d[0] - prev.point2d[0];
            let dv = point2d[1] - prev.point2d[1];
            if du * du + dv * dv <= dedup_point_tol * dedup_point_tol {
                continue;
            }
        }

        hits.push(SectionHit {
            time: cand.time,
            state: cand.state.to_vec(),
            point2d,
            trajectory_index,
        });
        if let Some(limit) = max_hits_per_trajectory
            && hits.len() >= limit
        {
            break;
        }
    }
    hits
}

fn detect_with_segment_refine(
    times: &[f64],
    states: &[[f64; STATE_DIM]],
    g_all: &[f64],
    event: &SurfaceEvent,
    spec: SynodicDetectionSpec,
    trajectory_index: usize,
) -> Vec<SectionHit> {
    let direction = direction_code(event);
    let subdivisions = spec.segment_refine;
    if subdivisions == 0 || times.len() < 2 {
        return Vec::new();
    }

    let mut candidates = Vec::new();
    let step = 1.0 / (subdivisions as f64 + 1.0);

    for k in 0..(times.len() - 1) {
        let t0 = times[k];
        let t1 = times[k + 1];
        let dt = t1 - t0;
        if dt <= 0.0 {
            continue;
        }

        let gk = g_all[k];
        let gk1 = g_all[k + 1];
        let g_slopes = if matches!(spec.interpolation, SampleInterpolation::Cubic) {
            scalar_segment_slopes(times, g_all, k)
        } else {
            None
        };

        let mut accept_left = false;
        if gk.abs() < spec.tol_on_surface {
            accept_left = match direction {
                0 => true,
                1 => gk1 >= 0.0 || (k > 0 && g_all[k - 1] <= 0.0),
                _ => gk1 <= 0.0 || (k > 0 && g_all[k - 1] >= 0.0),
            };
            if accept_left {
                candidates.push(CandidateHit {
                    seg_order: k,
                    time: t0,
                    state: states[k],
                });
            }
        }

        for m in 0..=subdivisions {
            if accept_left && m == 0 {
                continue;
            }
            let s_lo = m as f64 * step;
            let s_hi = (m + 1) as f64 * step;
            if s_hi > 1.0 + 1.0e-15 {
                break;
            }

            let (g_lo, g_hi) = match g_slopes {
                Some((dg0, dg1)) => (
                    hermite_scalar(s_lo, gk, gk1, dg0, dg1, dt),
                    hermite_scalar(s_hi, gk, gk1, dg0, dg1, dt),
                ),
                None => (
                    (1.0 - s_lo) * gk + s_lo * gk1,
                    (1.0 - s_hi) * gk + s_hi * gk1,
                ),
            };

            if !event_crossed(g_lo, g_hi, direction) {
                continue;
            }

            let alpha_local = if g_lo == g_hi {
                0.5
            } else {
                (g_lo / (g_lo - g_hi)).clamp(0.0, 1.0)
            };
            let s = s_lo + alpha_local * (s_hi - s_lo);

            let candidate = match spec.interpolation {
                SampleInterpolation::Linear => {
                    let t = (1.0 - s) * t0 + s * t1;
                    let mut state = [0.0; STATE_DIM];
                    for i in 0..STATE_DIM {
                        state[i] = states[k][i] + s * (states[k + 1][i] - states[k][i]);
                    }
                    CandidateHit {
                        seg_order: k,
                        time: t,
                        state,
                    }
                }
                SampleInterpolation::Cubic => {
                    cubic_candidate(times, states, g_all, k, s, s_lo, s_hi, spec.newton_max_iter)
                }
            };
            candidates.push(candidate);
        }
    }

    order_and_dedup_hits(
        candidates,
        spec.projection,
        spec.dedup_time_tol,
        spec.dedup_point_tol,
        spec.max_hits_per_trajectory,
        trajectory_index,
    )
}

pub fn detect_on_trajectory(
    samples: TrajectorySamples<'_>,
    event: &SurfaceEvent,
    spec: SynodicDetectionSpec,
) -> LeibnizResult<Vec<SectionHit>> {
    spec.validate()?;
    if samples.times.len() != samples.states.len() {
        return Err(LeibnizError::validation(
            "times and states must have the same length",
        ));
    }
    if samples.times.len() < 2 {
        return Ok(Vec::new());
    }

    let g_all = compute_event_values(event, samples.times, samples.states)?;

    if spec.segment_refine > 0 {
        return Ok(detect_with_segment_refine(
            samples.times,
            samples.states,
            &g_all,
            event,
            spec,
            samples.trajectory_index,
        ));
    }

    let direction = direction_code(event);
    let mut on_mask = vec![false; samples.times.len() - 1];
    let on_idx = on_surface_indices(&g_all, spec.tol_on_surface, direction);
    for &k in &on_idx {
        on_mask[k] = true;
    }

    let g0 = &g_all[..g_all.len() - 1];
    let g1 = &g_all[1..];
    let (cr_idx, alpha) = crossing_indices_and_alpha(g0, g1, &on_mask, direction);

    let mut candidates = Vec::with_capacity(on_idx.len() + cr_idx.len());
    for &k in &on_idx {
        candidates.push(CandidateHit {
            seg_order: k,
            time: samples.times[k],
            state: samples.states[k],
        });
    }
    for (&k, &a) in cr_idx.iter().zip(alpha.iter()) {
        let cand = match spec.interpolation {
            SampleInterpolation::Linear => linear_candidate(samples.times, samples.states, k, a),
            SampleInterpolation::Cubic => cubic_candidate(
                samples.times,
                samples.states,
                &g_all,
                k,
                a,
                0.0,
                1.0,
                spec.newton_max_iter,
            ),
        };
        candidates.push(cand);
    }

    Ok(order_and_dedup_hits(
        candidates,
        spec.projection,
        spec.dedup_time_tol,
        spec.dedup_point_tol,
        spec.max_hits_per_trajectory,
        samples.trajectory_index,
    ))
}

pub fn detect_trajectories(
    trajectories: &[TrajectorySamples<'_>],
    event: &SurfaceEvent,
    spec: SynodicDetectionSpec,
) -> LeibnizResult<Vec<SectionHit>> {
    let mut all_hits = Vec::new();
    for &samples in trajectories {
        all_hits.extend(detect_on_trajectory(samples, event, spec)?);
    }
    Ok(all_hits)
}

pub fn section_from_hits(hits: &[SectionHit], labels: (String, String)) -> MapSection {
    MapSection {
        points: hits.iter().map(|hit| hit.point2d).collect(),
        states: hits.iter().map(|hit| hit.state.clone()).collect(),
        times: Some(hits.iter().map(|hit| hit.time).collect()),
        labels,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn x_plane() -> SurfaceEvent {
        SurfaceEvent::AffinePlane {
            normal: vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            offset: 0.0,
            direction: None,
        }
    }

    #[test]
    fn linear_detection_finds_single_crossing() {
        let times = [0.0, 1.0];
        let states = [
            [-1.0, 2.0, 0.0, 0.0, 3.0, 0.0],
            [1.0, 4.0, 0.0, 0.0, 5.0, 0.0],
        ];
        let hits = detect_on_trajectory(
            TrajectorySamples {
                times: &times,
                states: &states,
                trajectory_index: 7,
            },
            &x_plane(),
            SynodicDetectionSpec {
                projection: [1, 4],
                ..Default::default()
            },
        )
        .unwrap();

        assert_eq!(hits.len(), 1);
        assert!((hits[0].time - 0.5).abs() < 1.0e-14);
        assert_eq!(hits[0].trajectory_index, 7);
        assert!((hits[0].point2d[0] - 3.0).abs() < 1.0e-14);
        assert!((hits[0].point2d[1] - 4.0).abs() < 1.0e-14);
    }

    #[test]
    fn on_surface_point_is_reported_once() {
        let times = [0.0, 1.0, 2.0];
        let states = [
            [0.0, 1.0, 0.0, 0.0, 2.0, 0.0],
            [1.0, 2.0, 0.0, 0.0, 3.0, 0.0],
            [2.0, 3.0, 0.0, 0.0, 4.0, 0.0],
        ];
        let hits = detect_on_trajectory(
            TrajectorySamples {
                times: &times,
                states: &states,
                trajectory_index: 0,
            },
            &x_plane(),
            SynodicDetectionSpec::default(),
        )
        .unwrap();

        assert_eq!(hits.len(), 1);
        assert!((hits[0].time - 0.0).abs() < 1.0e-14);
    }
}
