use crate::{
    dynamics::{
        events::{
            CrossingDirection, MapSection, SectionHit, StateProjection2, SurfaceEvent,
            event_crossed,
        },
        integrators::utils::hermite_eval_dense,
    },
    math::numerics::interpolation::{hermite_derivative_scalar, hermite_scalar},
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        validation::{require_all_finite, require_strictly_increasing},
    },
};

const STATE_DIM: usize = 6;

/// Maximum number of internal refinement points requested for one trajectory segment.
///
/// A cubic Hermite event interpolant has at most three real roots per segment;
/// 1,024 refinement windows leave substantial resolution margin without allowing
/// a request to amplify work without bound.
pub const MAX_SEGMENT_REFINE: usize = 1_024;

/// Maximum Newton corrections used to refine one cubic event candidate.
///
/// Sixty-four iterations exceed the useful convergence depth of `f64` while
/// keeping a non-convergent candidate bounded.
pub const MAX_NEWTON_ITERATIONS: usize = 64;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SampleInterpolation {
    Linear,
    Cubic,
}

#[derive(Debug, Clone, Copy)]
pub struct SynodicDetectionSpec {
    projection: StateProjection2,
    pub interpolation: SampleInterpolation,
    pub segment_refine: usize,
    pub tol_on_surface: f64,
    pub dedup_time_tol: f64,
    pub dedup_point_tol: f64,
    pub max_hits_per_trajectory: Option<usize>,
    pub newton_max_iter: usize,
}

impl SynodicDetectionSpec {
    pub fn new(projection: StateProjection2) -> LeibnizResult<Self> {
        if projection.expected_dim() != STATE_DIM {
            return Err(LeibnizError::dimension_mismatch(
                "synodic state projection",
                STATE_DIM,
                projection.expected_dim(),
            ));
        }
        Ok(Self {
            projection,
            interpolation: SampleInterpolation::Linear,
            segment_refine: 0,
            tol_on_surface: 1.0e-12,
            dedup_time_tol: 1.0e-9,
            dedup_point_tol: 1.0e-12,
            max_hits_per_trajectory: None,
            newton_max_iter: 4,
        })
    }

    pub const fn projection(self) -> StateProjection2 {
        self.projection
    }

    pub fn validate(self) -> LeibnizResult<Self> {
        self.validate_for_dim(STATE_DIM)?;
        Ok(self)
    }

    fn validate_for_dim(self, expected_dim: usize) -> LeibnizResult<ValidatedSynodicDetectionSpec> {
        if self.projection.expected_dim() != expected_dim {
            return Err(LeibnizError::dimension_mismatch(
                "synodic state projection",
                expected_dim,
                self.projection.expected_dim(),
            ));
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
        if self.segment_refine > MAX_SEGMENT_REFINE {
            return Err(LeibnizError::validation(format!(
                "segment_refine must be <= {MAX_SEGMENT_REFINE}"
            )));
        }
        if self.newton_max_iter == 0 {
            return Err(LeibnizError::validation(
                "newton_max_iter must be greater than zero",
            ));
        }
        if self.newton_max_iter > MAX_NEWTON_ITERATIONS {
            return Err(LeibnizError::validation(format!(
                "newton_max_iter must be <= {MAX_NEWTON_ITERATIONS}"
            )));
        }
        if matches!(self.max_hits_per_trajectory, Some(0)) {
            return Err(LeibnizError::validation(
                "max_hits_per_trajectory must be greater than zero when provided",
            ));
        }
        Ok(ValidatedSynodicDetectionSpec {
            projection: self.projection,
            interpolation: self.interpolation,
            segment_refine: self.segment_refine,
            tol_on_surface: self.tol_on_surface,
            dedup_time_tol: self.dedup_time_tol,
            dedup_point_tol: self.dedup_point_tol,
            max_hits_per_trajectory: self.max_hits_per_trajectory,
            newton_max_iter: self.newton_max_iter,
        })
    }
}

#[derive(Debug, Clone, Copy)]
struct ValidatedSynodicDetectionSpec {
    projection: StateProjection2,
    interpolation: SampleInterpolation,
    segment_refine: usize,
    tol_on_surface: f64,
    dedup_time_tol: f64,
    dedup_point_tol: f64,
    max_hits_per_trajectory: Option<usize>,
    newton_max_iter: usize,
}

impl ValidatedSynodicDetectionSpec {
    fn validate_work_for_samples(self, sample_count: usize) -> LeibnizResult<()> {
        let segment_count = sample_count.saturating_sub(1);
        let candidate_windows = self
            .segment_refine
            .checked_add(1)
            .and_then(|windows_per_segment| segment_count.checked_mul(windows_per_segment))
            .ok_or_else(|| {
                LeibnizError::validation("synodic candidate work budget exceeds usize")
            })?;

        if matches!(self.interpolation, SampleInterpolation::Cubic) {
            candidate_windows
                .checked_mul(self.newton_max_iter)
                .ok_or_else(|| {
                    LeibnizError::validation("synodic Newton work budget exceeds usize")
                })?;
        }
        Ok(())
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
    time: f64,
    state: [f64; STATE_DIM],
}

struct BoundedHitCollector {
    hits: Vec<SectionHit>,
    projection: StateProjection2,
    dedup_time_tol: f64,
    dedup_point_tol: f64,
    max_hits: Option<usize>,
    trajectory_index: usize,
}

impl BoundedHitCollector {
    fn new(spec: ValidatedSynodicDetectionSpec, trajectory_index: usize) -> Self {
        Self {
            hits: Vec::new(),
            projection: spec.projection,
            dedup_time_tol: spec.dedup_time_tol,
            dedup_point_tol: spec.dedup_point_tol,
            max_hits: spec.max_hits_per_trajectory,
            trajectory_index,
        }
    }

    fn is_full(&self) -> bool {
        self.max_hits.is_some_and(|limit| self.hits.len() >= limit)
    }

    fn push(&mut self, candidate: CandidateHit) -> LeibnizResult<bool> {
        if self.is_full() {
            return Ok(true);
        }

        let point2d = self.projection.project(&candidate.state)?;
        if let Some(previous) = self.hits.last() {
            if (candidate.time - previous.time).abs() <= self.dedup_time_tol {
                return Ok(false);
            }
            let du = point2d[0] - previous.point2d[0];
            let dv = point2d[1] - previous.point2d[1];
            if du * du + dv * dv <= self.dedup_point_tol * self.dedup_point_tol {
                return Ok(false);
            }
        }

        self.hits.push(SectionHit {
            time: candidate.time,
            state: candidate.state.to_vec(),
            point2d,
            trajectory_index: self.trajectory_index,
        });
        Ok(self.is_full())
    }

    fn finish(self) -> Vec<SectionHit> {
        self.hits
    }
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
    times
        .iter()
        .zip(states.iter())
        .map(|(&t, y)| event.eval(t, y))
        .collect()
}

fn is_on_surface_sample(g_all: &[f64], k: usize, tol: f64, direction: CrossingDirection) -> bool {
    if g_all[k].abs() > tol {
        return false;
    }
    match direction {
        CrossingDirection::Either => true,
        CrossingDirection::Ascending => g_all[k + 1] >= 0.0 || (k > 0 && g_all[k - 1] <= 0.0),
        CrossingDirection::Descending => g_all[k + 1] <= 0.0 || (k > 0 && g_all[k - 1] >= 0.0),
    }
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
    CandidateHit { time: t, state }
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

    CandidateHit { time: t, state }
}

fn detect_with_segment_refine(
    times: &[f64],
    states: &[[f64; STATE_DIM]],
    g_all: &[f64],
    event: &SurfaceEvent,
    spec: ValidatedSynodicDetectionSpec,
    trajectory_index: usize,
) -> LeibnizResult<Vec<SectionHit>> {
    let direction = event.direction();
    let subdivisions = spec.segment_refine;
    if subdivisions == 0 || times.len() < 2 {
        return Ok(Vec::new());
    }

    let mut collector = BoundedHitCollector::new(spec, trajectory_index);
    let window_count = subdivisions.checked_add(1).ok_or_else(|| {
        LeibnizError::validation("synodic segment refinement count exceeds usize")
    })?;
    let step = 1.0 / window_count as f64;

    for k in 0..(times.len() - 1) {
        if collector.is_full() {
            break;
        }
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
        if gk.abs() <= spec.tol_on_surface {
            accept_left = match direction {
                CrossingDirection::Either => true,
                CrossingDirection::Ascending => gk1 >= 0.0 || (k > 0 && g_all[k - 1] <= 0.0),
                CrossingDirection::Descending => gk1 <= 0.0 || (k > 0 && g_all[k - 1] >= 0.0),
            };
            if accept_left {
                let full = collector.push(CandidateHit {
                    time: t0,
                    state: states[k],
                })?;
                if full {
                    break;
                }
            }
        }

        for m in 0..window_count {
            if accept_left && m == 0 {
                continue;
            }
            let s_lo = m as f64 * step;
            let s_hi = (m + 1) as f64 * step;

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
                    CandidateHit { time: t, state }
                }
                SampleInterpolation::Cubic => {
                    cubic_candidate(times, states, g_all, k, s, s_lo, s_hi, spec.newton_max_iter)
                }
            };
            if collector.push(candidate)? {
                break;
            }
        }
    }

    Ok(collector.finish())
}

pub fn detect_on_trajectory(
    samples: TrajectorySamples<'_>,
    event: &SurfaceEvent,
    spec: SynodicDetectionSpec,
) -> LeibnizResult<Vec<SectionHit>> {
    let spec = spec.validate_for_dim(STATE_DIM)?;
    spec.validate_work_for_samples(samples.times.len())?;
    if event.expected_dim() != STATE_DIM {
        return Err(LeibnizError::dimension_mismatch(
            "synodic section surface",
            STATE_DIM,
            event.expected_dim(),
        ));
    }
    if samples.times.len() != samples.states.len() {
        return Err(LeibnizError::validation(
            "times and states must have the same length",
        ));
    }
    require_all_finite(samples.times, "synodic trajectory times")?;
    require_strictly_increasing(samples.times, "synodic trajectory times")?;
    for (index, state) in samples.states.iter().enumerate() {
        require_all_finite(state, &format!("synodic trajectory state {index}"))?;
    }
    if samples.times.len() < 2 {
        return Ok(Vec::new());
    }

    let g_all = compute_event_values(event, samples.times, samples.states)?;

    if spec.segment_refine > 0 {
        return detect_with_segment_refine(
            samples.times,
            samples.states,
            &g_all,
            event,
            spec,
            samples.trajectory_index,
        );
    }

    let direction = event.direction();
    let mut collector = BoundedHitCollector::new(spec, samples.trajectory_index);
    for k in 0..(samples.times.len() - 1) {
        let candidate = if is_on_surface_sample(&g_all, k, spec.tol_on_surface, direction) {
            Some(CandidateHit {
                time: samples.times[k],
                state: samples.states[k],
            })
        } else if event_crossed(g_all[k], g_all[k + 1], direction) {
            let denominator = g_all[k] - g_all[k + 1];
            let alpha = if denominator == 0.0 {
                0.5
            } else {
                (g_all[k] / denominator).clamp(0.0, 1.0)
            };
            Some(match spec.interpolation {
                SampleInterpolation::Linear => {
                    linear_candidate(samples.times, samples.states, k, alpha)
                }
                SampleInterpolation::Cubic => cubic_candidate(
                    samples.times,
                    samples.states,
                    &g_all,
                    k,
                    alpha,
                    0.0,
                    1.0,
                    spec.newton_max_iter,
                ),
            })
        } else {
            None
        };

        if let Some(candidate) = candidate
            && collector.push(candidate)?
        {
            break;
        }
    }
    Ok(collector.finish())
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
        SurfaceEvent::affine_plane(6, vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0], 0.0).unwrap()
    }

    fn detection_spec() -> SynodicDetectionSpec {
        SynodicDetectionSpec::new(StateProjection2::new(6, [1, 4]).unwrap()).unwrap()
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
            detection_spec(),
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
            detection_spec(),
        )
        .unwrap();

        assert_eq!(hits.len(), 1);
        assert!((hits[0].time - 0.0).abs() < 1.0e-14);
    }

    #[test]
    fn malformed_projection_is_rejected_before_event_evaluation() {
        let result = std::panic::catch_unwind(|| StateProjection2::new(STATE_DIM, [1, STATE_DIM]));

        let error = result
            .expect("invalid projection must not panic")
            .expect_err("invalid projection must be rejected");
        assert!(error.to_string().contains("projection axes"));
    }

    #[test]
    fn synodic_detection_rejects_unbounded_work_before_trajectory_scan() {
        let times = [0.0, f64::NAN];
        let states = [[-1.0; STATE_DIM], [1.0; STATE_DIM]];
        let mut spec = detection_spec();
        spec.segment_refine = MAX_SEGMENT_REFINE + 1;

        let error = detect_on_trajectory(
            TrajectorySamples {
                times: &times,
                states: &states,
                trajectory_index: 0,
            },
            &x_plane(),
            spec,
        )
        .expect_err("an oversized refinement budget must be rejected");

        assert!(error.to_string().contains("segment_refine must be <="));
    }

    #[test]
    fn synodic_detection_rejects_excessive_newton_iterations_before_trajectory_scan() {
        let times = [0.0, f64::NAN];
        let states = [[-1.0; STATE_DIM], [1.0; STATE_DIM]];
        let mut spec = detection_spec();
        spec.newton_max_iter = MAX_NEWTON_ITERATIONS + 1;

        let error = detect_on_trajectory(
            TrajectorySamples {
                times: &times,
                states: &states,
                trajectory_index: 0,
            },
            &x_plane(),
            spec,
        )
        .expect_err("an oversized Newton budget must be rejected");

        assert!(error.to_string().contains("newton_max_iter must be <="));
    }

    #[test]
    fn synodic_detection_rejects_overflowing_derived_work_budget() {
        let mut spec = detection_spec();
        spec.interpolation = SampleInterpolation::Cubic;
        spec.segment_refine = MAX_SEGMENT_REFINE;
        spec.newton_max_iter = MAX_NEWTON_ITERATIONS;
        let validated = spec.validate_for_dim(STATE_DIM).unwrap();

        let error = validated
            .validate_work_for_samples(usize::MAX)
            .expect_err("derived trajectory work must use checked arithmetic");

        assert!(error.to_string().contains("work budget exceeds usize"));
    }

    #[test]
    fn segment_refinement_obeys_hit_limit_during_candidate_collection() {
        let times = [0.0, 1.0, 2.0, 3.0, 4.0];
        let states = [
            [-1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [1.0, 1.0, 0.0, 0.0, 1.0, 0.0],
            [-1.0, 2.0, 0.0, 0.0, 2.0, 0.0],
            [1.0, 3.0, 0.0, 0.0, 3.0, 0.0],
            [-1.0, 4.0, 0.0, 0.0, 4.0, 0.0],
        ];
        let mut spec = detection_spec();
        spec.segment_refine = 8;
        spec.max_hits_per_trajectory = Some(1);

        let hits = detect_on_trajectory(
            TrajectorySamples {
                times: &times,
                states: &states,
                trajectory_index: 0,
            },
            &x_plane(),
            spec,
        )
        .unwrap();

        assert_eq!((hits.len(), hits[0].time), (1, 0.5));
    }

    #[test]
    fn nonfinite_or_nonincreasing_history_is_rejected() {
        let states = [[-1.0; STATE_DIM], [1.0; STATE_DIM]];
        let nonfinite_times = [0.0, f64::NAN];
        let nonfinite = detect_on_trajectory(
            TrajectorySamples {
                times: &nonfinite_times,
                states: &states,
                trajectory_index: 0,
            },
            &x_plane(),
            detection_spec(),
        );
        assert!(nonfinite.is_err());

        let decreasing_times = [1.0, 0.0];
        let decreasing = detect_on_trajectory(
            TrajectorySamples {
                times: &decreasing_times,
                states: &states,
                trajectory_index: 0,
            },
            &x_plane(),
            detection_spec(),
        );
        assert!(decreasing.is_err());
    }
}
