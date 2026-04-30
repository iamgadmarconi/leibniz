use std::{fmt, time::Instant};

use rayon::prelude::*;

use super::{Frame, FrameBundle, FrameContext, FrameResult, service::FrameService};
use crate::{
    analysis::observability::run_observed,
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
    },
};

/// Maximum number of trajectories in a single batch frame transform.
pub const MAX_BATCH_FRAME_SIZE: usize = 1_000;

// ---------------------------------------------------------------------------
// Batch item types
// ---------------------------------------------------------------------------

/// One trajectory to transform within a batch.
pub(crate) struct BatchFrameItem {
    pub trajectory_states: Vec<Vec<f64>>,
    pub trajectory_times: Option<Vec<f64>>,
}

/// Result for a single item within a batch frame transform.
pub(crate) enum BatchFrameItemResult {
    Ok(Option<Vec<Vec<f64>>>),
    Err(LeibnizError),
}

impl BatchFrameItemResult {
    pub(crate) fn is_ok(&self) -> bool {
        matches!(self, Self::Ok(..))
    }

    pub(crate) fn is_err(&self) -> bool {
        matches!(self, Self::Err(_))
    }
}

// ---------------------------------------------------------------------------
// Batch request / response
// ---------------------------------------------------------------------------

/// Input for a batch frame transformation.
pub(crate) struct BatchFrameRequest {
    /// Shared body ephemeris (transformed once using the reference trajectory).
    pub body_ephemeris: FrameBundle,
    /// Shared sample times for body ephemeris.
    pub sample_times: Vec<f64>,
    /// Frame to transform into (same for all items).
    pub frame: Frame,
    /// Per-trajectory items.
    pub items: Vec<BatchFrameItem>,
    /// Index of the trajectory that defines the frame (LVLH reference).
    /// For non-LVLH frames, this trajectory is used for body ephemeris
    /// transformation.
    pub reference_index: usize,
}

/// Response from a batch frame transformation.
pub(crate) struct BatchFrameResponse {
    /// Transformed body ephemeris (computed once from the reference trajectory).
    pub body_ephemeris: FrameBundle,
    /// Per-trajectory results in the same order as input items.
    pub trajectory_results: Vec<BatchFrameItemResult>,
    /// Wall-clock time for the entire batch in milliseconds.
    pub wall_time_ms: u64,
}

impl fmt::Debug for BatchFrameResponse {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("BatchFrameResponse")
            .field("n_results", &self.trajectory_results.len())
            .field("wall_time_ms", &self.wall_time_ms)
            .finish()
    }
}

impl BatchFrameResponse {
    pub(crate) fn success_count(&self) -> usize {
        self.trajectory_results.iter().filter(|r| r.is_ok()).count()
    }

    pub(crate) fn failure_count(&self) -> usize {
        self.trajectory_results
            .iter()
            .filter(|r| r.is_err())
            .count()
    }
}

// ---------------------------------------------------------------------------
// Service
// ---------------------------------------------------------------------------

/// Batch frame transform service.
///
/// Transforms N trajectories from one frame to another in parallel using rayon.
/// Body ephemeris is transformed once (from the reference trajectory).
/// Per-trajectory state transforms and ground tracks run in parallel.
pub(crate) struct BatchFrameService;

impl BatchFrameService {
    /// Run a batch frame transform using the global rayon pool.
    pub(crate) fn run(
        ctx: &Context<'_>,
        request: BatchFrameRequest,
        max_threads: Option<usize>,
    ) -> LeibnizResult<BatchFrameResponse> {
        // -- Validation -----------------------------------------------------
        if request.items.is_empty() {
            return Ok(BatchFrameResponse {
                body_ephemeris: request.body_ephemeris,
                trajectory_results: Vec::new(),
                wall_time_ms: 0,
            });
        }
        if request.items.len() > MAX_BATCH_FRAME_SIZE {
            return Err(LeibnizError::validation(format!(
                "batch frame size ({}) exceeds the supported limit of {MAX_BATCH_FRAME_SIZE}",
                request.items.len()
            )));
        }
        if request.reference_index >= request.items.len() {
            return Err(LeibnizError::validation(format!(
                "reference_index ({}) out of range for {} items",
                request.reference_index,
                request.items.len()
            )));
        }

        run_observed("frames.batch", || {
            Self::run_inner(ctx, request, max_threads)
        })
    }

    fn run_inner(
        ctx: &Context<'_>,
        request: BatchFrameRequest,
        max_threads: Option<usize>,
    ) -> LeibnizResult<BatchFrameResponse> {
        let started = Instant::now();
        let n_items = request.items.len();
        let ref_idx = request.reference_index;
        let is_lvlh = matches!(request.frame.axes, super::frame::FrameAxes::LocalOrbital(_));

        // -- Phase 1: Transform reference trajectory (sequential) -----------
        let ref_item = &request.items[ref_idx];
        let ref_ctx = FrameContext {
            body_ephemeris: &request.body_ephemeris,
            trajectory: super::TrajectoryData {
                trajectory_states: Some(&ref_item.trajectory_states),
                sample_times: Some(&request.sample_times),
                trajectory_times: ref_item.trajectory_times.as_deref(),
            },
            reference: super::ReferenceData {
                reference_states: None,
                reference_times: None,
            },
        };

        let FrameResult {
            body_ephemeris: transformed_ephemeris,
            trajectory_states: ref_transformed_states,
        } = FrameService::execute(ctx, &request.frame, &ref_ctx)?;

        // -- Phase 2: Transform remaining trajectories (parallel) -----------
        let non_ref_indices: Vec<usize> = (0..n_items).filter(|&i| i != ref_idx).collect();

        let body_ephem_ref = &request.body_ephemeris;
        let sample_times_ref = &request.sample_times;
        let frame_ref = &request.frame;
        let items_ref = &request.items;
        let ref_states = &request.items[ref_idx].trajectory_states;
        let ref_times = request.items[ref_idx].trajectory_times.as_deref();

        let run_one = |&idx: &usize| -> (usize, BatchFrameItemResult) {
            let item = &items_ref[idx];
            let frame_ctx = FrameContext {
                body_ephemeris: body_ephem_ref,
                trajectory: super::TrajectoryData {
                    trajectory_states: Some(&item.trajectory_states),
                    sample_times: Some(sample_times_ref),
                    trajectory_times: item.trajectory_times.as_deref(),
                },
                reference: super::ReferenceData {
                    reference_states: if is_lvlh { Some(ref_states) } else { None },
                    reference_times: if is_lvlh { ref_times } else { None },
                },
            };

            match super::engines::transform_frame_data(ctx, frame_ref, &frame_ctx) {
                Ok((_ephem, states)) => (idx, BatchFrameItemResult::Ok(states)),
                Err(e) => (idx, BatchFrameItemResult::Err(e)),
            }
        };

        let parallel_results: Vec<(usize, BatchFrameItemResult)> = match max_threads {
            Some(1) => non_ref_indices.iter().map(run_one).collect(),
            Some(n) => {
                let pool = rayon::ThreadPoolBuilder::new()
                    .num_threads(n)
                    .build()
                    .map_err(|e| {
                        LeibnizError::Runtime(format!("failed to create thread pool: {e}"))
                    })?;
                pool.install(|| non_ref_indices.par_iter().map(run_one).collect())
            }
            None => non_ref_indices.par_iter().map(run_one).collect(),
        };

        // -- Reassemble results in original order ---------------------------
        let mut results: Vec<Option<BatchFrameItemResult>> = (0..n_items).map(|_| None).collect();
        results[ref_idx] = Some(BatchFrameItemResult::Ok(ref_transformed_states));
        for (idx, result) in parallel_results {
            results[idx] = Some(result);
        }

        let trajectory_results: Vec<BatchFrameItemResult> =
            results.into_iter().map(Option::unwrap).collect();

        let wall_time_ms = started.elapsed().as_millis() as u64;

        Ok(BatchFrameResponse {
            body_ephemeris: transformed_ephemeris,
            trajectory_results,
            wall_time_ms,
        })
    }
}

#[cfg(test)]
mod tests {
    use std::collections::HashMap;

    use super::*;
    use crate::{
        environment::{bodies::BodyRegistry, frames::FrameBody, spice::SpiceBackend},
        runtime::context::Context,
    };

    #[derive(Clone, Copy)]
    struct MockSpice;

    impl SpiceBackend for MockSpice {
        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }

        fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
            Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
        }

        fn pxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }

        fn sxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
            Ok([
                [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            ])
        }

        fn spkezr(
            &self,
            _target: &str,
            _et: f64,
            _frame: &str,
            _abcorr: &str,
            _observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            Ok([0.0; 6])
        }
    }

    fn domain_context() -> Context<'static> {
        let spice: &'static MockSpice = Box::leak(Box::new(MockSpice));
        let bodies: &'static BodyRegistry = Box::leak(Box::new(BodyRegistry::new()));
        Context::new(spice, bodies)
    }

    fn sample_ephemeris() -> FrameBundle {
        FrameBundle::new(vec![
            FrameBody {
                name: "earth".to_string(),
                positions: vec![[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
                velocities: None,
            },
            FrameBody {
                name: "sun".to_string(),
                positions: vec![[0.0, 0.0, 0.0], [0.0, 0.0, 0.0]],
                velocities: None,
            },
            FrameBody {
                name: "moon".to_string(),
                positions: vec![[2.0, 0.0, 0.0], [0.0, 2.0, 0.0]],
                velocities: None,
            },
        ])
        .expect("sample ephemeris should be valid")
    }

    fn body_inertial_frame() -> Frame {
        Frame::parse("body_inertial", "earth", &HashMap::new()).unwrap()
    }

    fn make_trajectory(x0: f64) -> BatchFrameItem {
        BatchFrameItem {
            trajectory_states: vec![vec![x0, 0.0, 0.0, 0.0, 7.67, 0.0]],
            trajectory_times: None,
        }
    }

    #[test]
    fn batch_empty_is_instant() {
        let request = BatchFrameRequest {
            body_ephemeris: sample_ephemeris(),
            sample_times: vec![0.0, 100.0],
            frame: body_inertial_frame(),
            items: vec![],

            reference_index: 0,
        };
        let response = BatchFrameService::run(&domain_context(), request, None)
            .expect("empty batch should succeed");
        assert_eq!(response.trajectory_results.len(), 0);
        assert_eq!(response.wall_time_ms, 0);
    }

    #[test]
    fn batch_single_trajectory_matches_non_batch() {
        let ephem = sample_ephemeris();
        let states = vec![vec![2.0, 0.0, 0.0, 0.0, 0.0, 0.0]];
        let frame = body_inertial_frame();

        // Single (non-batch) transform
        let ctx = FrameContext {
            body_ephemeris: &ephem,
            trajectory: crate::environment::frames::TrajectoryData {
                trajectory_states: Some(&states),
                sample_times: None,
                trajectory_times: None,
            },
            reference: crate::environment::frames::ReferenceData {
                reference_states: None,
                reference_times: None,
            },
        };
        let single = FrameService::execute(&domain_context(), &frame, &ctx).unwrap();

        // Batch transform (one item)
        let request = BatchFrameRequest {
            body_ephemeris: ephem,
            sample_times: vec![0.0, 100.0],
            frame,
            items: vec![BatchFrameItem {
                trajectory_states: states,
                trajectory_times: None,
            }],

            reference_index: 0,
        };
        let batch = BatchFrameService::run(&domain_context(), request, None)
            .expect("single-item batch should succeed");

        assert_eq!(batch.trajectory_results.len(), 1);
        let batch_states = match &batch.trajectory_results[0] {
            BatchFrameItemResult::Ok(s) => s.as_ref().unwrap(),
            BatchFrameItemResult::Err(e) => panic!("batch item failed: {e}"),
        };
        let single_states = single.trajectory_states.as_ref().unwrap();
        assert_eq!(batch_states, single_states);
    }

    #[test]
    fn batch_multiple_body_inertial_preserves_order() {
        let items: Vec<BatchFrameItem> = (0..4).map(|i| make_trajectory(2.0 + i as f64)).collect();
        let request = BatchFrameRequest {
            body_ephemeris: sample_ephemeris(),
            sample_times: vec![0.0, 100.0],
            frame: body_inertial_frame(),
            items,

            reference_index: 0,
        };
        let response =
            BatchFrameService::run(&domain_context(), request, None).expect("batch should succeed");

        assert_eq!(response.trajectory_results.len(), 4);
        assert_eq!(response.success_count(), 4);
        assert_eq!(response.failure_count(), 0);

        // Verify each trajectory was offset by earth's position (body_inertial subtracts ref)
        for (i, result) in response.trajectory_results.iter().enumerate() {
            let states = match result {
                BatchFrameItemResult::Ok(s) => s.as_ref().unwrap(),
                BatchFrameItemResult::Err(e) => panic!("item {i} failed: {e}"),
            };
            // x0 was (2 + i), earth position at t=0 is [1,0,0], so result x = (2+i) - 1
            let expected_x = 1.0 + i as f64;
            assert!(
                (states[0][0] - expected_x).abs() < 1e-12,
                "item {i}: expected x={expected_x}, got {}",
                states[0][0]
            );
        }
    }

    #[test]
    fn batch_captures_individual_failures() {
        let good = make_trajectory(2.0);
        let frame = Frame::parse("body_fixed_rotating", "earth", &HashMap::new()).unwrap();
        let request = BatchFrameRequest {
            body_ephemeris: sample_ephemeris(),
            sample_times: vec![0.0],
            frame,
            items: vec![good],

            reference_index: 0,
        };
        let err = BatchFrameService::run(&domain_context(), request, None);
        assert!(
            err.is_err(),
            "should fail when sample_times length is inconsistent"
        );
    }

    #[test]
    fn batch_rejects_oversized() {
        let items: Vec<BatchFrameItem> = (0..MAX_BATCH_FRAME_SIZE + 1)
            .map(|_| make_trajectory(2.0))
            .collect();
        let request = BatchFrameRequest {
            body_ephemeris: sample_ephemeris(),
            sample_times: vec![0.0, 100.0],
            frame: body_inertial_frame(),
            items,

            reference_index: 0,
        };
        let err = BatchFrameService::run(&domain_context(), request, None)
            .expect_err("oversized batch should fail");
        assert!(err.to_string().contains("supported limit"));
    }

    #[test]
    fn batch_rejects_out_of_range_reference_index() {
        let request = BatchFrameRequest {
            body_ephemeris: sample_ephemeris(),
            sample_times: vec![0.0, 100.0],
            frame: body_inertial_frame(),
            items: vec![make_trajectory(2.0)],

            reference_index: 5,
        };
        let err = BatchFrameService::run(&domain_context(), request, None)
            .expect_err("out-of-range reference_index should fail");
        assert!(err.to_string().contains("reference_index"));
    }

    #[test]
    fn batch_sequential_matches_parallel() {
        let make_items = || -> Vec<BatchFrameItem> {
            (0..4)
                .map(|i| make_trajectory(2.0 + i as f64 * 0.5))
                .collect()
        };

        let seq_request = BatchFrameRequest {
            body_ephemeris: sample_ephemeris(),
            sample_times: vec![0.0, 100.0],
            frame: body_inertial_frame(),
            items: make_items(),

            reference_index: 0,
        };
        let par_request = BatchFrameRequest {
            body_ephemeris: sample_ephemeris(),
            sample_times: vec![0.0, 100.0],
            frame: body_inertial_frame(),
            items: make_items(),

            reference_index: 0,
        };

        let seq = BatchFrameService::run(&domain_context(), seq_request, Some(1))
            .expect("sequential should succeed");
        let par = BatchFrameService::run(&domain_context(), par_request, None)
            .expect("parallel should succeed");

        for (i, (s, p)) in seq
            .trajectory_results
            .iter()
            .zip(par.trajectory_results.iter())
            .enumerate()
        {
            let s_states = match s {
                BatchFrameItemResult::Ok(s) => s.as_ref().unwrap(),
                _ => panic!("sequential item {i} failed"),
            };
            let p_states = match p {
                BatchFrameItemResult::Ok(s) => s.as_ref().unwrap(),
                _ => panic!("parallel item {i} failed"),
            };
            for (sv, pv) in s_states.iter().zip(p_states.iter()) {
                for (a, b) in sv.iter().zip(pv.iter()) {
                    assert!(
                        (a - b).abs() < 1e-12,
                        "item {i}: sequential={a}, parallel={b}"
                    );
                }
            }
        }
    }

    #[test]
    fn batch_lvlh_multi_spacecraft() {
        // Two spacecraft: SC0 at [7000, 0, 0] and SC1 at [7100, 0, 0].
        // In SC0's LVLH frame, SC1 should appear offset in the radial direction.
        let ephem = FrameBundle::new(vec![
            FrameBody {
                name: "earth".to_string(),
                positions: vec![[0.0, 0.0, 0.0]],
                velocities: None,
            },
            FrameBody {
                name: "sun".to_string(),
                positions: vec![[1.5e8, 0.0, 0.0]],
                velocities: None,
            },
        ])
        .unwrap();

        let sc0_states = vec![vec![7000.0, 0.0, 0.0, 0.0, 7.5, 0.0]];
        let sc1_states = vec![vec![7100.0, 0.0, 0.0, 0.0, 7.4, 0.0]];

        let frame = Frame::parse("lvlh", "earth", &HashMap::new()).unwrap();

        let request = BatchFrameRequest {
            body_ephemeris: ephem,
            sample_times: vec![0.0],
            frame,
            items: vec![
                BatchFrameItem {
                    trajectory_states: sc0_states,
                    trajectory_times: Some(vec![0.0]),
                },
                BatchFrameItem {
                    trajectory_states: sc1_states,
                    trajectory_times: Some(vec![0.0]),
                },
            ],

            reference_index: 0,
        };

        let response = BatchFrameService::run(&domain_context(), request, None)
            .expect("LVLH batch should succeed");

        assert_eq!(response.trajectory_results.len(), 2);
        assert_eq!(response.success_count(), 2);

        // SC0 (reference) should be at origin in its own LVLH frame
        let sc0 = match &response.trajectory_results[0] {
            BatchFrameItemResult::Ok(s) => s.as_ref().unwrap(),
            BatchFrameItemResult::Err(e) => panic!("sc0 failed: {e}"),
        };
        assert!(
            sc0[0][0].abs() < 1e-6 && sc0[0][1].abs() < 1e-6 && sc0[0][2].abs() < 1e-6,
            "reference SC should be at LVLH origin, got {:?}",
            &sc0[0][..3]
        );

        // SC1 should be offset in the radial (+R) direction by ~100 km
        let sc1 = match &response.trajectory_results[1] {
            BatchFrameItemResult::Ok(s) => s.as_ref().unwrap(),
            BatchFrameItemResult::Err(e) => panic!("sc1 failed: {e}"),
        };
        assert!(
            (sc1[0][0] - 100.0).abs() < 1.0,
            "SC1 should be ~100 km radial from SC0 in LVLH, got R={}",
            sc1[0][0]
        );
    }

    #[test]
    fn batch_lvlh_nonzero_reference_index() {
        // Same setup as above but reference_index=1, so SC1 defines the frame.
        let ephem = FrameBundle::new(vec![
            FrameBody {
                name: "earth".to_string(),
                positions: vec![[0.0, 0.0, 0.0]],
                velocities: None,
            },
            FrameBody {
                name: "sun".to_string(),
                positions: vec![[1.5e8, 0.0, 0.0]],
                velocities: None,
            },
        ])
        .unwrap();

        let frame = Frame::parse("lvlh", "earth", &HashMap::new()).unwrap();

        let request = BatchFrameRequest {
            body_ephemeris: ephem,
            sample_times: vec![0.0],
            frame,
            items: vec![
                BatchFrameItem {
                    trajectory_states: vec![vec![7000.0, 0.0, 0.0, 0.0, 7.5, 0.0]],
                    trajectory_times: Some(vec![0.0]),
                },
                BatchFrameItem {
                    trajectory_states: vec![vec![7100.0, 0.0, 0.0, 0.0, 7.4, 0.0]],
                    trajectory_times: Some(vec![0.0]),
                },
            ],

            reference_index: 1,
        };

        let response = BatchFrameService::run(&domain_context(), request, None)
            .expect("LVLH batch ref=1 should succeed");

        // SC1 (reference, index=1) should be at origin
        let sc1 = match &response.trajectory_results[1] {
            BatchFrameItemResult::Ok(s) => s.as_ref().unwrap(),
            BatchFrameItemResult::Err(e) => panic!("sc1 failed: {e}"),
        };
        assert!(
            sc1[0][0].abs() < 1e-6 && sc1[0][1].abs() < 1e-6 && sc1[0][2].abs() < 1e-6,
            "reference SC (index=1) should be at LVLH origin, got {:?}",
            &sc1[0][..3]
        );

        // SC0 should be offset ~100 km in the -R direction
        let sc0 = match &response.trajectory_results[0] {
            BatchFrameItemResult::Ok(s) => s.as_ref().unwrap(),
            BatchFrameItemResult::Err(e) => panic!("sc0 failed: {e}"),
        };
        assert!(
            (sc0[0][0] + 100.0).abs() < 1.0,
            "SC0 should be ~-100 km radial from SC1 in LVLH, got R={}",
            sc0[0][0]
        );
    }

    #[test]
    fn batch_body_ephemeris_computed_once() {
        // Verify the returned body_ephemeris matches a single-trajectory transform
        let ephem = sample_ephemeris();
        let states = vec![vec![2.0, 0.0, 0.0, 0.0, 0.0, 0.0]];
        let frame = body_inertial_frame();

        let ctx = FrameContext {
            body_ephemeris: &ephem,
            trajectory: crate::environment::frames::TrajectoryData {
                trajectory_states: Some(&states),
                sample_times: None,
                trajectory_times: None,
            },
            reference: crate::environment::frames::ReferenceData {
                reference_states: None,
                reference_times: None,
            },
        };
        let single = FrameService::execute(&domain_context(), &frame, &ctx).unwrap();

        let request = BatchFrameRequest {
            body_ephemeris: ephem,
            sample_times: vec![0.0, 100.0],
            frame,
            items: vec![
                BatchFrameItem {
                    trajectory_states: states,
                    trajectory_times: None,
                },
                make_trajectory(3.0),
                make_trajectory(4.0),
            ],

            reference_index: 0,
        };
        let batch = BatchFrameService::run(&domain_context(), request, None).unwrap();

        // Body ephemeris should match the single-trajectory result (reference=item 0)
        let single_moon = single.body_ephemeris.body_positions("moon").unwrap();
        let batch_moon = batch.body_ephemeris.body_positions("moon").unwrap();
        assert_eq!(single_moon, batch_moon);
    }
}
