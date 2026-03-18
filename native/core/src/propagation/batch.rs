use std::fmt;
use std::time::Instant;

use rayon::prelude::*;

use crate::errors::{LeibnizError, LeibnizResult};
use crate::observability::run_observed;

use super::request::PropagationRequest;
use super::service::{PropagationResponse, PropagationService};

/// Maximum number of items in a single batch.
pub const MAX_BATCH_SIZE: usize = 100_000;

/// Result for a single item within a batch propagation.
pub enum BatchItemResult {
    Ok(PropagationResponse),
    Err(LeibnizError),
}

impl BatchItemResult {
    pub fn is_ok(&self) -> bool {
        matches!(self, Self::Ok(_))
    }

    pub fn is_err(&self) -> bool {
        matches!(self, Self::Err(_))
    }

    pub fn unwrap(self) -> PropagationResponse {
        match self {
            Self::Ok(r) => r,
            Self::Err(e) => panic!("called unwrap on BatchItemResult::Err: {e}"),
        }
    }
}

/// Response from a batch propagation run.
///
/// `Debug` is implemented manually because `BatchItemResult` contains
/// `PropagationResponse` which does not derive `Debug`.
pub struct BatchPropagationResponse {
    /// Per-item results, in the same order as the input requests.
    pub results: Vec<BatchItemResult>,
    /// Wall-clock time for the entire batch in milliseconds.
    pub wall_time_ms: u64,
}

impl fmt::Debug for BatchPropagationResponse {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("BatchPropagationResponse")
            .field("n_results", &self.results.len())
            .field("wall_time_ms", &self.wall_time_ms)
            .finish()
    }
}

impl BatchPropagationResponse {
    /// Number of items that completed successfully.
    pub fn success_count(&self) -> usize {
        self.results.iter().filter(|r| r.is_ok()).count()
    }

    /// Number of items that failed.
    pub fn failure_count(&self) -> usize {
        self.results.iter().filter(|r| r.is_err()).count()
    }
}

/// Service for running multiple propagations in parallel using a work-stealing
/// thread pool (rayon). Each propagation is fully independent — no shared
/// mutable state between items.
///
/// Use cases:
/// - **Monte Carlo**: same dynamics model, many perturbed initial conditions
/// - **Constellation**: many spacecraft with the same force model
/// - **Debris tracking**: large populations of independent objects
/// - **Trade studies**: parameter sweeps over models or integrator settings
pub struct BatchPropagationService;

impl BatchPropagationService {
    /// Run a batch of propagation requests in parallel.
    ///
    /// Each request is independent and may use a different model, integrator,
    /// initial condition, etc. Results are returned in the same order as the
    /// input. Individual failures do not abort the batch — they are captured
    /// as `BatchItemResult::Err`.
    pub fn run(requests: Vec<PropagationRequest>) -> LeibnizResult<BatchPropagationResponse> {
        Self::run_with_parallelism(requests, None)
    }

    /// Run a batch with an explicit cap on the number of rayon threads.
    ///
    /// `max_threads` of `None` uses the rayon default (typically = CPU cores).
    /// A value of `Some(1)` forces sequential execution.
    pub fn run_with_parallelism(
        requests: Vec<PropagationRequest>,
        max_threads: Option<usize>,
    ) -> LeibnizResult<BatchPropagationResponse> {
        if requests.is_empty() {
            return Ok(BatchPropagationResponse {
                results: Vec::new(),
                wall_time_ms: 0,
            });
        }
        if requests.len() > MAX_BATCH_SIZE {
            return Err(LeibnizError::validation(format!(
                "batch size ({}) exceeds the supported limit of {MAX_BATCH_SIZE}",
                requests.len()
            )));
        }

        run_observed("propagation.batch", || -> LeibnizResult<_> {
            let started = Instant::now();

            let results: Vec<BatchItemResult> = match max_threads {
                Some(1) => {
                    // Sequential fallback — useful for debugging
                    requests
                        .into_iter()
                        .map(|req| match PropagationService::run(req) {
                            Ok(resp) => BatchItemResult::Ok(resp),
                            Err(e) => BatchItemResult::Err(e),
                        })
                        .collect()
                }
                Some(n) => {
                    // Build a scoped thread pool with a capped thread count
                    let pool = rayon::ThreadPoolBuilder::new()
                        .num_threads(n)
                        .build()
                        .map_err(|e| {
                            LeibnizError::Runtime(format!(
                                "failed to create thread pool: {e}"
                            ))
                        })?;
                    pool.install(|| {
                        requests
                            .into_par_iter()
                            .map(|req| match PropagationService::run(req) {
                                Ok(resp) => BatchItemResult::Ok(resp),
                                Err(e) => BatchItemResult::Err(e),
                            })
                            .collect()
                    })
                }
                None => {
                    // Use the global rayon pool
                    requests
                        .into_par_iter()
                        .map(|req| match PropagationService::run(req) {
                            Ok(resp) => BatchItemResult::Ok(resp),
                            Err(e) => BatchItemResult::Err(e),
                        })
                        .collect()
                }
            };

            let wall_time_ms = started.elapsed().as_millis() as u64;
            Ok(BatchPropagationResponse {
                results,
                wall_time_ms,
            })
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dynamics::ModelSpec;
    use crate::dynamics::providers::ProviderBundleSpec;
    use crate::integrators::{IntegratorConfig, IntegratorMethod};
    use crate::propagation::diagnostics::DiagnosticsOptions;
    use crate::propagation::events::EventOptions;
    use crate::propagation::request::{PropagationModel, PropagationRequest};

    fn two_body_request(x0: f64) -> PropagationRequest {
        PropagationRequest {
            model: PropagationModel::Spec(ModelSpec::TwoBody { mu: 398600.4418 }),
            y0: vec![x0, 0.0, 0.0, 0.0, 7.67, 0.0],
            t_eval: vec![0.0, 100.0, 200.0],
            integrator: IntegratorConfig {
                method: IntegratorMethod::Dop853,
                order: 4,
                rtol: 1e-9,
                atol: 1e-9,
                max_step: 100.0,
                min_step: 1e-12,
                max_steps: 10_000,
            },
            perturbations: Vec::new(),
            providers: ProviderBundleSpec::default(),
            event: None,
            event_options: EventOptions::default(),
            diagnostics: DiagnosticsOptions::default(),
        }
    }

    #[test]
    fn batch_propagates_multiple_orbits_in_parallel() {
        let requests: Vec<_> = (0..8)
            .map(|i| two_body_request(6778.0 + i as f64 * 100.0))
            .collect();
        let n = requests.len();

        let response = BatchPropagationService::run(requests).expect("batch should succeed");

        assert_eq!(response.results.len(), n);
        assert_eq!(response.success_count(), n);
        assert_eq!(response.failure_count(), 0);

        for item in &response.results {
            let resp = match item {
                BatchItemResult::Ok(r) => r,
                BatchItemResult::Err(e) => panic!("item failed: {e}"),
            };
            assert_eq!(resp.result.times.len(), 3);
            assert_eq!(resp.result.dim, 6);
        }
    }

    #[test]
    fn batch_captures_individual_failures() {
        let good = two_body_request(6778.0);
        let mut bad = two_body_request(6778.0);
        bad.y0 = vec![1.0; 3]; // dimension mismatch → validation error

        let response =
            BatchPropagationService::run(vec![good, bad]).expect("batch itself should succeed");

        assert_eq!(response.results.len(), 2);
        assert!(response.results[0].is_ok());
        assert!(response.results[1].is_err());
    }

    #[test]
    fn batch_empty_is_instant() {
        let response = BatchPropagationService::run(vec![]).expect("empty batch should succeed");
        assert_eq!(response.results.len(), 0);
    }

    #[test]
    fn batch_rejects_oversized() {
        let requests: Vec<_> = (0..MAX_BATCH_SIZE + 1)
            .map(|_| two_body_request(6778.0))
            .collect();
        let err =
            BatchPropagationService::run(requests).expect_err("oversized batch should fail");
        assert!(err.to_string().contains("supported limit"));
    }

    #[test]
    fn batch_sequential_mode_works() {
        let requests: Vec<_> = (0..4)
            .map(|i| two_body_request(6778.0 + i as f64 * 50.0))
            .collect();

        let response = BatchPropagationService::run_with_parallelism(requests, Some(1))
            .expect("sequential batch should succeed");

        assert_eq!(response.success_count(), 4);
    }

    #[test]
    fn batch_capped_threads_works() {
        let requests: Vec<_> = (0..8)
            .map(|i| two_body_request(6778.0 + i as f64 * 50.0))
            .collect();

        let response = BatchPropagationService::run_with_parallelism(requests, Some(2))
            .expect("capped-thread batch should succeed");

        assert_eq!(response.success_count(), 8);
    }

    #[test]
    fn batch_results_are_deterministic_regardless_of_parallelism() {
        let make_requests = || -> Vec<PropagationRequest> {
            (0..4)
                .map(|i| two_body_request(6778.0 + i as f64 * 200.0))
                .collect()
        };

        let seq = BatchPropagationService::run_with_parallelism(make_requests(), Some(1))
            .expect("sequential should succeed");
        let par = BatchPropagationService::run(make_requests()).expect("parallel should succeed");

        for (s, p) in seq.results.iter().zip(par.results.iter()) {
            let s = match s {
                BatchItemResult::Ok(r) => r,
                _ => panic!("sequential item failed"),
            };
            let p = match p {
                BatchItemResult::Ok(r) => r,
                _ => panic!("parallel item failed"),
            };
            assert_eq!(s.result.times.len(), p.result.times.len());
            for (sv, pv) in s
                .result
                .states_flat
                .iter()
                .zip(p.result.states_flat.iter())
            {
                assert!(
                    (sv - pv).abs() < 1e-10,
                    "state mismatch: sequential={sv}, parallel={pv}"
                );
            }
        }
    }
}
