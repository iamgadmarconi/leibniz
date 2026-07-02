use std::{fmt, time::Instant};

use rayon::prelude::*;

use super::{
    SharedPropagationContext,
    request::PropagationRequest,
    service::{PropagationResponse, PropagationService},
};
use crate::{
    dynamics::dynamics::providers::EnvironmentResolutionRequirements,
    mission::scenario::ScenarioSpec,
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        observability::run_observed,
    },
};

/// Maximum number of items in a single batch.
pub const MAX_BATCH_SIZE: usize = 100_000;

/// Result for a single item within a batch propagation.
#[expect(
    clippy::large_enum_variant,
    reason = "Ok path is the hot path; boxing adds indirection"
)]
pub enum BatchItemResult {
    Ok(PropagationResponse),
    Err(LeibnizError),
}

impl BatchItemResult {
    /// Whether this item completed successfully.
    pub fn is_ok(&self) -> bool {
        matches!(self, Self::Ok(_))
    }

    /// Whether this item failed.
    pub fn is_err(&self) -> bool {
        matches!(self, Self::Err(_))
    }

    /// Convert into a standard [`Result`], preferable to [`unwrap`](Self::unwrap)
    /// for non-panicking consumption of a batch item.
    pub fn into_result(self) -> LeibnizResult<PropagationResponse> {
        match self {
            Self::Ok(response) => Ok(response),
            Self::Err(error) => Err(error),
        }
    }

    /// Unwrap the successful [`PropagationResponse`], mirroring
    /// [`Result::unwrap`].
    ///
    /// Prefer [`into_result`](Self::into_result) in library code.
    ///
    /// # Panics
    /// Panics if this is a [`BatchItemResult::Err`], including the contained
    /// error in the panic message.
    pub fn unwrap(self) -> PropagationResponse {
        match self {
            Self::Ok(r) => r,
            Self::Err(e) => panic!("called unwrap on BatchItemResult::Err: {e}"),
        }
    }
}

struct ScenarioGroup {
    scenario: ScenarioSpec,
    t_span: [f64; 2],
    indices: Vec<usize>,
    requirements: EnvironmentResolutionRequirements,
}

enum BatchWorkItem {
    SharedResolved {
        index: usize,
        request: PropagationRequest,
        shared_context: SharedPropagationContext,
    },
    Independent {
        index: usize,
        request: PropagationRequest,
    },
}

fn partition_by_scenario(requests: &[PropagationRequest]) -> Vec<ScenarioGroup> {
    let mut groups: Vec<ScenarioGroup> = Vec::new();

    for (index, request) in requests.iter().enumerate() {
        let Some(scenario) = shared_scenario(request) else {
            continue;
        };

        let t_span = request_time_span(request);
        let requirements = request
            .environment_resolution_requirements()
            .expect("validated propagation requests should yield environment requirements");
        if let Some(group) = groups.iter_mut().find(|group| group.scenario == *scenario) {
            group.t_span[0] = group.t_span[0].min(t_span[0]);
            group.t_span[1] = group.t_span[1].max(t_span[1]);
            group.indices.push(index);
            group.requirements.merge_from(&requirements);
            continue;
        }

        groups.push(ScenarioGroup {
            scenario: scenario.clone(),
            t_span,
            indices: vec![index],
            requirements,
        });
    }

    groups
}

fn shared_scenario(request: &PropagationRequest) -> Option<&ScenarioSpec> {
    Some(request.scenario_spec().as_ref())
}

fn request_time_span(request: &PropagationRequest) -> [f64; 2] {
    let t_eval = request.t_eval();
    let start = t_eval.first().copied().unwrap_or(0.0);
    let end = t_eval.last().copied().unwrap_or(start);
    [start, end]
}

/// A cloneable snapshot of an external error's display string and source
/// chain, used to fan a shared-scenario resolution failure out to each batch
/// member without losing the `LeibnizError::External` variant.
///
/// `LeibnizError::External` wraps a non-`Clone` `Box<dyn Error>`, so we cannot
/// duplicate the original trait object. Capturing the display of the error and
/// its `source()` preserves both the error's message and its provenance while
/// keeping the reconstructed error in the `External` variant (rather than
/// flattening it into an untyped `Runtime` string).
#[derive(Debug)]
struct ClonedExternalError {
    message: String,
    source: Option<Box<ClonedExternalError>>,
}

impl fmt::Display for ClonedExternalError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.message)
    }
}

impl std::error::Error for ClonedExternalError {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        self.source
            .as_deref()
            .map(|source| source as &(dyn std::error::Error + 'static))
    }
}

/// Recursively snapshot an error's display string and `source()` chain into a
/// cloneable [`ClonedExternalError`].
fn snapshot_error_chain(error: &(dyn std::error::Error + 'static)) -> ClonedExternalError {
    ClonedExternalError {
        message: error.to_string(),
        source: error
            .source()
            .map(|src| Box::new(snapshot_error_chain(src))),
    }
}

fn clone_batch_error(error: &LeibnizError) -> LeibnizError {
    match error {
        LeibnizError::Validation(message) => LeibnizError::validation(message.clone()),
        LeibnizError::Config(message) => LeibnizError::config(message.clone()),
        LeibnizError::Integration(message) => LeibnizError::integration(message.clone()),
        LeibnizError::Runtime(message) => LeibnizError::runtime(message.clone()),
        LeibnizError::ValueError(message) => LeibnizError::value_error(message.clone()),
        LeibnizError::DimensionMismatch {
            field,
            expected,
            actual,
        } => LeibnizError::DimensionMismatch {
            field: field.clone(),
            expected: *expected,
            actual: *actual,
        },
        LeibnizError::External(external) => {
            LeibnizError::External(Box::new(snapshot_error_chain(external.as_ref())))
        }
    }
}

fn run_work_item(work_item: BatchWorkItem, ctx: Context<'_>) -> (usize, BatchItemResult) {
    match work_item {
        BatchWorkItem::SharedResolved {
            index,
            request,
            shared_context,
        } => (
            index,
            match PropagationService::prepare_with_shared_context(request, shared_context)
                .and_then(PropagationService::run)
            {
                Ok(response) => BatchItemResult::Ok(response),
                Err(error) => BatchItemResult::Err(error),
            },
        ),
        BatchWorkItem::Independent { index, request } => (
            index,
            match PropagationService::propagate(request, ctx) {
                Ok(response) => BatchItemResult::Ok(response),
                Err(error) => BatchItemResult::Err(error),
            },
        ),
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

    /// Run a batch with an explicit cap on the number of rayon threads.
    ///
    /// `max_threads` of `None` uses the rayon default (typically = CPU cores).
    /// A value of `Some(1)` forces sequential execution. Individual item
    /// failures do not abort the batch; they are captured as
    /// [`BatchItemResult::Err`].
    ///
    /// # Errors
    /// Returns a [`LeibnizError`](crate::runtime::errors::LeibnizError) if the
    /// batch exceeds [`MAX_BATCH_SIZE`] or if constructing the bounded rayon
    /// thread pool fails. Per-item propagation errors are reported in the
    /// returned [`BatchPropagationResponse`], not via this `Err`.
    pub fn run_with_parallelism(
        requests: Vec<PropagationRequest>,
        ctx: Context<'_>,
        max_threads: Option<usize>,
    ) -> LeibnizResult<BatchPropagationResponse> {
        Self::run_with_context_inner(requests, ctx, max_threads)
    }

    fn run_with_context_inner(
        requests: Vec<PropagationRequest>,
        ctx: Context<'_>,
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

            let groups = partition_by_scenario(&requests);
            let mut request_slots = requests.into_iter().map(Some).collect::<Vec<_>>();
            let mut results = (0..request_slots.len()).map(|_| None).collect::<Vec<_>>();
            let mut work_items = Vec::new();

            for group in groups {
                match SharedPropagationContext::from_scenario_with_requirements(
                    &group.scenario,
                    &group.t_span,
                    ctx,
                    &group.requirements,
                ) {
                    Ok(shared_context) => {
                        for index in group.indices {
                            let request = request_slots[index]
                                .take()
                                .expect("grouped request must be available");
                            work_items.push(BatchWorkItem::SharedResolved {
                                index,
                                request,
                                shared_context: shared_context.clone(),
                            });
                        }
                    }
                    Err(error) => {
                        for index in group.indices {
                            request_slots[index].take();
                            results[index] = Some(BatchItemResult::Err(clone_batch_error(&error)));
                        }
                    }
                }
            }

            for (index, request) in request_slots.into_iter().enumerate() {
                let Some(request) = request else {
                    continue;
                };
                work_items.push(BatchWorkItem::Independent { index, request });
            }

            let completed_work: Vec<(usize, BatchItemResult)> = match max_threads {
                Some(1) => work_items
                    .into_iter()
                    .map(|work_item| run_work_item(work_item, ctx))
                    .collect(),
                Some(n) => {
                    // Build a scoped thread pool with a capped thread count
                    let pool = rayon::ThreadPoolBuilder::new()
                        .num_threads(n)
                        .build()
                        .map_err(|e| {
                            LeibnizError::Runtime(format!("failed to create thread pool: {e}"))
                        })?;
                    pool.install(|| {
                        work_items
                            .into_par_iter()
                            .map(|work_item| run_work_item(work_item, ctx))
                            .collect()
                    })
                }
                None => work_items
                    .into_par_iter()
                    .map(|work_item| run_work_item(work_item, ctx))
                    .collect(),
            };

            for (index, item_result) in completed_work {
                results[index] = Some(item_result);
            }

            let results = results
                .into_iter()
                .map(|result| result.expect("each batch item must produce a result"))
                .collect();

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
    use std::sync::atomic::{AtomicUsize, Ordering};

    use super::*;
    use crate::{
        dynamics::{
            integrators::{IntegratorConfig, IntegratorMethod},
            propagation::{
                EventOptions,
                diagnostics::DiagnosticsOptions,
                options::PropagationOptions,
                request::{NativeEventConfig, PropagationRequest},
            },
        },
        environment::{bodies::BodyRegistry, spice::SpiceBackend},
        math::polynomial::{IndexTables, algebra::C64, ops},
        mission::{
            scenario::{BodyId, DynamicsSpec, PerturbationSpec, ScenarioSpec, SrpPerturbationDecl},
            spacecraft::{FrameSpec, PhysicalProperties, Spacecraft, SpacecraftState, TimeTag},
        },
        runtime::units::GravParam,
    };

    fn two_body_request(x0: f64) -> PropagationRequest {
        let spacecraft = Spacecraft::new(
            PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)
                .expect("physical properties should build"),
        )
        .expect("spacecraft should build");
        let state = SpacecraftState::from_state_vector(
            TimeTag::EphemerisTime(0.0),
            FrameSpec::physical("J2000"),
            crate::runtime::state_layout::StateLayout::Translational6,
            vec![x0, 0.0, 0.0, 0.0, 7.67, 0.0],
        )
        .expect("state should build");
        let scenario = ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(BodyId::new("earth").expect("body id should build")),
            vec![BodyId::new("earth").expect("body id should build")],
            Vec::new(),
        )
        .expect("scenario should build");
        let options = PropagationOptions::new(
            vec![0.0, 100.0, 200.0],
            IntegratorConfig {
                method: IntegratorMethod::Dop853,
                order: 4,
                rtol: 1e-9,
                atol: 1e-9,
                max_step: 100.0,
                min_step: 1e-12,
                max_steps: 10_000,
            },
            NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
            DiagnosticsOptions::default(),
        )
        .expect("options should build");

        PropagationRequest::from_scenario_spec_with_spacecraft_state(
            scenario,
            spacecraft,
            state,
            options,
            crate::dynamics::maneuvers::types::ManeuverPlan::default(),
        )
        .expect("two-body request should build")
    }

    #[derive(Clone, Copy)]
    struct NoOpSpice;

    impl SpiceBackend for NoOpSpice {
        fn load_kernels(&self) -> crate::runtime::errors::LeibnizResult<()> {
            Ok(())
        }

        fn validate_body_fixed_frame(
            &self,
            body_name: &str,
        ) -> crate::runtime::errors::LeibnizResult<String> {
            Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
        }

        fn pxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> crate::runtime::errors::LeibnizResult<[[f64; 3]; 3]> {
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }

        fn sxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> crate::runtime::errors::LeibnizResult<[[f64; 6]; 6]> {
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
        ) -> crate::runtime::errors::LeibnizResult<[f64; 6]> {
            Err(crate::runtime::errors::LeibnizError::runtime(
                "NoOpSpice does not provide ephemeris states",
            ))
        }
    }

    fn scenario_backed_request() -> PropagationRequest {
        let spacecraft = Spacecraft::new(
            PhysicalProperties::new(500.0, 12.0, 2.2, 1.3)
                .expect("physical properties should build"),
        )
        .expect("spacecraft should build");
        let state = SpacecraftState::from_state_vector(
            TimeTag::EphemerisTime(0.0),
            FrameSpec::physical("J2000"),
            crate::runtime::state_layout::StateLayout::Translational6,
            vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
        )
        .expect("state should build");
        let scenario = ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(BodyId::new("earth").expect("body id should build")),
            vec![BodyId::new("earth").expect("body id should build")],
            Vec::new(),
        )
        .expect("scenario should build");
        let options = PropagationOptions::new(
            vec![0.0, 120.0, 240.0],
            IntegratorConfig {
                method: IntegratorMethod::Dop853,
                order: 4,
                rtol: 1.0e-12,
                atol: 1.0e-12,
                max_step: 60.0,
                min_step: 1.0e-12,
                max_steps: 10_000,
            },
            NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
            DiagnosticsOptions::default(),
        )
        .expect("options should build");
        PropagationRequest::from_scenario_spec_with_spacecraft_state(
            scenario,
            spacecraft,
            state,
            options,
            crate::dynamics::maneuvers::types::ManeuverPlan::default(),
        )
        .expect("scenario-backed request should build")
    }

    fn scenario_backed_request_with_srp(
        body_name: &str,
        _mu: GravParam,
        _radius_km: f64,
        x0: f64,
        t_eval: Vec<f64>,
    ) -> PropagationRequest {
        let spacecraft = Spacecraft::new(
            PhysicalProperties::new(500.0, 12.0, 2.2, 1.3)
                .expect("physical properties should build"),
        )
        .expect("spacecraft should build");
        let state = SpacecraftState::from_state_vector(
            TimeTag::EphemerisTime(0.0),
            FrameSpec::physical("J2000"),
            crate::runtime::state_layout::StateLayout::Translational6,
            vec![x0, 0.0, 0.0, 0.0, 7.72585, 0.0],
        )
        .expect("state should build");
        let scenario = ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(BodyId::new(body_name).expect("body id should build")),
            vec![BodyId::new(body_name).expect("body id should build")],
            vec![PerturbationSpec::Srp(SrpPerturbationDecl {
                body: BodyId::new(body_name).expect("body id should build"),
                eclipse_model: crate::dynamics::dynamics::perturbations::srp::EclipseModel::Conical,
            })],
        )
        .expect("scenario should build");
        let options = PropagationOptions::new(
            t_eval,
            IntegratorConfig {
                method: IntegratorMethod::Dop853,
                order: 4,
                rtol: 1.0e-12,
                atol: 1.0e-12,
                max_step: 60.0,
                min_step: 1.0e-12,
                max_steps: 10_000,
            },
            NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
            DiagnosticsOptions::default(),
        )
        .expect("options should build");
        PropagationRequest::from_scenario_spec_with_spacecraft_state(
            scenario,
            spacecraft,
            state,
            options,
            crate::dynamics::maneuvers::types::ManeuverPlan::default(),
        )
        .expect("scenario-backed request should build")
    }

    fn invalid_scenario_backed_request(t_eval: Vec<f64>) -> PropagationRequest {
        scenario_backed_request_with_srp(
            "not-a-body",
            GravParam::new(398600.4418),
            6378.137,
            6678.0,
            t_eval,
        )
    }

    fn harmonic_oscillator_payload() -> (Vec<Vec<Vec<f64>>>, Vec<Vec<u32>>) {
        let tables = IndexTables::new(2);
        let q0 = ops::poly_variable(0, 2, &tables);
        let p0 = ops::poly_variable(3, 2, &tables);
        let q0_sq = ops::power(&q0, 2, 2, &tables);
        let p0_sq = ops::power(&p0, 2, 2, &tables);

        let mut h = ops::zero_list(2, &tables);
        ops::add_inplace(&mut h, &q0_sq, C64::new(0.5, 0.0), Some(2));
        ops::add_inplace(&mut h, &p0_sq, C64::new(0.5, 0.0), Some(2));

        let system = crate::math::polynomial::PolynomialSystem::from_poly(&h, &tables, 1.0e-12)
            .expect("harmonic oscillator polynomial should convert");
        (system.jac_h, system.clmo)
    }

    fn hamiltonian_request() -> PropagationRequest {
        let (jac_h, clmo) = harmonic_oscillator_payload();
        let spacecraft = Spacecraft::new(
            PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)
                .expect("physical properties should build"),
        )
        .expect("spacecraft should build");
        let state = SpacecraftState::hamiltonian(
            TimeTag::RelativeSeconds(0.0),
            FrameSpec::hamiltonian("CANONICAL"),
            [1.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
        )
        .expect("state should build");
        let scenario = ScenarioSpec::new(
            DynamicsSpec::Hamiltonian { jac_h, clmo },
            "CANONICAL",
            None,
            None,
            Vec::new(),
            Vec::new(),
        )
        .expect("scenario should build");
        let options = PropagationOptions::new(
            vec![0.0, 0.1, 0.2],
            IntegratorConfig {
                method: IntegratorMethod::Rk45,
                order: 4,
                rtol: 1.0e-9,
                atol: 1.0e-9,
                max_step: 1.0,
                min_step: 1.0e-12,
                max_steps: 100,
            },
            NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
            DiagnosticsOptions::default(),
        )
        .expect("options should build");

        PropagationRequest::from_scenario_spec_with_spacecraft_state(
            scenario,
            spacecraft,
            state,
            options,
            crate::dynamics::maneuvers::types::ManeuverPlan::default(),
        )
        .expect("hamiltonian request should build")
    }

    struct CountingSpice {
        vector_batch_calls: AtomicUsize,
    }

    impl CountingSpice {
        fn new() -> Self {
            Self {
                vector_batch_calls: AtomicUsize::new(0),
            }
        }

        fn vector_batch_calls(&self) -> usize {
            self.vector_batch_calls.load(Ordering::SeqCst)
        }

        fn absolute_state(
            target: &str,
            et: f64,
        ) -> crate::runtime::errors::LeibnizResult<[f64; 6]> {
            let naif_id = target.parse::<i32>().map_err(|_| {
                crate::runtime::errors::LeibnizError::validation(format!(
                    "counting spice requires numeric NAIF ids, got '{target}'"
                ))
            })? as f64;
            Ok([
                naif_id * 10.0 + 1.0e-3 * et,
                naif_id * -5.0 + 2.0e-3 * et,
                naif_id * 2.5 - 5.0e-4 * et,
                1.0e-3,
                2.0e-3,
                -5.0e-4,
            ])
        }
    }

    impl SpiceBackend for CountingSpice {
        fn load_kernels(&self) -> crate::runtime::errors::LeibnizResult<()> {
            Ok(())
        }

        fn validate_body_fixed_frame(
            &self,
            body_name: &str,
        ) -> crate::runtime::errors::LeibnizResult<String> {
            Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
        }

        fn pxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> crate::runtime::errors::LeibnizResult<[[f64; 3]; 3]> {
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }

        fn sxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> crate::runtime::errors::LeibnizResult<[[f64; 6]; 6]> {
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
            target: &str,
            et: f64,
            _frame: &str,
            _abcorr: &str,
            observer: &str,
        ) -> crate::runtime::errors::LeibnizResult<[f64; 6]> {
            let target_state = Self::absolute_state(target, et)?;
            let observer_state = Self::absolute_state(observer, et)?;
            Ok([
                target_state[0] - observer_state[0],
                target_state[1] - observer_state[1],
                target_state[2] - observer_state[2],
                target_state[3] - observer_state[3],
                target_state[4] - observer_state[4],
                target_state[5] - observer_state[5],
            ])
        }

        fn spkezr_batch(
            &self,
            target: &str,
            ets: &[f64],
            frame: &str,
            abcorr: &str,
            observer: &str,
        ) -> crate::runtime::errors::LeibnizResult<Vec<[f64; 6]>> {
            self.vector_batch_calls.fetch_add(1, Ordering::SeqCst);
            ets.iter()
                .map(|&et| self.spkezr(target, et, frame, abcorr, observer))
                .collect()
        }
    }

    #[test]
    fn batch_propagates_multiple_orbits_in_parallel() {
        let requests: Vec<_> = (0..8)
            .map(|i| two_body_request(6778.0 + i as f64 * 100.0))
            .collect();
        let n = requests.len();
        let spice = NoOpSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);

        let response = BatchPropagationService::run_with_parallelism(requests, ctx, None)
            .expect("batch should succeed");

        assert_eq!(response.results.len(), n);
        assert_eq!(response.success_count(), n);
        assert_eq!(response.failure_count(), 0);

        for item in &response.results {
            let resp = match item {
                BatchItemResult::Ok(r) => r,
                BatchItemResult::Err(e) => panic!("item failed: {e}"),
            };
            assert_eq!(resp.trajectory.n_points(), 3);
            assert_eq!(resp.trajectory.dim(), 6);
        }
    }

    #[test]
    fn batch_captures_individual_failures() {
        let good = two_body_request(6778.0);
        let bad = two_body_request(6778.0);
        let (spacecraft, initial_state, scenario, maneuver_plan, mut options) = bad.into_parts();
        options.t_eval = vec![0.0]; // invalid t_eval → validation error
        let bad = PropagationRequest::from_parts_for_test(
            spacecraft,
            initial_state,
            scenario,
            maneuver_plan,
            options,
        );

        let spice = NoOpSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);

        let response = BatchPropagationService::run_with_parallelism(vec![good, bad], ctx, None)
            .expect("batch itself should succeed");

        assert_eq!(response.results.len(), 2);
        assert!(response.results[0].is_ok());
        assert!(response.results[1].is_err());
    }

    #[test]
    fn batch_empty_is_instant() {
        let spice = NoOpSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);

        let response = BatchPropagationService::run_with_parallelism(vec![], ctx, None)
            .expect("empty batch should succeed");
        assert_eq!(response.results.len(), 0);
    }

    #[test]
    fn batch_rejects_oversized() {
        let requests: Vec<_> = (0..MAX_BATCH_SIZE + 1)
            .map(|_| two_body_request(6778.0))
            .collect();
        let spice = NoOpSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);

        let err = BatchPropagationService::run_with_parallelism(requests, ctx, None)
            .expect_err("oversized batch should fail");
        assert!(err.to_string().contains("supported limit"));
    }

    #[test]
    fn batch_sequential_mode_works() {
        let requests: Vec<_> = (0..4)
            .map(|i| two_body_request(6778.0 + i as f64 * 50.0))
            .collect();
        let spice = NoOpSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);

        let response = BatchPropagationService::run_with_parallelism(requests, ctx, Some(1))
            .expect("sequential batch should succeed");

        assert_eq!(response.success_count(), 4);
    }

    #[test]
    fn batch_capped_threads_works() {
        let requests: Vec<_> = (0..8)
            .map(|i| two_body_request(6778.0 + i as f64 * 50.0))
            .collect();
        let spice = NoOpSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);

        let response = BatchPropagationService::run_with_parallelism(requests, ctx, Some(2))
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
        let spice = NoOpSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);

        let seq = BatchPropagationService::run_with_parallelism(make_requests(), ctx, Some(1))
            .expect("sequential should succeed");
        let par = BatchPropagationService::run_with_parallelism(make_requests(), ctx, None)
            .expect("parallel should succeed");

        for (s, p) in seq.results.iter().zip(par.results.iter()) {
            let s = match s {
                BatchItemResult::Ok(r) => r,
                _ => panic!("sequential item failed"),
            };
            let p = match p {
                BatchItemResult::Ok(r) => r,
                _ => panic!("parallel item failed"),
            };
            assert_eq!(s.trajectory.n_points(), p.trajectory.n_points());
            for (sv, pv) in s
                .trajectory
                .states_flat()
                .iter()
                .zip(p.trajectory.states_flat().iter())
            {
                assert!(
                    (sv - pv).abs() < 1e-10,
                    "state mismatch: sequential={sv}, parallel={pv}"
                );
            }
        }
    }

    #[test]
    fn batch_scenario_requests_use_context_via_canonical_entrypoint() {
        let requests = vec![scenario_backed_request(), scenario_backed_request()];
        let spice = NoOpSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);

        let response = BatchPropagationService::run_with_parallelism(requests, ctx, Some(1))
            .expect("scenario-backed batch should succeed");

        assert_eq!(response.success_count(), 2);
        assert_eq!(response.failure_count(), 0);
    }

    #[test]
    fn groups_equal_scenarios_by_union_span_and_original_index() {
        let requests = vec![
            scenario_backed_request_with_srp(
                "earth",
                GravParam::new(398600.4418),
                6378.137,
                6678.0,
                vec![0.0, 60.0],
            ),
            scenario_backed_request_with_srp(
                "moon",
                GravParam::new(4902.800066),
                1737.4,
                1837.4,
                vec![30.0, 90.0],
            ),
            scenario_backed_request_with_srp(
                "earth",
                GravParam::new(398600.4418),
                6378.137,
                6978.0,
                vec![180.0, 240.0, 300.0],
            ),
        ];

        let groups = partition_by_scenario(&requests);

        assert_eq!(groups.len(), 2);
        assert_eq!(groups[0].indices, vec![0, 2]);
        assert_eq!(groups[0].t_span, [0.0, 300.0]);
        assert_eq!(groups[1].indices, vec![1]);
        assert_eq!(groups[1].t_span, [30.0, 90.0]);
    }

    #[test]
    fn partition_by_scenario_groups_hamiltonian_requests() {
        let groups = partition_by_scenario(&[hamiltonian_request(), hamiltonian_request()]);

        assert_eq!(groups.len(), 1);
        assert_eq!(groups[0].indices, vec![0, 1]);
        assert_eq!(groups[0].t_span, [0.0, 0.2]);
    }

    #[test]
    fn batch_runs_hamiltonian_requests_without_physical_body_origin_fallbacks() {
        let requests = vec![hamiltonian_request(), hamiltonian_request()];
        let spice = NoOpSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);

        let response = BatchPropagationService::run_with_parallelism(requests, ctx, Some(1))
            .expect("Hamiltonian batch should succeed");

        assert_eq!(response.success_count(), 2);
        assert_eq!(response.failure_count(), 0);
        for item in response.results {
            let BatchItemResult::Ok(result) = item else {
                panic!("Hamiltonian batch item should succeed");
            };
            assert_eq!(
                result.trajectory.metadata().state_layout,
                crate::runtime::state_layout::StateLayout::Hamiltonian6
            );
            assert_eq!(
                result.trajectory.frame().origin,
                crate::environment::frames::FrameOrigin::Opaque("CANONICAL".into())
            );
        }
    }

    #[test]
    fn batch_shares_environment_resolution_for_equal_scenarios() {
        let requests = vec![
            scenario_backed_request_with_srp(
                "earth",
                GravParam::new(398600.4418),
                6378.137,
                6678.0,
                vec![0.0, 60.0],
            ),
            scenario_backed_request_with_srp(
                "earth",
                GravParam::new(398600.4418),
                6378.137,
                6778.0,
                vec![30.0, 120.0],
            ),
            scenario_backed_request_with_srp(
                "earth",
                GravParam::new(398600.4418),
                6378.137,
                6878.0,
                vec![90.0, 180.0],
            ),
        ];
        let spice = CountingSpice::new();
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);

        let response = BatchPropagationService::run_with_parallelism(requests, ctx, Some(1))
            .expect("shared-scenario batch should succeed");

        assert_eq!(response.success_count(), 3);
        assert_eq!(response.failure_count(), 0);
        assert_eq!(spice.vector_batch_calls(), 1);
    }

    #[test]
    fn batch_resolves_distinct_scenarios_in_separate_groups() {
        let requests = vec![
            scenario_backed_request_with_srp(
                "earth",
                GravParam::new(398600.4418),
                6378.137,
                6678.0,
                vec![0.0, 120.0],
            ),
            scenario_backed_request_with_srp(
                "moon",
                GravParam::new(4902.800066),
                1737.4,
                1837.4,
                vec![0.0, 120.0],
            ),
            scenario_backed_request_with_srp(
                "earth",
                GravParam::new(398600.4418),
                6378.137,
                6978.0,
                vec![60.0, 180.0],
            ),
        ];
        let spice = CountingSpice::new();
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);

        let response = BatchPropagationService::run_with_parallelism(requests, ctx, Some(1))
            .expect("multi-scenario batch should succeed");

        assert_eq!(response.success_count(), 3);
        assert_eq!(response.failure_count(), 0);
        assert_eq!(spice.vector_batch_calls(), 2);
    }

    #[test]
    fn batch_mixes_scenario_backed_and_spec_backed_requests() {
        let requests = vec![
            scenario_backed_request_with_srp(
                "earth",
                GravParam::new(398600.4418),
                6378.137,
                6678.0,
                vec![0.0, 120.0],
            ),
            two_body_request(6778.0),
            scenario_backed_request_with_srp(
                "earth",
                GravParam::new(398600.4418),
                6378.137,
                6878.0,
                vec![60.0, 180.0],
            ),
        ];
        let spice = CountingSpice::new();
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);

        let response = BatchPropagationService::run_with_parallelism(requests, ctx, Some(1))
            .expect("mixed batch should succeed");

        assert_eq!(response.success_count(), 3);
        assert_eq!(response.failure_count(), 0);
        assert_eq!(spice.vector_batch_calls(), 1);
    }

    #[test]
    fn batch_group_resolution_failure_is_isolated_to_the_affected_group() {
        let requests = vec![
            scenario_backed_request_with_srp(
                "earth",
                GravParam::new(398600.4418),
                6378.137,
                6678.0,
                vec![0.0, 120.0],
            ),
            invalid_scenario_backed_request(vec![0.0, 120.0]),
            scenario_backed_request_with_srp(
                "earth",
                GravParam::new(398600.4418),
                6378.137,
                6878.0,
                vec![60.0, 180.0],
            ),
            invalid_scenario_backed_request(vec![60.0, 180.0]),
        ];
        let spice = CountingSpice::new();
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);

        let response = BatchPropagationService::run_with_parallelism(requests, ctx, Some(1))
            .expect("batch envelope should succeed");

        assert!(response.results[0].is_ok());
        assert!(response.results[1].is_err());
        assert!(response.results[2].is_ok());
        assert!(response.results[3].is_err());
        assert_eq!(response.success_count(), 2);
        assert_eq!(response.failure_count(), 2);
        assert_eq!(spice.vector_batch_calls(), 1);
    }

    #[test]
    fn batch_architecture_surface_is_canonical() {
        let source = include_str!("batch.rs");
        let production_surface = source
            .split("#[cfg(test)]")
            .next()
            .expect("batch source should contain production code before tests");

        assert!(
            production_surface.contains("pub fn run_with_parallelism("),
            "batch service should expose the canonical run_with_parallelism entrypoint"
        );
        assert!(
            !production_surface.contains("pub fn run_with_context("),
            "batch service should not expose a second public entrypoint"
        );
    }
}
