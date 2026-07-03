//! `simulate_adcs` / `simulate_adcs_batch` pyfunctions.
//!
//! Requests are marshaled as JSON strings through the SINGLE frozen
//! transport schema (`leibniz_config::dto::adcs::adcs_request_from_json`)
//! — never a parallel typed-wrapper tree — so the CLI, Python, and the
//! golden tests share exactly one ADCS config schema. serde stays confined
//! to `leibniz-config`; this module only forwards strings.
//!
//! GIL INVARIANT (code-review guard, enforced by a source-scan test in
//! `mod.rs`): the controller-free `simulate_adcs` path and the batch path
//! are pure Rust and MUST run inside `py.detach` (GIL released); the
//! Python-controller path MUST NOT detach — the callback re-enters Python
//! every control tick and needs the GIL held (the same integrator rule as
//! `support/py_callbacks.rs`).

use leibniz_config::dto::adcs::adcs_request_from_json;
use native_core::adcs::{AocsSimulationRequest, AocsSimulationService, BatchAocsSimulationService};
use pyo3::{exceptions::PyValueError, prelude::*};

use crate::{
    support::{py_callbacks::validate_callable, py_errors::to_py_err},
    types::adcs::{
        controller::PyAttitudeControllerAdapter,
        result::{PyAdcsBatchItem, PyAdcsResult},
    },
};

/// Lower one JSON spec string through the single frozen transport schema.
/// A transport failure maps to `ValueError` whose message carries the
/// `CliError` kind, JSON-pointer path (when located), and message.
fn lower_spec(spec_json: &str) -> PyResult<AocsSimulationRequest> {
    adcs_request_from_json(spec_json).map_err(|err| PyValueError::new_err(err.to_string()))
}

/// Run one closed-loop AOCS simulation from a JSON spec string.
///
/// `spec_json` is the frozen `simulate-adcs` transport schema shared with
/// the CLI (`leibniz_config::dto::adcs`).
///
/// `controller` (optional) is a Python control law: either an object with
/// a callable `control(inputs)` attribute or a bare callable. It receives
/// a `PyControlInputs` snapshot every control tick and must return a
/// sequence of exactly 3 finite floats — the commanded body torque, N*m
/// (dipole-emitting Python laws are deferred). The request must still
/// declare a syntactically valid built-in controller config (e.g. the pd
/// fallback gains): its pairing validations (output-kind/actuator
/// compatibility) apply as usual, and the Python law replaces the built
/// controller at prepare time via the core
/// `PreparedAocsSimulation::with_controller_override` seam.
#[pyfunction]
#[pyo3(signature = (spec_json, controller = None))]
pub(crate) fn simulate_adcs(
    py: Python<'_>,
    spec_json: &str,
    controller: Option<Bound<'_, PyAny>>,
) -> PyResult<PyAdcsResult> {
    let request = lower_spec(spec_json)?;
    let response = match controller {
        None => py
            // Pure-Rust closed loop: run the whole simulation with the GIL
            // released (the frozen detach invariant; see the module docs).
            .detach(move || AocsSimulationService::simulate(request))
            .map_err(to_py_err)?,
        Some(controller) => {
            // Accept an object with a callable `control` attribute OR a
            // bare callable (mirrors the adapter's tick-time dispatch).
            match controller.getattr("control") {
                Ok(attr) if attr.is_callable() => {}
                _ => validate_callable("controller", &controller)?,
            }
            let adapter = Box::new(PyAttitudeControllerAdapter::new(controller.unbind()));
            // Deliberately NO py.detach: the Python control law re-enters
            // Python every control tick and needs the GIL held (the
            // py_callbacks integrator rule). `simulate_with_controller`
            // wraps the run in the SAME `adcs.simulate` observability span
            // as the controller-free path — callback-driven runs must not
            // be invisible to the service metrics.
            AocsSimulationService::simulate_with_controller(request, adapter).map_err(to_py_err)?
        }
    };
    Ok(PyAdcsResult::from_response(response))
}

/// Run a batch of closed-loop AOCS simulations (rayon sweep) from JSON
/// spec strings.
///
/// Every spec is lowered through the single frozen transport schema before
/// any simulation runs; a lowering failure names the offending index. The
/// sweep itself runs with the GIL released.
///
/// Returns one `PyAdcsBatchItem` per input spec, input order preserved:
/// per-item simulation failures are captured on the item (`error`), never
/// raised — mirroring the core batch's failure-isolation contract
/// (`adcs/simulation/batch.rs`) and the frozen `propagate_batch_typed`
/// precedent. One bad seed in a Monte Carlo sweep must never discard the
/// other completed results.
///
/// There is deliberately NO `controller` parameter: Python-callback
/// controllers are disallowed in rayon sweeps (plan decision — a Python
/// law would serialize the sweep on the GIL and break the pure-Rust
/// detach invariant). Use `simulate_adcs` for callback-driven runs.
#[pyfunction]
#[pyo3(signature = (specs_json, max_threads = None))]
pub(crate) fn simulate_adcs_batch(
    py: Python<'_>,
    specs_json: Vec<String>,
    max_threads: Option<usize>,
) -> PyResult<Vec<PyAdcsBatchItem>> {
    let mut requests = Vec::with_capacity(specs_json.len());
    for (index, spec_json) in specs_json.iter().enumerate() {
        let request = adcs_request_from_json(spec_json).map_err(|err| {
            PyValueError::new_err(format!("simulate_adcs_batch item {index}: {err}"))
        })?;
        requests.push(request);
    }
    let response = py
        .detach(move || BatchAocsSimulationService::run_with_parallelism(requests, max_threads))
        .map_err(to_py_err)?;
    Ok(response
        .results
        .into_iter()
        .map(PyAdcsBatchItem::from_core)
        .collect())
}

#[cfg(test)]
mod tests {
    use pyo3::prelude::*;

    use super::simulate_adcs_batch;

    /// One canonical example spec with the given tick count (the committed
    /// `simulate-adcs` example, shrunk for test speed).
    fn spec_with_tick_count(tick_count: u64) -> String {
        let envelope = leibniz_config::registry::example("simulate-adcs")
            .expect("simulate-adcs ships an example");
        let mut spec = envelope["spec"].clone();
        spec["run"]["tick_count"] = serde_json::json!(tick_count);
        serde_json::to_string(&spec).expect("spec serializes")
    }

    /// Failure isolation (the core batch contract, surfaced through the
    /// binding): one failing item must NOT discard the other completed
    /// results — the binding returns per-item response/error records
    /// instead of raising a whole-batch ValueError.
    #[test]
    fn batch_surfaces_per_item_errors_without_discarding_completed_results() {
        Python::initialize();
        Python::attach(|py| {
            // Item 0 succeeds; item 1 fails request validation
            // (tick_count 0) AFTER lowering, i.e. inside the sweep.
            let specs = vec![spec_with_tick_count(3), spec_with_tick_count(0)];
            let items = simulate_adcs_batch(py, specs, Some(1)).expect("the batch itself succeeds");
            assert_eq!(items.len(), 2, "one record per input item");

            assert!(items[0].error.is_none(), "item 0 completed: {:?}", items[0]);
            let result = items[0].result.as_ref().expect("item 0 carries a result");
            assert_eq!(
                result.inner.telemetry.times_s.len(),
                4,
                "3 ticks + terminal"
            );

            assert!(items[1].result.is_none(), "item 1 failed: {:?}", items[1]);
            let error = items[1].error.as_ref().expect("item 1 carries the error");
            assert!(
                error.message.contains("tick_count"),
                "error must name the failing field: {}",
                error.message,
            );
        });
    }
}
