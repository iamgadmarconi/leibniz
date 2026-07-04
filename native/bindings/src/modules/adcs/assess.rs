//! `assess_payload` pyfunction (M11, owned by the assess-python-surface
//! package).
//!
//! Requests are marshaled as JSON strings through the SINGLE frozen
//! transport schema (`leibniz_config::dto::assess`, dispatched via
//! `leibniz_config::operations::assess::run`) — never a parallel typed
//! tree — so the CLI, Python, and the golden tests share exactly one
//! `assess-payload` config schema. serde stays confined to
//! `leibniz-config` and this bindings crate; `native-core` never sees it.
//!
//! # Why a null SPICE backend is sound here
//!
//! `assess-payload` is SPICE-free BY CONSTRUCTION: the embedded closed-loop
//! simulation's truth orbit is an analytic Kepler reference (or a coupled
//! two-body base), and the achieved-access targets are analytic Kepler
//! orbits or fixed inertial states — the operation consults no ephemeris,
//! no frame rotations, and no time conversions (the registry entry declares
//! `needs_spice: false`). The vendored [`NullSpice`] backend (copied from
//! `native/cli/src/runtime.rs`) therefore satisfies the `Context` plumbing
//! without ever being exercised.
//!
//! GIL INVARIANT (the frozen rule of `modules/adcs/simulate.rs`): the whole
//! run is pure Rust — there is no controller-callback path in the assess
//! op — so the body executes inside `py.detach` (GIL released).

use leibniz_config::{CliError, registry::Backend};
use native_core::{
    environment::{bodies::BodyRegistry, spice::SpiceBackend},
    runtime::{context::Context, errors::LeibnizResult},
};
use pyo3::{exceptions::PyValueError, prelude::*};

/// A SPICE backend that returns identity transforms and zero-state vectors.
///
/// Vendored from `native/cli/src/runtime.rs` (`publish = false`, so it
/// cannot be depended on as a library): identity `pxform`/`sxform`, zero
/// `spkezr`, `IAU_<BODY>` frame names, err-free kernel loading. `furnsh`,
/// `utc2et`, `et2utc` and `spk_coverage` keep the trait's erroring
/// defaults — the assess op consults none of them.
struct NullSpice;

impl SpiceBackend for NullSpice {
    fn load_kernels(&self) -> LeibnizResult<()> {
        Ok(())
    }

    fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
        Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
    }

    fn pxform(&self, _from_frame: &str, _to_frame: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
        Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
    }

    fn sxform(&self, _from_frame: &str, _to_frame: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
        let mut m = [[0.0f64; 6]; 6];
        for (i, row) in m.iter_mut().enumerate() {
            row[i] = 1.0;
        }
        Ok(m)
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

/// Run one `assess-payload` operation from a JSON spec string, returning
/// the response envelope as a compact JSON string.
///
/// `spec_json` is the frozen `assess-payload` transport schema shared with
/// the CLI (`leibniz_config::dto::assess`): an embedded `simulate-adcs`
/// spec under `simulate`, the `payload` under assessment, and the `metrics`
/// selections.
///
/// Failures map to `ValueError` carrying the `CliError` display — kind,
/// JSON-pointer path (when located), and message — the same policy as
/// `lower_spec` in `simulate.rs`.
#[pyfunction]
pub(crate) fn assess_payload(py: Python<'_>, spec_json: &str) -> PyResult<String> {
    // Pure-Rust run (no controller path exists for assess): execute the
    // whole parse + simulate + assess pipeline with the GIL released.
    py.detach(move || -> Result<String, String> {
        let value: serde_json::Value = serde_json::from_str(spec_json)
            .map_err(|e| CliError::from(e).at("/spec").to_string())?;
        // Local borrows only: the null backend and registry live for the
        // duration of the run (the CLI `Runtime` pattern, inlined).
        let spice = NullSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let output = leibniz_config::operations::assess::run(value, ctx, Backend::AnalyticOnly)
            .map_err(|err| err.to_string())?;
        serde_json::to_string(&output.json).map_err(|err| CliError::from(err).to_string())
    })
    .map_err(PyValueError::new_err)
}

#[cfg(test)]
mod tests {
    use pyo3::prelude::*;

    use super::assess_payload;

    /// The canonical `assess-payload` example spec (the envelope's `spec`
    /// member), shrunk for test speed.
    fn example_spec(tick_count: u64) -> String {
        let envelope = leibniz_config::registry::example("assess-payload")
            .expect("assess-payload ships an example");
        let mut spec = envelope["spec"].clone();
        spec["simulate"]["run"]["tick_count"] = serde_json::json!(tick_count);
        serde_json::to_string(&spec).expect("spec serializes")
    }

    #[test]
    fn assess_payload_runs_the_example_spec_and_returns_the_envelope() {
        Python::initialize();
        Python::attach(|py| {
            let out = assess_payload(py, &example_spec(20)).expect("example spec runs");
            let json: serde_json::Value = serde_json::from_str(&out).expect("output is JSON");
            assert_eq!(json["ok"], serde_json::json!(true));
            assert_eq!(json["operation"], serde_json::json!("assess-payload"));
            assert_eq!(json["payload"], serde_json::json!("camera"));
            assert!(json["pointing"].is_object(), "pointing metric selected");
            assert!(json["access"].is_object(), "access metric selected");
            assert!(
                json["requirements"]["verdicts"].is_array(),
                "a pointing requirement was declared"
            );
            // Skipped metric serializes as null (the frozen output shape).
            assert!(json["agility"].is_null(), "agility metric not selected");
        });
    }

    #[test]
    fn assess_payload_is_deterministic_for_a_fixed_seed() {
        Python::initialize();
        Python::attach(|py| {
            let spec = example_spec(10);
            let a = assess_payload(py, &spec).expect("first run");
            let b = assess_payload(py, &spec).expect("second run");
            assert_eq!(a, b, "seeded assess runs must be bit-identical");
        });
    }

    #[test]
    fn transport_errors_surface_as_value_error_with_json_pointer() {
        Python::initialize();
        Python::attach(|py| {
            // Unknown key: rejected by deny_unknown_fields at /spec.
            let err = assess_payload(py, r#"{"not_a_field": 1}"#)
                .expect_err("unknown key must be rejected");
            let message = err.to_string();
            assert!(
                message.contains("/spec"),
                "error must carry the JSON-pointer path: {message}"
            );

            // Malformed JSON: parse error, still a ValueError at /spec.
            let err = assess_payload(py, "{not json").expect_err("bad JSON must be rejected");
            let message = err.to_string();
            assert!(
                message.contains("/spec"),
                "parse errors carry the /spec path: {message}"
            );
        });
    }
}
