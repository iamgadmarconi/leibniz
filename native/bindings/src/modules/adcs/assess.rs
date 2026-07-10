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
//! `assess-payload` is SPICE-free BY CONSTRUCTION: the ADCS component
//! input's truth orbit is an analytic Kepler reference (or a coupled
//! two-body base), and the achieved-access targets are analytic Kepler
//! orbits or fixed inertial states — the operation consults no ephemeris,
//! no frame rotations, and no time conversions (the registry entry declares
//! `backend_requirement: analytic_or_full`). The vendored [`NullSpice`] backend (copied from
//! `native/cli/src/runtime.rs`) therefore satisfies the `Context` plumbing
//! without ever being exercised.
//!
//! GIL INVARIANT: the whole run is pure Rust — there is no
//! controller-callback path in the assess op — so the body executes inside
//! `py.detach` (GIL released).

use leibniz_config::registry::Backend;
use native_core::{
    environment::{
        bodies::BodyRegistry,
        spice::{SpiceBackend, SpiceCapabilities},
    },
    runtime::{context::Context, errors::LeibnizResult},
};
use pyo3::prelude::*;

use crate::support::json_ops::run_json_operation;

/// A restricted backend that permits only same-frame identities.
///
/// The assess operation is analytic by construction and never asks for
/// ephemerides or cross-frame transforms. Those calls fail loudly so a future
/// dependency expansion cannot silently fabricate physics.
struct NullSpice;

impl SpiceBackend for NullSpice {
    fn capabilities(&self) -> SpiceCapabilities {
        SpiceCapabilities::NONE
    }

    fn load_kernels(&self) -> LeibnizResult<()> {
        Ok(())
    }

    fn validate_body_fixed_frame(&self, _body_name: &str) -> LeibnizResult<String> {
        Err(native_core::runtime::errors::LeibnizError::runtime(
            "assess analytic context does not provide body-fixed frames",
        ))
    }

    fn pxform(&self, from_frame: &str, to_frame: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
        if from_frame.eq_ignore_ascii_case(to_frame) {
            return Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]);
        }
        Err(native_core::runtime::errors::LeibnizError::runtime(
            "assess analytic context does not provide cross-frame transforms",
        ))
    }

    fn sxform(&self, from_frame: &str, to_frame: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
        if !from_frame.eq_ignore_ascii_case(to_frame) {
            return Err(native_core::runtime::errors::LeibnizError::runtime(
                "assess analytic context does not provide cross-frame transforms",
            ));
        }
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
        Err(native_core::runtime::errors::LeibnizError::runtime(
            "assess analytic context does not provide ephemeris states",
        ))
    }
}

/// Run one `assess-payload` operation from a JSON spec string, returning
/// the response envelope as a compact JSON string.
///
/// `spec_json` is the frozen `assess-payload` transport schema shared with
/// the CLI (`leibniz_config::dto::assess`): an embedded ADCS component spec
/// under the legacy `simulate` key, the `payload` under assessment, and
/// the `metrics` selections.
///
/// Failures carry the `CliError` display — kind, JSON-pointer path
/// (when located), and message — mapped by kind through the shared
/// `support::json_ops` runner (`Runtime` raises `RuntimeError`,
/// everything else `ValueError` — the `to_py_err` policy).
#[pyfunction]
pub(crate) fn assess_payload(py: Python<'_>, spec_json: &str) -> PyResult<String> {
    // Pure-Rust execution (no controller path exists for assess): execute
    // the whole parse + component-evaluation + assess pipeline with the GIL
    // released.
    run_json_operation(py, spec_json, |value| {
        // Local borrows only: the null backend and registry live for the
        // duration of the run (the CLI `Runtime` pattern, inlined).
        let spice = NullSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        leibniz_config::operations::assess::run(value, ctx, Backend::AnalyticOnly)
    })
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
        spec["simulate"]["adcs"]["run"]["tick_count"] = serde_json::json!(tick_count);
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
