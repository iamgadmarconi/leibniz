//! Golden-file fixed-seed test for the frozen `simulate-adcs` JSON schema
//! (MILESTONE KEY, owned by the adcs-config-transport package).
//!
//! The canonical `example()` envelope is dispatched through
//! `registry::dispatch` with the analytic backend and compared against the
//! committed fixture `fixtures/simulate_adcs_golden.json` (generated ONCE
//! from the implemented code): exact seed and row count, every stored
//! float within 1e-9 relative or 1e-12 absolute (platform-safe for libm
//! trig differences), plus in-process byte-identical double dispatch
//! (bit-exact determinism).
//!
//! Regeneration (only on a sanctioned physics/schema change):
//! `cargo test -p leibniz-config --test adcs_golden -- --ignored --nocapture`
//! and copy the printed JSON into the fixture.

use leibniz_config::{
    OutputOptions,
    registry::{self, Backend, OperationOutput},
};
use native_core::{environment::bodies::BodyRegistry, runtime::context::Context};
use serde_json::{Value, json};

/// Analytic backend stand-in: identity frames, zero ephemeris (the
/// `simulate-adcs` operation consults neither — analytic dipole/sun models
/// only).
struct NullSpice;

impl native_core::environment::spice::SpiceBackend for NullSpice {
    fn load_kernels(&self) -> native_core::runtime::errors::LeibnizResult<()> {
        Ok(())
    }

    fn validate_body_fixed_frame(
        &self,
        body_name: &str,
    ) -> native_core::runtime::errors::LeibnizResult<String> {
        Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
    }

    fn pxform(
        &self,
        _from_frame: &str,
        _to_frame: &str,
        _et: f64,
    ) -> native_core::runtime::errors::LeibnizResult<[[f64; 3]; 3]> {
        Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
    }

    fn sxform(
        &self,
        _from_frame: &str,
        _to_frame: &str,
        _et: f64,
    ) -> native_core::runtime::errors::LeibnizResult<[[f64; 6]; 6]> {
        let mut identity = [[0.0; 6]; 6];
        for (index, row) in identity.iter_mut().enumerate() {
            row[index] = 1.0;
        }
        Ok(identity)
    }

    fn spkezr(
        &self,
        _target: &str,
        _et: f64,
        _frame: &str,
        _abcorr: &str,
        _observer: &str,
    ) -> native_core::runtime::errors::LeibnizResult<[f64; 6]> {
        Ok([0.0; 6])
    }
}

/// Dispatch the exact canonical `example()` envelope through the registry
/// with the analytic backend.
fn dispatch_example(spice: &NullSpice, bodies: &BodyRegistry) -> OperationOutput {
    let envelope = registry::example("simulate-adcs").expect("simulate-adcs ships an example");
    assert_eq!(envelope["operation"], "simulate-adcs");
    assert_eq!(envelope["schema_version"], "1");
    let ctx = Context::new(spice, bodies);
    registry::dispatch(
        "simulate-adcs",
        envelope["spec"].clone(),
        ctx,
        Backend::AnalyticOnly,
        &OutputOptions::default(),
    )
    .expect("example dispatch succeeds")
}

/// Build the golden digest of one dispatch output: seed, final time, the
/// full final flat state (attitude-only 3-wheel layout, dim 10: q 4 +
/// omega 3 + wheel momenta 3), the last telemetry row, and the row count.
fn digest(output: &OperationOutput) -> Value {
    let rows = output.rows.as_ref().expect("simulate-adcs emits rows");
    let last = rows.last().expect("at least one telemetry row");
    json!({
        "operation": "simulate-adcs",
        "seed": output.json["seed"],
        "t_final_s": output.json["t_final_s"],
        "final_state_flat": output.json["final_state_flat"],
        "row_count": rows.len(),
        "last_row": {
            "q_true": last["q_true"],
            "omega_true": last["omega_true"],
            "torque_cmd": last["torque_cmd"],
        },
    })
}

/// Golden float comparison: within 1e-9 relative or 1e-12 absolute.
fn assert_float_close(actual: f64, expected: f64, label: &str) {
    let tolerance = 1.0e-12_f64.max(1.0e-9 * expected.abs());
    assert!(
        (actual - expected).abs() <= tolerance,
        "{label}: actual {actual} differs from golden {expected} by more \
         than {tolerance:e}",
    );
}

/// Compare a JSON array of floats element-wise against the golden values.
fn assert_float_array_close(actual: &Value, expected: &Value, label: &str) {
    let actual = actual
        .as_array()
        .unwrap_or_else(|| panic!("{label}: actual not an array"));
    let expected = expected
        .as_array()
        .unwrap_or_else(|| panic!("{label}: golden not an array"));
    assert_eq!(
        actual.len(),
        expected.len(),
        "{label}: length differs from golden",
    );
    for (index, (a, e)) in actual.iter().zip(expected).enumerate() {
        assert_float_close(
            a.as_f64()
                .unwrap_or_else(|| panic!("{label}[{index}]: actual not a float")),
            e.as_f64()
                .unwrap_or_else(|| panic!("{label}[{index}]: golden not a float")),
            &format!("{label}[{index}]"),
        );
    }
}

/// MILESTONE KEY: the dispatched example matches the committed golden
/// fixture and double dispatch is bit-exact.
#[test]
fn golden_fixture_matches_and_double_dispatch_is_bit_exact() {
    let golden: Value = serde_json::from_str(include_str!("fixtures/simulate_adcs_golden.json"))
        .expect("golden fixture parses");
    assert_eq!(golden["operation"], "simulate-adcs");

    let spice = NullSpice;
    let bodies = BodyRegistry::default_solar_system();
    let first = dispatch_example(&spice, &bodies);
    let actual = digest(&first);

    // Exact integer invariants.
    assert_eq!(actual["seed"], golden["seed"], "seed must match exactly");
    assert_eq!(
        actual["row_count"], golden["row_count"],
        "row count must match exactly",
    );

    // Floats within 1e-9 relative / 1e-12 absolute.
    assert_float_close(
        actual["t_final_s"].as_f64().expect("t_final_s float"),
        golden["t_final_s"]
            .as_f64()
            .expect("golden t_final_s float"),
        "t_final_s",
    );
    assert_float_array_close(
        &actual["final_state_flat"],
        &golden["final_state_flat"],
        "final_state_flat",
    );
    // The attitude-only 3-wheel layout has dim 10 (q 4 + omega 3 + wheels 3).
    assert_eq!(
        actual["final_state_flat"]
            .as_array()
            .expect("final_state_flat array")
            .len(),
        10,
        "attitude-only 3-wheel layout dim",
    );
    for channel in ["q_true", "omega_true", "torque_cmd"] {
        assert_float_array_close(
            &actual["last_row"][channel],
            &golden["last_row"][channel],
            &format!("last_row.{channel}"),
        );
    }

    // Bit-exact determinism: a second in-process dispatch serializes
    // byte-identically (json body and rows alike).
    let second = dispatch_example(&spice, &bodies);
    assert_eq!(
        serde_json::to_string(&first.json).expect("serialize first json"),
        serde_json::to_string(&second.json).expect("serialize second json"),
        "double dispatch must produce byte-identical JSON bodies",
    );
    assert_eq!(
        serde_json::to_string(&first.rows).expect("serialize first rows"),
        serde_json::to_string(&second.rows).expect("serialize second rows"),
        "double dispatch must produce byte-identical rows",
    );
}

/// Fixture regenerator (run manually with `-- --ignored --nocapture` and
/// copy the printed JSON into `fixtures/simulate_adcs_golden.json`; only
/// on a sanctioned physics/schema change).
#[test]
#[ignore = "manual fixture regeneration only"]
fn print_regenerated_golden_fixture() {
    let spice = NullSpice;
    let bodies = BodyRegistry::default_solar_system();
    let output = dispatch_example(&spice, &bodies);
    println!(
        "{}",
        serde_json::to_string_pretty(&digest(&output)).expect("serialize digest"),
    );
}
