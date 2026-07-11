//! Operation-level tests for the frozen `assess-payload` JSON schema (owned
//! by the assess-config-transport package): end-to-end registry dispatch of
//! the canonical example, bit-exact double dispatch (fixed-seed determinism
//! through the whole op), JSON-pointer validation failures, catalog listing,
//! and hardware-derived budget limits.

use leibniz_config::{
    OutputOptions, OutputProjection,
    registry::{self, Backend, OperationOutput},
};
use native_core::{environment::bodies::BodyRegistry, runtime::context::Context};
use serde_json::{Value, json};

/// Analytic backend stand-in: identity frames, zero ephemeris (the
/// `assess-payload` operation consults neither — the truth orbit and target
/// ephemeris are analytic).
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

/// The canonical example's `spec` member.
fn example_spec() -> Value {
    let envelope = registry::example("assess-payload").expect("assess-payload ships an example");
    assert_eq!(envelope["operation"], "assess-payload");
    assert_eq!(envelope["schema_version"], "1");
    envelope["spec"].clone()
}

/// Dispatch a spec through the registry with the analytic backend.
fn dispatch(spice: &NullSpice, bodies: &BodyRegistry, spec: Value) -> OperationOutput {
    let ctx = Context::new(spice, bodies);
    registry::dispatch(
        "assess-payload",
        spec,
        ctx,
        Backend::AnalyticOnly,
        &OutputOptions::default(),
    )
    .expect("dispatch succeeds")
}

/// Validate a spec, expecting rejection, and return the error.
fn expect_invalid(spec: Value) -> leibniz_config::error::CliError {
    registry::validate_structural("assess-payload", spec, &Default::default())
        .expect_err("spec must be rejected")
}

// ── 1) end-to-end example dispatch ───────────────────────────────────────────

#[test]
fn example_dispatches_end_to_end() {
    let spice = NullSpice;
    let bodies = BodyRegistry::default_solar_system();
    let output = dispatch(&spice, &bodies, example_spec());
    assert!(
        output.rows.is_none(),
        "canonical dispatch constructs no rows"
    );
    let json = &output.json;

    assert_eq!(json["ok"], true);
    assert_eq!(json["operation"], "assess-payload");
    assert_eq!(json["payload"], "camera");

    // Pointing metric: object with finite mean_rad <= max_rad.
    let pointing = json["pointing"]
        .as_object()
        .expect("pointing metric selected: object present");
    let mean_rad = pointing["mean_rad"].as_f64().expect("mean_rad number");
    let max_rad = pointing["max_rad"].as_f64().expect("max_rad number");
    assert!(mean_rad.is_finite(), "mean_rad must be finite: {mean_rad}");
    assert!(
        mean_rad <= max_rad,
        "mean_rad {mean_rad} must be at most max_rad {max_rad}",
    );

    // Budgets metric: per_wheel parallels the 3 declared wheels.
    let per_wheel = json["budgets"]["per_wheel"]
        .as_array()
        .expect("budgets metric selected: per_wheel array");
    assert_eq!(per_wheel.len(), 3, "the example declares 3 wheels");

    // Access metric: geometric + achieved arrays, efficiency null-or-number.
    let access = json["access"]
        .as_object()
        .expect("access metric selected: object present");
    assert!(access["geometric"].is_array(), "geometric windows array");
    assert!(access["achieved"].is_array(), "achieved windows array");
    assert!(
        access["efficiency"].is_null() || access["efficiency"].is_f64(),
        "efficiency must be null or a number, got {:?}",
        access["efficiency"],
    );

    // Requirements: declared pointing requirement yields a pointing_accuracy
    // verdict.
    let verdicts = json["requirements"]["verdicts"]
        .as_array()
        .expect("requirements verdicts array");
    assert!(
        verdicts
            .iter()
            .any(|verdict| verdict["name"] == "pointing_accuracy"),
        "a pointing_accuracy verdict must be present: {verdicts:?}",
    );

    let row_output = registry::dispatch_with_projection(
        "assess-payload",
        example_spec(),
        Context::new(&spice, &bodies),
        Backend::AnalyticOnly,
        &OutputOptions::default(),
        OutputProjection::NdjsonRows,
    )
    .expect("assess row projection succeeds");
    assert_eq!(row_output.json, json!({ "ok": true }));
    assert!(row_output.rows.is_some(), "access assessment emits rows");
}

// ── 2) bit-exact determinism ─────────────────────────────────────────────────

#[test]
fn double_dispatch_is_bit_exact() {
    let spice = NullSpice;
    let bodies = BodyRegistry::default_solar_system();
    let first = dispatch(&spice, &bodies, example_spec());
    let second = dispatch(&spice, &bodies, example_spec());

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

// ── 3) JSON-pointer validation failures ──────────────────────────────────────

#[test]
fn validate_rejects_bad_specs_with_json_pointers() {
    // (a) unknown top-level key (deny_unknown_fields).
    let mut spec = example_spec();
    spec["not_a_field"] = json!(1);
    let err = expect_invalid(spec);
    assert!(
        err.message.contains("not_a_field") || err.message.contains("unknown field"),
        "unknown-key rejection must name the offense: {}",
        err.message,
    );

    // (b) pointing metric with a payload lacking boresight_b.
    let mut spec = example_spec();
    spec["payload"] = json!({ "name": "camera" });
    spec["metrics"] = json!({ "pointing": {} });
    let err = expect_invalid(spec);
    let path = err.path.as_deref().unwrap_or_default();
    assert!(
        path.contains("/spec/metrics"),
        "pointing-without-boresight must point at /spec/metrics, got {path:?}",
    );

    // (c) access metric with a payload lacking fov.
    let mut spec = example_spec();
    spec["payload"] = json!({ "name": "camera", "boresight_b": [1.0, 0.0, 0.0] });
    spec["metrics"] = json!({
        "access": {
            "target": { "type": "fixed", "state": [6800.0, 0.0, 0.0, 0.0, 0.0, 0.0] },
            "sample_step_s": 30.0
        }
    });
    let err = expect_invalid(spec);
    let path = err.path.as_deref().unwrap_or_default();
    assert!(
        path.contains("/spec/metrics"),
        "access-without-fov must point at /spec/metrics, got {path:?}",
    );

    // (d) payload reference_b without boresight_b (core builder rule).
    let mut spec = example_spec();
    spec["payload"] = json!({ "name": "camera", "reference_b": [0.0, 1.0, 0.0] });
    spec["metrics"] = json!({});
    let err = expect_invalid(spec);
    let path = err.path.as_deref().unwrap_or_default();
    assert!(
        path.contains("/spec/payload"),
        "reference-without-boresight must point at /spec/payload, got {path:?}",
    );

    // (e) negative accuracy_rad (core PointingRequirement rule).
    let mut spec = example_spec();
    spec["payload"]["pointing"]["accuracy_rad"] = json!(-0.1);
    let err = expect_invalid(spec);
    let path = err.path.as_deref().unwrap_or_default();
    assert!(
        path.contains("/spec/payload"),
        "negative accuracy_rad must point at /spec/payload, got {path:?}",
    );
}

// ── 3b) metric selection: omitted sections skip the metric ───────────────────

/// The frozen schema contract: an OMITTED `metrics.pointing` section skips
/// the pointing metric (and the requirements verdicts that depend on it),
/// even when the payload declares a boresight and a pointing requirement.
#[test]
fn omitted_pointing_metric_yields_null_pointing_and_requirements() {
    let spice = NullSpice;
    let bodies = BodyRegistry::default_solar_system();
    let mut spec = example_spec();
    spec["metrics"] = json!({ "budgets": {} });
    let output = dispatch(&spice, &bodies, spec);
    assert_eq!(output.json["ok"], true);
    assert!(
        output.json["pointing"].is_null(),
        "metrics.pointing omitted: the pointing section must be null, got {:?}",
        output.json["pointing"],
    );
    assert!(
        output.json["requirements"].is_null(),
        "requirements depend on the pointing report: null too, got {:?}",
        output.json["requirements"],
    );
    assert!(
        output.json["budgets"].is_object(),
        "the selected budgets metric is still computed",
    );
}

// ── 3c) statically checkable access preconditions at validate time ───────────

/// Every statically checkable access precondition must be rejected by
/// `validate` (no embedded simulation run) with a /spec/metrics/access
/// pointer.
#[test]
fn validate_rejects_statically_checkable_access_preconditions() {
    let expect_access_pointer = |spec: Value, what: &str| {
        let err = expect_invalid(spec);
        let path = err.path.as_deref().unwrap_or_default();
        assert!(
            path.contains("/spec/metrics/access"),
            "{what} must point at /spec/metrics/access, got {path:?} ({})",
            err.message,
        );
    };

    // (a) zero sample step.
    let mut spec = example_spec();
    spec["metrics"]["access"]["sample_step_s"] = json!(0.0);
    expect_access_pointer(spec, "zero sample_step_s");

    // (b) negative Brent tolerance (silently degrades every window edge to
    // the coarse-sample bracket midpoint if let through).
    let mut spec = example_spec();
    spec["metrics"]["access"]["brent_tol_s"] = json!(-1.0e-3);
    expect_access_pointer(spec, "negative brent_tol_s");

    // (c) reversed time span.
    let mut spec = example_spec();
    spec["metrics"]["access"]["time_span_s"] = json!([30.0, 10.0]);
    expect_access_pointer(spec, "reversed time_span_s");

    // (d) time span outside the simulation span (the example simulates
    // t in [0, 60]).
    let mut spec = example_spec();
    spec["metrics"]["access"]["time_span_s"] = json!([0.0, 1.0e6]);
    expect_access_pointer(spec, "out-of-span time_span_s");

    // (e) rectangular FOV without the required payload reference_b.
    let mut spec = example_spec();
    spec["payload"]["fov"] = json!({
        "type": "rectangular",
        "cross_track_rad": 0.3,
        "along_track_rad": 0.2
    });
    spec["payload"]["pointing"]["accuracy_rad"] = json!(0.05);
    expect_access_pointer(spec, "rectangular FOV without reference_b");

    // (f) pointing accuracy at/above the FOV half-angle (the within-budget
    // tier's shrunk FOV would not stay strictly positive).
    let mut spec = example_spec();
    spec["payload"]["pointing"]["accuracy_rad"] = json!(0.4);
    expect_access_pointer(spec, "accuracy above the FOV half-angle");
}

// ── 3d) run-authoritative access truth ───────────────────────────────────────

/// An assess spec on a coupled truth with `t_start_s` and an access metric,
/// on a unit Kepler orbit (mu = 1 km^3/s^2, r = 1 km, period 2*pi s): the
/// commanded attitude is an identity inertial hold, the boresight is +x,
/// and a far fixed target sits on the +x axis, so access opens exactly when
/// the observer's transverse offset is small — i.e. around the orbit phase
/// the COUPLED truth actually flies (`kepler(r0, v0, t - t_start)`).
fn coupled_access_spec(t_start_s: f64) -> Value {
    let mut spec = example_spec();
    // Coupled truth is a two-body lane dynamics model; the coupled initial
    // translational state travels on initial_state (r0/v0), no torques.
    spec["simulate"]["dynamics"] = json!({
        "model": { "type": "two_body", "mu_km3_s2": 1.0 }
    });
    spec["simulate"]["initial_state"]["position_km"] = json!([1.0, 0.0, 0.0]);
    spec["simulate"]["initial_state"]["velocity_km_s"] = json!([0.0, 1.0, 0.0]);
    spec["simulate"]["t_start_s"] = json!(t_start_s);
    spec["simulate"]["adcs"]["fsw"]["control_dt_s"] = json!(0.1);
    spec["simulate"]["adcs"]["run"]["tick_count"] = json!(63);
    spec["payload"] = json!({
        "name": "camera",
        "boresight_b": [1.0, 0.0, 0.0],
        "fov": { "type": "circular", "half_angle_rad": 0.005 }
    });
    spec["metrics"] = json!({
        "access": {
            "target": { "type": "fixed", "state": [100.0, 0.0, 0.0, 0.0, 0.0, 0.0] },
            "sample_step_s": 0.1
        }
    });
    spec
}

/// The coupled-truth access observer must sample the SAME orbit phase the
/// truth flies: the coupled simulation seeds `r0/v0` at the run start, and
/// the kernel's epoch-relative clock (frozen input time-axis normalization,
/// `native/core/src/dynamics/propagation/time_axis.rs`) puts that start at
/// telemetry time 0 even for a non-zero `t_start_s`. The run trajectory
/// therefore sits exactly at `r0` at the span start (on the +x axis,
/// boresight on target — access open at 0). An incorrectly anchored provider
/// would place the observer a quarter orbit off at the span start, pushing
/// the first window over a second later.
#[test]
fn coupled_truth_access_observer_tracks_the_flown_phase_on_the_relative_axis() {
    let spice = NullSpice;
    let bodies = BodyRegistry::default_solar_system();
    // Quarter period of the unit orbit (T = 2*pi s).
    let t_start_s = std::f64::consts::FRAC_PI_2;
    let output = dispatch(&spice, &bodies, coupled_access_spec(t_start_s));

    let geometric = output.json["access"]["geometric"]
        .as_array()
        .expect("geometric windows array");
    assert!(
        !geometric.is_empty(),
        "the span must open at least one geometric window",
    );
    let first_start_s = geometric[0]["start_s"]
        .as_f64()
        .expect("window start_s number");
    assert!(
        first_start_s.abs() <= 0.2,
        "the first geometric window must start at the relative span start 0 \
         (the coupled truth sits at r0 there), got {first_start_s} — the \
         canonical run trajectory does not track the flown phase",
    );
}

/// Scenario-derived lane truth has no separately reconstructible analytic
/// observer. Access must nevertheless run because its observer is the
/// canonical trajectory retained by the embedded simulation run.
#[test]
fn scenario_truth_access_uses_the_canonical_run_trajectory() {
    let spice = NullSpice;
    let bodies = BodyRegistry::default_solar_system();
    let mut spec = example_spec();
    spec["simulate"]["dynamics"] = json!({ "model": { "type": "scenario" } });
    spec["simulate"]["initial_state"]["position_km"] = json!([7000.0, 0.0, 0.0]);
    spec["simulate"]["initial_state"]["velocity_km_s"] = json!([0.0, 7.546053, 0.0]);

    let output = dispatch(&spice, &bodies, spec);

    assert_eq!(output.json["ok"], true);
    assert!(
        output.json["access"]["geometric"].is_array(),
        "scenario-derived access must be evaluated from the run trajectory",
    );
}

/// Coupled truth + an active RCS desaturation stage + access must use the
/// forced trajectory the kernel actually flew, rather than being rejected or
/// falling back to an unforced initial-condition Kepler reconstruction.
#[test]
fn coupled_truth_with_rcs_desat_and_access_uses_the_flown_trajectory() {
    let spice = NullSpice;
    let bodies = BodyRegistry::default_solar_system();
    let mut spec = example_spec();
    // Coupled truth (two-body lane) with a live mass state, an RCS suite on the
    // spacecraft, and an RCS desaturation stage in the momentum manager.
    spec["simulate"]["dynamics"] = json!({
        "model": { "type": "two_body", "mu_km3_s2": 398600.4418 }
    });
    spec["simulate"]["initial_state"]["position_km"] = json!([7000.0, 0.0, 0.0]);
    spec["simulate"]["initial_state"]["velocity_km_s"] = json!([0.0, 7.546053, 0.0]);
    spec["simulate"]["initial_state"]["mass_kg"] = json!(500.0);
    spec["simulate"]["initial_state"]["wheel_momenta0_nms"] = json!([45.0, 0.0, 0.0]);
    spec["simulate"]["spacecraft"]["attitude"]["rcs"] = json!({
        "tanks": [ { "name": "tank", "fuel_mass_kg": 10.0 } ],
        "thrusters": [
            { "name": "t1", "position_b_m": [1.0, 0.0, 0.0], "direction_b": [0.0, 1.0, 0.0],
              "max_thrust_n": 10.0, "isp_s": 220.0 },
            { "name": "t2", "position_b_m": [0.0, 1.0, 0.0], "direction_b": [0.0, 0.0, 1.0],
              "max_thrust_n": 10.0, "isp_s": 220.0 },
            { "name": "t3", "position_b_m": [0.0, 0.0, 1.0], "direction_b": [1.0, 0.0, 0.0],
              "max_thrust_n": 10.0, "isp_s": 220.0 }
        ],
        "thruster_tank_map": [0, 0, 0]
    });
    spec["simulate"]["adcs"]["fsw"]["momentum_manager"] = json!({
        "h_trigger_nms": 40.0,
        "h_target_nms": 5.0,
        "k_mtq_per_s": 0.0,
        "rcs": { "k_per_s": 0.1 }
    });

    let output = dispatch(&spice, &bodies, spec);

    assert_eq!(output.json["ok"], true);
    assert!(
        output.json["access"]["geometric"].is_array(),
        "coupled RCS access must be evaluated from the forced run trajectory",
    );
}

// ── 4) catalog listing ───────────────────────────────────────────────────────

#[test]
fn registry_lists_and_covers_the_operation() {
    let info = registry::operations()
        .iter()
        .find(|info| info.operation == "assess-payload")
        .expect("assess-payload is in the catalog");
    assert_eq!(info.domain, "adcs");
    assert_eq!(
        info.backend_requirement,
        leibniz_config::BackendRequirement::AnalyticOrFull,
        "assess-payload is fully analytic"
    );
    assert!(info.is_available(), "assess-payload is available");
}

// ── 5) budgets limits from declared hardware ─────────────────────────────────

#[test]
fn budgets_limits_come_from_declared_hardware() {
    let spice = NullSpice;
    let bodies = BodyRegistry::default_solar_system();
    let output = dispatch(&spice, &bodies, example_spec());
    let per_wheel = output.json["budgets"]["per_wheel"]
        .as_array()
        .expect("per_wheel array");
    assert_eq!(per_wheel.len(), 3);
    for (index, wheel) in per_wheel.iter().enumerate() {
        assert!(
            wheel["peak_momentum_fraction"].is_f64(),
            "wheel {index}: peak_momentum_fraction must be a number (limits \
             derive from the declared wheel specs), got {:?}",
            wheel["peak_momentum_fraction"],
        );
    }
}
