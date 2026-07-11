//! P4 panel-geometry spec regression suite (`power/geometry/panel.rs`).
//!
//! Frozen-name cases (cited verbatim by VALIDATION_MATRIX.md):
//! 1. `p4_panel_spec_getters_echo_inputs` — getters echo construction
//!    exactly (f64 bit-equality); an off-axis exactly-unit normal and a
//!    tiny boundary area are accepted.
//! 2. `p4_panel_spec_rejections_name_field_and_bound` — every
//!    rejection names the offending field and bound.
//! 3. `p4_panel_array_rejects_empty_and_duplicate_names` — empty
//!    arrays, duplicate panel names, and bad member panels reject.
//! 4. `p4_panel_array_total_area_sum_exact` — left-to-right dyadic sum
//!    is exact.
//! 5. `p4_panel_reexports_reachable` — the three public paths name the
//!    SAME types (identity coercion, per `p0_power_reexports_identity`).
//!
//! Fully deterministic: no RNG, no SPICE, no Context.

use native_core::power::geometry::{PanelArraySpec, PanelSpec};

/// Assert `result` is a rejection whose message contains every needle
/// (the `expect_rejects` idiom from `mission/power/mod.rs` tests).
fn expect_rejects<T: std::fmt::Debug>(
    result: native_core::analysis::LeibnizResult<T>,
    needles: &[&str],
) {
    let err = result
        .expect_err("expected validation rejection")
        .to_string();
    for needle in needles {
        assert!(
            err.contains(needle),
            "error '{err}' should contain '{needle}'"
        );
    }
}

/// (1) Getters echo constructor inputs with exact f64 equality; an
/// off-axis normal that is unit in exact reals is accepted; boundary
/// (tiny but positive) areas are accepted.
#[test]
fn p4_panel_spec_getters_echo_inputs() {
    // Axis-aligned panel: exact echo.
    let panel = PanelSpec::new("plus_x", [1.0, 0.0, 0.0], 2.5).expect("panel should build");
    assert_eq!(panel.name(), "plus_x");
    assert_eq!(panel.normal_b(), [1.0, 0.0, 0.0]);
    assert_eq!(panel.area_m2(), 2.5);

    // Off-axis normal, unit in exact reals: 0.36^2 + 0.48^2 + 0.8^2 = 1.
    let off_axis = [0.36, 0.48, 0.8];
    let panel = PanelSpec::new("off_axis", off_axis, 1.0)
        .expect("exactly-unit off-axis normal should be accepted");
    assert_eq!(panel.normal_b(), off_axis);
    assert_eq!(panel.normal_b()[0].to_bits(), 0.36f64.to_bits());
    assert_eq!(panel.normal_b()[1].to_bits(), 0.48f64.to_bits());
    assert_eq!(panel.normal_b()[2].to_bits(), 0.8f64.to_bits());

    // Boundary area: tiny but strictly positive is accepted and echoed.
    let panel = PanelSpec::new("tiny", [0.0, 0.0, 1.0], 1.0e-6)
        .expect("tiny positive area should be accepted");
    assert_eq!(panel.area_m2(), 1.0e-6);
    assert_eq!(panel.area_m2().to_bits(), 1.0e-6f64.to_bits());
}

/// (2) Every rejection is a validation error naming the offending
/// field and the violated bound.
#[test]
fn p4_panel_spec_rejections_name_field_and_bound() {
    let unit = [0.0, 0.0, 1.0];

    // Empty name.
    expect_rejects(PanelSpec::new("", unit, 1.0), &["panel name", "non-empty"]);

    // Area: zero / negative / NaN / infinity, each naming 'area_m2'.
    expect_rejects(
        PanelSpec::new("p", unit, 0.0),
        &["panel area_m2", "positive"],
    );
    expect_rejects(
        PanelSpec::new("p", unit, -1.0),
        &["panel area_m2", "positive"],
    );
    expect_rejects(
        PanelSpec::new("p", unit, f64::NAN),
        &["panel area_m2", "finite"],
    );
    expect_rejects(
        PanelSpec::new("p", unit, f64::INFINITY),
        &["panel area_m2", "finite"],
    );

    // Normal: non-unit / zero / NaN, each naming 'normal_b'.
    expect_rejects(
        PanelSpec::new("p", [0.0, 0.0, 2.0], 1.0),
        &["panel normal_b", "unit vector"],
    );
    expect_rejects(
        PanelSpec::new("p", [0.0, 0.0, 0.0], 1.0),
        &["panel normal_b", "non-zero"],
    );
    expect_rejects(
        PanelSpec::new("p", [f64::NAN, 0.0, 1.0], 1.0),
        &["panel normal_b", "finite"],
    );
}

/// (3) Arrays reject an empty panel list and duplicate panel names
/// (the error names the duplicate), and the per-member validation
/// cascade surfaces a bad member panel's own field message.
///
/// Constructor discipline means a structurally bad `PanelSpec` cannot
/// exist outside its module (`new()` rejects it before it can enter an
/// array), so the cascade's bad-member arm is exercised where a bad
/// member CAN be built: the in-module unit test
/// `array_validate_cascade_surfaces_member_field_message` in
/// `power/geometry/panel.rs`. Here we lock the message the cascade
/// forwards: the member's own rejection names the member field.
#[test]
fn p4_panel_array_rejects_empty_and_duplicate_names() {
    // Empty list.
    expect_rejects(PanelArraySpec::new(Vec::new()), &["at least one panel"]);

    // Duplicate names: the error contains 'duplicate' and the name.
    let a = PanelSpec::new("wing", [1.0, 0.0, 0.0], 1.0).expect("panel a builds");
    let b = PanelSpec::new("wing", [0.0, 1.0, 0.0], 2.0).expect("panel b builds");
    expect_rejects(PanelArraySpec::new(vec![a, b]), &["duplicate", "wing"]);

    // The message the cascade surfaces for a bad member is that
    // member's own field message (here: the non-unit normal).
    expect_rejects(
        PanelSpec::new("bad", [0.0, 0.0, 2.0], 1.0),
        &["panel normal_b", "unit vector"],
    );

    // A valid multi-panel array with distinct names builds.
    let a = PanelSpec::new("port", [1.0, 0.0, 0.0], 1.0).expect("port builds");
    let b = PanelSpec::new("starboard", [0.0, 1.0, 0.0], 1.0).expect("starboard builds");
    PanelArraySpec::new(vec![a, b]).expect("distinct-name array builds");
}

/// (4) Left-to-right sum over dyadic areas is exact.
#[test]
fn p4_panel_array_total_area_sum_exact() {
    let panels = vec![
        PanelSpec::new("a", [1.0, 0.0, 0.0], 2.0).expect("a builds"),
        PanelSpec::new("b", [0.0, 1.0, 0.0], 4.5).expect("b builds"),
        PanelSpec::new("c", [0.0, 0.0, 1.0], 0.25).expect("c builds"),
    ];
    let array = PanelArraySpec::new(panels).expect("array builds");
    assert_eq!(array.total_area_m2(), 6.75);
    assert_eq!(array.total_area_m2().to_bits(), 6.75f64.to_bits());

    // Single-panel array: total equals that panel's area exactly.
    let solo = PanelSpec::new("solo", [0.0, 0.0, 1.0], 3.75).expect("solo builds");
    let array = PanelArraySpec::new(vec![solo]).expect("solo array builds");
    assert_eq!(array.total_area_m2(), 3.75);
    assert_eq!(array.total_area_m2().to_bits(), 3.75f64.to_bits());
}

/// (5) The three public paths name the SAME types: the identity
/// coercion `|x| x` only compiles when both paths are one type (the
/// `p0_power_reexports_identity` idiom).
#[test]
fn p4_panel_reexports_reachable() {
    // PanelSpec across deep, geometry-root, and power-root paths.
    let _: fn(
        native_core::power::geometry::panel::PanelSpec,
    ) -> native_core::power::geometry::PanelSpec = |x| x;
    let _: fn(native_core::power::geometry::panel::PanelSpec) -> native_core::power::PanelSpec =
        |x| x;
    let _: fn(native_core::power::geometry::PanelSpec) -> native_core::power::PanelSpec = |x| x;

    // PanelArraySpec across the same three paths.
    let _: fn(
        native_core::power::geometry::panel::PanelArraySpec,
    ) -> native_core::power::geometry::PanelArraySpec = |x| x;
    let _: fn(
        native_core::power::geometry::panel::PanelArraySpec,
    ) -> native_core::power::PanelArraySpec = |x| x;
    let _: fn(native_core::power::geometry::PanelArraySpec) -> native_core::power::PanelArraySpec =
        |x| x;

    // And the reachable types actually build.
    let panel = native_core::power::PanelSpec::new("px", [1.0, 0.0, 0.0], 1.0)
        .expect("panel builds via power-root re-export");
    native_core::power::PanelArraySpec::new(vec![panel])
        .expect("array builds via power-root re-export");
}
