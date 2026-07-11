//! P3 battery spec public-API integration tests.
//!
//! Covers the mission-layer [`BatteryCellSpec`] / [`BatteryPackSpec`]
//! validation (the voc-curve monotonicity rules single-homed in
//! `mission::power::battery` and shared with the P1 `VocSocTable`),
//! plus the spec-to-model lowering (`BatteryCellModel::from_spec` /
//! `BatteryPackModel::from_spec`, bit-identity tolerance 0 via
//! `to_bits`). Compiles as a separate crate, so it also locks the
//! `mission::power` re-export wiring of the P3 battery specs.
//!
//! Frozen units: voltage V, current A, capacity Ah, resistance ohm; SoC
//! in [0, 1] over FULL capacity (frozen convention 2). Determinism:
//! repeated lowering is bit-identical (no RNG anywhere).

use native_core::{
    analysis::LeibnizError,
    mission::power::{BatteryCellSpec, BatteryPackSpec},
    power::electrical::{BatteryCellModel, BatteryPackModel, VocSocTable},
};

/// Reference voc curve for the happy path and the lowering tests.
fn reference_points() -> Vec<(f64, f64)> {
    vec![(0.0, 3.0), (0.4, 3.7), (1.0, 4.2)]
}

/// Reference cell spec: r_int 0.05 ohm, capacity 3.0 Ah, efficiency 0.99.
fn reference_cell_spec() -> BatteryCellSpec {
    BatteryCellSpec::new(reference_points(), 0.05, 3.0, Some(0.99))
        .expect("reference cell spec should build")
}

/// Assert `err` is a Validation error whose message names `needle`
/// (the offending field), the P1 rejection-assertion idiom.
fn assert_validation_names(err: LeibnizError, needle: &str, what: &str) {
    match err {
        LeibnizError::Validation(msg) => assert!(
            msg.contains(needle),
            "{what}: message {msg:?} must name {needle:?}"
        ),
        other => panic!("{what}: expected Validation error, got {other:?}"),
    }
}

// ---------------------------------------------------------------------
// (a) Happy path: getters echo exactly; None efficiency stores 1.0.
// ---------------------------------------------------------------------

#[test]
fn p3_cell_spec_happy_path_getters_echo_exactly() {
    let points = reference_points();
    let cell = reference_cell_spec();
    assert_eq!(cell.voc_points(), points.as_slice());
    assert_eq!(cell.r_int_ohm().to_bits(), 0.05f64.to_bits());
    assert_eq!(cell.capacity_ah().to_bits(), 3.0f64.to_bits());
    assert_eq!(cell.coulombic_efficiency().to_bits(), 0.99f64.to_bits());
}

#[test]
fn p3_cell_spec_none_efficiency_defaults_to_exactly_one() {
    let cell = BatteryCellSpec::new(reference_points(), 0.05, 3.0, None)
        .expect("ideal-efficiency cell spec should build");
    assert_eq!(cell.coulombic_efficiency().to_bits(), 1.0f64.to_bits());
}

// ---------------------------------------------------------------------
// (b) Voc-curve rule sweep at the SPEC boundary (the single-homed rules
//     shared with VocSocTable).
// ---------------------------------------------------------------------

#[test]
fn p3_cell_spec_voc_curve_rule_sweep() {
    let reject = |points: Vec<(f64, f64)>, needle: &str, what: &str| {
        let err = BatteryCellSpec::new(points, 0.05, 3.0, Some(0.99)).expect_err(what);
        assert_validation_names(err, needle, what);
    };

    // At least 2 points.
    reject(vec![(0.0, 3.6)], "points", "one-point table");
    // Every soc finite.
    reject(
        vec![(f64::NAN, 3.0), (1.0, 4.2)],
        "soc must be finite",
        "NaN soc",
    );
    // Every voc finite and strictly > 0.
    reject(vec![(0.0, 0.0), (1.0, 4.2)], "voc_v", "voc exactly 0.0");
    reject(vec![(0.0, -3.0), (1.0, 4.2)], "voc_v", "negative voc");
    // First soc exactly 0.0.
    reject(
        vec![(0.1, 3.0), (1.0, 4.2)],
        "start exactly at 0.0",
        "first soc 0.1",
    );
    // Last soc exactly 1.0.
    reject(
        vec![(0.0, 3.0), (0.9, 4.2)],
        "end exactly at 1.0",
        "last soc 0.9",
    );
    // Soc strictly increasing: duplicate node rejected.
    reject(
        vec![(0.0, 3.0), (0.4, 3.7), (0.4, 3.8), (1.0, 4.2)],
        "strictly increasing",
        "duplicate soc node",
    );
    // Voc monotonic non-decreasing: a strict decrease rejected.
    reject(
        vec![(0.0, 3.0), (0.4, 2.9), (1.0, 4.2)],
        "non-decreasing",
        "strict voc decrease",
    );

    // A flat tied-voc table is ACCEPTED: the constant-voltage test
    // idealization (ties are legal under the monotone rule).
    let flat = BatteryCellSpec::new(vec![(0.0, 3.6), (1.0, 3.6)], 0.05, 3.0, Some(0.99))
        .expect("flat tied-voc table must be accepted");
    assert_eq!(flat.voc_points(), &[(0.0, 3.6), (1.0, 3.6)]);
}

// ---------------------------------------------------------------------
// (c) Scalar windows: r_int finite non-negative (0.0 legal), capacity
//     finite positive, coulombic efficiency a fraction in (0, 1].
// ---------------------------------------------------------------------

#[test]
fn p3_cell_spec_scalar_windows() {
    // r_int_ohm: -0.01 rejected, 0.0 accepted (lossless oracle needs it).
    let err = BatteryCellSpec::new(reference_points(), -0.01, 3.0, Some(0.99))
        .expect_err("negative r_int must be rejected");
    assert_validation_names(err, "r_int_ohm", "negative r_int");
    let lossless = BatteryCellSpec::new(reference_points(), 0.0, 3.0, Some(0.99))
        .expect("zero r_int must be accepted");
    assert_eq!(lossless.r_int_ohm().to_bits(), 0.0f64.to_bits());

    // capacity_ah: 0.0 and NaN rejected.
    let err = BatteryCellSpec::new(reference_points(), 0.05, 0.0, Some(0.99))
        .expect_err("zero capacity must be rejected");
    assert_validation_names(err, "capacity_ah", "zero capacity");
    let err = BatteryCellSpec::new(reference_points(), 0.05, f64::NAN, Some(0.99))
        .expect_err("NaN capacity must be rejected");
    assert_validation_names(err, "capacity_ah", "NaN capacity");

    // coulombic_efficiency: 0.0 and 1.5 rejected, 1.0 accepted.
    let err = BatteryCellSpec::new(reference_points(), 0.05, 3.0, Some(0.0))
        .expect_err("zero efficiency must be rejected");
    assert_validation_names(err, "coulombic_efficiency", "zero efficiency");
    let err = BatteryCellSpec::new(reference_points(), 0.05, 3.0, Some(1.5))
        .expect_err("efficiency above 1 must be rejected");
    assert_validation_names(err, "coulombic_efficiency", "efficiency 1.5");
    let ideal = BatteryCellSpec::new(reference_points(), 0.05, 3.0, Some(1.0))
        .expect("efficiency exactly 1.0 must be accepted");
    assert_eq!(ideal.coulombic_efficiency().to_bits(), 1.0f64.to_bits());
}

// ---------------------------------------------------------------------
// (d) Pack counts: zeros rejected naming the field, positives echo.
// ---------------------------------------------------------------------

#[test]
fn p3_pack_spec_count_windows_and_getters() {
    let err = BatteryPackSpec::new(0, 2).expect_err("series 0 must be rejected");
    assert_validation_names(err, "series", "series 0");
    let err = BatteryPackSpec::new(4, 0).expect_err("parallel 0 must be rejected");
    assert_validation_names(err, "parallel", "parallel 0");

    let single = BatteryPackSpec::new(1, 1).expect("1s1p must be accepted");
    assert_eq!(single.series(), 1);
    assert_eq!(single.parallel(), 1);

    let pack = BatteryPackSpec::new(8, 2).expect("8s2p must be accepted");
    assert_eq!(pack.series(), 8);
    assert_eq!(pack.parallel(), 2);
}

// ---------------------------------------------------------------------
// (e) Lowering bit-identity (to_bits tolerance 0) versus the directly
//     constructed P1 models.
// ---------------------------------------------------------------------

/// The direct P1 construction the lowering must match bit-for-bit.
fn direct_cell_model() -> BatteryCellModel {
    let table = VocSocTable::new(reference_points()).expect("direct voc table should build");
    BatteryCellModel::new(table, 0.05, 3.0, Some(0.99)).expect("direct cell model should build")
}

/// SoC query sweep: exact nodes (0.0, 0.4, 1.0), interior interpolation
/// points (0.2, 0.63), and an out-of-range 1.5 (clamped to the end node).
const SOC_SWEEP: [f64; 6] = [0.0, 0.2, 0.4, 0.63, 1.0, 1.5];

#[test]
fn p3_cell_from_spec_bit_identical_to_direct_model() {
    let lowered =
        BatteryCellModel::from_spec(&reference_cell_spec()).expect("cell lowering should succeed");
    let direct = direct_cell_model();

    for soc in SOC_SWEEP {
        assert_eq!(
            lowered.voc_v_at(soc).to_bits(),
            direct.voc_v_at(soc).to_bits(),
            "voc_v_at({soc}) must be bit-identical"
        );
    }
    assert_eq!(
        lowered.terminal_voltage_v(0.5, 2.0).to_bits(),
        direct.terminal_voltage_v(0.5, 2.0).to_bits(),
        "terminal_voltage_v(0.5, 2.0) must be bit-identical"
    );
    assert_eq!(
        lowered.delta_soc(1.0, 60.0).to_bits(),
        direct.delta_soc(1.0, 60.0).to_bits(),
        "delta_soc(1.0, 60.0) must be bit-identical"
    );
}

#[test]
fn p3_pack_from_spec_bit_identical_to_direct_pack() {
    let cell_spec = reference_cell_spec();
    let pack_spec = BatteryPackSpec::new(4, 2).expect("4s2p pack spec should build");
    let lowered =
        BatteryPackModel::from_spec(&cell_spec, &pack_spec).expect("pack lowering should succeed");
    let direct =
        BatteryPackModel::new(direct_cell_model(), 4, 2).expect("direct pack model should build");

    assert_eq!(lowered.series(), 4);
    assert_eq!(lowered.parallel(), 2);
    assert_eq!(
        lowered.capacity_ah().to_bits(),
        direct.capacity_ah().to_bits(),
        "pack capacity_ah must be bit-identical"
    );
    assert_eq!(
        lowered.r_int_ohm().to_bits(),
        direct.r_int_ohm().to_bits(),
        "pack r_int_ohm must be bit-identical"
    );
    assert_eq!(
        lowered.voc_v_at(0.5).to_bits(),
        direct.voc_v_at(0.5).to_bits(),
        "pack voc_v_at(0.5) must be bit-identical"
    );
}

// ---------------------------------------------------------------------
// (f) Determinism: two lowerings of the same spec are bit-identical.
// ---------------------------------------------------------------------

#[test]
fn p3_from_spec_lowering_is_deterministic() {
    let cell_spec = reference_cell_spec();
    let pack_spec = BatteryPackSpec::new(4, 2).expect("4s2p pack spec should build");

    let cell_a =
        BatteryCellModel::from_spec(&cell_spec).expect("first cell lowering should succeed");
    let cell_b =
        BatteryCellModel::from_spec(&cell_spec).expect("second cell lowering should succeed");
    for soc in SOC_SWEEP {
        assert_eq!(
            cell_a.voc_v_at(soc).to_bits(),
            cell_b.voc_v_at(soc).to_bits(),
            "repeated cell lowering: voc_v_at({soc}) must be bit-identical"
        );
    }
    assert_eq!(
        cell_a.delta_soc(1.0, 60.0).to_bits(),
        cell_b.delta_soc(1.0, 60.0).to_bits(),
        "repeated cell lowering: delta_soc must be bit-identical"
    );

    let pack_a = BatteryPackModel::from_spec(&cell_spec, &pack_spec)
        .expect("first pack lowering should succeed");
    let pack_b = BatteryPackModel::from_spec(&cell_spec, &pack_spec)
        .expect("second pack lowering should succeed");
    assert_eq!(
        pack_a.capacity_ah().to_bits(),
        pack_b.capacity_ah().to_bits()
    );
    assert_eq!(pack_a.r_int_ohm().to_bits(), pack_b.r_int_ohm().to_bits());
    assert_eq!(
        pack_a.voc_v_at(0.5).to_bits(),
        pack_b.voc_v_at(0.5).to_bits()
    );
}
