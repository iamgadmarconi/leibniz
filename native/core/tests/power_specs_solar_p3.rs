//! P3 solar spec public-API integration tests: mission-layer validated
//! specs for the P1 solar electrical models, the shared single-home
//! validation, and the spec-to-model lowering constructors.
//!
//! Compiled as a separate crate on purpose: every path below goes
//! through `native_core::mission::power` and `native_core::power`,
//! proving public reachability of the P3 spec surface and its lowering.
//!
//! Frozen units: voltage V, current A, irradiance W/m^2, temperature K,
//! areal heat capacity J/(m^2 K); temperature coefficients A/K and V/K.
//! Fully deterministic — no SPICE, no RNG; every lowering identity is
//! asserted with `to_bits` (tolerance 0).

use native_core::analysis::LeibnizError;
use native_core::mission::power::{ArrayCircuitSpec, ArrayThermalSpec, SolarCellSpec};
use native_core::power::electrical::{
    ArrayCircuit, FlatPlateThermalModel, SolarArrayModel, SolarCellDatasheet, SolarCellModel,
};

/// Known-good P1 reference triple-junction cell values (the exact
/// datasheet from `power_electrical_array_p1.rs`), in the frozen
/// constructor argument order.
const REFERENCE_CELL_VALUES: [f64; 8] = [
    2.69,    // voc_v, V
    0.462,   // isc_a, A
    2.39,    // vmp_v, V
    0.446,   // imp_a, A
    1361.0,  // g_ref_w_m2, W/m^2
    301.15,  // t_ref_k, K
    3.2e-4,  // alpha_isc_a_per_k, A/K
    -6.2e-3, // beta_voc_v_per_k, V/K
];

fn cell_spec_from_values(values: [f64; 8]) -> Result<SolarCellSpec, LeibnizError> {
    SolarCellSpec::new(
        values[0], values[1], values[2], values[3], values[4], values[5], values[6], values[7],
    )
}

fn reference_cell_spec() -> SolarCellSpec {
    cell_spec_from_values(REFERENCE_CELL_VALUES).expect("reference cell spec must build")
}

fn reference_datasheet() -> SolarCellDatasheet {
    SolarCellDatasheet {
        voc_v: 2.69,
        isc_a: 0.462,
        vmp_v: 2.39,
        imp_a: 0.446,
        g_ref_w_m2: 1361.0,
        t_ref_k: 301.15,
        alpha_isc_a_per_k: 3.2e-4,
        beta_voc_v_per_k: -6.2e-3,
    }
}

fn assert_validation_err_naming<T: core::fmt::Debug>(
    result: Result<T, LeibnizError>,
    field: &str,
) {
    match result {
        Err(LeibnizError::Validation(msg)) => {
            assert!(
                msg.contains(field),
                "validation message {msg:?} should name {field:?}"
            );
        }
        Err(other) => panic!("expected a validation error naming {field:?}, got {other:?}"),
        Ok(value) => panic!("expected a validation error naming {field:?}, got Ok({value:?})"),
    }
}

// ---------------------------------------------------------------------
// (a) happy-path getters echo inputs exactly
// ---------------------------------------------------------------------

#[test]
fn solar_cell_spec_getters_echo_reference_inputs_exactly() {
    let spec = reference_cell_spec();
    assert_eq!(spec.voc_v(), 2.69);
    assert_eq!(spec.isc_a(), 0.462);
    assert_eq!(spec.vmp_v(), 2.39);
    assert_eq!(spec.imp_a(), 0.446);
    assert_eq!(spec.g_ref_w_m2(), 1361.0);
    assert_eq!(spec.t_ref_k(), 301.15);
    assert_eq!(spec.alpha_isc_a_per_k(), 3.2e-4);
    assert_eq!(spec.beta_voc_v_per_k(), -6.2e-3);
}

#[test]
fn array_circuit_spec_getters_echo_inputs_exactly() {
    let spec = ArrayCircuitSpec::new(20, 8).expect("circuit spec must build");
    assert_eq!(spec.cells_per_string(), 20);
    assert_eq!(spec.strings(), 8);
}

#[test]
fn array_thermal_spec_getters_echo_inputs_exactly() {
    let spec =
        ArrayThermalSpec::new(0.9, 1.7, 3.0, 12000.0).expect("thermal spec must build");
    assert_eq!(spec.absorptivity(), 0.9);
    assert_eq!(spec.emissivity_effective(), 1.7);
    assert_eq!(spec.sink_temperature_k(), 3.0);
    assert_eq!(spec.areal_heat_capacity_j_per_m2_k(), 12000.0);
}

// ---------------------------------------------------------------------
// (b) one rejection per solar-cell validation rule, AT THE SPEC LEVEL
// ---------------------------------------------------------------------

/// Each of the six finite-strictly-positive reference parameters is
/// rejected at 0.0 and at NaN, with the error naming the field.
#[test]
fn solar_cell_spec_rejects_nonpositive_and_nan_reference_parameters() {
    let positive_fields: [(usize, &str); 6] = [
        (0, "solar cell datasheet voc_v"),
        (1, "solar cell datasheet isc_a"),
        (2, "solar cell datasheet vmp_v"),
        (3, "solar cell datasheet imp_a"),
        (4, "solar cell datasheet g_ref_w_m2"),
        (5, "solar cell datasheet t_ref_k"),
    ];
    for (index, field) in positive_fields {
        for bad in [0.0, f64::NAN] {
            let mut values = REFERENCE_CELL_VALUES;
            values[index] = bad;
            assert_validation_err_naming(cell_spec_from_values(values), field);
        }
    }
}

#[test]
fn solar_cell_spec_rejects_vmp_equal_to_voc() {
    let mut values = REFERENCE_CELL_VALUES;
    values[2] = values[0]; // vmp_v == voc_v: strictly-less required
    assert_validation_err_naming(cell_spec_from_values(values), "vmp_v");
}

#[test]
fn solar_cell_spec_rejects_imp_equal_to_isc() {
    let mut values = REFERENCE_CELL_VALUES;
    values[3] = values[1]; // imp_a == isc_a: strictly-less required
    assert_validation_err_naming(cell_spec_from_values(values), "imp_a");
}

#[test]
fn solar_cell_spec_rejects_non_finite_temperature_coefficients() {
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let mut values = REFERENCE_CELL_VALUES;
        values[6] = bad;
        assert_validation_err_naming(cell_spec_from_values(values), "alpha_isc_a_per_k");

        let mut values = REFERENCE_CELL_VALUES;
        values[7] = bad;
        assert_validation_err_naming(cell_spec_from_values(values), "beta_voc_v_per_k");
    }
}

/// A datasheet violating the model fill-factor condition
/// (vmp_v/voc_v + imp_a/isc_a at most 1) is rejected AT THE SPEC LEVEL —
/// the shared single home carries the model-consistency check, not just
/// the model constructor.
#[test]
fn solar_cell_spec_rejects_fill_factor_violation() {
    let mut values = REFERENCE_CELL_VALUES;
    values[2] = 1.0; // vmp_v
    values[3] = 0.1; // imp_a: 1.0/2.69 + 0.1/0.462 < 1
    assert_validation_err_naming(
        cell_spec_from_values(values),
        "model fill-factor condition",
    );
}

/// Negative temperature coefficients are physical (Voc drops with
/// temperature) — any finite sign is accepted (boundary case).
#[test]
fn solar_cell_spec_accepts_negative_temperature_coefficients() {
    let mut values = REFERENCE_CELL_VALUES;
    values[6] = -3.2e-4; // negative alpha
    values[7] = -6.2e-3; // negative beta (already negative in reference)
    let spec = cell_spec_from_values(values).expect("negative alpha/beta must be accepted");
    assert_eq!(spec.alpha_isc_a_per_k(), -3.2e-4);
    assert_eq!(spec.beta_voc_v_per_k(), -6.2e-3);
}

// ---------------------------------------------------------------------
// (c) array-circuit count rules
// ---------------------------------------------------------------------

#[test]
fn array_circuit_spec_rejects_zero_counts_and_accepts_one_by_one() {
    assert_validation_err_naming(ArrayCircuitSpec::new(0, 8), "cells_per_string");
    assert_validation_err_naming(ArrayCircuitSpec::new(20, 0), "strings");

    let minimal = ArrayCircuitSpec::new(1, 1).expect("1x1 circuit must be accepted");
    assert_eq!(minimal.cells_per_string(), 1);
    assert_eq!(minimal.strings(), 1);
}

// ---------------------------------------------------------------------
// (d) thermal rule sweep
// ---------------------------------------------------------------------

#[test]
fn array_thermal_spec_rule_sweep() {
    // Absorptivity: fraction in (0, 1] — 0.0 and 1.5 rejected.
    assert_validation_err_naming(ArrayThermalSpec::new(0.0, 1.7, 3.0, 12000.0), "absorptivity");
    assert_validation_err_naming(ArrayThermalSpec::new(1.5, 1.7, 3.0, 12000.0), "absorptivity");

    // Effective emissivity: finite, > 0, at most 2.0 (two faces).
    assert_validation_err_naming(
        ArrayThermalSpec::new(0.9, 0.0, 3.0, 12000.0),
        "emissivity_effective",
    );
    assert_validation_err_naming(
        ArrayThermalSpec::new(0.9, 2.5, 3.0, 12000.0),
        "emissivity_effective",
    );
    let two_faces = ArrayThermalSpec::new(0.9, 2.0, 3.0, 12000.0)
        .expect("emissivity_effective boundary 2.0 must be accepted");
    assert_eq!(two_faces.emissivity_effective(), 2.0);

    // Sink temperature: finite non-negative — 0.0 (deep space) legal.
    assert_validation_err_naming(
        ArrayThermalSpec::new(0.9, 1.7, -1.0, 12000.0),
        "sink_temperature_k",
    );
    let deep_space = ArrayThermalSpec::new(0.9, 1.7, 0.0, 12000.0)
        .expect("sink_temperature_k boundary 0.0 must be accepted");
    assert_eq!(deep_space.sink_temperature_k(), 0.0);

    // Areal heat capacity: finite strictly positive.
    assert_validation_err_naming(
        ArrayThermalSpec::new(0.9, 1.7, 3.0, 0.0),
        "areal_heat_capacity_j_per_m2_k",
    );
}

// ---------------------------------------------------------------------
// (e) spec-to-model lowering bit-identity (to_bits, tolerance 0)
// ---------------------------------------------------------------------

/// `SolarCellModel::from_spec` is bit-identical to `SolarCellModel::new`
/// on the directly built datasheet: fitted shape parameters and the MPP
/// at reference conditions.
#[test]
fn solar_cell_from_spec_is_bit_identical_to_direct_datasheet_build() {
    let from_spec =
        SolarCellModel::from_spec(&reference_cell_spec()).expect("from_spec must build");
    let direct = SolarCellModel::new(reference_datasheet()).expect("direct build must fit");

    assert_eq!(from_spec.c1().to_bits(), direct.c1().to_bits());
    assert_eq!(from_spec.c2().to_bits(), direct.c2().to_bits());

    let mpp_spec = from_spec.mpp(1361.0, 301.15);
    let mpp_direct = direct.mpp(1361.0, 301.15);
    assert_eq!(mpp_spec.v_v.to_bits(), mpp_direct.v_v.to_bits());
    assert_eq!(mpp_spec.i_a.to_bits(), mpp_direct.i_a.to_bits());
    assert_eq!(mpp_spec.p_w.to_bits(), mpp_direct.p_w.to_bits());
}

/// `SolarArrayModel::from_specs` composes the two lowerings bit-identically
/// to the directly built array.
#[test]
fn solar_array_from_specs_current_is_bit_identical_to_direct_build() {
    let cell_spec = reference_cell_spec();
    let circuit_spec = ArrayCircuitSpec::new(20, 8).expect("circuit spec must build");
    let from_specs =
        SolarArrayModel::from_specs(&cell_spec, &circuit_spec).expect("from_specs must build");

    let direct = SolarArrayModel::new(
        SolarCellModel::new(reference_datasheet()).expect("direct cell must fit"),
        ArrayCircuit::new(20, 8).expect("direct circuit must build"),
    );

    // Three array terminal voltages: short circuit, mid-curve, near the
    // 20-cell array Voc (about 53.8 V at reference temperature).
    for v_array_v in [0.0, 30.0, 47.8] {
        assert_eq!(
            from_specs.current_a(v_array_v, 1361.0, 301.15).to_bits(),
            direct.current_a(v_array_v, 1361.0, 301.15).to_bits(),
            "array current at {v_array_v} V"
        );
    }
}

/// `FlatPlateThermalModel::from_spec` steps temperature bit-identically
/// to the directly built model.
#[test]
fn flat_plate_thermal_from_spec_step_is_bit_identical_to_direct_build() {
    let spec = ArrayThermalSpec::new(0.9, 1.7, 3.0, 12000.0).expect("thermal spec must build");
    let from_spec = FlatPlateThermalModel::from_spec(&spec).expect("from_spec must build");
    let direct =
        FlatPlateThermalModel::new(0.9, 1.7, 3.0, 12000.0).expect("direct build must succeed");

    let stepped_spec = from_spec.step_temperature_k(300.0, 900.0, 60.0);
    let stepped_direct = direct.step_temperature_k(300.0, 900.0, 60.0);
    assert_eq!(stepped_spec.to_bits(), stepped_direct.to_bits());
}

// ---------------------------------------------------------------------
// (f) determinism: repeated lowering is bit-identical
// ---------------------------------------------------------------------

#[test]
fn repeated_from_spec_builds_are_bit_identical() {
    let cell_spec = reference_cell_spec();
    let cell_a = SolarCellModel::from_spec(&cell_spec).expect("first build");
    let cell_b = SolarCellModel::from_spec(&cell_spec).expect("second build");
    assert_eq!(cell_a.c1().to_bits(), cell_b.c1().to_bits());
    assert_eq!(cell_a.c2().to_bits(), cell_b.c2().to_bits());
    let mpp_a = cell_a.mpp(1361.0, 301.15);
    let mpp_b = cell_b.mpp(1361.0, 301.15);
    assert_eq!(mpp_a.v_v.to_bits(), mpp_b.v_v.to_bits());
    assert_eq!(mpp_a.i_a.to_bits(), mpp_b.i_a.to_bits());
    assert_eq!(mpp_a.p_w.to_bits(), mpp_b.p_w.to_bits());

    let thermal_spec =
        ArrayThermalSpec::new(0.9, 1.7, 3.0, 12000.0).expect("thermal spec must build");
    let thermal_a = FlatPlateThermalModel::from_spec(&thermal_spec).expect("first build");
    let thermal_b = FlatPlateThermalModel::from_spec(&thermal_spec).expect("second build");
    assert_eq!(
        thermal_a.step_temperature_k(300.0, 900.0, 60.0).to_bits(),
        thermal_b.step_temperature_k(300.0, 900.0, 60.0).to_bits()
    );
}

// ---------------------------------------------------------------------
// (g) documented model-consistency deferral: near-degenerate fill factor
// ---------------------------------------------------------------------

/// PINS the documented P3 model-consistency deferral (see the
/// `validate_solar_cell_values` doc in `mission/power/solar.rs` and the
/// power.md "P3 deferrals" list): the closed-form fill-factor condition
/// `vmp/voc + imp/isc > 1` is necessary but NOT sufficient for the c2
/// fit — the fit ratio approaches its supremum `vmp/voc` only as c2
/// grows without bound, so a datasheet whose fill-factor margin is
/// positive but below the ratio's shortfall at the frozen upper bracket
/// (about `(vmp/voc) * (1 - vmp/voc) / 2e6`, here ~8e-8) passes
/// `SolarCellSpec::new` (Validated at configuration time) yet is
/// rejected LOUDLY — a validation error, never a silent fallback — by
/// the bracket-sign-change check when `SolarCellModel::from_spec`
/// lowers it.
#[test]
fn near_degenerate_fill_factor_validates_but_fails_lowering() {
    // voc 1 V, vmp 0.8 V, isc 1 A, imp 0.2 + 1e-8 A: fill-factor margin
    // exactly 1e-8 — strictly above the closed-form condition, far
    // below the ~8e-8 shortfall of the fit ratio at the upper bracket.
    let spec = SolarCellSpec::new(1.0, 1.0, 0.8, 0.2 + 1e-8, 1361.0, 298.15, 0.0, 0.0)
        .expect("near-degenerate fill-factor spec must pass the closed-form spec validation");
    assert_validation_err_naming(
        SolarCellModel::from_spec(&spec),
        "does not change sign across the solve bracket",
    );
}
