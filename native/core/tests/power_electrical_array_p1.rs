//! P1 milestone tests for the solar-array electrical component math
//! (`power/electrical/array.rs`): datasheet-exact IV fit, deterministic
//! MPP search, condition scaling, fail-soft contract, and series/parallel
//! array circuit scaling.
//!
//! Compiled as a separate crate on purpose: every path below goes through
//! `native_core::power::electrical`, proving public reachability of the P1
//! surface. Fully deterministic — no SPICE, no RNG.

use native_core::{
    analysis::LeibnizError,
    power::electrical::{
        ArrayCircuit, MppPoint, SolarArrayModel, SolarCellDatasheet, SolarCellModel,
    },
};

/// Realistic triple-junction cell datasheet used by every P1 test.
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

fn reference_cell() -> SolarCellModel {
    SolarCellModel::new(reference_datasheet()).expect("reference datasheet must fit")
}

fn assert_validation_err_naming(result: Result<SolarCellModel, LeibnizError>, field: &str) {
    match result {
        Err(LeibnizError::Validation(msg)) => {
            assert!(
                msg.contains(field),
                "validation message {msg:?} should name {field:?}"
            );
        }
        Err(other) => panic!("expected a validation error naming {field:?}, got {other:?}"),
        Ok(_) => panic!("expected a validation error naming {field:?}, got Ok"),
    }
}

/// MILESTONE KEY TEST: the exact three-point fit passes through
/// (0, Isc), (Voc, 0) and (Vmp, Imp) to 1e-9 (relative to Isc) at
/// reference conditions.
#[test]
fn iv_passes_through_datasheet_points_to_1e_minus_9() {
    let ds = reference_datasheet();
    let cell = reference_cell();
    let tol_a = 1e-9 * ds.isc_a;

    let i_at_zero = cell.current_a(0.0, ds.g_ref_w_m2, ds.t_ref_k);
    assert!(
        (i_at_zero - ds.isc_a).abs() <= tol_a,
        "I(0) = {i_at_zero} vs Isc = {}",
        ds.isc_a
    );
    // expm1(0) = 0 makes the short-circuit point exact, not merely close.
    assert_eq!(i_at_zero.to_bits(), ds.isc_a.to_bits());

    let i_at_voc = cell.current_a(ds.voc_v, ds.g_ref_w_m2, ds.t_ref_k);
    assert!(i_at_voc.abs() <= tol_a, "I(Voc) = {i_at_voc}");

    let i_at_vmp = cell.current_a(ds.vmp_v, ds.g_ref_w_m2, ds.t_ref_k);
    assert!(
        (i_at_vmp - ds.imp_a).abs() <= tol_a,
        "I(Vmp) = {i_at_vmp} vs Imp = {}",
        ds.imp_a
    );
}

/// MILESTONE KEY TEST: the golden-section MPP voltage agrees with a
/// brute-force coarse+fine power scan to 1e-6 V, and the MPP power is at
/// least the datasheet Vmp*Imp (up to 1e-9 relative).
#[test]
fn mpp_located_within_1e_minus_6_v_of_brute_force_scan() {
    let ds = reference_datasheet();
    let cell = reference_cell();
    let mpp = cell.mpp(ds.g_ref_w_m2, ds.t_ref_k);

    // Coarse scan: 10001 evenly spaced voltages on [0, voc].
    let coarse_n = 10001usize;
    let coarse_step = ds.voc_v / (coarse_n - 1) as f64;
    let mut best_coarse_v = 0.0_f64;
    let mut best_coarse_p = f64::NEG_INFINITY;
    for i in 0..coarse_n {
        let v = i as f64 * coarse_step;
        let p = v * cell.current_a(v, ds.g_ref_w_m2, ds.t_ref_k);
        if p > best_coarse_p {
            best_coarse_p = p;
            best_coarse_v = v;
        }
    }

    // Fine scan: 1e-8 V step over +/- two coarse steps around the coarse
    // argmax.
    let fine_step = 1e-8_f64;
    let fine_lo = (best_coarse_v - 2.0 * coarse_step).max(0.0);
    let fine_hi = (best_coarse_v + 2.0 * coarse_step).min(ds.voc_v);
    let fine_n = ((fine_hi - fine_lo) / fine_step).floor() as usize + 1;
    let mut best_fine_v = fine_lo;
    let mut best_fine_p = f64::NEG_INFINITY;
    for i in 0..fine_n {
        let v = fine_lo + i as f64 * fine_step;
        let p = v * cell.current_a(v, ds.g_ref_w_m2, ds.t_ref_k);
        if p > best_fine_p {
            best_fine_p = p;
            best_fine_v = v;
        }
    }

    assert!(
        (mpp.v_v - best_fine_v).abs() <= 1e-6,
        "golden-section v_mpp = {} vs scan v_mpp = {best_fine_v}",
        mpp.v_v
    );
    assert!(
        mpp.p_w >= ds.vmp_v * ds.imp_a * (1.0 - 1e-9),
        "p_mpp = {} vs datasheet Vmp*Imp = {}",
        mpp.p_w,
        ds.vmp_v * ds.imp_a
    );
}

/// MILESTONE KEY TEST: pins BOTH the linearity of the temperature
/// coefficients and the frozen operation order (temperature shift, then
/// irradiance ratio), bit-exactly.
#[test]
fn temperature_coefficient_linearity_exact() {
    let ds = reference_datasheet();
    let cell = reference_cell();
    for &t_k in &[250.0_f64, 301.15, 350.0] {
        let expected_voc_v = ds.voc_v + ds.beta_voc_v_per_k * (t_k - ds.t_ref_k);
        assert_eq!(
            cell.voc_v_at(t_k).to_bits(),
            expected_voc_v.to_bits(),
            "voc_v_at({t_k})"
        );
        let expected_isc_a = (ds.isc_a + ds.alpha_isc_a_per_k * (t_k - ds.t_ref_k)) * 1.0;
        assert_eq!(
            cell.isc_a_at(ds.g_ref_w_m2, t_k).to_bits(),
            expected_isc_a.to_bits(),
            "isc_a_at(g_ref, {t_k})"
        );
    }
}

/// Isc scales proportionally with irradiance: a dyadic irradiance ratio is
/// bit-exact, and zero irradiance gives exactly zero current.
#[test]
fn irradiance_scaling_is_proportional() {
    let ds = reference_datasheet();
    let cell = reference_cell();
    assert_eq!(
        cell.isc_a_at(ds.g_ref_w_m2 / 2.0, ds.t_ref_k).to_bits(),
        (0.5 * ds.isc_a).to_bits(),
        "half reference irradiance is a dyadic factor and must be bit-exact"
    );
    assert_eq!(cell.isc_a_at(0.0, ds.t_ref_k), 0.0);
    assert_eq!(cell.isc_a_at(0.0, 250.0), 0.0);
}

/// Fail-soft hot-path contract: degenerate or non-finite inputs give
/// exactly zero current and an all-zero MPP — never NaN, never a panic.
#[test]
fn dead_and_degenerate_inputs_fail_soft_to_zero() {
    let ds = reference_datasheet();
    let cell = reference_cell();
    // Cold enough that isc_a + alpha * (t - t_ref) drops below zero and the
    // isc clamp engages (0.462 / 3.2e-4 ~ 1444 K below reference).
    let dead_cold_t_k = -2000.0_f64;
    assert!(ds.isc_a + ds.alpha_isc_a_per_k * (dead_cold_t_k - ds.t_ref_k) < 0.0);

    // NaN voltage is degenerate for current_a only (mpp takes no voltage).
    let i_nan_v = cell.current_a(f64::NAN, ds.g_ref_w_m2, ds.t_ref_k);
    assert!(!i_nan_v.is_nan(), "current_a(NaN, g_ref, t_ref) is NaN");
    assert_eq!(i_nan_v, 0.0, "current_a(NaN, g_ref, t_ref)");

    let cases: &[(f64, f64)] = &[
        (0.0, ds.t_ref_k),              // zero irradiance
        (-100.0, ds.t_ref_k),           // negative irradiance
        (f64::NAN, ds.t_ref_k),         // NaN irradiance
        (ds.g_ref_w_m2, f64::NAN),      // NaN temperature
        (ds.g_ref_w_m2, dead_cold_t_k), // isc clamped to zero
    ];
    for &(g_w_m2, t_k) in cases {
        let i_a = cell.current_a(1.0, g_w_m2, t_k);
        assert!(!i_a.is_nan(), "current_a(1.0, {g_w_m2}, {t_k}) is NaN");
        assert_eq!(i_a, 0.0, "current_a(1.0, {g_w_m2}, {t_k})");

        let mpp = cell.mpp(g_w_m2, t_k);
        assert!(!mpp.v_v.is_nan() && !mpp.i_a.is_nan() && !mpp.p_w.is_nan());
        assert_eq!(
            (mpp.v_v, mpp.i_a, mpp.p_w),
            (0.0, 0.0, 0.0),
            "mpp({g_w_m2}, {t_k})"
        );
    }
}

/// `isc_a_at` never fabricates positive current: when the linear
/// temperature shift drives the effective Isc NEGATIVE, the inner
/// zero clamp engages BEFORE the irradiance ratio, so a negative
/// (upstream-buggy) irradiance cannot multiply two negatives into a
/// phantom positive short-circuit current — on the cell AND through
/// the unguarded array forwarding path. NaN temperature also fails
/// soft to exactly 0.0.
#[test]
fn isc_never_positive_from_negative_shift_times_negative_irradiance() {
    let ds = reference_datasheet();
    let cell = reference_cell();
    let array = SolarArrayModel::new(cell.clone(), ArrayCircuit::new(20, 4).expect("circuit"));

    // Cold enough that the shifted Isc is negative (same threshold as
    // the fail-soft test: 0.462 / 3.2e-4 ~ 1444 K below reference).
    let dead_cold_t_k = -2000.0_f64;
    assert!(ds.isc_a + ds.alpha_isc_a_per_k * (dead_cold_t_k - ds.t_ref_k) < 0.0);

    // Negative shift x negative irradiance: must be exactly 0.0, never
    // a positive product.
    let phantom = cell.isc_a_at(-500.0, dead_cold_t_k);
    assert_eq!(
        phantom, 0.0,
        "negative shifted Isc times negative irradiance must clamp to 0.0"
    );
    assert_eq!(
        array.isc_a_at(-500.0, dead_cold_t_k),
        0.0,
        "array isc_a_at forwards unguarded and must clamp to 0.0 too"
    );

    // Negative irradiance with a healthy positive shifted Isc: outer
    // clamp already catches the negative product.
    assert_eq!(cell.isc_a_at(-500.0, ds.t_ref_k), 0.0);

    // Negative shifted Isc with positive irradiance: inner clamp.
    assert_eq!(cell.isc_a_at(ds.g_ref_w_m2, dead_cold_t_k), 0.0);

    // NaN temperature fails soft to exactly 0.0 (never NaN).
    let isc_nan_t = cell.isc_a_at(ds.g_ref_w_m2, f64::NAN);
    assert!(!isc_nan_t.is_nan(), "isc_a_at(g_ref, NaN) must not be NaN");
    assert_eq!(isc_nan_t, 0.0, "isc_a_at(g_ref, NaN) must fail soft to 0.0");
}

/// Array MPP and current scale bit-exactly from the cell quantities:
/// voltage by series cells, current by parallel strings, power as the
/// product of the scaled terms.
#[test]
fn array_circuit_scaling_matches_cell_mpp() {
    let ds = reference_datasheet();
    let cell = reference_cell();
    let circuit = ArrayCircuit::new(20, 4).expect("valid circuit");
    assert_eq!(circuit.cells_per_string(), 20);
    assert_eq!(circuit.strings(), 4);
    assert_eq!(circuit.cell_count(), 80);
    let array = SolarArrayModel::new(cell.clone(), circuit);

    let cell_mpp: MppPoint = cell.mpp(ds.g_ref_w_m2, ds.t_ref_k);
    let array_mpp = array.mpp(ds.g_ref_w_m2, ds.t_ref_k);
    assert_eq!(array_mpp.v_v.to_bits(), (cell_mpp.v_v * 20.0).to_bits());
    assert_eq!(array_mpp.i_a.to_bits(), (cell_mpp.i_a * 4.0).to_bits());
    assert_eq!(
        array_mpp.p_w.to_bits(),
        ((cell_mpp.v_v * 20.0) * (cell_mpp.i_a * 4.0)).to_bits()
    );

    let v_array_v = 20.0 * cell_mpp.v_v;
    assert_eq!(
        array
            .current_a(v_array_v, ds.g_ref_w_m2, ds.t_ref_k)
            .to_bits(),
        (4.0 * cell.current_a(v_array_v / 20.0, ds.g_ref_w_m2, ds.t_ref_k)).to_bits()
    );

    // Open-circuit voltage and short-circuit current scale the same way.
    assert_eq!(
        array.voc_v_at(ds.t_ref_k).to_bits(),
        (cell.voc_v_at(ds.t_ref_k) * 20.0).to_bits()
    );
    assert_eq!(
        array.isc_a_at(ds.g_ref_w_m2, ds.t_ref_k).to_bits(),
        (cell.isc_a_at(ds.g_ref_w_m2, ds.t_ref_k) * 4.0).to_bits()
    );
}

/// Every datasheet validation rule rejects with a `Validation` error
/// naming the offending field; degenerate circuits are rejected too.
#[test]
fn datasheet_validation_rejects_bad_fields() {
    let good = reference_datasheet();

    // vmp_v >= voc_v.
    assert_validation_err_naming(
        SolarCellModel::new(SolarCellDatasheet {
            vmp_v: good.voc_v,
            ..good
        }),
        "vmp_v",
    );
    // imp_a >= isc_a.
    assert_validation_err_naming(
        SolarCellModel::new(SolarCellDatasheet {
            imp_a: good.isc_a,
            ..good
        }),
        "imp_a",
    );
    // Zero and negative reference irradiance.
    assert_validation_err_naming(
        SolarCellModel::new(SolarCellDatasheet {
            g_ref_w_m2: 0.0,
            ..good
        }),
        "g_ref_w_m2",
    );
    assert_validation_err_naming(
        SolarCellModel::new(SolarCellDatasheet {
            g_ref_w_m2: -1361.0,
            ..good
        }),
        "g_ref_w_m2",
    );
    // Zero and negative reference temperature.
    assert_validation_err_naming(
        SolarCellModel::new(SolarCellDatasheet {
            t_ref_k: 0.0,
            ..good
        }),
        "t_ref_k",
    );
    assert_validation_err_naming(
        SolarCellModel::new(SolarCellDatasheet {
            t_ref_k: -273.15,
            ..good
        }),
        "t_ref_k",
    );
    // NaN temperature coefficient.
    assert_validation_err_naming(
        SolarCellModel::new(SolarCellDatasheet {
            alpha_isc_a_per_k: f64::NAN,
            ..good
        }),
        "alpha_isc_a_per_k",
    );
    // Fill-factor condition violated: vmp/voc + imp/isc <= 1 makes the
    // datasheet inconsistent with the simplified explicit IV model.
    assert_validation_err_naming(
        SolarCellModel::new(SolarCellDatasheet {
            vmp_v: 0.5,
            imp_a: 0.05,
            ..good
        }),
        "inconsistent with the simplified explicit IV model",
    );

    // Degenerate circuits.
    assert!(matches!(
        ArrayCircuit::new(0, 1),
        Err(LeibnizError::Validation(_))
    ));
    assert!(matches!(
        ArrayCircuit::new(1, 0),
        Err(LeibnizError::Validation(_))
    ));
}

/// Two identically constructed models produce bit-identical MPP results at
/// several operating conditions — the P1 determinism invariant.
#[test]
fn mpp_is_bit_deterministic() {
    let ds = reference_datasheet();
    let cell_a = SolarCellModel::new(ds).expect("fit");
    let cell_b = SolarCellModel::new(ds).expect("fit");
    assert_eq!(cell_a.c1().to_bits(), cell_b.c1().to_bits());
    assert_eq!(cell_a.c2().to_bits(), cell_b.c2().to_bits());

    let conditions: &[(f64, f64)] = &[
        (ds.g_ref_w_m2, ds.t_ref_k),
        (ds.g_ref_w_m2 / 2.0, ds.t_ref_k),
        (900.0, 250.0),
        (1400.0, 350.0),
    ];
    for &(g_w_m2, t_k) in conditions {
        let mpp_a = cell_a.mpp(g_w_m2, t_k);
        let mpp_b = cell_b.mpp(g_w_m2, t_k);
        assert_eq!(
            mpp_a.v_v.to_bits(),
            mpp_b.v_v.to_bits(),
            "v at ({g_w_m2}, {t_k})"
        );
        assert_eq!(
            mpp_a.i_a.to_bits(),
            mpp_b.i_a.to_bits(),
            "i at ({g_w_m2}, {t_k})"
        );
        assert_eq!(
            mpp_a.p_w.to_bits(),
            mpp_b.p_w.to_bits(),
            "p at ({g_w_m2}, {t_k})"
        );
    }
}
