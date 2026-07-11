//! P2 DET bus operating-point guards — the frozen one-iteration
//! fixed-point solve in `power/eps/det.rs`.
//!
//! Test names are frozen for the P2 VALIDATION_MATRIX rows — do not
//! rename. Fully deterministic: no RNG, no SPICE, no Context.
//!
//! Reference configuration (realistic 28 V class DET): the P1 reference
//! cell in a 12-series x 6-parallel array (array Voc about 32.3 V, MPP
//! about 76.7 W) and a 7s2p pack of 3.0-3.4 V flat-ish cells with
//! 0.01 ohm cell resistance (pack Voc at SoC 0.7 about 22.96 V, pack
//! resistance 0.035 ohm).

use native_core::power::{
    electrical::{
        ArrayCircuit, BatteryCellModel, BatteryPackModel, SolarArrayModel, SolarCellDatasheet,
        SolarCellModel, VocSocTable,
    },
    eps::det_operating_point,
};

/// The deterministic sweep grids shared by tests (1) and (7).
const SWEEP_G_W_M2: [f64; 3] = [200.0, 800.0, 1361.0];
const SWEEP_T_K: [f64; 3] = [260.0, 301.15, 340.0];
const SWEEP_P_LOAD_W: [f64; 3] = [0.0, 20.0, 60.0];
const SWEEP_SOC: [f64; 4] = [0.2, 0.5, 0.7, 0.95];

/// The P1 reference cell in the 12s x 6p reference array.
fn reference_array() -> SolarArrayModel {
    let datasheet = SolarCellDatasheet {
        voc_v: 2.69,
        isc_a: 0.462,
        vmp_v: 2.39,
        imp_a: 0.446,
        g_ref_w_m2: 1361.0,
        t_ref_k: 301.15,
        alpha_isc_a_per_k: 3.2e-4,
        beta_voc_v_per_k: -6.2e-3,
    };
    let cell = SolarCellModel::new(datasheet).expect("reference datasheet should fit");
    let circuit = ArrayCircuit::new(12, 6).expect("reference circuit should build");
    SolarArrayModel::new(cell, circuit)
}

/// The 7s2p reference battery pack.
fn reference_battery() -> BatteryPackModel {
    let table =
        VocSocTable::new(vec![(0.0, 3.0), (1.0, 3.4)]).expect("reference voc table should build");
    let cell = BatteryCellModel::new(table, 0.01, 5.0, None).expect("reference cell should build");
    BatteryPackModel::new(cell, 7, 2).expect("reference pack should build")
}

/// Test-side replay of the frozen seed chain (steps c-e of the module
/// doc) followed by the closed-form bus voltage of step (g):
/// `(voc + sqrt(voc*voc + 4*r*p_bat0)) / 2`.
fn closed_form_bus_v(
    array: &SolarArrayModel,
    battery: &BatteryPackModel,
    soc: f64,
    g_w_m2: f64,
    t_k: f64,
    p_load_w: f64,
) -> f64 {
    let v0 = battery.voc_v_at(soc);
    let i0 = array.current_a(v0, g_w_m2, t_k);
    let p_bat0 = v0 * i0 - p_load_w;
    let r = battery.r_int_ohm();
    (v0 + (v0 * v0 + 4.0 * r * p_bat0).sqrt()) / 2.0
}

fn assert_rel(actual: f64, expected: f64, tol: f64, what: &str) {
    let rel = ((actual - expected) / expected).abs();
    assert!(
        rel <= tol,
        "{what}: actual {actual}, expected {expected}, rel err {rel} > {tol}"
    );
}

/// (1) MILESTONE KEY TEST — the returned operating point lies ON the
/// array IV curve AT THE CORRECT bus voltage (plan oracle 1e-9), over a
/// deterministic sweep of irradiance, temperature, load, and SoC. The
/// oracle is INDEPENDENT of the production code path: the expected bus
/// voltage is rebuilt test-side from the frozen seed chain plus the
/// step-(g) closed form (this grid never enters the step-(g2)
/// overshoot branch — asserted as a setup precondition), the returned
/// `bus_v` must match it to 1e-12 relative, the returned `array_i_a`
/// must match `current_a` at the TEST-SIDE voltage within 1e-9 A, and
/// the returned power is the bus-voltage/current product to 1e-12
/// relative. A garbage `bus_v` from the solve therefore fails this
/// test (it is NOT a replay of the production call against itself).
#[test]
fn det_operating_point_lies_on_iv_curve() {
    let array = reference_array();
    let battery = reference_battery();
    for &g in &SWEEP_G_W_M2 {
        for &t_k in &SWEEP_T_K {
            for &p_load in &SWEEP_P_LOAD_W {
                for &soc in &SWEEP_SOC {
                    let op = det_operating_point(&array, &battery, soc, g, t_k, p_load);
                    let what = format!("g {g}, t {t_k}, load {p_load}, soc {soc}");
                    // Independent test-side bus voltage (seed chain +
                    // step-(g) closed form).
                    let expected_bus_v = closed_form_bus_v(&array, &battery, soc, g, t_k, p_load);
                    // Setup precondition: this grid stays out of the
                    // overshoot branch, so the closed form IS the
                    // frozen algorithm's bus voltage.
                    assert!(
                        expected_bus_v < array.voc_v_at(t_k),
                        "test setup: the sweep grid must stay below the array Voc at {what}"
                    );
                    assert_rel(
                        op.bus_v,
                        expected_bus_v,
                        1e-12,
                        &format!("bus_v vs independent closed form at {what}"),
                    );
                    // On the IV curve at the INDEPENDENT voltage.
                    let iv_current = array.current_a(expected_bus_v, g, t_k);
                    assert!(
                        (op.array_i_a - iv_current).abs() <= 1e-9,
                        "operating point off the IV curve at {what}: \
                         array_i_a {} vs curve {iv_current} at the test-side voltage",
                        op.array_i_a
                    );
                    assert!(
                        (op.array_p_w - op.bus_v * op.array_i_a).abs()
                            <= 1e-12 * op.array_p_w.abs().max(1.0),
                        "array_p_w {} is not bus_v * array_i_a {} at {what}",
                        op.array_p_w,
                        op.bus_v * op.array_i_a
                    );
                }
            }
        }
    }
}

/// (2) Bus voltage matches the documented step-(g) closed form
/// `(voc + sqrt(voc^2 + 4 r p_bat0)) / 2` (1e-12 relative) with the
/// seed chain recomputed test-side, for both a charging case (full sun,
/// light load) and a discharging case (eclipse, heavy load).
#[test]
fn det_bus_voltage_matches_half_sum_closed_form() {
    let array = reference_array();
    let battery = reference_battery();
    let soc = 0.7;
    let t_k = 301.15;

    // Charging: full sun, 20 W load — the array surplus charges the pack.
    let (g, p_load) = (1361.0, 20.0);
    let op = det_operating_point(&array, &battery, soc, g, t_k, p_load);
    let expected = closed_form_bus_v(&array, &battery, soc, g, t_k, p_load);
    assert!(
        op.bus_v > battery.voc_v_at(soc),
        "charging bus voltage must exceed the pack Voc"
    );
    assert_rel(op.bus_v, expected, 1e-12, "charging bus_v vs closed form");

    // Discharging: eclipse (g = 0), 60 W load — the pack carries it all.
    let (g, p_load) = (0.0, 60.0);
    let op = det_operating_point(&array, &battery, soc, g, t_k, p_load);
    let expected = closed_form_bus_v(&array, &battery, soc, g, t_k, p_load);
    assert!(
        op.bus_v < battery.voc_v_at(soc),
        "discharging bus voltage must sag below the pack Voc"
    );
    assert_rel(
        op.bus_v,
        expected,
        1e-12,
        "discharging bus_v vs closed form",
    );
}

/// (3) Eclipse behavior: zero irradiance gives exactly zero array
/// current and power (fail-soft); with a positive load the bus sags
/// strictly below the pack Voc and matches the test-(2) closed form;
/// with zero load too, the zero-current seed is exact and the bus
/// voltage bit-equals the pack Voc.
#[test]
fn det_zero_irradiance_discharge_sags_below_voc() {
    let array = reference_array();
    let battery = reference_battery();
    let soc = 0.7;
    let t_k = 301.15;
    let voc = battery.voc_v_at(soc);

    // Positive load: pure battery discharge.
    let op = det_operating_point(&array, &battery, soc, 0.0, t_k, 60.0);
    assert_eq!(op.array_i_a, 0.0, "zero irradiance must give exactly 0 A");
    assert_eq!(op.array_p_w, 0.0, "zero irradiance must give exactly 0 W");
    assert!(
        op.bus_v < voc,
        "discharge bus voltage {} must be strictly below the pack voc {voc}",
        op.bus_v
    );
    let expected = closed_form_bus_v(&array, &battery, soc, 0.0, t_k, 60.0);
    assert_rel(op.bus_v, expected, 1e-12, "eclipse-discharge bus_v");

    // Zero load too: zero-current seed is exact, bus_v bit-equals voc.
    let op = det_operating_point(&array, &battery, soc, 0.0, t_k, 0.0);
    assert_eq!(op.array_i_a, 0.0);
    assert_eq!(op.array_p_w, 0.0);
    assert_eq!(
        op.bus_v.to_bits(),
        voc.to_bits(),
        "idle eclipse bus voltage must bit-equal the pack voc"
    );
}

/// (4) Bounded-approximation oracle (plan DET risk note: "deterministic,
/// bounded in tests"): the frozen ONE-iteration solve stays within 1e-4
/// relative of a fully converged test-side fixed point (50 iterations of
/// v -> battery current for the net at v -> terminal voltage, from the
/// same Voc seed) in both bus voltage and array power, on the reference
/// configuration at full sun with a 30 W load. The bound was TIGHTENED
/// from the plan's 2% ceiling after measurement: the observed gap is
/// about 9.4e-6 relative in both channels (the error is second-order,
/// array-current slope times pack resistance). The measured gap is
/// reported in the assertion message so the docs package can quote the
/// bound.
#[test]
fn det_one_iteration_close_to_converged_fixed_point() {
    let array = reference_array();
    let battery = reference_battery();
    let (soc, g, t_k, p_load) = (0.7, 1361.0, 301.15, 30.0);

    let op = det_operating_point(&array, &battery, soc, g, t_k, p_load);

    // Test-side full fixed-point loop from the same seed.
    let mut v = battery.voc_v_at(soc);
    for _ in 0..50 {
        let i_arr = array.current_a(v, g, t_k);
        let p_bat = v * i_arr - p_load;
        let i_bat = battery.current_for_terminal_power_a(soc, p_bat);
        v = battery.terminal_voltage_v(soc, i_bat);
    }
    let v_converged = v;
    let i_converged = array.current_a(v_converged, g, t_k);
    let p_converged = v_converged * i_converged;

    // Measured on this configuration: about 9.4e-6 relative in both
    // channels; bound tightened from the plan 2% ceiling to 1e-4.
    let v_gap = ((op.bus_v - v_converged) / v_converged).abs();
    assert!(
        v_gap <= 1e-4,
        "one-iteration bus_v {} vs converged {v_converged}: measured relative gap {v_gap} \
         exceeds the documented 1e-4 bound",
        op.bus_v
    );
    let p_gap = ((op.array_p_w - p_converged) / p_converged).abs();
    assert!(
        p_gap <= 1e-4,
        "one-iteration array_p_w {} vs converged {p_converged}: measured relative gap {p_gap} \
         exceeds the documented 1e-4 bound",
        op.array_p_w
    );
}

/// (5) Deep-discharge saturation: a load driving the provisional battery
/// power below the maximum deliverable `-voc^2 / (4 r)` makes the exact
/// solve saturate at the maximum-power current, so the bus voltage is
/// `voc / 2` (1e-12 relative), every output stays finite, and the solve
/// is bit-deterministic call to call.
#[test]
fn det_saturated_discharge_is_deterministic() {
    let array = reference_array();
    let battery = reference_battery();
    let soc = 0.7;
    let t_k = 301.15;
    let voc = battery.voc_v_at(soc);
    let r = battery.r_int_ohm();
    // Maximum deliverable discharge power is voc^2 / (4 r) ~ 3765 W; in
    // eclipse a 4000 W load makes p_bat0 = -4000 W, past saturation.
    let p_load = 4000.0;
    assert!(
        p_load > voc * voc / (4.0 * r),
        "test setup: the load must exceed the maximum deliverable discharge power"
    );

    let op = det_operating_point(&array, &battery, soc, 0.0, t_k, p_load);
    assert_rel(op.bus_v, voc / 2.0, 1e-12, "saturated bus_v vs voc / 2");
    assert!(op.bus_v.is_finite());
    assert!(op.array_i_a.is_finite());
    assert!(op.array_p_w.is_finite());

    let op_again = det_operating_point(&array, &battery, soc, 0.0, t_k, p_load);
    assert_eq!(op.bus_v.to_bits(), op_again.bus_v.to_bits());
    assert_eq!(op.array_i_a.to_bits(), op_again.array_i_a.to_bits());
    assert_eq!(op.array_p_w.to_bits(), op_again.array_p_w.to_bits());
}

/// (6) Fail-soft input classes: NaN irradiance, NaN temperature, NaN and
/// negative load, and NaN SoC never panic and never leak NaN into any
/// output field (NaN load is treated as 0.0; NaN SoC clamps to 0.0).
#[test]
fn det_fail_soft_nonfinite_inputs() {
    let array = reference_array();
    let battery = reference_battery();

    let cases: [(f64, f64, f64, f64, &str); 5] = [
        (0.7, f64::NAN, 301.15, 30.0, "NaN irradiance"),
        (0.7, 1361.0, f64::NAN, 30.0, "NaN temperature"),
        (0.7, 1361.0, 301.15, f64::NAN, "NaN load"),
        (0.7, 1361.0, 301.15, -30.0, "negative load"),
        (f64::NAN, 1361.0, 301.15, 30.0, "NaN soc"),
    ];
    for (soc, g, t_k, p_load, what) in cases {
        let op = det_operating_point(&array, &battery, soc, g, t_k, p_load);
        assert!(
            op.bus_v.is_finite(),
            "{what}: bus_v {} not finite",
            op.bus_v
        );
        assert!(
            op.array_i_a.is_finite(),
            "{what}: array_i_a {} not finite",
            op.array_i_a
        );
        assert!(
            op.array_p_w.is_finite(),
            "{what}: array_p_w {} not finite",
            op.array_p_w
        );
    }

    // NaN load is treated as 0.0: bit-identical to the explicit-zero call.
    let op_nan_load = det_operating_point(&array, &battery, 0.7, 1361.0, 301.15, f64::NAN);
    let op_zero_load = det_operating_point(&array, &battery, 0.7, 1361.0, 301.15, 0.0);
    assert_eq!(op_nan_load.bus_v.to_bits(), op_zero_load.bus_v.to_bits());

    // NaN soc clamps to 0.0: bit-identical to the explicit soc = 0 call.
    let op_nan_soc = det_operating_point(&array, &battery, f64::NAN, 1361.0, 301.15, 30.0);
    let op_zero_soc = det_operating_point(&array, &battery, 0.0, 1361.0, 301.15, 30.0);
    assert_eq!(op_nan_soc.bus_v.to_bits(), op_zero_soc.bus_v.to_bits());
}

/// The P1 reference cell in a 12s x 100p high-power array (~1.26 kW,
/// array Voc ~32.28 V at the reference temperature): strong enough that
/// its seed-voltage charge current times the stiff pack resistance
/// overshoots the array Voc.
fn strong_reference_array() -> SolarArrayModel {
    let datasheet = SolarCellDatasheet {
        voc_v: 2.69,
        isc_a: 0.462,
        vmp_v: 2.39,
        imp_a: 0.446,
        g_ref_w_m2: 1361.0,
        t_ref_k: 301.15,
        alpha_isc_a_per_k: 3.2e-4,
        beta_voc_v_per_k: -6.2e-3,
    };
    let cell = SolarCellModel::new(datasheet).expect("reference datasheet should fit");
    let circuit = ArrayCircuit::new(12, 100).expect("strong circuit should build");
    SolarArrayModel::new(cell, circuit)
}

/// A stiff flat 28 V pack: 8 series flat-3.5 V cells at 0.025 ohm each
/// (pack Voc 28 V at every SoC, pack resistance 0.2 ohm).
fn stiff_flat_pack() -> BatteryPackModel {
    let table =
        VocSocTable::new(vec![(0.0, 3.5), (1.0, 3.5)]).expect("flat voc table should build");
    let cell =
        BatteryCellModel::new(table, 0.025, 5.0, None).expect("stiff flat cell should build");
    BatteryPackModel::new(cell, 8, 1).expect("stiff flat pack should build")
}

/// (8) Step-(g2) array-Voc overshoot guard: when the frozen seed chain
/// lifts the candidate bus voltage past the array open-circuit voltage
/// (a voltage the array can never reach — the blocking diode zeroes it
/// there), the solve must NOT book zero array power at an unreachable
/// voltage; it must return the bracketed node intersection. The oracle
/// is an INDEPENDENT test-side bisection (200 halvings) of the node KCL
/// residual `i_array(v) - (v - voc)/r - p_load/v` over
/// `(pack voc, array voc)`. Also locks: strictly-inside bracket,
/// array conduction with a charging surplus, near-zero KCL residual at
/// the returned voltage, the on-curve invariant, and bit-deterministic
/// replay through the overshoot branch.
#[test]
fn det_seed_overshoot_recovers_node_intersection() {
    let array = strong_reference_array();
    let battery = stiff_flat_pack();
    let (soc, g, t_k, p_load) = (0.5, 1361.0, 301.15, 50.0);
    let v0 = battery.voc_v_at(soc);
    let r = battery.r_int_ohm();
    let array_voc = array.voc_v_at(t_k);

    // Setup precondition: the frozen steps (c)-(g) DO overshoot here.
    let i_arr0 = array.current_a(v0, g, t_k);
    let p_bat0 = v0 * i_arr0 - p_load;
    let i_bat0 = battery.current_for_terminal_power_a(soc, p_bat0);
    let candidate = battery.terminal_voltage_v(soc, i_bat0);
    assert!(
        candidate > array_voc,
        "test setup: the seed candidate {candidate} must overshoot the array Voc {array_voc}"
    );

    let op = det_operating_point(&array, &battery, soc, g, t_k, p_load);

    // Strictly inside the physical bracket.
    assert!(
        op.bus_v > v0 && op.bus_v < array_voc,
        "bus_v {} must lie strictly inside (pack voc {v0}, array voc {array_voc})",
        op.bus_v
    );
    // The array conducts and carries the load with a charging surplus
    // (full sun must never book a battery discharge here).
    assert!(op.array_i_a > 0.0, "array must conduct at the node");
    assert!(
        op.array_p_w > p_load,
        "array power {} must exceed the load {p_load} (charging surplus in full sun)",
        op.array_p_w
    );

    // Independent oracle: 200-halving test-side bisection of the node
    // KCL residual over the same bracket.
    let node_residual = |v: f64| array.current_a(v, g, t_k) - (v - v0) / r - p_load / v;
    assert!(node_residual(v0) > 0.0, "bracket low side must be positive");
    assert!(
        node_residual(array_voc) < 0.0,
        "bracket high side must be negative"
    );
    let (mut lo, mut hi) = (v0, array_voc);
    for _ in 0..200 {
        let mid = 0.5 * (lo + hi);
        if node_residual(mid) > 0.0 {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let v_reference = 0.5 * (lo + hi);
    assert_rel(op.bus_v, v_reference, 1e-9, "overshoot bus_v vs bisection");
    // KCL closes at the returned voltage (residual slope times the
    // 1e-12 solve tolerance, with generous margin).
    assert!(
        node_residual(op.bus_v).abs() <= 1e-6,
        "node KCL residual {} must be ~0 at the returned bus voltage",
        node_residual(op.bus_v)
    );
    // On the IV curve (plan 1e-9 oracle) and the power product.
    assert!(
        (op.array_i_a - array.current_a(op.bus_v, g, t_k)).abs() <= 1e-9,
        "overshoot operating point must lie on the IV curve"
    );
    assert!(
        (op.array_p_w - op.bus_v * op.array_i_a).abs() <= 1e-12 * op.array_p_w.abs().max(1.0),
        "array_p_w must be the bus_v * array_i_a product"
    );

    // Bit-deterministic replay through the overshoot branch.
    let op_again = det_operating_point(&array, &battery, soc, g, t_k, p_load);
    assert_eq!(op.bus_v.to_bits(), op_again.bus_v.to_bits());
    assert_eq!(op.array_i_a.to_bits(), op_again.array_i_a.to_bits());
    assert_eq!(op.array_p_w.to_bits(), op_again.array_p_w.to_bits());
}

/// (7) Bit determinism: two identical sweeps over the test-(1) grid
/// produce bit-identical DetOperatingPoint sequences (to_bits tolerance
/// 0) — the frozen no-RNG replay invariant.
#[test]
fn det_is_bit_deterministic() {
    let array = reference_array();
    let battery = reference_battery();

    let sweep = || -> Vec<(u64, u64, u64)> {
        let mut points = Vec::new();
        for &g in &SWEEP_G_W_M2 {
            for &t_k in &SWEEP_T_K {
                for &p_load in &SWEEP_P_LOAD_W {
                    for &soc in &SWEEP_SOC {
                        let op = det_operating_point(&array, &battery, soc, g, t_k, p_load);
                        points.push((
                            op.bus_v.to_bits(),
                            op.array_i_a.to_bits(),
                            op.array_p_w.to_bits(),
                        ));
                    }
                }
            }
        }
        points
    };

    assert_eq!(sweep(), sweep(), "replay must be bit-identical");
}
