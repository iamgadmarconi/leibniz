//! P1 battery component guards — equivalent-circuit battery math in
//! `power/electrical/battery.rs`: Voc(SoC) table, quadratic
//! terminal-power-to-current solve, coulomb counting, pack scaling.
//!
//! Test names are frozen for the P1 VALIDATION_MATRIX rows — do not
//! rename. Fully deterministic: no RNG, no SPICE, no Context.
//!
//! Frozen sign convention under test: battery current positive =
//! CHARGING; `p_terminal_w` positive = power INTO the terminals.

use native_core::{
    analysis::LeibnizError,
    power::electrical::{
        BatteryCellModel, BatteryPackModel, VocSocTable, current_for_terminal_power_a,
        terminal_voltage_v,
    },
};

/// Relative-error helper: |actual - expected| / max(1, |expected|)-style
/// strict relative comparison against a non-zero expected value.
fn assert_rel(actual: f64, expected: f64, tol: f64, what: &str) {
    let rel = ((actual - expected) / expected).abs();
    assert!(
        rel <= tol,
        "{what}: actual {actual}, expected {expected}, rel err {rel} > {tol}"
    );
}

fn flat_table(voc_v: f64) -> VocSocTable {
    VocSocTable::new(vec![(0.0, voc_v), (1.0, voc_v)]).expect("flat table should build")
}

/// (1) MILESTONE KEY TEST — quadratic solve, both signs.
///
/// Charging power gives positive current and a terminal voltage above
/// Voc; discharging power gives negative current and a terminal voltage
/// below Voc; zero power gives exactly zero current (bit-exact). The
/// reconstruction identity (voc + r*I) * I == P holds to 1e-12 relative
/// for both signs.
#[test]
fn quadratic_solve_sign_tests_both_directions() {
    let voc = 28.8;
    let r = 0.05;

    // P > 0 (charging): I > 0 and terminal voltage above Voc.
    let i_charge = current_for_terminal_power_a(voc, r, 50.0);
    assert!(i_charge > 0.0, "charge current must be positive");
    assert!(
        terminal_voltage_v(voc, r, i_charge) > voc,
        "charging terminal voltage must exceed Voc"
    );

    // P < 0 (discharging): I < 0 and terminal voltage below Voc.
    let i_discharge = current_for_terminal_power_a(voc, r, -50.0);
    assert!(i_discharge < 0.0, "discharge current must be negative");
    assert!(
        terminal_voltage_v(voc, r, i_discharge) < voc,
        "discharging terminal voltage must be below Voc"
    );

    // P == 0: exactly zero current, bit-exact (sqrt(voc^2) == voc).
    let i_zero = current_for_terminal_power_a(voc, r, 0.0);
    assert_eq!(
        i_zero.to_bits(),
        0.0f64.to_bits(),
        "zero power must give exactly 0.0 A"
    );

    // Reconstruction identity for both signs, 1e-12 relative.
    let p_charge = (voc + r * i_charge) * i_charge;
    assert_rel(p_charge, 50.0, 1e-12, "charge power reconstruction");
    let p_discharge = (voc + r * i_discharge) * i_discharge;
    assert_rel(p_discharge, -50.0, 1e-12, "discharge power reconstruction");
}

/// (2) MILESTONE KEY TEST — constant-power discharge vs closed form.
///
/// With a constant Voc (flat table — legal by the non-decreasing rule)
/// the quadratic solve returns the same current every step, so the
/// coulomb-counted SoC after N steps has the closed form
/// soc0 + I_star * (N * dt) / (capacity * 3600).
#[test]
fn constant_power_discharge_matches_closed_form_1e_minus_12() {
    let voc = 28.8;
    let r = 0.08;
    let capacity_ah = 10.0;
    let p_w = -100.0;
    let cell = BatteryCellModel::new(flat_table(voc), r, capacity_ah, None)
        .expect("cell model should build");

    // Independent closed-form current (physical quadratic root in the
    // frozen cancellation-stable rationalized form).
    let i_star = 2.0 * p_w / (voc + (voc * voc + 4.0 * r * p_w).sqrt());
    assert!(i_star < 0.0, "discharge oracle current must be negative");

    let n_steps = 100usize;
    let dt_s = 36.0;
    let soc0 = 0.9;
    let mut soc = soc0;
    for _ in 0..n_steps {
        let i_a = cell.current_for_terminal_power_a(soc, p_w);
        soc = cell.step_soc(soc, i_a, dt_s);
    }

    let expected = soc0 + i_star * (n_steps as f64 * dt_s) / (capacity_ah * 3600.0);
    assert_rel(soc, expected, 1e-12, "constant-power discharge SoC");
}

/// (3) MILESTONE KEY TEST — zero-resistance coulomb round trip.
///
/// With r = 0 the solve is I = P / voc exactly and efficiency defaults
/// to 1, so charging at +75 W for 50 steps then discharging at -75 W
/// for 50 steps returns the initial SoC (lossless), 1e-12 absolute.
#[test]
fn zero_resistance_coulomb_round_trip_lossless_1e_minus_12() {
    let cell = BatteryCellModel::new(flat_table(28.8), 0.0, 10.0, None)
        .expect("zero-resistance cell should build (r = 0 legal)");

    let dt_s = 36.0;
    let soc0 = 0.5;
    let mut soc = soc0;
    for _ in 0..50 {
        let i_a = cell.current_for_terminal_power_a(soc, 75.0);
        soc = cell.step_soc(soc, i_a, dt_s);
    }
    assert!(soc > soc0, "charge phase must raise SoC");
    for _ in 0..50 {
        let i_a = cell.current_for_terminal_power_a(soc, -75.0);
        soc = cell.step_soc(soc, i_a, dt_s);
    }

    assert!(
        (soc - soc0).abs() <= 1e-12,
        "lossless round trip: final {soc}, initial {soc0}"
    );
}

/// (4) Coulombic efficiency taxes charge only: a charge step's
/// delta_soc equals 0.95 times the full-efficiency current through the
/// frozen formula (bit-exact against the direct formula), while a
/// discharge step is bit-identical under both efficiencies.
#[test]
fn coulombic_efficiency_taxes_charge_only() {
    let table = || flat_table(28.8);
    let r = 0.05;
    let capacity_ah = 10.0;
    let eff = 0.95;
    let taxed =
        BatteryCellModel::new(table(), r, capacity_ah, Some(eff)).expect("taxed cell builds");
    let lossless =
        BatteryCellModel::new(table(), r, capacity_ah, None).expect("lossless cell builds");

    let i_a = 2.0;
    let dt_s = 36.0;

    // Charge: bit-exact against the frozen formula with i_eff = eff * i.
    let expected_charge = (eff * i_a) * dt_s / (capacity_ah * 3600.0);
    assert_eq!(
        taxed.delta_soc(i_a, dt_s).to_bits(),
        expected_charge.to_bits(),
        "charge delta_soc must apply the efficiency tax in the frozen op order"
    );
    let expected_lossless = i_a * dt_s / (capacity_ah * 3600.0);
    assert_eq!(
        lossless.delta_soc(i_a, dt_s).to_bits(),
        expected_lossless.to_bits(),
        "efficiency-1 charge delta_soc is the untaxed formula"
    );

    // Discharge: identical under both efficiencies, bit-exact.
    assert_eq!(
        taxed.delta_soc(-i_a, dt_s).to_bits(),
        lossless.delta_soc(-i_a, dt_s).to_bits(),
        "discharge delta_soc must not be taxed"
    );
}

/// (4b) Cancellation stability of the quadratic solve: the frozen
/// rationalized root `2P / (voc + sqrt(disc))` keeps the reconstruction
/// identity `(voc + r*I)*I = P` within the plan-frozen 1e-12 relative
/// tolerance for tiny taper powers AND milli/micro-ohm resistances —
/// the regimes where the textbook `(-voc + sqrt(disc)) / (2r)` root
/// catastrophically cancels (2.4e-11 at 10 mW, 5.1e-9 at 0.1 mW,
/// 7.8e-11 at r = 1e-6 ohm). Also: for r below the ~1e-17 ohm
/// round-off threshold the solve must still return the r -> 0 limit
/// current P/voc, never a spurious 0.0 A that would freeze SoC.
#[test]
fn quadratic_solve_is_cancellation_stable_for_small_power_and_resistance() {
    let voc = 28.8;

    // Tiny terminal powers at a realistic pack resistance.
    for &p_w in &[0.1, 0.01, 1e-4, -0.1, -0.01, -1e-4] {
        let i_a = current_for_terminal_power_a(voc, 0.05, p_w);
        let reconstructed = (voc + 0.05 * i_a) * i_a;
        assert_rel(
            reconstructed,
            p_w,
            1e-12,
            &format!("tiny-power reconstruction at P {p_w} W"),
        );
    }

    // Tiny pack resistances at bus-scale powers (100p strings of
    // milli-ohm cells land here through the series/parallel scaling).
    for &r_ohm in &[1e-4, 1e-6] {
        for &p_w in &[75.0, -50.0] {
            let i_a = current_for_terminal_power_a(voc, r_ohm, p_w);
            let reconstructed = (voc + r_ohm * i_a) * i_a;
            assert_rel(
                reconstructed,
                p_w,
                1e-12,
                &format!("tiny-resistance reconstruction at r {r_ohm}, P {p_w}"),
            );
        }
    }

    // Below the round-off threshold (disc rounds bit-exactly to voc^2)
    // the stable form still returns the r -> 0 limit P/voc, matching
    // the exact r == 0 branch — never 0.0 A for a -100 W discharge.
    let i_subulp = current_for_terminal_power_a(voc, 1e-18, -100.0);
    assert!(
        i_subulp < 0.0,
        "sub-ulp resistance discharge must return a negative current, got {i_subulp}"
    );
    assert_rel(
        i_subulp,
        -100.0 / voc,
        1e-12,
        "sub-ulp resistance current vs the r -> 0 limit",
    );
}

/// (4c) `step_soc` holds state on non-finite inputs: a NaN or infinite
/// current / dt sample returns the SoC unchanged bit-exactly (cell AND
/// pack) instead of silently slamming it to 0.0 through the NaN-eating
/// `max(0.0)` clamp (or to 1.0 through an infinite delta).
#[test]
fn step_soc_holds_state_on_non_finite_inputs() {
    let cell =
        BatteryCellModel::new(flat_table(28.8), 0.05, 10.0, None).expect("cell model should build");
    let pack = BatteryPackModel::new(cell.clone(), 4, 3).expect("pack builds");
    let soc0 = 0.7;

    for &bad in &[f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_eq!(
            cell.step_soc(soc0, bad, 60.0).to_bits(),
            soc0.to_bits(),
            "cell step_soc must hold SoC on i_a {bad}"
        );
        assert_eq!(
            cell.step_soc(soc0, -2.0, bad).to_bits(),
            soc0.to_bits(),
            "cell step_soc must hold SoC on dt_s {bad}"
        );
        assert_eq!(
            pack.step_soc(soc0, bad, 60.0).to_bits(),
            soc0.to_bits(),
            "pack step_soc must hold SoC on i_a {bad}"
        );
        assert_eq!(
            pack.step_soc(soc0, -2.0, bad).to_bits(),
            soc0.to_bits(),
            "pack step_soc must hold SoC on dt_s {bad}"
        );
    }
}

/// (5) A discharge request beyond the maximum deliverable terminal
/// power voc^2/(4R) saturates deterministically at the maximum-power
/// current -voc/(2R), bit-exact.
#[test]
fn infeasible_discharge_saturates_at_max_power_current() {
    let voc = 28.8;
    let r = 0.05;
    let p_max_deliverable = voc * voc / (4.0 * r); // 4147.2 W
    let p_infeasible = -(p_max_deliverable + 100.0);

    let i_a = current_for_terminal_power_a(voc, r, p_infeasible);
    assert_eq!(
        i_a.to_bits(),
        (-voc / (2.0 * r)).to_bits(),
        "infeasible discharge must saturate at -voc/(2R) bit-exactly"
    );
}

/// (6) Voc(SoC) table interpolation and validation.
#[test]
fn voc_table_interpolation_and_validation() {
    let table = VocSocTable::new(vec![(0.0, 24.0), (0.5, 27.0), (1.0, 28.8)])
        .expect("three-point table should build");

    // Node hits bit-exact.
    assert_eq!(table.voc_v_at(0.0).to_bits(), 24.0f64.to_bits());
    assert_eq!(table.voc_v_at(0.5).to_bits(), 27.0f64.to_bits());
    assert_eq!(table.voc_v_at(1.0).to_bits(), 28.8f64.to_bits());

    // Midpoint of the first segment vs hand-computed linear form, 1e-15.
    let s = 0.25;
    let expected = 24.0 + (27.0 - 24.0) * (s - 0.0) / (0.5 - 0.0);
    assert!(
        (table.voc_v_at(s) - expected).abs() <= 1e-15,
        "midpoint interpolation: got {}, expected {expected}",
        table.voc_v_at(s)
    );

    // Out-of-range queries clamp to endpoint values.
    assert_eq!(table.voc_v_at(-0.5).to_bits(), 24.0f64.to_bits());
    assert_eq!(table.voc_v_at(1.5).to_bits(), 28.8f64.to_bits());

    // Rejections: each Err is LeibnizError::Validation naming the field.
    let reject = |points: Vec<(f64, f64)>, needle: &str, what: &str| {
        let err = VocSocTable::new(points).expect_err(what);
        match err {
            LeibnizError::Validation(msg) => assert!(
                msg.contains(needle),
                "{what}: message {msg:?} must name {needle:?}"
            ),
            other => panic!("{what}: expected Validation error, got {other:?}"),
        }
    };
    reject(vec![(0.0, 24.0)], "points", "fewer than 2 points");
    reject(
        vec![(0.0, 24.0), (0.5, 25.0), (0.5, 26.0), (1.0, 27.0)],
        "strictly increasing",
        "non-increasing soc",
    );
    reject(vec![(0.1, 24.0), (1.0, 28.0)], "0.0", "first soc not 0");
    reject(vec![(0.0, 24.0), (0.9, 28.0)], "1.0", "last soc not 1");
    reject(
        vec![(0.0, 24.0), (0.5, 23.0), (1.0, 28.0)],
        "non-decreasing",
        "strictly decreasing voc pair",
    );
    reject(
        vec![(0.0, f64::NAN), (1.0, 28.0)],
        "voc_v",
        "non-finite voc",
    );
    reject(vec![(0.0, 0.0), (1.0, 28.0)], "voc_v", "non-positive voc");

    // A flat (tied) voc segment is ACCEPTED — the constant-voltage
    // idealization.
    VocSocTable::new(vec![(0.0, 24.0), (0.5, 24.0), (1.0, 28.8)])
        .expect("flat voc segment must be accepted");
}

/// (7) Pack scaling matches an equivalent pre-scaled single cell.
#[test]
fn pack_scaling_matches_equivalent_cell() {
    let cell_r = 0.02;
    let cell_capacity_ah = 3.0;
    let cell_points = vec![(0.0, 3.0), (1.0, 4.2)];
    let cell = BatteryCellModel::new(
        VocSocTable::new(cell_points.clone()).expect("cell table builds"),
        cell_r,
        cell_capacity_ah,
        None,
    )
    .expect("cell model builds");
    let series = 4u32;
    let parallel = 3u32;
    let pack = BatteryPackModel::new(cell.clone(), series, parallel).expect("pack builds");

    // Derived quantities.
    assert_eq!(
        pack.voc_v_at(0.5).to_bits(),
        (cell.voc_v_at(0.5) * 4.0).to_bits(),
        "pack voc must be series * cell voc bit-exactly"
    );
    assert_rel(pack.r_int_ohm(), cell_r * 4.0 / 3.0, 1e-15, "pack r_int");
    assert_eq!(
        pack.capacity_ah().to_bits(),
        (cell_capacity_ah * 3.0).to_bits(),
        "pack capacity must be parallel * cell capacity bit-exactly"
    );

    // Equivalent single cell built with pre-scaled table / r / capacity.
    let scaled_points: Vec<(f64, f64)> = cell_points
        .iter()
        .map(|&(s, v)| (s, v * series as f64))
        .collect();
    let equivalent = BatteryCellModel::new(
        VocSocTable::new(scaled_points).expect("scaled table builds"),
        cell_r * series as f64 / parallel as f64,
        cell_capacity_ah * parallel as f64,
        None,
    )
    .expect("equivalent cell builds");

    // Constant-power discharge march: pack vs equivalent cell, 1e-12
    // relative on SoC at every step.
    let p_w = -30.0;
    let dt_s = 60.0;
    let mut soc_pack = 0.9;
    let mut soc_equiv = 0.9;
    for step in 0..50 {
        let i_pack = pack.current_for_terminal_power_a(soc_pack, p_w);
        soc_pack = pack.step_soc(soc_pack, i_pack, dt_s);
        let i_equiv = equivalent.current_for_terminal_power_a(soc_equiv, p_w);
        soc_equiv = equivalent.step_soc(soc_equiv, i_equiv, dt_s);
        assert_rel(
            soc_pack,
            soc_equiv,
            1e-12,
            &format!("pack vs equivalent cell SoC at step {step}"),
        );
    }
    assert!(
        soc_pack < 0.9 && soc_pack > 0.0,
        "march must discharge without hitting the clamp"
    );
}

/// (8) step_soc clamps to the PHYSICAL bounds exactly (assignment
/// clamp), and constructors reject out-of-domain parameters.
#[test]
fn step_soc_clamps_to_physical_bounds() {
    let cell = BatteryCellModel::new(flat_table(28.8), 0.0, 1.0, None).expect("small cell builds");

    // Overcharge march pins SoC at exactly 1.0.
    let mut soc = 0.99;
    for _ in 0..10 {
        soc = cell.step_soc(soc, 20.0, 60.0);
    }
    assert_eq!(soc.to_bits(), 1.0f64.to_bits(), "overcharge pins at 1.0");

    // Overdischarge march pins SoC at exactly 0.0.
    let mut soc = 0.01;
    for _ in 0..10 {
        soc = cell.step_soc(soc, -20.0, 60.0);
    }
    assert_eq!(soc.to_bits(), 0.0f64.to_bits(), "overdischarge pins at 0.0");

    // Same idiom on the pack.
    let pack = BatteryPackModel::new(cell.clone(), 2, 2).expect("pack builds");
    let mut soc = 0.99;
    for _ in 0..10 {
        soc = pack.step_soc(soc, 40.0, 60.0);
    }
    assert_eq!(
        soc.to_bits(),
        1.0f64.to_bits(),
        "pack overcharge pins at 1.0"
    );

    // Constructor rejections.
    let expect_validation = |result: Result<BatteryCellModel, LeibnizError>, what: &str| {
        match result.expect_err(what) {
            LeibnizError::Validation(_) => {}
            other => panic!("{what}: expected Validation error, got {other:?}"),
        }
    };
    expect_validation(
        BatteryCellModel::new(flat_table(28.8), -0.1, 1.0, None),
        "negative r_int_ohm",
    );
    expect_validation(
        BatteryCellModel::new(flat_table(28.8), 0.05, 0.0, None),
        "zero capacity_ah",
    );
    expect_validation(
        BatteryCellModel::new(flat_table(28.8), 0.05, 1.0, Some(0.0)),
        "efficiency 0.0",
    );
    expect_validation(
        BatteryCellModel::new(flat_table(28.8), 0.05, 1.0, Some(1.5)),
        "efficiency 1.5",
    );
    assert!(
        matches!(
            BatteryPackModel::new(cell.clone(), 0, 3),
            Err(LeibnizError::Validation(_))
        ),
        "zero series must be rejected"
    );
    assert!(
        matches!(
            BatteryPackModel::new(cell, 4, 0),
            Err(LeibnizError::Validation(_))
        ),
        "zero parallel must be rejected"
    );
}

/// (9) Determinism: replaying the constant-power discharge march of
/// test (2) gives a to_bits-identical SoC trajectory.
#[test]
fn battery_math_is_bit_deterministic() {
    let march = || {
        let cell = BatteryCellModel::new(flat_table(28.8), 0.08, 10.0, None)
            .expect("cell model should build");
        let mut soc = 0.9f64;
        let mut trajectory = Vec::with_capacity(101);
        trajectory.push(soc.to_bits());
        for _ in 0..100 {
            let i_a = cell.current_for_terminal_power_a(soc, -100.0);
            soc = cell.step_soc(soc, i_a, 36.0);
            trajectory.push(soc.to_bits());
        }
        trajectory
    };

    assert_eq!(
        march(),
        march(),
        "replayed SoC trajectory must be bit-identical"
    );
}
