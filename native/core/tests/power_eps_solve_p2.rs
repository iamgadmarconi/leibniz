//! P2 per-step EPS solve guards — topology dispatch, balance
//! bookkeeping, load shed, and SoC clamps in `power/eps/solve.rs`.
//!
//! Test names are frozen for the P2 VALIDATION_MATRIX rows — do not
//! rename. Fully deterministic: no RNG, no SPICE, no Context.
//!
//! Frozen conventions under test: battery current positive = CHARGING;
//! per-step balance identity (convention 3, 1e-12 relative)
//! `array_p_w = load_p_w + battery_p_w + shunt_p_w + loss_p_w` with
//! discharge as negative charge; shed decided at step START (convention
//! 4) with the AT-OR-BELOW-floor rule.

use native_core::{
    analysis::LeibnizError,
    power,
    power::{
        electrical::{
            ArrayCircuit, BatteryCellModel, BatteryPackModel, SolarArrayModel, SolarCellDatasheet,
            SolarCellModel, VocSocTable,
        },
        eps::{
            EpsModel, EpsStepInput, EpsStepResult, EpsTopology, charge_headroom_power_w,
            taper_factor,
        },
    },
};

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

/// The 7s2p reference battery pack (3.0-3.4 V cells, 0.01 ohm, 5 Ah).
fn reference_battery() -> BatteryPackModel {
    let table =
        VocSocTable::new(vec![(0.0, 3.0), (1.0, 3.4)]).expect("reference voc table should build");
    let cell = BatteryCellModel::new(table, 0.01, 5.0, None).expect("reference cell should build");
    BatteryPackModel::new(cell, 7, 2).expect("reference pack should build")
}

/// All-dyadic flat pack for closed-form oracles: flat 32 V table,
/// zero internal resistance, 4 Ah, unit coulombic efficiency, 1s1p.
fn flat_pack() -> BatteryPackModel {
    let table =
        VocSocTable::new(vec![(0.0, 32.0), (1.0, 32.0)]).expect("flat voc table should build");
    let cell = BatteryCellModel::new(table, 0.0, 4.0, None).expect("flat cell should build");
    BatteryPackModel::new(cell, 1, 1).expect("flat pack should build")
}

/// Frozen convention-3 balance identity, 1e-12 relative.
fn assert_balance(r: &EpsStepResult) {
    let rhs = r.load_p_w + r.battery_p_w + r.shunt_p_w + r.loss_p_w;
    assert!(
        (r.array_p_w - rhs).abs() <= 1e-12 * r.array_p_w.abs().max(1.0),
        "balance identity violated: array_p_w {} vs load {} + battery {} + shunt {} + loss {} \
         = {rhs}",
        r.array_p_w,
        r.load_p_w,
        r.battery_p_w,
        r.shunt_p_w,
        r.loss_p_w
    );
}

/// (1) MILESTONE KEY TEST — the frozen convention-3 balance identity
/// holds on EVERY step result (plan oracle 1e-12 relative) over a
/// deterministic seeded-free nested-loop sweep (NO RNG) of both
/// topologies, irradiance, load, SoC (including the floor exactly and
/// floor + 1e-6), step size, and harness efficiency; shunt and loss
/// are non-negative and the shed flag equals the AT-OR-BELOW-floor
/// step-START rule exactly (every sweep load is below the pack's
/// deliverable power, so the step-6b brownout guard — covered by test
/// (12) — never fires here).
#[test]
fn eps_step_balance_identity_property() {
    let array = reference_array();
    let battery = reference_battery();
    let floor = 0.3;
    let taper_start = 0.8;
    let topologies = [
        EpsTopology::DirectEnergyTransfer,
        EpsTopology::PeakPowerTracking {
            mppt_efficiency: 0.93,
        },
    ];
    let socs = [0.1, floor, floor + 1e-6, 0.5, 0.85, 1.0];

    for &topology in &topologies {
        for &harness_efficiency in &[1.0, 0.92] {
            let model = EpsModel::new(topology, harness_efficiency, taper_start, floor)
                .expect("sweep model should build");
            for &g in &[0.0, 200.0, 800.0, 1361.0] {
                for &load_w in &[0.0, 20.0, 120.0, 400.0] {
                    for &soc in &socs {
                        for &dt_s in &[10.0, 60.0] {
                            let r = model.step(EpsStepInput {
                                array: &array,
                                battery: &battery,
                                g_effective_w_m2: g,
                                array_temperature_k: 301.15,
                                load_w,
                                soc,
                                dt_s,
                            });
                            let what = format!(
                                "topology {topology:?}, harness {harness_efficiency}, g {g}, \
                                 load {load_w}, soc {soc}, dt {dt_s}"
                            );
                            assert_balance(&r);
                            assert!(
                                r.shunt_p_w >= 0.0,
                                "{what}: shunt_p_w {} must be non-negative",
                                r.shunt_p_w
                            );
                            assert!(
                                r.loss_p_w >= 0.0,
                                "{what}: loss_p_w {} must be non-negative",
                                r.loss_p_w
                            );
                            assert_eq!(
                                r.shed,
                                soc <= floor,
                                "{what}: shed must equal the at-or-below-floor rule"
                            );
                        }
                    }
                }
            }
        }
    }
}

/// (2) MILESTONE KEY TEST — PPT output equals MPP times the converter
/// efficiency EXACTLY (plan oracle: bit equality): the step-(5) source
/// solve is one SINGLE multiplication of the MPP power.
#[test]
fn ppt_output_equals_mpp_times_efficiency_exactly() {
    let array = reference_array();
    let battery = reference_battery();
    let model = EpsModel::new(
        EpsTopology::PeakPowerTracking {
            mppt_efficiency: 0.93,
        },
        1.0,
        0.8,
        0.3,
    )
    .expect("ppt model should build");

    for &g in &[400.0, 1361.0] {
        for &t_k in &[260.0, 301.15] {
            let r = model.step(EpsStepInput {
                array: &array,
                battery: &battery,
                g_effective_w_m2: g,
                array_temperature_k: t_k,
                load_w: 25.0,
                soc: 0.5,
                dt_s: 60.0,
            });
            let expected = array.mpp(g, t_k).p_w * 0.93;
            assert_eq!(
                r.array_p_w.to_bits(),
                expected.to_bits(),
                "g {g}, t {t_k}: array_p_w {} must bit-equal mpp * efficiency {expected}",
                r.array_p_w
            );
        }
    }
}

/// (3) DET through the step surface: the reported operating point lies
/// ON the array IV curve (plan oracle 1e-9,
/// `array_p_w = bus_v * current_a(bus_v, g, t)`) for both the
/// sunlit-charge and eclipse-discharge cases.
#[test]
fn det_step_operating_point_on_curve() {
    let array = reference_array();
    let battery = reference_battery();
    let model = EpsModel::new(EpsTopology::DirectEnergyTransfer, 1.0, 0.8, 0.3)
        .expect("det model should build");

    // (g, load): sunlit charge surplus, then eclipse discharge.
    for &(g, load_w) in &[(1361.0, 20.0), (0.0, 60.0)] {
        let r = model.step(EpsStepInput {
            array: &array,
            battery: &battery,
            g_effective_w_m2: g,
            array_temperature_k: 301.15,
            load_w,
            soc: 0.7,
            dt_s: 60.0,
        });
        let curve_p_w = r.bus_v * array.current_a(r.bus_v, g, 301.15);
        assert!(
            (r.array_p_w - curve_p_w).abs() <= 1e-9,
            "g {g}, load {load_w}: array_p_w {} is off the IV curve ({curve_p_w})",
            r.array_p_w
        );
        assert_balance(&r);
    }
}

/// (4) MILESTONE KEY TEST — shed onset epoch matches the closed form on
/// an all-dyadic under-power march (flat 32 V, 0 ohm, 4 Ah pack; PPT at
/// zero irradiance; 32 W load; 450 s steps from SoC 1.0): battery power
/// exactly -32 W, current exactly -1 A, per-step SoC drop exactly
/// 0.03125 (dyadic 450 / (4 * 3600)); with floor 0.5 shed first fires
/// at step index 16 (SoC exactly AT the floor — locks the at-or-below
/// rule), so the onset epoch is exactly `t0 + 16 * 450`. Non-integral
/// variant with floor 0.49: the crossing step clamps `soc_next`
/// bit-exactly to the floor and shed first fires at index
/// 17 = ceil((1 - 0.49) / 0.03125). After onset with zero irradiance
/// the march is stationary: loads zeroed, battery power exactly 0,
/// SoC pinned.
#[test]
fn shed_onset_epoch_matches_closed_form() {
    let array = reference_array();
    let battery = flat_pack();
    let dt = 450.0;
    let t0 = 1000.0;
    let step_at = |model: &EpsModel, soc: f64| -> EpsStepResult {
        model.step(EpsStepInput {
            array: &array,
            battery: &battery,
            g_effective_w_m2: 0.0,
            array_temperature_k: 301.15,
            load_w: 32.0,
            soc,
            dt_s: dt,
        })
    };

    // Integral variant: floor 0.5 is hit EXACTLY after 16 dyadic steps.
    let model = EpsModel::new(
        EpsTopology::PeakPowerTracking {
            mppt_efficiency: 0.9,
        },
        1.0,
        0.9,
        0.5,
    )
    .expect("integral-variant model should build");
    let mut soc = 1.0;
    let mut first_shed: Option<usize> = None;
    for i in 0..20usize {
        let r = step_at(&model, soc);
        if r.shed {
            if first_shed.is_none() {
                first_shed = Some(i);
            }
            // After onset with g = 0 the march is stationary.
            assert_eq!(r.load_p_w.to_bits(), 0.0f64.to_bits(), "shed zeroes loads");
            assert_eq!(
                r.battery_p_w.to_bits(),
                0.0f64.to_bits(),
                "stationary battery power after onset"
            );
            assert_eq!(
                r.soc_next.to_bits(),
                soc.to_bits(),
                "soc pinned after onset"
            );
        } else {
            assert!(i < 16, "shed must be false only for steps 0..16, got {i}");
            // Dyadic discharge arithmetic is exact.
            assert_eq!(r.battery_p_w.to_bits(), (-32.0f64).to_bits());
            assert_eq!(r.battery_i_a.to_bits(), (-1.0f64).to_bits());
            let expected_next = 1.0 - ((i + 1) as f64) * 0.03125;
            assert_eq!(
                r.soc_next.to_bits(),
                expected_next.to_bits(),
                "step {i}: dyadic soc march must be exact"
            );
        }
        soc = r.soc_next;
    }
    let onset = first_shed.expect("shed must fire within the march");
    assert_eq!(onset, 16, "shed must first fire at step index 16");
    // SoC at onset is exactly the floor: the AT-OR-BELOW rule sheds.
    let onset_epoch = t0 + (onset as f64) * dt;
    assert_eq!(
        onset_epoch.to_bits(),
        (t0 + 16.0 * 450.0).to_bits(),
        "shed onset epoch must be exactly t0 + 16 * 450"
    );

    // Non-integral variant: floor 0.49 between dyadic march points.
    let model = EpsModel::new(
        EpsTopology::PeakPowerTracking {
            mppt_efficiency: 0.9,
        },
        1.0,
        0.9,
        0.49,
    )
    .expect("non-integral-variant model should build");
    let mut soc = 1.0;
    let mut first_shed: Option<usize> = None;
    for i in 0..20usize {
        let r = step_at(&model, soc);
        if r.shed && first_shed.is_none() {
            first_shed = Some(i);
        }
        if i == 16 {
            // The crossing step clamps soc_next bit-exactly to the floor.
            assert!(!r.shed, "step 16 starts above the 0.49 floor");
            assert_eq!(
                r.soc_next.to_bits(),
                0.49f64.to_bits(),
                "crossing step must clamp soc_next bit-exactly to the floor"
            );
        }
        soc = r.soc_next;
    }
    let onset = first_shed.expect("shed must fire within the march");
    let closed_form = ((1.0_f64 - 0.49) / 0.03125).ceil() as usize;
    assert_eq!(closed_form, 17, "closed form: ceil(0.51 / 0.03125) = 17");
    assert_eq!(
        onset, closed_form,
        "shed onset index must match the closed form"
    );
}

/// (5) Shed zeroes the loads but still allows charging: at SoC exactly
/// the floor under full sun with a 50 W demand, shed is true, served
/// load and harness loss are exactly zero, the battery power is
/// strictly positive (recovery), the next SoC is strictly above the
/// floor, and the balance identity holds.
#[test]
fn shed_zeroes_loads_but_allows_charging() {
    let array = reference_array();
    let battery = reference_battery();
    let floor = 0.3;
    let model = EpsModel::new(
        EpsTopology::PeakPowerTracking {
            mppt_efficiency: 0.93,
        },
        0.92,
        0.8,
        floor,
    )
    .expect("model should build");

    let r = model.step(EpsStepInput {
        array: &array,
        battery: &battery,
        g_effective_w_m2: 1361.0,
        array_temperature_k: 301.15,
        load_w: 50.0,
        soc: floor,
        dt_s: 60.0,
    });
    assert!(r.shed, "soc exactly at the floor must shed (at-or-below)");
    assert_eq!(r.load_p_w.to_bits(), 0.0f64.to_bits());
    assert_eq!(r.loss_p_w.to_bits(), 0.0f64.to_bits());
    assert!(
        r.battery_p_w > 0.0,
        "shed step under full sun must still charge, got {}",
        r.battery_p_w
    );
    assert!(
        r.soc_next > floor,
        "charging while shed must recover above the floor, got {}",
        r.soc_next
    );
    assert_balance(&r);
}

/// (6) `soc_next` clamps to the floor and to 1.0: a discharge step
/// crossing the floor returns `soc_next` bit-equal to the floor; a
/// large charge step near full SoC is capped by the charge headroom
/// (the cap binds) and returns `soc_next` at most 1.0, within 1e-12 of
/// 1.0.
#[test]
fn soc_next_clamps_to_floor_and_one() {
    let array = reference_array();
    let battery = flat_pack();

    // Discharge crossing the floor: from SoC 0.5 one dyadic 0.03125
    // drop would land at 0.46875, below the 0.49 floor — the EPS clamp
    // lifts it bit-exactly onto the floor.
    let model = EpsModel::new(
        EpsTopology::PeakPowerTracking {
            mppt_efficiency: 0.9,
        },
        1.0,
        0.9,
        0.49,
    )
    .expect("floor-clamp model should build");
    let r = model.step(EpsStepInput {
        array: &array,
        battery: &battery,
        g_effective_w_m2: 0.0,
        array_temperature_k: 301.15,
        load_w: 32.0,
        soc: 0.5,
        dt_s: 450.0,
    });
    assert!(!r.shed, "start SoC 0.5 is above the 0.49 floor");
    assert_eq!(
        r.soc_next.to_bits(),
        0.49f64.to_bits(),
        "floor-crossing discharge must clamp soc_next bit-exactly to the floor"
    );

    // Large charge near full SoC: the headroom cap binds and the step
    // lands within 1e-12 of exactly 1.0 (never above).
    let model = EpsModel::new(
        EpsTopology::PeakPowerTracking {
            mppt_efficiency: 0.9,
        },
        1.0,
        0.8,
        0.3,
    )
    .expect("headroom-cap model should build");
    let soc = 0.999;
    let dt_s = 3600.0;
    let r = model.step(EpsStepInput {
        array: &array,
        battery: &battery,
        g_effective_w_m2: 1361.0,
        array_temperature_k: 301.15,
        load_w: 0.0,
        soc,
        dt_s,
    });
    let p_cap = charge_headroom_power_w(&battery, soc, dt_s);
    let p_taper = r.array_p_w * taper_factor(soc, 0.8);
    assert!(
        p_cap < p_taper,
        "test setup: the headroom cap ({p_cap} W) must bind below the taper power ({p_taper} W)"
    );
    assert_eq!(
        r.battery_p_w.to_bits(),
        p_cap.to_bits(),
        "the bound charge power must be exactly the headroom cap"
    );
    assert!(
        r.soc_next <= 1.0,
        "soc_next {} must not exceed 1",
        r.soc_next
    );
    assert!(
        (1.0 - r.soc_next).abs() <= 1e-12,
        "the binding cap must land soc_next within 1e-12 of 1.0, got {}",
        r.soc_next
    );
    assert_balance(&r);
}

/// (7) Taper-band monotonicity through the step surface: marching SoC
/// upward through (0.8, 1.0) under constant sunlit conditions, the
/// per-step battery charge power is non-increasing, the shunt power is
/// non-decreasing, and SoC never exceeds 1.0.
#[test]
fn taper_band_charge_power_monotonic_through_step_surface() {
    let array = reference_array();
    let battery = reference_battery();
    let model = EpsModel::new(
        EpsTopology::PeakPowerTracking {
            mppt_efficiency: 0.93,
        },
        1.0,
        0.8,
        0.3,
    )
    .expect("taper-band model should build");

    let mut soc = 0.8;
    let mut prev_battery_p_w = f64::INFINITY;
    let mut prev_shunt_p_w = -1.0;
    for i in 0..200usize {
        let r = model.step(EpsStepInput {
            array: &array,
            battery: &battery,
            g_effective_w_m2: 1361.0,
            array_temperature_k: 301.15,
            load_w: 0.0,
            soc,
            dt_s: 60.0,
        });
        assert!(
            r.battery_p_w <= prev_battery_p_w,
            "step {i}: battery charge power must be non-increasing in the taper band \
             ({} then {})",
            prev_battery_p_w,
            r.battery_p_w
        );
        assert!(
            r.shunt_p_w >= prev_shunt_p_w,
            "step {i}: shunt power must be non-decreasing in the taper band ({} then {})",
            prev_shunt_p_w,
            r.shunt_p_w
        );
        assert!(
            r.soc_next <= 1.0,
            "step {i}: SoC must never exceed 1.0, got {}",
            r.soc_next
        );
        assert_balance(&r);
        prev_battery_p_w = r.battery_p_w;
        prev_shunt_p_w = r.shunt_p_w;
        soc = r.soc_next;
    }
}

/// The P1 reference cell in a 12s x 100p high-power array (~1.26 kW):
/// strong enough to drive the DET seed chain into the step-(g2)
/// array-Voc overshoot regime against a stiff pack.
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
/// (pack Voc 28 V at every SoC, pack resistance 0.2 ohm, maximum
/// deliverable discharge power 28^2 / (4 * 0.2) = 980 W).
fn stiff_flat_pack() -> BatteryPackModel {
    let table =
        VocSocTable::new(vec![(0.0, 3.5), (1.0, 3.5)]).expect("flat voc table should build");
    let cell =
        BatteryCellModel::new(table, 0.025, 5.0, None).expect("stiff flat cell should build");
    BatteryPackModel::new(cell, 8, 1).expect("stiff flat pack should build")
}

/// (12) Step-(6b) discharge-feasibility brownout guard: a load whose
/// discharge demand exceeds the pack's maximum deliverable terminal
/// power `voc^2 / (4 r)` must be SHED — never booked as served — and
/// the reported (bus_v, battery_i_a, battery_p_w) triple must stay
/// mutually consistent. Covers: both topologies in eclipse on the
/// reference 7s2p pack (max ~3765 W vs a 4000 W demand), the stiff
/// flat 28 V / 0.2 ohm pack (max 980 W vs 1200 W), a sunlit DET
/// brownout (the source re-solve books the unloaded array as CHARGE),
/// and — the control — a heavy but feasible discharge that is served
/// with a consistent triple.
#[test]
fn infeasible_discharge_sheds_load_and_keeps_telemetry_consistent() {
    let array = reference_array();
    let floor = 0.3;
    let topologies = [
        EpsTopology::DirectEnergyTransfer,
        EpsTopology::PeakPowerTracking {
            mppt_efficiency: 0.93,
        },
    ];

    // (a) Eclipse, demand past the maximum deliverable power: shed.
    for (battery, load_w) in [(reference_battery(), 4000.0), (stiff_flat_pack(), 1200.0)] {
        let soc = 0.7;
        let voc = battery.voc_v_at(soc);
        let r = battery.r_int_ohm();
        let p_max_deliverable = voc * voc / (4.0 * r);
        assert!(
            load_w > p_max_deliverable,
            "test setup: the load {load_w} must exceed the maximum deliverable \
             {p_max_deliverable}"
        );
        for &topology in &topologies {
            let model =
                EpsModel::new(topology, 1.0, 0.8, floor).expect("brownout model should build");
            let r_step = model.step(EpsStepInput {
                array: &array,
                battery: &battery,
                g_effective_w_m2: 0.0,
                array_temperature_k: 301.15,
                load_w,
                soc,
                dt_s: 60.0,
            });
            let what = format!("topology {topology:?}, load {load_w}");
            assert!(r_step.shed, "{what}: infeasible discharge must shed");
            assert_eq!(
                r_step.load_p_w.to_bits(),
                0.0f64.to_bits(),
                "{what}: no fictitious load service may be booked"
            );
            assert_eq!(r_step.loss_p_w.to_bits(), 0.0f64.to_bits(), "{what}");
            assert_eq!(r_step.array_p_w.to_bits(), 0.0f64.to_bits(), "{what}");
            assert_eq!(
                r_step.battery_p_w.to_bits(),
                0.0f64.to_bits(),
                "{what}: eclipse brownout books zero battery power"
            );
            assert_eq!(r_step.battery_i_a.to_bits(), 0.0f64.to_bits(), "{what}");
            assert_eq!(
                r_step.bus_v.to_bits(),
                voc.to_bits(),
                "{what}: idle bus must sit at the pack Voc"
            );
            // Consistent triple: bus_v * battery_i_a == battery_p_w.
            assert_eq!(
                (r_step.bus_v * r_step.battery_i_a).to_bits(),
                r_step.battery_p_w.to_bits(),
                "{what}: the (bus_v, battery_i_a, battery_p_w) triple must be consistent"
            );
            assert_eq!(
                r_step.soc_next.to_bits(),
                soc.to_bits(),
                "{what}: zero current must pin the SoC"
            );
            assert_balance(&r_step);
        }
    }

    // (b) Sunlit DET brownout: the tiny reference array cannot carry a
    // 4000 W load and the pack cannot bridge the gap — the load sheds
    // and the source re-solve books the UNLOADED array point as
    // charge (never a saturated fictitious discharge).
    let battery = reference_battery();
    let model = EpsModel::new(EpsTopology::DirectEnergyTransfer, 1.0, 0.8, floor)
        .expect("sunlit brownout model should build");
    let r_step = model.step(EpsStepInput {
        array: &array,
        battery: &battery,
        g_effective_w_m2: 1361.0,
        array_temperature_k: 301.15,
        load_w: 4000.0,
        soc: 0.7,
        dt_s: 60.0,
    });
    assert!(r_step.shed, "sunlit brownout must shed");
    assert_eq!(r_step.load_p_w.to_bits(), 0.0f64.to_bits());
    assert!(
        r_step.array_p_w > 0.0,
        "the unloaded array must still produce, got {}",
        r_step.array_p_w
    );
    assert!(
        r_step.battery_p_w > 0.0,
        "the array surplus must CHARGE the battery while shed, got {}",
        r_step.battery_p_w
    );
    assert!(r_step.battery_i_a > 0.0);
    assert!(r_step.soc_next > 0.7, "brownout in sun must recover SoC");
    assert_balance(&r_step);

    // (c) Control: a heavy but FEASIBLE discharge (3000 W < ~3765 W)
    // is served in full with a mutually consistent telemetry triple.
    let model = EpsModel::new(
        EpsTopology::PeakPowerTracking {
            mppt_efficiency: 0.93,
        },
        1.0,
        0.8,
        floor,
    )
    .expect("feasible-discharge model should build");
    let r_step = model.step(EpsStepInput {
        array: &array,
        battery: &battery,
        g_effective_w_m2: 0.0,
        array_temperature_k: 301.15,
        load_w: 3000.0,
        soc: 0.7,
        dt_s: 60.0,
    });
    assert!(!r_step.shed, "a feasible discharge must not shed");
    assert_eq!(r_step.load_p_w.to_bits(), 3000.0f64.to_bits());
    assert_eq!(r_step.battery_p_w.to_bits(), (-3000.0f64).to_bits());
    assert!(
        r_step.battery_i_a < 0.0,
        "discharge current must be negative"
    );
    // The exact quadratic keeps v * i equal to the booked power.
    assert!(
        (r_step.bus_v * r_step.battery_i_a - r_step.battery_p_w).abs()
            <= 1e-9 * r_step.battery_p_w.abs(),
        "feasible triple must reconstruct the booked power: {} * {} vs {}",
        r_step.bus_v,
        r_step.battery_i_a,
        r_step.battery_p_w
    );
    assert!(r_step.soc_next < 0.7, "a served discharge must drain SoC");
    assert_balance(&r_step);
}

/// (13) Step-(g2) overshoot regime through the step surface: a strong
/// array against a stiff pack in full sun (the DET seed chain
/// overshoots the array Voc) must book a CHARGING step that serves the
/// load — never the zero-array / battery-discharge / SoC-drain lock-in
/// of the unguarded one-iteration solve.
#[test]
fn det_step_seed_overshoot_charges_in_full_sun() {
    let array = strong_reference_array();
    let battery = stiff_flat_pack();
    let soc = 0.5;
    let model = EpsModel::new(EpsTopology::DirectEnergyTransfer, 1.0, 0.9, 0.3)
        .expect("overshoot step model should build");
    let r_step = model.step(EpsStepInput {
        array: &array,
        battery: &battery,
        g_effective_w_m2: 1361.0,
        array_temperature_k: 301.15,
        load_w: 50.0,
        soc,
        dt_s: 60.0,
    });
    assert!(!r_step.shed, "full sun with a 50 W load must not shed");
    assert_eq!(
        r_step.load_p_w.to_bits(),
        50.0f64.to_bits(),
        "the load must be served"
    );
    assert!(
        r_step.array_p_w > 50.0,
        "the array must carry the load with surplus, got {}",
        r_step.array_p_w
    );
    assert!(
        r_step.battery_p_w > 0.0,
        "full sun must CHARGE the battery, got {} W",
        r_step.battery_p_w
    );
    assert!(r_step.battery_i_a > 0.0);
    assert!(
        r_step.soc_next > soc,
        "SoC must rise in full sun, got {}",
        r_step.soc_next
    );
    assert!(
        r_step.bus_v > battery.voc_v_at(soc) && r_step.bus_v < array.voc_v_at(301.15),
        "bus_v {} must lie strictly between the pack Voc and the array Voc",
        r_step.bus_v
    );
    assert_balance(&r_step);
}

/// (8) Constructor validation: out-of-domain harness efficiency, taper
/// start, SoC floor, and MPPT efficiency are each rejected with a
/// `LeibnizError::Validation` message naming the field; the closed
/// boundary values all construct and echo through the getters.
#[test]
fn eps_model_validation_rejects_out_of_domain() {
    let det = EpsTopology::DirectEnergyTransfer;
    let expect_validation =
        |result: Result<EpsModel, LeibnizError>, field: &str, what: &str| match result {
            Err(LeibnizError::Validation(message)) => assert!(
                message.contains(field),
                "{what}: validation message {message:?} must name {field:?}"
            ),
            other => panic!("{what}: expected a validation error, got {other:?}"),
        };

    for bad in [0.0, 1.5, f64::NAN] {
        expect_validation(
            EpsModel::new(det, bad, 0.5, 0.2),
            "eps harness_efficiency",
            &format!("harness_efficiency {bad}"),
        );
    }
    for bad in [1.0, -0.1, f64::NAN] {
        expect_validation(
            EpsModel::new(det, 0.95, bad, 0.2),
            "eps soc_taper_start",
            &format!("soc_taper_start {bad}"),
        );
    }
    for bad in [1.0, -0.2, f64::NAN] {
        expect_validation(
            EpsModel::new(det, 0.95, 0.5, bad),
            "eps soc_floor",
            &format!("soc_floor {bad}"),
        );
    }
    for bad in [0.0, 2.0, f64::NAN] {
        expect_validation(
            EpsModel::new(
                EpsTopology::PeakPowerTracking {
                    mppt_efficiency: bad,
                },
                0.95,
                0.5,
                0.2,
            ),
            "eps mppt_efficiency",
            &format!("mppt_efficiency {bad}"),
        );
    }

    // Closed boundary values construct and echo through the getters.
    let topology = EpsTopology::PeakPowerTracking {
        mppt_efficiency: 1.0,
    };
    let model = EpsModel::new(topology, 1.0, 0.0, 0.0).expect("boundary values should construct");
    assert_eq!(model.topology(), topology);
    assert_eq!(model.harness_efficiency().to_bits(), 1.0f64.to_bits());
    assert_eq!(model.soc_taper_start().to_bits(), 0.0f64.to_bits());
    assert_eq!(model.soc_floor().to_bits(), 0.0f64.to_bits());
}

/// (9) Fail-soft on non-finite inputs: a NaN load, NaN SoC, NaN dt, or
/// negative dt never panics and never leaks NaN into any result field;
/// a NaN or negative dt keeps `soc_next` bit-equal to the (clamped)
/// start SoC.
#[test]
fn eps_step_fail_soft_nonfinite_inputs() {
    let array = reference_array();
    let battery = reference_battery();
    let assert_all_finite = |r: &EpsStepResult, what: &str| {
        for (value, field) in [
            (r.array_p_w, "array_p_w"),
            (r.load_p_w, "load_p_w"),
            (r.battery_p_w, "battery_p_w"),
            (r.shunt_p_w, "shunt_p_w"),
            (r.loss_p_w, "loss_p_w"),
            (r.bus_v, "bus_v"),
            (r.battery_i_a, "battery_i_a"),
            (r.soc_next, "soc_next"),
        ] {
            assert!(value.is_finite(), "{what}: {field} {value} must be finite");
        }
    };

    for topology in [
        EpsTopology::DirectEnergyTransfer,
        EpsTopology::PeakPowerTracking {
            mppt_efficiency: 0.93,
        },
    ] {
        let model = EpsModel::new(topology, 0.92, 0.8, 0.3).expect("fail-soft model should build");
        let nominal = EpsStepInput {
            array: &array,
            battery: &battery,
            g_effective_w_m2: 1361.0,
            array_temperature_k: 301.15,
            load_w: 50.0,
            soc: 0.7,
            dt_s: 60.0,
        };

        // NaN load: treated as no demand, everything stays finite.
        let r = model.step(EpsStepInput {
            load_w: f64::NAN,
            ..nominal
        });
        assert_all_finite(&r, "NaN load_w");
        assert_eq!(r.load_p_w.to_bits(), 0.0f64.to_bits());

        // NaN SoC: clamps to 0.0 at step start, everything stays finite.
        let r = model.step(EpsStepInput {
            soc: f64::NAN,
            ..nominal
        });
        assert_all_finite(&r, "NaN soc");

        // NaN dt: no NaN anywhere; soc_next bit-equals the clamped
        // start SoC.
        let r = model.step(EpsStepInput {
            dt_s: f64::NAN,
            ..nominal
        });
        assert_all_finite(&r, "NaN dt_s");
        assert_eq!(
            r.soc_next.to_bits(),
            0.7f64.to_bits(),
            "NaN dt must keep the start SoC"
        );

        // Negative dt: same guard.
        let r = model.step(EpsStepInput {
            dt_s: -60.0,
            ..nominal
        });
        assert_all_finite(&r, "negative dt_s");
        assert_eq!(
            r.soc_next.to_bits(),
            0.7f64.to_bits(),
            "negative dt must keep the start SoC"
        );
    }
}

/// (10) Bit determinism: replaying a 200-step eclipse-cycle square-wave
/// march (irradiance alternating 0 and 1361 W/m^2 every 25 steps) twice
/// yields bit-identical results in every f64 field (to_bits tolerance
/// 0) and identical shed flags — the frozen no-RNG replay invariant.
#[test]
fn eps_step_is_bit_deterministic() {
    let array = reference_array();
    let battery = reference_battery();
    let model = EpsModel::new(EpsTopology::DirectEnergyTransfer, 0.92, 0.8, 0.3)
        .expect("determinism model should build");

    let march = || -> Vec<([u64; 8], bool)> {
        let mut soc = 0.9;
        let mut samples = Vec::with_capacity(200);
        for i in 0..200usize {
            let g = if (i / 25) % 2 == 0 { 0.0 } else { 1361.0 };
            let r = model.step(EpsStepInput {
                array: &array,
                battery: &battery,
                g_effective_w_m2: g,
                array_temperature_k: 301.15,
                load_w: 30.0,
                soc,
                dt_s: 60.0,
            });
            samples.push((
                [
                    r.array_p_w.to_bits(),
                    r.load_p_w.to_bits(),
                    r.battery_p_w.to_bits(),
                    r.shunt_p_w.to_bits(),
                    r.loss_p_w.to_bits(),
                    r.bus_v.to_bits(),
                    r.battery_i_a.to_bits(),
                    r.soc_next.to_bits(),
                ],
                r.shed,
            ));
            soc = r.soc_next;
        }
        samples
    };

    assert_eq!(march(), march(), "replay must be bit-identical");
}

/// (11) Re-export reachability (the `c7_reexports_reachable` idiom):
/// identity fn-pointer coercions prove the `power::` root, the
/// `power::eps::` module, and the deep `power::eps::solve` /
/// `power::eps::taper` / `power::eps::det` homes all name the SAME
/// types, and the P2 free functions are callable at the `power::` root.
#[test]
fn eps_p2_reexports_reachable() {
    // EpsTopology is one type across all three homes.
    let _: fn(power::EpsTopology) -> power::eps::EpsTopology = |x| x;
    let _: fn(power::eps::EpsTopology) -> power::eps::solve::EpsTopology = |x| x;
    // EpsModel.
    let _: fn(power::EpsModel) -> power::eps::EpsModel = |x| x;
    let _: fn(power::eps::EpsModel) -> power::eps::solve::EpsModel = |x| x;
    // EpsStepInput.
    let _: fn(power::EpsStepInput<'static>) -> power::eps::EpsStepInput<'static> = |x| x;
    let _: fn(power::eps::EpsStepInput<'static>) -> power::eps::solve::EpsStepInput<'static> =
        |x| x;
    // EpsStepResult.
    let _: fn(power::EpsStepResult) -> power::eps::EpsStepResult = |x| x;
    let _: fn(power::eps::EpsStepResult) -> power::eps::solve::EpsStepResult = |x| x;
    // ChargeSplit.
    let _: fn(power::ChargeSplit) -> power::eps::ChargeSplit = |x| x;
    let _: fn(power::eps::ChargeSplit) -> power::eps::taper::ChargeSplit = |x| x;
    // DetOperatingPoint.
    let _: fn(power::DetOperatingPoint) -> power::eps::DetOperatingPoint = |x| x;
    let _: fn(power::eps::DetOperatingPoint) -> power::eps::det::DetOperatingPoint = |x| x;

    // The P2 free functions are callable at the power:: root.
    let battery = reference_battery();
    let array = reference_array();
    assert_eq!(power::taper_factor(0.5, 0.8).to_bits(), 1.0f64.to_bits());
    let split = power::apply_charge(10.0, &battery, 0.5, 60.0, 0.8);
    assert_eq!(
        (split.battery_p_w + split.shunt_p_w).to_bits(),
        10.0f64.to_bits()
    );
    let op = power::det_operating_point(&array, &battery, 0.5, 1361.0, 301.15, 20.0);
    assert!(op.bus_v.is_finite());
}
