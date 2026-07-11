//! P6 pure-tier march guards — `energy_balance_march` and
//! `electrical_march` in `power/simulation/march.rs`.
//!
//! Test names are frozen for the P6 VALIDATION_MATRIX rows — do not
//! rename. Fully deterministic: no RNG, no SPICE, no Context.
//!
//! Frozen conventions under test: the EnergyBalance tier is the exact
//! bit-frozen C7 math (`battery_step_wh`, assignment clamp onto
//! `[floor_wh, capacity_wh]`); SoC in [0, 1] over FULL capacity
//! (`battery_wh = soc * capacity_wh`); battery current positive =
//! CHARGING; per-step balance identity (1e-12 relative)
//! `array_p_w = load_p_w + battery_p_w + shunt_p_w + loss_p_w` with
//! discharge as negative charge; every decision at step START (ZOH);
//! bit-identical replay.

use native_core::{
    analysis::LeibnizError,
    mission::power::{
        ArrayCircuitSpec, BatteryCellSpec, BatteryPackSpec, BatterySpec, EpsTopology, SolarCellSpec,
    },
    power::{
        SECONDS_PER_HOUR, battery_step_wh,
        electrical::{BatteryPackModel, FlatPlateThermalModel, SolarArrayModel},
        eps::EpsModel,
        simulation::{
            ElectricalMarchInput, EnergyMarchInput, electrical_march, energy_balance_march,
        },
    },
};

/// The P1 reference cell datasheet temperature, K.
const T_REF_K: f64 = 301.15;
/// The reference-cell datasheet irradiance (fully lit), W/m^2.
const G_REF_W_M2: f64 = 1361.0;

/// Energy-tier battery fixture: `BatterySpec::new(capacity_wh, dod,
/// eta_c, eta_d)`.
fn battery(capacity_wh: f64, dod: f64, eta_c: f64, eta_d: f64) -> BatterySpec {
    BatterySpec::new(capacity_wh, dod, eta_c, eta_d).expect("battery spec should build")
}

/// The P1 reference cell in a `cells_per_string` x `strings` array via
/// the P3 single-home lowering.
fn reference_array(cells_per_string: u32, strings: u32) -> SolarArrayModel {
    let cell = SolarCellSpec::new(
        2.69, 0.462, 2.39, 0.446, G_REF_W_M2, T_REF_K, 3.2e-4, -6.2e-3,
    )
    .expect("reference cell spec should build");
    let circuit =
        ArrayCircuitSpec::new(cells_per_string, strings).expect("circuit spec should build");
    SolarArrayModel::from_specs(&cell, &circuit).expect("array model should lower")
}

/// Flat-voc lossless pack for closed-form oracles (ties in the voc
/// table are explicitly legal): constant `v0_v` per cell, zero internal
/// resistance, unit coulombic efficiency, via the P3 lowering.
fn flat_pack(v0_v: f64, capacity_ah: f64, series: u32, parallel: u32) -> BatteryPackModel {
    let cell = BatteryCellSpec::new(vec![(0.0, v0_v), (1.0, v0_v)], 0.0, capacity_ah, None)
        .expect("flat cell spec should build");
    let pack = BatteryPackSpec::new(series, parallel).expect("pack spec should build");
    BatteryPackModel::from_spec(&cell, &pack).expect("pack model should lower")
}

/// Sloped-voc resistive pack for the non-trivial DET balance fixture.
fn sloped_pack() -> BatteryPackModel {
    let cell = BatteryCellSpec::new(vec![(0.0, 3.0), (1.0, 4.2)], 0.05, 3.0, None)
        .expect("sloped cell spec should build");
    let pack = BatteryPackSpec::new(6, 1).expect("pack spec should build");
    BatteryPackModel::from_spec(&cell, &pack).expect("pack model should lower")
}

/// Ideal PPT EPS (mppt 1.0, harness 1.0) with the given SoC window.
fn ideal_ppt_eps(soc_taper_start: f64, soc_floor: f64) -> EpsModel {
    EpsModel::new(
        EpsTopology::PeakPowerTracking {
            mppt_efficiency: 1.0,
        },
        1.0,
        soc_taper_start,
        soc_floor,
    )
    .expect("eps model should build")
}

/// (1) Net-zero balance: array equals load at every sample, so the
/// battery state and SoC stay bit-equal to the initial state
/// (`battery_step_wh` of a net 0.0 adds exactly 0.0).
#[test]
fn energy_march_net_zero_soc_constant() {
    let b = battery(100.0, 0.5, 0.9, 0.8);
    let series = [0.0, 10.0, 250.0, 3.5, 137.25, 1.0e4, 0.375, 99.9];
    let out = energy_balance_march(EnergyMarchInput {
        battery: &b,
        initial_battery_wh: 80.0,
        array_p_w: &series,
        load_w: &series,
        step_s: 60.0,
    })
    .expect("net-zero march should run");
    assert_eq!(out.battery_wh.len(), series.len());
    assert_eq!(out.soc.len(), series.len());
    for i in 0..series.len() {
        assert_eq!(
            out.battery_wh[i].to_bits(),
            80.0_f64.to_bits(),
            "battery_wh[{i}] must stay bit-equal to the initial state"
        );
        assert_eq!(
            out.soc[i].to_bits(),
            0.8_f64.to_bits(),
            "soc[{i}] must stay bit-equal to the initial SoC"
        );
    }
}

/// (2) Rectangular eclipse, piecewise-linear closed form: constant
/// P_sun while lit, 0.0 in a rectangular eclipse block, constant load
/// below P_sun. Slopes are the exact `battery_delta_wh` branches —
/// sunlit `(P_sun - L) * step / 3600 * eta_c` per step, eclipse
/// `-(L * step / 3600 / eta_d)` per step. Battery sized so no clamp
/// engages; battery_wh and soc asserted at every segment breakpoint
/// within 1e-9 relative (soc also 1e-9 absolute).
#[test]
fn energy_march_rectangular_eclipse_piecewise_linear_breakpoints() {
    let eta_c = 0.9;
    let eta_d = 0.8;
    let capacity_wh = 500.0;
    let b = battery(capacity_wh, 0.8, eta_c, eta_d);
    let p_sun = 300.0;
    let load = 100.0;
    let step_s = 60.0;
    let n = 30;
    // Lit [0, 10), eclipse [10, 20), lit [20, 30).
    let array_p_w: Vec<f64> = (0..n)
        .map(|i| if (10..20).contains(&i) { 0.0 } else { p_sun })
        .collect();
    let load_w = vec![load; n];
    let initial_wh = 300.0;

    let out = energy_balance_march(EnergyMarchInput {
        battery: &b,
        initial_battery_wh: initial_wh,
        array_p_w: &array_p_w,
        load_w: &load_w,
        step_s,
    })
    .expect("eclipse march should run");

    // Exact battery_delta_wh branch closed forms (power/energy.rs).
    let charge_slope_wh = (p_sun - load) * step_s / SECONDS_PER_HOUR * eta_c;
    let discharge_slope_wh = -(load * step_s / SECONDS_PER_HOUR / eta_d);

    // Segment breakpoints: march start, eclipse entry, eclipse exit,
    // and the final sample.
    let expected = [
        (0_usize, initial_wh),
        (10, initial_wh + 10.0 * charge_slope_wh),
        (
            20,
            initial_wh + 10.0 * charge_slope_wh + 10.0 * discharge_slope_wh,
        ),
        (
            29,
            initial_wh + 19.0 * charge_slope_wh + 10.0 * discharge_slope_wh,
        ),
    ];
    // The fixture must not clamp anywhere.
    let floor_wh = b.floor_wh();
    for &wh in &out.battery_wh {
        assert!(
            wh > floor_wh && wh < capacity_wh,
            "fixture must stay strictly inside the clamp bounds, got {wh}"
        );
    }
    for (index, expected_wh) in expected {
        let got_wh = out.battery_wh[index];
        assert!(
            (got_wh - expected_wh).abs() <= 1e-9 * expected_wh.abs(),
            "battery_wh[{index}]: got {got_wh}, expected {expected_wh}"
        );
        let expected_soc = expected_wh / capacity_wh;
        let got_soc = out.soc[index];
        assert!(
            (got_soc - expected_soc).abs() <= 1e-9 * expected_soc.abs(),
            "soc[{index}] relative: got {got_soc}, expected {expected_soc}"
        );
        assert!(
            (got_soc - expected_soc).abs() <= 1e-9,
            "soc[{index}] absolute: got {got_soc}, expected {expected_soc}"
        );
    }
}

/// (3) Replay vs a test-local manual loop calling the bit-frozen
/// `power::battery_step_wh` directly: to_bits equal at every sample —
/// the march adds NO arithmetic beyond the per-sample SoC division
/// (also replayed here as the plain division).
#[test]
fn energy_march_replay_matches_manual_battery_step_wh_loop_bit_identical() {
    let b = battery(100.0, 0.5, 0.9, 0.8);
    let array_p_w = [0.0, 50.0, 400.0, 0.0, 1.0e5, 0.0, 30.0];
    let load_w = [120.0, 20.0, 10.0, 500.0, 0.0, 60.0, 30.0];
    let step_s = 45.5;
    let initial_wh = 75.0;

    let out = energy_balance_march(EnergyMarchInput {
        battery: &b,
        initial_battery_wh: initial_wh,
        array_p_w: &array_p_w,
        load_w: &load_w,
        step_s,
    })
    .expect("replay march should run");

    // Test-local manual loop over the bit-frozen C7 single home.
    let mut manual_wh = vec![initial_wh];
    for i in 0..array_p_w.len() - 1 {
        manual_wh.push(battery_step_wh(
            &b,
            manual_wh[i],
            array_p_w[i] - load_w[i],
            step_s,
        ));
    }
    assert_eq!(out.battery_wh.len(), manual_wh.len());
    for i in 0..manual_wh.len() {
        assert_eq!(
            out.battery_wh[i].to_bits(),
            manual_wh[i].to_bits(),
            "battery_wh[{i}] must bit-match the manual battery_step_wh loop"
        );
        assert_eq!(
            out.soc[i].to_bits(),
            (manual_wh[i] / b.capacity_wh()).to_bits(),
            "soc[{i}] must bit-match the plain division"
        );
    }
}

/// (4) Clamp landing: an oversized charge pins battery_wh exactly at
/// capacity_wh, then an oversized discharge pins it exactly at
/// floor_wh — the assignment clamp lands bit-exactly on the bound.
#[test]
fn energy_march_clamps_at_capacity_and_floor() {
    let b = battery(100.0, 0.5, 0.9, 0.8);
    let capacity_wh = b.capacity_wh();
    let floor_wh = b.floor_wh();
    let array_p_w = [1.0e6, 1.0e6, 0.0, 0.0, 0.0, 0.0];
    let load_w = [0.0, 0.0, 1.0e6, 1.0e6, 1.0e6, 1.0e6];
    let out = energy_balance_march(EnergyMarchInput {
        battery: &b,
        initial_battery_wh: 80.0,
        array_p_w: &array_p_w,
        load_w: &load_w,
        step_s: 60.0,
    })
    .expect("clamp march should run");

    // Oversized charge: pinned exactly at capacity.
    assert_eq!(out.battery_wh[1], capacity_wh);
    assert_eq!(out.battery_wh[2], capacity_wh);
    assert_eq!(out.soc[1], 1.0);
    // Oversized discharge: pinned exactly at the DoD floor.
    assert_eq!(out.battery_wh[3], floor_wh);
    assert_eq!(out.battery_wh[4], floor_wh);
    assert_eq!(out.battery_wh[5], floor_wh);
    assert_eq!(out.soc[5], floor_wh / capacity_wh);
}

/// (5) Electrical tier vs hand-integrated closed form: ideal PPT
/// (mppt 1.0, harness 1.0), flat voc table, zero internal resistance,
/// no thermal model (array held at t_ref). With the P1 quadratic at
/// r = 0 reducing to `i = p / voc`, the per-step SoC slopes are
/// charging `(P_mpp - load) / V0 * step / (capacity_ah * 3600)` and
/// eclipse `-load / V0 * step / (capacity_ah * 3600)`; soc asserted at
/// every segment breakpoint within 1e-6 relative. Also the frozen sign
/// convention: battery_i_a positive while charging, negative while
/// discharging.
#[test]
fn electrical_march_rectangular_eclipse_vs_hand_integrated() {
    let array = reference_array(10, 20);
    let v0_pack = 28.8; // 3.6 V/cell x 8s
    let capacity_ah_pack = 4.0; // 2 Ah/cell x 2p
    let pack = flat_pack(3.6, 2.0, 8, 2);
    let eps = ideal_ppt_eps(0.9, 0.2);
    let load = 50.0;
    let step_s = 60.0;
    let n = 30;
    // Lit [0, 10), eclipse [10, 20), lit [20, 30).
    let g: Vec<f64> = (0..n)
        .map(|i| {
            if (10..20).contains(&i) {
                0.0
            } else {
                G_REF_W_M2
            }
        })
        .collect();
    let load_w = vec![load; n];
    let initial_soc = 0.5;

    let out = electrical_march(ElectricalMarchInput {
        array: &array,
        battery: &pack,
        eps: &eps,
        thermal: None,
        t_ref_k: T_REF_K,
        g_effective_w_m2: &g,
        load_w: &load_w,
        initial_soc,
        step_s,
        degradation: None,
    })
    .expect("electrical eclipse march should run");

    // Hand closed form. P_mpp is constant while lit (constant G and
    // temperature); the ideal tracker delivers it in full.
    let p_mpp = array.mpp(G_REF_W_M2, T_REF_K).p_w;
    assert!(p_mpp > load, "fixture must charge while lit, P_mpp {p_mpp}");
    let dsoc_charge = (p_mpp - load) / v0_pack * step_s / (capacity_ah_pack * SECONDS_PER_HOUR);
    let dsoc_discharge = -load / v0_pack * step_s / (capacity_ah_pack * SECONDS_PER_HOUR);

    let expected = [
        (0_usize, initial_soc),
        (10, initial_soc + 10.0 * dsoc_charge),
        (20, initial_soc + 10.0 * dsoc_charge + 10.0 * dsoc_discharge),
        (29, initial_soc + 19.0 * dsoc_charge + 10.0 * dsoc_discharge),
    ];
    for (index, expected_soc) in expected {
        let got = out.soc[index];
        assert!(
            (got - expected_soc).abs() <= 1e-6 * expected_soc.abs(),
            "soc[{index}]: got {got}, expected {expected_soc}"
        );
    }
    // The fixture must never touch the taper window, the floor, or a
    // clamp (the closed form assumes none of them engage).
    for (i, &s) in out.soc.iter().enumerate() {
        assert!(
            s > 0.2 && s < 0.9,
            "soc[{i}] = {s} must stay inside (floor, taper_start)"
        );
        assert!(!out.shed[i], "no sample may shed in this fixture");
    }
    // Frozen sign convention 3: positive = CHARGING while lit,
    // negative while discharging in eclipse.
    for i in 0..n {
        if (10..20).contains(&i) {
            assert!(
                out.battery_i_a[i] < 0.0,
                "battery_i_a[{i}] must be negative (discharging) in eclipse"
            );
        } else {
            assert!(
                out.battery_i_a[i] > 0.0,
                "battery_i_a[{i}] must be positive (charging) while lit"
            );
        }
    }
}

/// (6) MILESTONE KEY TEST — the frozen balance identity on a
/// non-trivial config (DET topology, harness losses, taper engaged, an
/// eclipse block): per every sample
/// `array_p_w[i] = load_p_w[i] + battery_p_w[i] + shunt_p_w[i] +
/// loss_p_w[i]` within 1e-12 relative (denominator
/// `max(1.0, |array_p_w[i]|)`), and the five channel SUMS over the run
/// satisfy the same identity within 1e-12 relative.
#[test]
fn electrical_march_balance_identity_per_step_and_summed() {
    let array = reference_array(10, 5);
    let pack = sloped_pack();
    let eps = EpsModel::new(EpsTopology::DirectEnergyTransfer, 0.95, 0.5, 0.2)
        .expect("DET eps model should build");
    let n = 24;
    // Lit [0, 8), eclipse [8, 16), lit [16, 24).
    let g: Vec<f64> = (0..n)
        .map(|i| {
            if (8..16).contains(&i) {
                0.0
            } else {
                G_REF_W_M2
            }
        })
        .collect();
    let load_w = vec![10.0; n];

    let out = electrical_march(ElectricalMarchInput {
        array: &array,
        battery: &pack,
        eps: &eps,
        thermal: None,
        t_ref_k: T_REF_K,
        g_effective_w_m2: &g,
        load_w: &load_w,
        initial_soc: 0.6,
        step_s: 120.0,
        degradation: None,
    })
    .expect("DET balance march should run");

    // The fixture must be non-trivial: the taper sheds surplus to the
    // shunt while charging above taper_start, harness losses book on
    // served loads, and the eclipse discharges.
    assert!(
        out.shunt_p_w[0] > 0.0,
        "taper must engage on the first lit sample (soc 0.6 > taper_start 0.5)"
    );
    assert!(
        out.loss_p_w[0] > 0.0,
        "harness losses must book on served loads"
    );
    assert!(
        out.battery_p_w[8] < 0.0,
        "the eclipse block must discharge the battery"
    );

    let mut sums = [0.0_f64; 5];
    for i in 0..n {
        let rhs = out.load_p_w[i] + out.battery_p_w[i] + out.shunt_p_w[i] + out.loss_p_w[i];
        assert!(
            (out.array_p_w[i] - rhs).abs() <= 1e-12 * f64::max(1.0, out.array_p_w[i].abs()),
            "balance identity violated at sample {i}: array {} vs load {} + battery {} + \
             shunt {} + loss {} = {rhs}",
            out.array_p_w[i],
            out.load_p_w[i],
            out.battery_p_w[i],
            out.shunt_p_w[i],
            out.loss_p_w[i]
        );
        sums[0] += out.array_p_w[i];
        sums[1] += out.load_p_w[i];
        sums[2] += out.battery_p_w[i];
        sums[3] += out.shunt_p_w[i];
        sums[4] += out.loss_p_w[i];
    }
    let rhs_sum = sums[1] + sums[2] + sums[3] + sums[4];
    assert!(
        (sums[0] - rhs_sum).abs() <= 1e-12 * f64::max(1.0, sums[0].abs()),
        "summed balance identity violated: array sum {} vs rhs sum {rhs_sum}",
        sums[0]
    );
}

/// (7) Thermal series exactness: with a `FlatPlateThermalModel`,
/// `array_temp_k[0]` equals `equilibrium_temperature_k(g[0])` exactly
/// (to_bits) and every subsequent sample equals a test-local
/// `step_temperature_k` replay to_bits; under constant flux the
/// temperature converges toward the equilibrium monotonically.
#[test]
fn electrical_march_thermal_series_exact() {
    let thermal =
        FlatPlateThermalModel::new(0.9, 1.7, 3.0, 8000.0).expect("thermal model should build");
    let array = reference_array(10, 20);
    let pack = flat_pack(3.6, 2.0, 8, 2);
    let eps = ideal_ppt_eps(0.95, 0.1);
    let n = 20;
    let step_s = 60.0;
    // Cold start (equilibrium at a dim first sample), then constant
    // full sun: the plate heats monotonically toward hot equilibrium.
    let g: Vec<f64> = (0..n)
        .map(|i| if i == 0 { 200.0 } else { G_REF_W_M2 })
        .collect();
    let load_w = vec![0.0; n];

    let out = electrical_march(ElectricalMarchInput {
        array: &array,
        battery: &pack,
        eps: &eps,
        thermal: Some(&thermal),
        t_ref_k: T_REF_K,
        g_effective_w_m2: &g,
        load_w: &load_w,
        initial_soc: 0.5,
        step_s,
        degradation: None,
    })
    .expect("thermal march should run");

    // Frozen initial condition: radiative equilibrium at g[0], bit-exact.
    assert_eq!(
        out.array_temp_k[0].to_bits(),
        thermal.equilibrium_temperature_k(g[0]).to_bits(),
        "array_temp_k[0] must be the equilibrium at the first sample's flux"
    );
    // Test-local exact replay of the P1 exponential ZOH update.
    for i in 0..n - 1 {
        let expected = thermal.step_temperature_k(out.array_temp_k[i], g[i], step_s);
        assert_eq!(
            out.array_temp_k[i + 1].to_bits(),
            expected.to_bits(),
            "array_temp_k[{}] must bit-match the step_temperature_k replay",
            i + 1
        );
    }
    // Constant-flux segment: monotone convergence toward the hot
    // equilibrium, never overshooting it.
    let t_eq_hot = thermal.equilibrium_temperature_k(G_REF_W_M2);
    for i in 1..n - 1 {
        assert!(
            out.array_temp_k[i + 1] > out.array_temp_k[i],
            "heating must be strictly monotone at sample {i}"
        );
        assert!(
            out.array_temp_k[i + 1] < t_eq_hot,
            "temperature must never overshoot the equilibrium {t_eq_hot}"
        );
        let gap_before = t_eq_hot - out.array_temp_k[i];
        let gap_after = t_eq_hot - out.array_temp_k[i + 1];
        assert!(
            gap_after < gap_before,
            "the equilibrium gap must shrink every step (sample {i})"
        );
    }
}

/// (8) Shed onset epoch, grid-quantized closed form: zero sun,
/// constant load, initial SoC above the floor. With the flat lossless
/// pack the per-step discharge is a constant
/// `-load / V0 * step / (capacity_ah * 3600)`; the first step index k
/// with step-START soc at or below soc_floor (the P2 step-3 rule) is
/// hand-computed, and shed[i] must be false strictly below k and true
/// from k on, with soc pinned exactly at the floor after clamping.
#[test]
fn electrical_march_shed_onset_epoch_closed_form() {
    let array = reference_array(10, 20);
    let v0_pack = 28.8;
    let capacity_ah_pack = 4.0;
    let pack = flat_pack(3.6, 2.0, 8, 2);
    let soc_floor = 0.19;
    let eps = ideal_ppt_eps(0.9, soc_floor);
    let n = 40;
    let step_s = 360.0;
    let load = 28.8; // exactly 1 A of discharge at 28.8 V
    let g = vec![0.0; n];
    let load_w = vec![load; n];
    let initial_soc = 0.9;

    let out = electrical_march(ElectricalMarchInput {
        array: &array,
        battery: &pack,
        eps: &eps,
        thermal: None,
        t_ref_k: T_REF_K,
        g_effective_w_m2: &g,
        load_w: &load_w,
        initial_soc,
        step_s,
        degradation: None,
    })
    .expect("shed-onset march should run");

    // Hand-computed onset: replay the constant discharge slope (r = 0:
    // i = -load / voc; discharge is untaxed) with the P2 floor clamp,
    // and find the first step whose START soc is at or below the floor.
    let dsoc = -load / v0_pack * step_s / (capacity_ah_pack * SECONDS_PER_HOUR);
    let mut s = initial_soc;
    let mut onset = None;
    for i in 0..n {
        if s <= soc_floor {
            onset = Some(i);
            break;
        }
        s = (s + dsoc).max(soc_floor);
    }
    let k = onset.expect("the fixture must reach the floor within the grid");
    assert!(k > 0 && k < n - 1, "onset {k} must be interior to the grid");

    for i in 0..n {
        assert_eq!(
            out.shed[i],
            i >= k,
            "shed[{i}] must be {} (onset k = {k})",
            i >= k
        );
    }
    // Pinned exactly at the floor after clamping (assignment clamp
    // lands exactly on the bound), and shed steps serve no load.
    for i in k..n {
        assert_eq!(
            out.soc[i], soc_floor,
            "soc[{i}] must pin exactly at the floor"
        );
        assert_eq!(out.load_p_w[i], 0.0, "shed sample {i} must serve no load");
    }
    assert!(
        out.soc[k - 1] > soc_floor,
        "the step before onset must start above the floor"
    );
}

/// (9) Final-sample convention: a run of n and a run of n+1 samples on
/// the same prefix series are bit-identical over the first n-1 samples
/// of every channel, and the n-sample run's final sample carries a
/// real solve (non-zero array power under sun) — evaluated, with its
/// soc_next discarded.
#[test]
fn electrical_march_final_sample_step_evaluated() {
    let thermal =
        FlatPlateThermalModel::new(0.9, 1.7, 3.0, 8000.0).expect("thermal model should build");
    let array = reference_array(10, 20);
    let pack = flat_pack(3.6, 2.0, 8, 2);
    let eps = ideal_ppt_eps(0.9, 0.1);
    let n = 6;
    let g = vec![G_REF_W_M2; n + 1];
    let load_w = vec![20.0; n + 1];

    let run = |samples: usize| {
        electrical_march(ElectricalMarchInput {
            array: &array,
            battery: &pack,
            eps: &eps,
            thermal: Some(&thermal),
            t_ref_k: T_REF_K,
            g_effective_w_m2: &g[..samples],
            load_w: &load_w[..samples],
            initial_soc: 0.5,
            step_s: 60.0,
            degradation: None,
        })
        .expect("final-sample march should run")
    };
    let short = run(n);
    let long = run(n + 1);

    let f64_channels = |out: &native_core::power::simulation::ElectricalMarchOutput| {
        [
            out.soc.clone(),
            out.battery_v.clone(),
            out.battery_i_a.clone(),
            out.bus_v.clone(),
            out.array_p_w.clone(),
            out.load_p_w.clone(),
            out.shunt_p_w.clone(),
            out.loss_p_w.clone(),
            out.battery_p_w.clone(),
            out.array_temp_k.clone(),
        ]
    };
    let short_channels = f64_channels(&short);
    let long_channels = f64_channels(&long);
    for (channel, (short_ch, long_ch)) in short_channels.iter().zip(&long_channels).enumerate() {
        assert_eq!(short_ch.len(), n, "channel {channel} must carry n samples");
        for i in 0..n - 1 {
            assert_eq!(
                short_ch[i].to_bits(),
                long_ch[i].to_bits(),
                "channel {channel} sample {i} must be prefix-bit-identical"
            );
        }
    }
    for i in 0..n - 1 {
        assert_eq!(
            short.shed[i], long.shed[i],
            "shed[{i}] must be prefix-identical"
        );
    }
    // The final sample of the short run is a REAL step-START solve.
    assert!(
        short.array_p_w[n - 1] > 0.0,
        "the final sample must carry a real solve (non-zero array power under sun)"
    );
    // And it bit-matches the same sample of the longer run (same
    // step-START state, same inputs).
    assert_eq!(
        short.array_p_w[n - 1].to_bits(),
        long.array_p_w[n - 1].to_bits()
    );
    assert_eq!(short.soc[n - 1].to_bits(), long.soc[n - 1].to_bits());
}

/// (10) Determinism: both tiers, two identical calls, every output
/// channel to_bits equal (no RNG anywhere in the power march).
#[test]
fn march_determinism_bit_identical() {
    // Energy tier.
    let b = battery(123.456, 0.7, 0.9, 0.8);
    let array_p_w = [0.0, 55.5, 431.25, 0.0, 12.0, 999.0];
    let load_w = [60.0, 20.0, 10.0, 250.0, 12.0, 0.0];
    let energy_run = || {
        energy_balance_march(EnergyMarchInput {
            battery: &b,
            initial_battery_wh: 60.0,
            array_p_w: &array_p_w,
            load_w: &load_w,
            step_s: 42.5,
        })
        .expect("energy determinism march should run")
    };
    let first = energy_run();
    let second = energy_run();
    for i in 0..array_p_w.len() {
        assert_eq!(
            first.battery_wh[i].to_bits(),
            second.battery_wh[i].to_bits()
        );
        assert_eq!(first.soc[i].to_bits(), second.soc[i].to_bits());
    }

    // Electrical tier (DET, thermal, taper, eclipse — every code path).
    let thermal =
        FlatPlateThermalModel::new(0.9, 1.7, 3.0, 8000.0).expect("thermal model should build");
    let array = reference_array(10, 5);
    let pack = sloped_pack();
    let eps = EpsModel::new(EpsTopology::DirectEnergyTransfer, 0.95, 0.5, 0.2)
        .expect("DET eps model should build");
    let g = [G_REF_W_M2, 800.0, 0.0, 0.0, 1200.0, G_REF_W_M2];
    let loads = [10.0, 0.0, 35.0, 10.0, 5.0, 60.0];
    let electrical_run = || {
        electrical_march(ElectricalMarchInput {
            array: &array,
            battery: &pack,
            eps: &eps,
            thermal: Some(&thermal),
            t_ref_k: T_REF_K,
            g_effective_w_m2: &g,
            load_w: &loads,
            initial_soc: 0.6,
            step_s: 120.0,
            degradation: None,
        })
        .expect("electrical determinism march should run")
    };
    let first = electrical_run();
    let second = electrical_run();
    assert_eq!(first, second, "PartialEq over all channels");
    for i in 0..g.len() {
        assert_eq!(first.soc[i].to_bits(), second.soc[i].to_bits());
        assert_eq!(first.battery_v[i].to_bits(), second.battery_v[i].to_bits());
        assert_eq!(
            first.battery_i_a[i].to_bits(),
            second.battery_i_a[i].to_bits()
        );
        assert_eq!(first.bus_v[i].to_bits(), second.bus_v[i].to_bits());
        assert_eq!(first.array_p_w[i].to_bits(), second.array_p_w[i].to_bits());
        assert_eq!(first.load_p_w[i].to_bits(), second.load_p_w[i].to_bits());
        assert_eq!(first.shunt_p_w[i].to_bits(), second.shunt_p_w[i].to_bits());
        assert_eq!(first.loss_p_w[i].to_bits(), second.loss_p_w[i].to_bits());
        assert_eq!(
            first.battery_p_w[i].to_bits(),
            second.battery_p_w[i].to_bits()
        );
        assert_eq!(
            first.array_temp_k[i].to_bits(),
            second.array_temp_k[i].to_bits()
        );
        assert_eq!(first.shed[i], second.shed[i]);
    }
}

/// (11) Loud validation naming the offending field: length mismatch,
/// NaN entry, negative load, step_s 0.0 / NaN, initial_soc 1.5.
#[test]
fn march_rejects_bad_inputs() {
    let b = battery(100.0, 0.5, 0.9, 0.8);
    let array = reference_array(10, 20);
    let pack = flat_pack(3.6, 2.0, 8, 2);
    let eps = ideal_ppt_eps(0.9, 0.2);

    let assert_validation_naming = |result: Result<(), LeibnizError>, field: &str, what: &str| {
        let err = result.expect_err(&format!("{what} must be rejected"));
        assert!(
            matches!(err, LeibnizError::Validation(_)),
            "{what}: expected a validation error, got {err:?}"
        );
        let message = err.to_string();
        assert!(
            message.contains(field),
            "{what}: error must name `{field}`, got: {message}"
        );
    };

    let energy = |array_p_w: &[f64], load_w: &[f64], initial_wh: f64, step_s: f64| {
        energy_balance_march(EnergyMarchInput {
            battery: &b,
            initial_battery_wh: initial_wh,
            array_p_w,
            load_w,
            step_s,
        })
        .map(|_| ())
    };
    // Length mismatch.
    assert_validation_naming(
        energy(&[1.0, 2.0, 3.0], &[1.0, 2.0], 80.0, 60.0),
        "load_w",
        "energy length mismatch",
    );
    // Empty series.
    assert_validation_naming(
        energy(&[], &[], 80.0, 60.0),
        "array_p_w",
        "energy empty series",
    );
    // NaN entry.
    assert_validation_naming(
        energy(&[1.0, f64::NAN], &[1.0, 1.0], 80.0, 60.0),
        "array_p_w",
        "energy NaN array entry",
    );
    // Negative load.
    assert_validation_naming(
        energy(&[1.0, 1.0], &[1.0, -1.0], 80.0, 60.0),
        "load_w",
        "energy negative load",
    );
    // step_s 0.0 and NaN.
    assert_validation_naming(
        energy(&[1.0], &[1.0], 80.0, 0.0),
        "step_s",
        "energy zero step",
    );
    assert_validation_naming(
        energy(&[1.0], &[1.0], 80.0, f64::NAN),
        "step_s",
        "energy NaN step",
    );
    // initial_battery_wh outside [floor_wh, capacity_wh].
    assert_validation_naming(
        energy(&[1.0], &[1.0], 10.0, 60.0),
        "initial_battery_wh",
        "energy initial below the floor",
    );
    assert_validation_naming(
        energy(&[1.0], &[1.0], 150.0, 60.0),
        "initial_battery_wh",
        "energy initial above capacity",
    );

    let electrical = |g: &[f64], load_w: &[f64], initial_soc: f64, step_s: f64, t_ref_k: f64| {
        electrical_march(ElectricalMarchInput {
            array: &array,
            battery: &pack,
            eps: &eps,
            thermal: None,
            t_ref_k,
            g_effective_w_m2: g,
            load_w,
            initial_soc,
            step_s,
            degradation: None,
        })
        .map(|_| ())
    };
    // Length mismatch.
    assert_validation_naming(
        electrical(&[100.0], &[1.0, 2.0], 0.5, 60.0, T_REF_K),
        "g_effective_w_m2",
        "electrical length mismatch",
    );
    // NaN entry.
    assert_validation_naming(
        electrical(&[f64::NAN, 100.0], &[1.0, 1.0], 0.5, 60.0, T_REF_K),
        "g_effective_w_m2",
        "electrical NaN irradiance entry",
    );
    // Negative load.
    assert_validation_naming(
        electrical(&[100.0, 100.0], &[1.0, -3.0], 0.5, 60.0, T_REF_K),
        "load_w",
        "electrical negative load",
    );
    // step_s 0.0 and NaN.
    assert_validation_naming(
        electrical(&[100.0], &[1.0], 0.5, 0.0, T_REF_K),
        "step_s",
        "electrical zero step",
    );
    assert_validation_naming(
        electrical(&[100.0], &[1.0], 0.5, f64::NAN, T_REF_K),
        "step_s",
        "electrical NaN step",
    );
    // initial_soc 1.5 (and NaN).
    assert_validation_naming(
        electrical(&[100.0], &[1.0], 1.5, 60.0, T_REF_K),
        "initial_soc",
        "electrical out-of-range initial_soc",
    );
    assert_validation_naming(
        electrical(&[100.0], &[1.0], f64::NAN, 60.0, T_REF_K),
        "initial_soc",
        "electrical NaN initial_soc",
    );
    // t_ref_k non-positive.
    assert_validation_naming(
        electrical(&[100.0], &[1.0], 0.5, 60.0, 0.0),
        "t_ref_k",
        "electrical zero t_ref_k",
    );
}
