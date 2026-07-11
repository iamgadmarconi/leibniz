//! P9 degradation march tests (owner: package p9-march): the
//! Electrical-tier per-step degradation evolution —
//! `BatteryPackModel::capacity_factor` folding, `DegradationMarchInput`
//! threading through `electrical_march`, the three P9 output channels,
//! and the degradation-absent bit-identity regression. The
//! EnergyBalance tier and `energy_balance_march` are BIT-FROZEN and
//! untouched by P9.
//!
//! Test names are frozen for the P9 VALIDATION_MATRIX rows — do not
//! rename. Fully deterministic: no RNG, no SPICE, no Context.
//!
//! Frozen conventions under test: SoC in [0, 1] over FULL capacity;
//! battery current positive = CHARGING; per-step balance identity
//! (1e-12 relative)
//! `array_p_w = load_p_w + battery_p_w + shunt_p_w + loss_p_w`;
//! every degradation factor evaluated at step START (frozen convention
//! 4); grid time by the frozen PRODUCT rule
//! `t_i = grid_start_et_s + i * step_s`; FEC accumulation
//! `sum |delta soc| / 2` bit-mirroring `fec_from_soc_series`;
//! `degradation: None` bit-identical to the pre-P9 march.

use native_core::{
    analysis::LeibnizError,
    mission::power::{
        ArrayCircuitSpec, ArrayDegradationSpec, BatteryCellSpec, BatteryDegradationSpec,
        BatteryPackSpec, DegradationSpec, EpsTopology, SolarCellSpec,
    },
    power::{
        SECONDS_PER_HOUR, SECONDS_PER_JULIAN_YEAR, charge_headroom_current_a,
        degradation::{DegradationModels, fec_from_soc_series, years_since},
        electrical::{BatteryPackModel, FlatPlateThermalModel, SolarArrayModel},
        eps::EpsModel,
        simulation::{
            DegradationMarchInput, ElectricalMarchInput, ElectricalMarchOutput, electrical_march,
        },
    },
};

/// The P1 reference cell datasheet temperature, K.
const T_REF_K: f64 = 301.15;
/// The reference-cell datasheet irradiance (fully lit), W/m^2.
const G_REF_W_M2: f64 = 1361.0;

/// The P1 reference cell in a `cells_per_string` x `strings` array via
/// the P3 single-home lowering (the P1 reference solar datasheet
/// fixture).
fn reference_array(cells_per_string: u32, strings: u32) -> SolarArrayModel {
    let cell = SolarCellSpec::new(
        2.69, 0.462, 2.39, 0.446, G_REF_W_M2, T_REF_K, 3.2e-4, -6.2e-3,
    )
    .expect("reference cell spec should build");
    let circuit =
        ArrayCircuitSpec::new(cells_per_string, strings).expect("circuit spec should build");
    SolarArrayModel::from_specs(&cell, &circuit).expect("array model should lower")
}

/// Flat-voc lossless pack (two-point flat voc table — the
/// constant-voltage idealization, ties explicitly legal) so the closed
/// forms are exact: constant `v0_v` per cell, zero internal resistance,
/// unit coulombic efficiency.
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

/// Ideal PPT EPS (mppt 1.0, harness 1.0) with the given SoC window —
/// PPT for linear array-power scaling (MPP power scales linearly by
/// the current-axis equivalence).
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

/// Lower a degradation spec into the P9 factor models.
fn degradation_models(
    mission_start_et_s: f64,
    array: Option<ArrayDegradationSpec>,
    battery: Option<BatteryDegradationSpec>,
) -> DegradationModels {
    let spec = DegradationSpec::new(mission_start_et_s, array, battery)
        .expect("degradation spec should build");
    DegradationModels::from_spec(&spec).expect("degradation models should lower")
}

/// Rectangular sun/eclipse profile: alternating `block` samples lit at
/// `G_REF_W_M2` and `block` samples eclipsed, `n` samples total.
fn rectangular_g(n: usize, block: usize) -> Vec<f64> {
    (0..n)
        .map(|i| if (i / block) % 2 == 0 { G_REF_W_M2 } else { 0.0 })
        .collect()
}

/// (1) Pack factor unit block: the default factor is exactly 1.0 and
/// bit-inert (capacity_ah / delta_soc / terminal voltage bit-identical
/// to hand-computed pre-P9 values); `with_capacity_factor` validates
/// its window (rejections name `capacity_factor`); a factor of 0.5
/// halves capacity_ah and doubles delta_soc within 1e-15 relative; and
/// charging at exactly `charge_headroom_current_a` still lands
/// `step_soc` at exactly 1.0 under fade (headroom consistency —
/// coulomb counting and the P2 charge cap both read capacity through
/// `capacity_ah()`).
#[test]
fn pack_capacity_factor_unit_block() {
    // Default factor: exactly 1.0, bit-inert on every pack quantity.
    let pack = flat_pack(3.6, 2.0, 8, 2);
    assert_eq!(pack.capacity_factor().to_bits(), 1.0_f64.to_bits());
    // Hand-computed pre-P9 pack capacity: cell capacity * parallel.
    let pre_p9_capacity_ah = 2.0 * 2.0_f64;
    assert_eq!(
        pack.capacity_ah().to_bits(),
        pre_p9_capacity_ah.to_bits(),
        "default-factor capacity_ah must bit-match the pre-P9 value"
    );
    // Hand-computed pre-P9 delta_soc (discharge branch, untaxed):
    // i * dt / (capacity_ah * 3600).
    let i_a = -1.25;
    let dt_s = 60.0;
    let pre_p9_dsoc = i_a * dt_s / (pre_p9_capacity_ah * SECONDS_PER_HOUR);
    assert_eq!(pack.delta_soc(i_a, dt_s).to_bits(), pre_p9_dsoc.to_bits());
    // Charge branch (unit coulombic efficiency): eta * i * dt / (C * 3600).
    let pre_p9_dsoc_charge = (1.0 * 0.5) * dt_s / (pre_p9_capacity_ah * SECONDS_PER_HOUR);
    assert_eq!(
        pack.delta_soc(0.5, dt_s).to_bits(),
        pre_p9_dsoc_charge.to_bits()
    );
    // Terminal voltage on the resistive pack: hand-computed
    // voc-interpolation * series + (cell r * series / parallel) * i.
    let resistive = sloped_pack();
    let soc = 0.5;
    let cell_voc = 3.0 + (4.2 - 3.0) * (soc - 0.0) / (1.0 - 0.0);
    let pre_p9_v = cell_voc * 6.0 + (0.05 * 6.0 / 1.0) * i_a;
    assert_eq!(
        resistive.terminal_voltage_v(soc, i_a).to_bits(),
        pre_p9_v.to_bits(),
        "default-factor terminal voltage must bit-match the pre-P9 value"
    );

    // Validation window: rejects 0.0, negative, NaN, above 1.0 with a
    // message naming capacity_factor; accepts exactly 1.0 and tiny
    // strictly positive values.
    for bad in [0.0, -0.5, f64::NAN, 1.0 + 1e-9, f64::INFINITY] {
        let err = flat_pack(3.6, 2.0, 8, 2)
            .with_capacity_factor(bad)
            .expect_err(&format!("factor {bad} must be rejected"));
        assert!(
            matches!(err, LeibnizError::Validation(_)),
            "factor {bad}: expected a validation error, got {err:?}"
        );
        let message = err.to_string();
        assert!(
            message.contains("capacity_factor"),
            "factor {bad}: error must name capacity_factor, got: {message}"
        );
    }
    for good in [1.0, 1e-300, 1e-9] {
        let faded = flat_pack(3.6, 2.0, 8, 2)
            .with_capacity_factor(good)
            .expect("legal factor must be accepted");
        assert_eq!(faded.capacity_factor().to_bits(), good.to_bits());
    }

    // Factor 0.5: capacity halves, delta_soc doubles (1e-15 relative).
    let faded = flat_pack(3.6, 2.0, 8, 2)
        .with_capacity_factor(0.5)
        .expect("factor 0.5 must be accepted");
    let expected_capacity = pre_p9_capacity_ah * 0.5;
    assert!(
        (faded.capacity_ah() - expected_capacity).abs() <= 1e-15 * expected_capacity.abs(),
        "faded capacity_ah {} must halve to {expected_capacity}",
        faded.capacity_ah()
    );
    let expected_dsoc = 2.0 * pre_p9_dsoc;
    assert!(
        (faded.delta_soc(i_a, dt_s) - expected_dsoc).abs() <= 1e-15 * expected_dsoc.abs(),
        "faded delta_soc {} must double to {expected_dsoc}",
        faded.delta_soc(i_a, dt_s)
    );

    // Headroom consistency under fade: charging at exactly the P2
    // headroom current for dt lands step_soc at exactly 1.0 (both the
    // coulomb counting and the charge cap read capacity through
    // capacity_ah(), so they stay mutually consistent automatically).
    let start_soc = 0.3;
    let headroom_i_a = charge_headroom_current_a(&faded, start_soc, dt_s);
    let landed = faded.step_soc(start_soc, headroom_i_a, dt_s);
    assert!(
        (landed - 1.0).abs() <= 1e-12,
        "charging at the headroom current must land SoC at 1.0, got {landed}"
    );
}

/// Shared electrical-march fixture runner for the bit-identity /
/// isolation / determinism tests: one synthetic eclipse-cycle input
/// (rectangular g profile, constant load), parameterized by the
/// optional degradation coupling and thermal model.
fn run_eclipse_cycle(
    n: usize,
    thermal: Option<&FlatPlateThermalModel>,
    degradation: Option<DegradationMarchInput<'_>>,
    step_s: f64,
) -> ElectricalMarchOutput {
    let array = reference_array(10, 20);
    let pack = flat_pack(3.6, 2.0, 8, 2);
    let eps = ideal_ppt_eps(0.9, 0.1);
    let g = rectangular_g(n, 5);
    let load_w = vec![100.0; n];
    electrical_march(ElectricalMarchInput {
        array: &array,
        battery: &pack,
        eps: &eps,
        thermal,
        t_ref_k: T_REF_K,
        g_effective_w_m2: &g,
        load_w: &load_w,
        initial_soc: 0.5,
        step_s,
        degradation,
    })
    .expect("eclipse-cycle march should run")
}

/// The eleven pre-P9 (shared) output channels as (name, f64 series)
/// pairs plus the shed flags, for bit-comparisons.
fn shared_f64_channels(out: &ElectricalMarchOutput) -> [(&'static str, &Vec<f64>); 10] {
    [
        ("soc", &out.soc),
        ("battery_v", &out.battery_v),
        ("battery_i_a", &out.battery_i_a),
        ("bus_v", &out.bus_v),
        ("array_p_w", &out.array_p_w),
        ("load_p_w", &out.load_p_w),
        ("shunt_p_w", &out.shunt_p_w),
        ("loss_p_w", &out.loss_p_w),
        ("battery_p_w", &out.battery_p_w),
        ("array_temp_k", &out.array_temp_k),
    ]
}

/// Assert every shared channel of `b` is bit-identical to `a`
/// (to_bits, tolerance 0), including the shed flags.
fn assert_shared_channels_bit_identical(a: &ElectricalMarchOutput, b: &ElectricalMarchOutput) {
    for ((name, channel_a), (_, channel_b)) in
        shared_f64_channels(a).iter().zip(&shared_f64_channels(b))
    {
        assert_eq!(channel_a.len(), channel_b.len(), "{name} length");
        for i in 0..channel_a.len() {
            assert_eq!(
                channel_a[i].to_bits(),
                channel_b[i].to_bits(),
                "{name}[{i}] must be bit-identical"
            );
        }
    }
    assert_eq!(a.shed, b.shed, "shed flags must be identical");
}

/// (2) MILESTONE KEY TEST — zero-degradation bit-identity at march
/// level: the same synthetic eclipse-cycle input run three ways
/// (degradation None; degradation Some with an all-zero-rate spec —
/// array AnnualRate 0.0 and battery rates all 0.0; degradation Some
/// with both model components absent) is bit-identical (to_bits,
/// tolerance 0) on ALL shared output channels, and the two degraded
/// runs carry all-exactly-1.0 factor channels with battery_fec
/// starting at 0.0.
#[test]
fn march_zero_degradation_bit_identity() {
    let n = 200;
    let step_s = 60.0;
    let grid_start_et_s = 0.0;

    let baseline = run_eclipse_cycle(n, None, None, step_s);

    // Zero-rate spec: array AnnualRate 0.0, battery rates all 0.0.
    let zero_models = degradation_models(
        grid_start_et_s,
        Some(ArrayDegradationSpec::AnnualRate { rate_per_year: 0.0 }),
        Some(
            BatteryDegradationSpec::new(0.0, 0.0, None)
                .expect("zero-rate battery degradation spec should build"),
        ),
    );
    let zero_rate = run_eclipse_cycle(
        n,
        None,
        Some(DegradationMarchInput {
            models: &zero_models,
            grid_start_et_s,
        }),
        step_s,
    );

    // Both model components absent (legal: zero degradation).
    let absent_models = degradation_models(grid_start_et_s, None, None);
    let absent = run_eclipse_cycle(
        n,
        None,
        Some(DegradationMarchInput {
            models: &absent_models,
            grid_start_et_s,
        }),
        step_s,
    );

    assert_shared_channels_bit_identical(&baseline, &zero_rate);
    assert_shared_channels_bit_identical(&baseline, &absent);

    // The baseline carries no degradation channels at all.
    assert!(baseline.array_degradation_factor.is_empty());
    assert!(baseline.battery_capacity_factor.is_empty());
    assert!(baseline.battery_fec.is_empty());

    // Both degraded runs carry exactly n entries, all factors exactly
    // 1.0, and battery_fec starting at exactly 0.0.
    for (what, out) in [("zero-rate", &zero_rate), ("absent", &absent)] {
        assert_eq!(out.array_degradation_factor.len(), n, "{what}");
        assert_eq!(out.battery_capacity_factor.len(), n, "{what}");
        assert_eq!(out.battery_fec.len(), n, "{what}");
        for i in 0..n {
            assert_eq!(
                out.array_degradation_factor[i].to_bits(),
                1.0_f64.to_bits(),
                "{what} array_degradation_factor[{i}] must be exactly 1.0"
            );
            assert_eq!(
                out.battery_capacity_factor[i].to_bits(),
                1.0_f64.to_bits(),
                "{what} battery_capacity_factor[{i}] must be exactly 1.0"
            );
        }
        assert_eq!(
            out.battery_fec[0].to_bits(),
            0.0_f64.to_bits(),
            "{what} battery_fec must start at 0.0"
        );
    }
    // The absent-component run books no cycling at all: battery_fec is
    // exactly 0.0 at every sample.
    for (i, &fec) in absent.battery_fec.iter().enumerate() {
        assert_eq!(
            fec.to_bits(),
            0.0_f64.to_bits(),
            "absent-model battery_fec[{i}] must be exactly 0.0"
        );
    }
}

/// (3) MILESTONE KEY TEST — constant-rate closed forms over 10
/// synthetic Julian years (501 samples, well under the sample cap):
/// with array AnnualRate 0.03 and PPT topology under constant sunlit
/// g, `array_degradation_factor[i]` equals `(1 - 0.03)^years_i` within
/// 1e-12 relative (years_i from the frozen product-rule t_i), and
/// `array_p_w[i]` equals `factor_i` times the undegraded run's
/// `array_p_w[i]` within 1e-9 relative (PPT output is MPP power times
/// efficiency, and MPP power scales linearly in g by the current-axis
/// equivalence). Battery calendar closed form: with SoC pinned at 1.0
/// (loads sized so the net is always shunted) fec stays 0 and
/// `battery_capacity_factor` matches `(1 - 0.02)^years_i`.
#[test]
fn march_constant_rate_closed_forms_over_mission_years() {
    let n = 501;
    let step_s = SECONDS_PER_JULIAN_YEAR / 50.0; // 10 Julian years over 500 steps
    let mission_start_et_s = 7.0e8;
    let grid_start_et_s = mission_start_et_s;
    let array_rate = 0.03;
    let calendar_rate = 0.02;

    let array = reference_array(10, 20);
    let pack = flat_pack(3.6, 2.0, 8, 2);
    let eps = ideal_ppt_eps(0.9, 0.1);
    let g = vec![G_REF_W_M2; n];
    // Load well below even the end-of-life array power; SoC starts (and
    // stays) at exactly 1.0, so every step's net is fully shunted (the
    // taper factor at full SoC is exactly 0.0) and fec never moves.
    let load_w = vec![10.0; n];

    let models = degradation_models(
        mission_start_et_s,
        Some(ArrayDegradationSpec::AnnualRate {
            rate_per_year: array_rate,
        }),
        Some(
            BatteryDegradationSpec::new(calendar_rate, 0.5, None)
                .expect("battery degradation spec should build"),
        ),
    );
    let run = |degradation: Option<DegradationMarchInput<'_>>| {
        electrical_march(ElectricalMarchInput {
            array: &array,
            battery: &pack,
            eps: &eps,
            thermal: None,
            t_ref_k: T_REF_K,
            g_effective_w_m2: &g,
            load_w: &load_w,
            initial_soc: 1.0,
            step_s,
            degradation,
        })
        .expect("mission-years march should run")
    };
    let undegraded = run(None);
    let degraded = run(Some(DegradationMarchInput {
        models: &models,
        grid_start_et_s,
    }));

    assert_eq!(degraded.array_degradation_factor.len(), n);
    assert_eq!(degraded.battery_capacity_factor.len(), n);
    assert_eq!(degraded.battery_fec.len(), n);
    // The span must genuinely cover 10 Julian years.
    let final_years = years_since(
        mission_start_et_s,
        grid_start_et_s + (n - 1) as f64 * step_s,
    );
    assert!(
        (final_years - 10.0).abs() <= 1e-9,
        "the grid must span 10 Julian years, got {final_years}"
    );

    for i in 0..n {
        // The frozen PRODUCT rule for grid time, mirrored exactly.
        let t_i = grid_start_et_s + i as f64 * step_s;
        let years_i = years_since(mission_start_et_s, t_i);

        // Array factor closed form.
        let expected_array_factor = (1.0 - array_rate).powf(years_i);
        let got_array_factor = degraded.array_degradation_factor[i];
        assert!(
            (got_array_factor - expected_array_factor).abs()
                <= 1e-12 * expected_array_factor.abs(),
            "array_degradation_factor[{i}]: got {got_array_factor}, \
             expected {expected_array_factor}"
        );

        // Linear array-power scaling under PPT (current-axis
        // equivalence): degraded power = factor * undegraded power.
        let expected_p_w = got_array_factor * undegraded.array_p_w[i];
        let got_p_w = degraded.array_p_w[i];
        assert!(
            (got_p_w - expected_p_w).abs() <= 1e-9 * expected_p_w.abs(),
            "array_p_w[{i}]: got {got_p_w}, expected {expected_p_w}"
        );

        // Battery calendar closed form: SoC pinned at 1.0, fec 0, so
        // the combined factor is the pure calendar term.
        assert_eq!(
            degraded.soc[i].to_bits(),
            1.0_f64.to_bits(),
            "soc[{i}] must stay pinned at exactly 1.0 (all net shunted)"
        );
        assert_eq!(
            degraded.battery_fec[i].to_bits(),
            0.0_f64.to_bits(),
            "battery_fec[{i}] must stay exactly 0.0 (SoC never moves)"
        );
        let expected_battery_factor = (1.0 - calendar_rate).powf(years_i);
        let got_battery_factor = degraded.battery_capacity_factor[i];
        assert!(
            (got_battery_factor - expected_battery_factor).abs()
                <= 1e-12 * expected_battery_factor.abs(),
            "battery_capacity_factor[{i}]: got {got_battery_factor}, \
             expected {expected_battery_factor}"
        );
    }
    // The fade must be non-trivial by end of life.
    assert!(
        degraded.array_degradation_factor[n - 1] < 0.75,
        "10 years at 3%/yr must fade the array below 0.75"
    );
}

/// (4) FEC evolution: a repeating charge/discharge cycle (alternating
/// g on/off with a constant load producing swings in every window).
/// battery_fec must be non-decreasing, start exactly at initial_fec,
/// equal `initial_fec + fec_from_soc_series(soc[0..=i])` within 1e-12
/// at every sample, be bit-equal to the inline left-to-right mirror
/// accumulation (the `analysis::power::metrics::battery_throughput_fec`
/// order), and take no contribution from the final sample's discarded
/// step.
#[test]
fn march_fec_evolution_mirrors_soc_series() {
    let n = 60;
    let step_s = 60.0;
    let initial_fec = 3.5;
    let grid_start_et_s = 0.0;

    let models = degradation_models(
        grid_start_et_s,
        None,
        Some(
            BatteryDegradationSpec::new(0.0, 0.01, Some(initial_fec))
                .expect("cycle-fade battery degradation spec should build"),
        ),
    );
    let out = run_eclipse_cycle(
        n,
        None,
        Some(DegradationMarchInput {
            models: &models,
            grid_start_et_s,
        }),
        step_s,
    );

    assert_eq!(out.battery_fec.len(), n);
    // The fixture must genuinely cycle: SoC moves in both directions.
    assert!(
        out.soc.windows(2).any(|w| w[1] > w[0]) && out.soc.windows(2).any(|w| w[1] < w[0]),
        "the fixture must both charge and discharge"
    );

    // Starts exactly at initial_fec (step-START semantics: the count
    // the sample-0 capacity factor was computed from).
    assert_eq!(
        out.battery_fec[0].to_bits(),
        initial_fec.to_bits(),
        "battery_fec[0] must equal initial_fec exactly"
    );

    // Inline left-to-right mirror of the analysis-side accumulation
    // (battery_throughput_fec order), seeded at initial_fec — the
    // march's exact op order, so bit-equality is required.
    let mut mirror = initial_fec;
    for i in 0..n {
        assert_eq!(
            out.battery_fec[i].to_bits(),
            mirror.to_bits(),
            "battery_fec[{i}] must bit-match the inline mirror accumulation"
        );
        // Also within 1e-12 of the domain-side single home over the
        // step-START prefix soc[0..=i] (different op order: the sum
        // starts at 0.0 then adds initial_fec).
        let expected = fec_from_soc_series(&out.soc[..=i]) + initial_fec;
        assert!(
            (out.battery_fec[i] - expected).abs() <= 1e-12,
            "battery_fec[{i}]: got {}, expected {expected}",
            out.battery_fec[i]
        );
        // Non-decreasing.
        if i > 0 {
            assert!(
                out.battery_fec[i] >= out.battery_fec[i - 1],
                "battery_fec must be non-decreasing at sample {i}"
            );
        }
        if i < n - 1 {
            mirror += (out.soc[i + 1] - out.soc[i]).abs() / 2.0;
        }
    }
    // Final-sample convention: the last recorded count uses ONLY the n
    // grid soc samples — the final sample's discarded soc_next
    // contributes nothing.
    let full_series = fec_from_soc_series(&out.soc) + initial_fec;
    assert!(
        (out.battery_fec[n - 1] - full_series).abs() <= 1e-12,
        "battery_fec[n-1] must carry no final-step contribution: got {}, expected {full_series}",
        out.battery_fec[n - 1]
    );
    assert!(
        out.battery_fec[n - 1] > initial_fec,
        "the cycling fixture must accumulate FEC"
    );
}

/// (5) Balance identity regression: with BOTH degradations active on a
/// non-trivial config (DET topology, harness losses, taper, eclipse
/// blocks, multi-year steps so the factors move), every step satisfies
/// `array_p_w = load_p_w + battery_p_w + shunt_p_w + loss_p_w` within
/// 1e-12 relative — frozen convention 3 survives degradation.
#[test]
fn march_balance_identity_survives_degradation() {
    let array = reference_array(10, 5);
    let pack = sloped_pack();
    let eps = EpsModel::new(EpsTopology::DirectEnergyTransfer, 0.95, 0.5, 0.2)
        .expect("DET eps model should build");
    let n = 24;
    let step_s = 3.0e6; // ~2.3 years over the grid: factors genuinely move
    let grid_start_et_s = 0.0;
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
    let models = degradation_models(
        grid_start_et_s,
        Some(ArrayDegradationSpec::AnnualRate {
            rate_per_year: 0.05,
        }),
        Some(
            BatteryDegradationSpec::new(0.03, 0.02, Some(1.0))
                .expect("battery degradation spec should build"),
        ),
    );

    let out = electrical_march(ElectricalMarchInput {
        array: &array,
        battery: &pack,
        eps: &eps,
        thermal: None,
        t_ref_k: T_REF_K,
        g_effective_w_m2: &g,
        load_w: &load_w,
        initial_soc: 0.6,
        step_s,
        degradation: Some(DegradationMarchInput {
            models: &models,
            grid_start_et_s,
        }),
    })
    .expect("degraded DET balance march should run");

    // Both degradations must be non-trivially engaged past sample 0.
    assert!(
        out.array_degradation_factor[n - 1] < 1.0,
        "the array factor must fade over the span"
    );
    assert!(
        out.battery_capacity_factor[n - 1] < 1.0,
        "the battery factor must fade over the span"
    );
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
    }
}

/// (6) Temperature isolation: with a thermal model attached,
/// array_temp_k is BIT-IDENTICAL between the degraded and undegraded
/// runs of the same g series — the FROZEN P9 decision that degradation
/// reduces electrical conversion, never the absorbed flux the thermal
/// model sees.
#[test]
fn march_degradation_does_not_touch_absorbed_flux() {
    let thermal =
        FlatPlateThermalModel::new(0.9, 1.7, 3.0, 8000.0).expect("thermal model should build");
    let n = 40;
    let step_s = 1.0e6; // years-scale span so the factors move visibly
    let grid_start_et_s = 0.0;
    let models = degradation_models(
        grid_start_et_s,
        Some(ArrayDegradationSpec::AnnualRate {
            rate_per_year: 0.25,
        }),
        Some(
            BatteryDegradationSpec::new(0.1, 0.05, None)
                .expect("battery degradation spec should build"),
        ),
    );

    let undegraded = run_eclipse_cycle(n, Some(&thermal), None, step_s);
    let degraded = run_eclipse_cycle(
        n,
        Some(&thermal),
        Some(DegradationMarchInput {
            models: &models,
            grid_start_et_s,
        }),
        step_s,
    );

    // The degradation must be non-trivial (the electrical channels DO
    // move)...
    assert!(
        degraded.array_degradation_factor[n - 1] < 0.9,
        "the fixture must fade the array"
    );
    assert!(
        degraded
            .array_p_w
            .iter()
            .zip(&undegraded.array_p_w)
            .any(|(d, u)| d.to_bits() != u.to_bits()),
        "the degraded run must differ electrically"
    );
    // ...while the temperature series stays bit-identical.
    for i in 0..n {
        assert_eq!(
            degraded.array_temp_k[i].to_bits(),
            undegraded.array_temp_k[i].to_bits(),
            "array_temp_k[{i}] must be bit-identical (undegraded absorbed flux)"
        );
    }
}

/// (7) Determinism: two identical degraded runs are bit-identical on
/// every output channel, including the three P9 channels (no RNG
/// anywhere in the power march).
#[test]
fn march_degraded_replay_bit_identical() {
    let n = 50;
    let step_s = 5.0e5;
    let grid_start_et_s = 1.234e8;
    let models = degradation_models(
        grid_start_et_s,
        Some(ArrayDegradationSpec::BolEol {
            bol_factor: 1.0,
            eol_factor: 0.7,
            eol_years: 5.0,
        }),
        Some(
            BatteryDegradationSpec::new(0.02, 0.01, Some(2.0))
                .expect("battery degradation spec should build"),
        ),
    );
    let run = || {
        run_eclipse_cycle(
            n,
            None,
            Some(DegradationMarchInput {
                models: &models,
                grid_start_et_s,
            }),
            step_s,
        )
    };
    let first = run();
    let second = run();
    assert_eq!(first, second, "PartialEq over all channels");
    assert_shared_channels_bit_identical(&first, &second);
    for i in 0..n {
        assert_eq!(
            first.array_degradation_factor[i].to_bits(),
            second.array_degradation_factor[i].to_bits()
        );
        assert_eq!(
            first.battery_capacity_factor[i].to_bits(),
            second.battery_capacity_factor[i].to_bits()
        );
        assert_eq!(
            first.battery_fec[i].to_bits(),
            second.battery_fec[i].to_bits()
        );
    }
}

/// (8) Validation: degradation Some with a non-finite grid_start_et_s
/// is rejected loudly, naming the field.
#[test]
fn march_rejects_non_finite_grid_start() {
    let models = degradation_models(0.0, None, None);
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let array = reference_array(10, 20);
        let pack = flat_pack(3.6, 2.0, 8, 2);
        let eps = ideal_ppt_eps(0.9, 0.1);
        let g = [G_REF_W_M2, 0.0];
        let load_w = [10.0, 10.0];
        let err = electrical_march(ElectricalMarchInput {
            array: &array,
            battery: &pack,
            eps: &eps,
            thermal: None,
            t_ref_k: T_REF_K,
            g_effective_w_m2: &g,
            load_w: &load_w,
            initial_soc: 0.5,
            step_s: 60.0,
            degradation: Some(DegradationMarchInput {
                models: &models,
                grid_start_et_s: bad,
            }),
        })
        .expect_err(&format!("grid_start_et_s {bad} must be rejected"));
        assert!(
            matches!(err, LeibnizError::Validation(_)),
            "grid_start_et_s {bad}: expected a validation error, got {err:?}"
        );
        let message = err.to_string();
        assert!(
            message.contains("grid_start_et_s"),
            "grid_start_et_s {bad}: error must name the field, got: {message}"
        );
    }
}
