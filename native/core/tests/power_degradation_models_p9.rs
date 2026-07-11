//! P9 degradation factor-math public-API integration tests — owned by
//! package `p9-degradation-core`.
//!
//! Covers `years_since` / `SECONDS_PER_JULIAN_YEAR`,
//! `ArrayDegradationModel::factor_at_years` (AnnualRate closed forms
//! and BolEol anchors/interpolation), the `BatteryDegradationModel`
//! calendar/cycle/capacity factors, `fec_from_soc_series` exactness,
//! the degraded-MPP monotone property against the P1 array model
//! (current-axis equivalence), `DegradationModels::snapshot_at`
//! composition, and bit-identical deterministic replay. Compiles as a
//! separate crate, so it locks the public re-export wiring. Fully
//! deterministic — no SPICE, no RNG.

use native_core::{
    mission::power::{ArrayDegradationSpec, BatteryDegradationSpec, DegradationSpec},
    power::{
        ArrayDegradationModel, BatteryDegradationModel, DegradationModels,
        MIN_BATTERY_CAPACITY_FACTOR, SECONDS_PER_JULIAN_YEAR,
        electrical::{ArrayCircuit, SolarArrayModel, SolarCellDatasheet, SolarCellModel},
        fec_from_soc_series, years_since,
    },
};

// ----- Fixtures ---------------------------------------------------------

const YEARS_SWEEP: [f64; 8] = [0.0, 0.5, 1.0, 2.0, 5.0, 10.0, 15.0, 25.0];

fn annual_array_model(rate_per_year: f64) -> ArrayDegradationModel {
    ArrayDegradationModel::from_spec(&ArrayDegradationSpec::AnnualRate { rate_per_year })
        .expect("annual-rate array model should lower")
}

fn battery_model(
    calendar_fade_per_year: f64,
    cycle_fade_per_fec: f64,
    initial_fec: Option<f64>,
) -> BatteryDegradationModel {
    let spec = BatteryDegradationSpec::new(calendar_fade_per_year, cycle_fade_per_fec, initial_fec)
        .expect("battery degradation spec should build");
    BatteryDegradationModel::from_spec(&spec).expect("battery model should lower")
}

fn assert_rel_close(actual: f64, expected: f64, rel_tol: f64, what: &str) {
    let scale = expected.abs().max(1e-300);
    assert!(
        ((actual - expected) / scale).abs() <= rel_tol,
        "{what}: actual {actual} vs expected {expected} (rel tol {rel_tol})"
    );
}

/// The P1 reference triple-junction datasheet
/// (`power_electrical_array_p1.rs`).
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

// ----- (1) MILESTONE KEY TEST: constant-rate closed forms ------------------

#[test]
fn annual_rate_closed_form_over_synthetic_years() {
    let rate = 0.03;
    let model = annual_array_model(rate);
    for years in YEARS_SWEEP {
        let factor = model.factor_at_years(years);
        let expected = (1.0 - rate).powf(years);
        assert_rel_close(factor, expected, 1e-12, &format!("factor at {years} years"));
        // Integer years also agree with powi within 1e-12 relative.
        if years.fract() == 0.0 {
            let expected_powi = (1.0 - rate).powi(years as i32);
            assert_rel_close(
                factor,
                expected_powi,
                1e-12,
                &format!("factor at {years} years vs powi"),
            );
        }
    }
}

#[test]
fn annual_rate_zero_gives_exactly_one_at_every_years() {
    // 1.0.powf(anything) is exactly 1.0 in IEEE: rate 0.0 must give
    // EXACTLY 1.0 (to_bits) at every years value.
    let model = annual_array_model(0.0);
    for years in YEARS_SWEEP {
        assert_eq!(
            model.factor_at_years(years).to_bits(),
            1.0f64.to_bits(),
            "rate 0.0 factor at {years} years must be exactly 1.0"
        );
    }
}

#[test]
fn battery_calendar_closed_form_over_synthetic_years() {
    let rate = 0.02;
    let model = battery_model(rate, 0.0, None);
    for years in YEARS_SWEEP {
        let factor = model.calendar_factor_at_years(years);
        let expected = (1.0 - rate).powf(years);
        assert_rel_close(
            factor,
            expected,
            1e-12,
            &format!("calendar factor at {years} years"),
        );
        if years.fract() == 0.0 {
            assert_rel_close(
                factor,
                (1.0 - rate).powi(years as i32),
                1e-12,
                &format!("calendar factor at {years} years vs powi"),
            );
        }
    }

    // Zero calendar fade: exactly 1.0 at every years value.
    let zero = battery_model(0.0, 0.0, None);
    for years in YEARS_SWEEP {
        assert_eq!(
            zero.calendar_factor_at_years(years).to_bits(),
            1.0f64.to_bits(),
            "zero calendar fade at {years} years must be exactly 1.0"
        );
    }
}

#[test]
fn annual_rate_fail_soft_non_finite_or_negative_years_gives_bol_factor() {
    let model = annual_array_model(0.03);
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, -2.0] {
        assert_eq!(
            model.factor_at_years(bad).to_bits(),
            1.0f64.to_bits(),
            "years {bad} must fail-soft to the years-0 factor"
        );
    }

    let battery = battery_model(0.02, 0.0, None);
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, -2.0] {
        assert_eq!(
            battery.calendar_factor_at_years(bad).to_bits(),
            1.0f64.to_bits(),
            "battery years {bad} must fail-soft to the years-0 factor"
        );
    }
}

// ----- (2) BolEol anchors and interpolation --------------------------------

#[test]
fn bol_eol_anchors_bit_exact_midpoint_and_monotone() {
    let bol_factor = 0.98;
    let eol_factor = 0.85;
    let eol_years = 15.0;
    let model = ArrayDegradationModel::from_spec(&ArrayDegradationSpec::BolEol {
        bol_factor,
        eol_factor,
        eol_years,
    })
    .expect("bol/eol model should lower");

    // Anchors bit-exact: years 0 gives bol; years at and beyond
    // eol_years give eol (HOLD, no extrapolation).
    assert_eq!(model.factor_at_years(0.0).to_bits(), bol_factor.to_bits());
    assert_eq!(
        model.factor_at_years(eol_years).to_bits(),
        eol_factor.to_bits()
    );
    assert_eq!(
        model.factor_at_years(eol_years + 10.0).to_bits(),
        eol_factor.to_bits()
    );
    assert_eq!(model.factor_at_years(1e6).to_bits(), eol_factor.to_bits());

    // Midpoint equals the hand arithmetic mean within 1e-15.
    let midpoint = model.factor_at_years(eol_years / 2.0);
    let mean = (bol_factor + eol_factor) / 2.0;
    assert!(
        (midpoint - mean).abs() <= 1e-15,
        "midpoint {midpoint} vs arithmetic mean {mean}"
    );

    // Monotone non-increasing over a dense deterministic years sweep
    // (0 to 20 years in steps of 0.05).
    let mut previous = f64::INFINITY;
    for i in 0..=400 {
        let years = f64::from(i) * 0.05;
        let factor = model.factor_at_years(years);
        assert!(
            factor <= previous,
            "factor {factor} at {years} years must be <= previous {previous}"
        );
        previous = factor;
    }
}

// ----- (3) years_since ------------------------------------------------------

#[test]
fn years_since_clamps_converts_and_fail_softs() {
    // Epochs before mission start clamp to 0.0 (begin-of-life).
    assert_eq!(years_since(100.0, 50.0), 0.0);
    assert_eq!(years_since(0.0, -SECONDS_PER_JULIAN_YEAR), 0.0);

    // Exactly one Julian year elapsed gives exactly 1.0.
    assert_eq!(years_since(0.0, SECONDS_PER_JULIAN_YEAR), 1.0);
    assert_eq!(
        years_since(1e6, 1e6 + SECONDS_PER_JULIAN_YEAR).to_bits(),
        1.0f64.to_bits()
    );

    // Non-finite inputs fail-soft to 0.0.
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_eq!(years_since(bad, 0.0), 0.0, "start {bad}");
        assert_eq!(years_since(0.0, bad), 0.0, "epoch {bad}");
    }
}

// ----- (4) MILESTONE KEY TEST: FEC exactness --------------------------------

/// Triangle-wave SoC series with DYADIC increments: from 1.0 down to
/// 0.0 and back in steps of 1/8, repeated for `cycles` full cycles —
/// every value and delta exactly representable in f64.
fn dyadic_triangle_soc(cycles: usize) -> Vec<f64> {
    let mut soc = vec![1.0];
    for _ in 0..cycles {
        for step in 1..=8 {
            soc.push(1.0 - f64::from(step) / 8.0);
        }
        for step in 1..=8 {
            soc.push(f64::from(step) / 8.0);
        }
    }
    soc
}

#[test]
fn fec_on_dyadic_triangle_wave_is_exact() {
    for cycles in [1usize, 3, 10] {
        let soc = dyadic_triangle_soc(cycles);
        // Tolerance ZERO: every delta is 1/8 (dyadic), every half-delta
        // is 1/16, and the running sums are dyadic — exact in f64.
        assert_eq!(
            fec_from_soc_series(&soc),
            cycles as f64,
            "{cycles} dyadic triangle cycles must count exactly"
        );
    }
}

#[test]
fn fec_on_sampled_sinusoid_matches_cycle_count() {
    // soc = 0.5 + 0.5*cos(theta) over N cycles, 64 samples per cycle.
    for cycles in [1usize, 3, 10] {
        let n = 64 * cycles;
        let soc: Vec<f64> = (0..=n)
            .map(|k| 0.5 + 0.5 * (2.0 * std::f64::consts::PI * (k as f64) / 64.0).cos())
            .collect();
        let fec = fec_from_soc_series(&soc);
        assert!(
            (fec - cycles as f64).abs() <= 1e-12,
            "sinusoid FEC {fec} vs {cycles} cycles"
        );
    }
}

#[test]
fn fec_edge_cases_empty_single_and_non_finite() {
    assert_eq!(fec_from_soc_series(&[]), 0.0, "empty series");
    assert_eq!(fec_from_soc_series(&[0.7]), 0.0, "single sample");

    // Non-finite deltas are skipped (fail-soft): the finite legs still
    // count. [1.0, NaN, 0.0, 0.5] has two poisoned deltas and one
    // finite delta of 0.5 (half-delta 0.25).
    let fec = fec_from_soc_series(&[1.0, f64::NAN, 0.0, 0.5]);
    assert_eq!(fec, 0.25, "non-finite deltas must be skipped");
}

// ----- (5) Cycle factor closed form and capacity composition ----------------

#[test]
fn cycle_factor_closed_form_and_clamp() {
    let fade = 1e-4;
    let model = battery_model(0.0, fade, None);
    for fec in [0.0, 1.0, 10.0, 100.0, 1234.5] {
        let factor = model.cycle_factor_at_fec(fec);
        let expected = 1.0 - fade * fec;
        assert!(
            (factor - expected).abs() <= 1e-15,
            "cycle factor {factor} at {fec} FEC vs {expected}"
        );
    }

    // Clamped at 0.0 for huge FEC counts.
    assert_eq!(model.cycle_factor_at_fec(2e4), 0.0, "huge FEC clamps to 0");
    assert_eq!(model.cycle_factor_at_fec(1e12), 0.0);

    // Negative FEC clamps to the fec-0 factor; non-finite fail-softs
    // to exactly 1.0.
    assert_eq!(model.cycle_factor_at_fec(-5.0).to_bits(), 1.0f64.to_bits());
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert_eq!(model.cycle_factor_at_fec(bad).to_bits(), 1.0f64.to_bits());
    }
}

#[test]
fn capacity_factor_composition_and_floor() {
    let model = battery_model(0.02, 1e-4, None);
    for years in [0.0, 1.0, 5.0, 12.5] {
        for fec in [0.0, 10.0, 500.0] {
            let composed = model.capacity_factor(years, fec);
            let product =
                model.calendar_factor_at_years(years) * model.cycle_factor_at_fec(fec);
            assert!(
                (composed - product).abs() <= 1e-15,
                "capacity factor {composed} vs calendar*cycle {product} \
                 at {years} years / {fec} FEC"
            );
        }
    }

    // Constructed extreme rates: the cycle factor clamps to 0.0, so the
    // product hits the MIN_BATTERY_CAPACITY_FACTOR floor exactly.
    let extreme = battery_model(0.99, 0.5, None);
    let floored = extreme.capacity_factor(1000.0, 100.0);
    assert_eq!(
        floored.to_bits(),
        MIN_BATTERY_CAPACITY_FACTOR.to_bits(),
        "extreme rates must land exactly on the frozen floor"
    );
    // And the factor never drops below the floor anywhere.
    for years in [0.0, 10.0, 1e4] {
        for fec in [0.0, 1e3, 1e9] {
            assert!(
                extreme.capacity_factor(years, fec) >= MIN_BATTERY_CAPACITY_FACTOR,
                "capacity factor below the frozen floor at {years} years / {fec} FEC"
            );
        }
    }
}

// ----- (6) MILESTONE KEY TEST: degraded MPP monotone (property) -------------

#[test]
fn degraded_mpp_monotone_decreasing_and_current_axis_equivalence() {
    let ds = reference_datasheet();
    let cell = SolarCellModel::new(ds).expect("reference datasheet must fit");
    let circuit = ArrayCircuit::new(20, 8).expect("array circuit should build");
    let array = SolarArrayModel::new(cell, circuit);
    let model = annual_array_model(0.025);

    let reference_mpp = array.mpp(ds.g_ref_w_m2, ds.t_ref_k);

    // Deterministic sweep: years 0..=20 in steps of 0.5 (41 points).
    let mut previous_p_w = f64::INFINITY;
    let mut integer_year_p_w: Vec<f64> = Vec::new();
    for i in 0..=40 {
        let years = f64::from(i) * 0.5;
        let factor = model.factor_at_years(years);
        let mpp = array.mpp(ds.g_ref_w_m2 * factor, ds.t_ref_k);

        // Monotone non-increasing across the whole sweep.
        assert!(
            mpp.p_w <= previous_p_w,
            "MPP power {} W at {years} years exceeds previous {previous_p_w} W",
            mpp.p_w
        );
        previous_p_w = mpp.p_w;
        if i % 2 == 0 {
            integer_year_p_w.push(mpp.p_w);
        }

        // Current-axis equivalence at the ALGEBRAIC level, tight: at
        // any fixed voltage the P1 cell current is linear in
        // irradiance, so multiplying g by the factor multiplies the
        // current by exactly the factor (up to the rounding of the two
        // multiplication orders — 1e-12 relative).
        for v_v in [0.0, 0.5 * mpp.v_v, reference_mpp.v_v] {
            let scaled = array.current_a(v_v, ds.g_ref_w_m2 * factor, ds.t_ref_k);
            let expected = factor * array.current_a(v_v, ds.g_ref_w_m2, ds.t_ref_k);
            assert_rel_close(
                scaled,
                expected,
                1e-12,
                &format!("current at {v_v} V, {years} years"),
            );
        }

        // Current-axis equivalence at the SEARCHED MPP: the scaled-g
        // MPP current is the factor times the unscaled MPP current,
        // and the MPP voltage is unchanged (within the 1e-6 V
        // golden-section bracket tolerance). Near the flat power
        // maximum the golden-section iterates of the two searches
        // diverge by rounding noise (the two power curves differ by
        // sub-ulp amounts), so the found voltages wander a few 1e-7 V
        // apart and the current inherits slope * wander — observed up
        // to ~6e-9 relative; asserted at 2e-8 relative (the exact
        // linearity is locked by the fixed-voltage assertion above).
        assert_rel_close(
            mpp.i_a,
            factor * reference_mpp.i_a,
            2e-8,
            &format!("MPP current at {years} years"),
        );
        assert!(
            (mpp.v_v - reference_mpp.v_v).abs() <= 1e-6,
            "MPP voltage {} V at {years} years vs undegraded {} V",
            mpp.v_v,
            reference_mpp.v_v
        );
    }

    // Strictly decreasing between consecutive integer years.
    for (year, pair) in integer_year_p_w.windows(2).enumerate() {
        assert!(
            pair[1] < pair[0],
            "MPP power must strictly decrease from year {year} ({} W) to year {} ({} W)",
            pair[0],
            year + 1,
            pair[1]
        );
    }
}

// ----- (7) snapshot_at composition -------------------------------------------

#[test]
fn snapshot_at_matches_individual_model_calls_bit_exactly() {
    let mission_start_et_s = 5e6;
    let spec = DegradationSpec::new(
        mission_start_et_s,
        Some(ArrayDegradationSpec::AnnualRate {
            rate_per_year: 0.03,
        }),
        Some(BatteryDegradationSpec::new(0.02, 1e-4, Some(5.0)).expect("battery spec")),
    )
    .expect("degradation spec should build");
    let models = DegradationModels::from_spec(&spec).expect("models should lower");
    assert_eq!(models.mission_start_et_s(), mission_start_et_s);

    let epoch_et_s = mission_start_et_s + 3.7 * SECONDS_PER_JULIAN_YEAR;
    let fec = 12.5;
    let snapshot = models.snapshot_at(epoch_et_s, fec);

    let years = years_since(mission_start_et_s, epoch_et_s);
    let array = models.array().expect("array model present");
    let battery = models.battery().expect("battery model present");
    assert_eq!(snapshot.years.to_bits(), years.to_bits());
    assert_eq!(
        snapshot.array_factor.to_bits(),
        array.factor_at_years(years).to_bits()
    );
    assert_eq!(
        snapshot.battery_calendar_factor.to_bits(),
        battery.calendar_factor_at_years(years).to_bits()
    );
    assert_eq!(
        snapshot.battery_cycle_factor.to_bits(),
        battery.cycle_factor_at_fec(fec).to_bits()
    );
    assert_eq!(
        snapshot.battery_capacity_factor.to_bits(),
        battery.capacity_factor(years, fec).to_bits()
    );
    assert_eq!(battery.initial_fec(), 5.0);
}

#[test]
fn snapshot_at_absent_components_contribute_exact_ones() {
    // Array absent: array_factor exactly 1.0.
    let battery_only = DegradationModels::from_spec(
        &DegradationSpec::new(
            0.0,
            None,
            Some(BatteryDegradationSpec::new(0.02, 1e-4, None).expect("battery spec")),
        )
        .expect("battery-only spec"),
    )
    .expect("battery-only models");
    let snapshot = battery_only.snapshot_at(2.0 * SECONDS_PER_JULIAN_YEAR, 3.0);
    assert_eq!(snapshot.array_factor.to_bits(), 1.0f64.to_bits());
    assert!(snapshot.battery_capacity_factor < 1.0);

    // Battery absent: all three battery fields exactly 1.0.
    let array_only = DegradationModels::from_spec(
        &DegradationSpec::new(
            0.0,
            Some(ArrayDegradationSpec::AnnualRate {
                rate_per_year: 0.03,
            }),
            None,
        )
        .expect("array-only spec"),
    )
    .expect("array-only models");
    let snapshot = array_only.snapshot_at(2.0 * SECONDS_PER_JULIAN_YEAR, 3.0);
    assert_eq!(snapshot.battery_calendar_factor.to_bits(), 1.0f64.to_bits());
    assert_eq!(snapshot.battery_cycle_factor.to_bits(), 1.0f64.to_bits());
    assert_eq!(snapshot.battery_capacity_factor.to_bits(), 1.0f64.to_bits());
    assert!(snapshot.array_factor < 1.0);

    // Both absent: all-ones (zero degradation), years still computed.
    let empty = DegradationModels::from_spec(
        &DegradationSpec::new(0.0, None, None).expect("empty spec"),
    )
    .expect("empty models");
    let snapshot = empty.snapshot_at(SECONDS_PER_JULIAN_YEAR, 42.0);
    assert_eq!(snapshot.years.to_bits(), 1.0f64.to_bits());
    assert_eq!(snapshot.array_factor.to_bits(), 1.0f64.to_bits());
    assert_eq!(snapshot.battery_calendar_factor.to_bits(), 1.0f64.to_bits());
    assert_eq!(snapshot.battery_cycle_factor.to_bits(), 1.0f64.to_bits());
    assert_eq!(snapshot.battery_capacity_factor.to_bits(), 1.0f64.to_bits());
}

// ----- (8) Determinism: bit-identical replay ---------------------------------

#[test]
fn identical_lowerings_produce_bit_identical_factors() {
    fn build() -> DegradationModels {
        DegradationModels::from_spec(
            &DegradationSpec::new(
                1.5e8,
                Some(ArrayDegradationSpec::BolEol {
                    bol_factor: 0.99,
                    eol_factor: 0.82,
                    eol_years: 12.0,
                }),
                Some(BatteryDegradationSpec::new(0.015, 2.5e-5, Some(1.25)).expect("battery")),
            )
            .expect("degradation spec"),
        )
        .expect("models should lower")
    }

    let first = build();
    let second = build();
    assert_eq!(first, second, "lowered models must compare equal");

    for i in 0..=100 {
        let epoch_et_s = 1.5e8 + f64::from(i) * 0.37 * SECONDS_PER_JULIAN_YEAR;
        let fec = f64::from(i) * 3.21;
        let a = first.snapshot_at(epoch_et_s, fec);
        let b = second.snapshot_at(epoch_et_s, fec);
        assert_eq!(a.years.to_bits(), b.years.to_bits());
        assert_eq!(a.array_factor.to_bits(), b.array_factor.to_bits());
        assert_eq!(
            a.battery_calendar_factor.to_bits(),
            b.battery_calendar_factor.to_bits()
        );
        assert_eq!(
            a.battery_cycle_factor.to_bits(),
            b.battery_cycle_factor.to_bits()
        );
        assert_eq!(
            a.battery_capacity_factor.to_bits(),
            b.battery_capacity_factor.to_bits()
        );
    }
}
