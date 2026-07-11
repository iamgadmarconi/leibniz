//! P9 degradation spec-surface public-API integration tests — owned by
//! package `p9-degradation-core` (mirrors the structure of
//! `power_specs_eps_p3.rs`).
//!
//! Covers the mission-layer [`ArrayDegradationSpec`] /
//! [`BatteryDegradationSpec`] / [`DegradationSpec`] validation windows
//! (rejections name field and bound) and the [`PowerSubsystem`]
//! degradation seam (`with_degradation` / getter / EnergyBalance-tier
//! rejection / clone + PartialEq round-trip). Compiles as a separate
//! crate, so it locks the public re-export wiring.

use native_core::mission::power::{
    ArrayCircuitSpec, ArrayDegradationSpec, ArrayThermalSpec, BatteryCellSpec,
    BatteryDegradationSpec, BatteryPackSpec, BatterySpec, DegradationSpec, ElectricalPowerSpec,
    EpsSpec, EpsTopology, LoadSpec, PowerSubsystem, SolarArrayPointing, SolarArraySpec,
    SolarCellSpec,
};
use native_core::runtime::errors::LeibnizResult;

// ----- Fixtures ---------------------------------------------------------

fn subsystem() -> PowerSubsystem {
    let solar_array = SolarArraySpec::new(4.0, 0.3, SolarArrayPointing::SunTracking)
        .expect("solar array should build");
    let battery = BatterySpec::new(100.0, 0.8, 0.95, 0.9).expect("battery should build");
    let loads = LoadSpec::new(150.0, vec![("tx-ka".to_string(), 80.0)])
        .expect("loads should build");
    PowerSubsystem::new(solar_array, battery, loads).expect("power subsystem should build")
}

fn electrical_spec() -> ElectricalPowerSpec {
    let solar_cell = SolarCellSpec::new(2.69, 0.462, 2.39, 0.446, 1361.0, 301.15, 3.2e-4, -6.2e-3)
        .expect("solar cell should build");
    let array_circuit = ArrayCircuitSpec::new(20, 4).expect("array circuit should build");
    let array_thermal =
        ArrayThermalSpec::new(0.9, 1.7, 3.0, 8000.0).expect("array thermal should build");
    let battery_cell = BatteryCellSpec::new(vec![(0.0, 3.0), (1.0, 4.2)], 0.05, 3.0, None)
        .expect("battery cell should build");
    let battery_pack = BatteryPackSpec::new(8, 2).expect("battery pack should build");
    let eps = EpsSpec::new(
        EpsTopology::PeakPowerTracking {
            mppt_efficiency: 0.95,
        },
        0.98,
        0.9,
    )
    .expect("eps should build");
    ElectricalPowerSpec::new(
        solar_cell,
        array_circuit,
        Some(array_thermal),
        battery_cell,
        battery_pack,
        eps,
    )
    .expect("electrical spec should build")
}

fn battery_degradation() -> BatteryDegradationSpec {
    BatteryDegradationSpec::new(0.02, 1e-4, Some(3.5))
        .expect("battery degradation spec should build")
}

fn degradation_spec() -> DegradationSpec {
    DegradationSpec::new(
        1_000_000.0,
        Some(ArrayDegradationSpec::AnnualRate {
            rate_per_year: 0.03,
        }),
        Some(battery_degradation()),
    )
    .expect("degradation spec should build")
}

/// The `expect_rejects` idiom from the `mission/power/mod.rs` tests:
/// every rejection must name the offending field and bound.
fn expect_rejects<T: std::fmt::Debug>(result: LeibnizResult<T>, needles: &[&str]) {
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

// ----- (1) Happy paths: getter echo ---------------------------------------

#[test]
fn array_degradation_spec_variants_accepted_through_degradation_spec() {
    let annual = ArrayDegradationSpec::AnnualRate {
        rate_per_year: 0.025,
    };
    let spec = DegradationSpec::new(42.0, Some(annual), None)
        .expect("annual-rate array degradation should validate");
    assert_eq!(spec.mission_start_et_s(), 42.0);
    assert_eq!(spec.array(), Some(&annual));
    assert!(spec.battery().is_none());

    let bol_eol = ArrayDegradationSpec::BolEol {
        bol_factor: 0.98,
        eol_factor: 0.85,
        eol_years: 15.0,
    };
    let spec = DegradationSpec::new(-7.0, Some(bol_eol), None)
        .expect("bol/eol array degradation should validate");
    assert_eq!(spec.mission_start_et_s(), -7.0);
    assert_eq!(spec.array(), Some(&bol_eol));
}

#[test]
fn battery_degradation_spec_getters_echo_inputs() {
    let spec = BatteryDegradationSpec::new(0.02, 1e-4, Some(3.5))
        .expect("battery degradation spec should build");
    assert_eq!(spec.calendar_fade_per_year().to_bits(), 0.02f64.to_bits());
    assert_eq!(spec.cycle_fade_per_fec().to_bits(), 1e-4f64.to_bits());
    assert_eq!(spec.initial_fec().to_bits(), 3.5f64.to_bits());
}

#[test]
fn battery_degradation_initial_fec_none_resolves_to_exactly_zero() {
    let spec = BatteryDegradationSpec::new(0.02, 1e-4, None)
        .expect("battery degradation spec with None initial_fec should build");
    assert_eq!(spec.initial_fec().to_bits(), 0.0f64.to_bits());
}

#[test]
fn degradation_spec_both_components_none_is_legal() {
    // The harmless-empty convention: both None means zero degradation.
    let spec = DegradationSpec::new(123.456, None, None)
        .expect("both-components-None degradation spec must be accepted");
    assert_eq!(spec.mission_start_et_s(), 123.456);
    assert!(spec.array().is_none());
    assert!(spec.battery().is_none());
}

#[test]
fn degradation_spec_getters_echo_inputs() {
    let spec = degradation_spec();
    assert_eq!(spec.mission_start_et_s(), 1_000_000.0);
    assert_eq!(
        spec.array(),
        Some(&ArrayDegradationSpec::AnnualRate {
            rate_per_year: 0.03
        })
    );
    assert_eq!(spec.battery(), Some(&battery_degradation()));
}

// ----- (2) Rejection sweeps: name field and bound --------------------------

#[test]
fn annual_rate_window_rejections_name_field_and_bound() {
    fn annual(rate_per_year: f64) -> LeibnizResult<DegradationSpec> {
        DegradationSpec::new(
            0.0,
            Some(ArrayDegradationSpec::AnnualRate { rate_per_year }),
            None,
        )
    }

    // Window [0, 1): negative / NaN / infinite / exactly 1.0 rejected.
    for bad in [-0.01, f64::NAN, f64::INFINITY, 1.0] {
        expect_rejects(annual(bad), &["rate_per_year", "strictly < 1"]);
    }

    // Boundary accept: exactly 0.0 (zero degradation).
    assert!(annual(0.0).is_ok(), "rate_per_year 0.0 must be accepted");
}

#[test]
fn bol_eol_window_rejections_name_field_and_bound() {
    fn bol_eol(bol_factor: f64, eol_factor: f64, eol_years: f64) -> LeibnizResult<DegradationSpec> {
        DegradationSpec::new(
            0.0,
            Some(ArrayDegradationSpec::BolEol {
                bol_factor,
                eol_factor,
                eol_years,
            }),
            None,
        )
    }

    // bol_factor: 0.0 rejected (strictly positive), above 1.0 rejected.
    expect_rejects(bol_eol(0.0, 0.0, 15.0), &["bol_factor", "> 0"]);
    expect_rejects(bol_eol(1.5, 0.9, 15.0), &["bol_factor", "<= 1"]);
    expect_rejects(bol_eol(f64::NAN, 0.9, 15.0), &["bol_factor", "finite"]);

    // bol_factor exactly 1.0 accepted.
    assert!(bol_eol(1.0, 0.85, 15.0).is_ok(), "bol_factor 1.0 accepted");

    // eol_factor: 0.0 / above 1.0 / above bol_factor rejected.
    expect_rejects(bol_eol(0.98, 0.0, 15.0), &["eol_factor", "> 0"]);
    expect_rejects(bol_eol(0.98, 1.2, 15.0), &["eol_factor", "<= 1"]);
    expect_rejects(
        bol_eol(0.9, 0.95, 15.0),
        &["eol_factor", "bol_factor", "non-increasing"],
    );

    // eol_factor equal to bol_factor accepted (monotone non-increasing).
    assert!(bol_eol(0.9, 0.9, 15.0).is_ok(), "equal factors accepted");

    // eol_years: 0.0 / negative / NaN rejected (finite strictly positive).
    for bad in [0.0, -3.0, f64::NAN] {
        expect_rejects(bol_eol(0.98, 0.85, bad), &["eol_years", "positive"]);
    }
}

#[test]
fn battery_fade_window_rejections_name_field_and_bound() {
    // calendar_fade_per_year window [0, 1): 0.0 accepted, 1.0 rejected.
    for bad in [-0.01, f64::NAN, f64::INFINITY, 1.0] {
        expect_rejects(
            BatteryDegradationSpec::new(bad, 1e-4, None),
            &["calendar_fade_per_year", "strictly < 1"],
        );
    }
    assert!(BatteryDegradationSpec::new(0.0, 1e-4, None).is_ok());

    // cycle_fade_per_fec window [0, 1): 0.0 accepted, 1.0 rejected.
    for bad in [-0.01, f64::NAN, f64::INFINITY, 1.0] {
        expect_rejects(
            BatteryDegradationSpec::new(0.02, bad, None),
            &["cycle_fade_per_fec", "strictly < 1"],
        );
    }
    assert!(BatteryDegradationSpec::new(0.02, 0.0, None).is_ok());

    // initial_fec: negative / NaN rejected (finite non-negative).
    for bad in [-1.0, f64::NAN] {
        expect_rejects(
            BatteryDegradationSpec::new(0.02, 1e-4, Some(bad)),
            &["initial_fec", "non-negative"],
        );
    }
}

#[test]
fn mission_start_et_s_rejections_name_field() {
    for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        expect_rejects(
            DegradationSpec::new(bad, None, None),
            &["mission_start_et_s", "finite"],
        );
    }
}

#[test]
fn degradation_spec_cascades_component_rejections() {
    // The aggregate constructor rejects an invalid component with the
    // component's own message (single validation home).
    expect_rejects(
        DegradationSpec::new(
            0.0,
            Some(ArrayDegradationSpec::AnnualRate { rate_per_year: 1.0 }),
            None,
        ),
        &["rate_per_year"],
    );
}

// ----- (3) PowerSubsystem seam ---------------------------------------------

#[test]
fn with_degradation_on_electrical_tier_validates_and_getter_returns_it() {
    let degradation = degradation_spec();
    let subsystem = subsystem()
        .with_electrical(electrical_spec())
        .expect("with_electrical should validate")
        .with_degradation(degradation.clone())
        .expect("with_degradation on the Electrical tier should validate");
    assert_eq!(subsystem.degradation(), Some(&degradation));
}

#[test]
fn with_degradation_on_energy_balance_tier_is_rejected_naming_the_tier() {
    // Default tier is EnergyBalance (the bit-frozen C7 path):
    // degradation must be rejected with a message naming the tier.
    expect_rejects(
        subsystem().with_degradation(degradation_spec()),
        &["degradation", "EnergyBalance", "Electrical"],
    );
}

#[test]
fn subsystem_without_degradation_has_none_getter() {
    assert!(subsystem().degradation().is_none());
}

#[test]
fn power_subsystem_clone_partial_eq_round_trip_with_degradation() {
    let with_degradation = subsystem()
        .with_electrical(electrical_spec())
        .expect("with_electrical should validate")
        .with_degradation(degradation_spec())
        .expect("with_degradation should validate");
    let cloned = with_degradation.clone();
    assert_eq!(cloned, with_degradation);

    // The new field participates in PartialEq: the same subsystem
    // without degradation compares unequal.
    let without_degradation = subsystem()
        .with_electrical(electrical_spec())
        .expect("with_electrical should validate");
    assert_ne!(without_degradation, with_degradation);
}
