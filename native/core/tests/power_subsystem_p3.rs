//! P3 PowerSubsystem tier-surface public-API integration tests.
//!
//! Separate-crate tests: everything exercised here must be reachable
//! through `native_core::mission::power` (plus the `Spacecraft` seam
//! for the precedence truth table).
//!
//! Frozen conventions under test: 2 (SoC in [0, 1] over FULL capacity;
//! `battery_wh = soc * capacity_wh`, single-homed in
//! `PowerSubsystem::initial_battery_wh`; `soc_floor = 1 -
//! depth_of_discharge_limit`, single-homed in `BatterySpec::soc_floor`)
//! and 5 (closed fidelity enum; `EnergyBalance` is the exact C7 math,
//! bit-frozen forever — the `comms_power_c7` / `comms_network_power_n4`
//! / `comms_golden_c10` goldens are the oracle for the pre-P3 surface).
//!
//! Component-level rejection rules are owned by the component spec
//! tests (`power_specs_*_p3.rs`); this file only depends on
//! subsystem-level rules and component happy paths.

use native_core::{
    mission::{
        power::{
            ArrayCircuitSpec, ArrayThermalSpec, BatteryCellSpec, BatteryPackSpec, BatterySpec,
            ElectricalPowerSpec, EpsSpec, EpsTopology, LoadSpec, PowerModelFidelity,
            PowerSubsystem, SolarArrayPointing, SolarArraySpec, SolarCellSpec,
            resolve_power_subsystem,
        },
        spacecraft::{PhysicalProperties, Spacecraft},
    },
    runtime::errors::LeibnizResult,
};

// ----- Fixtures --------------------------------------------------------------

fn solar_array() -> SolarArraySpec {
    SolarArraySpec::new(4.0, 0.3, SolarArrayPointing::SunTracking)
        .expect("solar array should build")
}

fn battery(capacity_wh: f64, depth_of_discharge_limit: f64) -> BatterySpec {
    BatterySpec::new(capacity_wh, depth_of_discharge_limit, 0.95, 0.9)
        .expect("battery should build")
}

fn loads() -> LoadSpec {
    LoadSpec::new(150.0, vec![("tx-ka".to_string(), 80.0)]).expect("loads should build")
}

fn subsystem() -> PowerSubsystem {
    subsystem_with_battery(battery(100.0, 0.8))
}

fn subsystem_with_battery(battery: BatterySpec) -> PowerSubsystem {
    PowerSubsystem::new(solar_array(), battery, loads()).expect("power subsystem should build")
}

/// The known-valid electrical fixture (values proven against the P1
/// component validation).
fn electrical_fixture() -> ElectricalPowerSpec {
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

fn spacecraft() -> Spacecraft {
    let physical = PhysicalProperties::new(500.0, 12.0, 2.2, 1.3).expect("physical properties");
    Spacecraft::new(physical).expect("spacecraft should build")
}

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

// ----- (a) Back-compat: the EnergyBalance-tier mapping ----------------------

#[test]
fn legacy_constructor_maps_onto_bit_frozen_legacy_math() {
    let subsystem = subsystem();
    // Frozen convention 5: legacy specs default to the bit-frozen C7 tier.
    assert_eq!(subsystem.fidelity(), PowerModelFidelity::EnergyBalance);
    assert!(subsystem.electrical().is_none());
    // Frozen v1 march start: the battery starts FULL, bit-exactly.
    assert_eq!(subsystem.initial_soc().to_bits(), 1.0f64.to_bits());
    assert_eq!(
        subsystem.initial_battery_wh().to_bits(),
        subsystem.battery().capacity_wh().to_bits(),
        "initial_battery_wh with default soc 1.0 must be bit-identical to capacity_wh"
    );
}

// ----- (b) initial_soc window + soc-to-Wh single home ------------------------

#[test]
fn with_initial_soc_converts_to_wh_through_the_single_home() {
    let subsystem = subsystem_with_battery(battery(128.0, 0.8))
        .with_initial_soc(0.5)
        .expect("with_initial_soc(0.5) should validate");
    assert_eq!(subsystem.initial_soc(), 0.5);
    // 0.5 * 128.0 is exact in IEEE arithmetic: bit-equal to 64.0.
    assert_eq!(subsystem.initial_battery_wh().to_bits(), 64.0f64.to_bits());
}

#[test]
fn initial_soc_boundaries_accept_floor_and_one_exactly() {
    // dod 0.8 -> soc_floor 0.2 (up to representation); initial 0.2 accepted.
    let at_floor = subsystem()
        .with_initial_soc(0.2)
        .expect("initial_soc at the floor should be accepted");
    assert_eq!(at_floor.initial_soc(), 0.2);

    // Exactly the getter value is the tight boundary accept.
    let floor = subsystem().battery().soc_floor();
    assert!(subsystem().with_initial_soc(floor).is_ok());

    // Exactly 1.0 accepted.
    let full = subsystem()
        .with_initial_soc(1.0)
        .expect("initial_soc exactly 1.0 should be accepted");
    assert_eq!(full.initial_soc(), 1.0);
}

#[test]
fn initial_soc_below_floor_rejected_naming_field_value_and_floor() {
    let floor = subsystem().battery().soc_floor();
    expect_rejects(
        subsystem().with_initial_soc(0.1),
        &["initial_soc", "0.1", &format!("{floor}")],
    );
}

#[test]
fn initial_soc_above_one_and_nan_rejected() {
    expect_rejects(subsystem().with_initial_soc(1.5), &["initial_soc", "1.5"]);
    expect_rejects(subsystem().with_initial_soc(f64::NAN), &["initial_soc"]);
}

// ----- (c) Fidelity/electrical consistency ------------------------------------

#[test]
fn electrical_fidelity_without_electrical_spec_rejected_naming_both_fields() {
    expect_rejects(
        subsystem().with_fidelity(PowerModelFidelity::Electrical),
        &["fidelity", "electrical"],
    );
}

#[test]
fn with_electrical_selects_the_electrical_tier() {
    let subsystem = subsystem()
        .with_electrical(electrical_fixture())
        .expect("with_electrical should validate");
    // The plan's Electrical-is-default-for-new-specs rule.
    assert_eq!(subsystem.fidelity(), PowerModelFidelity::Electrical);
    assert!(subsystem.electrical().is_some());
    assert!(subsystem.validate().is_ok());
}

#[test]
fn energy_balance_with_electrical_retained_is_legal() {
    // Documented legal combination: the data is carried, the tier
    // ignores it.
    let subsystem = subsystem()
        .with_electrical(electrical_fixture())
        .expect("with_electrical should validate")
        .with_fidelity(PowerModelFidelity::EnergyBalance)
        .expect("EnergyBalance downgrade with electrical retained should validate");
    assert_eq!(subsystem.fidelity(), PowerModelFidelity::EnergyBalance);
    assert!(subsystem.electrical().is_some());
}

// ----- (d) Full electrical fixture happy path ---------------------------------

#[test]
fn electrical_fixture_getter_chain_echoes_inputs() {
    let subsystem = subsystem()
        .with_electrical(electrical_fixture())
        .expect("with_electrical should validate");
    let electrical = subsystem.electrical().expect("electrical should be Some");

    let cell = electrical.solar_cell();
    assert_eq!(cell.voc_v(), 2.69);
    assert_eq!(cell.isc_a(), 0.462);
    assert_eq!(cell.vmp_v(), 2.39);
    assert_eq!(cell.imp_a(), 0.446);
    assert_eq!(cell.g_ref_w_m2(), 1361.0);
    assert_eq!(cell.t_ref_k(), 301.15);
    assert_eq!(cell.alpha_isc_a_per_k(), 3.2e-4);
    assert_eq!(cell.beta_voc_v_per_k(), -6.2e-3);

    let circuit = electrical.array_circuit();
    assert_eq!(circuit.cells_per_string(), 20);
    assert_eq!(circuit.strings(), 4);

    let thermal = electrical
        .array_thermal()
        .expect("array_thermal should be Some");
    assert_eq!(thermal.absorptivity(), 0.9);
    assert_eq!(thermal.emissivity_effective(), 1.7);
    assert_eq!(thermal.sink_temperature_k(), 3.0);
    assert_eq!(thermal.areal_heat_capacity_j_per_m2_k(), 8000.0);

    let battery_cell = electrical.battery_cell();
    assert_eq!(battery_cell.voc_points(), &[(0.0, 3.0), (1.0, 4.2)]);
    assert_eq!(battery_cell.r_int_ohm(), 0.05);
    assert_eq!(battery_cell.capacity_ah(), 3.0);
    assert_eq!(battery_cell.coulombic_efficiency(), 1.0);

    let pack = electrical.battery_pack();
    assert_eq!(pack.series(), 8);
    assert_eq!(pack.parallel(), 2);

    let eps = electrical.eps();
    assert_eq!(
        eps.topology(),
        EpsTopology::PeakPowerTracking {
            mppt_efficiency: 0.95
        }
    );
    assert_eq!(eps.harness_efficiency(), 0.98);
    assert_eq!(eps.soc_taper_start(), 0.9);
}

#[test]
fn electrical_spec_without_array_thermal_accepted() {
    // Absent array_thermal is legal: the P6 march holds the array at
    // the cell reference temperature t_ref_k.
    let fixture = electrical_fixture();
    let no_thermal = ElectricalPowerSpec::new(
        *fixture.solar_cell(),
        *fixture.array_circuit(),
        None,
        fixture.battery_cell().clone(),
        *fixture.battery_pack(),
        *fixture.eps(),
    )
    .expect("electrical spec without array_thermal should build");
    assert!(no_thermal.array_thermal().is_none());
    assert!(subsystem().with_electrical(no_thermal).is_ok());
}

// ----- (e) resolve_power_subsystem precedence truth table ----------------------

#[test]
fn resolve_power_subsystem_precedence_truth_table() {
    let explicit = subsystem_with_battery(battery(64.0, 0.8));
    let craft_with_power = spacecraft()
        .with_power(subsystem())
        .expect("spacecraft with power should validate");
    let craft_without_power = spacecraft();

    // Explicit Some wins over spacecraft Some.
    let resolved = resolve_power_subsystem(Some(&explicit), Some(&craft_with_power))
        .expect("explicit should win");
    assert_eq!(resolved.battery().capacity_wh(), 64.0);

    // Explicit None with spacecraft power returns the spacecraft subsystem.
    let resolved = resolve_power_subsystem(None, Some(&craft_with_power))
        .expect("spacecraft power should be the fallback");
    assert_eq!(resolved.battery().capacity_wh(), 100.0);

    // Both None returns None.
    assert!(resolve_power_subsystem(None, None).is_none());

    // Spacecraft without power returns None.
    assert!(resolve_power_subsystem(None, Some(&craft_without_power)).is_none());
}

// ----- (f) BatterySpec::soc_floor oracle ---------------------------------------

#[test]
fn soc_floor_oracle_and_floor_wh_consistency() {
    // dod 0.8 -> soc_floor 0.2 within 1e-12 relative.
    let spec = battery(100.0, 0.8);
    let soc_floor = spec.soc_floor();
    assert!(
        ((soc_floor - 0.2) / 0.2).abs() <= 1e-12,
        "soc_floor {soc_floor} should equal 0.2 within 1e-12 relative"
    );

    // dod exactly 1.0 -> soc_floor exactly 0.0 (1.0 - 1.0 is exact).
    let full_dod =
        BatterySpec::new(100.0, 1.0, 0.95, 0.9).expect("battery with DoD limit 1.0 should build");
    assert_eq!(full_dod.soc_floor(), 0.0);

    // Consistency with the Wh twin: capacity_wh * soc_floor equals
    // floor_wh within 1e-12 relative (bitwise NOT required — different
    // op order between the two single homes).
    let via_soc = spec.capacity_wh() * spec.soc_floor();
    let floor_wh = spec.floor_wh();
    assert!(
        ((via_soc - floor_wh) / floor_wh).abs() <= 1e-12,
        "capacity_wh * soc_floor = {via_soc} should equal floor_wh = {floor_wh} \
         within 1e-12 relative"
    );
}

// ----- (g) Clone / PartialEq round trip including the new fields ---------------

#[test]
fn clone_partial_eq_round_trip_includes_p3_fields() {
    let original = subsystem()
        .with_electrical(electrical_fixture())
        .expect("with_electrical should validate")
        .with_initial_soc(0.5)
        .expect("with_initial_soc should validate");
    let cloned = original.clone();
    assert_eq!(cloned, original);

    // Differ in fidelity only.
    let downgraded = cloned
        .clone()
        .with_fidelity(PowerModelFidelity::EnergyBalance)
        .expect("EnergyBalance downgrade should validate");
    assert_ne!(downgraded, original);

    // Differ in initial_soc only.
    let refilled = cloned
        .with_initial_soc(1.0)
        .expect("with_initial_soc(1.0) should validate");
    assert_ne!(refilled, original);

    // Differ in electrical only (legacy subsystem has none).
    let legacy = subsystem()
        .with_initial_soc(0.5)
        .expect("with_initial_soc should validate");
    assert_ne!(legacy, original);
}
