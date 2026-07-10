//! P3 EPS spec public-API integration tests — owned by package
//! `p3-eps-spec`.
//!
//! Covers the mission-layer [`EpsSpec`] (validation single-homed with
//! the P2 `EpsModel::new`), the [`EpsModel::from_spec`] lowering with
//! its single SoC-floor derivation from [`BatterySpec::soc_floor`]
//! (frozen convention 2: `soc_floor = 1 - depth_of_discharge_limit`),
//! and the moved [`EpsTopology`] path lock. Compiles as a separate
//! crate, so it locks the public re-export wiring.

use native_core::{
    analysis::LeibnizError,
    mission::power::{BatterySpec, EpsSpec, EpsTopology},
    power::eps::EpsModel,
};

/// Expect a `LeibnizError::Validation` whose message names the field,
/// and return the exact message text (the P2 assertion idiom).
fn expect_validation<T: core::fmt::Debug>(
    result: Result<T, LeibnizError>,
    field: &str,
    what: &str,
) -> String {
    match result {
        Err(LeibnizError::Validation(message)) => {
            assert!(
                message.contains(field),
                "{what}: validation message {message:?} must name {field:?}"
            );
            message
        }
        other => panic!("{what}: expected a validation error, got {other:?}"),
    }
}

/// (a) Happy path: getters echo the constructor arguments exactly for
/// both topologies; the closed boundary values (`harness_efficiency`
/// exactly 1.0, `soc_taper_start` exactly 0.0) are accepted.
#[test]
fn eps_spec_happy_path_getters_echo() {
    let det = EpsSpec::new(EpsTopology::DirectEnergyTransfer, 0.97, 0.9)
        .expect("DET EPS spec should build");
    assert_eq!(det.topology(), EpsTopology::DirectEnergyTransfer);
    assert_eq!(det.harness_efficiency().to_bits(), 0.97f64.to_bits());
    assert_eq!(det.soc_taper_start().to_bits(), 0.9f64.to_bits());

    let ppt_topology = EpsTopology::PeakPowerTracking {
        mppt_efficiency: 0.95,
    };
    let ppt = EpsSpec::new(ppt_topology, 0.98, 0.85).expect("PPT EPS spec should build");
    assert_eq!(ppt.topology(), ppt_topology);
    assert_eq!(ppt.harness_efficiency().to_bits(), 0.98f64.to_bits());
    assert_eq!(ppt.soc_taper_start().to_bits(), 0.85f64.to_bits());

    // Closed boundaries: harness_efficiency exactly 1.0 (fraction
    // half-open (0, 1], 1.0 accepted) and soc_taper_start exactly 0.0
    // (window at least 0, strictly below 1).
    let boundary = EpsSpec::new(EpsTopology::DirectEnergyTransfer, 1.0, 0.0)
        .expect("boundary values should construct");
    assert_eq!(boundary.harness_efficiency().to_bits(), 1.0f64.to_bits());
    assert_eq!(boundary.soc_taper_start().to_bits(), 0.0f64.to_bits());
}

/// (b) Rejections name the offending field: harness_efficiency outside
/// the half-open (0, 1], mppt_efficiency likewise (through the
/// `PeakPowerTracking` variant), and soc_taper_start outside the
/// [0, 1) window (strictly below 1) each fail validation.
#[test]
fn eps_spec_rejections_name_the_field() {
    let det = EpsTopology::DirectEnergyTransfer;

    for bad in [0.0, 1.5, f64::NAN] {
        expect_validation(
            EpsSpec::new(det, bad, 0.5),
            "eps harness_efficiency",
            &format!("harness_efficiency {bad}"),
        );
    }
    for bad in [0.0, 1.5] {
        expect_validation(
            EpsSpec::new(
                EpsTopology::PeakPowerTracking {
                    mppt_efficiency: bad,
                },
                0.95,
                0.5,
            ),
            "eps mppt_efficiency",
            &format!("mppt_efficiency {bad}"),
        );
    }
    // The taper window is at least 0 and STRICTLY below 1: exactly 1.0
    // is rejected.
    for bad in [-0.1, 1.0, f64::NAN] {
        expect_validation(
            EpsSpec::new(det, 0.95, bad),
            "eps soc_taper_start",
            &format!("soc_taper_start {bad}"),
        );
    }
}

/// (c) `EpsModel::from_spec` lowering: getters echo the spec exactly,
/// and the SoC floor is bit-equal (to_bits, tolerance 0) to both
/// `1.0 - depth_of_discharge_limit` computed the same way and to
/// `battery.soc_floor()` — the single derivation point (frozen
/// convention 2).
#[test]
fn eps_model_from_spec_derives_soc_floor_from_battery() {
    let battery = BatterySpec::new(100.0, 0.8, 0.95, 0.9).expect("battery should build");
    let topology = EpsTopology::PeakPowerTracking {
        mppt_efficiency: 0.95,
    };
    let spec = EpsSpec::new(topology, 0.97, 0.9).expect("EPS spec should build");
    let model = EpsModel::from_spec(&spec, &battery).expect("from_spec should lower");

    assert_eq!(model.topology(), spec.topology());
    assert_eq!(
        model.harness_efficiency().to_bits(),
        spec.harness_efficiency().to_bits()
    );
    assert_eq!(
        model.soc_taper_start().to_bits(),
        spec.soc_taper_start().to_bits()
    );
    let expected_floor: f64 = 1.0 - 0.8;
    assert_eq!(model.soc_floor().to_bits(), expected_floor.to_bits());
    assert_eq!(model.soc_floor().to_bits(), battery.soc_floor().to_bits());
}

/// (c) continued: with `depth_of_discharge_limit` exactly 1.0 (the
/// whole capacity usable) the derived floor is exactly 0.0.
#[test]
fn eps_model_from_spec_full_dod_gives_zero_floor() {
    let battery = BatterySpec::new(100.0, 1.0, 0.95, 0.9).expect("battery should build");
    let spec =
        EpsSpec::new(EpsTopology::DirectEnergyTransfer, 0.97, 0.9).expect("EPS spec should build");
    let model = EpsModel::from_spec(&spec, &battery).expect("from_spec should lower");
    assert_eq!(model.soc_floor().to_bits(), 0.0f64.to_bits());
    assert_eq!(battery.soc_floor().to_bits(), 0.0f64.to_bits());
}

/// (d) Single validation home: an invalid value fails IDENTICALLY
/// (same message text) through `EpsSpec::new` and through
/// `EpsModel::new` — proving both constructors call the same
/// single-homed helpers in `mission::power::eps`.
#[test]
fn eps_spec_and_model_share_one_validation_home() {
    let det = EpsTopology::DirectEnergyTransfer;
    let cases: [(EpsTopology, f64, f64, &str, &str); 3] = [
        (
            det,
            1.5,
            0.5,
            "eps harness_efficiency",
            "harness_efficiency",
        ),
        (det, 0.95, 1.0, "eps soc_taper_start", "soc_taper_start"),
        (
            EpsTopology::PeakPowerTracking {
                mppt_efficiency: 0.0,
            },
            0.95,
            0.5,
            "eps mppt_efficiency",
            "mppt_efficiency",
        ),
    ];
    for (topology, harness_efficiency, soc_taper_start, field, what) in cases {
        let spec_message = expect_validation(
            EpsSpec::new(topology, harness_efficiency, soc_taper_start),
            field,
            &format!("EpsSpec::new {what}"),
        );
        let model_message = expect_validation(
            EpsModel::new(topology, harness_efficiency, soc_taper_start, 0.2),
            field,
            &format!("EpsModel::new {what}"),
        );
        assert_eq!(
            spec_message, model_message,
            "{what}: EpsSpec::new and EpsModel::new must reject with the \
             same message (single validation home)"
        );
    }
}

/// (e) Path lock: the moved `EpsTopology` stays reachable — as ONE type
/// — at every pre-P3 path (the solve.rs re-import) plus its new
/// `mission::power` home (identity fn-pointer coercion idiom from
/// `power_domain_p0.rs`).
#[test]
fn eps_topology_paths_are_one_type() {
    let _: fn(native_core::power::EpsTopology) -> native_core::mission::power::EpsTopology = |x| x;
    let _: fn(native_core::power::eps::EpsTopology) -> native_core::mission::power::EpsTopology =
        |x| x;
    let _: fn(
        native_core::power::eps::solve::EpsTopology,
    ) -> native_core::mission::power::EpsTopology = |x| x;
}

/// The SoC floor single home: the SoC twin of `floor_wh` (frozen
/// convention 2), single-homed in `BatterySpec::soc_floor`.
#[test]
fn soc_floor_is_one_minus_dod_limit() {
    let battery = BatterySpec::new(100.0, 0.8, 0.95, 0.9).expect("battery should build");
    assert_eq!(
        battery.soc_floor().to_bits(),
        (1.0 - battery.depth_of_discharge_limit()).to_bits()
    );
}
