//! P6 power analysis metrics: closed-form oracles on CONSTRUCTED
//! [`PowerTelemetry`] values (owned by p6-analysis-metrics).
//!
//! Tolerances per the plan: closed-form energies within 1e-12 relative;
//! fractions and margins within 1e-12 absolute; FEC sawtooth and
//! first-occurrence minimum exact (`assert_eq!`); final-sample
//! invariance bit-identical via `f64::to_bits`.

use native_core::analysis::{
    LeibnizError,
    power::{
        PowerLoadChannel, PowerTelemetry, battery_throughput_fec, dod_margin, min_soc,
        per_orbit_energy_balance, per_source_energy_shares, worst_eclipse,
    },
};

const REL_TOL: f64 = 1e-12;
const ABS_TOL: f64 = 1e-12;

fn assert_rel_close(actual: f64, expected: f64, what: &str) {
    let rel = ((actual - expected) / expected).abs();
    assert!(
        rel <= REL_TOL,
        "{what}: actual {actual}, expected {expected}, rel err {rel}"
    );
}

fn assert_abs_close(actual: f64, expected: f64, what: &str) {
    let abs = (actual - expected).abs();
    assert!(
        abs <= ABS_TOL,
        "{what}: actual {actual}, expected {expected}, abs err {abs}"
    );
}

fn uniform_grid(n: usize, step_s: f64) -> Vec<f64> {
    (0..n).map(|i| i as f64 * step_s).collect()
}

fn expect_validation_naming(result: Result<(), LeibnizError>, channel: &str, what: &str) {
    match result {
        Err(LeibnizError::Validation(msg)) => assert!(
            msg.contains(channel),
            "{what}: validation message {msg:?} does not name `{channel}`"
        ),
        Err(other) => panic!("{what}: expected Validation error, got {other:?}"),
        Ok(()) => panic!("{what}: expected Err, got Ok"),
    }
}

#[test]
fn min_soc_closed_form_first_occurrence() {
    // V-shaped SoC with the minimum 0.25 repeated at indices 2 and 3:
    // ties must resolve to the FIRST occurrence.
    let telemetry = PowerTelemetry {
        times_s: vec![0.0, 10.0, 20.0, 30.0, 40.0],
        soc: vec![1.0, 0.5, 0.25, 0.25, 0.75],
        ..Default::default()
    };

    let result = min_soc(&telemetry).expect("min_soc on valid shapes");
    assert_eq!(result.soc, 0.25);
    assert_eq!(result.epoch_et_s, 20.0);
    assert_eq!(result.sample_index, 2);
}

#[test]
fn dod_margin_closed_form_and_rejections() {
    let telemetry = PowerTelemetry {
        times_s: vec![0.0, 10.0, 20.0],
        soc: vec![1.0, 0.45, 0.8],
        ..Default::default()
    };

    let margin = dod_margin(&telemetry, 0.2).expect("dod_margin on valid floor");
    assert_abs_close(margin, 0.45 - 0.2, "dod margin");

    assert!(
        dod_margin(&telemetry, f64::NAN).is_err(),
        "NaN floor must be rejected"
    );
    assert!(
        dod_margin(&telemetry, 1.0).is_err(),
        "floor of 1.0 must be rejected"
    );
    assert!(
        dod_margin(&telemetry, -0.1).is_err(),
        "negative floor must be rejected"
    );
}

#[test]
fn per_orbit_energy_balance_two_orbit_closed_form() {
    // Uniform 60 s grid spanning exactly two 1800 s orbits: 61 samples,
    // 60 steps, 30 per orbit. Constant 300 W array / 100 W load.
    let n = 61;
    let telemetry = PowerTelemetry {
        times_s: uniform_grid(n, 60.0),
        array_p_w: vec![300.0; n],
        load_p_w: vec![100.0; n],
        ..Default::default()
    };

    let orbits = per_orbit_energy_balance(&telemetry, 1800.0).expect("two-orbit balance");
    assert_eq!(orbits.len(), 2);
    for (k, orbit) in orbits.iter().enumerate() {
        assert_eq!(orbit.orbit_index, k);
        assert_eq!(orbit.start_et_s, k as f64 * 1800.0);
        assert_eq!(orbit.end_et_s, (k + 1) as f64 * 1800.0);
        // 300 W * 1800 s / 3600 = 150 Wh; 100 W * 1800 s / 3600 = 50 Wh.
        assert_rel_close(orbit.array_wh, 150.0, "orbit array_wh");
        assert_rel_close(orbit.load_wh, 50.0, "orbit load_wh");
        assert_rel_close(orbit.net_wh, 100.0, "orbit net_wh");
    }
}

#[test]
fn per_orbit_energy_balance_partial_trailing_orbit() {
    // 2.5 periods of 1800 s on a uniform 60 s grid: 76 samples, 75
    // steps; the trailing half orbit receives 15 steps.
    let n = 76;
    let telemetry = PowerTelemetry {
        times_s: uniform_grid(n, 60.0),
        array_p_w: vec![300.0; n],
        load_p_w: vec![100.0; n],
        ..Default::default()
    };

    let orbits = per_orbit_energy_balance(&telemetry, 1800.0).expect("partial-orbit balance");
    assert_eq!(orbits.len(), 3);

    for (k, orbit) in orbits.iter().take(2).enumerate() {
        assert_eq!(orbit.orbit_index, k);
        assert_rel_close(orbit.array_wh, 150.0, "full orbit array_wh");
        assert_rel_close(orbit.load_wh, 50.0, "full orbit load_wh");
        assert_rel_close(orbit.net_wh, 100.0, "full orbit net_wh");
    }

    // Trailing partial orbit: 15 steps * 60 s of coverage, but NOMINAL
    // window bounds [3600, 5400].
    let partial = &orbits[2];
    assert_eq!(partial.orbit_index, 2);
    assert_eq!(partial.start_et_s, 3600.0);
    assert_eq!(partial.end_et_s, 5400.0);
    assert_rel_close(partial.array_wh, 75.0, "partial orbit array_wh");
    assert_rel_close(partial.load_wh, 25.0, "partial orbit load_wh");
    assert_rel_close(partial.net_wh, 50.0, "partial orbit net_wh");
}

#[test]
fn per_orbit_energy_balance_rejects_bad_period() {
    let n = 4;
    let telemetry = PowerTelemetry {
        times_s: uniform_grid(n, 60.0),
        array_p_w: vec![300.0; n],
        load_p_w: vec![100.0; n],
        ..Default::default()
    };

    assert!(
        per_orbit_energy_balance(&telemetry, f64::NAN).is_err(),
        "NaN period must be rejected"
    );
    assert!(
        per_orbit_energy_balance(&telemetry, 0.0).is_err(),
        "zero period must be rejected"
    );
    assert!(
        per_orbit_energy_balance(&telemetry, -1800.0).is_err(),
        "negative period must be rejected"
    );
}

#[test]
fn per_orbit_energy_balance_rejects_overflowing_orbit_index() {
    // A 1e-17 s period over a 6001 s span puts the last step start at
    // orbit index ~6e20 — past both the 2^53 f64 exactness limit and
    // `usize::MAX`. The saturating f64 -> usize cast previously made
    // `orbit_index + 1` overflow (debug panic; release wrap producing an
    // orbit whose nominal end precedes its start). Must be a loud
    // validation error naming the period instead.
    let telemetry = PowerTelemetry {
        times_s: vec![0.0, 6000.0, 6001.0],
        array_p_w: vec![300.0; 3],
        load_p_w: vec![100.0; 3],
        ..Default::default()
    };
    expect_validation_naming(
        per_orbit_energy_balance(&telemetry, 1.0e-17).map(|_| ()),
        "orbit_period_s",
        "overflow-scale orbit index",
    );
}

#[test]
fn worst_eclipse_closed_form() {
    // Two eclipse runs on a uniform 10 s grid: a deep 3-sample run
    // (nu = 0.0, indices 1..=3) and a LONGER 5-sample penumbral run
    // (nu = 0.6, indices 6..=10). Worst is the longer run.
    let times_s = uniform_grid(12, 10.0);
    let shadow_fraction = vec![1.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.6, 0.6, 0.6, 0.6, 0.6, 1.0];
    let telemetry = PowerTelemetry {
        times_s,
        shadow_fraction,
        ..Default::default()
    };

    let stats = worst_eclipse(&telemetry)
        .expect("worst_eclipse on valid shapes")
        .expect("two eclipse runs present");
    assert_eq!(stats.count, 2);
    assert_eq!(stats.worst_duration_s, 40.0);
    assert_eq!(stats.worst_depth, 1.0 - 0.6);
    assert_eq!(stats.worst_start_et_s, 60.0);
    assert_eq!(stats.worst_end_et_s, 100.0);

    // Always lit: Ok(None).
    let lit = PowerTelemetry {
        times_s: uniform_grid(4, 10.0),
        shadow_fraction: vec![1.0; 4],
        ..Default::default()
    };
    assert_eq!(worst_eclipse(&lit).expect("always-lit is valid"), None);

    // A single-sample run has duration exactly 0.0 (grid-quantized).
    let single = PowerTelemetry {
        times_s: vec![0.0, 10.0, 20.0],
        shadow_fraction: vec![1.0, 0.5, 1.0],
        ..Default::default()
    };
    let stats = worst_eclipse(&single)
        .expect("single-sample run is valid")
        .expect("one eclipse run present");
    assert_eq!(stats.count, 1);
    assert_eq!(stats.worst_duration_s, 0.0);
    assert_eq!(stats.worst_depth, 0.5);
    assert_eq!(stats.worst_start_et_s, 10.0);
    assert_eq!(stats.worst_end_et_s, 10.0);
}

#[test]
fn per_source_energy_shares_closed_form() {
    // Two constant channels (30 W and 10 W) on a uniform 60 s grid:
    // energies 30*180/3600 = 1.5 Wh and 10*180/3600 = 0.5 Wh, so
    // fractions 0.75 and 0.25.
    let n = 4;
    let telemetry = PowerTelemetry {
        times_s: uniform_grid(n, 60.0),
        load_channels: vec![
            PowerLoadChannel {
                name: "payload".to_string(),
                power_w: vec![30.0; n],
            },
            PowerLoadChannel {
                name: "bus".to_string(),
                power_w: vec![10.0; n],
            },
        ],
        ..Default::default()
    };

    let shares = per_source_energy_shares(&telemetry).expect("shares on valid shapes");
    assert_eq!(shares.len(), 2);
    assert_eq!(shares[0].name, "payload");
    assert_eq!(shares[1].name, "bus");
    assert_rel_close(shares[0].energy_wh, 1.5, "payload energy_wh");
    assert_rel_close(shares[1].energy_wh, 0.5, "bus energy_wh");
    assert_abs_close(shares[0].fraction, 0.75, "payload fraction");
    assert_abs_close(shares[1].fraction, 0.25, "bus fraction");
    assert_abs_close(
        shares[0].fraction + shares[1].fraction,
        1.0,
        "fractions sum",
    );

    // All-zero channels: total 0.0 gives fractions exactly 0.0 (no NaN).
    let zero = PowerTelemetry {
        times_s: uniform_grid(n, 60.0),
        load_channels: vec![
            PowerLoadChannel {
                name: "payload".to_string(),
                power_w: vec![0.0; n],
            },
            PowerLoadChannel {
                name: "bus".to_string(),
                power_w: vec![0.0; n],
            },
        ],
        ..Default::default()
    };
    let shares = per_source_energy_shares(&zero).expect("all-zero shares are valid");
    for share in &shares {
        assert_eq!(share.energy_wh, 0.0);
        assert_eq!(share.fraction, 0.0);
    }
}

#[test]
fn battery_throughput_fec_sawtooth_exact() {
    // Dyadic sawtooth 1.0 -> 0.5 -> 1.0 repeated N = 4 times: eight
    // |delta| = 0.5 steps, so FEC = 8 * 0.5 / 2 = N * 0.5 exactly.
    let n_cycles = 4usize;
    let mut soc = vec![1.0];
    for _ in 0..n_cycles {
        soc.push(0.5);
        soc.push(1.0);
    }
    let telemetry = PowerTelemetry {
        times_s: uniform_grid(soc.len(), 10.0),
        soc,
        ..Default::default()
    };

    let fec = battery_throughput_fec(&telemetry).expect("fec on valid shapes");
    assert_eq!(fec, n_cycles as f64 * 0.5);
}

#[test]
fn final_sample_contributes_no_energy() {
    // Mutating ONLY the final sample of every integrated channel must
    // leave both energy metrics BIT-identical (the ZOH final-sample
    // convention: no step follows the last sample).
    let n = 31;
    let mut telemetry = PowerTelemetry {
        times_s: uniform_grid(n, 60.0),
        array_p_w: (0..n).map(|i| 250.0 + i as f64).collect(),
        load_p_w: (0..n).map(|i| 80.0 + 0.5 * i as f64).collect(),
        load_channels: vec![PowerLoadChannel {
            name: "payload".to_string(),
            power_w: (0..n).map(|i| 12.0 + 0.25 * i as f64).collect(),
        }],
        ..Default::default()
    };

    let orbits_before = per_orbit_energy_balance(&telemetry, 600.0).expect("balance before");
    let shares_before = per_source_energy_shares(&telemetry).expect("shares before");

    // Mutate ONLY the final sample of each integrated channel.
    telemetry.array_p_w[n - 1] = 9999.0;
    telemetry.load_p_w[n - 1] = -4321.0;
    telemetry.load_channels[0].power_w[n - 1] = 777.0;

    let orbits_after = per_orbit_energy_balance(&telemetry, 600.0).expect("balance after");
    let shares_after = per_source_energy_shares(&telemetry).expect("shares after");

    assert_eq!(orbits_before.len(), orbits_after.len());
    for (before, after) in orbits_before.iter().zip(&orbits_after) {
        assert_eq!(before.orbit_index, after.orbit_index);
        assert_eq!(before.start_et_s.to_bits(), after.start_et_s.to_bits());
        assert_eq!(before.end_et_s.to_bits(), after.end_et_s.to_bits());
        assert_eq!(before.array_wh.to_bits(), after.array_wh.to_bits());
        assert_eq!(before.load_wh.to_bits(), after.load_wh.to_bits());
        assert_eq!(before.net_wh.to_bits(), after.net_wh.to_bits());
    }

    assert_eq!(shares_before.len(), shares_after.len());
    for (before, after) in shares_before.iter().zip(&shares_after) {
        assert_eq!(before.name, after.name);
        assert_eq!(before.energy_wh.to_bits(), after.energy_wh.to_bits());
        assert_eq!(before.fraction.to_bits(), after.fraction.to_bits());
    }
}

#[test]
fn metrics_reject_shape_mismatch() {
    let times_s = uniform_grid(4, 10.0);

    // Each metric rejects a mismatched read channel, naming it.
    let bad_soc = PowerTelemetry {
        times_s: times_s.clone(),
        soc: vec![1.0; 3],
        ..Default::default()
    };
    expect_validation_naming(min_soc(&bad_soc).map(|_| ()), "soc", "min_soc");
    expect_validation_naming(dod_margin(&bad_soc, 0.2).map(|_| ()), "soc", "dod_margin");
    expect_validation_naming(
        battery_throughput_fec(&bad_soc).map(|_| ()),
        "soc",
        "battery_throughput_fec",
    );

    let bad_array = PowerTelemetry {
        times_s: times_s.clone(),
        array_p_w: vec![300.0; 3],
        load_p_w: vec![100.0; 4],
        ..Default::default()
    };
    expect_validation_naming(
        per_orbit_energy_balance(&bad_array, 1800.0).map(|_| ()),
        "array_p_w",
        "per_orbit_energy_balance array",
    );

    let bad_load = PowerTelemetry {
        times_s: times_s.clone(),
        array_p_w: vec![300.0; 4],
        load_p_w: vec![100.0; 5],
        ..Default::default()
    };
    expect_validation_naming(
        per_orbit_energy_balance(&bad_load, 1800.0).map(|_| ()),
        "load_p_w",
        "per_orbit_energy_balance load",
    );

    let bad_shadow = PowerTelemetry {
        times_s: times_s.clone(),
        shadow_fraction: vec![1.0; 2],
        ..Default::default()
    };
    expect_validation_naming(
        worst_eclipse(&bad_shadow).map(|_| ()),
        "shadow_fraction",
        "worst_eclipse",
    );

    let bad_channel = PowerTelemetry {
        times_s: times_s.clone(),
        load_channels: vec![PowerLoadChannel {
            name: "payload".to_string(),
            power_w: vec![30.0; 5],
        }],
        ..Default::default()
    };
    expect_validation_naming(
        per_source_energy_shares(&bad_channel).map(|_| ()),
        "payload",
        "per_source_energy_shares",
    );

    // Empty times_s is rejected by every metric.
    let empty = PowerTelemetry::default();
    expect_validation_naming(min_soc(&empty).map(|_| ()), "times_s", "min_soc empty");
    expect_validation_naming(
        dod_margin(&empty, 0.2).map(|_| ()),
        "times_s",
        "dod_margin empty",
    );
    expect_validation_naming(
        per_orbit_energy_balance(&empty, 1800.0).map(|_| ()),
        "times_s",
        "per_orbit_energy_balance empty",
    );
    expect_validation_naming(
        worst_eclipse(&empty).map(|_| ()),
        "times_s",
        "worst_eclipse empty",
    );
    expect_validation_naming(
        per_source_energy_shares(&empty).map(|_| ()),
        "times_s",
        "per_source_energy_shares empty",
    );
    expect_validation_naming(
        battery_throughput_fec(&empty).map(|_| ()),
        "times_s",
        "battery_throughput_fec empty",
    );
}
