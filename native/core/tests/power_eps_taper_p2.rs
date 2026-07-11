//! P2 charge-management guards — taper factor, step charge headroom,
//! and the charge/shunt split in `power/eps/taper.rs`.
//!
//! Test names are frozen for the P2 VALIDATION_MATRIX rows — do not
//! rename. Fully deterministic: no RNG, no SPICE, no Context.
//!
//! Frozen sign convention under test: battery current positive =
//! CHARGING; battery power positive = power INTO the battery.

use native_core::power::{
    electrical::{BatteryCellModel, BatteryPackModel, VocSocTable},
    eps::{apply_charge, charge_headroom_current_a, charge_headroom_power_w, taper_factor},
};

/// Relative-error helper against a non-zero expected value.
fn assert_rel(actual: f64, expected: f64, tol: f64, what: &str) {
    let rel = ((actual - expected) / expected).abs();
    assert!(
        rel <= tol,
        "{what}: actual {actual}, expected {expected}, rel err {rel} > {tol}"
    );
}

/// Flat (constant-voltage) Voc table for closed-form oracles.
fn flat_table(voc_v: f64) -> VocSocTable {
    VocSocTable::new(vec![(0.0, voc_v), (1.0, voc_v)]).expect("flat table should build")
}

/// 1s1p pack from a flat-table cell.
fn flat_pack(
    voc_v: f64,
    r_int_ohm: f64,
    capacity_ah: f64,
    coulombic_efficiency: Option<f64>,
) -> BatteryPackModel {
    let cell = BatteryCellModel::new(
        flat_table(voc_v),
        r_int_ohm,
        capacity_ah,
        coulombic_efficiency,
    )
    .expect("cell should build");
    BatteryPackModel::new(cell, 1, 1).expect("pack should build")
}

/// (1) Taper-band boundaries are bit-exact.
///
/// Strictly below and exactly at `soc_taper_start` the factor is
/// exactly `1.0`; at SoC `1.0` and above it is exactly `0.0`; a NaN SoC
/// clamps to `0.0` (fail-soft, never propagates) and returns exactly
/// `1.0`.
#[test]
fn taper_factor_boundaries_are_exact() {
    let start = 0.8;

    // Strictly below and exactly at the taper start: exactly 1.0.
    assert_eq!(taper_factor(0.2, start).to_bits(), 1.0f64.to_bits());
    assert_eq!(taper_factor(0.79, start).to_bits(), 1.0f64.to_bits());
    assert_eq!(taper_factor(start, start).to_bits(), 1.0f64.to_bits());

    // At full SoC and above: exactly 0.0.
    assert_eq!(taper_factor(1.0, start).to_bits(), 0.0f64.to_bits());
    assert_eq!(taper_factor(1.5, start).to_bits(), 0.0f64.to_bits());
    assert_eq!(
        taper_factor(f64::INFINITY, start).to_bits(),
        0.0f64.to_bits()
    );

    // NaN SoC clamps to 0.0 (fail-soft) and lands at exactly 1.0.
    assert_eq!(taper_factor(f64::NAN, start).to_bits(), 1.0f64.to_bits());
}

/// (2) In-band factor bit-equals the frozen linear closed form.
///
/// For `soc_taper_start = 0.8` and in-band SoC values the factor is
/// bit-identical to `(1.0 - s) / (1.0 - 0.8)` recomputed test-side —
/// the same frozen expression (to_bits tolerance 0).
#[test]
fn taper_factor_matches_linear_closed_form_in_band() {
    let start = 0.8;
    for s in [0.85, 0.9, 0.95, 0.984375] {
        let expected = (1.0 - s) / (1.0 - 0.8);
        assert_eq!(
            taper_factor(s, start).to_bits(),
            expected.to_bits(),
            "taper factor at soc {s} must bit-equal the linear closed form"
        );
    }
}

/// (3) MILESTONE KEY TEST (plan oracle) — charge power monotonically
/// decreasing in the taper band.
///
/// Deterministic sweep, NO RNG: fixed net 100 W, huge-capacity
/// zero-resistance pack (the headroom cap never binds), 64 evenly
/// spaced SoC values strictly increasing across (0.8, 1.0). The
/// `apply_charge` battery power is STRICTLY decreasing along the sweep,
/// the shunt power strictly increasing, and the split bit-conserves
/// 100 W at every point.
#[test]
fn taper_charge_power_monotonically_decreasing_in_band() {
    let net_w = 100.0;
    let start = 0.8;
    let dt_s = 60.0;
    // Huge capacity, zero resistance: headroom cap far above the taper.
    let pack = flat_pack(32.0, 0.0, 1.0e9, None);

    let mut prev_battery = f64::INFINITY;
    let mut prev_shunt = f64::NEG_INFINITY;
    for index in 0..64 {
        // Strictly inside (0.8, 1.0): 0.8 + (i+1) * 0.2 / 65.
        let soc = 0.8 + ((index + 1) as f64) * 0.2 / 65.0;
        assert!(soc > 0.8 && soc < 1.0, "sweep must stay strictly in band");

        let split = apply_charge(net_w, &pack, soc, dt_s, start);
        assert!(
            split.battery_p_w < prev_battery,
            "battery power must be strictly decreasing: {} then {} at soc {soc}",
            prev_battery,
            split.battery_p_w
        );
        assert!(
            split.shunt_p_w > prev_shunt,
            "shunt power must be strictly increasing: {} then {} at soc {soc}",
            prev_shunt,
            split.shunt_p_w
        );
        assert_eq!(
            (split.battery_p_w + split.shunt_p_w).to_bits(),
            net_w.to_bits(),
            "split must bit-conserve the net power at soc {soc}"
        );
        prev_battery = split.battery_p_w;
        prev_shunt = split.shunt_p_w;
    }
}

/// (4) Zero-resistance headroom closed form.
///
/// Flat 32 V table, r = 0, 4 Ah, unit efficiency: the headroom power at
/// SoC 0.75 over 450 s equals `32 * 0.25 * 4 * 3600 / 450` (1e-12
/// relative); the quadratic-solve current for that power equals the
/// headroom current (1e-12 relative); and one coulomb-counting step at
/// that current lands SoC at exactly 1.0 (1e-12 absolute).
#[test]
fn charge_headroom_closed_form_zero_resistance() {
    let pack = flat_pack(32.0, 0.0, 4.0, None);
    let soc = 0.75;
    let dt_s = 450.0;

    let expected_power = 32.0 * 0.25 * 4.0 * 3600.0 / 450.0;
    let power = charge_headroom_power_w(&pack, soc, dt_s);
    assert_rel(power, expected_power, 1e-12, "headroom power closed form");

    let i_headroom = charge_headroom_current_a(&pack, soc, dt_s);
    let i_recovered = pack.current_for_terminal_power_a(soc, power);
    assert_rel(
        i_recovered,
        i_headroom,
        1e-12,
        "quadratic-solve current must recover the headroom current",
    );

    let soc_next = soc + pack.delta_soc(i_recovered, dt_s);
    assert!(
        (soc_next - 1.0).abs() <= 1e-12,
        "one headroom step must land SoC at 1.0, got {soc_next}"
    );
}

/// (5) MILESTONE KEY TEST (plan oracle) — the taper + headroom cap
/// never overshoots full SoC.
///
/// Deterministic grid sweep (no RNG) over SoC, step, net power,
/// internal resistance, and coulombic efficiency: for every
/// combination, stepping the pack by the current that delivers the
/// split battery power never carries SoC above `1.0 + 1e-12`, and the
/// split bit-conserves the net.
#[test]
fn taper_never_overshoots_soc_one_property() {
    let start = 0.8;
    for soc_index in 0..9 {
        // 9 values spanning [0.8, 1.0] inclusive.
        let soc = 0.8 + (soc_index as f64) * 0.025;
        for dt_s in [1.0, 10.0, 60.0, 600.0] {
            for net_w in [5.0, 50.0, 500.0] {
                for r_int_ohm in [0.0, 0.05] {
                    for efficiency in [None, Some(0.95)] {
                        let pack = flat_pack(32.0, r_int_ohm, 4.0, efficiency);
                        let split = apply_charge(net_w, &pack, soc, dt_s, start);
                        let i_a = pack.current_for_terminal_power_a(soc, split.battery_p_w);
                        let soc_next = soc + pack.delta_soc(i_a, dt_s);
                        assert!(
                            soc_next <= 1.0 + 1e-12,
                            "SoC overshoot: soc {soc}, dt {dt_s}, net {net_w}, r {r_int_ohm}, \
                             eff {efficiency:?} gave {soc_next}"
                        );
                        assert_eq!(
                            (split.battery_p_w + split.shunt_p_w).to_bits(),
                            net_w.to_bits(),
                            "split must bit-conserve net at soc {soc}, dt {dt_s}, net {net_w}, \
                             r {r_int_ohm}, eff {efficiency:?}"
                        );
                    }
                }
            }
        }
    }
}

/// (6) Fail-soft entry guard on the split.
///
/// NaN, negative, and negative-infinity net power all give exactly
/// `0.0` battery power and exactly `0.0` shunt power — no panic, no
/// NaN in the outputs.
#[test]
fn apply_charge_fail_soft_on_nonfinite_or_negative_net() {
    let pack = flat_pack(32.0, 0.05, 4.0, Some(0.95));
    for net_w in [f64::NAN, -25.0, f64::NEG_INFINITY] {
        let split = apply_charge(net_w, &pack, 0.9, 60.0, 0.8);
        assert_eq!(
            split.battery_p_w.to_bits(),
            0.0f64.to_bits(),
            "battery power must be exactly 0.0 for net {net_w}"
        );
        assert_eq!(
            split.shunt_p_w.to_bits(),
            0.0f64.to_bits(),
            "shunt power must be exactly 0.0 for net {net_w}"
        );
    }
}

/// (7) Non-positive or non-finite step disables the headroom cap.
///
/// `dt_s` of 0.0, -1.0, and NaN give an infinite headroom current and
/// power, and `apply_charge` then returns exactly the taper power as
/// the battery power (the `min` picks the taper branch).
#[test]
fn headroom_is_infinite_for_nonpositive_dt() {
    let pack = flat_pack(32.0, 0.05, 4.0, None);
    let start = 0.8;
    let soc = 0.9;
    let net_w = 120.0;
    for dt_s in [0.0, -1.0, f64::NAN] {
        let i = charge_headroom_current_a(&pack, soc, dt_s);
        assert!(
            i.is_infinite() && i > 0.0,
            "headroom current must be +infinity for dt {dt_s}, got {i}"
        );
        let p = charge_headroom_power_w(&pack, soc, dt_s);
        assert!(
            p.is_infinite() && p > 0.0,
            "headroom power must be +infinity for dt {dt_s}, got {p}"
        );

        let split = apply_charge(net_w, &pack, soc, dt_s, start);
        let expected_taper_w = net_w * taper_factor(soc, start);
        assert_eq!(
            split.battery_p_w.to_bits(),
            expected_taper_w.to_bits(),
            "battery power must be exactly the taper power for dt {dt_s}"
        );
    }
}

/// (8) Bit-determinism of the split math.
///
/// Two identical 100-point sweeps of `apply_charge` produce
/// bit-identical `ChargeSplit` sequences (to_bits tolerance 0) — no
/// RNG anywhere.
#[test]
fn taper_math_is_bit_deterministic() {
    let pack = flat_pack(28.8, 0.02, 6.0, Some(0.97));
    let start = 0.75;

    let sweep = || -> Vec<(u64, u64)> {
        (0..100)
            .map(|index| {
                let soc = (index as f64) / 99.0;
                let net_w = 5.0 + (index as f64) * 3.0;
                let dt_s = 30.0;
                let split = apply_charge(net_w, &pack, soc, dt_s, start);
                (split.battery_p_w.to_bits(), split.shunt_p_w.to_bits())
            })
            .collect()
    };

    let first = sweep();
    let second = sweep();
    assert_eq!(
        first, second,
        "two identical sweeps must be bit-identical (to_bits tolerance 0)"
    );
}
