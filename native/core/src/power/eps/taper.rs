//! P2 charge-management math (taper + headroom + charge split) — owned by package `p2-eps-taper`.
//!
//! # Frozen conventions
//!
//! Units: power W, current A, capacity Ah, voltage V, time seconds. SoC
//! is in [0, 1] over FULL capacity. **Sign**: battery current positive =
//! CHARGING; battery power positive = power INTO the battery. Pure
//! deterministic math — no RNG, no service or spec plumbing.
//!
//! # Linear charge taper
//!
//! [`taper_factor`] clamps the SoC query with the frozen ASSIGNMENT
//! clamp `soc.max(0.0).min(1.0)` (a NaN query lands on `0.0`, never
//! propagates — mirroring `VocSocTable::voc_v_at`), returns exactly
//! `1.0` at or below `soc_taper_start`, exactly `0.0` at or above
//! `1.0`, and otherwise the frozen expression
//! `(1.0 - s) / (1.0 - soc_taper_start)` — a linear ramp from full
//! charge acceptance down to zero at full SoC.
//!
//! # Step charge headroom
//!
//! [`charge_headroom_current_a`] is the exact inverse of the frozen
//! pack coulomb counting (`delta_soc` uses
//! `i_eff = coulombic_efficiency * i` on charge): the frozen op order is
//! `(1.0 - s) * capacity_ah * SECONDS_PER_HOUR
//! / (coulombic_efficiency * dt_s)`, so charging at exactly this
//! current for `dt_s` lands SoC at exactly `1.0`. A non-finite or
//! non-positive `dt_s` returns `f64::INFINITY` (no cap — the `min` in
//! [`apply_charge`] then picks the taper power).
//! [`charge_headroom_power_w`] converts it to the pack terminal power
//! that consumes exactly the remaining SoC headroom in one step, with
//! the frozen op order `terminal_voltage_v(s, i) * i` (voltage times
//! current).
//!
//! # Charge/shunt split
//!
//! [`apply_charge`] fail-softs its entry (`net_w` non-finite or not
//! strictly positive becomes `0.0` — never panic, never NaN, the
//! `power/energy.rs` hot-path contract), then in frozen order:
//! `p_taper = n * taper_factor(...)`;
//! `p_cap = charge_headroom_power_w(...)`;
//! `battery_p_w = p_taper.min(p_cap)`; `shunt_p_w = n - battery_p_w`.
//! Invariants: `battery_p_w <= n` (the taper factor is at most `1.0`
//! and the cap only lowers it), so `shunt_p_w` is non-negative;
//! `battery_p_w + shunt_p_w` bit-equals `n`; when `p_cap` is infinite
//! the `min` picks `p_taper`. Excess power goes to the shunt per the
//! plan — a DET topology dissipates it, a PPT topology backs the
//! tracker off the same amount; the bookkeeping is identical.

use crate::power::{electrical::BatteryPackModel, energy::SECONDS_PER_HOUR};

/// Split of a positive net bus power between battery charging and shunt
/// dissipation, in W.
///
/// Frozen conventions: power in W; battery current positive = CHARGING;
/// the split participates in the per-step balance identity
/// `P_array = P_loads + P_battery_charge + P_shunt + P_losses`
/// (1e-12 relative).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ChargeSplit {
    /// Power delivered into the battery (charge positive), W.
    pub battery_p_w: f64,
    /// Power dissipated by the shunt regulator, W.
    pub shunt_p_w: f64,
}

/// Linear charge-taper factor in [0, 1] as SoC (in [0, 1] over FULL
/// capacity, frozen convention 2) rises from `soc_taper_start` to 1.
///
/// The SoC query is clamped into [0, 1] first; at or below
/// `soc_taper_start` the factor is exactly `1.0`, at or above `1.0`
/// exactly `0.0`, and in between the frozen linear form
/// `(1.0 - s) / (1.0 - soc_taper_start)`.
///
/// Caller contract: `soc_taper_start` is validated by `EpsModel`
/// (finite, at least `0.0`, strictly below `1.0`) — this function
/// assumes it and is total for any finite value.
// The frozen min/max ASSIGNMENT clamp is intentional: unlike
// `f64::clamp`, a NaN query lands on a bound instead of
// propagating NaN (fail-soft).
#[allow(clippy::manual_clamp, reason = "the frozen min/max ASSIGNMENT clamp lands a NaN operand on a bound instead of propagating NaN (fail-soft), unlike f64::clamp")]
pub fn taper_factor(soc: f64, soc_taper_start: f64) -> f64 {
    // Clamp into [0, 1] (assignment clamp; NaN lands on 0.0).
    let s = soc.max(0.0).min(1.0);
    if s <= soc_taper_start {
        return 1.0;
    }
    if s >= 1.0 {
        return 0.0;
    }
    (1.0 - s) / (1.0 - soc_taper_start)
}

/// Maximum charge current (A, charging positive) the battery can accept
/// this step without exceeding full SoC.
///
/// Exact inverse of the frozen pack coulomb counting (charge current is
/// taxed by `coulombic_efficiency` in `delta_soc`): charging at exactly
/// this current for `dt_s` lands SoC at exactly `1.0`. Frozen op order
/// `(1.0 - s) * capacity_ah * SECONDS_PER_HOUR
/// / (coulombic_efficiency * dt_s)`. A non-finite or non-positive
/// `dt_s` returns `f64::INFINITY` (no cap — the `min` in
/// [`apply_charge`] then picks the taper power).
// The frozen min/max ASSIGNMENT clamp is intentional: unlike
// `f64::clamp`, a NaN query lands on a bound instead of
// propagating NaN (fail-soft).
#[allow(clippy::manual_clamp, reason = "the frozen min/max ASSIGNMENT clamp lands a NaN operand on a bound instead of propagating NaN (fail-soft), unlike f64::clamp")]
pub fn charge_headroom_current_a(battery: &BatteryPackModel, soc: f64, dt_s: f64) -> f64 {
    if !dt_s.is_finite() || dt_s <= 0.0 {
        return f64::INFINITY;
    }
    // Clamp into [0, 1] (assignment clamp; NaN lands on 0.0).
    let s = soc.max(0.0).min(1.0);
    (1.0 - s) * battery.capacity_ah() * SECONDS_PER_HOUR
        / (battery.cell().coulombic_efficiency() * dt_s)
}

/// Maximum charge power (W) the battery can accept this step without
/// exceeding full SoC.
///
/// The pack terminal power that consumes exactly the remaining SoC
/// headroom in one step: `i = charge_headroom_current_a(...)`, and if
/// `i` is infinite the power is `f64::INFINITY`; else the frozen op
/// order `battery.terminal_voltage_v(s, i) * i` (voltage times
/// current) with the same clamped SoC.
// The frozen min/max ASSIGNMENT clamp is intentional: unlike
// `f64::clamp`, a NaN query lands on a bound instead of
// propagating NaN (fail-soft).
#[allow(clippy::manual_clamp, reason = "the frozen min/max ASSIGNMENT clamp lands a NaN operand on a bound instead of propagating NaN (fail-soft), unlike f64::clamp")]
pub fn charge_headroom_power_w(battery: &BatteryPackModel, soc: f64, dt_s: f64) -> f64 {
    let i = charge_headroom_current_a(battery, soc, dt_s);
    if i.is_infinite() {
        return f64::INFINITY;
    }
    // Clamp into [0, 1] (assignment clamp; NaN lands on 0.0).
    let s = soc.max(0.0).min(1.0);
    battery.terminal_voltage_v(s, i) * i
}

/// Split a non-negative net bus power between battery charge and shunt,
/// applying the taper factor and the step charge headroom.
///
/// Fail-soft entry guard: `net_w` non-finite or not strictly positive
/// becomes `0.0` (never panic, never NaN — the `power/energy.rs`
/// hot-path contract). Frozen order:
/// `p_taper = n * taper_factor(soc, soc_taper_start)`;
/// `p_cap = charge_headroom_power_w(battery, soc, dt_s)`;
/// `battery_p_w = p_taper.min(p_cap)`; `shunt_p_w = n - battery_p_w`.
///
/// Invariants: `battery_p_w` is at most `n` so `shunt_p_w` is
/// non-negative; `battery_p_w + shunt_p_w` bit-equals `n`; when `p_cap`
/// is infinite the `min` picks `p_taper`. Excess power goes to the
/// shunt per the plan (DET dissipates it, PPT backs off the tracker —
/// bookkeeping identical).
pub fn apply_charge(
    net_w: f64,
    battery: &BatteryPackModel,
    soc: f64,
    dt_s: f64,
    soc_taper_start: f64,
) -> ChargeSplit {
    let n = if net_w.is_finite() && net_w > 0.0 {
        net_w
    } else {
        0.0
    };
    let p_taper = n * taper_factor(soc, soc_taper_start);
    let p_cap = charge_headroom_power_w(battery, soc, dt_s);
    let battery_p_w = p_taper.min(p_cap);
    let shunt_p_w = n - battery_p_w;
    ChargeSplit {
        battery_p_w,
        shunt_p_w,
    }
}
