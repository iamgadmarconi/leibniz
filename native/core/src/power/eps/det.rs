//! P2 DirectEnergyTransfer bus operating-point solve — owned by package
//! `p2-eps-det`.
//!
//! # Topology
//!
//! In a DirectEnergyTransfer (DET) EPS the solar array, the battery, and
//! the bus loads share ONE unregulated voltage node: the array operates
//! wherever its IV curve intersects the battery terminal voltage. The
//! exact intersection is a transcendental fixed point (the array current
//! depends on the bus voltage, which depends on the battery current,
//! which depends on the array power); the plan freezes a ONE-iteration
//! scheme — one EXACT battery quadratic solve plus one array
//! re-evaluation — that is fully deterministic, loop-free, and never
//! panics.
//!
//! # Frozen conventions
//!
//! Units: voltage V, current A, power W, irradiance W/m^2, temperature
//! K; SoC in [0, 1] over FULL capacity (frozen convention 2). **Sign**:
//! battery current positive = CHARGING (frozen convention 3). Pure
//! deterministic math — no RNG, no spec plumbing.
//!
//! # FROZEN algorithm (tests replay it step by step)
//!
//! * **(a)** `s = soc.max(0.0).min(1.0)` — the frozen ASSIGNMENT clamp
//!   idiom (never `f64::clamp`): a NaN `soc` lands on the `0.0` bound
//!   instead of propagating NaN (fail-soft).
//! * **(b)** `p_load = p_load_bus_w` if finite and strictly positive,
//!   else `0.0` (fail-soft: NaN, infinite, zero, and negative load
//!   demands all count as no load).
//! * **(c)** Seed: `v0 = battery.voc_v_at(s)` — the zero-current battery
//!   terminal voltage is the documented fixed-point seed.
//! * **(d)** Array point at the seed:
//!   `i_arr0 = array.current_a(v0, g_effective_w_m2, array_temperature_k)`
//!   and `p_arr0 = v0 * i_arr0` (fail-soft `0.0` current on non-finite
//!   inputs or non-positive irradiance; blocking-diode zero clamp above
//!   Voc — both inherited from the P1 array model).
//! * **(e)** Provisional battery terminal power at the seed:
//!   `p_bat0 = p_arr0 - p_load` (positive = charging surplus).
//! * **(f)** EXACT battery quadratic solve:
//!   `i_bat0 = battery.current_for_terminal_power_a(s, p_bat0)` — the P1
//!   cancellation-stable rationalized root, saturating at the
//!   maximum-power current `-voc / (2 r)` when the requested discharge
//!   is infeasible (negative discriminant).
//! * **(g)** `bus_v = battery.terminal_voltage_v(s, i_bat0)`. Algebraic
//!   identity (documented AND tested): for a feasible solve this equals
//!   `(voc + sqrt(voc*voc + 4.0*r*p_bat0)) / 2.0` — substitute the
//!   rationalized root `i = 2 p / (voc + sqrt(disc))` into
//!   `voc + r * i` and rationalize — and for a saturated infeasible
//!   discharge it equals `voc / 2.0`; either way it is strictly positive
//!   whenever `voc` is positive. Defensive guard: a non-finite `bus_v`
//!   falls back to the seed `v0` (unreachable for validated packs, whose
//!   `voc_v_at` is always finite strictly positive by the VocSocTable
//!   validation times the series count).
//! * **(g2)** Array-Voc OVERSHOOT guard. When the array was conducting
//!   at the seed (`i_arr0 > 0`), the pack resistance is positive, and
//!   the step-(g) candidate exceeds the array open-circuit voltage
//!   `array.voc_v_at(t)`, the seed charge current has lifted the
//!   battery terminal voltage past the point where the blocking-diode
//!   clamp zeroes the array — the candidate is a voltage the array can
//!   never reach, and carrying it forward would book ZERO array power
//!   (a spurious full-sun discharge). In exactly this regime the true
//!   node voltage is bracketed in `(v0, array_voc)` with a guaranteed
//!   residual sign change (`f(v0) = p_bat0 / v0 > 0` because overshoot
//!   requires a charging surplus, and `f(array_voc) < 0` because the
//!   array current is zero there while the battery and load terms are
//!   strictly positive), so the bus voltage is resolved by the
//!   single-home deterministic `math::numerics::rootfinding::amsterdam`
//!   solver on the node KCL residual
//!   `f(v) = i_array(v) - (v - v0)/r - p_load/v` over that bracket
//!   ([`DET_OVERSHOOT_SOLVE_XTOL_V`], [`DET_OVERSHOOT_SOLVE_MAX_ITER`];
//!   fixed inputs give a fixed iterate sequence — fully deterministic,
//!   bounded, no RNG). Defensive fallback (unreachable given the proven
//!   sign change): a `None` from the solver clamps to `array_voc`.
//!   Outside the overshoot regime this step is a no-op and the frozen
//!   one-iteration result of step (g) is carried forward unchanged.
//! * **(h)** The array point is re-evaluated exactly ONCE at the bus
//!   voltage:
//!   `array_i_a = array.current_a(bus_v, g_effective_w_m2, array_temperature_k)`
//!   and `array_p_w = bus_v * array_i_a`. The returned operating point
//!   therefore lies ON the IV curve by construction — the plan 1e-9
//!   oracle.
//!
//! # Documented approximation (plan DET risk note)
//!
//! Outside the step-(g2) overshoot regime, `bus_v` is consistent with
//! the SEED-net battery current `i_bat0` (computed from the array power
//! at `v0`), not with the final post-taper battery current chosen later
//! by `EpsModel::step`. The resulting voltage error is second-order —
//! proportional to the array-current slope at the operating point times
//! the pack internal resistance — and is bounded on the P2 reference
//! configuration by the
//! `det_one_iteration_close_to_converged_fixed_point` test against a
//! fully converged fixed-point reference. Inside the overshoot regime
//! the step-(g2) node solve replaces the (there badly wrong)
//! one-iteration candidate with the bracketed KCL root, verified by
//! `det_seed_overshoot_recovers_node_intersection` against an
//! independent test-side bisection.

use crate::{
    math::numerics::rootfinding::amsterdam,
    power::electrical::{BatteryPackModel, SolarArrayModel},
};

/// Absolute bus-voltage bracket tolerance for the step-(g2) overshoot
/// node solve, V.
pub const DET_OVERSHOOT_SOLVE_XTOL_V: f64 = 1e-12;
/// Maximum iterations for the step-(g2) overshoot node solve.
pub const DET_OVERSHOOT_SOLVE_MAX_ITER: usize = 200;

/// Bus operating point of a DirectEnergyTransfer topology.
///
/// Frozen conventions: voltage V, current A, power W; battery current
/// positive = CHARGING (frozen convention 3).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DetOperatingPoint {
    /// Bus voltage, V.
    pub bus_v: f64,
    /// Solar-array output current at the bus voltage, A.
    pub array_i_a: f64,
    /// Solar-array output power at the bus voltage, W.
    pub array_p_w: f64,
}

/// Solve the DET bus operating point where the array, battery, and bus
/// load share one voltage node.
///
/// The FROZEN algorithm documented step by step in the module doc:
/// clamp SoC (a), fail-soft the load (b), seed at the battery
/// open-circuit voltage (c), evaluate the array at the seed (d), form
/// the provisional battery terminal power (e), run the EXACT battery
/// quadratic solve (f), take the battery terminal voltage as the bus
/// voltage (g), resolve an array-Voc overshoot of that candidate with
/// the bracketed deterministic node solve (g2 — a no-op outside the
/// overshoot regime), and re-evaluate the array exactly ONCE at the
/// final bus voltage (h) so the returned point lies ON the IV curve by
/// construction. Fully deterministic, never panics, never returns NaN
/// for the fail-soft input classes covered by the P1 component
/// contracts.
// Step (a) uses the frozen min/max ASSIGNMENT clamp intentionally:
// unlike `f64::clamp`, a NaN `soc` lands on the 0.0 bound instead of
// propagating NaN (fail-soft).
#[allow(clippy::manual_clamp, reason = "the frozen min/max ASSIGNMENT clamp lands a NaN operand on a bound instead of propagating NaN (fail-soft), unlike f64::clamp")]
pub fn det_operating_point(
    array: &SolarArrayModel,
    battery: &BatteryPackModel,
    soc: f64,
    g_effective_w_m2: f64,
    array_temperature_k: f64,
    p_load_bus_w: f64,
) -> DetOperatingPoint {
    // (a) Frozen assignment clamp: NaN soc lands at 0.0.
    let s = soc.max(0.0).min(1.0);
    // (b) Fail-soft load: only a finite strictly positive demand counts.
    let p_load = if p_load_bus_w.is_finite() && p_load_bus_w > 0.0 {
        p_load_bus_w
    } else {
        0.0
    };
    // (c) Fixed-point seed: the zero-current battery terminal voltage.
    let v0 = battery.voc_v_at(s);
    // (d) Array point at the seed.
    let i_arr0 = array.current_a(v0, g_effective_w_m2, array_temperature_k);
    let p_arr0 = v0 * i_arr0;
    // (e) Provisional battery terminal power at the seed.
    let p_bat0 = p_arr0 - p_load;
    // (f) EXACT battery quadratic solve (cancellation-stable root,
    // deterministic saturation on infeasible discharge).
    let i_bat0 = battery.current_for_terminal_power_a(s, p_bat0);
    // (g) Bus voltage = battery terminal voltage at the solved current.
    // Feasible: (voc + sqrt(voc^2 + 4 r p_bat0)) / 2; saturated: voc / 2
    // — strictly positive whenever voc is. Defensive fallback to the
    // seed (unreachable for validated packs).
    let bus_v_candidate = battery.terminal_voltage_v(s, i_bat0);
    let bus_v = if bus_v_candidate.is_finite() {
        bus_v_candidate
    } else {
        v0
    };
    // (g2) Array-Voc overshoot guard: a candidate above the array
    // open-circuit voltage while the array was conducting at the seed
    // is a voltage the array can never reach (the blocking-diode clamp
    // zeroes it there); the true node voltage is bracketed in
    // (v0, array_voc) with a guaranteed residual sign change, resolved
    // by the single-home deterministic amsterdam solver on the node KCL
    // residual. No-op outside the overshoot regime.
    let r_int_ohm = battery.r_int_ohm();
    let array_voc_v = array.voc_v_at(array_temperature_k);
    let bus_v = if i_arr0 > 0.0 && r_int_ohm > 0.0 && bus_v > array_voc_v {
        let mut node_residual = |v: f64| {
            array.current_a(v, g_effective_w_m2, array_temperature_k)
                - (v - v0) / r_int_ohm
                - p_load / v
        };
        amsterdam(
            &mut node_residual,
            v0,
            array_voc_v,
            DET_OVERSHOOT_SOLVE_XTOL_V,
            DET_OVERSHOOT_SOLVE_MAX_ITER,
        )
        // Defensive fallback (unreachable: the bracket has a proven
        // sign change): clamp to the array open-circuit voltage.
        .unwrap_or(array_voc_v)
    } else {
        bus_v
    };
    // (h) Array point re-evaluated exactly ONCE at the bus voltage: the
    // returned point lies ON the IV curve by construction.
    let array_i_a = array.current_a(bus_v, g_effective_w_m2, array_temperature_k);
    let array_p_w = bus_v * array_i_a;
    DetOperatingPoint {
        bus_v,
        array_i_a,
        array_p_w,
    }
}
