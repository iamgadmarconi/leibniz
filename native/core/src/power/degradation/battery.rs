//! P9 battery degradation factor math (owner: package
//! p9-degradation-core).
//!
//! FROZEN conventions: elapsed mission life in Julian years
//! (`super::years_since` single home); cycle fade booked per FEC
//! (full equivalent cycle — SoC throughput over full capacity, SoC in
//! [0,1] over FULL capacity per frozen convention 2); the returned
//! factors are dimensionless multipliers applied to battery capacity.
//! Pure deterministic math — no RNG, no service plumbing.
//!
//! DOCUMENTED MODEL CHOICES (this file is the single place that pins
//! the readings of the plan text):
//!
//! - Calendar fade is COMPOUND annual —
//!   `(1 - calendar_fade_per_year)^years` — deliberately mirroring the
//!   array `AnnualRate` convention in `power/degradation/array.rs`. The
//!   plan text says "per-year fraction"; the compound reading is pinned
//!   here.
//! - Cycle fade is LINEAR in full equivalent cycles —
//!   `1 - cycle_fade_per_fec * fec`, clamped at `0.0`.
//! - The combined capacity factor is the PRODUCT calendar times cycle,
//!   floored at [`MIN_BATTERY_CAPACITY_FACTOR`] (frozen composition
//!   order).

use crate::{analysis::LeibnizResult, mission::power::BatteryDegradationSpec};

/// Floor on the combined battery capacity factor: the factor never
/// degrades below this bound, keeping the degraded pack capacity
/// STRICTLY positive so the coulomb-counting divisions downstream
/// (`delta_soc`, charge headroom) can never divide by zero.
///
/// An arbitrary-but-FROZEN fail-soft guard, unreachable for realistic
/// fade rates (a factor of 1e-9 means the pack has lost 99.9999999% of
/// its capacity).
pub const MIN_BATTERY_CAPACITY_FACTOR: f64 = 1e-9;

/// Battery degradation model lowered from a
/// [`BatteryDegradationSpec`].
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BatteryDegradationModel {
    calendar_fade_per_year: f64,
    cycle_fade_per_fec: f64,
    initial_fec: f64,
}

impl BatteryDegradationModel {
    /// Lower a validated spec into the factor model — the P9 battery
    /// spec-to-model lowering single home. Re-validates defensively
    /// via [`BatteryDegradationSpec::validate`] (defense in depth,
    /// byte-identical messages through either constructor path — the
    /// `SolarArrayModel::from_specs` idiom).
    pub fn from_spec(spec: &BatteryDegradationSpec) -> LeibnizResult<Self> {
        spec.validate()?;
        Ok(Self {
            calendar_fade_per_year: spec.calendar_fade_per_year(),
            cycle_fade_per_fec: spec.cycle_fade_per_fec(),
            initial_fec: spec.initial_fec(),
        })
    }

    /// Calendar-fade capacity factor at `years` of elapsed mission
    /// life (dimensionless multiplier).
    ///
    /// FROZEN formula:
    /// `(1.0 - calendar_fade_per_year).powf(f64::max(0.0, years))` —
    /// COMPOUND annual fade, deliberately mirroring the array
    /// `AnnualRate` convention (see the module doc). Fail-soft: a
    /// non-finite `years` yields the years-0 factor (exactly `1.0`),
    /// same explicit `is_finite` guard as the array model — NaN must
    /// never leak. A fade rate of exactly `0.0` gives exactly `1.0`
    /// for every `years` value (`1.0.powf(x)` is exactly `1.0` in
    /// IEEE 754).
    pub fn calendar_factor_at_years(&self, years: f64) -> f64 {
        // Fail-soft: non-finite years is treated as begin-of-life.
        let years = if years.is_finite() { years } else { 0.0 };
        (1.0 - self.calendar_fade_per_year).powf(f64::max(0.0, years))
    }

    /// Cycle-fade capacity factor at `fec` accumulated full equivalent
    /// cycles (dimensionless multiplier).
    ///
    /// FROZEN formula:
    /// `f64::max(0.0, 1.0 - cycle_fade_per_fec * f64::max(0.0, fec))`
    /// — LINEAR in full equivalent cycles (a documented modeling
    /// choice; see the module doc), clamped at `0.0` for huge FEC
    /// counts. Fail-soft: a non-finite `fec` yields exactly `1.0`.
    pub fn cycle_factor_at_fec(&self, fec: f64) -> f64 {
        if !fec.is_finite() {
            return 1.0;
        }
        f64::max(0.0, 1.0 - self.cycle_fade_per_fec * f64::max(0.0, fec))
    }

    /// Combined capacity factor at `years` / `fec` (dimensionless
    /// multiplier).
    ///
    /// FROZEN composition order:
    /// `f64::max(MIN_BATTERY_CAPACITY_FACTOR,
    /// calendar_factor_at_years(years) * cycle_factor_at_fec(fec))` —
    /// the calendar factor times the cycle factor, floored at
    /// [`MIN_BATTERY_CAPACITY_FACTOR`] so the degraded pack capacity
    /// stays strictly positive.
    pub fn capacity_factor(&self, years: f64, fec: f64) -> f64 {
        f64::max(
            MIN_BATTERY_CAPACITY_FACTOR,
            self.calendar_factor_at_years(years) * self.cycle_factor_at_fec(fec),
        )
    }

    /// FEC count already accumulated at the mission start.
    pub fn initial_fec(&self) -> f64 {
        self.initial_fec
    }
}

/// Full equivalent cycles accumulated over a SoC series (SoC in [0,1]
/// over FULL capacity): the domain-side FEC single home,
/// `FEC = sum over i in 0..len-1 of |soc[i+1] - soc[i]| / 2.0`.
///
/// FROZEN accumulation: plain LEFT-TO-RIGHT summation, per-step
/// `(soc[i + 1] - soc[i]).abs() / 2.0` (one FEC = one full discharge
/// plus one full charge). An empty or single-sample series gives
/// `0.0`; non-finite deltas are SKIPPED (fail-soft, so a corrupt
/// sample never poisons the accumulated count — documented choice).
///
/// CRITICAL mirror relationship: this is the bit-exact domain-side
/// twin of `analysis::power::metrics::battery_throughput_fec`
/// (`analysis/power/metrics.rs`, documented on the analysis side as
/// the plan P9 FEC precursor). The layering rule (analysis never
/// imports `power/`) forbids sharing code, so the two
/// implementations MUST keep the identical plain left-to-right
/// accumulation order — for all-finite input the results are
/// bit-identical.
pub fn fec_from_soc_series(soc: &[f64]) -> f64 {
    let mut fec = 0.0f64;
    for i in 0..soc.len().saturating_sub(1) {
        let half_delta = (soc[i + 1] - soc[i]).abs() / 2.0;
        if half_delta.is_finite() {
            fec += half_delta;
        }
    }
    fec
}
