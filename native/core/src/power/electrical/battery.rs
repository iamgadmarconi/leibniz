//! Battery electrical component math (P1, Electrical fidelity tier):
//! open-circuit-voltage vs state-of-charge table, internal-resistance
//! terminal model, and coulomb-counting SoC steps.
//!
//! # Frozen conventions
//!
//! Units: voltage V, current A, capacity Ah, power W, time seconds. SoC
//! is in [0, 1] over FULL capacity. **Sign**: battery current positive =
//! CHARGING; `p_terminal_w` positive = power flowing INTO the battery
//! terminals (charging), negative = power delivered FROM the terminals
//! (discharging). Pure deterministic math — no RNG, no service plumbing.
//!
//! # Quadratic terminal-power solve
//!
//! The equivalent circuit is an open-circuit source `voc` behind an
//! internal resistance `r`, so the terminal voltage is
//! `V_t = voc + r * I` (charging current raises it). Terminal power is
//! `P = V_t * I = (voc + r*I) * I`, giving the quadratic
//! `r*I^2 + voc*I - P = 0` with discriminant
//! `disc = voc*voc + 4.0*r*P` (frozen op order). The returned root is
//! the physical one, evaluated in the CANCELLATION-STABLE rationalized
//! form `I = 2.0*P / (voc + sqrt(disc))` (frozen op order) — the
//! textbook `(-voc + sqrt(disc)) / (2*r)` is algebraically identical
//! but catastrophically cancels when `|4*r*P| << voc^2` (tiny taper
//! powers, milli-ohm packs), breaking the plan-frozen 1e-12 power
//! reconstruction identity and even collapsing to a spurious `0.0` for
//! `r` below ~1e-17. The stable form is exact in the `r -> 0` limit
//! (`P/voc`), preserves both signs, and returns exactly `0.0` at
//! `P == 0`. The other root `(-voc - sqrt(disc)) / (2*r)` is
//! nonphysical — its magnitude exceeds `voc/r`, a runaway-ohmic-loss
//! branch where more discharge current delivers less terminal power.
//! When `disc` is negative the requested DISCHARGE power exceeds the
//! maximum deliverable terminal power `voc^2 / (4*r)`; the solve
//! SATURATES deterministically at the maximum-power current
//! `I = -voc / (2*r)` — no error, because the P2 EPS shed logic owns
//! deficit handling.
//!
//! # Coulomb counting
//!
//! `d_soc = i_eff * dt_s / (capacity_ah * SECONDS_PER_HOUR)` where
//! `i_eff = coulombic_efficiency * i_a` when `i_a > 0` (charge) else
//! `i_a`: efficiency taxes charge only, discharge counts full current.
//!
//! # Clamp idiom
//!
//! SoC steps clamp to the PHYSICAL bounds [0, 1] with the frozen
//! ASSIGNMENT clamp `min(max(sum, 0.0), 1.0)` — never clamp by
//! subtraction (the non-dyadic-bound ulp-escape lesson).
//!
//! # Uniform-pack assumption
//!
//! [`BatteryPackModel`] assumes identical cells sharing ONE SoC for the
//! whole pack: voltage scales by `series`, resistance by
//! `series/parallel`, capacity by `parallel`.
//!
//! # Fail-soft contract
//!
//! [`current_for_terminal_power_a`] never panics and never returns NaN:
//! non-finite inputs or `voc_v <= 0` yield `0.0` (the `power/energy.rs`
//! hot-path contract).
//!
//! # Scope boundary (P2/P3)
//!
//! No depth-of-discharge floor here — SoC clamps to the physical
//! [0, 1]; the DoD floor is EPS-level business (P2) whose single home
//! is `BatterySpec::floor_wh` in `mission/power.rs`. No spec plumbing
//! (P3) either: these are pure component models.

use crate::{
    analysis::{LeibnizError, LeibnizResult},
    mission::{
        attitude::{validate_finite_non_negative, validate_finite_positive},
        power::validate_fraction_in_unit_interval,
    },
    power::energy::SECONDS_PER_HOUR,
};

/// Terminal voltage of an internal-resistance battery model, V:
/// `voc_v + r_int_ohm * i_a` — the resistive term for charging current
/// (positive current = charging raises the terminal voltage; discharge
/// current is negative and lowers it).
pub fn terminal_voltage_v(voc_v: f64, r_int_ohm: f64, i_a: f64) -> f64 {
    voc_v + r_int_ohm * i_a
}

/// Current that delivers `p_terminal_w` at the terminals of an
/// internal-resistance battery model, A (positive = charging).
///
/// Derivation: terminal power `P = V_t * I = (voc + R*I) * I`, so
/// `R*I^2 + voc*I - P = 0`. Branches:
///
/// * any input non-finite or `voc_v <= 0`: fail-soft `0.0` (never
///   panic / NaN, mirroring the `power/energy.rs` hot-path contract);
/// * `r_int_ohm == 0.0`: `I = P / voc` exactly (enables the
///   lossless-round-trip oracle);
/// * `disc = voc*voc + 4.0*r*p` (frozen op order) negative: the
///   requested DISCHARGE power exceeds the maximum deliverable terminal
///   power `voc^2/(4R)` — SATURATE deterministically at the
///   maximum-power current `I = -voc / (2.0 * r)`. No error: the P2 EPS
///   shed logic owns deficit handling;
/// * otherwise the physical root in the CANCELLATION-STABLE
///   rationalized form `I = 2.0 * p / (voc + disc.sqrt())` (frozen op
///   order; algebraically identical to `(-voc + disc.sqrt()) / (2*r)`
///   but immune to the small-`|4*r*p|` cancellation that breaks the
///   1e-12 reconstruction identity and zeroes out sub-1e-17
///   resistances). The other root is nonphysical (magnitude larger
///   than `voc/R`, runaway ohmic loss).
///
/// Sign behavior: `P > 0` gives `I > 0`; `P < 0` and feasible gives
/// `I < 0`; `P == 0` gives exactly `0.0` (the numerator `2.0 * P` is
/// exactly zero over a strictly positive denominator).
pub fn current_for_terminal_power_a(voc_v: f64, r_int_ohm: f64, p_terminal_w: f64) -> f64 {
    if !voc_v.is_finite() || !r_int_ohm.is_finite() || !p_terminal_w.is_finite() || voc_v <= 0.0 {
        return 0.0;
    }
    if r_int_ohm == 0.0 {
        return p_terminal_w / voc_v;
    }
    let disc = voc_v * voc_v + 4.0 * r_int_ohm * p_terminal_w;
    if disc < 0.0 {
        // Infeasible discharge: saturate at the maximum-power current.
        return -voc_v / (2.0 * r_int_ohm);
    }
    2.0 * p_terminal_w / (voc_v + disc.sqrt())
}

/// Open-circuit voltage as a function of state of charge, tabulated.
///
/// SoC axis in [0, 1] over FULL capacity, strictly increasing, with
/// full coverage (first node exactly `0.0`, last exactly `1.0`). Voc is
/// strictly positive and monotonic NON-decreasing: ties / flat segments
/// are explicitly legal — a flat two-point table is the
/// constant-voltage idealization the closed-form test oracles use.
#[derive(Debug, Clone, PartialEq)]
pub struct VocSocTable {
    soc: Vec<f64>,
    voc_v: Vec<f64>,
}

impl VocSocTable {
    /// Build from `(soc, voc_v)` points; errors are
    /// `LeibnizError::validation` naming the offending field.
    ///
    /// Validation: at least 2 points; every value finite; soc strictly
    /// increasing with first exactly `0.0` and last exactly `1.0`; every
    /// voc strictly positive; voc monotonic non-decreasing (any strict
    /// decrease rejected, ties legal).
    pub fn new(points: Vec<(f64, f64)>) -> LeibnizResult<Self> {
        if points.len() < 2 {
            return Err(LeibnizError::validation(format!(
                "voc table points must have at least 2 entries, got {}",
                points.len()
            )));
        }
        for (index, &(soc, voc_v)) in points.iter().enumerate() {
            if !soc.is_finite() {
                return Err(LeibnizError::validation(format!(
                    "voc table soc must be finite, got {soc} at point {index}"
                )));
            }
            if !voc_v.is_finite() || voc_v <= 0.0 {
                return Err(LeibnizError::validation(format!(
                    "voc table voc_v must be finite and > 0, got {voc_v} at point {index}"
                )));
            }
        }
        if points[0].0 != 0.0 {
            return Err(LeibnizError::validation(format!(
                "voc table soc must start exactly at 0.0 (full coverage), got {}",
                points[0].0
            )));
        }
        let last_index = points.len() - 1;
        if points[last_index].0 != 1.0 {
            return Err(LeibnizError::validation(format!(
                "voc table soc must end exactly at 1.0 (full coverage), got {}",
                points[last_index].0
            )));
        }
        for index in 1..points.len() {
            if points[index].0 <= points[index - 1].0 {
                return Err(LeibnizError::validation(format!(
                    "voc table soc must be strictly increasing, got {} then {} at point {index}",
                    points[index - 1].0,
                    points[index].0
                )));
            }
            if points[index].1 < points[index - 1].1 {
                return Err(LeibnizError::validation(format!(
                    "voc table voc_v must be monotonic non-decreasing, got {} then {} at point \
                     {index}",
                    points[index - 1].1,
                    points[index].1
                )));
            }
        }
        let soc = points.iter().map(|&(s, _)| s).collect();
        let voc_v = points.iter().map(|&(_, v)| v).collect();
        Ok(Self { soc, voc_v })
    }

    /// The SoC axis, in [0, 1].
    pub fn soc(&self) -> &[f64] {
        &self.soc
    }

    /// The open-circuit voltages, V.
    pub fn voc_v(&self) -> &[f64] {
        &self.voc_v
    }

    /// Open-circuit voltage at `soc`, V.
    ///
    /// The query is clamped into [0.0, 1.0] first (out-of-range queries
    /// return the endpoint values; a NaN query clamps to `0.0`). Exact
    /// node hits return the stored node value bit-exactly; interior
    /// queries use linear interpolation with the frozen form
    /// `v0 + (v1 - v0) * (s - s0) / (s1 - s0)`. Segment lookup is a
    /// deterministic `partition_point` over the strictly increasing axis.
    // The frozen min/max ASSIGNMENT clamp is intentional: unlike
    // `f64::clamp`, a NaN query lands on a bound instead of
    // propagating NaN (fail-soft).
    #[allow(clippy::manual_clamp)]
    pub fn voc_v_at(&self, soc: f64) -> f64 {
        // Clamp into the covered [0, 1] domain (assignment clamp).
        let s = soc.max(0.0).min(1.0);
        // First index whose node is >= s (axis strictly increasing).
        let upper = self.soc.partition_point(|&node| node < s);
        if upper == 0 {
            // No node below s: s == first node (0.0) — bit-exact hit.
            return self.voc_v[0];
        }
        if self.soc[upper] == s {
            // Exact node hit: stored value bit-exactly.
            return self.voc_v[upper];
        }
        let s0 = self.soc[upper - 1];
        let s1 = self.soc[upper];
        let v0 = self.voc_v[upper - 1];
        let v1 = self.voc_v[upper];
        v0 + (v1 - v0) * (s - s0) / (s1 - s0)
    }
}

/// Single battery cell: Voc(SoC) table, internal resistance, capacity Ah,
/// coulombic efficiency (fraction in (0, 1], the single fraction-validation
/// home is `mission::power::validate_fraction_in_unit_interval`).
#[derive(Debug, Clone, PartialEq)]
pub struct BatteryCellModel {
    voc_table: VocSocTable,
    r_int_ohm: f64,
    capacity_ah: f64,
    coulombic_efficiency: f64,
}

impl BatteryCellModel {
    /// Validated constructor; `coulombic_efficiency` defaults to `1.0`
    /// when `None`.
    ///
    /// `r_int_ohm` must be finite NON-negative (`0.0` legal — the
    /// lossless round-trip oracle needs it); `capacity_ah` finite
    /// strictly positive; the efficiency a fraction in (0, 1].
    pub fn new(
        voc_table: VocSocTable,
        r_int_ohm: f64,
        capacity_ah: f64,
        coulombic_efficiency: Option<f64>,
    ) -> LeibnizResult<Self> {
        validate_finite_non_negative(r_int_ohm, "battery cell r_int_ohm")?;
        validate_finite_positive(capacity_ah, "battery cell capacity_ah")?;
        let coulombic_efficiency = coulombic_efficiency.unwrap_or(1.0);
        validate_fraction_in_unit_interval(
            coulombic_efficiency,
            "battery cell coulombic_efficiency",
        )?;
        Ok(Self {
            voc_table,
            r_int_ohm,
            capacity_ah,
            coulombic_efficiency,
        })
    }

    /// The Voc(SoC) table.
    pub fn voc_table(&self) -> &VocSocTable {
        &self.voc_table
    }

    /// Internal resistance, ohm.
    pub fn r_int_ohm(&self) -> f64 {
        self.r_int_ohm
    }

    /// Cell capacity, Ah (FULL capacity; SoC spans [0, 1] over it).
    pub fn capacity_ah(&self) -> f64 {
        self.capacity_ah
    }

    /// Coulombic efficiency, fraction in (0, 1].
    pub fn coulombic_efficiency(&self) -> f64 {
        self.coulombic_efficiency
    }

    /// Open-circuit voltage at `soc`, V.
    pub fn voc_v_at(&self, soc: f64) -> f64 {
        self.voc_table.voc_v_at(soc)
    }

    /// Terminal voltage at `soc` and current `i_a` (positive = charging), V.
    pub fn terminal_voltage_v(&self, soc: f64, i_a: f64) -> f64 {
        terminal_voltage_v(self.voc_v_at(soc), self.r_int_ohm, i_a)
    }

    /// Current delivering `p_terminal_w` at the terminals at `soc`, A
    /// (positive = charging).
    pub fn current_for_terminal_power_a(&self, soc: f64, p_terminal_w: f64) -> f64 {
        current_for_terminal_power_a(self.voc_v_at(soc), self.r_int_ohm, p_terminal_w)
    }

    /// SoC change from current `i_a` (positive = charging) over `dt_s`
    /// seconds — FROZEN coulomb counting
    /// `d_soc = i_eff * dt_s / (capacity_ah * SECONDS_PER_HOUR)` where
    /// `i_eff = coulombic_efficiency * i_a` when `i_a > 0` else `i_a`
    /// (efficiency taxes charge only, discharge counts full current).
    pub fn delta_soc(&self, i_a: f64, dt_s: f64) -> f64 {
        let i_eff = if i_a > 0.0 {
            self.coulombic_efficiency * i_a
        } else {
            i_a
        };
        i_eff * dt_s / (self.capacity_ah * SECONDS_PER_HOUR)
    }

    /// Step `soc` by [`Self::delta_soc`], clamped to the PHYSICAL
    /// bounds [0, 1] with the frozen `min(max(sum, 0.0), 1.0)`
    /// ASSIGNMENT clamp idiom (never clamp by subtraction). The DoD
    /// floor is NOT applied here — that is P2 EPS business, single-homed
    /// in `BatterySpec::floor_wh`.
    ///
    /// Fail-soft guard (mirrors the thermal `step_temperature_k`
    /// guard): a non-finite `i_a` or `dt_s` returns `soc` unchanged —
    /// without it a NaN sample would slip through `NaN.max(0.0)` as a
    /// silent instant full discharge to exactly `0.0`.
    // Frozen assignment-clamp idiom (see the module doc), not f64::clamp.
    #[allow(clippy::manual_clamp)]
    pub fn step_soc(&self, soc: f64, i_a: f64, dt_s: f64) -> f64 {
        if !i_a.is_finite() || !dt_s.is_finite() {
            return soc;
        }
        (soc + self.delta_soc(i_a, dt_s)).max(0.0).min(1.0)
    }
}

/// Battery pack: `series` cells per string, `parallel` strings of an
/// identical [`BatteryCellModel`].
///
/// Uniform-cell assumption: every cell is identical and the whole pack
/// shares ONE SoC. Pack voltage scales by `series`, pack resistance by
/// `series / parallel`, pack capacity by `parallel`; pack current and
/// pack terminal power are pack-level quantities.
#[derive(Debug, Clone, PartialEq)]
pub struct BatteryPackModel {
    cell: BatteryCellModel,
    series: u32,
    parallel: u32,
}

impl BatteryPackModel {
    /// Validated constructor; both counts must be positive.
    pub fn new(cell: BatteryCellModel, series: u32, parallel: u32) -> LeibnizResult<Self> {
        if series == 0 {
            return Err(LeibnizError::validation(
                "battery pack series count must be > 0, got 0",
            ));
        }
        if parallel == 0 {
            return Err(LeibnizError::validation(
                "battery pack parallel count must be > 0, got 0",
            ));
        }
        Ok(Self {
            cell,
            series,
            parallel,
        })
    }

    /// The underlying cell model.
    pub fn cell(&self) -> &BatteryCellModel {
        &self.cell
    }

    /// Series cell count.
    pub fn series(&self) -> u32 {
        self.series
    }

    /// Parallel string count.
    pub fn parallel(&self) -> u32 {
        self.parallel
    }

    /// Pack open-circuit voltage at `soc`, V (frozen op order:
    /// `cell voc * series`).
    pub fn voc_v_at(&self, soc: f64) -> f64 {
        self.cell.voc_v_at(soc) * (self.series as f64)
    }

    /// Pack internal resistance, ohm (frozen op order:
    /// `cell r * series / parallel`).
    pub fn r_int_ohm(&self) -> f64 {
        self.cell.r_int_ohm() * (self.series as f64) / (self.parallel as f64)
    }

    /// Pack capacity, Ah (frozen op order: `cell capacity * parallel`).
    pub fn capacity_ah(&self) -> f64 {
        self.cell.capacity_ah() * (self.parallel as f64)
    }

    /// Pack terminal voltage at `soc` and pack current `i_a`
    /// (positive = charging), V.
    pub fn terminal_voltage_v(&self, soc: f64, i_a: f64) -> f64 {
        terminal_voltage_v(self.voc_v_at(soc), self.r_int_ohm(), i_a)
    }

    /// Pack current delivering `p_terminal_w` at the pack terminals at
    /// `soc`, A (positive = charging).
    pub fn current_for_terminal_power_a(&self, soc: f64, p_terminal_w: f64) -> f64 {
        current_for_terminal_power_a(self.voc_v_at(soc), self.r_int_ohm(), p_terminal_w)
    }

    /// Pack SoC change from pack current `i_a` (positive = charging)
    /// over `dt_s` seconds — the same FROZEN coulomb-counting formula as
    /// the cell with the PACK capacity and charge-only efficiency.
    pub fn delta_soc(&self, i_a: f64, dt_s: f64) -> f64 {
        let i_eff = if i_a > 0.0 {
            self.cell.coulombic_efficiency() * i_a
        } else {
            i_a
        };
        i_eff * dt_s / (self.capacity_ah() * SECONDS_PER_HOUR)
    }

    /// Step `soc` by [`Self::delta_soc`], clamped to the PHYSICAL
    /// bounds [0, 1] with the frozen `min(max(sum, 0.0), 1.0)`
    /// ASSIGNMENT clamp idiom (never clamp by subtraction).
    ///
    /// Fail-soft guard (same as the cell): a non-finite `i_a` or `dt_s`
    /// returns `soc` unchanged — never a silent NaN-to-0.0 discharge.
    // Frozen assignment-clamp idiom (see the module doc), not f64::clamp.
    #[allow(clippy::manual_clamp)]
    pub fn step_soc(&self, soc: f64, i_a: f64, dt_s: f64) -> f64 {
        if !i_a.is_finite() || !dt_s.is_finite() {
            return soc;
        }
        (soc + self.delta_soc(i_a, dt_s)).max(0.0).min(1.0)
    }
}
