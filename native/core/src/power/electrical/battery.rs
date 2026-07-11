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
//! is `BatterySpec::floor_wh` in `mission/power` (with its `soc_floor`
//! twin). The ONLY P3 plumbing here is the spec-to-model lowering
//! single home ([`BatteryCellModel::from_spec`] /
//! [`BatteryPackModel::from_spec`]); the voc-curve and pack-count
//! validation rules are single-homed in `mission::power::battery` and
//! shared with the P3 specs.

use crate::{
    analysis::{LeibnizError, LeibnizResult},
    mission::power::{
        BatteryCellSpec, BatteryPackSpec,
        battery::{validate_battery_pack_counts, validate_voc_soc_points},
        require_non_negative_finite, require_positive_finite, validate_fraction_in_unit_interval,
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
    /// decrease rejected, ties legal). The rules (and their frozen error
    /// messages) are single-homed in
    /// `mission::power::battery::validate_voc_soc_points`, shared with
    /// the P3 `BatteryCellSpec`.
    pub fn new(points: Vec<(f64, f64)>) -> LeibnizResult<Self> {
        validate_voc_soc_points(&points)?;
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
    #[allow(clippy::manual_clamp, reason = "the frozen min/max ASSIGNMENT clamp lands a NaN operand on a bound instead of propagating NaN (fail-soft), unlike f64::clamp")]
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
        require_non_negative_finite(r_int_ohm, "battery cell r_int_ohm")?;
        require_positive_finite(capacity_ah, "battery cell capacity_ah")?;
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

    /// Lower a P3 mission-layer [`BatteryCellSpec`] into a cell model —
    /// the P3 spec-to-model lowering single home (cell level).
    ///
    /// Builds the [`VocSocTable`] from the spec's points, then runs the
    /// full [`BatteryCellModel::new`] validation again (defense in
    /// depth: the spec already validated, but the model boundary
    /// re-checks its own invariants).
    pub fn from_spec(spec: &BatteryCellSpec) -> LeibnizResult<Self> {
        let voc_table = VocSocTable::new(spec.voc_points().to_vec())?;
        Self::new(
            voc_table,
            spec.r_int_ohm(),
            spec.capacity_ah(),
            Some(spec.coulombic_efficiency()),
        )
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
    #[allow(clippy::manual_clamp, reason = "the frozen min/max ASSIGNMENT clamp lands a NaN operand on a bound instead of propagating NaN (fail-soft), unlike f64::clamp")]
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
///
/// # P9 v1 degradation scope: CAPACITY ONLY
///
/// The P9 mission-life `capacity_factor` fades the pack CAPACITY only
/// (through [`Self::capacity_ah`]); [`Self::voc_v_at`],
/// [`Self::r_int_ohm`], the terminal voltage, and the terminal-power
/// quadratic are DELIBERATELY unaffected by degradation —
/// internal-resistance growth is the power plan's explicit deferred
/// battery-aging item.
#[derive(Debug, Clone, PartialEq)]
pub struct BatteryPackModel {
    cell: BatteryCellModel,
    series: u32,
    parallel: u32,
    /// P9 mission-life capacity degradation factor (dimensionless
    /// multiplier; the pre-P9 default of exactly `1.0` is bit-inert).
    capacity_factor: f64,
}

impl BatteryPackModel {
    /// Validated constructor; both counts must be positive. The count
    /// rules (and their frozen error messages) are single-homed in
    /// `mission::power::battery::validate_battery_pack_counts`, shared
    /// with the P3 `BatteryPackSpec`.
    ///
    /// The P9 `capacity_factor` defaults to exactly `1.0` (no
    /// degradation); attach one via [`Self::with_capacity_factor`].
    pub fn new(cell: BatteryCellModel, series: u32, parallel: u32) -> LeibnizResult<Self> {
        validate_battery_pack_counts(series, parallel)?;
        Ok(Self {
            cell,
            series,
            parallel,
            capacity_factor: 1.0,
        })
    }

    /// Lower a P3 mission-layer spec pair into a pack model — the P3
    /// spec-to-model lowering single home (pack level).
    ///
    /// Composes [`BatteryCellModel::from_spec`] with
    /// [`BatteryPackModel::new`]; full model validation re-runs
    /// (defense in depth).
    pub fn from_spec(cell: &BatteryCellSpec, pack: &BatteryPackSpec) -> LeibnizResult<Self> {
        Self::new(
            BatteryCellModel::from_spec(cell)?,
            pack.series(),
            pack.parallel(),
        )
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

    /// P9 mission-life capacity degradation factor (dimensionless
    /// multiplier; exactly `1.0` when no degradation is attached).
    pub fn capacity_factor(&self) -> f64 {
        self.capacity_factor
    }

    /// Set the P9 mission-life capacity degradation factor.
    ///
    /// The factor must be finite, strictly above `0.0` (the
    /// `power/degradation` models guarantee a strictly positive factor
    /// via `MIN_BATTERY_CAPACITY_FACTOR`, so downstream
    /// coulomb-counting divisions through [`Self::capacity_ah`] never
    /// divide by zero), and at most `1.0` (capacity never grows over
    /// mission life).
    ///
    /// ALLOCATION-FREE PER-STEP CONTRACT: takes `self` BY VALUE and
    /// returns `Self` with only the `capacity_factor` field replaced —
    /// the voc table `Vec` storage is MOVED, never cloned or
    /// reallocated. The P9 march re-derives the factor EVERY step
    /// through this builder, so the per-step cost must stay zero
    /// allocations; keep it a plain field-replacing move.
    pub fn with_capacity_factor(self, capacity_factor: f64) -> LeibnizResult<Self> {
        if !capacity_factor.is_finite() || capacity_factor <= 0.0 || capacity_factor > 1.0 {
            return Err(LeibnizError::validation(format!(
                "battery pack capacity_factor must be finite, strictly > 0, \
                 and <= 1, got {capacity_factor}"
            )));
        }
        Ok(Self {
            capacity_factor,
            ..self
        })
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

    /// Pack capacity, Ah (FROZEN P9 op order:
    /// `cell capacity * parallel * capacity_factor` — the degradation
    /// factor is appended LAST).
    ///
    /// # Pre-P9 bit-identity argument
    ///
    /// The default `capacity_factor` is exactly `1.0`, and IEEE 754
    /// multiplication by exactly `1.0` is exact for every finite value,
    /// so every pre-P9 caller (which never sets a factor) is
    /// bit-identical to the pre-P9 `cell capacity * parallel` — the
    /// `comms_power_c7` / `comms_network_power_n4` / `comms_golden_c10`
    /// goldens and the full P1–P8 suites prove it.
    ///
    /// # Headroom-consistency invariant under fade
    ///
    /// This getter is the ONE capacity read: both the pack coulomb
    /// counting ([`Self::delta_soc`]) and the P2 charge-taper headroom
    /// cap (`power/eps/taper.rs::charge_headroom_current_a`) read the
    /// pack capacity THROUGH it, so under a degraded factor the two
    /// stay mutually consistent automatically — charging at exactly the
    /// headroom current for one step still lands SoC at exactly `1.0`,
    /// with no change to `taper.rs` or `solve.rs`.
    pub fn capacity_ah(&self) -> f64 {
        self.cell.capacity_ah() * (self.parallel as f64) * self.capacity_factor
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
    #[allow(clippy::manual_clamp, reason = "the frozen min/max ASSIGNMENT clamp lands a NaN operand on a bound instead of propagating NaN (fail-soft), unlike f64::clamp")]
    pub fn step_soc(&self, soc: f64, i_a: f64, dt_s: f64) -> f64 {
        if !i_a.is_finite() || !dt_s.is_finite() {
            return soc;
        }
        (soc + self.delta_soc(i_a, dt_s)).max(0.0).min(1.0)
    }
}
