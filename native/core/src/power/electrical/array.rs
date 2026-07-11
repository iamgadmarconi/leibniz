//! Solar-array electrical component math (P1, `Electrical` fidelity tier):
//! datasheet-fit solar-cell IV model, deterministic maximum-power-point
//! search, and series/parallel array circuit scaling.
//!
//! # Model form and source
//!
//! The cell uses the simplified explicit IV model FORM of Borowy and
//! Salameh, IEEE Trans. Energy Conversion 11(2), 1996:
//!
//! ```text
//! I(V) = Isc * (1 - C1 * (exp(V / (C2 * Voc)) - 1))
//!      = Isc * (1 - C1 * expm1(V / (C2 * Voc)))
//! ```
//!
//! Only the FORM is taken from that paper. The constants here come from an
//! EXACT three-point fit, NOT the Borowy–Salameh approximate closed form
//! (`C2 = (Vmp/Voc - 1) / ln(1 - Imp/Isc)`,
//! `C1 = (1 - Imp/Isc) * exp(-Vmp / (C2 * Voc))`): that closed form misses
//! the (Voc, 0) point by order 1% (about 1.8% of Isc on a typical
//! triple-junction cell) and therefore fails the milestone 1e-9 exactness
//! oracle.
//!
//! # Exact three-point fit
//!
//! * (0, Isc) is automatic since `expm1(0) = 0`.
//! * I(Voc) = 0 is enforced by `C1 = 1 / expm1(1 / C2)`.
//! * I(Vmp) = Imp is enforced by solving the scalar equation
//!   `r(C2) = 1 - Imp/Isc` for `C2`, where `r(C2) = expm1(a) / expm1(b)`
//!   with `a = Vmp / (C2 * Voc)` and `b = 1 / C2`. The ratio is evaluated
//!   overflow-safely as `exp(a - b) * (-expm1(-a)) / (-expm1(-b))`, which is
//!   algebraically identical (factor `exp(a)` out of `expm1(a)` and `exp(b)`
//!   out of `expm1(b)`); the naive `expm1` ratio overflows to `inf/inf` for
//!   tiny `C2`. The root is bracketed on
//!   [[`C2_SOLVE_BRACKET_LO`], [`C2_SOLVE_BRACKET_HI`]] and solved with the
//!   single-home `crate::math::numerics::rootfinding::amsterdam` solver.
//!   Solvability requires the model fill-factor condition
//!   `Vmp/Voc + Imp/Isc > 1` (the supremum of `r` over `C2` is `Vmp/Voc`,
//!   approached as `C2` grows) plus an actual sign change of the residual
//!   across the bracket; datasheets violating either are rejected as
//!   inconsistent with the simplified explicit IV model.
//!
//! Note on exactness at open circuit: at `v = voc_cond` the term
//! `c1 * expm1(1/c2)` equals 1 to within one ulp because `c1` was computed
//! as the reciprocal of the same `expm1` expression.
//!
//! # Frozen operation orders (tests replay them bit-exactly)
//!
//! * `isc_a_at(g, t) = max(0, max(0, isc_a + alpha_isc_a_per_k * (t -
//!   t_ref_k)) * (g / g_ref_w_m2))` — linear temperature shift first,
//!   then an INNER max-with-zero clamp on the shifted Isc, then the
//!   multiplicative irradiance ratio, then the outer max-with-zero
//!   clamp. The inner clamp prevents a negative shifted Isc from
//!   multiplying a negative (upstream-buggy) irradiance into spurious
//!   positive current.
//! * `voc_v_at(t) = voc_v + beta_voc_v_per_k * (t - t_ref_k)` — no
//!   irradiance dependence. Simplification: the physical logarithmic
//!   Voc(G) term is out of scope for P1; the docs package records this
//!   model limit.
//! * `current_a(v, g, t) = max(0, isc_cond * (1 - c1 * expm1(v / (c2 *
//!   voc_cond))))` — the outer clamp is the blocking-diode convention for
//!   voltages above Voc (no reverse current into the array).
//! * Array scaling: `cells_per_string` identical cells in series (voltages
//!   add), `strings` identical strings in parallel (currents add). The
//!   array MPP scales the CELL MPP: `v * cells_per_string`,
//!   `i * strings`, then `p = scaled_v * scaled_i` — frozen order,
//!   bit-reproducible from the cell MPP.
//!
//! # Fail-soft hot-path contract
//!
//! Mirroring `power/energy.rs::solar_input_w`: `current_a` and `mpp` never
//! panic and never return NaN. Non-finite inputs, non-positive irradiance,
//! a non-positive `voc_v_at(t)`, or a zero-clamped `isc_a_at` all yield
//! 0.0 A (and an all-zero [`MppPoint`]).
//!
//! # MPP search
//!
//! `p(v) = v * current_a(v, g, t)` is unimodal on `[0, voc_cond]` for this
//! model (the current is strictly decreasing in `v`), so the single-home
//! `crate::math::numerics::rootfinding::golden_section_max_checked` locates the
//! maximum deterministically with a fixed bracket tolerance and iteration
//! cap ([`MPP_BRACKET_TOL_V`], [`MPP_GOLDEN_SECTION_MAX_ITER`]).
//!
//! # Determinism and scope
//!
//! Pure deterministic math — no RNG anywhere; identical inputs give
//! bit-identical outputs. This file is pure math plus the P3
//! spec-to-model lowering constructors (`from_spec` / `from_specs`);
//! the datasheet/circuit bounds validation is single-homed in
//! `mission::power::solar` and shared with the P3 spec types.

use crate::{
    analysis::{LeibnizError, LeibnizResult},
    math::numerics::rootfinding::{amsterdam, golden_section_max_checked},
    mission::power::{
        ArrayCircuitSpec, SolarCellSpec,
        solar::{validate_array_circuit_counts, validate_solar_cell_values},
    },
};

/// Maximum iterations for the golden-section MPP voltage search.
pub const MPP_GOLDEN_SECTION_MAX_ITER: usize = 200;
/// Voltage-bracket convergence tolerance for the MPP search, V.
pub const MPP_BRACKET_TOL_V: f64 = 1e-9;
/// Lower bracket for the c2 shape-parameter solve.
pub const C2_SOLVE_BRACKET_LO: f64 = 1e-4;
/// Upper bracket for the c2 shape-parameter solve.
pub const C2_SOLVE_BRACKET_HI: f64 = 1e6;
/// Absolute x tolerance for the c2 shape-parameter solve.
pub const C2_SOLVE_XTOL: f64 = 1e-14;
/// Maximum iterations for the c2 shape-parameter solve.
pub const C2_SOLVE_MAX_ITER: usize = 200;

/// Manufacturer datasheet operating points for a single solar cell at the
/// reference irradiance `g_ref_w_m2` and reference temperature `t_ref_k`.
///
/// Units: V, A, W/m^2, K; temperature coefficients A/K and V/K.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SolarCellDatasheet {
    /// Open-circuit voltage at reference conditions, V.
    pub voc_v: f64,
    /// Short-circuit current at reference conditions, A.
    pub isc_a: f64,
    /// Maximum-power-point voltage at reference conditions, V.
    pub vmp_v: f64,
    /// Maximum-power-point current at reference conditions, A.
    pub imp_a: f64,
    /// Reference irradiance, W/m^2.
    pub g_ref_w_m2: f64,
    /// Reference temperature, K.
    pub t_ref_k: f64,
    /// Short-circuit current temperature coefficient, A/K.
    pub alpha_isc_a_per_k: f64,
    /// Open-circuit voltage temperature coefficient, V/K.
    pub beta_voc_v_per_k: f64,
}

/// A maximum-power operating point: voltage V, current A, power W.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MppPoint {
    /// Operating voltage, V.
    pub v_v: f64,
    /// Operating current, A.
    pub i_a: f64,
    /// Operating power, W.
    pub p_w: f64,
}

const MPP_ZERO: MppPoint = MppPoint {
    v_v: 0.0,
    i_a: 0.0,
    p_w: 0.0,
};

/// Overflow-safe evaluation of the fit ratio
/// `r(c2) = expm1(a) / expm1(b)` with `a = vmp_over_voc / c2`, `b = 1 / c2`.
///
/// Evaluated as `exp(a - b) * (-expm1(-a)) / (-expm1(-b))`, algebraically
/// identical to the naive ratio (factor `exp(a)` out of the numerator and
/// `exp(b)` out of the denominator); the naive `expm1(a) / expm1(b)` form
/// overflows to `inf / inf = NaN` for tiny `c2`, while here
/// `exp(a - b) -> 0` (since `vmp_over_voc < 1` makes `a - b < 0`) and both
/// `-expm1(-x)` factors tend to 1.
fn c2_fit_ratio(c2: f64, vmp_over_voc: f64) -> f64 {
    let a = vmp_over_voc / c2;
    let b = 1.0 / c2;
    (a - b).exp() * (-(-a).exp_m1()) / (-(-b).exp_m1())
}

/// Single-cell I-V model fit to a [`SolarCellDatasheet`].
#[derive(Debug, Clone, PartialEq)]
pub struct SolarCellModel {
    datasheet: SolarCellDatasheet,
    c1: f64,
    c2: f64,
}

impl SolarCellModel {
    /// Fit the model shape parameters from the datasheet; errors are
    /// `LeibnizError::validation` naming the offending field.
    ///
    /// The closed-form datasheet bounds checks are single-homed in
    /// `mission::power::solar::validate_solar_cell_values` (shared with
    /// `SolarCellSpec::validate`); only the c2-solve bracket/root checks
    /// stay inline here — they need the fit machinery.
    // Negated comparison is deliberate: `!(a <= b)` also rejects NaN
    // operands, unlike the positive `a > b` rewrite clippy suggests.
    #[allow(clippy::neg_cmp_op_on_partial_ord, reason = "the negated comparison also rejects NaN operands, unlike the positive rewrite clippy suggests")]
    pub fn new(datasheet: SolarCellDatasheet) -> LeibnizResult<Self> {
        validate_solar_cell_values(
            datasheet.voc_v,
            datasheet.isc_a,
            datasheet.vmp_v,
            datasheet.imp_a,
            datasheet.g_ref_w_m2,
            datasheet.t_ref_k,
            datasheet.alpha_isc_a_per_k,
            datasheet.beta_voc_v_per_k,
        )?;

        let vmp_over_voc = datasheet.vmp_v / datasheet.voc_v;
        let imp_over_isc = datasheet.imp_a / datasheet.isc_a;
        let r_target = 1.0 - imp_over_isc;
        let mut residual = |c2: f64| c2_fit_ratio(c2, vmp_over_voc) - r_target;
        let residual_lo = residual(C2_SOLVE_BRACKET_LO);
        let residual_hi = residual(C2_SOLVE_BRACKET_HI);
        if !(residual_lo * residual_hi <= 0.0) {
            return Err(LeibnizError::validation(format!(
                "solar cell datasheet is inconsistent with the simplified explicit IV model: \
                 the c2 fit residual does not change sign across the solve bracket \
                 [{C2_SOLVE_BRACKET_LO}, {C2_SOLVE_BRACKET_HI}] \
                 (residuals {residual_lo} and {residual_hi})"
            )));
        }
        let c2 = amsterdam(
            &mut residual,
            C2_SOLVE_BRACKET_LO,
            C2_SOLVE_BRACKET_HI,
            C2_SOLVE_XTOL,
            C2_SOLVE_MAX_ITER,
        )
        .ok_or_else(|| {
            LeibnizError::validation(
                "solar cell datasheet is inconsistent with the simplified explicit IV model: \
                 the c2 shape-parameter solve found no root in the solve bracket",
            )
        })?;
        // Exact open-circuit constraint: I(Voc) = 0 <=> c1 * expm1(1/c2) = 1.
        let c1 = 1.0 / (1.0 / c2).exp_m1();
        Ok(Self { datasheet, c1, c2 })
    }

    /// P3 spec-to-model lowering SINGLE HOME for the solar cell: build
    /// the model from a validated
    /// [`crate::mission::power::SolarCellSpec`] (mission-layer config;
    /// `power` imports `mission` — the allowed layering direction).
    ///
    /// Builds a [`SolarCellDatasheet`] from the spec getters
    /// (units V, A, W/m^2, K, A/K, V/K — the frozen P3 conventions) and
    /// delegates to [`Self::new`] so the shared bounds validation AND
    /// the c2-solve fit checks re-run — defense in depth.
    pub fn from_spec(spec: &SolarCellSpec) -> LeibnizResult<Self> {
        Self::new(SolarCellDatasheet {
            voc_v: spec.voc_v(),
            isc_a: spec.isc_a(),
            vmp_v: spec.vmp_v(),
            imp_a: spec.imp_a(),
            g_ref_w_m2: spec.g_ref_w_m2(),
            t_ref_k: spec.t_ref_k(),
            alpha_isc_a_per_k: spec.alpha_isc_a_per_k(),
            beta_voc_v_per_k: spec.beta_voc_v_per_k(),
        })
    }

    /// The fitted datasheet.
    pub fn datasheet(&self) -> &SolarCellDatasheet {
        &self.datasheet
    }

    /// Fitted shape parameter c1.
    pub fn c1(&self) -> f64 {
        self.c1
    }

    /// Fitted shape parameter c2.
    pub fn c2(&self) -> f64 {
        self.c2
    }

    /// Short-circuit current at irradiance `g_w_m2` and temperature `t_k`, A.
    ///
    /// Frozen operation order: linear temperature shift, then an INNER
    /// max-with-zero clamp on the shifted Isc, then the multiplicative
    /// irradiance ratio, then the outer max-with-zero clamp. The inner
    /// clamp is load-bearing: without it a temperature-shift-negative
    /// Isc multiplied by a negative (upstream-buggy) irradiance would
    /// alias into spurious POSITIVE current through the outer clamp.
    /// `f64::max` also absorbs a NaN `t_k` at the inner clamp (0.0 out,
    /// never NaN).
    pub fn isc_a_at(&self, g_w_m2: f64, t_k: f64) -> f64 {
        let shifted_a = f64::max(
            0.0,
            self.datasheet.isc_a
                + self.datasheet.alpha_isc_a_per_k * (t_k - self.datasheet.t_ref_k),
        );
        f64::max(0.0, shifted_a * (g_w_m2 / self.datasheet.g_ref_w_m2))
    }

    /// Open-circuit voltage at temperature `t_k`, V.
    ///
    /// No irradiance dependence: the physical logarithmic Voc(G) term is a
    /// documented out-of-scope simplification for P1.
    pub fn voc_v_at(&self, t_k: f64) -> f64 {
        self.datasheet.voc_v + self.datasheet.beta_voc_v_per_k * (t_k - self.datasheet.t_ref_k)
    }

    /// Cell current at terminal voltage `v_v`, irradiance `g_w_m2`,
    /// temperature `t_k`, A.
    ///
    /// Fail-soft hot-path contract (mirrors `power/energy.rs::solar_input_w`):
    /// non-finite inputs, `g_w_m2 <= 0`, non-positive `voc_v_at(t_k)`, or a
    /// zero-clamped `isc_a_at` return 0.0 — never a panic, never NaN. The
    /// outer max-with-zero clamp is the blocking-diode convention for
    /// voltages above Voc.
    // Negated comparison is the frozen fail-soft guard: `!(x > 0.0)`
    // also catches NaN, unlike the `x <= 0.0` rewrite clippy suggests.
    #[allow(clippy::neg_cmp_op_on_partial_ord, reason = "the negated comparison also rejects NaN operands, unlike the positive rewrite clippy suggests")]
    pub fn current_a(&self, v_v: f64, g_w_m2: f64, t_k: f64) -> f64 {
        if !v_v.is_finite() || !g_w_m2.is_finite() || !t_k.is_finite() || g_w_m2 <= 0.0 {
            return 0.0;
        }
        let voc_cond_v = self.voc_v_at(t_k);
        if !(voc_cond_v > 0.0) {
            return 0.0;
        }
        let isc_cond_a = self.isc_a_at(g_w_m2, t_k);
        if isc_cond_a == 0.0 {
            return 0.0;
        }
        // Exactness note: at v_v = voc_cond_v the term c1 * expm1(1/c2)
        // equals 1 to within one ulp because c1 was computed as the
        // reciprocal of the same expm1 expression.
        f64::max(
            0.0,
            isc_cond_a * (1.0 - self.c1 * (v_v / (self.c2 * voc_cond_v)).exp_m1()),
        )
    }

    /// Maximum-power point at irradiance `g_w_m2` and temperature `t_k`.
    ///
    /// Dead-cell conditions (same guards as [`Self::current_a`]) return an
    /// all-zero point. Otherwise `p(v) = v * current_a(v, g, t)` is
    /// maximised on `[0, voc_cond]` with the single-home golden-section
    /// search; `p(v)` is unimodal for this model because the current is
    /// strictly decreasing in `v`.
    // Negated comparison is the frozen fail-soft guard: `!(x > 0.0)`
    // also catches NaN, unlike the `x <= 0.0` rewrite clippy suggests.
    #[allow(clippy::neg_cmp_op_on_partial_ord, reason = "the negated comparison also rejects NaN operands, unlike the positive rewrite clippy suggests")]
    pub fn mpp(&self, g_w_m2: f64, t_k: f64) -> MppPoint {
        if !g_w_m2.is_finite() || !t_k.is_finite() || g_w_m2 <= 0.0 {
            return MPP_ZERO;
        }
        let voc_cond_v = self.voc_v_at(t_k);
        if !(voc_cond_v > 0.0) {
            return MPP_ZERO;
        }
        if self.isc_a_at(g_w_m2, t_k) == 0.0 {
            return MPP_ZERO;
        }
        // The checked search reports nonconvergence instead of accepting
        // an unconverged midpoint (the audit convention). The 200-iteration
        // budget shrinks the bracket by ~1e-42, far past MPP_BRACKET_TOL_V
        // for every physical Voc, so the None arm is unreachable in
        // practice; fail-soft to the all-zero point per this file's
        // contract rather than fabricate an extremum.
        let searched = golden_section_max_checked(
            &mut |v| Ok::<f64, std::convert::Infallible>(v * self.current_a(v, g_w_m2, t_k)),
            0.0,
            voc_cond_v,
            MPP_BRACKET_TOL_V,
            MPP_GOLDEN_SECTION_MAX_ITER,
        )
        .expect("BUG: infallible closure returned Err");
        let Some(v_v) = searched else {
            return MPP_ZERO;
        };
        let i_a = self.current_a(v_v, g_w_m2, t_k);
        MppPoint {
            v_v,
            i_a,
            p_w: v_v * i_a,
        }
    }
}

/// Series/parallel wiring of identical cells: `cells_per_string` in series,
/// `strings` in parallel.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ArrayCircuit {
    cells_per_string: u32,
    strings: u32,
}

impl ArrayCircuit {
    /// Validated constructor; both counts must be positive.
    ///
    /// The count validation is single-homed in
    /// `mission::power::solar::validate_array_circuit_counts` (shared
    /// with `ArrayCircuitSpec::validate`).
    pub fn new(cells_per_string: u32, strings: u32) -> LeibnizResult<Self> {
        validate_array_circuit_counts(cells_per_string, strings)?;
        Ok(Self {
            cells_per_string,
            strings,
        })
    }

    /// P3 spec-to-model lowering SINGLE HOME for the array circuit:
    /// build the circuit from a validated
    /// [`crate::mission::power::ArrayCircuitSpec`] (mission-layer
    /// config; `power` imports `mission` — the allowed layering
    /// direction). Delegates to [`Self::new`] so the shared count
    /// validation re-runs — defense in depth.
    pub fn from_spec(spec: &ArrayCircuitSpec) -> LeibnizResult<Self> {
        Self::new(spec.cells_per_string(), spec.strings())
    }

    /// Number of series cells per string.
    pub fn cells_per_string(&self) -> u32 {
        self.cells_per_string
    }

    /// Number of parallel strings.
    pub fn strings(&self) -> u32 {
        self.strings
    }

    /// Total cell count, `cells_per_string * strings`.
    pub fn cell_count(&self) -> u64 {
        u64::from(self.cells_per_string) * u64::from(self.strings)
    }
}

/// Full array model: a [`SolarCellModel`] scaled by an [`ArrayCircuit`]
/// (voltage by series cells, current by parallel strings).
#[derive(Debug, Clone, PartialEq)]
pub struct SolarArrayModel {
    cell: SolarCellModel,
    circuit: ArrayCircuit,
}

impl SolarArrayModel {
    /// Compose a cell model with a circuit description (infallible; both
    /// parts were already validated by their own constructors).
    pub fn new(cell: SolarCellModel, circuit: ArrayCircuit) -> Self {
        Self { cell, circuit }
    }

    /// P3 spec-to-model lowering SINGLE HOME for the full array: build
    /// the array model from validated mission-layer specs
    /// ([`crate::mission::power::SolarCellSpec`] +
    /// [`crate::mission::power::ArrayCircuitSpec`]; `power` imports
    /// `mission` — the allowed layering direction). Composes
    /// [`SolarCellModel::from_spec`] with [`ArrayCircuit::from_spec`],
    /// so both shared validations and the c2 fit re-run — defense in
    /// depth.
    pub fn from_specs(
        cell_spec: &SolarCellSpec,
        circuit_spec: &ArrayCircuitSpec,
    ) -> LeibnizResult<Self> {
        Ok(Self::new(
            SolarCellModel::from_spec(cell_spec)?,
            ArrayCircuit::from_spec(circuit_spec)?,
        ))
    }

    /// The underlying cell model.
    pub fn cell(&self) -> &SolarCellModel {
        &self.cell
    }

    /// The wiring description.
    pub fn circuit(&self) -> &ArrayCircuit {
        &self.circuit
    }

    /// Array current at array terminal voltage `v_array_v`, irradiance
    /// `g_w_m2`, temperature `t_k`, A.
    ///
    /// Series cells share the current and split the voltage evenly;
    /// parallel strings add their currents:
    /// `strings * cell.current_a(v_array_v / cells_per_string, g, t)`.
    pub fn current_a(&self, v_array_v: f64, g_w_m2: f64, t_k: f64) -> f64 {
        f64::from(self.circuit.strings)
            * self.cell.current_a(
                v_array_v / f64::from(self.circuit.cells_per_string),
                g_w_m2,
                t_k,
            )
    }

    /// Array open-circuit voltage at temperature `t_k`, V (cell Voc times
    /// the series cell count).
    pub fn voc_v_at(&self, t_k: f64) -> f64 {
        self.cell.voc_v_at(t_k) * f64::from(self.circuit.cells_per_string)
    }

    /// Array short-circuit current at irradiance `g_w_m2` and
    /// temperature `t_k`, A (cell Isc times the parallel string count).
    pub fn isc_a_at(&self, g_w_m2: f64, t_k: f64) -> f64 {
        self.cell.isc_a_at(g_w_m2, t_k) * f64::from(self.circuit.strings)
    }

    /// Array maximum-power point at irradiance `g_w_m2` and
    /// temperature `t_k`.
    ///
    /// Frozen scaling order, bit-reproducible from the cell MPP: voltage
    /// times `cells_per_string`, current times `strings`, then power as the
    /// product of the two scaled terms.
    pub fn mpp(&self, g_w_m2: f64, t_k: f64) -> MppPoint {
        let cell_mpp = self.cell.mpp(g_w_m2, t_k);
        let v_v = cell_mpp.v_v * f64::from(self.circuit.cells_per_string);
        let i_a = cell_mpp.i_a * f64::from(self.circuit.strings);
        MppPoint {
            v_v,
            i_a,
            p_w: v_v * i_a,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn reference_datasheet() -> SolarCellDatasheet {
        SolarCellDatasheet {
            voc_v: 2.69,
            isc_a: 0.462,
            vmp_v: 2.39,
            imp_a: 0.446,
            g_ref_w_m2: 1361.0,
            t_ref_k: 301.15,
            alpha_isc_a_per_k: 3.2e-4,
            beta_voc_v_per_k: -6.2e-3,
        }
    }

    #[test]
    fn c2_fit_residual_changes_sign_across_the_solve_bracket() {
        let ds = reference_datasheet();
        let vmp_over_voc = ds.vmp_v / ds.voc_v;
        let r_target = 1.0 - ds.imp_a / ds.isc_a;
        let residual_lo = c2_fit_ratio(C2_SOLVE_BRACKET_LO, vmp_over_voc) - r_target;
        let residual_hi = c2_fit_ratio(C2_SOLVE_BRACKET_HI, vmp_over_voc) - r_target;
        assert!(residual_lo.is_finite());
        assert!(residual_hi.is_finite());
        assert!(
            residual_lo < 0.0,
            "r(c2) -> 0 as c2 -> 0+, below the target"
        );
        assert!(
            residual_hi > 0.0,
            "r(c2) -> vmp/voc as c2 -> inf, above the target"
        );
    }

    #[test]
    fn overflow_safe_fit_ratio_matches_naive_expm1_ratio_where_it_is_finite() {
        let vmp_over_voc = 2.39_f64 / 2.69_f64;
        for &c2 in &[0.01, 0.033, 0.1, 1.0, 10.0, 1e3] {
            let a = vmp_over_voc / c2;
            let b = 1.0 / c2;
            let naive = a.exp_m1() / b.exp_m1();
            assert!(naive.is_finite());
            let safe = c2_fit_ratio(c2, vmp_over_voc);
            assert!(
                (safe - naive).abs() <= 1e-12 * naive.abs(),
                "c2 = {c2}: safe {safe} vs naive {naive}"
            );
        }
        // For tiny c2 the naive ratio is inf/inf = NaN while the
        // overflow-safe form stays finite (and tends to 0).
        let tiny_c2 = 1e-4;
        let a = vmp_over_voc / tiny_c2;
        let b = 1.0 / tiny_c2;
        assert!((a.exp_m1() / b.exp_m1()).is_nan());
        let safe = c2_fit_ratio(tiny_c2, vmp_over_voc);
        assert!(safe.is_finite());
        assert!(safe >= 0.0);
    }

    #[test]
    fn fitted_constants_satisfy_the_open_circuit_constraint() {
        let cell = SolarCellModel::new(reference_datasheet()).expect("reference datasheet fits");
        let product = cell.c1() * (1.0 / cell.c2()).exp_m1();
        assert!(
            (product - 1.0).abs() <= f64::EPSILON,
            "c1 * expm1(1/c2) = {product} should be 1 within one ulp"
        );
    }
}
