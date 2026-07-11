//! Mission-layer validated specs for the P1 solar electrical models.
//!
//! OWNER: p3-solar-specs (this package fills in validation and the
//! spec-to-model lowering; the shapes here are the frozen scaffold).
//!
//! Frozen units: voltage V, current A, irradiance W/m^2, temperature K,
//! areal heat capacity J/(m^2 K); temperature coefficients A/K and V/K.
//! Style follows `mission::power`: private fields, `new(...) ->
//! LeibnizResult<Self>` constructors that call `validate()`, one getter
//! per field. Pure validated configuration data — no serde/PyO3.

use crate::{
    mission::power::{
        require_non_negative_finite, require_positive_finite, validate_fraction_in_unit_interval,
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// SINGLE HOME (P3) for the closed-form solar-cell datasheet bounds
/// validation, shared verbatim between [`SolarCellSpec::validate`] and
/// `power/electrical/array.rs::SolarCellModel::new` (which additionally
/// keeps the c2-solve bracket/root checks inline — those need the fit
/// machinery and stay in the model). Error messages are byte-frozen:
/// P1 tests (`power_electrical_array_p1.rs`) and VALIDATION_MATRIX rows
/// assert on them — never duplicate or reword a message string.
///
/// Units: V, A, W/m^2, K; temperature coefficients A/K and V/K.
///
/// Checks: the six reference-condition parameters finite and strictly
/// positive; `vmp_v` strictly below `voc_v`; `imp_a` strictly below
/// `isc_a`; `alpha_isc_a_per_k` and `beta_voc_v_per_k` finite (any
/// sign); and the model fill-factor condition
/// `vmp_v/voc_v + imp_a/isc_a > 1` (strictly), without which the
/// simplified explicit IV model has no c2 fit.
///
/// DOCUMENTED model-consistency deferral (P3): the closed-form
/// fill-factor condition above is NECESSARY but not quite sufficient
/// for the c2 fit — the fit ratio approaches its supremum `vmp_v/voc_v`
/// only as c2 grows without bound, so a datasheet whose fill-factor
/// margin `vmp_v/voc_v + imp_a/isc_a - 1` is smaller than roughly
/// `(vmp_v/voc_v) * (1 - vmp_v/voc_v) / (2 * C2_SOLVE_BRACKET_HI)`
/// (about 1e-7 for typical cells) passes this check yet is rejected by
/// the c2 bracket-sign-change check in `SolarCellModel::new` when the
/// spec is lowered (`SolarCellModel::from_spec`). Closing the gap here
/// would pull the fit machinery into the spec layer, so a
/// near-degenerate `Validated` spec can still fail at spec-to-model
/// lowering — the rejection stays LOUD (a validation error at
/// `from_spec`), never silent; the pinning test is
/// `near_degenerate_fill_factor_validates_but_fails_lowering` in
/// `power_specs_solar_p3.rs`.
// Negated comparisons are deliberate: `!(a < b)` also rejects NaN
// operands, unlike the positive `a >= b` rewrite clippy suggests.
#[allow(clippy::neg_cmp_op_on_partial_ord, reason = "the negated comparison also rejects NaN operands, unlike the positive rewrite clippy suggests")]
#[expect(
    clippy::too_many_arguments,
    reason = "frozen P3 shared-validation shape: the eight reference-condition \
              cell parameters in declared field order"
)]
pub(crate) fn validate_solar_cell_values(
    voc_v: f64,
    isc_a: f64,
    vmp_v: f64,
    imp_a: f64,
    g_ref_w_m2: f64,
    t_ref_k: f64,
    alpha_isc_a_per_k: f64,
    beta_voc_v_per_k: f64,
) -> LeibnizResult<()> {
    require_positive_finite(voc_v, "solar cell datasheet voc_v")?;
    require_positive_finite(isc_a, "solar cell datasheet isc_a")?;
    require_positive_finite(vmp_v, "solar cell datasheet vmp_v")?;
    require_positive_finite(imp_a, "solar cell datasheet imp_a")?;
    require_positive_finite(g_ref_w_m2, "solar cell datasheet g_ref_w_m2")?;
    require_positive_finite(t_ref_k, "solar cell datasheet t_ref_k")?;
    if !(vmp_v < voc_v) {
        return Err(LeibnizError::validation(format!(
            "solar cell datasheet vmp_v ({vmp_v}) must be strictly less than voc_v ({voc_v})"
        )));
    }
    if !(imp_a < isc_a) {
        return Err(LeibnizError::validation(format!(
            "solar cell datasheet imp_a ({imp_a}) must be strictly less than isc_a ({isc_a})"
        )));
    }
    if !alpha_isc_a_per_k.is_finite() {
        return Err(LeibnizError::validation(format!(
            "solar cell datasheet alpha_isc_a_per_k ({alpha_isc_a_per_k}) must be finite"
        )));
    }
    if !beta_voc_v_per_k.is_finite() {
        return Err(LeibnizError::validation(format!(
            "solar cell datasheet beta_voc_v_per_k ({beta_voc_v_per_k}) must be finite"
        )));
    }

    let vmp_over_voc = vmp_v / voc_v;
    let imp_over_isc = imp_a / isc_a;
    // Model fill-factor condition: the supremum of r(c2) over c2 is
    // vmp_v/voc_v, so a root of r(c2) = 1 - imp_a/isc_a exists only when
    // vmp_v/voc_v + imp_a/isc_a > 1 (strictly).
    if !(vmp_over_voc + imp_over_isc > 1.0) {
        return Err(LeibnizError::validation(format!(
            "solar cell datasheet is inconsistent with the simplified explicit IV model: \
             vmp_v/voc_v + imp_a/isc_a ({}) must be strictly greater than 1 \
             (model fill-factor condition)",
            vmp_over_voc + imp_over_isc
        )));
    }
    Ok(())
}

/// SINGLE HOME (P3) for the array-circuit count validation, shared
/// verbatim between [`ArrayCircuitSpec::validate`] and
/// `power/electrical/array.rs::ArrayCircuit::new`. Error messages are
/// byte-frozen (P1 tests assert on them) — never duplicate a message
/// string. The `cell_count` formula stays single-homed on
/// `ArrayCircuit`, NOT here.
pub(crate) fn validate_array_circuit_counts(
    cells_per_string: u32,
    strings: u32,
) -> LeibnizResult<()> {
    if cells_per_string == 0 {
        return Err(LeibnizError::validation(
            "array circuit cells_per_string must be at least 1 (got 0)",
        ));
    }
    if strings == 0 {
        return Err(LeibnizError::validation(
            "array circuit strings must be at least 1 (got 0)",
        ));
    }
    Ok(())
}

/// SINGLE HOME (P3) for the flat-plate array-thermal bounds validation,
/// shared verbatim between [`ArrayThermalSpec::validate`] and
/// `power/electrical/thermal.rs::FlatPlateThermalModel::new`. Error
/// messages are byte-frozen (P1 tests assert on them) — never duplicate
/// a message string.
///
/// Units: temperature K, areal heat capacity J/(m^2 K).
///
/// Bounds: `absorptivity` a fraction in the half-open interval (0, 1]
/// (single fraction-validation home
/// `mission::power::validate_fraction_in_unit_interval`);
/// `emissivity_effective` finite, strictly greater than 0, at most 2.0
/// (two radiating faces of emissivity at most 1 each);
/// `sink_temperature_k` finite non-negative (0.0 legal — deep space);
/// `areal_heat_capacity_j_per_m2_k` finite strictly positive.
pub(crate) fn validate_flat_plate_thermal_values(
    absorptivity: f64,
    emissivity_effective: f64,
    sink_temperature_k: f64,
    areal_heat_capacity_j_per_m2_k: f64,
) -> LeibnizResult<()> {
    validate_fraction_in_unit_interval(absorptivity, "flat-plate thermal absorptivity")?;
    if !emissivity_effective.is_finite()
        || emissivity_effective <= 0.0
        || emissivity_effective > 2.0
    {
        return Err(LeibnizError::validation(format!(
            "flat-plate thermal emissivity_effective must be finite, > 0, and <= 2 \
             (two faces of emissivity at most 1 each), got {emissivity_effective}"
        )));
    }
    require_non_negative_finite(sink_temperature_k, "flat-plate thermal sink_temperature_k")?;
    require_positive_finite(
        areal_heat_capacity_j_per_m2_k,
        "flat-plate thermal areal_heat_capacity_j_per_m2_k",
    )?;
    Ok(())
}

/// Single-cell IV-curve spec at reference conditions for the P1
/// single-diode-style array model (`power/electrical/array.rs`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SolarCellSpec {
    voc_v: f64,
    isc_a: f64,
    vmp_v: f64,
    imp_a: f64,
    g_ref_w_m2: f64,
    t_ref_k: f64,
    alpha_isc_a_per_k: f64,
    beta_voc_v_per_k: f64,
}

impl SolarCellSpec {
    /// Build a validated solar-cell spec.
    #[expect(
        clippy::too_many_arguments,
        reason = "frozen P3 spec constructor shape: the eight reference-condition \
                  cell parameters in declared field order"
    )]
    pub fn new(
        voc_v: f64,
        isc_a: f64,
        vmp_v: f64,
        imp_a: f64,
        g_ref_w_m2: f64,
        t_ref_k: f64,
        alpha_isc_a_per_k: f64,
        beta_voc_v_per_k: f64,
    ) -> LeibnizResult<Self> {
        let spec = Self {
            voc_v,
            isc_a,
            vmp_v,
            imp_a,
            g_ref_w_m2,
            t_ref_k,
            alpha_isc_a_per_k,
            beta_voc_v_per_k,
        };
        spec.validate()?;
        Ok(spec)
    }

    /// Validate the cell spec.
    ///
    /// Delegates to [`validate_solar_cell_values`] — the P3 single home
    /// shared with `power/electrical/array.rs::SolarCellModel::new`
    /// (which additionally runs the c2-solve bracket/root checks that
    /// need the fit machinery). Documented model-consistency deferral:
    /// a NEAR-DEGENERATE fill-factor margin (below about 1e-7) passes
    /// here but is rejected loudly at spec-to-model lowering — see the
    /// [`validate_solar_cell_values`] doc.
    pub fn validate(&self) -> LeibnizResult<()> {
        validate_solar_cell_values(
            self.voc_v,
            self.isc_a,
            self.vmp_v,
            self.imp_a,
            self.g_ref_w_m2,
            self.t_ref_k,
            self.alpha_isc_a_per_k,
            self.beta_voc_v_per_k,
        )
    }

    /// Open-circuit voltage at reference conditions, V.
    pub fn voc_v(&self) -> f64 {
        self.voc_v
    }

    /// Short-circuit current at reference conditions, A.
    pub fn isc_a(&self) -> f64 {
        self.isc_a
    }

    /// Maximum-power-point voltage at reference conditions, V.
    pub fn vmp_v(&self) -> f64 {
        self.vmp_v
    }

    /// Maximum-power-point current at reference conditions, A.
    pub fn imp_a(&self) -> f64 {
        self.imp_a
    }

    /// Reference irradiance, W/m^2.
    pub fn g_ref_w_m2(&self) -> f64 {
        self.g_ref_w_m2
    }

    /// Reference temperature, K.
    pub fn t_ref_k(&self) -> f64 {
        self.t_ref_k
    }

    /// Short-circuit-current temperature coefficient, A/K.
    pub fn alpha_isc_a_per_k(&self) -> f64 {
        self.alpha_isc_a_per_k
    }

    /// Open-circuit-voltage temperature coefficient, V/K.
    pub fn beta_voc_v_per_k(&self) -> f64 {
        self.beta_voc_v_per_k
    }
}

/// Array circuit topology: cells in series per string, strings in
/// parallel.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ArrayCircuitSpec {
    cells_per_string: u32,
    strings: u32,
}

impl ArrayCircuitSpec {
    /// Build a validated array-circuit spec.
    pub fn new(cells_per_string: u32, strings: u32) -> LeibnizResult<Self> {
        let spec = Self {
            cells_per_string,
            strings,
        };
        spec.validate()?;
        Ok(spec)
    }

    /// Validate the circuit spec.
    ///
    /// Delegates to [`validate_array_circuit_counts`] — the P3 single
    /// home shared with `power/electrical/array.rs::ArrayCircuit::new`.
    pub fn validate(&self) -> LeibnizResult<()> {
        validate_array_circuit_counts(self.cells_per_string, self.strings)
    }

    /// Cells in series per string.
    pub fn cells_per_string(&self) -> u32 {
        self.cells_per_string
    }

    /// Strings in parallel.
    pub fn strings(&self) -> u32 {
        self.strings
    }
}

/// Array thermal spec for the P1 lumped array-temperature model
/// (`power/electrical/thermal.rs`).
///
/// Frozen units: temperature K, areal heat capacity J/(m^2 K);
/// absorptivity and effective emissivity are dimensionless fractions.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ArrayThermalSpec {
    absorptivity: f64,
    emissivity_effective: f64,
    sink_temperature_k: f64,
    areal_heat_capacity_j_per_m2_k: f64,
}

impl ArrayThermalSpec {
    /// Build a validated array-thermal spec.
    pub fn new(
        absorptivity: f64,
        emissivity_effective: f64,
        sink_temperature_k: f64,
        areal_heat_capacity_j_per_m2_k: f64,
    ) -> LeibnizResult<Self> {
        let spec = Self {
            absorptivity,
            emissivity_effective,
            sink_temperature_k,
            areal_heat_capacity_j_per_m2_k,
        };
        spec.validate()?;
        Ok(spec)
    }

    /// Validate the thermal spec.
    ///
    /// Delegates to [`validate_flat_plate_thermal_values`] — the P3
    /// single home shared with
    /// `power/electrical/thermal.rs::FlatPlateThermalModel::new`.
    pub fn validate(&self) -> LeibnizResult<()> {
        validate_flat_plate_thermal_values(
            self.absorptivity,
            self.emissivity_effective,
            self.sink_temperature_k,
            self.areal_heat_capacity_j_per_m2_k,
        )
    }

    /// Solar absorptivity, dimensionless fraction.
    pub fn absorptivity(&self) -> f64 {
        self.absorptivity
    }

    /// Effective (two-sided) emissivity, dimensionless fraction.
    pub fn emissivity_effective(&self) -> f64 {
        self.emissivity_effective
    }

    /// Radiative sink temperature, K.
    pub fn sink_temperature_k(&self) -> f64 {
        self.sink_temperature_k
    }

    /// Areal heat capacity, J/(m^2 K).
    pub fn areal_heat_capacity_j_per_m2_k(&self) -> f64 {
        self.areal_heat_capacity_j_per_m2_k
    }
}
