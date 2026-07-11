//! P9 mission-life degradation specs (owner: package
//! p9-degradation-core): pure validated configuration for solar-array
//! power fade and battery capacity fade over mission life.
//!
//! FROZEN P9 conventions:
//!
//! - ALL degradation parameters are OPTIONAL: an absent component (or
//!   an absent [`DegradationSpec`] altogether) means ZERO degradation
//!   and bit-identical behavior to a run that never mentioned
//!   degradation — the harmless-empty convention of the loads field
//!   (`power/simulation/service.rs` rule j).
//! - Mission-life degradation is an Electrical-tier-only feature in v1:
//!   [`super::PowerSubsystem::validate`] rejects a degradation spec on
//!   [`super::PowerModelFidelity::EnergyBalance`] (the bit-frozen C7
//!   path enforced by the `comms_power_c7` / `comms_network_power_n4` /
//!   `comms_golden_c10` goldens).
//! - The comms-coupled transmit gate and the N4 network march do NOT
//!   consume degradation in v1 — a scoped deferral, enforced by
//!   `ElectricalModel::new` (package p9-service).
//! - Time is TDB `et` seconds past J2000 everywhere
//!   ([`DegradationSpec::mission_start_et_s`] is an absolute TDB epoch);
//!   degradation factors are dimensionless multipliers; battery cycle
//!   fade is booked per FEC (full equivalent cycle, SoC throughput over
//!   full capacity).
//!
//! Pure validated configuration data — no dynamics, no serde/PyO3.
//! Style follows the sibling `mission::power` specs: private fields,
//! `new(...) -> LeibnizResult<Self>` constructors that call
//! `validate()`, one getter per field. The factor MATH lives in the
//! `power/degradation/` domain single home, never here.

use crate::{
    mission::{
        attitude::{validate_finite_non_negative, validate_finite_positive},
        power::validate_fraction_in_unit_interval,
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Validate a fractional fade rate in the half-open window [0, 1):
/// finite, at least `0.0` (zero degradation accepted), and STRICTLY
/// below `1.0` (a rate of exactly `1.0` would zero the hardware within
/// one year, breaking the strictly-positive factor contract of the
/// `power/degradation` models).
///
/// Local helper: the window differs from both the mission fraction
/// homes (`validate_fraction_in_unit_interval` is (0, 1];
/// `validate_soc_window` is SoC-labeled), so degradation rates get
/// their own single home here, shared by every degradation spec field.
fn validate_fade_rate(value: f64, what: &str) -> LeibnizResult<()> {
    if !value.is_finite() || value < 0.0 || value >= 1.0 {
        return Err(LeibnizError::validation(format!(
            "{what} must be finite, >= 0, and strictly < 1, got {value}"
        )));
    }
    Ok(())
}

/// Solar-array degradation model selector (closed enum, config only —
/// the factor math single home is
/// `power/degradation/array.rs::ArrayDegradationModel`).
///
/// Public-field enum following the `EpsTopology` idiom
/// (`mission/power/eps.rs`): the variants carry `pub` fields, so the
/// enclosing constructors ([`DegradationSpec::new`] and the model-layer
/// `ArrayDegradationModel::from_spec`) own the validation through the
/// single home [`validate_array_degradation`] — the netflow
/// defensive-validation idiom.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum ArrayDegradationSpec {
    /// Constant fractional array-power fade per Julian year, compounded:
    /// factor `(1 - rate_per_year)^years`.
    AnnualRate {
        /// Fractional power fade per Julian year (dimensionless), in
        /// the half-open window [0, 1): `0.0` accepted (zero
        /// degradation), `1.0` rejected.
        rate_per_year: f64,
    },
    /// Begin-of-life / end-of-life factor pair reached at `eol_years`,
    /// linearly interpolated on the years axis and HELD at
    /// `eol_factor` beyond end-of-life (no extrapolation).
    BolEol {
        /// Begin-of-life power factor (dimensionless multiplier),
        /// finite, strictly above `0.0`, at most `1.0`.
        bol_factor: f64,
        /// End-of-life power factor (dimensionless multiplier),
        /// finite, strictly above `0.0`, at most `bol_factor`
        /// (monotone non-increasing life; equal accepted).
        eol_factor: f64,
        /// Mission years at which `eol_factor` is reached (Julian
        /// years), finite and strictly positive.
        eol_years: f64,
    },
}

/// Validate an [`ArrayDegradationSpec`] variant's parameters — the
/// SINGLE validation home, shared with the model layer
/// (`ArrayDegradationModel::from_spec` re-validates through this same
/// function, so an invalid value fails with a byte-identical message
/// through either constructor path — defense in depth).
///
/// EXHAUSTIVE match on the closed enum — no wildcard arm, so a new
/// variant fails to compile until handled here.
pub(crate) fn validate_array_degradation(spec: ArrayDegradationSpec) -> LeibnizResult<()> {
    match spec {
        ArrayDegradationSpec::AnnualRate { rate_per_year } => {
            validate_fade_rate(rate_per_year, "array degradation rate_per_year")
        }
        ArrayDegradationSpec::BolEol {
            bol_factor,
            eol_factor,
            eol_years,
        } => {
            validate_fraction_in_unit_interval(bol_factor, "array degradation bol_factor")?;
            validate_fraction_in_unit_interval(eol_factor, "array degradation eol_factor")?;
            if eol_factor > bol_factor {
                return Err(LeibnizError::validation(format!(
                    "array degradation eol_factor must be <= bol_factor ({bol_factor}) — \
                     mission life is monotone non-increasing — got {eol_factor}"
                )));
            }
            validate_finite_positive(eol_years, "array degradation eol_years")
        }
    }
}

/// Battery degradation spec: calendar fade per Julian year plus cycle
/// fade per FEC (full equivalent cycle), with an optional initial FEC
/// count carried in from prior mission life.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BatteryDegradationSpec {
    calendar_fade_per_year: f64,
    cycle_fade_per_fec: f64,
    initial_fec: f64,
}

impl BatteryDegradationSpec {
    /// Build a validated battery degradation spec. An `initial_fec` of
    /// `None` resolves to exactly `0.0` (a fresh battery) — the
    /// `BatteryCellModel` `coulombic_efficiency` `Option` idiom
    /// (`power/electrical/battery.rs`). A `Some` value lets a user
    /// pre-load full-equivalent-cycle history accumulated before the
    /// simulated span.
    pub fn new(
        calendar_fade_per_year: f64,
        cycle_fade_per_fec: f64,
        initial_fec: Option<f64>,
    ) -> LeibnizResult<Self> {
        let spec = Self {
            calendar_fade_per_year,
            cycle_fade_per_fec,
            initial_fec: initial_fec.unwrap_or(0.0),
        };
        spec.validate()?;
        Ok(spec)
    }

    /// Validate the fade rates and the initial FEC count.
    ///
    /// Both fade rates are fractions in the half-open window [0, 1)
    /// (`0.0` accepted — zero degradation; `1.0` rejected);
    /// `initial_fec` must be finite and at least `0.0`.
    pub fn validate(&self) -> LeibnizResult<()> {
        validate_fade_rate(
            self.calendar_fade_per_year,
            "battery degradation calendar_fade_per_year",
        )?;
        validate_fade_rate(
            self.cycle_fade_per_fec,
            "battery degradation cycle_fade_per_fec",
        )?;
        validate_finite_non_negative(self.initial_fec, "battery degradation initial_fec")?;
        Ok(())
    }

    /// Fractional capacity fade per Julian year (dimensionless).
    pub fn calendar_fade_per_year(&self) -> f64 {
        self.calendar_fade_per_year
    }

    /// Fractional capacity fade per FEC (dimensionless).
    pub fn cycle_fade_per_fec(&self) -> f64 {
        self.cycle_fade_per_fec
    }

    /// FEC count already accumulated at `mission_start_et_s` (resolved:
    /// a `None` constructor argument reads back as exactly `0.0`).
    pub fn initial_fec(&self) -> f64 {
        self.initial_fec
    }
}

/// Whole mission-life degradation spec: the absolute mission-start
/// epoch plus the optional array and battery models.
///
/// `mission_start_et_s` is an absolute TDB epoch (seconds past J2000,
/// frozen time convention) — the epoch at which the hardware is
/// begin-of-life; elapsed mission life is measured from it in Julian
/// years (`power/degradation/mod.rs::years_since`, the single home).
///
/// BOTH components `None` is LEGAL and equivalent to zero degradation
/// (the harmless-empty convention of the loads field): every factor
/// evaluates to exactly `1.0` and behavior is bit-identical to a run
/// without a degradation spec.
#[derive(Debug, Clone, PartialEq)]
pub struct DegradationSpec {
    mission_start_et_s: f64,
    array: Option<ArrayDegradationSpec>,
    battery: Option<BatteryDegradationSpec>,
}

impl DegradationSpec {
    /// Build a validated degradation spec.
    pub fn new(
        mission_start_et_s: f64,
        array: Option<ArrayDegradationSpec>,
        battery: Option<BatteryDegradationSpec>,
    ) -> LeibnizResult<Self> {
        let spec = Self {
            mission_start_et_s,
            array,
            battery,
        };
        spec.validate()?;
        Ok(spec)
    }

    /// Validate the aggregate: `mission_start_et_s` must be finite (an
    /// absolute TDB epoch), then cascade into whichever components are
    /// present (both absent is legal — zero degradation).
    pub fn validate(&self) -> LeibnizResult<()> {
        if !self.mission_start_et_s.is_finite() {
            return Err(LeibnizError::validation(format!(
                "degradation mission_start_et_s must be a finite TDB epoch \
                 (seconds past J2000), got {}",
                self.mission_start_et_s
            )));
        }
        if let Some(array) = self.array {
            validate_array_degradation(array)?;
        }
        if let Some(battery) = &self.battery {
            battery.validate()?;
        }
        Ok(())
    }

    /// Absolute mission-start epoch (TDB seconds past J2000).
    pub fn mission_start_et_s(&self) -> f64 {
        self.mission_start_et_s
    }

    /// Optional solar-array degradation model (present iff configured).
    pub fn array(&self) -> Option<&ArrayDegradationSpec> {
        self.array.as_ref()
    }

    /// Optional battery degradation model (present iff configured).
    pub fn battery(&self) -> Option<&BatteryDegradationSpec> {
        self.battery.as_ref()
    }
}
