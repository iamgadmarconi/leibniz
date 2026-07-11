//! P9 mission-life degradation models (owner: package
//! p9-degradation-core): the pure deterministic factor math lowered
//! from the `mission::power::DegradationSpec` config surface.
//!
//! FROZEN conventions: time is TDB `et` seconds past J2000 everywhere;
//! elapsed mission life is measured in Julian years through the
//! [`years_since`] / [`SECONDS_PER_JULIAN_YEAR`] single homes;
//! degradation factors are dimensionless multipliers; battery cycle
//! fade is booked per FEC (full equivalent cycle). Fully deterministic
//! — no RNG anywhere; bit-identical replay is a test invariant.
//!
//! Layering: inherits the frozen `power/` freeze — never imports
//! `comms/` or `dynamics/`; may import `mission/` (the spec home) and
//! `crate::analysis` error contracts. No serde/PyO3.

pub mod array;
pub mod battery;

pub use array::ArrayDegradationModel;
pub use battery::{BatteryDegradationModel, MIN_BATTERY_CAPACITY_FACTOR, fec_from_soc_series};

use crate::{analysis::LeibnizResult, mission::power::DegradationSpec};

/// Seconds per Julian year (exactly 365.25 days of 86400 s): the
/// SINGLE home of the mission-year length — every seconds-to-years
/// conversion in the degradation stack goes through [`years_since`]
/// and this constant, never a re-derived literal.
pub const SECONDS_PER_JULIAN_YEAR: f64 = 31_557_600.0;

/// Elapsed mission life in Julian years between the absolute mission
/// start epoch and `epoch_et_s` (both TDB seconds past J2000).
///
/// FROZEN formula:
/// `f64::max(0.0, (epoch_et_s - mission_start_et_s) / SECONDS_PER_JULIAN_YEAR)`.
/// Epochs BEFORE mission start clamp to `0.0` years (begin-of-life
/// factors — a documented choice). Fail-soft: a non-finite input
/// yields `0.0` via an explicit `is_finite` guard before the division
/// (NaN must not leak — the hot-path contract of
/// `power/energy.rs::solar_input_w`).
pub fn years_since(mission_start_et_s: f64, epoch_et_s: f64) -> f64 {
    if !mission_start_et_s.is_finite() || !epoch_et_s.is_finite() {
        return 0.0;
    }
    f64::max(0.0, (epoch_et_s - mission_start_et_s) / SECONDS_PER_JULIAN_YEAR)
}

/// Degradation factors evaluated at one epoch: elapsed years plus the
/// dimensionless array / battery multipliers.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DegradationSnapshot {
    /// Elapsed mission life in Julian years.
    pub years: f64,
    /// Solar-array power factor (dimensionless multiplier).
    pub array_factor: f64,
    /// Battery calendar-fade factor (dimensionless multiplier).
    pub battery_calendar_factor: f64,
    /// Battery cycle-fade factor (dimensionless multiplier).
    pub battery_cycle_factor: f64,
    /// Combined battery capacity factor (dimensionless multiplier).
    pub battery_capacity_factor: f64,
}

/// Lowered degradation models for one march: the optional array and
/// battery models plus the absolute mission-start epoch.
#[derive(Debug, Clone, PartialEq)]
pub struct DegradationModels {
    array: Option<ArrayDegradationModel>,
    battery: Option<BatteryDegradationModel>,
    mission_start_et_s: f64,
}

impl DegradationModels {
    /// Lower a validated `mission::power::DegradationSpec` into the
    /// factor models — the P9 spec-to-model lowering SINGLE home.
    ///
    /// Delegates to [`ArrayDegradationModel::from_spec`] and
    /// [`BatteryDegradationModel::from_spec`] for whichever components
    /// are present, after a defense-in-depth aggregate re-validation
    /// (`DegradationSpec::validate`, the `SolarArrayModel::from_specs`
    /// idiom — byte-identical messages through either constructor
    /// path).
    pub fn from_spec(spec: &DegradationSpec) -> LeibnizResult<Self> {
        spec.validate()?;
        let array = match spec.array() {
            Some(array_spec) => Some(ArrayDegradationModel::from_spec(array_spec)?),
            None => None,
        };
        let battery = match spec.battery() {
            Some(battery_spec) => Some(BatteryDegradationModel::from_spec(battery_spec)?),
            None => None,
        };
        Ok(Self {
            array,
            battery,
            mission_start_et_s: spec.mission_start_et_s(),
        })
    }

    /// Optional solar-array degradation model.
    pub fn array(&self) -> Option<&ArrayDegradationModel> {
        self.array.as_ref()
    }

    /// Optional battery degradation model.
    pub fn battery(&self) -> Option<&BatteryDegradationModel> {
        self.battery.as_ref()
    }

    /// Absolute mission-start epoch (TDB seconds past J2000).
    pub fn mission_start_et_s(&self) -> f64 {
        self.mission_start_et_s
    }

    /// Evaluate every degradation factor at `epoch_et_s` (absolute TDB
    /// seconds past J2000) with `fec` full equivalent cycles
    /// accumulated — the mission-epoch evaluation helper the plan
    /// names, and the ONE composition home: elapsed years via
    /// [`years_since`]; the array factor via
    /// [`ArrayDegradationModel::factor_at_years`] or EXACTLY `1.0`
    /// when absent; the three battery factors via the
    /// [`BatteryDegradationModel`] methods or EXACTLY `1.0` when
    /// absent. The P9 march (package p9-march) calls the same model
    /// methods per step and must produce identical numbers.
    pub fn snapshot_at(&self, epoch_et_s: f64, fec: f64) -> DegradationSnapshot {
        let years = years_since(self.mission_start_et_s, epoch_et_s);
        let array_factor = match &self.array {
            Some(array) => array.factor_at_years(years),
            None => 1.0,
        };
        let (battery_calendar_factor, battery_cycle_factor, battery_capacity_factor) =
            match &self.battery {
                Some(battery) => (
                    battery.calendar_factor_at_years(years),
                    battery.cycle_factor_at_fec(fec),
                    battery.capacity_factor(years, fec),
                ),
                None => (1.0, 1.0, 1.0),
            };
        DegradationSnapshot {
            years,
            array_factor,
            battery_calendar_factor,
            battery_cycle_factor,
            battery_capacity_factor,
        }
    }
}
