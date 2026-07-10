//! Mission-layer validated specs for the P1 equivalent-circuit battery.
//!
//! OWNER: p3-battery-specs. The voc-curve monotonicity rules and the
//! pack-count rules are SINGLE-HOMED here ([`validate_voc_soc_points`],
//! [`validate_battery_pack_counts`]) and shared with the P1 models in
//! `power/electrical/battery.rs` (`VocSocTable::new`,
//! `BatteryPackModel::new`); the spec-to-model lowering single home is
//! `BatteryCellModel::from_spec` / `BatteryPackModel::from_spec` there.
//! The depth-of-discharge floor is NOT re-modeled here — it stays
//! single-homed on `BatterySpec` (`floor_wh` and its `soc_floor` twin
//! in `mission/power/mod.rs`).
//!
//! Frozen units: voltage V, current A, capacity Ah, resistance ohm; SoC
//! in [0, 1] over FULL capacity (frozen convention 2); coulombic
//! efficiency a dimensionless fraction. Style follows `mission::power`:
//! private fields, `new(...) -> LeibnizResult<Self>` constructors that
//! call `validate()`, one getter per field. No serde/PyO3.

use crate::{
    mission::{
        attitude::{validate_finite_non_negative, validate_finite_positive},
        power::validate_fraction_in_unit_interval,
    },
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Validate a `(soc, voc_v)` open-circuit-voltage curve — the SINGLE
/// HOME of the voc-curve table rules, shared by
/// [`crate::power::electrical::VocSocTable::new`] (P1 model boundary)
/// and [`BatteryCellSpec::validate`] (P3 spec boundary).
///
/// Rules (error messages are frozen — P1 tests and the
/// VALIDATION_MATRIX assert on them byte-for-byte):
///
/// * at least 2 points;
/// * every soc finite; every voc finite and strictly above `0.0`;
/// * first soc exactly `0.0`, last soc exactly `1.0` (full coverage of
///   the frozen SoC domain [0, 1] over FULL capacity);
/// * soc strictly increasing;
/// * voc monotonic NON-decreasing — strict decreases rejected, ties
///   legal (a flat table is the constant-voltage test idealization).
pub(crate) fn validate_voc_soc_points(points: &[(f64, f64)]) -> LeibnizResult<()> {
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
    Ok(())
}

/// Validate battery-pack cell counts — the SINGLE HOME of the pack-count
/// rules, shared by [`crate::power::electrical::BatteryPackModel::new`]
/// (P1 model boundary) and [`BatteryPackSpec::validate`] (P3 spec
/// boundary). Error messages are frozen (P1 tests assert on them).
pub(crate) fn validate_battery_pack_counts(series: u32, parallel: u32) -> LeibnizResult<()> {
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
    Ok(())
}

/// Single-cell equivalent-circuit battery spec: an open-circuit-voltage
/// curve over SoC, an internal resistance, a capacity, and a coulombic
/// efficiency.
#[derive(Debug, Clone, PartialEq)]
pub struct BatteryCellSpec {
    voc_points: Vec<(f64, f64)>,
    r_int_ohm: f64,
    capacity_ah: f64,
    coulombic_efficiency: f64,
}

impl BatteryCellSpec {
    /// Build a validated battery-cell spec.
    ///
    /// `coulombic_efficiency` of `None` resolves to the ideal `1.0`
    /// before storage.
    pub fn new(
        voc_points: Vec<(f64, f64)>,
        r_int_ohm: f64,
        capacity_ah: f64,
        coulombic_efficiency: Option<f64>,
    ) -> LeibnizResult<Self> {
        let spec = Self {
            voc_points,
            r_int_ohm,
            capacity_ah,
            coulombic_efficiency: coulombic_efficiency.unwrap_or(1.0),
        };
        spec.validate()?;
        Ok(spec)
    }

    /// Validate the cell spec.
    ///
    /// The voc-curve rules go through [`validate_voc_soc_points`] (the
    /// single home shared with the P1 `VocSocTable`); the scalars reuse
    /// the P1 model windows with the SAME frozen labels: `r_int_ohm`
    /// finite NON-negative (`0.0` legal — the lossless round-trip
    /// oracle needs it), `capacity_ah` finite strictly positive, the
    /// coulombic efficiency a fraction in (0, 1].
    ///
    /// NOTE: the depth-of-discharge floor is NOT re-modeled here — it
    /// stays single-homed on `BatterySpec` (`floor_wh` and its
    /// `soc_floor` twin in `mission/power/mod.rs`).
    pub fn validate(&self) -> LeibnizResult<()> {
        validate_voc_soc_points(&self.voc_points)?;
        validate_finite_non_negative(self.r_int_ohm, "battery cell r_int_ohm")?;
        validate_finite_positive(self.capacity_ah, "battery cell capacity_ah")?;
        validate_fraction_in_unit_interval(
            self.coulombic_efficiency,
            "battery cell coulombic_efficiency",
        )?;
        Ok(())
    }

    /// Open-circuit-voltage curve as `(soc, voc_v)` points, SoC in
    /// [0, 1] over FULL capacity (frozen convention 2), voltage V.
    pub fn voc_points(&self) -> &[(f64, f64)] {
        &self.voc_points
    }

    /// Internal resistance, ohm.
    pub fn r_int_ohm(&self) -> f64 {
        self.r_int_ohm
    }

    /// Cell capacity, Ah.
    pub fn capacity_ah(&self) -> f64 {
        self.capacity_ah
    }

    /// Coulombic efficiency, dimensionless fraction (`1.0` = ideal).
    pub fn coulombic_efficiency(&self) -> f64 {
        self.coulombic_efficiency
    }
}

/// Battery pack topology: cells in series, series strings in parallel.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BatteryPackSpec {
    series: u32,
    parallel: u32,
}

impl BatteryPackSpec {
    /// Build a validated battery-pack spec.
    pub fn new(series: u32, parallel: u32) -> LeibnizResult<Self> {
        let spec = Self { series, parallel };
        spec.validate()?;
        Ok(spec)
    }

    /// Validate the pack spec — both counts positive, via
    /// [`validate_battery_pack_counts`] (the single home shared with
    /// the P1 `BatteryPackModel`).
    pub fn validate(&self) -> LeibnizResult<()> {
        validate_battery_pack_counts(self.series, self.parallel)
    }

    /// Cells in series.
    pub fn series(&self) -> u32 {
        self.series
    }

    /// Series strings in parallel.
    pub fn parallel(&self) -> u32 {
        self.parallel
    }
}
