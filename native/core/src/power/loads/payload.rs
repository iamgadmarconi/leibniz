//! P5 payload duty-cycle load source: a named payload draw (W) applied
//! over half-open duty windows.
//!
//! The payload power value comes from the mission `PayloadSpec` single
//! home (`crate::mission::spacecraft`, optional `power_w`), never
//! re-derived. Layering: `power/` never imports `comms/` or
//! `dynamics/`.
//!
//! Units: power W, time TDB `et` seconds past J2000. Intervals follow
//! the frozen half-open start-inclusive end-exclusive convention.
//! Fully deterministic — no RNG, bit-identical replay.

use super::interval::{MarchGrid, TimeInterval, interval_flags, validate_disjoint_sorted};
use crate::{
    analysis::LeibnizResult,
    mission::{
        attitude::{validate_finite_non_negative, validate_name},
        spacecraft::PayloadSpec,
    },
};

/// Payload duty-cycle load source: payload name, active draw in W, and
/// the half-open duty windows.
#[derive(Debug, Clone, PartialEq)]
pub struct PayloadDutySource {
    name: String,
    power_w: f64,
    windows: Vec<TimeInterval>,
}

impl PayloadDutySource {
    /// Builds a validated payload duty source: non-empty name, finite
    /// non-negative `power_w` (W, exactly `0.0` accepted — a zero-watt
    /// payload contributes a zero channel), disjoint sorted `windows`.
    pub fn new(
        name: impl Into<String>,
        power_w: f64,
        windows: Vec<TimeInterval>,
    ) -> LeibnizResult<Self> {
        let name = name.into();
        validate_name(&name, "payload duty source")?;
        validate_finite_non_negative(power_w, "payload power_w")?;
        validate_disjoint_sorted(&windows, "payload duty windows")?;
        Ok(Self {
            name,
            power_w,
            windows,
        })
    }

    /// Builds the source from a mission `PayloadSpec`; returns
    /// `Ok(None)` when the payload declares no `power_w`.
    ///
    /// PARAMS-PRESENT rule (frozen P5 convention): a load source
    /// contributes only when its electrical parameter is present —
    /// `PayloadSpec::power_w` is `Option`, and `None` means the payload
    /// draws no modeled power, so no channel is emitted at all (rather
    /// than a zero channel). When `Some`, this delegates to
    /// [`Self::new`] with the payload's name.
    pub fn from_payload(
        payload: &PayloadSpec,
        windows: Vec<TimeInterval>,
    ) -> LeibnizResult<Option<Self>> {
        match payload.power_w() {
            None => Ok(None),
            Some(power_w) => Self::new(payload.name(), power_w, windows).map(Some),
        }
    }

    pub fn name(&self) -> &str {
        &self.name
    }

    /// Active payload draw in W.
    pub fn power_w(&self) -> f64 {
        self.power_w
    }

    /// Half-open duty windows, TDB et seconds past J2000.
    pub fn windows(&self) -> &[TimeInterval] {
        &self.windows
    }

    /// Evaluates the per-sample payload load (W) on `grid` (ZOH,
    /// decisions at step START, half-open windows).
    pub fn evaluate(&self, grid: &MarchGrid) -> LeibnizResult<Vec<f64>> {
        let flags = interval_flags(grid, &self.windows);
        Ok(flags
            .iter()
            .map(|&active| if active { self.power_w } else { 0.0 })
            .collect())
    }
}
