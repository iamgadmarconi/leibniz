//! P5 mode-schedule load source: a named per-mode power table (W) plus
//! a schedule of half-open mode windows.
//!
//! Units: power W, time TDB `et` seconds past J2000. Intervals follow
//! the frozen half-open start-inclusive end-exclusive convention.
//! Layering: `power/` never imports `comms/` or `dynamics/`. Fully
//! deterministic — no RNG, bit-identical replay.

use super::interval::{MarchGrid, TimeInterval, quantize_interval, validate_disjoint_sorted};
use crate::{
    analysis::{LeibnizError, LeibnizResult},
    mission::{attitude::validate_name, power::require_non_negative_finite},
};

/// One scheduled mode occupancy: mode name plus its half-open window.
#[derive(Debug, Clone, PartialEq)]
pub struct ModeWindow {
    mode: String,
    interval: TimeInterval,
}

impl ModeWindow {
    /// Builds a mode window, validating the mode name (non-empty).
    pub fn new(mode: impl Into<String>, interval: TimeInterval) -> LeibnizResult<Self> {
        let mode = mode.into();
        validate_name(&mode, "mode window mode")?;
        Ok(Self { mode, interval })
    }

    pub fn mode(&self) -> &str {
        &self.mode
    }

    pub fn interval(&self) -> &TimeInterval {
        &self.interval
    }
}

/// Mode-schedule load source: `(mode name, load W)` table plus the
/// scheduled windows referencing those names.
#[derive(Debug, Clone, PartialEq)]
pub struct ModeScheduleSpec {
    modes: Vec<(String, f64)>,
    schedule: Vec<ModeWindow>,
}

impl ModeScheduleSpec {
    pub fn new(modes: Vec<(String, f64)>, schedule: Vec<ModeWindow>) -> LeibnizResult<Self> {
        let spec = Self { modes, schedule };
        spec.validate()?;
        Ok(spec)
    }

    /// Validates the spec: at least one mode; unique non-empty mode
    /// names; finite non-negative wattages; every scheduled window's
    /// mode present in the mode table; and the schedule's intervals
    /// sorted and non-overlapping (an overlapping mode schedule is a
    /// validation error — touching windows are legal because ends are
    /// exclusive).
    pub fn validate(&self) -> LeibnizResult<()> {
        if self.modes.is_empty() {
            return Err(LeibnizError::validation(
                "mode schedule modes must be non-empty",
            ));
        }
        let mut seen: Vec<&str> = Vec::new();
        for (name, load_w) in &self.modes {
            validate_name(name, "mode")?;
            if seen.contains(&name.as_str()) {
                return Err(LeibnizError::validation(format!(
                    "duplicate mode name '{name}'"
                )));
            }
            seen.push(name);
            require_non_negative_finite(*load_w, &format!("mode '{name}' load_w"))?;
        }
        for window in &self.schedule {
            if !self.modes.iter().any(|(name, _)| name == window.mode()) {
                return Err(LeibnizError::validation(format!(
                    "mode schedule window references unknown mode '{}'",
                    window.mode()
                )));
            }
        }
        let intervals: Vec<TimeInterval> = self
            .schedule
            .iter()
            .map(|window| *window.interval())
            .collect();
        validate_disjoint_sorted(&intervals, "mode schedule windows")?;
        Ok(())
    }

    /// Per-mode power table, `(mode name, load W)` pairs.
    pub fn modes(&self) -> &[(String, f64)] {
        &self.modes
    }

    /// Scheduled mode windows.
    pub fn schedule(&self) -> &[ModeWindow] {
        &self.schedule
    }

    /// Evaluates the per-sample mode load (W) on `grid`.
    ///
    /// The mode timeline is piecewise-constant ZOH on the grid with the
    /// frozen start-inclusive end-exclusive quantization
    /// ([`quantize_interval`]): starting from zeros, each window writes
    /// its mode's wattage into the covered samples. Windows are
    /// validated disjoint so write order cannot matter, but they are
    /// iterated in schedule order anyway for determinism. Samples
    /// covered by no window are `0.0` W.
    pub fn evaluate(&self, grid: &MarchGrid) -> LeibnizResult<Vec<f64>> {
        let mut series = vec![0.0_f64; grid.sample_count()];
        for window in &self.schedule {
            let load_w = self
                .modes
                .iter()
                .find(|(name, _)| name == window.mode())
                .map(|(_, load_w)| *load_w)
                .ok_or_else(|| {
                    LeibnizError::validation(format!(
                        "mode schedule window references unknown mode '{}'",
                        window.mode()
                    ))
                })?;
            if let Some((first, end_exclusive)) = quantize_interval(grid, window.interval()) {
                for value in &mut series[first..end_exclusive] {
                    *value = load_w;
                }
            }
        }
        Ok(series)
    }
}
