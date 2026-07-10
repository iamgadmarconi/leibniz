//! Canonical simulation time grid.

use std::sync::Arc;

use crate::{
    dynamics::propagation::PropagationOptions,
    runtime::errors::{LeibnizError, LeibnizResult},
    simulation::{ComponentClockRequirement, SimulatedSpacecraft},
};

/// Canonical observable time grid for one simulation run.
///
/// Component interior sub-cadences are NOT recorded here: each contract's
/// [`ComponentContract::sub_cadence`](crate::simulation::kernel::ComponentContract::sub_cadence)
/// declaration is folded directly (LCM across a lane's components) into the
/// lane dynamics interval `t_eval` by the compiler using the shared
/// [`fold_sub_cadence_multiplicities`](crate::simulation::budget::fold_sub_cadence_multiplicities)
/// budget helper.
#[derive(Debug, Clone)]
pub(crate) struct ClockPlan {
    pub(in crate::simulation::kernel) samples_s: Arc<[f64]>,
    pub(in crate::simulation::kernel) control_dt_s: Option<f64>,
    pub(in crate::simulation::kernel) control_tick_count: usize,
}

impl ClockPlan {
    /// Single-sourced endpoint/staleness tolerance for all clock-grid comparisons.
    pub(crate) const ENDPOINT_TOL_S: f64 = ComponentClockRequirement::ENDPOINT_TOLERANCE_S;

    /// Build a clock from propagation output samples plus every tick-driven
    /// component declared by the modeled spacecraft.
    pub fn from_options_and_spacecraft(
        options: &PropagationOptions,
        spacecraft: &[SimulatedSpacecraft],
    ) -> LeibnizResult<Self> {
        crate::dynamics::propagation::validate_t_eval(&options.t_eval)?;
        let samples_s = options.shared_t_eval();
        let mut control_grid: Option<ComponentClockRequirement> = None;
        for object in spacecraft {
            for component in object.components() {
                if let Some(requirement) = component.clock_requirement(samples_s[0]) {
                    record_component_clock(
                        &mut control_grid,
                        component.id(),
                        requirement,
                        &samples_s,
                    )?;
                }
            }
        }
        let (control_dt_s, control_tick_count) = match control_grid {
            Some(grid) => {
                validate_output_samples_on_control_grid(&samples_s, grid)?;
                (Some(grid.dt_s()), grid.tick_count())
            }
            None => (None, 0),
        };
        Ok(Self {
            samples_s,
            control_dt_s,
            control_tick_count,
        })
    }

    /// Shared output/sample grid in seconds.
    pub fn samples_s(&self) -> &[f64] {
        &self.samples_s
    }

    /// Share the canonical grid with compiled lanes and the completed run.
    pub(crate) fn shared_samples_s(&self) -> Arc<[f64]> {
        Arc::clone(&self.samples_s)
    }

    /// First sample time in seconds.
    pub fn t_start_s(&self) -> f64 {
        self.samples_s[0]
    }

    /// Last sample time in seconds.
    pub fn t_end_s(&self) -> f64 {
        self.samples_s[self.samples_s.len() - 1]
    }

    /// Number of intervals between output samples.
    pub fn interval_count(&self) -> usize {
        self.samples_s.len().saturating_sub(1)
    }

    /// Shared control tick count for executable components.
    pub fn control_tick_count(&self) -> usize {
        self.control_tick_count
    }

    /// Shared control tick length, when a control-grid component exists.
    pub fn control_dt_s(&self) -> Option<f64> {
        self.control_dt_s
    }

    /// Number of kernel ticks used to drive lane components.
    pub fn execution_tick_count(&self) -> usize {
        match self.control_dt_s {
            Some(_) => self.control_tick_count,
            None => self.interval_count(),
        }
    }

    /// Kernel tick start time in seconds.
    pub fn tick_time_s(&self, index: usize) -> LeibnizResult<f64> {
        if index >= self.execution_tick_count() {
            return Err(LeibnizError::validation(format!(
                "simulation clock tick index {index} is out of range for {} execution ticks",
                self.execution_tick_count()
            )));
        }
        Ok(match self.control_dt_s {
            Some(dt_s) => self.t_start_s() + index as f64 * dt_s,
            None => self.samples_s[index],
        })
    }

    pub(crate) fn require_component_grid(
        &self,
        component: &str,
        requirement: ComponentClockRequirement,
    ) -> LeibnizResult<()> {
        let Some(clock_dt_s) = self.control_dt_s else {
            return Err(LeibnizError::validation(format!(
                "{component} component cannot attach to a simulation clock without a control grid",
            )));
        };
        let t_start_s = requirement.t_start_s();
        let control_dt_s = requirement.dt_s();
        let tick_count = requirement.tick_count();
        let t_final_s = requirement.t_final_s();
        if (t_start_s - self.t_start_s()).abs() <= ClockPlan::ENDPOINT_TOL_S
            && (t_final_s - self.t_end_s()).abs() <= ClockPlan::ENDPOINT_TOL_S
            && (control_dt_s - clock_dt_s).abs() <= ClockPlan::ENDPOINT_TOL_S
            && tick_count == self.control_tick_count
        {
            return Ok(());
        }

        Err(LeibnizError::validation(format!(
            "{component} component grid [start={t_start_s}, dt={control_dt_s}, ticks={tick_count}, end={t_final_s}] must match simulation control grid [start={}, dt={}, ticks={}, end={}]",
            self.t_start_s(),
            clock_dt_s,
            self.control_tick_count,
            self.t_end_s()
        )))
    }
}

fn record_component_clock(
    clock: &mut Option<ComponentClockRequirement>,
    component: &str,
    requirement: ComponentClockRequirement,
    samples_s: &[f64],
) -> LeibnizResult<()> {
    let output_start_s = samples_s[0];
    let output_end_s = samples_s[samples_s.len() - 1];
    if (requirement.t_start_s() - output_start_s).abs() > ClockPlan::ENDPOINT_TOL_S {
        return Err(LeibnizError::validation(format!(
            "{component} component start {} s must match simulation clock start {output_start_s} s",
            requirement.t_start_s(),
        )));
    }
    let candidate = ComponentClockRequirement::resolve_for_span(
        output_start_s,
        output_end_s,
        requirement.dt_s(),
        requirement.tick_count(),
    )?;
    match clock {
        Some(existing)
            if (existing.t_start_s() - candidate.t_start_s()).abs() > ClockPlan::ENDPOINT_TOL_S
                || (existing.dt_s() - candidate.dt_s()).abs() > ClockPlan::ENDPOINT_TOL_S
                || existing.tick_count() != candidate.tick_count() =>
        {
            Err(LeibnizError::validation(format!(
                "{component} component grid [start={}, dt={}, ticks={}] must match simulation control grid [start={}, dt={}, ticks={}]",
                candidate.t_start_s(),
                candidate.dt_s(),
                candidate.tick_count(),
                existing.t_start_s(),
                existing.dt_s(),
                existing.tick_count()
            )))
        }
        Some(_) => Ok(()),
        None => {
            *clock = Some(candidate);
            Ok(())
        }
    }
}

fn validate_output_samples_on_control_grid(
    samples_s: &[f64],
    control: ComponentClockRequirement,
) -> LeibnizResult<()> {
    for &sample_s in samples_s {
        let tick = (sample_s - control.t_start_s()) / control.dt_s();
        let nearest = tick.round();
        // The tick-unit error is converted back to SECONDS so the tolerance
        // is the same ENDPOINT_TOL_S applied by `record_component_clock` and
        // `require_component_grid`, independent of the grid dt.
        if nearest < 0.0
            || nearest > control.tick_count() as f64
            || (tick - nearest).abs() * control.dt_s() > ClockPlan::ENDPOINT_TOL_S
        {
            return Err(LeibnizError::validation(format!(
                "simulation output sample {sample_s} s must land on the shared control grid dt={} s",
                control.dt_s()
            )));
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    // --- Output-sample-on-control-grid gate ----------------------------------

    #[test]
    fn output_sample_within_tolerance_seconds_is_accepted() {
        // dt = 0.1 s: with the old tick-unit comparison the effective
        // tolerance was ENDPOINT_TOL_S * dt = 1e-10 s, so a 5e-10 s offset
        // was wrongly rejected. The gate compares in SECONDS.
        let control = ComponentClockRequirement::new(0.0, 0.1, 4);
        let samples = [0.0, 0.2 + 5.0e-10, 0.4];
        validate_output_samples_on_control_grid(&samples, control)
            .expect("a 5e-10 s offset is within the 1e-9 s endpoint tolerance");
    }

    #[test]
    fn output_sample_off_the_control_grid_is_rejected() {
        let control = ComponentClockRequirement::new(0.0, 0.1, 4);
        let samples = [0.0, 0.25, 0.4];
        let err = validate_output_samples_on_control_grid(&samples, control)
            .expect_err("a sample 0.05 s off the grid must be rejected");
        let msg = err.to_string();
        assert!(
            msg.contains("must land on the shared control grid"),
            "unexpected error: {msg}"
        );
        assert!(msg.contains("0.25"), "error should name the sample: {msg}");
    }

    #[test]
    fn output_sample_beyond_the_grid_end_is_rejected() {
        let control = ComponentClockRequirement::new(0.0, 0.1, 4);
        let err = validate_output_samples_on_control_grid(&[0.0, 0.5], control)
            .expect_err("a sample past the final control tick must be rejected");
        assert!(
            err.to_string()
                .contains("must land on the shared control grid"),
            "unexpected error: {err}"
        );
    }

    // --- Shared component-clock input resolution ------------------------------

    #[test]
    fn explicit_tick_count_matching_physical_span_is_accepted() {
        let requirement = ComponentClockRequirement::resolve_for_span(4.0, 10.0, 2.0, 3)
            .expect("three two-second ticks should cover the physical span");

        assert_eq!(requirement, ComponentClockRequirement::new(4.0, 2.0, 3));
    }

    #[test]
    fn explicit_tick_count_conflicting_with_span_is_rejected() {
        let error = ComponentClockRequirement::resolve_for_span(0.0, 6.0, 2.0, 4)
            .expect_err("four ticks conflict with a three-tick span");

        assert_eq!(
            error.to_string(),
            "validation: component tick_count 4 must match simulation clock span [0, 6] s at control_dt_s 2 s; expected 3",
        );
    }

    #[test]
    fn non_integral_physical_span_is_rejected() {
        let error = ComponentClockRequirement::resolve_for_span(0.0, 5.0, 2.0, 2)
            .expect_err("a partial control tick must not be rounded away");

        assert!(error.to_string().contains("integer multiple"));
    }

    #[test]
    fn component_span_longer_than_the_run_is_rejected() {
        // Run spans [0, 60] s; the component grid spans [0, 120] s. The span
        // mismatch is a validation error naming both spans, never a
        // degenerate/truncated grid.
        let samples = [0.0, 60.0];
        let mut clock = None;
        let err = record_component_clock(
            &mut clock,
            "ADCS",
            ComponentClockRequirement::new(0.0, 1.0, 120),
            &samples,
        )
        .expect_err("a component span longer than the run must be rejected");
        let msg = err.to_string();
        assert!(
            msg.contains("component tick_count 120 must match simulation clock span [0, 60] s"),
            "unexpected error: {msg}"
        );
        assert!(clock.is_none(), "the mismatched grid must not be recorded");
    }
}
