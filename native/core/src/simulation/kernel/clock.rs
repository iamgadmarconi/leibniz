//! Canonical simulation time grid.

use std::{collections::BTreeMap, num::NonZeroU32, sync::Arc};

use crate::{
    dynamics::propagation::PropagationOptions,
    runtime::errors::{LeibnizError, LeibnizResult},
    simulation::{ComponentClockRequirement, SimulatedSpacecraft},
};

/// Canonical observable time grid for one simulation run.
#[derive(Debug, Clone)]
pub struct ClockPlan {
    pub(in crate::simulation::kernel) samples_s: Arc<[f64]>,
    pub(in crate::simulation::kernel) control_dt_s: Option<f64>,
    pub(in crate::simulation::kernel) control_tick_count: usize,
    /// Declared interior sub-cadences keyed by (object id, component id).
    ///
    /// Recorded from each lane contract's
    /// [`ComponentContract::sub_cadence`](crate::simulation::kernel::ComponentContract::sub_cadence);
    /// the compiler folds the declarations (LCM across a lane's components)
    /// into the lane dynamics interval `t_eval` so dense trajectory intervals
    /// carry every declared interior sample point.
    pub(in crate::simulation::kernel) sub_cadences: BTreeMap<(String, String), NonZeroU32>,
}

impl ClockPlan {
    /// Single-sourced endpoint/staleness tolerance for all clock-grid comparisons.
    pub(crate) const ENDPOINT_TOL_S: f64 = 1.0e-9;

    /// Build a clock from the validated shared propagation options.
    pub fn from_options(options: &PropagationOptions) -> LeibnizResult<Self> {
        Self::from_options_and_spacecraft(options, &[])
    }

    /// Build a clock from propagation output samples plus every tick-driven
    /// component declared by the modeled spacecraft.
    pub fn from_options_and_spacecraft(
        options: &PropagationOptions,
        spacecraft: &[SimulatedSpacecraft],
    ) -> LeibnizResult<Self> {
        crate::dynamics::propagation::validate_t_eval(&options.t_eval)?;
        let samples_s: Arc<[f64]> = Arc::from(options.t_eval.clone().into_boxed_slice());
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
            sub_cadences: BTreeMap::new(),
        })
    }

    /// Shared output/sample grid in seconds.
    pub fn samples_s(&self) -> &[f64] {
        &self.samples_s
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

    /// Record a component's declared interior sub-cadence on the plan.
    ///
    /// The compiler calls this for every lane contract whose
    /// [`ComponentContract::sub_cadence`](crate::simulation::kernel::ComponentContract::sub_cadence)
    /// is `Some`. A sub-cadence subdivides a control tick, so declaring on a
    /// plan with no control grid is a validation error, as is a duplicate
    /// declaration for the same `(object_id, component_id)`. Execution
    /// consumes the declarations through the lane dynamics interval `t_eval`.
    pub(in crate::simulation::kernel) fn declare_sub_cadence(
        &mut self,
        object_id: &str,
        component_id: &str,
        samples_per_tick: NonZeroU32,
    ) -> LeibnizResult<()> {
        if self.control_dt_s.is_none() {
            return Err(LeibnizError::validation(format!(
                "component '{component_id}' on object '{object_id}' cannot declare a sub-cadence on a simulation clock without a control grid",
            )));
        }
        let key = (object_id.to_string(), component_id.to_string());
        if self.sub_cadences.contains_key(&key) {
            return Err(LeibnizError::validation(format!(
                "component '{component_id}' on object '{object_id}' declared a sub-cadence more than once",
            )));
        }
        self.sub_cadences.insert(key, samples_per_tick);
        Ok(())
    }

    /// Declared interior sub-cadence for a component, when one was recorded.
    pub fn declared_sub_cadence(&self, object_id: &str, component_id: &str) -> Option<NonZeroU32> {
        self.sub_cadences
            .get(&(object_id.to_string(), component_id.to_string()))
            .copied()
    }

    /// Iterate every declared sub-cadence as `((object_id, component_id), samples_per_tick)`.
    pub fn declared_sub_cadences(&self) -> impl Iterator<Item = (&(String, String), NonZeroU32)> {
        self.sub_cadences.iter().map(|(key, value)| (key, *value))
    }
}

fn record_component_clock(
    clock: &mut Option<ComponentClockRequirement>,
    component: &str,
    requirement: ComponentClockRequirement,
    samples_s: &[f64],
) -> LeibnizResult<()> {
    let t_start_s = requirement.t_start_s();
    let t_final_s = requirement.t_final_s();
    let output_start_s = samples_s[0];
    let output_end_s = samples_s[samples_s.len() - 1];
    if (t_start_s - output_start_s).abs() > ClockPlan::ENDPOINT_TOL_S
        || (t_final_s - output_end_s).abs() > ClockPlan::ENDPOINT_TOL_S
    {
        return Err(LeibnizError::validation(format!(
            "{component} component span [{t_start_s}, {t_final_s}] s must match simulation clock span [{output_start_s}, {output_end_s}] s",
        )));
    }

    let candidate = requirement;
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
        if nearest < 0.0
            || nearest > control.tick_count() as f64
            || (tick - nearest).abs() > ClockPlan::ENDPOINT_TOL_S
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

    fn nz(value: u32) -> NonZeroU32 {
        NonZeroU32::new(value).unwrap()
    }

    fn plan_with_control_grid() -> ClockPlan {
        ClockPlan {
            samples_s: Arc::from(vec![0.0, 1.0, 2.0].into_boxed_slice()),
            control_dt_s: Some(1.0),
            control_tick_count: 2,
            sub_cadences: BTreeMap::new(),
        }
    }

    fn plan_without_control_grid() -> ClockPlan {
        ClockPlan {
            samples_s: Arc::from(vec![0.0, 1.0, 2.0].into_boxed_slice()),
            control_dt_s: None,
            control_tick_count: 0,
            sub_cadences: BTreeMap::new(),
        }
    }

    #[test]
    fn declare_and_read_roundtrip() {
        let mut plan = plan_with_control_grid();
        plan.declare_sub_cadence("sat", "adcs", nz(4)).unwrap();
        assert_eq!(plan.declared_sub_cadence("sat", "adcs"), Some(nz(4)));
        assert_eq!(plan.declared_sub_cadence("sat", "rpo"), None);
        assert_eq!(plan.declared_sub_cadence("other", "adcs"), None);
        let all: Vec<_> = plan.declared_sub_cadences().collect();
        assert_eq!(all.len(), 1);
        assert_eq!(all[0].0, &("sat".to_string(), "adcs".to_string()));
        assert_eq!(all[0].1, nz(4));
    }

    #[test]
    fn duplicate_declaration_is_rejected() {
        let mut plan = plan_with_control_grid();
        plan.declare_sub_cadence("sat", "adcs", nz(4)).unwrap();
        let err = plan.declare_sub_cadence("sat", "adcs", nz(8)).unwrap_err();
        assert!(err.to_string().contains("more than once"));
        // The original declaration is untouched.
        assert_eq!(plan.declared_sub_cadence("sat", "adcs"), Some(nz(4)));
    }

    #[test]
    fn declaration_without_control_grid_is_rejected() {
        let mut plan = plan_without_control_grid();
        let err = plan.declare_sub_cadence("sat", "adcs", nz(4)).unwrap_err();
        assert!(err.to_string().contains("without a control grid"));
        assert_eq!(plan.declared_sub_cadence("sat", "adcs"), None);
    }

    #[test]
    fn plan_clone_preserves_declarations() {
        let mut plan = plan_with_control_grid();
        plan.declare_sub_cadence("sat", "adcs", nz(4)).unwrap();
        let cloned = plan.clone();
        assert_eq!(cloned.declared_sub_cadence("sat", "adcs"), Some(nz(4)));
    }
}
