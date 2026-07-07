//! Simulation clock and executable spacecraft lane.

use std::sync::Arc;

use super::{
    component::{
        ComponentContract, SimulationComponent, SimulationPhase, SimulationTick,
        SimulationTickContext,
    },
    state::{ObjectStateStore, SimulationStateSnapshot},
    unit_of_work::StateUnitOfWork,
};
use crate::{
    dynamics::propagation::PropagationOptions,
    runtime::errors::{LeibnizError, LeibnizResult},
    simulation::{
        ComponentClockRequirement, SimulatedObjectId, SimulatedSpacecraft, SpacecraftRun,
    },
};

pub(crate) const CLOCK_ENDPOINT_TOL_S: f64 = 1.0e-9;

/// Canonical observable time grid for one simulation run.
#[derive(Debug, Clone)]
pub struct SimulationClock {
    pub(in crate::simulation::kernel) samples_s: Arc<[f64]>,
    pub(in crate::simulation::kernel) control_dt_s: Option<f64>,
    pub(in crate::simulation::kernel) control_tick_count: usize,
}

impl SimulationClock {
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
        if (t_start_s - self.t_start_s()).abs() <= CLOCK_ENDPOINT_TOL_S
            && (t_final_s - self.t_end_s()).abs() <= CLOCK_ENDPOINT_TOL_S
            && (control_dt_s - clock_dt_s).abs() <= CLOCK_ENDPOINT_TOL_S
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
    let t_start_s = requirement.t_start_s();
    let t_final_s = requirement.t_final_s();
    let output_start_s = samples_s[0];
    let output_end_s = samples_s[samples_s.len() - 1];
    if (t_start_s - output_start_s).abs() > CLOCK_ENDPOINT_TOL_S
        || (t_final_s - output_end_s).abs() > CLOCK_ENDPOINT_TOL_S
    {
        return Err(LeibnizError::validation(format!(
            "{component} component span [{t_start_s}, {t_final_s}] s must match simulation clock span [{output_start_s}, {output_end_s}] s",
        )));
    }

    let candidate = requirement;
    match clock {
        Some(existing)
            if (existing.t_start_s() - candidate.t_start_s()).abs() > CLOCK_ENDPOINT_TOL_S
                || (existing.dt_s() - candidate.dt_s()).abs() > CLOCK_ENDPOINT_TOL_S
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
            || (tick - nearest).abs() > CLOCK_ENDPOINT_TOL_S
        {
            return Err(LeibnizError::validation(format!(
                "simulation output sample {sample_s} s must land on the shared control grid dt={} s",
                control.dt_s()
            )));
        }
    }
    Ok(())
}

/// One independently schedulable spacecraft execution lane.
pub struct SpacecraftLane {
    pub(in crate::simulation::kernel) index: usize,
    pub(in crate::simulation::kernel) id: SimulatedObjectId,
    pub(in crate::simulation::kernel) clock: SimulationClock,
    pub(in crate::simulation::kernel) components: Vec<Box<dyn SimulationComponent>>,
    pub(in crate::simulation::kernel) state: ObjectStateStore,
}

impl SpacecraftLane {
    pub(in crate::simulation::kernel) fn simulation_tick(
        &self,
        index: usize,
    ) -> LeibnizResult<SimulationTick> {
        Ok(SimulationTick {
            index,
            time_s: self.clock.tick_time_s(index)?,
        })
    }

    pub(in crate::simulation::kernel) fn component_phases(
        &self,
    ) -> impl Iterator<Item = SimulationPhase> + '_ {
        self.components
            .iter()
            .map(|component| component.contract().phase())
    }

    pub(in crate::simulation::kernel) fn component_contracts(
        &self,
    ) -> impl Iterator<Item = &ComponentContract> {
        self.components.iter().map(|component| component.contract())
    }

    pub(in crate::simulation::kernel) fn run_phase(
        &mut self,
        tick: SimulationTick,
        phase: SimulationPhase,
        simulation_state: &SimulationStateSnapshot,
    ) -> LeibnizResult<()> {
        let local_state = simulation_state
            .object_state(self.id.as_str())
            .ok_or_else(|| {
                LeibnizError::runtime(format!(
                    "simulation engine: phase snapshot was missing local object '{}'",
                    self.id.as_str()
                ))
            })?;
        for component in &mut self.components {
            if component.contract().phase() != phase {
                continue;
            }
            let mut writes = StateUnitOfWork::new();
            let context = SimulationTickContext::new(tick, local_state, simulation_state);
            component.tick(context, &mut writes)?;
            writes.commit_from_component(&mut self.state, component.contract(), Some(tick))?;
        }
        Ok(())
    }

    pub(in crate::simulation::kernel) fn finalize_components(&mut self) -> LeibnizResult<()> {
        for component in &mut self.components {
            let mut writes = StateUnitOfWork::new();
            component.finalize(&self.state, &mut writes)?;
            writes.commit_from_component(&mut self.state, component.contract(), None)?;
        }
        Ok(())
    }

    pub(in crate::simulation::kernel) fn into_output(self) -> LaneOutput {
        LaneOutput {
            index: self.index,
            run: SpacecraftRun {
                id: self.id,
                state: self.state,
            },
        }
    }
}

pub(in crate::simulation::kernel) struct LaneOutput {
    pub(in crate::simulation::kernel) index: usize,
    pub(in crate::simulation::kernel) run: SpacecraftRun,
}
