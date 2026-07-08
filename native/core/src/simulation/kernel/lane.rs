//! Executable spacecraft lane.

use super::{
    component::{
        ComponentContract, SimulationComponent, SimulationPhase, SimulationTick,
        SimulationTickContext,
    },
    state::{ObjectStateStore, SimulationStateSnapshot},
    unit_of_work::StateUnitOfWork,
};
use crate::{
    runtime::errors::{LeibnizError, LeibnizResult},
    simulation::{SimulatedObjectId, SpacecraftRun},
};

/// One independently schedulable spacecraft execution lane.
pub struct SpacecraftLane {
    pub(in crate::simulation::kernel) index: usize,
    pub(in crate::simulation::kernel) id: SimulatedObjectId,
    pub(in crate::simulation::kernel) components: Vec<Box<dyn SimulationComponent>>,
    pub(in crate::simulation::kernel) state: ObjectStateStore,
}

impl SpacecraftLane {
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
                    "simulation kernel: phase snapshot was missing local object '{}'",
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
