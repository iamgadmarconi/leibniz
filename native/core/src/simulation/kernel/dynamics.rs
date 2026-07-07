//! Shared object-state truth-source plumbing for simulation components.

use super::{
    component::{ComponentContract, SimulationTickContext, StateChannel},
    lane::CLOCK_ENDPOINT_TOL_S,
    state::{ObjectStateSample, ObjectStateSnapshot, ObjectStateStore},
    unit_of_work::StateUnitOfWork,
};
use crate::{
    adcs::simulation::AocsLaneRuntime,
    dynamics::rpo::simulation::RpoLaneRuntime,
    mission::spacecraft::{SpacecraftState, TimeTag},
    runtime::errors::{LeibnizError, LeibnizResult},
};

pub(crate) trait ObjectStateRead {
    fn latest_object_state_sample(&self) -> Option<&ObjectStateSample>;
}

impl ObjectStateRead for ObjectStateStore {
    fn latest_object_state_sample(&self) -> Option<&ObjectStateSample> {
        ObjectStateStore::latest_object_state_sample(self)
    }
}

impl ObjectStateRead for ObjectStateSnapshot {
    fn latest_object_state_sample(&self) -> Option<&ObjectStateSample> {
        ObjectStateSnapshot::latest_object_state_sample(self)
    }
}

pub(crate) fn should_publish_object_state(state: &impl ObjectStateRead, time_s: f64) -> bool {
    state
        .latest_object_state_sample()
        .is_none_or(|sample| (sample.time_s - time_s).abs() > CLOCK_ENDPOINT_TOL_S)
}

fn component_object_state(
    template: &SpacecraftState,
    time_s: f64,
    state_flat: &[f64],
) -> LeibnizResult<SpacecraftState> {
    SpacecraftState::from_state_vector(
        time_tag_like(template.time(), time_s),
        template.frame().clone(),
        template.state_layout(),
        state_flat.to_vec(),
    )
}

fn time_tag_like(template: &TimeTag, value: f64) -> TimeTag {
    match template {
        TimeTag::EphemerisTime(_) => TimeTag::EphemerisTime(value),
        TimeTag::RelativeSeconds(_) => TimeTag::RelativeSeconds(value),
        TimeTag::Nondimensional(_) => TimeTag::Nondimensional(value),
    }
}

pub(crate) trait ObjectStateDrivenRuntime {
    type Output;

    fn advance_next_tick(&mut self) -> LeibnizResult<bool>;
    fn advance_next_tick_from_authoritative_state(
        &mut self,
        state: &[f64],
        time_s: f64,
    ) -> LeibnizResult<bool>;
    fn current_time_s(&self) -> f64;
    fn current_state_flat(&self) -> &[f64];
    fn next_tick_index(&self) -> usize;
    fn finish(self) -> LeibnizResult<Self::Output>;
    fn finish_from_authoritative_state(
        self,
        state: &[f64],
        time_s: f64,
    ) -> LeibnizResult<Self::Output>;
}

impl ObjectStateDrivenRuntime for AocsLaneRuntime {
    type Output = crate::adcs::AocsComponentRunResponse;

    fn advance_next_tick(&mut self) -> LeibnizResult<bool> {
        AocsLaneRuntime::advance_next_tick(self)
    }

    fn advance_next_tick_from_authoritative_state(
        &mut self,
        state: &[f64],
        time_s: f64,
    ) -> LeibnizResult<bool> {
        AocsLaneRuntime::advance_next_tick_from_authoritative_state(self, state, time_s)
    }

    fn current_time_s(&self) -> f64 {
        AocsLaneRuntime::current_time_s(self)
    }

    fn current_state_flat(&self) -> &[f64] {
        AocsLaneRuntime::current_state_flat(self)
    }

    fn next_tick_index(&self) -> usize {
        AocsLaneRuntime::next_tick_index(self)
    }

    fn finish(self) -> LeibnizResult<Self::Output> {
        AocsLaneRuntime::finish(self)
    }

    fn finish_from_authoritative_state(
        self,
        state: &[f64],
        time_s: f64,
    ) -> LeibnizResult<Self::Output> {
        AocsLaneRuntime::finish_from_authoritative_state(self, state, time_s)
    }
}

impl ObjectStateDrivenRuntime for RpoLaneRuntime {
    type Output = crate::dynamics::rpo::RpoComponentRunResponse;

    fn advance_next_tick(&mut self) -> LeibnizResult<bool> {
        RpoLaneRuntime::advance_next_tick(self)
    }

    fn advance_next_tick_from_authoritative_state(
        &mut self,
        state: &[f64],
        time_s: f64,
    ) -> LeibnizResult<bool> {
        RpoLaneRuntime::advance_next_tick_from_authoritative_state(self, state, time_s)
    }

    fn current_time_s(&self) -> f64 {
        RpoLaneRuntime::current_time_s(self)
    }

    fn current_state_flat(&self) -> &[f64] {
        RpoLaneRuntime::current_state_flat(self)
    }

    fn next_tick_index(&self) -> usize {
        RpoLaneRuntime::next_tick_index(self)
    }

    fn finish(self) -> LeibnizResult<Self::Output> {
        RpoLaneRuntime::finish(self)
    }

    fn finish_from_authoritative_state(
        self,
        state: &[f64],
        time_s: f64,
    ) -> LeibnizResult<Self::Output> {
        RpoLaneRuntime::finish_from_authoritative_state(self, state, time_s)
    }
}

pub(crate) struct RuntimeStateSample {
    pub(crate) sample_index: usize,
    pub(crate) time_s: f64,
    pub(crate) state_flat: Vec<f64>,
}

pub(crate) fn advance_object_state_driven_runtime<R>(
    runtime: &mut R,
    contract: &ComponentContract,
    component_label: &str,
    truth_source: ComponentTruthSource,
    state_template: &SpacecraftState,
    context: SimulationTickContext<'_>,
    writes: &mut StateUnitOfWork,
) -> LeibnizResult<Option<RuntimeStateSample>>
where
    R: ObjectStateDrivenRuntime,
{
    let tick = context.tick();
    let authoritative_state = match truth_source {
        ComponentTruthSource::InternalPropagation => None,
        ComponentTruthSource::ObjectState => {
            let sample = context.local_state().latest_object_state_sample().ok_or_else(|| {
                LeibnizError::runtime(format!(
                    "{component_label} component '{}' requires authoritative object state at tick {} (t={} s)",
                    contract.id(),
                    tick.index,
                    tick.time_s
                ))
            })?;
            if (sample.time_s - tick.time_s).abs() > CLOCK_ENDPOINT_TOL_S {
                return Err(LeibnizError::runtime(format!(
                    "{component_label} component '{}' authoritative object state is stale at tick {}: state time {} s, tick time {} s",
                    contract.id(),
                    tick.index,
                    sample.time_s,
                    tick.time_s
                )));
            }
            Some(sample.state.to_state_vector())
        }
    };

    let advanced = match authoritative_state.as_deref() {
        Some(state) => runtime.advance_next_tick_from_authoritative_state(state, tick.time_s)?,
        None => runtime.advance_next_tick()?,
    };
    if !advanced {
        return Ok(None);
    }

    if truth_source.publishes_object_state() {
        let object_state = component_object_state(
            state_template,
            runtime.current_time_s(),
            runtime.current_state_flat(),
        )?;
        writes.put_object_state_sample(
            runtime.next_tick_index(),
            runtime.current_time_s(),
            object_state,
        );
    }

    let sample = match authoritative_state {
        Some(state_flat) => RuntimeStateSample {
            sample_index: tick.index,
            time_s: tick.time_s,
            state_flat,
        },
        None => RuntimeStateSample {
            sample_index: runtime.next_tick_index(),
            time_s: runtime.current_time_s(),
            state_flat: runtime.current_state_flat().to_vec(),
        },
    };
    Ok(Some(sample))
}

pub(crate) fn finish_object_state_driven_runtime<R>(
    runtime: R,
    contract: &ComponentContract,
    component_label: &str,
    truth_source: ComponentTruthSource,
    state_template: &SpacecraftState,
    state: &ObjectStateStore,
    writes: &mut StateUnitOfWork,
) -> LeibnizResult<R::Output>
where
    R: ObjectStateDrivenRuntime,
{
    if truth_source.publishes_object_state()
        && should_publish_object_state(state, runtime.current_time_s())
    {
        let object_state = component_object_state(
            state_template,
            runtime.current_time_s(),
            runtime.current_state_flat(),
        )?;
        writes.put_object_state_sample(
            runtime.next_tick_index(),
            runtime.current_time_s(),
            object_state,
        );
    }

    match truth_source {
        ComponentTruthSource::InternalPropagation => runtime.finish(),
        ComponentTruthSource::ObjectState => {
            let sample = state.latest_object_state_sample().ok_or_else(|| {
                LeibnizError::runtime(format!(
                    "{component_label} component '{}' requires terminal authoritative object state during finalization",
                    contract.id()
                ))
            })?;
            runtime.finish_from_authoritative_state(&sample.state.to_state_vector(), sample.time_s)
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum ComponentTruthSource {
    InternalPropagation,
    ObjectState,
}

impl ComponentTruthSource {
    pub(crate) fn publishes_object_state(self) -> bool {
        matches!(self, Self::InternalPropagation)
    }
}

pub(crate) fn object_state_reads_for_truth_source(
    truth_source: ComponentTruthSource,
) -> Vec<StateChannel> {
    match truth_source {
        ComponentTruthSource::InternalPropagation => Vec::new(),
        ComponentTruthSource::ObjectState => vec![StateChannel::ObjectState],
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn object_state_reads_for_truth_source_matches_authoritative_state_source() {
        assert_eq!(
            object_state_reads_for_truth_source(ComponentTruthSource::InternalPropagation),
            Vec::<StateChannel>::new()
        );
        assert_eq!(
            object_state_reads_for_truth_source(ComponentTruthSource::ObjectState),
            vec![StateChannel::ObjectState]
        );
    }
}
