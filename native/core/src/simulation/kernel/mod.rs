//! Spacecraft-centered simulation kernel.
//!
//! The kernel owns time, scheduling, state mutation, lane parallelism, and
//! result assembly. Domain packages provide algorithms and component runtimes;
//! they do not own independent simulation entry points.

pub(crate) mod clock;
pub(crate) mod compile;
pub(crate) mod component;
pub(crate) mod environment;
pub(crate) mod lane;
pub(crate) mod scheduler;
pub(crate) mod snapshot;
pub(crate) mod state;
pub(crate) mod unit_of_work;

#[cfg(test)]
pub(crate) use clock::ClockPlan;
pub(crate) use component::{
    ComponentCadence, ComponentContract, ComponentKind, ComponentStateReader, ComponentTickOutcome,
    CrossObjectStateRead, SimulationComponent, SimulationPhase, SimulationTickContext,
    StateReadDependency,
};
#[cfg(test)]
pub(crate) use lane::SpacecraftLane;
pub(crate) use state::{CommandState, ComponentOutput, ObjectStateSample, StatePort};
pub(crate) use unit_of_work::StateUnitOfWork;
