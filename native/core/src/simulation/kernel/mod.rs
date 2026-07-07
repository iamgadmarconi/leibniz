//! Spacecraft-centered simulation kernel.
//!
//! The kernel owns time, scheduling, state mutation, lane parallelism, and
//! result assembly. Domain packages provide algorithms and component runtimes;
//! they do not own independent simulation entry points.

pub mod clock;
pub(crate) mod compile;
pub mod component;
pub(crate) mod dynamics;
pub(crate) mod lane;
pub(crate) mod scheduler;
pub mod state;
pub mod trace;
pub mod unit_of_work;

pub use clock::ClockPlan;
pub use component::{
    ComponentCadence, ComponentContract, ComponentKind, CrossObjectStateRead, SimulationComponent,
    SimulationPhase, SimulationTick, SimulationTickContext, StateChannel, StateReadDependency,
    StateReadTiming,
};
pub use lane::SpacecraftLane;
pub use scheduler::SimulationKernel;
pub use state::{
    ActuatorCommandSample, ComponentOutput, ComponentState, ComponentStateSample,
    ComponentStateValue, EventArmingSample, LocatedEventSample, ObjectStateSample,
    ObjectStateSnapshot, ObjectStateStore, SimulationStateSnapshot, StateKey, StateProvenance,
    StateRecord, StateRecordMetadata, StateValue, TrajectoryInterval, TrajectorySample,
    TranslationalCommandSample,
};
pub use trace::{NullTraceSink, TraceSample, TraceSink};
pub use unit_of_work::StateUnitOfWork;
