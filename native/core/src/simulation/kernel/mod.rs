//! Spacecraft-centered simulation kernel.
//!
//! The kernel owns time, scheduling, state mutation, lane parallelism, and
//! result assembly. Domain packages provide algorithms and component runtimes;
//! they do not own independent simulation entry points.

pub mod component;
pub mod state;
pub mod trace;
pub mod unit_of_work;

pub use component::{
    ComponentCadence, ComponentContract, ComponentKind, CrossObjectStateRead, SimulationComponent,
    SimulationPhase, SimulationTick, SimulationTickContext, StateChannel, StateReadDependency,
    StateReadTiming,
};
pub use state::{
    ActuatorCommandSample, ComponentOutput, ComponentState, ComponentStateSample,
    ComponentStateValue, ObjectStateSample, ObjectStateSnapshot, ObjectStateStore,
    SimulationStateSnapshot, StateKey, StateProvenance, StateRecord, StateRecordMetadata,
    StateValue, TrajectoryInterval, TrajectorySample, TranslationalCommandSample,
};
pub use trace::{NullTraceSink, TraceSample, TraceSink};
pub use unit_of_work::StateUnitOfWork;
