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
    ComponentCadence, ComponentContract, ComponentKind, SimulationComponent, SimulationPhase,
    StateChannel,
};
pub use state::{ComponentOutput, ObjectStateStore};
pub use trace::{NullTraceSink, TraceSample, TraceSink};
pub use unit_of_work::StateUnitOfWork;
