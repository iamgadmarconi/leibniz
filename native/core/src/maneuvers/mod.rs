pub(crate) mod event_search;
pub mod guidance;
mod prepared;
pub(crate) mod segment;

pub mod event_conditions;
pub mod impulsive;
pub mod optimizer;
pub mod primer;
pub mod service;
pub mod types;

pub use guidance::{FixedGuidance, GuidanceLaw, SharedGuidanceLaw, VelocityAlignedGuidance};
pub(crate) use prepared::{
    PreparedBurnTrigger, PreparedEventTrigger, PreparedFiniteBurnDuration, PreparedFiniteCommand,
    PreparedImpulsiveCommand, PreparedManeuverCommand, PreparedManeuverPlan,
};
pub use primer::{
    PrimerAnalysisResult, PrimerAnalysisSpec, PrimerOptimizationResult, PrimerOptimizationSpec,
    PrimerSample, PrimerViolation,
};
pub use service::ManeuverOrchestrator;
pub use types::{
    BurnFrame, BurnTrigger, CrossingDirection, EventBodyRef, EventCondition, EventTrigger,
    FiniteBurnDuration, FiniteBurnSpec, FrameOriginRef, FrameReference, ImpulsiveBurnSpec,
    ManeuverCommand, ManeuverLeg, ManeuverPlan, ManeuverTrajectory,
};
