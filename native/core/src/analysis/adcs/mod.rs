//! ADCS payload-performance metrics over the AdcsTelemetryView SoA contract (M0).

pub mod achieved_access;
pub mod agility;
pub mod budgets;
pub mod pointing;
pub mod requirements;
pub mod service;
pub mod telemetry;

pub use achieved_access::{
    AchievedAccessReport, AttitudeChannel, AttitudeSource, BodyFovConstraint, FixedTargetProvider,
    ReferenceOrbitProvider, TelemetryAttitudeSource, compute_achieved_access, shrink_fov,
};
pub use agility::{AgilityConfig, AgilityReport, SlewRecord, assess_agility};
pub use budgets::{
    BudgetReport, DesatSummary, WheelBudgetConfig, WheelBudgetReport, WheelPowerParams,
    assess_budgets,
};
pub use pointing::{
    PointingConfig, PointingReference, PointingReport, PointingSample, StabilityConfig,
    WorstWindow, assess_pointing, pointing_error_series,
};
pub use requirements::{RequirementVerdict, RequirementsReport, evaluate_requirements};
pub use service::{
    AccessAssessmentSpec, PayloadAssessmentReport, PayloadAssessmentRequest,
    PayloadAssessmentService,
};
pub use telemetry::{AdcsTelemetryView, DesatEventRecord, ModeTransitionRecord};
