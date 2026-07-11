//! ADCS payload-performance metrics over the AdcsTelemetryView SoA contract (M0).

pub mod achieved_access;
pub mod agility;
pub mod attitude_source;
pub mod budgets;
pub mod pointing;
pub mod requirements;
pub mod service;
pub mod telemetry;

// `attitude_source` is the single home for attitude sampling — the
// `AttitudeSource` trait, `TelemetryAttitudeSource`, and `AttitudeChannel` —
// shared by the comms C9 link pointing-loss engine and the ADCS M11
// `achieved_access` payload machinery (they were unified on merge).
pub use achieved_access::{
    AchievedAccessReport, BodyFovConstraint, FixedTargetProvider, ReferenceOrbitProvider,
    compute_achieved_access, shrink_fov,
};
pub use agility::{AgilityConfig, AgilityReport, SlewRecord, assess_agility};
pub use attitude_source::{
    ATTITUDE_CONTAINMENT_TOL_S, AttitudeChannel, AttitudeSource, MAX_ATTITUDE_SOURCE_SAMPLES,
    TelemetryAttitudeSource,
};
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
