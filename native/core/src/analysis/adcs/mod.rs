//! ADCS payload-performance metrics over the AdcsTelemetryView SoA contract (M0).

pub mod agility;
pub mod attitude_source;
pub mod budgets;
pub mod pointing;
pub mod telemetry;

pub use agility::{AgilityConfig, AgilityReport, SlewRecord, assess_agility};
pub use attitude_source::{AttitudeSource, TelemetryAttitudeSource};
pub use budgets::{
    BudgetReport, DesatSummary, WheelBudgetConfig, WheelBudgetReport, WheelPowerParams,
    assess_budgets,
};
pub use pointing::{
    PointingConfig, PointingReference, PointingReport, PointingSample, StabilityConfig,
    WorstWindow, assess_pointing, pointing_error_series,
};
pub use telemetry::{AdcsTelemetryView, DesatEventRecord, ModeTransitionRecord};
