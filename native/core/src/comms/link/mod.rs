//! Link math: dB helpers (single home), antenna gain patterns, and the C1
//! static link-budget chain (EIRP -> losses -> G/T -> C/N0 -> Eb/N0 ->
//! margin) with its pass-evaluation service.

pub mod budget;
pub mod pattern;
pub mod pointing;
pub mod polarization;
pub mod service;
pub mod units;

pub use budget::{LinkBudget, LinkBudgetBreakdown, LinkDirection, LinkSample, fspl_db};
pub use pattern::GainPattern;
pub use pointing::{AttitudePointing, PointedEnd, off_boresight_rad, pointing_loss_db};
pub use polarization::{
    CIRCULAR_LINEAR_MISMATCH_LOSS_DB, CROSS_POLARIZATION_LOSS_DB, polarization_mismatch_db,
};
pub use service::{
    LinkAnalysisService, LinkBudgetRequest, LinkBudgetSamplePoint, LinkBudgetSeries,
    MAX_LINK_BUDGET_SAMPLES,
};
