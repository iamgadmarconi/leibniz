//! Communications domain: link math, RF hardware composition.
//!
//! Frozen conventions: dB math single home `comms/link/units.rs`;
//! `margin_db = achieved - required` and a link closes iff
//! `margin_db >= closure_threshold_db`; C1 evaluates with the documented
//! IdealPointing assumption (zero off-boresight at both ends, atmospheric
//! 0.0) through the `LinkSample` seam where C3 atmospheric losses and C9
//! attitude-driven angles are injected; time is TDB `et` seconds.

pub mod link;
pub mod network;

pub use link::{
    GainPattern, LinkAnalysisService, LinkBudget, LinkBudgetBreakdown, LinkBudgetRequest,
    LinkDirection,
};
pub use network::GroundTerminalSpec;
