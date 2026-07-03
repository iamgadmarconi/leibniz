//! Communications domain: link math, RF hardware composition.
//!
//! Frozen conventions: dB math single home `comms/link/units.rs`;
//! `margin_db = achieved - required` and a link closes iff
//! `margin_db >= closure_threshold_db`; C1 evaluates with the documented
//! IdealPointing assumption (zero off-boresight at both ends) through the
//! `LinkSample` seam; C3 atmospheric losses are injected through the seam
//! by `environment/rf` (landed at C3), and C9 injects attitude-driven
//! angles the same way; time is TDB `et` seconds. C2 adds
//! RF-feasible contact windows (elevation AND link-closure AND optional
//! extras through the unchanged access engine) and the modem-home
//! first-order Doppler placeholder. C4 adds the modem layer: embedded
//! MODCOD tables, BER/FER curves, ACM policies, the Doppler rate with
//! receiver tracking limits, and the `doppler_trackable` constraint.

pub mod constraints;
pub mod contacts;
pub mod link;
pub mod modem;
pub mod network;

pub use constraints::{DopplerTrackableConstraint, LinkClosureConstraint};
pub use contacts::{ContactRequest, ContactResult, ContactSamplePoint, ContactService};
pub use link::{
    GainPattern, LinkAnalysisService, LinkBudget, LinkBudgetBreakdown, LinkBudgetRequest,
    LinkDirection,
};
pub use modem::{AcmConfig, ModCod, ModCodRegistry, ModemConfig, TrackingLimits};
pub use network::GroundTerminalSpec;
