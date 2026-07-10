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
//! C5 delivers the promised crosslink direction (space to space),
//! end-agnostic link ends/specs, transparent-transponder (bent-pipe)
//! relay paths, and access-window interval intersection with the frozen
//! relay-window-intersection v1 semantics. C6 adds the data-volume
//! layer: recorder fill/drain simulation over contact windows with
//! drop-new overflow accounting. C8 adds the contact-scheduling layer:
//! pairwise contact opportunities over a rayon batch, greedy priority
//! scheduling against per-station antenna capacity with setup/teardown
//! gaps, schedule metrics, and the scheduled-intersect-closed drain gate
//! on the data-flow simulation.

pub mod constraints;
pub mod contacts;
pub mod crosslink;
pub mod input_budget;
pub mod intervals;
pub mod link;
pub mod modem;
pub mod network;
pub mod relay;
pub mod scheduling;
pub mod simulation;

pub use constraints::{DopplerTrackableConstraint, LinkClosureConstraint};
pub use contacts::{ContactRequest, ContactResult, ContactSamplePoint, ContactService};
pub use crosslink::{
    CrosslinkContactRequest, CrosslinkContactResult, CrosslinkContactService, CrosslinkSamplePoint,
};
pub use input_budget::{
    CommsInputBudget, MAX_CONTACT_EXTRA_CONSTRAINTS, MAX_GAIN_PATTERN_POINTS, MAX_MODEM_MODCODS,
    MAX_RELAY_LEGS, MAX_RELAY_OCCLUDER_CLONES, MAX_RELAY_SAMPLE_ROWS, MAX_RELAY_TRANSPONDERS,
    MAX_RF_CHAIN_GAIN_POINTS, MAX_RF_COMPONENTS_PER_KIND, MAX_RF_COMPONENTS_TOTAL,
};
pub use intervals::{intersect_all, intersect_windows};
pub use link::{
    GainPattern, LinkAnalysisService, LinkBudget, LinkBudgetBreakdown, LinkBudgetRequest,
    LinkDirection,
};
pub use modem::{AcmConfig, ModCod, ModCodRegistry, ModemConfig, TrackingLimits};
pub use network::{
    GroundTerminalSpec, LinkEnd, LinkHardwareEnd, LinkHardwareSpec, LinkSpec, MAX_ANTENNA_COUNT,
    RelayPath, RelayPathDefinition,
};
pub use relay::{
    RelayContactRequest, RelayContactResult, RelayContactService, RelayEndToEndSample,
    RelayLegContact,
};
pub use scheduling::{
    ContactBatchItem, ContactBatchItemResult, ContactBatchResponse, ContactBatchService,
    ContactBatchShape, ContactItemResponse, ContactOpportunity, ContactScheduler,
    GreedyPriorityScheduler, GreedyTxRxScheduler, MAX_CONTACT_BATCH_SAMPLE_WORK,
    MAX_CONTACT_BATCH_SIZE, RejectedOpportunity, RejectionReason, RxAntennaCapacity, Schedule,
    ScheduleMetrics, ScheduledContact, SpacecraftVolume, StationCapacity, StationUtilization,
    TxRxOpportunity, TxRxRejectedOpportunity, TxRxRejectionReason, TxRxSchedule,
    TxRxScheduledContact, opportunities_from_windows,
};
pub use simulation::{
    CommsDataFlowRequest, CommsDataFlowResponse, CommsDataFlowService, CommsDataFlowSummary,
    ContactSource, DataFlowSim, DataGenerationProfile, PowerFlowInput,
};
