//! Contact scheduling with station contention (C8).
//!
//! C8 FROZEN conventions:
//! - DETERMINISTIC GREEDY scheduling over a TOTAL processing order:
//!   priority descending, then start ascending, then spacecraft id, then
//!   station id (single-homed since N4 as
//!   [`TxRxOpportunity::total_order`] — the full tie-break chain) — no
//!   two distinct opportunities ever compare equal, so replay is
//!   bit-identical;
//! - per-station capacity is `antenna_count` simultaneous contacts, with
//!   SETUP/TEARDOWN busy gaps around each scheduled contact
//!   (`busy = [start - setup_s, end + teardown_s]`); TOUCHING busy
//!   endpoints are allowed (a new busy interval may begin exactly where
//!   a previous one ends);
//! - per-SPACECRAFT exclusivity (v1: one transmit chain per spacecraft):
//!   the placed contact intervals of one spacecraft never overlap across
//!   stations or antennas (touching allowed; no spacecraft-side
//!   setup/teardown gaps);
//! - NO PREEMPTION: once placed, a contact is never displaced;
//! - optional TRIMMING: a blocked opportunity may be shortened to the
//!   free capacity, but never below a `min_contact_s` floor;
//! - mean/peak achievable rates come from the C4 contact series
//!   (`rate * (1 - FER)` when the modem layer is present, else the raw
//!   information bit rate);
//! - time is TDB `et` seconds past J2000; rates are bit/s;
//! - FULLY DETERMINISTIC — no RNG anywhere in the scheduling layer.
//!
//! The N4 layer (`txrx`) generalizes the C8 core from (spacecraft x
//! ground antenna) to any (Tx node x Rx antenna) — ISL antenna
//! contention included; `scheduler::GreedyPriorityScheduler` becomes a
//! BIT-IDENTICAL thin wrapper over `txrx::GreedyTxRxScheduler` (owner:
//! P3-txrx-scheduler).

pub mod batch;
pub mod metrics;
pub mod opportunity;
pub mod scheduler;
pub mod txrx;

pub use batch::{
    ContactBatchItem, ContactBatchItemResult, ContactBatchResponse, ContactBatchService,
    ContactBatchShape, ContactItemResponse, MAX_CONTACT_BATCH_SAMPLE_WORK, MAX_CONTACT_BATCH_SIZE,
    opportunities_from_windows, window_mean_peak_rates,
};
pub use metrics::{ScheduleMetrics, SpacecraftVolume, StationUtilization};
pub use opportunity::ContactOpportunity;
pub use scheduler::{
    ContactScheduler, GreedyPriorityScheduler, RejectedOpportunity, RejectionReason, Schedule,
    ScheduledContact, StationCapacity,
};
pub use txrx::{
    GreedyTxRxScheduler, RxAntennaCapacity, TxRxOpportunity, TxRxRejectedOpportunity,
    TxRxRejectionReason, TxRxSchedule, TxRxScheduledContact,
};
