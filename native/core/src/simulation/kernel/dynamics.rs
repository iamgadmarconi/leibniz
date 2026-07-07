//! Shared object-state read helpers for simulation components.
//!
//! K4: the fallback truth-source machinery (the object-state-driven runtime
//! trait and its advance/finish drivers) was deleted with the RPO cutover —
//! the lane dynamics component is the single writer of truth (frozen
//! convention 1) and every FSW component reads it.

use super::{
    clock::ClockPlan,
    state::{ObjectStateSample, ObjectStateSnapshot, ObjectStateStore},
};

pub(crate) trait ObjectStateRead {
    fn latest_object_state_sample(&self) -> Option<&ObjectStateSample>;
}

impl ObjectStateRead for ObjectStateStore {
    fn latest_object_state_sample(&self) -> Option<&ObjectStateSample> {
        ObjectStateStore::latest_object_state_sample(self)
    }
}

impl ObjectStateRead for ObjectStateSnapshot {
    fn latest_object_state_sample(&self) -> Option<&ObjectStateSample> {
        ObjectStateSnapshot::latest_object_state_sample(self)
    }
}

pub(crate) fn should_publish_object_state(state: &impl ObjectStateRead, time_s: f64) -> bool {
    state
        .latest_object_state_sample()
        .is_none_or(|sample| (sample.time_s - time_s).abs() > ClockPlan::ENDPOINT_TOL_S)
}
