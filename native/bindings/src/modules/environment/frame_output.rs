use native_core::analysis::coverage::{groundtrack::GroundTrack, terminator::Terminator};

use crate::types::environment::frame_result::{GroundTrackResult, TerminatorResult};

pub(crate) fn terminator_to_result(t: &Terminator) -> TerminatorResult {
    TerminatorResult::from_core(t)
}

pub(crate) fn ground_track_to_result(g: &GroundTrack) -> GroundTrackResult {
    GroundTrackResult::from_core(g)
}
