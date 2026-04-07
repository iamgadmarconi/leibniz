use native_core::{
    coverage::groundtrack::GroundTrack, coverage::terminator::Terminator, frames,
    frames::BatchFrameResponse,
};
use pyo3::prelude::*;

use crate::types::frame_result::{
    BatchFrameOutputResult, FrameOutputResult, GroundTrackResult, TerminatorResult,
};

pub(crate) fn terminator_to_result(t: &Terminator) -> TerminatorResult {
    TerminatorResult::from_core(t)
}

pub(crate) fn ground_track_to_result(g: &GroundTrack) -> GroundTrackResult {
    GroundTrackResult::from_core(g)
}

pub(crate) fn pack_frame_result(result: frames::FrameResult) -> PyResult<FrameOutputResult> {
    FrameOutputResult::from_core(result)
}

pub(crate) fn pack_batch_frame_result(
    response: BatchFrameResponse,
) -> PyResult<BatchFrameOutputResult> {
    BatchFrameOutputResult::from_core(response)
}
