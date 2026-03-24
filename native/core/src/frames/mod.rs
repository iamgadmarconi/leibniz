pub mod batch;
mod engines;
pub mod groundtrack;
mod math;
pub mod request;
pub mod service;
pub mod spec;
mod types;

pub use batch::{
    BatchFrameItem, BatchFrameItemResult, BatchFrameRequest, BatchFrameResponse, BatchFrameService,
    MAX_BATCH_FRAME_SIZE,
};
pub(crate) use engines::{cr3bp_rotating::synodic_rotation_matrix, lvlh::rsw_basis_from_rv};
pub(crate) use math::{
    finite_difference_rotation_rate, finite_difference_velocity, interp_vector_at, mul_mat3_vec3,
    resolve_trajectory_times,
};
pub use request::{
    FrameRequest, GroundTrackRequest, MAX_FRAME_TIME_SAMPLES, MAX_FRAME_TRAJECTORY_STATES,
    MAX_GROUND_TRACK_CURVE_POINTS, MAX_GROUND_TRACK_TIMES, validate_curve_points,
    validate_len_limit,
};
pub use service::{FrameService, transform_positions_flat};
pub use spec::{FrameId, FrameParamValue, FrameSpec, normalize_frame_type};
pub(crate) use types::resolve_body_positions;
pub use types::{FrameBody, FrameBundle, FrameContext, FrameResult};

pub const FRAME_SUN_INERTIAL: &str = "sun_inertial";
