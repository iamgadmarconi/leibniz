pub mod accel_reframe;
pub mod batch;
mod engines;
pub mod frame;
mod math;
pub(crate) mod orientation;
pub mod request;
pub mod service;
pub mod spec;
pub mod transform;
pub(crate) mod tree;
mod types;
pub mod vectors;

pub use batch::{
    BatchFrameItem, BatchFrameItemResult, BatchFrameRequest, BatchFrameResponse, BatchFrameService,
    MAX_BATCH_FRAME_SIZE,
};
pub use frame::{Frame, FrameAxes, FrameOrigin, InertialAxes, LocalOrbitalType};
pub use math::spin_angle_from_pxform;
pub(crate) use math::{
    finite_difference_rotation_rate, finite_difference_velocity, interp_vector_at, mul_mat3_vec3,
    resolve_trajectory_times, rsw_basis_from_rv, synodic_rotation_matrix, vnb_basis_from_rv,
};
pub use request::{
    FrameRequest, MAX_FRAME_TIME_SAMPLES, MAX_FRAME_TRAJECTORY_STATES, validate_len_limit,
};
pub use service::{FrameApplicationService, FrameService, transform_positions_flat};
pub use spec::{FrameParamValue, normalize_frame_type};
pub use transform::{FrameTransform, FrameTransformService};
pub(crate) use types::resolve_body_positions;
pub use types::{FrameBody, FrameBundle, FrameContext, FrameResult};

pub const FRAME_SUN_INERTIAL: &str = "sun_inertial";
