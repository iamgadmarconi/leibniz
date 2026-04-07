pub mod batch;
mod engines;
pub mod frame;
mod math;
pub mod request;
pub mod service;
pub mod spec;
pub mod transform;
mod types;

pub use batch::{
    BatchFrameItem, BatchFrameItemResult, BatchFrameRequest, BatchFrameResponse, BatchFrameService,
    MAX_BATCH_FRAME_SIZE,
};
pub(crate) use math::{rsw_basis_from_rv, synodic_rotation_matrix, vnb_basis_from_rv};
pub use math::spin_angle_from_pxform;
pub(crate) use math::{
    finite_difference_rotation_rate, finite_difference_velocity, interp_vector_at, mul_mat3_vec3,
    resolve_trajectory_times,
};
pub use request::{
    FrameRequest, MAX_FRAME_TIME_SAMPLES, MAX_FRAME_TRAJECTORY_STATES, validate_len_limit,
};
pub use service::{FrameService, transform_positions_flat};
pub use spec::{FrameId, FrameParamValue, FrameSpec, normalize_frame_type};
pub(crate) use types::resolve_body_positions;
pub use types::{FrameBody, FrameBundle, FrameContext, FrameResult};

pub use frame::{Frame, FrameAxes, FrameOrigin, InertialAxes, LocalOrbitalType};
pub use transform::{FrameTransform, FrameTransformService};

pub const FRAME_SUN_INERTIAL: &str = "sun_inertial";
