pub mod application;
mod engines;
pub mod groundtrack;
mod math;
pub mod spec;
mod types;

pub use math::{body_inertial, body_rotating, interpolate_ref_positions};
pub use spec::{FrameId, FrameParamValue, FrameSpec, normalize_frame_type};
pub use types::{FrameBody, FrameBundle, FrameContext, FrameResult};

pub(crate) use math::{
    finite_difference_rates, finite_difference_velocity, interp_scalar_at, interp_vector_at,
    mul_mat3_vec3, mul_mat6_vec6, resolve_trajectory_times_et, unwrap_angles,
};
pub(crate) use types::resolve_body_positions;

pub const FRAME_SUN_INERTIAL: &str = "sun_inertial";
