pub mod application;
mod engines;
pub mod groundtrack;
mod math;
mod registry;
pub mod service;
pub mod spec;
mod types;

pub use math::{body_inertial, body_rotating, interpolate_ref_positions};
pub use service::{compute_ground_track, execute_frame, transform_frame_data};
pub use spec::{FrameId, FrameParamValue, FrameSpec, normalize_frame_type};
pub use types::{FrameBody, FrameBundle, FrameContext, FrameResult};

pub(crate) use math::{
    finite_difference_rates, finite_difference_velocity, interp_scalars, interp_vectors,
    mul_mat3_vec3, mul_mat6_vec6, resolve_trajectory_times_et, unwrap_angles,
};
pub(crate) use types::resolve_body_positions;

pub const FRAME_SUN_INERTIAL: &str = "sun_inertial";
pub const FRAME_BODY_INERTIAL: &str = "body_inertial";
pub const FRAME_BODY_ORBITAL_ROTATING: &str = "body_orbital_rotating";
pub const FRAME_BODY_FIXED_ROTATING: &str = "body_fixed_rotating";
pub const FRAME_CR3BP_ROTATING: &str = "cr3bp_rotating";

pub fn supported_frame_ids() -> Vec<&'static str> {
    FrameId::supported_ids()
}
