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

pub(crate) use batch::{
    BatchFrameItem, BatchFrameItemResult, BatchFrameRequest, BatchFrameResponse, BatchFrameService,
    MAX_BATCH_FRAME_SIZE,
};
pub use frame::{Frame, FrameAxes, FrameOrigin, InertialAxes, LocalOrbitalType};
pub use math::spin_angle_from_pxform;
pub(crate) use math::{
    finite_difference_rotation_rate, finite_difference_velocity, interp_vector_at, mul_mat3_vec3,
    resolve_trajectory_times, rsw_basis_from_rv, synodic_rotation_matrix, vnb_basis_from_rv,
};
pub(crate) use request::FrameRequest;
pub use request::{MAX_FRAME_TIME_SAMPLES, MAX_FRAME_TRAJECTORY_STATES, validate_len_limit};
pub use service::FrameService;
pub use spec::{FrameParamValue, normalize_frame_type};
pub use transform::{FrameTransform, FrameTransformService};
pub(crate) use types::{
    FrameBody, FrameBundle, FrameContext, FrameResult, ReferenceData, TrajectoryData,
    resolve_body_positions,
};

pub const FRAME_SUN_INERTIAL: &str = "sun_inertial";

#[cfg(test)]
mod tests {
    #[test]
    fn frame_bundle_construction_seams_are_not_public_architecture() {
        let frames_mod_source = include_str!("mod.rs");
        let production_frames_mod_source = frames_mod_source
            .split("\n#[cfg(test)]")
            .next()
            .unwrap_or(frames_mod_source);
        let frame_request_source = include_str!("request.rs");
        let frame_types_source = include_str!("types.rs");
        let bodies_source = include_str!("../bodies/mod.rs");

        assert!(
            !bodies_source.contains("pub fn build_frame_bundle("),
            "frame bundle construction should stay private to native core"
        );
        assert!(
            !frame_request_source.contains("pub struct FrameRequest"),
            "frame request should not remain a public provider-bundle seam"
        );
        assert!(
            !frame_types_source.contains("pub struct FrameBody"),
            "frame body transport should not remain public"
        );
        assert!(
            !frame_types_source.contains("pub struct FrameBundle"),
            "frame bundle transport should not remain public"
        );
        assert!(
            !frame_types_source.contains("pub struct FrameContext"),
            "frame context should not remain public"
        );
        assert!(
            !frame_types_source.contains("pub struct FrameResult"),
            "frame execution result should not remain public"
        );
        assert!(
            !production_frames_mod_source
                .contains("pub use types::{FrameBody, FrameBundle, FrameContext, FrameResult};"),
            "frames module should not publicly re-export frame bundle transport types"
        );
    }
}
