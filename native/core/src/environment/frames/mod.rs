pub mod accel_reframe;
pub mod ecliptic;
mod engines;
pub mod frame;
mod math;
pub(crate) mod orientation;
pub mod request;
pub mod service;
pub mod spec;
pub mod teme;
pub mod topocentric;
pub mod transform;
pub(crate) mod tree;
mod types;
pub mod vectors;

pub use frame::{Frame, FrameAxes, FrameOrigin, InertialAxes, LocalOrbitalType};
pub use math::spin_angle_from_pxform;
pub(crate) use math::{
    LocalOrbitalBasis, finite_difference_rotation_rate, resolve_trajectory_times,
    sample_vec3_series, synodic_rotation_matrix, validate_frame_epochs,
};
pub(crate) use request::FrameRequest;
pub use request::{MAX_FRAME_TIME_SAMPLES, MAX_FRAME_TRAJECTORY_STATES, validate_len_limit};
pub use service::FrameService;
pub use spec::{FrameParamValue, normalize_frame_type};
pub use topocentric::{AzElRange, AzElRangeRates, TopocentricFrame};
pub use transform::{FrameTransform, FrameTransformService};
pub(crate) use types::{
    FrameBody, FrameBundle, FrameContext, ReferenceData, TrajectoryData, resolve_body_positions,
};

pub const FRAME_SUN_INERTIAL: &str = "sun_inertial";

#[cfg(test)]
mod tests {
    use std::collections::HashMap;

    use super::{Frame, FrameTransformService};
    use crate::{
        environment::{
            bodies::BodyRegistry,
            frames::vectors::{FrameVectorSamples, compute_frame_vectors_from_context, lvlh_basis},
            spice::{SpiceBackend, SpiceCapabilities, SpiceCapability},
        },
        runtime::{context::Context, errors::LeibnizResult},
    };

    struct NoopSpice;

    impl SpiceBackend for NoopSpice {
        fn capabilities(&self) -> SpiceCapabilities {
            SpiceCapabilities::only(SpiceCapability::EphemerisStates)
                .with(SpiceCapability::FrameTransforms)
        }

        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }

        fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
            Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
        }

        fn pxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 3]; 3]> {
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }

        fn sxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 6]; 6]> {
            Ok(std::array::from_fn(|row| {
                std::array::from_fn(|column| if row == column { 1.0 } else { 0.0 })
            }))
        }

        fn spkezr(
            &self,
            _target: &str,
            _et: f64,
            _frame: &str,
            _abcorr: &str,
            _observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            Ok([0.0; 6])
        }
    }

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

    #[test]
    fn legacy_frame_execution_facade_is_deleted_while_frame_basis_and_canonical_transform_remain_executable()
     {
        let production =
            |source: &'static str| source.split("\n#[cfg(test)]").next().unwrap_or(source);
        let frames_module = production(include_str!("mod.rs"));
        let service = production(include_str!("service.rs"));
        let types = production(include_str!("types.rs"));
        let engines = production(include_str!("engines/mod.rs"));
        let vectors = production(include_str!("vectors.rs"));
        let accel_reframe = production(include_str!("accel_reframe.rs"));

        assert!(!frames_module.contains("pub mod batch;"));
        assert!(!service.contains("fn execute("));
        assert!(!types.contains("struct FrameResult"));
        assert!(!engines.contains("fn transform("));
        assert!(!engines.contains("transform_frame_data"));
        assert!(!vectors.contains("struct FrameVectorsRequest"));
        assert!(!accel_reframe.contains("struct AccelReframeContext"));

        let spice = NoopSpice;
        let bodies = BodyRegistry::default_solar_system();
        let context = Context::new(&spice, &bodies);
        let frame = Frame::sun_j2000();
        let transform = FrameTransformService::new(&context)
            .compute(&frame, &frame, 0.0, None)
            .expect("the canonical transform service should execute");
        assert!(transform.is_identity(f64::EPSILON));

        let frame_vectors = compute_frame_vectors_from_context(
            &context,
            "sun_inertial",
            "sun",
            &HashMap::new(),
            &[0.0],
            None,
            None,
        )
        .expect("the retained frame-vector entry point should execute");
        assert_eq!(frame_vectors.frame_xyz.basis.len(), 1);

        let samples =
            FrameVectorSamples::new(vec![[7_000.0, 0.0, 0.0, 0.0, 7.5, 0.0]], vec![0.0], None)
                .expect("a finite circular state should define LVLH");
        assert_eq!(lvlh_basis(&samples).unwrap().basis.len(), 1);
    }
}
