// Pure translation: subtracts reference body position. Equivalent to
// tree::translate_between for the CentralBody->CentralBody case but
// operates on pre-fetched position arrays for batch performance.

use super::{
    FrameEngine, FrameTransformResult, require_reference_positions, transform_relative_frame,
};
use crate::{
    environment::frames::{
        FrameContext,
        frame::{Frame, FrameAxes, FrameOrigin, InertialAxes},
    },
    runtime::{context::Context, errors::LeibnizResult},
};

pub(super) struct BodyInertialEngine;

impl FrameEngine for BodyInertialEngine {
    fn accepts(&self, frame: &Frame) -> bool {
        // Any inertial axes except Sun+J2000 (handled by SunInertialEngine).
        matches!(&frame.axes, FrameAxes::Inertial(_))
            && !matches!(
                (&frame.origin, &frame.axes),
                (FrameOrigin::Sun, FrameAxes::Inertial(InertialAxes::J2000))
            )
    }

    fn transform(
        &self,
        ctx: &Context<'_>,
        frame: &Frame,
        frame_ctx: &FrameContext<'_>,
    ) -> LeibnizResult<FrameTransformResult> {
        transform(ctx, frame, frame_ctx)
    }
}

pub(crate) fn transform(
    _ctx: &Context<'_>,
    frame: &Frame,
    frame_ctx: &FrameContext<'_>,
) -> LeibnizResult<FrameTransformResult> {
    let (_, ref_positions) = require_reference_positions("body_inertial", frame, frame_ctx)?;
    transform_relative_frame(frame_ctx, ref_positions, |position, reference| {
        [
            position[0] - reference[0],
            position[1] - reference[1],
            position[2] - reference[2],
        ]
    })
}

#[cfg(test)]
mod tests {
    use super::transform;
    use crate::{
        environment::{
            bodies::BodyRegistry,
            frames::{Frame, FrameBody, FrameBundle, FrameContext, ReferenceData, TrajectoryData},
            spice::SpiceBackend,
        },
        runtime::{context::Context, errors::LeibnizResult},
    };

    struct MockSpice;

    impl SpiceBackend for MockSpice {
        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }

        fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
            Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
        }

        fn pxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }

        fn sxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
            Ok([
                [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            ])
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
    fn inertial_transform_accepts_minimal_reference_data() {
        let spice = MockSpice;
        let bodies = BodyRegistry::new();
        let domain_ctx = Context::new(&spice, &bodies);

        let bundle = FrameBundle::new(vec![
            FrameBody {
                name: "earth".into(),
                positions: vec![[1.0, 0.0, 0.0]],
                velocities: None,
            },
            FrameBody {
                name: "moon".into(),
                positions: vec![[2.0, 0.0, 0.0]],
                velocities: None,
            },
        ])
        .unwrap();
        let trajectory_states = vec![vec![3.0, 0.0, 0.0]];
        let frame = Frame::body_j2000("earth");
        let frame_ctx = FrameContext {
            body_ephemeris: &bundle,
            trajectory: TrajectoryData {
                trajectory_states: Some(&trajectory_states),
                sample_times: None,
                trajectory_times: None,
            },
            reference: ReferenceData {
                reference_states: None,
                reference_times: None,
            },
        };

        let (result_bundle, result_states) = transform(&domain_ctx, &frame, &frame_ctx).unwrap();
        assert_eq!(
            result_bundle.body_positions("moon").unwrap()[0],
            [1.0, 0.0, 0.0]
        );
        assert_eq!(result_states.unwrap()[0][0..3], [2.0, 0.0, 0.0]);
    }
}
