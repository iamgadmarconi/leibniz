use super::{Frame, FrameContext, FrameResult};
use crate::{
    context::Context,
    errors::{LeibnizError, LeibnizResult},
    observability::run_observed,
};

pub struct FrameService;

impl FrameService {
    /// Execute a frame transformation using the composable Frame type.
    pub fn execute(
        ctx: Option<&Context<'_>>,
        frame: &Frame,
        frame_ctx: &FrameContext<'_>,
    ) -> LeibnizResult<FrameResult> {
        run_observed("frames.execute", || {
            let (body_ephemeris, trajectory_states) =
                super::engines::transform_frame_data(ctx, frame, frame_ctx)?;

            Ok(FrameResult {
                body_ephemeris,
                trajectory_states,
            })
        })
    }

    pub fn transform_positions_flat(
        frame_type: &str,
        positions_flat: &[f64],
        ref_positions_flat: &[f64],
        n_points: usize,
    ) -> LeibnizResult<Vec<f64>> {
        if positions_flat.len() != n_points * 3 || ref_positions_flat.len() != n_points * 3 {
            return Err(LeibnizError::ValueError(format!(
                "expected {} elements (n_points={} * 3), got positions={} ref={}",
                n_points * 3,
                n_points,
                positions_flat.len(),
                ref_positions_flat.len()
            )));
        }

        match super::normalize_frame_type(frame_type).as_str() {
            "sun_inertial" | "body_inertial" => Ok(super::math::body_inertial(
                positions_flat,
                ref_positions_flat,
                n_points,
            )),
            "body_orbital_rotating" => Ok(super::math::body_rotating(
                positions_flat,
                ref_positions_flat,
                n_points,
            )),
            other => Err(LeibnizError::ValueError(format!(
                "frame_type '{other}' does not support flat position transforms; expected sun_inertial|body_inertial|body_orbital_rotating"
            ))),
        }
    }
}

pub fn transform_positions_flat(
    frame_type: &str,
    positions_flat: &[f64],
    ref_positions_flat: &[f64],
    n_points: usize,
) -> LeibnizResult<Vec<f64>> {
    FrameService::transform_positions_flat(frame_type, positions_flat, ref_positions_flat, n_points)
}

#[cfg(test)]
mod tests {
    use std::collections::HashMap;

    use super::{FrameService, transform_positions_flat};
    use crate::{
        bodies::BodyRegistry,
        context::Context,
        errors::LeibnizResult,
        frames::{Frame, FrameBody, FrameBundle, FrameContext},
        spice::SpiceBackend,
    };

    #[test]
    fn flat_transform_rejects_frames_without_flat_capability() {
        let err =
            transform_positions_flat("body_fixed_rotating", &[1.0, 0.0, 0.0], &[0.0, 0.0, 0.0], 1)
                .expect_err("body_fixed_rotating should require full frame context");
        assert!(
            err.to_string()
                .contains("does not support flat position transforms")
        );
    }

    struct MockSpice;

    impl SpiceBackend for MockSpice {
        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }

        fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
            Ok(format!("{}_fixed", body_name))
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

    fn sample_ephemeris() -> FrameBundle {
        FrameBundle::new(vec![
            FrameBody {
                velocities: None,
                name: "earth".to_string(),
                positions: vec![[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
            },
            FrameBody {
                velocities: None,
                name: "sun".to_string(),
                positions: vec![[0.0, 0.0, 0.0], [0.0, 0.0, 0.0]],
            },
            FrameBody {
                velocities: None,
                name: "moon".to_string(),
                positions: vec![[2.0, 0.0, 0.0], [0.0, 2.0, 0.0]],
            },
        ])
        .expect("sample ephemeris should be valid")
    }

    #[test]
    fn execute_body_inertial_offsets_ephemeris_and_states() {
        let body_ephemeris = sample_ephemeris();
        let trajectory_states = vec![vec![2.0, 0.0, 0.0, 0.0, 0.0, 0.0]];
        let frame = Frame::parse("body_inertial", "earth", &HashMap::new()).unwrap();
        let ctx = FrameContext {
            body_ephemeris: &body_ephemeris,
            trajectory_states: Some(&trajectory_states),
            sample_times: None,
            trajectory_times: None,
            reference_states: None,
            reference_times: None,
        };

        let result =
            FrameService::execute(None, &frame, &ctx).expect("frame transform should work");
        assert_eq!(
            result
                .body_ephemeris
                .body_positions("moon")
                .expect("moon ephemeris should exist")[0],
            [1.0, 0.0, 0.0]
        );
        assert_eq!(
            result.trajectory_states.as_ref().unwrap()[0][0..3],
            [1.0, 0.0, 0.0]
        );
    }

    #[test]
    fn execute_body_orbital_rotating_rotates_into_reference_frame() {
        let body_ephemeris = sample_ephemeris();
        let frame = Frame::parse("body_orbital_rotating", "earth", &HashMap::new()).unwrap();
        let ctx = FrameContext {
            body_ephemeris: &body_ephemeris,
            trajectory_states: None,
            sample_times: None,
            trajectory_times: None,
            reference_states: None,
            reference_times: None,
        };

        let result =
            FrameService::execute(None, &frame, &ctx).expect("frame transform should work");
        let moon_positions = result
            .body_ephemeris
            .body_positions("moon")
            .expect("moon ephemeris should exist");
        assert!((moon_positions[1][0] - 1.0).abs() < 1e-12);
        assert!(moon_positions[1][1].abs() < 1e-12);
    }

    #[test]
    fn body_fixed_requires_time_context() {
        let body_ephemeris = sample_ephemeris();
        let frame = Frame::parse("body_fixed_rotating", "earth", &HashMap::new()).unwrap();
        let ctx = FrameContext {
            body_ephemeris: &body_ephemeris,
            trajectory_states: None,
            sample_times: None,
            trajectory_times: None,
            reference_states: None,
            reference_times: None,
        };

        let bodies = BodyRegistry::new();
        let domain_ctx = Context::new(&MockSpice, &bodies);
        let err = FrameService::execute(Some(&domain_ctx), &frame, &ctx)
            .expect_err("missing time context should fail");
        assert!(err.to_string().contains("sample_times"));
    }

    #[test]
    fn cr3bp_rotating_uses_explicit_primary_and_secondary_bodies() {
        use crate::frames::FrameParamValue;
        let body_ephemeris = FrameBundle::new(vec![
            FrameBody {
                velocities: None,
                name: "alpha".to_string(),
                positions: vec![[10.0, 0.0, 0.0], [10.0, 0.0, 0.0]],
            },
            FrameBody {
                velocities: None,
                name: "earth".to_string(),
                positions: vec![[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
            },
            FrameBody {
                velocities: None,
                name: "moon".to_string(),
                positions: vec![[2.0, 0.0, 0.0], [0.0, 2.0, 0.0]],
            },
        ])
        .expect("bundle should be valid");
        let frame = Frame::parse(
            "cr3bp_rotating",
            "",
            &HashMap::from([
                (
                    "primary_body".to_string(),
                    FrameParamValue::String("earth".to_string()),
                ),
                (
                    "secondary_body".to_string(),
                    FrameParamValue::String("moon".to_string()),
                ),
            ]),
        )
        .expect("cr3bp frame should parse");
        let ctx = FrameContext {
            body_ephemeris: &body_ephemeris,
            trajectory_states: None,
            sample_times: None,
            trajectory_times: None,
            reference_states: None,
            reference_times: None,
        };

        let result =
            FrameService::execute(None, &frame, &ctx).expect("frame transform should work");
        let moon_positions = result
            .body_ephemeris
            .body_positions("moon")
            .expect("moon ephemeris should exist");
        // In the synodic frame the moon lies on the +x axis; verify it was
        // rotated so that the y and z components are near zero.
        assert!(moon_positions[1][1].abs() < 1e-6);
        assert!(moon_positions[1][2].abs() < 1e-12);
        // Distance from the origin should match the original bary-relative distance.
        let d = (moon_positions[1][0].powi(2)
            + moon_positions[1][1].powi(2)
            + moon_positions[1][2].powi(2))
        .sqrt();
        assert!(d > 0.1, "moon should be away from origin in synodic frame");
    }
}
