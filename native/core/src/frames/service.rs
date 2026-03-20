use crate::errors::{LeibnizError, LeibnizResult};
use crate::observability::run_observed;
use crate::spice::SpiceBackend;

use super::request::{GroundTrackRequest, validate_curve_points, validate_len_limit};
use super::{FrameContext, FrameId, FrameResult, FrameSpec, MAX_GROUND_TRACK_TIMES};

/// Day/night on the ground-track map uses geographic textures. In body-inertial and
/// orbital-rotating frames the Sun direction in frame coordinates changes very slowly
/// over a short arc, so scrubbing looks "stuck". For those frames, derive terminator and
/// subsolar from the same body-fixed rotating ephemeris used for true ground track, while
/// leaving trajectory states in the user-selected frame.
fn ground_track_terminator_for_frame(
    spice: Option<&dyn SpiceBackend>,
    spec: &FrameSpec,
    ctx: &FrameContext<'_>,
    body_ephemeris: &super::FrameBundle,
    n_times: usize,
    n_curve_points: usize,
) -> Option<super::groundtrack::GroundTrackTerminator> {
    let try_geographic = matches!(
        spec.frame_id(),
        FrameId::BodyInertial | FrameId::BodyOrbitalRotating
    ) && spec.reference_body().is_some()
        && spice.is_some();

    if try_geographic {
        if let Some(ref_body) = spec.reference_body() {
            let fixed_spec = FrameSpec::BodyFixedRotating {
                reference_body: ref_body.to_string(),
            };
            if let Ok((fixed_ephem, _)) =
                super::engines::transform_frame_data(spice, &fixed_spec, ctx)
            {
                if let Some(gt) = super::groundtrack::compute_ground_track_terminator(
                    &fixed_ephem,
                    &fixed_spec,
                    n_times,
                    n_curve_points,
                ) {
                    return Some(gt);
                }
            }
        }
    }
    super::groundtrack::compute_ground_track_terminator(
        body_ephemeris,
        spec,
        n_times,
        n_curve_points,
    )
}

pub struct FrameService;

impl FrameService {
    pub fn execute(
        spice: Option<&dyn SpiceBackend>,
        spec: &FrameSpec,
        ctx: &FrameContext<'_>,
        n_curve_points: usize,
    ) -> LeibnizResult<FrameResult> {
        run_observed("frames.execute", || -> LeibnizResult<FrameResult> {
            let (body_ephemeris, trajectory_states) =
                super::engines::transform_frame_data(spice, spec, ctx)?;
            let ground_track_terminator = trajectory_states.as_ref().and_then(|states| {
                ground_track_terminator_for_frame(
                    spice,
                    spec,
                    ctx,
                    &body_ephemeris,
                    states.len(),
                    n_curve_points,
                )
            });
            Ok(FrameResult {
                body_ephemeris,
                trajectory_states,
                ground_track_terminator,
            })
        })
    }

    pub fn compute_ground_track(
        request: GroundTrackRequest,
    ) -> LeibnizResult<Option<super::groundtrack::GroundTrackTerminator>> {
        validate_len_limit(
            "ground-track n_times",
            request.n_times,
            MAX_GROUND_TRACK_TIMES,
        )?;
        validate_curve_points(request.n_curve_points)?;
        if !request.spec.capabilities().ground_track {
            return Err(LeibnizError::ValueError(format!(
                "frame '{}' does not support ground-track computation",
                request.spec.frame_type()
            )));
        }
        Ok(super::groundtrack::compute_ground_track_terminator(
            &request.body_ephemeris,
            &request.spec,
            request.n_times,
            request.n_curve_points,
        ))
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

        let frame_id = FrameId::parse(frame_type).ok_or_else(|| {
            let supported = FrameId::supported_ids().join("|");
            LeibnizError::ValueError(format!(
                "unknown frame_type '{}', expected {}",
                super::normalize_frame_type(frame_type),
                supported
            ))
        })?;
        if !frame_id.capabilities().flat_transform {
            let supported = FrameId::supported_flat_transform_ids().join("|");
            return Err(LeibnizError::ValueError(format!(
                "frame_type '{}' does not support flat position transforms; expected {}",
                frame_id.as_str(),
                supported
            )));
        }
        Ok(frame_id.descriptor().flat_transform.expect(
            "BUG: flat transform capability requires a flat transform implementation",
        )(positions_flat, ref_positions_flat, n_points))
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

    use super::{FrameService, GroundTrackRequest, transform_positions_flat};
    use crate::errors::LeibnizResult;
    use crate::frames::{FrameBody, FrameBundle, FrameContext, FrameParamValue, FrameSpec};
    use crate::spice::SpiceBackend;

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

    #[test]
    fn ground_track_request_rejects_frames_without_ground_track_capability() {
        let request = GroundTrackRequest {
            body_ephemeris: FrameBundle::new(vec![FrameBody {
                velocities: None,
                name: "sun".to_string(),
                positions: vec![[0.0, 0.0, 0.0]],
            }])
            .expect("bundle should be valid"),
            spec: FrameSpec::parse("sun_inertial", "", &HashMap::new()).expect("spec should parse"),
            n_times: 1,
            n_curve_points: 181,
        };
        let err = request
            .execute()
            .expect_err("sun_inertial should not expose ground-track computation");
        assert!(err.to_string().contains("does not support ground-track"));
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
        let spec = FrameSpec::parse("body_inertial", "earth", &HashMap::new()).unwrap();
        let ctx = FrameContext {
            body_ephemeris: &body_ephemeris,
            trajectory_states: Some(&trajectory_states),
            sample_times: None,
            trajectory_times: None,
        };

        let result =
            FrameService::execute(None, &spec, &ctx, 16).expect("frame transform should work");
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
        let spec = FrameSpec::parse("body_orbital_rotating", "earth", &HashMap::new()).unwrap();
        let ctx = FrameContext {
            body_ephemeris: &body_ephemeris,
            trajectory_states: None,
            sample_times: None,
            trajectory_times: None,
        };

        let result =
            FrameService::execute(None, &spec, &ctx, 16).expect("frame transform should work");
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
        let spec = FrameSpec::parse("body_fixed_rotating", "earth", &HashMap::new()).unwrap();
        let ctx = FrameContext {
            body_ephemeris: &body_ephemeris,
            trajectory_states: None,
            sample_times: None,
            trajectory_times: None,
        };

        let err = FrameService::execute(Some(&MockSpice), &spec, &ctx, 16)
            .expect_err("missing time context should fail");
        assert!(err.to_string().contains("sample_times"));
    }

    #[test]
    fn cr3bp_rotating_uses_explicit_primary_and_secondary_bodies() {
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
        let spec = FrameSpec::parse(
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
        };

        let result =
            FrameService::execute(None, &spec, &ctx, 16).expect("frame transform should work");
        let moon_positions = result
            .body_ephemeris
            .body_positions("moon")
            .expect("moon ephemeris should exist");
        assert!((moon_positions[1][0] - 2.0).abs() < 1e-12);
        assert!(moon_positions[1][1].abs() < 1e-12);
    }
}
