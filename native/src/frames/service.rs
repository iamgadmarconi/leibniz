use crate::errors::{LeibnizError, LeibnizResult};
use crate::spice::SpiceBackend;
use tracing::info_span;

use super::engines::body_fixed_rotating::BodyFixedRotatingEngine;
use super::engines::body_inertial::BodyInertialEngine;
use super::engines::body_orbital_rotating::BodyOrbitalRotatingEngine;
use super::engines::cr3bp_rotating::Cr3bpRotatingEngine;
use super::engines::sun_inertial::SunInertialEngine;
use super::engines::FrameEngine;
use super::groundtrack;
use super::{FrameBundle, FrameContext, FrameResult, FrameSpec};

pub fn execute_frame(
    spice: Option<&dyn SpiceBackend>,
    spec: &FrameSpec,
    ctx: &FrameContext<'_>,
    n_curve_points: usize,
) -> LeibnizResult<FrameResult> {
    let span = info_span!(
        "frames.execute",
        frame_type = spec.frame_type(),
        body_count = ctx.body_ephemeris.len(),
        has_trajectory = ctx.trajectory_states.is_some(),
        has_sample_times = ctx.sample_times_et.is_some(),
    );
    let _guard = span.enter();
    let (body_ephemeris, trajectory_states) = transform_frame_data(spice, spec, ctx)?;
    let ground_track_terminator = trajectory_states
        .as_ref()
        .and_then(|states| compute_ground_track(&body_ephemeris, spec, states.len(), n_curve_points));

    Ok(FrameResult {
        body_ephemeris,
        trajectory_states,
        ground_track_terminator,
    })
}

pub fn transform_frame_data(
    spice: Option<&dyn SpiceBackend>,
    spec: &FrameSpec,
    ctx: &FrameContext<'_>,
) -> LeibnizResult<(FrameBundle, Option<Vec<Vec<f64>>>)> {
    resolve_engine(spec).transform(spice, spec, ctx)
}

pub fn compute_ground_track(
    body_ephemeris: &FrameBundle,
    spec: &FrameSpec,
    n_times: usize,
    n_curve_points: usize,
) -> Option<groundtrack::GroundTrackTerminator> {
    if n_times == 0 {
        return None;
    }
    groundtrack::compute_ground_track_terminator(body_ephemeris, spec, n_times, n_curve_points)
}

fn resolve_engine(spec: &FrameSpec) -> &'static dyn FrameEngine {
    match spec.frame_id() {
        super::FrameId::SunInertial => &SunInertialEngine,
        super::FrameId::BodyInertial => &BodyInertialEngine,
        super::FrameId::BodyOrbitalRotating => &BodyOrbitalRotatingEngine,
        super::FrameId::BodyFixedRotating => &BodyFixedRotatingEngine,
        super::FrameId::Cr3bpRotating => &Cr3bpRotatingEngine,
    }
}

#[cfg(test)]
mod tests {
    use std::collections::HashMap;

    use super::*;
    use crate::frames::{FrameBody, FrameParamValue};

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
                name: "earth".to_string(),
                positions: vec![[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
            },
            FrameBody {
                name: "sun".to_string(),
                positions: vec![[0.0, 0.0, 0.0], [0.0, 0.0, 0.0]],
            },
            FrameBody {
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
        let spec = FrameSpec::parse("body_inertial", "earth", HashMap::new()).unwrap();
        let ctx = FrameContext {
            body_ephemeris: &body_ephemeris,
            trajectory_states: Some(&trajectory_states),
            sample_times_et: None,
            trajectory_times_et: None,
        };

        let result = execute_frame(None, &spec, &ctx, 16).expect("frame transform should work");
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
        let spec = FrameSpec::parse("body_orbital_rotating", "earth", HashMap::new()).unwrap();
        let ctx = FrameContext {
            body_ephemeris: &body_ephemeris,
            trajectory_states: None,
            sample_times_et: None,
            trajectory_times_et: None,
        };

        let result = execute_frame(None, &spec, &ctx, 16).expect("frame transform should work");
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
        let spec = FrameSpec::parse("body_fixed_rotating", "earth", HashMap::new()).unwrap();
        let ctx = FrameContext {
            body_ephemeris: &body_ephemeris,
            trajectory_states: None,
            sample_times_et: None,
            trajectory_times_et: None,
        };

        let err = execute_frame(Some(&MockSpice), &spec, &ctx, 16)
            .expect_err("missing time context should fail");
        assert!(err.to_string().contains("sample_times_et"));
    }

    #[test]
    fn cr3bp_rotating_uses_explicit_primary_and_secondary_bodies() {
        let body_ephemeris = FrameBundle::new(vec![
            FrameBody {
                name: "alpha".to_string(),
                positions: vec![[10.0, 0.0, 0.0], [10.0, 0.0, 0.0]],
            },
            FrameBody {
                name: "earth".to_string(),
                positions: vec![[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],
            },
            FrameBody {
                name: "moon".to_string(),
                positions: vec![[2.0, 0.0, 0.0], [0.0, 2.0, 0.0]],
            },
        ])
        .expect("bundle should be valid");
        let spec = FrameSpec::parse(
            "cr3bp_rotating",
            "",
            HashMap::from([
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
            sample_times_et: None,
            trajectory_times_et: None,
        };

        let result = execute_frame(None, &spec, &ctx, 16).expect("frame transform should work");
        let moon_positions = result
            .body_ephemeris
            .body_positions("moon")
            .expect("moon ephemeris should exist");
        assert!((moon_positions[1][0] - 2.0).abs() < 1e-12);
        assert!(moon_positions[1][1].abs() < 1e-12);
    }
}
