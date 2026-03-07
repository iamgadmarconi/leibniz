use crate::errors::{LeibnizError, LeibnizResult};
use crate::observability::run_timed;
use crate::spice::SpiceBackend;
use tracing::{debug, info_span};

use super::{FrameBundle, FrameContext, FrameResult, FrameSpec, body_inertial, body_rotating};

pub const MAX_FRAME_TIME_SAMPLES: usize = 250_000;
pub const MAX_FRAME_TRAJECTORY_STATES: usize = 250_000;
pub const MAX_GROUND_TRACK_TIMES: usize = 250_000;
pub const MAX_GROUND_TRACK_CURVE_POINTS: usize = 721;

pub struct FrameRequest {
    body_ephemeris: FrameBundle,
    trajectory_states: Option<Vec<Vec<f64>>>,
    sample_times_et: Option<Vec<f64>>,
    trajectory_times_et: Option<Vec<f64>>,
}

impl FrameRequest {
    pub fn new(
        body_ephemeris: FrameBundle,
        trajectory_states: Option<Vec<Vec<f64>>>,
        sample_times_et: Option<Vec<f64>>,
        trajectory_times_et: Option<Vec<f64>>,
    ) -> LeibnizResult<Self> {
        let body_names = body_ephemeris.body_names();
        let n_times = body_names
            .first()
            .and_then(|name| body_ephemeris.body_positions(name))
            .map_or(0, |positions| positions.len());

        validate_len_limit("sample_times_et", n_times, MAX_FRAME_TIME_SAMPLES)?;
        if let Some(sample_times) = sample_times_et.as_ref() {
            validate_len_limit(
                "sample_times_et",
                sample_times.len(),
                MAX_FRAME_TIME_SAMPLES,
            )?;
            if sample_times.len() != n_times {
                return Err(LeibnizError::ValueError(format!(
                    "sample_times_et length {} does not match ephemeris length {}",
                    sample_times.len(),
                    n_times
                )));
            }
        }
        if let Some(states) = trajectory_states.as_ref() {
            validate_len_limit(
                "trajectory_states rows",
                states.len(),
                MAX_FRAME_TRAJECTORY_STATES,
            )?;
        }
        if let (Some(states), Some(traj_times)) =
            (trajectory_states.as_ref(), trajectory_times_et.as_ref())
        {
            validate_len_limit(
                "trajectory_times_et",
                traj_times.len(),
                MAX_FRAME_TRAJECTORY_STATES,
            )?;
            if traj_times.len() != states.len() {
                return Err(LeibnizError::ValueError(format!(
                    "trajectory_times_et length {} does not match trajectory_states length {}",
                    traj_times.len(),
                    states.len()
                )));
            }
        }

        Ok(Self {
            body_ephemeris,
            trajectory_states,
            sample_times_et,
            trajectory_times_et,
        })
    }

    pub fn body_names(&self) -> Vec<String> {
        self.body_ephemeris.body_names()
    }

    pub fn context(&self) -> FrameContext<'_> {
        FrameContext {
            body_ephemeris: &self.body_ephemeris,
            trajectory_states: self.trajectory_states.as_deref(),
            sample_times_et: self.sample_times_et.as_deref(),
            trajectory_times_et: self.trajectory_times_et.as_deref(),
        }
    }

    pub fn execute(
        &self,
        spice: Option<&dyn SpiceBackend>,
        spec: &FrameSpec,
        n_curve_points: usize,
    ) -> LeibnizResult<FrameResult> {
        validate_curve_points(n_curve_points)?;
        execute_frame(spice, spec, &self.context(), n_curve_points)
    }
}

pub struct GroundTrackRequest {
    pub body_ephemeris: FrameBundle,
    pub spec: FrameSpec,
    pub n_times: usize,
    pub n_curve_points: usize,
}

impl GroundTrackRequest {
    pub fn execute(self) -> LeibnizResult<Option<super::groundtrack::GroundTrackTerminator>> {
        validate_len_limit("ground-track n_times", self.n_times, MAX_GROUND_TRACK_TIMES)?;
        validate_curve_points(self.n_curve_points)?;
        if !self.spec.capabilities().ground_track {
            return Err(LeibnizError::ValueError(format!(
                "frame '{}' does not support ground-track computation",
                self.spec.frame_type()
            )));
        }
        Ok(super::groundtrack::compute_ground_track_terminator(
            &self.body_ephemeris,
            &self.spec,
            self.n_times,
            self.n_curve_points,
        ))
    }
}

pub fn execute_frame(
    spice: Option<&dyn SpiceBackend>,
    spec: &FrameSpec,
    ctx: &FrameContext<'_>,
    n_curve_points: usize,
) -> LeibnizResult<FrameResult> {
    run_timed(
        info_span!(
            "frames.execute",
            frame_type = spec.frame_type(),
            body_count = ctx.body_ephemeris.len(),
            has_trajectory = ctx.trajectory_states.is_some(),
            has_sample_times = ctx.sample_times_et.is_some(),
        ),
        || -> LeibnizResult<FrameResult> {
            let (body_ephemeris, trajectory_states) =
                super::engines::transform_frame_data(spice, spec, ctx)?;
            let ground_track_terminator = trajectory_states.as_ref().and_then(|states| {
                super::groundtrack::compute_ground_track_terminator(
                    &body_ephemeris,
                    spec,
                    states.len(),
                    n_curve_points,
                )
            });
            Ok(FrameResult {
                body_ephemeris,
                trajectory_states,
                ground_track_terminator,
            })
        },
        |elapsed_ms, outcome| {
            if let Ok(result) = outcome {
                debug!(
                    elapsed_ms,
                    output_body_count = result.body_ephemeris.len(),
                    output_trajectory_states = result.trajectory_states.as_ref().map_or(0, Vec::len),
                    has_ground_track = result.ground_track_terminator.is_some(),
                    "frame execution completed"
                );
            }
        },
    )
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

    let frame_id = super::FrameId::parse(frame_type).ok_or_else(|| {
        let supported = super::FrameId::supported_ids().join("|");
        LeibnizError::ValueError(format!(
            "unknown frame_type '{}', expected {}",
            super::normalize_frame_type(frame_type),
            supported
        ))
    })?;
    if !frame_id.capabilities().flat_transform {
        let supported = super::FrameId::supported_ids()
            .into_iter()
            .filter(|candidate| {
                super::FrameId::parse(candidate)
                    .map(|id| id.capabilities().flat_transform)
                    .unwrap_or(false)
            })
            .collect::<Vec<_>>()
            .join("|");
        return Err(LeibnizError::ValueError(format!(
            "frame_type '{}' does not support flat position transforms; expected {}",
            frame_id.as_str(),
            supported
        )));
    }

    match frame_id {
        super::FrameId::SunInertial => Ok(positions_flat.to_vec()),
        super::FrameId::BodyInertial => {
            Ok(body_inertial(positions_flat, ref_positions_flat, n_points))
        }
        super::FrameId::BodyOrbitalRotating => {
            Ok(body_rotating(positions_flat, ref_positions_flat, n_points))
        }
        super::FrameId::BodyFixedRotating | super::FrameId::Cr3bpRotating => {
            unreachable!("capability gate should reject unsupported flat-transform frame")
        }
    }
}

pub fn validate_len_limit(label: &str, len: usize, max: usize) -> LeibnizResult<()> {
    if len > max {
        return Err(LeibnizError::ValueError(format!(
            "{label} length {} exceeds the supported limit of {}",
            len, max
        )));
    }
    Ok(())
}

pub fn validate_curve_points(n_curve_points: usize) -> LeibnizResult<()> {
    if !(2..=MAX_GROUND_TRACK_CURVE_POINTS).contains(&n_curve_points) {
        return Err(LeibnizError::ValueError(format!(
            "n_curve_points must be in 2..={MAX_GROUND_TRACK_CURVE_POINTS}"
        )));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use std::collections::HashMap;

    use super::{GroundTrackRequest, execute_frame, transform_positions_flat};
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
                name: "sun".to_string(),
                positions: vec![[0.0, 0.0, 0.0]],
            }])
            .expect("bundle should be valid"),
            spec: FrameSpec::parse("sun_inertial", "", HashMap::new()).expect("spec should parse"),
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
