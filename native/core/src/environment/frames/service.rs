use std::collections::HashMap;

use super::{Frame, FrameContext, FrameParamValue, FrameResult, request::FrameRequest};
use crate::{runtime::context::Context, runtime::errors::LeibnizResult, analysis::observability::run_observed};

pub struct FrameService;

impl FrameService {
    /// Execute a frame transformation using the composable Frame type.
    pub(crate) fn execute(
        ctx: &Context<'_>,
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

    pub fn reframe_accel_diagnostics(
        ctx: &Context<'_>,
        frame_type: &str,
        reference_body: &str,
        frame_params: &HashMap<String, FrameParamValue>,
        sample_times: &[f64],
        diagnostics_list: &[Option<crate::dynamics::dynamics::perturbations::AccelDiagnostics>],
        reference_states: Option<&[Vec<f64>]>,
        reference_times: Option<&[f64]>,
    ) -> LeibnizResult<Vec<Option<crate::dynamics::dynamics::perturbations::AccelDiagnostics>>> {
        run_observed("frames.reframe_accel_diagnostics", || {
            let frame = Frame::parse(frame_type, reference_body, frame_params)?;
            let request = FrameRequest::from_frame(
                &frame,
                sample_times,
                None,
                None,
                reference_states.map(ToOwned::to_owned),
                reference_times.map(|times| times.to_vec()),
                ctx,
            )?;
            let frame_ctx = request.context();
            let batch_request = super::accel_reframe::BatchAccelReframeRequest {
                frame: &frame,
                body_ephemeris: frame_ctx.body_ephemeris,
                ephemeris_times: frame_ctx.trajectory.sample_times.unwrap_or(sample_times),
                diagnostics_list,
                reference_states: frame_ctx.reference.reference_states,
                reference_times: frame_ctx.reference.reference_times,
            };

            super::accel_reframe::batch_reframe_accel_diagnostics(ctx, &batch_request)
        })
    }

    pub fn reframe_constant_accel_diagnostics(
        ctx: &Context<'_>,
        diagnostics: &crate::dynamics::dynamics::perturbations::AccelDiagnostics,
        from_frame: &str,
        to_frame: &str,
        epoch_et: f64,
    ) -> LeibnizResult<crate::dynamics::dynamics::perturbations::AccelDiagnostics> {
        run_observed("frames.reframe_constant_accel_diagnostics", || {
            let from_axes = super::FrameAxes::from_spice_name(from_frame)?;
            let to_axes = super::FrameAxes::from_spice_name(to_frame)?;
            super::accel_reframe::reframe_accel_constant(
                ctx,
                diagnostics,
                &from_axes,
                &to_axes,
                epoch_et,
            )
        })
    }
}

#[cfg(test)]
mod tests {
    use std::collections::HashMap;

    use super::FrameService;
    use crate::{
        environment::bodies::BodyRegistry,
        runtime::context::Context,
        dynamics::dynamics::perturbations::AccelDiagnostics,
        runtime::errors::LeibnizResult,
        environment::frames::{Frame, FrameBody, FrameBundle, FrameContext},
        environment::spice::SpiceBackend,
    };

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

    fn domain_context() -> Context<'static> {
        let spice: &'static MockSpice = Box::leak(Box::new(MockSpice));
        let bodies: &'static BodyRegistry =
            Box::leak(Box::new(BodyRegistry::default_solar_system()));
        Context::new(spice, bodies)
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
        let domain_ctx = domain_context();
        let body_ephemeris = sample_ephemeris();
        let trajectory_states = vec![vec![2.0, 0.0, 0.0, 0.0, 0.0, 0.0]];
        let frame = Frame::parse("body_inertial", "earth", &HashMap::new()).unwrap();
        let ctx = FrameContext {
            body_ephemeris: &body_ephemeris,
            trajectory: crate::environment::frames::TrajectoryData {
                trajectory_states: Some(&trajectory_states),
                sample_times: None,
                trajectory_times: None,
            },
            reference: crate::environment::frames::ReferenceData {
                reference_states: None,
                reference_times: None,
            },
        };

        let result =
            FrameService::execute(&domain_ctx, &frame, &ctx).expect("frame transform should work");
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
        let domain_ctx = domain_context();
        let body_ephemeris = sample_ephemeris();
        let frame = Frame::parse("body_orbital_rotating", "earth", &HashMap::new()).unwrap();
        let ctx = FrameContext {
            body_ephemeris: &body_ephemeris,
            trajectory: crate::environment::frames::TrajectoryData {
                trajectory_states: None,
                sample_times: None,
                trajectory_times: None,
            },
            reference: crate::environment::frames::ReferenceData {
                reference_states: None,
                reference_times: None,
            },
        };

        let result =
            FrameService::execute(&domain_ctx, &frame, &ctx).expect("frame transform should work");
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
            trajectory: crate::environment::frames::TrajectoryData {
                trajectory_states: None,
                sample_times: None,
                trajectory_times: None,
            },
            reference: crate::environment::frames::ReferenceData {
                reference_states: None,
                reference_times: None,
            },
        };

        let bodies = BodyRegistry::new();
        let domain_ctx = Context::new(&MockSpice, &bodies);
        let err = FrameService::execute(&domain_ctx, &frame, &ctx)
            .expect_err("missing time context should fail");
        assert!(err.to_string().contains("sample_times"));
    }

    #[test]
    fn cr3bp_rotating_uses_explicit_primary_and_secondary_bodies() {
        use crate::environment::frames::FrameParamValue;
        let domain_ctx = domain_context();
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
            trajectory: crate::environment::frames::TrajectoryData {
                trajectory_states: None,
                sample_times: None,
                trajectory_times: None,
            },
            reference: crate::environment::frames::ReferenceData {
                reference_states: None,
                reference_times: None,
            },
        };

        let result =
            FrameService::execute(&domain_ctx, &frame, &ctx).expect("frame transform should work");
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

    #[test]
    fn reframe_accel_diagnostics_builds_frame_context_inside_service() {
        let domain_ctx = domain_context();
        let diagnostics = AccelDiagnostics {
            sample_times: vec![0.0],
            term_ids: vec!["total".to_string()],
            values_flat: vec![1.0, 2.0, 3.0],
        };

        let results = FrameService::reframe_accel_diagnostics(
            &domain_ctx,
            "sun_inertial",
            "sun",
            &HashMap::new(),
            &[0.0],
            &[Some(diagnostics.clone())],
            None,
            None,
        )
        .expect("service boundary should reframe diagnostics");

        let reframed = results[0].as_ref().expect("diagnostics should be present");
        assert_eq!(reframed.sample_times, diagnostics.sample_times);
        assert_eq!(reframed.term_ids, diagnostics.term_ids);
        assert_eq!(reframed.values_flat, diagnostics.values_flat);
    }

    #[test]
    fn reframe_constant_accel_diagnostics_parses_spice_axes_inside_service() {
        let domain_ctx = domain_context();
        let diagnostics = AccelDiagnostics {
            sample_times: vec![0.0],
            term_ids: vec!["total".to_string()],
            values_flat: vec![1.0, 0.0, 0.0],
        };

        let reframed = FrameService::reframe_constant_accel_diagnostics(
            &domain_ctx,
            &diagnostics,
            "J2000",
            "ECLIPJ2000",
            0.0,
        )
        .expect("constant service boundary should reframe diagnostics");

        assert_eq!(reframed.sample_times, diagnostics.sample_times);
        assert_eq!(reframed.term_ids, diagnostics.term_ids);
        assert_eq!(reframed.values_flat, diagnostics.values_flat);
    }
}
