use crate::{
    context::Context,
    coverage::{GroundTrack, GroundTrackRequest, GroundTrackService},
    dynamics::providers::ResolvedEnvironment,
    errors::{LeibnizError, LeibnizResult},
    frames::FrameOrigin,
    trajectory::Trajectory,
};

pub struct CoverageService;

impl CoverageService {
    pub fn ground_track(
        request: &GroundTrackRequest,
        ctx: Context<'_>,
    ) -> LeibnizResult<GroundTrack> {
        let reference_body = request
            .reference_body
            .as_ref()
            .or(request.scenario.central_body())
            .ok_or_else(|| {
                LeibnizError::validation("coverage ground track requires a reference body")
            })?;
        let scenario_epoch = request.scenario.epoch_et().ok_or_else(|| {
            LeibnizError::validation(
                "scenario-backed ground track requires scenario epoch_et to prepare a resolved environment",
            )
        })?;
        let trajectory_epoch = request
            .trajectory
            .metadata()
            .epoch_et
            .unwrap_or(scenario_epoch);
        let sample_times = request.trajectory.times();
        let resolve_times = [
            trajectory_epoch + sample_times[0] - scenario_epoch,
            trajectory_epoch + sample_times[sample_times.len() - 1] - scenario_epoch,
        ];
        let environment = ctx.resolve_environment_with_rotation_bodies(
            request.scenario.as_ref(),
            &resolve_times,
            std::iter::once(reference_body),
        )?;
        let body_fixed_states = trajectory_body_fixed_states(
            &request.trajectory,
            reference_body.as_str(),
            &environment,
            scenario_epoch,
            trajectory_epoch,
        )?;

        GroundTrackService::from_body_fixed(Some(&body_fixed_states))
            .ok_or_else(|| LeibnizError::runtime("ground track computation returned no result"))
    }
}

fn trajectory_body_fixed_states(
    trajectory: &Trajectory,
    reference_body: &str,
    environment: &ResolvedEnvironment,
    scenario_epoch: f64,
    trajectory_epoch: f64,
) -> LeibnizResult<Vec<Vec<f64>>> {
    if !trajectory.frame().is_inertial() {
        return Err(LeibnizError::validation(
            "coverage ground track requires an inertial trajectory frame",
        ));
    }

    let rotation_provider = environment
        .rotation_provider_by_name(reference_body)
        .ok_or_else(|| {
            LeibnizError::validation(format!(
                "coverage reference body '{}' is missing a resolved rotation provider",
                reference_body
            ))
        })?;

    let reference_origin = match &trajectory.frame().origin {
        FrameOrigin::CentralBody(name) if name.eq_ignore_ascii_case(reference_body) => None,
        FrameOrigin::CentralBody(name) => Some(name.as_str()),
        FrameOrigin::Sun => Some("sun"),
        FrameOrigin::Opaque(_) => {
            return Err(LeibnizError::validation(
                "coverage ground track does not support opaque trajectory origins",
            ));
        }
        FrameOrigin::SystemBarycenter { .. } => {
            return Err(LeibnizError::validation(
                "coverage ground track does not support barycentric trajectory origins",
            ));
        }
    };

    let reference_body_is_environment_origin = environment
        .central_body_id()
        .is_some_and(|body_id| body_id.as_str().eq_ignore_ascii_case(reference_body));

    (0..trajectory.n_points())
        .map(|index| {
            let relative_time = trajectory.times()[index];
            let absolute_epoch = trajectory_epoch + relative_time;
            let sample_time = absolute_epoch - scenario_epoch;
            let state = trajectory.state_at(relative_time)?;
            let (position, _) = state.translational_components()?;
            let mut inertial_position = [position[0], position[1], position[2]];

            if let Some(origin_body) = reference_origin {
                let origin_provider = environment.body_provider_by_name(origin_body).ok_or_else(|| {
                    LeibnizError::validation(format!(
                        "coverage trajectory origin '{}' is missing a resolved ephemeris provider",
                        origin_body
                    ))
                })?;
                let origin_position = origin_provider.position_at(sample_time);
                inertial_position = [
                    inertial_position[0] + origin_position[0],
                    inertial_position[1] + origin_position[1],
                    inertial_position[2] + origin_position[2],
                ];
            }

            if !reference_body_is_environment_origin {
                let reference_provider = environment
                    .body_provider_by_name(reference_body)
                    .ok_or_else(|| {
                        LeibnizError::validation(format!(
                            "coverage reference body '{}' is missing a resolved ephemeris provider",
                            reference_body
                        ))
                    })?;
                let reference_position = reference_provider.position_at(sample_time);
                inertial_position = [
                    inertial_position[0] - reference_position[0],
                    inertial_position[1] - reference_position[1],
                    inertial_position[2] - reference_position[2],
                ];
            }

            let body_fixed = rotation_provider.inertial_to_fixed(sample_time, &inertial_position);
            Ok(vec![body_fixed[0], body_fixed[1], body_fixed[2]])
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use crate::{
        bodies::BodyRegistry,
        context::Context,
        coverage::{CoverageService, GroundTrackRequest},
        dynamics::context::{StateLayout, UnitSystem},
        errors::{LeibnizError, LeibnizResult},
        scenario::{BodyId, DynamicsSpec, ScenarioSpec},
        spice::SpiceBackend,
        trajectory::{Frame, Trajectory, TrajectoryMetadata},
    };

    #[derive(Clone, Copy)]
    struct MockSpice;

    impl MockSpice {
        fn absolute_state(target: &str, et: f64) -> LeibnizResult<[f64; 6]> {
            let naif_id = target.parse::<i32>().map_err(|_| {
                LeibnizError::validation(format!(
                    "mock spice requires numeric NAIF ids, got '{target}'"
                ))
            })? as f64;
            Ok([
                naif_id * 10.0 + 1.0e-3 * et,
                naif_id * -5.0 + 2.0e-3 * et,
                naif_id * 2.5 - 5.0e-4 * et,
                1.0e-3,
                2.0e-3,
                -5.0e-4,
            ])
        }
    }

    #[derive(Clone, Copy)]
    struct CentralBodyOnlyBatchSpice;

    impl SpiceBackend for CentralBodyOnlyBatchSpice {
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
            Err(LeibnizError::validation(
                "coverage should consume prepared rotation providers instead of direct pxform calls",
            ))
        }

        fn pxform_batch(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            ets: &[f64],
        ) -> LeibnizResult<Vec<[[f64; 3]; 3]>> {
            Ok(vec![
                [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
                ets.len()
            ])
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
            Err(LeibnizError::validation(
                "coverage should not fall back to direct spkezr calls",
            ))
        }

        fn spkezr_batch(
            &self,
            target: &str,
            ets: &[f64],
            _frame: &str,
            _abcorr: &str,
            observer: &str,
        ) -> LeibnizResult<Vec<[f64; 6]>> {
            if observer != "399" {
                return Err(LeibnizError::validation(format!(
                    "prepared coverage runtime should stay central-body-relative, got observer {observer}"
                )));
            }
            ets.iter()
                .map(|&et| {
                    let target_state = MockSpice::absolute_state(target, et)?;
                    let observer_state = MockSpice::absolute_state(observer, et)?;
                    Ok([
                        target_state[0] - observer_state[0],
                        target_state[1] - observer_state[1],
                        target_state[2] - observer_state[2],
                        target_state[3] - observer_state[3],
                        target_state[4] - observer_state[4],
                        target_state[5] - observer_state[5],
                    ])
                })
                .collect()
        }
    }

    impl SpiceBackend for MockSpice {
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
            target: &str,
            et: f64,
            _frame: &str,
            _abcorr: &str,
            observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            let target_state = Self::absolute_state(target, et)?;
            let observer_state = Self::absolute_state(observer, et)?;
            Ok([
                target_state[0] - observer_state[0],
                target_state[1] - observer_state[1],
                target_state[2] - observer_state[2],
                target_state[3] - observer_state[3],
                target_state[4] - observer_state[4],
                target_state[5] - observer_state[5],
            ])
        }
    }

    fn body(id: &str) -> BodyId {
        BodyId::new(id).expect("body id should build")
    }

    fn test_context() -> Context<'static> {
        let spice: &'static dyn SpiceBackend = Box::leak(Box::new(MockSpice));
        let bodies: &'static BodyRegistry =
            Box::leak(Box::new(BodyRegistry::default_solar_system()));
        Context::new(spice, bodies)
    }

    fn central_body_batch_context() -> Context<'static> {
        let spice: &'static dyn SpiceBackend = Box::leak(Box::new(CentralBodyOnlyBatchSpice));
        let bodies: &'static BodyRegistry =
            Box::leak(Box::new(BodyRegistry::default_solar_system()));
        Context::new(spice, bodies)
    }

    fn two_body_scenario() -> crate::validation::Validated<ScenarioSpec> {
        ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(body("earth")),
            vec![body("earth"), body("moon"), body("sun")],
            Vec::new(),
        )
        .expect("scenario should build")
    }

    fn sample_trajectory() -> Trajectory {
        Trajectory::new(
            vec![0.0, 60.0, 120.0],
            vec![
                7000.0, 0.0, 0.0, 0.0, 7.5, 0.0, 6990.0, 450.0, 0.0, -0.5, 7.4, 0.0, 6960.0, 900.0,
                0.0, -1.0, 7.3, 0.0,
            ],
            6,
            Frame::body_j2000("earth"),
            UnitSystem::DimensionalKm,
            TrajectoryMetadata {
                epoch_et: Some(0.0),
                state_layout: StateLayout::Translational6,
                accepted_steps: 2,
                rejected_steps: 0,
            },
            None,
        )
        .expect("trajectory should build")
    }

    #[test]
    fn coverage_service_uses_scenario_central_body_by_default() {
        let ctx = test_context();
        let request = GroundTrackRequest {
            scenario: two_body_scenario(),
            trajectory: sample_trajectory(),
            reference_body: None,
        };

        let track = CoverageService::ground_track(&request, ctx)
            .expect("scenario-backed ground track should compute");

        assert_eq!(track.sc_lat.len(), request.trajectory.n_points());
        assert_eq!(track.sc_lon.len(), request.trajectory.n_points());
        assert_eq!(track.sc_r.len(), request.trajectory.n_points());
    }

    #[test]
    fn coverage_service_uses_resolved_environment_body_handles() {
        let ctx = central_body_batch_context();
        let request = GroundTrackRequest {
            scenario: two_body_scenario(),
            trajectory: sample_trajectory(),
            reference_body: None,
        };

        let track = CoverageService::ground_track(&request, ctx).expect(
            "ground track should resolve once and consume prepared body providers relative to the scenario central body",
        );

        assert_eq!(track.sc_lat.len(), request.trajectory.n_points());
        assert_eq!(track.sc_lon.len(), request.trajectory.n_points());
        assert_eq!(track.sc_r.len(), request.trajectory.n_points());
    }
}
