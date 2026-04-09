use crate::{
    context::Context,
    coverage::{GroundTrack, GroundTrackRequest, GroundTrackService},
    errors::{LeibnizError, LeibnizResult},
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
            .or(request.scenario.central_body.as_ref())
            .ok_or_else(|| {
                LeibnizError::validation("coverage ground track requires a reference body")
            })?;
        let sample_times = request.trajectory.times();
        let body_names: Vec<&str> = request
            .scenario
            .body_ids
            .iter()
            .map(|body| body.as_str())
            .collect();
        let bundle = ctx
            .bodies()
            .build_frame_bundle(&body_names, sample_times, &ctx)?;
        let states = trajectory_states(&request.trajectory)?;

        GroundTrackService::compute(
            &ctx,
            reference_body.as_str(),
            &bundle,
            Some(&states),
            Some(sample_times),
            Some(sample_times),
        )
        .ok_or_else(|| LeibnizError::runtime("ground track computation returned no result"))
    }
}

fn trajectory_states(trajectory: &Trajectory) -> LeibnizResult<Vec<Vec<f64>>> {
    (0..trajectory.n_points())
        .map(|index| trajectory.state_at_index(index).map(|state| state.to_vec()))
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
        units::GravParam,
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

    fn two_body_scenario() -> crate::validation::Validated<ScenarioSpec> {
        ScenarioSpec::new(
            DynamicsSpec::TwoBody {
                mu: GravParam::new(398600.4418),
            },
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
}
