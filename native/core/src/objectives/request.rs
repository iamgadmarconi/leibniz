use super::types::{ManeuverObjective, ObjectiveConstraints, PlanningContext, SolverStrategy};
use crate::{
    context::Context,
    errors::LeibnizResult,
    maneuvers::types::ManeuverPlan,
    objectives::{ObjectivePlanner, PlanningService, types::PlanningResult},
    recipes::types::RecipeInfo,
    scenario::ScenarioSpec,
    spacecraft::{Spacecraft, SpacecraftState, TimeTag},
    validation::Validated,
};

/// Typed request boundary for objective-based maneuver planning.
#[derive(Debug, Clone)]
pub struct PlanningRequest {
    pub objective: ManeuverObjective,
    pub context: PlanningContext,
    pub constraints: ObjectiveConstraints,
    pub strategy: SolverStrategy,
    pub prior_plan: ManeuverPlan,
}

impl PlanningRequest {
    pub fn new(
        objective: ManeuverObjective,
        context: PlanningContext,
        constraints: ObjectiveConstraints,
        strategy: SolverStrategy,
        prior_plan: ManeuverPlan,
    ) -> Self {
        Self {
            objective,
            context,
            constraints,
            strategy,
            prior_plan,
        }
    }

    #[expect(clippy::too_many_arguments)]
    pub fn from_scenario_spec_with_spacecraft_state(
        objective: ManeuverObjective,
        constraints: ObjectiveConstraints,
        strategy: SolverStrategy,
        scenario: Validated<ScenarioSpec>,
        spacecraft: Spacecraft,
        initial_state: SpacecraftState,
        prior_plan: ManeuverPlan,
        ctx: Context<'_>,
    ) -> LeibnizResult<Self> {
        spacecraft.validate()?;
        initial_state.validate()?;

        let state_epoch = match initial_state.time {
            TimeTag::EphemerisTime(epoch)
            | TimeTag::RelativeSeconds(epoch)
            | TimeTag::Nondimensional(epoch) => Some(epoch),
        };
        let state = initial_state
            .to_state_vector()
            .try_into()
            .expect("translational state must have 6 elements");

        let context = PlanningService::prepare(
            &objective,
            &constraints,
            &scenario,
            state,
            state_epoch,
            &prior_plan,
            ctx,
        )?;

        Ok(Self::new(
            objective,
            context,
            constraints,
            strategy,
            prior_plan,
        ))
    }

    pub fn plan(&self) -> LeibnizResult<PlanningResult> {
        ObjectivePlanner::new().plan(
            &self.objective,
            &self.constraints,
            self.strategy,
            &self.context,
        )
    }

    pub fn list_available_recipes(&self) -> Vec<RecipeInfo> {
        ObjectivePlanner::new().list_available(&self.objective, &self.context)
    }
}

#[cfg(test)]
mod tests {
    use crate::{
        bodies::BodyRegistry,
        context::Context,
        errors::LeibnizResult,
        maneuvers::types::{
            BurnFrame, EventBodyRef, EventCondition, EventTrigger, ImpulsiveBurnSpec,
            ManeuverCommand, ManeuverPlan,
        },
        objectives::{
            CircularizeLocation, ManeuverObjective, ObjectiveConstraints, PlanningRequest,
            SolverStrategy, TimeWindow, WaitCondition,
        },
        scenario::{BodyId, DynamicsSpec, ScenarioSpec},
        spacecraft::{FrameSpec, PhysicalProperties, Spacecraft, SpacecraftState, TimeTag},
        spice::SpiceBackend,
    };

    #[derive(Clone, Copy)]
    struct StubSpice;

    impl StubSpice {
        fn absolute_state(target: &str, et: f64) -> LeibnizResult<[f64; 6]> {
            let naif_id = target.parse::<i32>().map_err(|_| {
                crate::errors::LeibnizError::validation(format!(
                    "stub spice requires numeric NAIF ids, got '{target}'"
                ))
            })? as f64;
            Ok([
                naif_id * 10.0 + naif_id * 1.0e-3 * et,
                naif_id * -5.0 + naif_id * 2.0e-3 * et,
                naif_id * 2.5 - naif_id * 5.0e-4 * et,
                naif_id * 1.0e-3,
                naif_id * 2.0e-3,
                -naif_id * 5.0e-4,
            ])
        }
    }

    impl SpiceBackend for StubSpice {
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

    fn context() -> Context<'static> {
        let spice: &'static StubSpice = Box::leak(Box::new(StubSpice));
        let bodies: &'static BodyRegistry =
            Box::leak(Box::new(BodyRegistry::default_solar_system()));
        Context::new(spice, bodies)
    }

    fn spacecraft() -> Spacecraft {
        Spacecraft::new(
            PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)
                .expect("physical properties should build"),
        )
        .expect("spacecraft should build")
    }

    fn state() -> SpacecraftState {
        SpacecraftState::from_state_vector(
            TimeTag::EphemerisTime(0.0),
            FrameSpec::physical("J2000"),
            vec![6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0],
        )
        .expect("state should build")
    }

    fn two_body_scenario() -> crate::validation::Validated<ScenarioSpec> {
        ScenarioSpec::new(
            DynamicsSpec::TwoBody {
                mu: crate::units::GravParam::new(398600.4418),
            },
            "J2000",
            Some(0.0),
            Some(BodyId::new("earth").expect("body id should build")),
            vec![BodyId::new("earth").expect("body id should build")],
            vec![],
        )
        .expect("scenario should build")
    }

    fn nbody_scenario() -> crate::validation::Validated<ScenarioSpec> {
        ScenarioSpec::new(
            DynamicsSpec::NBody,
            "J2000",
            Some(0.0),
            Some(BodyId::new("earth").expect("body id should build")),
            vec![
                BodyId::new("earth").expect("body id should build"),
                BodyId::new("moon").expect("body id should build"),
                BodyId::new("sun").expect("body id should build"),
            ],
            vec![],
        )
        .expect("scenario should build")
    }

    #[test]
    fn planning_request_builds_context_from_typed_scenario_and_spacecraft() {
        let request = PlanningRequest::from_scenario_spec_with_spacecraft_state(
            ManeuverObjective::Circularize {
                at: CircularizeLocation::Optimal,
            },
            ObjectiveConstraints::default(),
            SolverStrategy::Auto,
            two_body_scenario(),
            spacecraft(),
            state(),
            ManeuverPlan::default(),
            context(),
        )
        .expect("typed planning request should build");

        assert_eq!(request.context.state, [6678.0, 0.0, 0.0, 0.0, 7.72585, 0.0]);
        assert_eq!(request.context.epoch, 0.0);
        assert!((request.context.mu - 398600.4418).abs() < 1.0e-12);
        assert!(request.context.central_body_radius.is_some());
    }

    #[test]
    fn planning_request_advances_context_through_prior_burns() {
        let request = PlanningRequest::from_scenario_spec_with_spacecraft_state(
            ManeuverObjective::Circularize {
                at: CircularizeLocation::Optimal,
            },
            ObjectiveConstraints::default(),
            SolverStrategy::Auto,
            two_body_scenario(),
            spacecraft(),
            state(),
            ManeuverPlan::from_burns(vec![ImpulsiveBurnSpec::new(10.0, [0.0, 0.1, 0.0])]),
            context(),
        )
        .expect("typed planning request should build");

        assert!(request.context.epoch > 0.0);
    }

    #[test]
    fn planning_request_builds_body_ephemerides_for_nbody_scenarios() {
        let request = PlanningRequest::from_scenario_spec_with_spacecraft_state(
            ManeuverObjective::Circularize {
                at: CircularizeLocation::Optimal,
            },
            ObjectiveConstraints::default(),
            SolverStrategy::Auto,
            nbody_scenario(),
            spacecraft(),
            state(),
            ManeuverPlan::default(),
            context(),
        )
        .expect("typed planning request should build");

        assert!(request.context.body_ephemerides.is_some());
    }

    #[test]
    fn planning_request_prepares_time_varying_body_ephemerides_for_rendezvous_windows() {
        let request = PlanningRequest::from_scenario_spec_with_spacecraft_state(
            ManeuverObjective::Rendezvous {
                body: "moon".into(),
                window: TimeWindow {
                    earliest: 3_600.0,
                    latest: 86_400.0,
                },
            },
            ObjectiveConstraints::default(),
            SolverStrategy::Auto,
            nbody_scenario(),
            spacecraft(),
            state(),
            ManeuverPlan::default(),
            context(),
        )
        .expect("typed planning request should build");

        let moon = request
            .context
            .find_body("moon")
            .expect("prepared context should expose moon ephemeris");

        assert!(
            moon.times.len() > 1,
            "rendezvous planning should prepare a multi-epoch body table"
        );
        assert_eq!(moon.times.first().copied(), Some(0.0));
        assert!(
            moon.times.last().copied().unwrap_or_default() >= 86_400.0,
            "prepared body access should span the objective window"
        );
        assert_ne!(
            moon.position_at(0.0),
            moon.position_at(86_400.0),
            "body motion over the planning horizon must remain time-varying"
        );
    }

    #[test]
    fn planning_request_prepares_time_varying_body_ephemerides_for_flyby_windows() {
        let request = PlanningRequest::from_scenario_spec_with_spacecraft_state(
            ManeuverObjective::Flyby {
                body: "moon".into(),
                periapsis_km: 100.0,
                window: TimeWindow {
                    earliest: 7_200.0,
                    latest: 43_200.0,
                },
            },
            ObjectiveConstraints::default(),
            SolverStrategy::Auto,
            nbody_scenario(),
            spacecraft(),
            state(),
            ManeuverPlan::default(),
            context(),
        )
        .expect("typed planning request should build");

        let moon = request
            .context
            .find_body("moon")
            .expect("prepared context should expose moon ephemeris");

        assert!(
            moon.times.last().copied().unwrap_or_default() >= 43_200.0,
            "flyby planning should prepare body access through the arrival window"
        );
        assert_ne!(
            moon.state_at(7_200.0),
            moon.state_at(43_200.0),
            "flyby planning must not freeze body state at the request epoch"
        );
    }

    #[test]
    fn planning_request_prepares_time_varying_body_ephemerides_for_soi_waits() {
        let request = PlanningRequest::from_scenario_spec_with_spacecraft_state(
            ManeuverObjective::WaitFor {
                condition: WaitCondition::Event {
                    event: EventCondition::SoiEntry {
                        body: EventBodyRef::name("moon"),
                    },
                    occurrence: 1,
                },
            },
            ObjectiveConstraints::default(),
            SolverStrategy::Auto,
            nbody_scenario(),
            spacecraft(),
            state(),
            ManeuverPlan::default(),
            context(),
        )
        .expect("typed planning request should build");

        let moon = request
            .context
            .find_body("moon")
            .expect("prepared context should expose moon ephemeris");

        assert!(
            moon.times.len() > 1,
            "event-oriented planning should prepare time-varying body motion"
        );
        assert_ne!(
            moon.position_at(0.0),
            moon.position_at(moon.times.last().copied().unwrap_or_default()),
            "SOI searches must see body motion over the prepared planning horizon"
        );
    }

    #[test]
    fn planning_request_rejects_unresolved_event_triggered_prior_command() {
        let prior_plan = ManeuverPlan::new(vec![ManeuverCommand::Impulsive(
            ImpulsiveBurnSpec::event_triggered(
                EventTrigger {
                    condition: EventCondition::Apoapsis,
                    occurrence: 1,
                    window: None,
                    offset: 0.0,
                },
                [0.0, 0.1, 0.0],
                BurnFrame::Inertial,
            ),
        )])
        .expect("prior plan should build")
        .into_inner();

        let err = PlanningRequest::from_scenario_spec_with_spacecraft_state(
            ManeuverObjective::Circularize {
                at: CircularizeLocation::Optimal,
            },
            ObjectiveConstraints::default(),
            SolverStrategy::Auto,
            two_body_scenario(),
            spacecraft(),
            state(),
            prior_plan,
            context(),
        )
        .expect_err("unresolved prior commands should fail");

        assert!(err.to_string().contains("event-triggered"));
    }
}
