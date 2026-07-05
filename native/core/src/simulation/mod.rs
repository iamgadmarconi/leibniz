//! Unified spacecraft-centric simulation boundary.
//!
//! This module is the new public orchestration surface for simulation runs:
//! callers provide one [`SimulationSpec`] containing all modeled spacecraft,
//! and receive one [`SimulationRun`] with per-object telemetry. Domain engines
//! such as propagation, ADCS, and RPO remain implementation details behind this
//! boundary.

use std::{collections::HashSet, sync::Arc};

pub mod comms;
pub use comms::SimulationRunCommsAdapter;

use crate::{
    adcs::{AocsSimulationRequest, AocsSimulationResponse, AocsSimulationService},
    dynamics::{
        dynamics::perturbations::AccelDiagnostics,
        maneuvers::types::ManeuverPlan,
        propagation::{
            EventOutcome, ManeuverExecutionReport, PropagationOptions, PropagationRequest,
            PropagationService,
        },
        rpo::{RpoSimulationRequest, RpoSimulationResponse, RpoSimulationService},
        trajectory::Trajectory,
    },
    mission::{
        scenario::ScenarioSpec,
        spacecraft::{Spacecraft, SpacecraftState},
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        validation::{Validatable, Validated},
    },
};

/// Stable identifier for an object in a simulation run.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
pub struct SimulatedObjectId(String);

impl SimulatedObjectId {
    /// Create an object id, rejecting empty or whitespace-only values.
    pub fn new(value: impl Into<String>) -> LeibnizResult<Self> {
        let value = value.into();
        let trimmed = value.trim();
        if trimmed.is_empty() {
            return Err(LeibnizError::validation(
                "simulation object id must be non-empty",
            ));
        }
        Ok(Self(trimmed.to_string()))
    }

    /// Borrow the canonical string value.
    pub fn as_str(&self) -> &str {
        &self.0
    }
}

/// One spacecraft object modeled by a [`SimulationSpec`].
#[derive(Debug, Clone)]
pub struct SimulatedSpacecraft {
    id: SimulatedObjectId,
    spacecraft: Spacecraft,
    initial_state: SpacecraftState,
    maneuver_plan: ManeuverPlan,
    adcs: Option<AocsSimulationRequest>,
    rpo: Option<RpoSimulationRequest>,
}

impl SimulatedSpacecraft {
    /// Create a spacecraft entry for a unified simulation run.
    pub fn new(
        id: SimulatedObjectId,
        spacecraft: Spacecraft,
        initial_state: SpacecraftState,
    ) -> LeibnizResult<Self> {
        let object = Self {
            id,
            spacecraft,
            initial_state,
            maneuver_plan: ManeuverPlan::default(),
            adcs: None,
            rpo: None,
        };
        object.validate()?;
        Ok(object)
    }

    /// Attach an executable maneuver plan to this spacecraft's propagation.
    pub fn with_maneuver_plan(mut self, maneuver_plan: ManeuverPlan) -> LeibnizResult<Self> {
        maneuver_plan.clone().validate()?;
        self.maneuver_plan = maneuver_plan;
        self.validate()?;
        Ok(self)
    }

    /// Attach a closed-loop ADCS/AOCS simulation to this spacecraft.
    pub fn with_adcs(mut self, request: AocsSimulationRequest) -> LeibnizResult<Self> {
        request.clone().validate()?;
        self.adcs = Some(request);
        self.validate()?;
        Ok(self)
    }

    /// Attach a closed-loop RPO/guidance simulation to this spacecraft.
    pub fn with_rpo(mut self, request: RpoSimulationRequest) -> LeibnizResult<Self> {
        request.clone().validate()?;
        self.rpo = Some(request);
        self.validate()?;
        Ok(self)
    }

    /// Stable object id.
    pub fn id(&self) -> &SimulatedObjectId {
        &self.id
    }

    /// Canonical spacecraft model.
    pub fn spacecraft(&self) -> &Spacecraft {
        &self.spacecraft
    }

    /// Initial simulation state.
    pub fn initial_state(&self) -> &SpacecraftState {
        &self.initial_state
    }

    /// Maneuver plan executed during propagation for this spacecraft.
    pub fn maneuver_plan(&self) -> &ManeuverPlan {
        &self.maneuver_plan
    }

    /// ADCS/AOCS subsystem request, when this object includes attitude simulation.
    pub fn adcs(&self) -> Option<&AocsSimulationRequest> {
        self.adcs.as_ref()
    }

    /// RPO/guidance subsystem request, when this object includes RPO simulation.
    pub fn rpo(&self) -> Option<&RpoSimulationRequest> {
        self.rpo.as_ref()
    }

    fn validate(&self) -> LeibnizResult<()> {
        self.spacecraft.validate()?;
        self.initial_state.validate()?;
        self.maneuver_plan.clone().validate()?;
        if let Some(adcs) = &self.adcs {
            adcs.clone().validate()?;
        }
        if let Some(rpo) = &self.rpo {
            rpo.clone().validate()?;
        }
        Ok(())
    }

    fn into_parts(
        self,
    ) -> (
        SimulatedObjectId,
        Spacecraft,
        SpacecraftState,
        ManeuverPlan,
        Option<AocsSimulationRequest>,
        Option<RpoSimulationRequest>,
    ) {
        (
            self.id,
            self.spacecraft,
            self.initial_state,
            self.maneuver_plan,
            self.adcs,
            self.rpo,
        )
    }
}

/// Root simulation request over one scenario and one or more spacecraft.
#[derive(Debug, Clone)]
pub struct SimulationSpec {
    scenario: Arc<Validated<ScenarioSpec>>,
    spacecraft: Vec<SimulatedSpacecraft>,
    options: PropagationOptions,
}

impl SimulationSpec {
    /// Build a unified simulation spec.
    pub fn new(
        scenario: Validated<ScenarioSpec>,
        spacecraft: Vec<SimulatedSpacecraft>,
        options: PropagationOptions,
    ) -> LeibnizResult<Validated<Self>> {
        let spec = Self {
            scenario: Arc::new(scenario),
            spacecraft,
            options,
        };
        spec.validate()
    }

    /// Borrow the validated scenario.
    pub fn scenario(&self) -> &Validated<ScenarioSpec> {
        &self.scenario
    }

    /// Borrow modeled spacecraft entries.
    pub fn spacecraft(&self) -> &[SimulatedSpacecraft] {
        &self.spacecraft
    }

    /// Borrow shared propagation/run options.
    pub fn options(&self) -> &PropagationOptions {
        &self.options
    }

    fn into_parts(
        self,
    ) -> (
        Arc<Validated<ScenarioSpec>>,
        Vec<SimulatedSpacecraft>,
        PropagationOptions,
    ) {
        (self.scenario, self.spacecraft, self.options)
    }
}

impl Validatable for SimulationSpec {
    fn validate(self) -> LeibnizResult<Validated<Self>> {
        if self.spacecraft.is_empty() {
            return Err(LeibnizError::validation(
                "simulation spec requires at least one spacecraft",
            ));
        }

        let mut ids = HashSet::with_capacity(self.spacecraft.len());
        for object in &self.spacecraft {
            object.validate()?;
            if !ids.insert(object.id.as_str()) {
                return Err(LeibnizError::validation(format!(
                    "simulation spacecraft ids must be unique, got duplicate '{}'",
                    object.id.as_str()
                )));
            }
        }

        self.options.validate()?;
        Ok(Validated::new(self))
    }
}

/// Per-spacecraft telemetry emitted by a [`SimulationRun`].
#[derive(Debug, Clone)]
pub struct SpacecraftRun {
    id: SimulatedObjectId,
    trajectory: Trajectory,
    event: Option<EventOutcome>,
    maneuver_report: Option<ManeuverExecutionReport>,
    accel_diagnostics: Option<AccelDiagnostics>,
    adcs: Option<AocsSimulationResponse>,
    rpo: Option<RpoSimulationResponse>,
}

impl SpacecraftRun {
    /// Stable object id.
    pub fn id(&self) -> &SimulatedObjectId {
        &self.id
    }

    /// Propagated state trajectory for this object.
    pub fn trajectory(&self) -> &Trajectory {
        &self.trajectory
    }

    /// Propagation event outcome for this object, when requested and triggered.
    pub fn event(&self) -> Option<&EventOutcome> {
        self.event.as_ref()
    }

    /// Maneuver report for this object, when a plan was executed.
    pub fn maneuver_report(&self) -> Option<&ManeuverExecutionReport> {
        self.maneuver_report.as_ref()
    }

    /// Propagation acceleration diagnostics for this object, when requested.
    pub fn accel_diagnostics(&self) -> Option<&AccelDiagnostics> {
        self.accel_diagnostics.as_ref()
    }

    /// ADCS/AOCS telemetry for this object, when requested.
    pub fn adcs(&self) -> Option<&AocsSimulationResponse> {
        self.adcs.as_ref()
    }

    /// RPO/guidance telemetry for this object, when requested.
    pub fn rpo(&self) -> Option<&RpoSimulationResponse> {
        self.rpo.as_ref()
    }
}

/// Unified result of one simulation execution.
#[derive(Debug, Clone)]
pub struct SimulationRun {
    spacecraft: Vec<SpacecraftRun>,
}

impl SimulationRun {
    /// Per-spacecraft results in request order.
    pub fn spacecraft(&self) -> &[SpacecraftRun] {
        &self.spacecraft
    }

    /// Lookup a spacecraft result by id.
    pub fn spacecraft_by_id(&self, id: &str) -> Option<&SpacecraftRun> {
        self.spacecraft
            .iter()
            .find(|object| object.id.as_str() == id)
    }
}

/// Unified simulation orchestration service.
pub struct SimulationService;

impl SimulationService {
    /// Run a validated simulation spec.
    pub fn run(spec: Validated<SimulationSpec>, ctx: Context<'_>) -> LeibnizResult<SimulationRun> {
        let (scenario, spacecraft, options) = spec.into_inner().into_parts();
        let mut results = Vec::with_capacity(spacecraft.len());

        for object in spacecraft {
            let (id, spacecraft, initial_state, maneuver_plan, adcs, rpo) = object.into_parts();
            let request = PropagationRequest::new_shared(
                spacecraft,
                initial_state,
                scenario.clone(),
                options.clone(),
            )?
            .with_plan(maneuver_plan);
            let response = PropagationService::propagate(request, ctx)?;
            let adcs = adcs.map(AocsSimulationService::simulate).transpose()?;
            let rpo = rpo.map(RpoSimulationService::simulate).transpose()?;
            results.push(SpacecraftRun {
                id,
                trajectory: response.trajectory,
                event: response.event,
                maneuver_report: response.maneuver_report,
                accel_diagnostics: response.accel_diagnostics,
                adcs,
                rpo,
            });
        }

        Ok(SimulationRun {
            spacecraft: results,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        adcs::{
            AocsEnvironmentSpec, ControllerConfig, EstimatorConfig, GuidanceModeConfig,
            ModeTimeline, ModeTimelineEntry, PdGains, SensorSuiteSpec, WheelAllocatorConfig,
        },
        dynamics::{
            attitude::{ActuatorSuiteSpec, ReferenceOrbit, RigidBodySpec},
            integrators::{IntegratorConfig, IntegratorMethod},
            maneuvers::types::{ImpulsiveBurnSpec, ManeuverCommand, ManeuverPlan},
            propagation::{
                DiagnosticsOptions, EventOptions, NativeEventConfig, PropagationOptions,
            },
        },
        environment::{bodies::BodyRegistry, spice::SpiceBackend},
        math::numerics::quaternion::QUAT_IDENTITY,
        mission::{
            attitude::{MassProperties, ReactionWheelSpec},
            scenario::{BodyId, DynamicsSpec, ScenarioSpec},
            spacecraft::{FrameSpec, PhysicalProperties, Spacecraft, SpacecraftState, TimeTag},
        },
        runtime::{
            context::Context,
            errors::{LeibnizError, LeibnizResult},
            rigid_body_layout::RigidBodyLayout,
        },
    };

    #[derive(Clone, Copy)]
    struct NoOpSpice;

    impl SpiceBackend for NoOpSpice {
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
            _target: &str,
            _et: f64,
            _frame: &str,
            _abcorr: &str,
            _observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            Err(LeibnizError::runtime(
                "NoOpSpice does not provide ephemeris states",
            ))
        }
    }

    fn earth_two_body_scenario() -> Validated<ScenarioSpec> {
        ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(BodyId::new("earth").expect("earth id should be valid")),
            vec![BodyId::new("earth").expect("earth id should be valid")],
            Vec::new(),
        )
        .expect("scenario should validate")
    }

    fn options() -> PropagationOptions {
        PropagationOptions::new(
            vec![0.0, 60.0],
            IntegratorConfig {
                method: IntegratorMethod::Dop853,
                order: 8,
                rtol: 1.0e-9,
                atol: 1.0e-9,
                max_step: 60.0,
                min_step: 1.0e-6,
                max_steps: 100_000,
            },
            NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
            DiagnosticsOptions::default(),
        )
        .expect("options should validate")
    }

    fn spacecraft(id: &str) -> SimulatedSpacecraft {
        let physical = PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)
            .expect("physical properties should validate");
        let spacecraft = Spacecraft::new(physical).expect("spacecraft should validate");
        let state = SpacecraftState::translational(
            TimeTag::EphemerisTime(0.0),
            FrameSpec::physical("J2000"),
            [6678.0, 0.0, 0.0],
            [0.0, 7.72585, 0.0],
        )
        .expect("initial state should validate");
        SimulatedSpacecraft::new(
            SimulatedObjectId::new(id).expect("id should validate"),
            spacecraft,
            state,
        )
        .expect("simulated spacecraft should validate")
    }

    fn adcs_request(tick_count: usize) -> AocsSimulationRequest {
        let mass_properties = MassProperties::new(
            [[10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 8.0]],
            [0.0; 3],
        )
        .expect("mass properties should validate");
        let axes = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        let actuators = ActuatorSuiteSpec {
            reaction_wheels: axes
                .iter()
                .enumerate()
                .map(|(index, &axis)| {
                    ReactionWheelSpec::new(format!("rw-{index}"), axis, 0.2, 50.0, 0.05)
                        .expect("reaction wheel should validate")
                })
                .collect(),
            magnetorquers: Vec::new(),
            magnetic_field: None,
            rcs: None,
            cmgs: Vec::new(),
        };
        AocsSimulationRequest {
            rigid_body: RigidBodySpec {
                mass_properties,
                layout: RigidBodyLayout::new(false, false, 3, 0)
                    .expect("rigid-body layout should validate"),
                torques: Vec::new(),
                reference_orbit: Some(ReferenceOrbit::Kepler {
                    mu_km3_s2: 398600.4418,
                    r0_km: [7000.0, 0.0, 0.0],
                    v0_km_s: [0.0, (398600.4418_f64 / 7000.0).sqrt(), 0.0],
                }),
                actuators: Some(actuators),
            },
            q0_bi: QUAT_IDENTITY,
            omega0_b_rad_s: [0.0; 3],
            wheel_momenta0_nms: vec![0.0; 3],
            t_start_s: 0.0,
            control_dt_s: 1.0,
            tick_count,
            estimator: EstimatorConfig::PerfectNav,
            sensors: SensorSuiteSpec::default(),
            environment: AocsEnvironmentSpec::default(),
            guidance: ModeTimeline::new(vec![ModeTimelineEntry {
                start_s: 0.0,
                mode: GuidanceModeConfig::InertialHold {
                    q_ri: QUAT_IDENTITY,
                },
            }])
            .expect("mode timeline should validate"),
            controller: ControllerConfig::QuaternionFeedbackPd {
                gains: PdGains {
                    kp_nm_per_rad: [0.0995, 0.0995, 0.0795],
                    kd_nms_per_rad: [1.99, 1.99, 1.59],
                },
            },
            allocator: WheelAllocatorConfig {
                null_space_unload_per_s: 0.0,
            },
            integrator: AocsSimulationRequest::default_integrator(),
            slew: None,
            cmg_allocator: None,
            momentum_manager: None,
            coupled: None,
            seed: 42,
        }
    }

    fn maneuver_plan() -> ManeuverPlan {
        ManeuverPlan::new(vec![ManeuverCommand::Impulsive(ImpulsiveBurnSpec::new(
            10.0,
            [0.0, 0.001, 0.0],
        ))])
        .expect("maneuver plan should validate")
        .into_inner()
    }

    #[test]
    fn simulation_spec_rejects_duplicate_spacecraft_ids() {
        let err = SimulationSpec::new(
            earth_two_body_scenario(),
            vec![spacecraft("sat-1"), spacecraft("sat-1")],
            options(),
        )
        .expect_err("duplicate ids must be rejected");

        assert!(
            err.to_string().contains("duplicate 'sat-1'"),
            "unexpected error: {err}"
        );
    }

    #[test]
    fn simulation_service_returns_per_spacecraft_trajectories_by_id() {
        let spec = SimulationSpec::new(
            earth_two_body_scenario(),
            vec![spacecraft("sat-1"), spacecraft("sat-2")],
            options(),
        )
        .expect("simulation spec should validate");

        let spice = NoOpSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let run = SimulationService::run(spec, ctx).expect("orbit-only simulation should run");

        assert_eq!(run.spacecraft().len(), 2);
        let sat_1 = run
            .spacecraft_by_id("sat-1")
            .expect("sat-1 result should be present");
        assert_eq!(sat_1.trajectory().n_points(), 2);
    }

    #[test]
    fn simulation_service_returns_propagation_and_adcs_outputs_under_one_object_id() {
        let spec = SimulationSpec::new(
            earth_two_body_scenario(),
            vec![
                spacecraft("sat-1")
                    .with_adcs(adcs_request(2))
                    .expect("adcs request should attach"),
            ],
            options(),
        )
        .expect("simulation spec should validate");

        let spice = NoOpSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let run = SimulationService::run(spec, ctx).expect("mixed simulation should run");

        let sat_1 = run
            .spacecraft_by_id("sat-1")
            .expect("sat-1 result should be present");
        assert_eq!(sat_1.trajectory().n_points(), 2);
        let adcs = sat_1.adcs().expect("sat-1 should include ADCS output");
        assert_eq!(adcs.telemetry.len(), 3);
        assert_eq!(adcs.nav.times_s.len(), 2);
    }

    #[test]
    fn simulation_service_executes_per_spacecraft_maneuver_plan() {
        let spec = SimulationSpec::new(
            earth_two_body_scenario(),
            vec![
                spacecraft("sat-burn")
                    .with_maneuver_plan(maneuver_plan())
                    .expect("maneuver plan should attach"),
            ],
            options(),
        )
        .expect("simulation spec should validate");

        let spice = NoOpSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let run = SimulationService::run(spec, ctx).expect("maneuver simulation should run");

        let sat = run
            .spacecraft_by_id("sat-burn")
            .expect("sat-burn result should be present");
        let report = sat
            .maneuver_report()
            .expect("maneuver report should be attached to spacecraft result");
        assert_eq!(sat.trajectory().n_points(), 2);
        assert_eq!(report.outcomes.len(), 1);
        assert!(report.executed_delta_v_mps > 0.0);
    }
}
