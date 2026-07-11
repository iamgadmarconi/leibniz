//! Trajectory-analysis adapters over canonical [`SimulationRun`] outputs.
//!
//! The comms engines still carry owned trajectory fields on their legacy
//! request shapes. This module keeps the new integration point spacecraft-run
//! centered: callers resolve trajectories by simulation object id and only
//! materialize owned trajectories at the comms request boundary.

use crate::{
    analysis::access::StateProvider,
    comms::{
        contacts::ContactRequest,
        network::link::LinkEnd,
        simulation::{CommsDataFlowRequest, ContactSource},
    },
    dynamics::{attitude::ReferenceOrbit, trajectory::Trajectory},
    environment::frames::Frame,
    mission::comms::CommsSubsystem,
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
    },
    simulation::{SimulationRun, SpacecraftRun},
};

struct RunReferenceOrbitProvider {
    orbit: ReferenceOrbit,
    epoch0_et: f64,
    frame: Frame,
    time_bounds: (f64, f64),
}

impl StateProvider for RunReferenceOrbitProvider {
    fn state_at(&self, epoch_et: f64, _ctx: &Context<'_>) -> LeibnizResult<[f64; 6]> {
        let (position_km, velocity_km_s) = self.orbit.state_at(epoch_et - self.epoch0_et)?;
        Ok([
            position_km[0],
            position_km[1],
            position_km[2],
            velocity_km_s[0],
            velocity_km_s[1],
            velocity_km_s[2],
        ])
    }

    fn frame(&self) -> Frame {
        self.frame.clone()
    }

    fn time_bounds(&self) -> (f64, f64) {
        self.time_bounds
    }
}

/// Run-scoped adapter for resolving canonical spacecraft trajectories by id.
///
/// Every trajectory exposed here is checked against its lane's validity
/// interval before it can become an analysis [`StateProvider`]. This is the
/// compatibility boundary for analysis engines whose request shapes still own
/// a [`Trajectory`]: execution truth always comes from [`SimulationRun`].
#[derive(Debug, Clone, Copy)]
pub struct SimulationRunTrajectoryAdapter<'run> {
    run: &'run SimulationRun,
}

impl<'run> SimulationRunTrajectoryAdapter<'run> {
    /// Create an adapter over one canonical simulation run.
    pub fn new(run: &'run SimulationRun) -> Self {
        Self { run }
    }

    /// Lookup a spacecraft run by canonical simulation object id.
    pub fn spacecraft_run(&self, spacecraft_id: &str) -> LeibnizResult<&'run SpacecraftRun> {
        self.run.spacecraft_by_id(spacecraft_id).ok_or_else(|| {
            LeibnizError::validation(format!(
                "simulation run has no spacecraft result with id '{spacecraft_id}'"
            ))
        })
    }

    /// Lookup the canonical trajectory for a spacecraft id.
    pub fn trajectory(&self, spacecraft_id: &str) -> LeibnizResult<&'run Trajectory> {
        let spacecraft = self.spacecraft_run(spacecraft_id)?;
        let trajectory = spacecraft
            .trajectory()
            .ok_or_else(|| {
                LeibnizError::validation(format!(
                    "simulation result '{spacecraft_id}' has no trajectory output; configure lane dynamics before running trajectory analysis"
                ))
            })?;
        let valid_until_s = spacecraft.valid_until_s().ok_or_else(|| {
            LeibnizError::runtime(format!(
                "simulation result '{spacecraft_id}' is not sealed and has no lane validity interval"
            ))
        })?;
        if trajectory
            .times()
            .iter()
            .any(|sample_time_s| *sample_time_s > valid_until_s)
        {
            return Err(LeibnizError::runtime(format!(
                "simulation result '{spacecraft_id}' contains trajectory samples after lane validity {valid_until_s} s"
            )));
        }
        Ok(trajectory)
    }

    /// Borrow a translational run trajectory as an access/comms
    /// [`StateProvider`]. Attitude-only reference-orbit lanes require
    /// [`Self::state_provider_with_epoch`] because their propagated trajectory
    /// stores rotational state.
    pub fn state_provider(&self, spacecraft_id: &str) -> LeibnizResult<&'run dyn StateProvider> {
        if self
            .spacecraft_run(spacecraft_id)?
            .reference_orbit()
            .is_some()
        {
            return Err(LeibnizError::validation(format!(
                "simulation result '{spacecraft_id}' has an attitude-only trajectory; use state_provider_with_epoch to resolve its run-retained reference orbit"
            )));
        }
        Ok(self.trajectory(spacecraft_id)? as &dyn StateProvider)
    }

    /// Materialize an owned state provider on an explicit epoch axis.
    ///
    /// Coupled/scenario lanes share the immutable buffers of the propagated
    /// run trajectory. Attitude-only lanes instead retain their declared
    /// reference orbit in [`SpacecraftRun`], because their propagated
    /// trajectory contains rotational state and cannot expose Cartesian
    /// translation. Both variants remain bounded by the executed lane span.
    pub fn state_provider_with_epoch(
        &self,
        spacecraft_id: &str,
        epoch0_et: f64,
    ) -> LeibnizResult<Box<dyn StateProvider>> {
        if !epoch0_et.is_finite() {
            return Err(LeibnizError::validation(format!(
                "simulation trajectory provider epoch0_et must be finite, got {epoch0_et}"
            )));
        }
        let spacecraft = self.spacecraft_run(spacecraft_id)?;
        let trajectory = self.trajectory(spacecraft_id)?;
        let (&first_s, &last_s) = trajectory
            .times()
            .first()
            .zip(trajectory.times().last())
            .ok_or_else(|| {
                LeibnizError::runtime(format!(
                    "simulation result '{spacecraft_id}' has an empty canonical trajectory"
                ))
            })?;
        let time_bounds = (epoch0_et + first_s, epoch0_et + last_s);
        if !time_bounds.0.is_finite() || !time_bounds.1.is_finite() {
            return Err(LeibnizError::validation(format!(
                "simulation trajectory provider epoch bounds must be finite, got {time_bounds:?}"
            )));
        }

        match spacecraft.reference_orbit() {
            Some(reference_orbit) => {
                reference_orbit.validate()?;
                let frame = match reference_orbit {
                    ReferenceOrbit::Sampled(sampled) => sampled.frame().clone(),
                    ReferenceOrbit::Kepler { .. } => trajectory.frame().clone(),
                };
                Ok(Box::new(RunReferenceOrbitProvider {
                    orbit: reference_orbit.clone(),
                    epoch0_et,
                    frame,
                    time_bounds,
                }))
            }
            None => Ok(Box::new(trajectory.clone().with_epoch_et(Some(epoch0_et)))),
        }
    }

    /// Fill an existing ground-contact request with a spacecraft trajectory from the run.
    ///
    /// This is the compatibility boundary for the current C2/C6 request shape:
    /// the canonical trajectory is borrowed for lookup and cloned only into the
    /// legacy owned `LinkBudgetRequest::trajectory` field.
    pub fn with_ground_contact_trajectory(
        &self,
        spacecraft_id: &str,
        mut request: ContactRequest,
    ) -> LeibnizResult<ContactRequest> {
        request.link.trajectory = self.trajectory(spacecraft_id)?.clone();
        Ok(request)
    }

    /// Fill a ground-source comms data-flow request from a spacecraft id.
    pub fn with_ground_source_trajectory(
        &self,
        spacecraft_id: &str,
        mut request: CommsDataFlowRequest,
    ) -> LeibnizResult<CommsDataFlowRequest> {
        let trajectory = self.trajectory(spacecraft_id)?.clone();
        match &mut request.source {
            ContactSource::Ground(contact) => {
                contact.link.trajectory = trajectory;
                Ok(request)
            }
            ContactSource::Relay(_) => Err(LeibnizError::validation(
                "with_ground_source_trajectory requires a Ground contact source; \
                 build relay/crosslink spacecraft ends with spacecraft_link_end",
            )),
        }
    }

    /// Build a trajectory-backed spacecraft link end from a spacecraft id.
    pub fn spacecraft_link_end(
        &self,
        spacecraft_id: &str,
        comms: CommsSubsystem,
    ) -> LeibnizResult<LinkEnd> {
        Ok(LinkEnd::SpacecraftAntenna {
            trajectory: self.trajectory(spacecraft_id)?.clone(),
            comms,
        })
    }
}

impl SimulationRun {
    /// Borrow this run through the canonical trajectory-analysis adapter.
    pub fn trajectory_analysis(&self) -> SimulationRunTrajectoryAdapter<'_> {
        SimulationRunTrajectoryAdapter::new(self)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        analysis::{access::AccessConfig, coverage::station::GroundStationSpec},
        comms::{
            contacts::ContactService,
            link::{budget::LinkDirection, pattern::GainPattern, service::LinkBudgetRequest},
            network::terminal::GroundTerminalSpec,
            simulation::CommsDataFlowService,
        },
        dynamics::{
            integrators::{IntegratorConfig, IntegratorMethod},
            propagation::{
                DiagnosticsOptions, EventOptions, NativeEventConfig, PropagationOptions,
            },
        },
        environment::{bodies::BodyRegistry, rf::RfPropagationConfig, spice::SpiceBackend},
        mission::{
            comms::{
                AntennaSpec, CommsSubsystem, Polarization, ReceiverNoise, ReceiverSpec,
                TransmitterSpec,
            },
            scenario::{BodyRegistryKey, DynamicsSpec, ScenarioSpec},
            spacecraft::{FrameSpec, PhysicalProperties, Spacecraft, SpacecraftState, TimeTag},
        },
        runtime::context::Context,
        simulation::{
            LaneDynamicsSpec, SimulatedObjectId, SimulatedSpacecraft, SimulationKernel,
            SimulationSpec,
        },
    };

    #[derive(Clone, Copy)]
    struct IdentitySpice;

    impl SpiceBackend for IdentitySpice {
        fn capabilities(&self) -> crate::environment::spice::SpiceCapabilities {
            crate::environment::spice::SpiceCapabilities::only(
                crate::environment::spice::SpiceCapability::EphemerisStates,
            )
            .with(crate::environment::spice::SpiceCapability::FrameTransforms)
        }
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
                "IdentitySpice does not provide ephemeris states",
            ))
        }
    }

    const SPACECRAFT_ID: &str = "sat-comms";

    fn context<'a>(spice: &'a IdentitySpice, bodies: &'a BodyRegistry) -> Context<'a> {
        Context::new(spice, bodies)
    }

    fn scenario() -> crate::runtime::validation::Validated<ScenarioSpec> {
        ScenarioSpec::new(
            DynamicsSpec::TwoBody,
            "J2000",
            Some(0.0),
            Some(BodyRegistryKey::new("earth").expect("earth id should be valid")),
            vec![BodyRegistryKey::new("earth").expect("earth id should be valid")],
            Vec::new(),
        )
        .expect("scenario should validate")
    }

    fn propagation_options() -> PropagationOptions {
        PropagationOptions::new(
            vec![0.0, 60.0, 120.0],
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

    fn spacecraft_model() -> Spacecraft {
        let physical = PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)
            .expect("physical properties should validate");
        Spacecraft::new(physical).expect("spacecraft should validate")
    }

    fn initial_state(position_km: [f64; 3], velocity_km_s: [f64; 3]) -> SpacecraftState {
        SpacecraftState::translational(
            TimeTag::EphemerisTime(0.0),
            FrameSpec::physical("J2000"),
            position_km,
            velocity_km_s,
        )
        .expect("initial state should validate")
    }

    fn simulated_spacecraft(
        id: &str,
        position_km: [f64; 3],
        velocity_km_s: [f64; 3],
    ) -> SimulatedSpacecraft {
        SimulatedSpacecraft::new(
            SimulatedObjectId::new(id).expect("id should validate"),
            spacecraft_model(),
            initial_state(position_km, velocity_km_s),
            Vec::new(),
            LaneDynamicsSpec::scenario(),
        )
        .expect("simulated spacecraft should validate")
    }

    fn run_unified_simulation_with_state(
        id: &str,
        position_km: [f64; 3],
        velocity_km_s: [f64; 3],
        ctx: Context<'_>,
    ) -> SimulationRun {
        let spec = SimulationSpec::new(
            scenario(),
            vec![simulated_spacecraft(id, position_km, velocity_km_s)],
            propagation_options(),
        )
        .expect("simulation spec should validate");
        SimulationKernel::run(spec, ctx, None).expect("simulation should run")
    }

    fn run_unified_simulation(ctx: Context<'_>) -> SimulationRun {
        run_unified_simulation_with_state(
            SPACECRAFT_ID,
            [6678.137, 0.0, 0.0],
            [0.0, 7.72585, 0.0],
            ctx,
        )
    }

    fn gaussian(peak_gain_dbi: f64) -> GainPattern {
        GainPattern::Gaussian {
            peak_gain_dbi,
            half_power_beamwidth_rad: 0.02,
        }
    }

    fn ground_terminal() -> GroundTerminalSpec {
        let station = GroundStationSpec::new("gs", 0.0, 0.0, 0.0, 0.0, "earth", 6378.137)
            .expect("test ground station should be valid");
        GroundTerminalSpec::new(station)
            .with_antennas(vec![
                AntennaSpec::new(
                    "dish",
                    [0.0, 0.0, 0.0],
                    [0.0, 0.0, 1.0],
                    [1.0, 0.0, 0.0],
                    gaussian(60.0),
                    Polarization::Rhcp,
                )
                .expect("ground antenna should build"),
            ])
            .expect("ground antennas should validate")
            .with_receivers(vec![
                ReceiverSpec::new(
                    "gs-rx",
                    "dish",
                    ReceiverNoise::SystemNoiseTemperature { temp_k: 100.0 },
                    0.0,
                )
                .expect("ground receiver should build"),
            ])
            .expect("ground receivers should validate")
    }

    fn spacecraft_comms() -> CommsSubsystem {
        CommsSubsystem::new()
            .with_antennas(vec![
                AntennaSpec::new(
                    "hga",
                    [0.0, 0.0, 1.0],
                    [0.0, 0.0, 1.0],
                    [1.0, 0.0, 0.0],
                    gaussian(40.0),
                    Polarization::Rhcp,
                )
                .expect("spacecraft antenna should build"),
            ])
            .expect("spacecraft antennas should validate")
            .with_transmitters(vec![
                TransmitterSpec::new("sc-tx", 8.425e9, 20.0, 1.5, "hga")
                    .expect("spacecraft transmitter should build"),
            ])
            .expect("spacecraft transmitters should validate")
    }

    fn placeholder_contact_request() -> ContactRequest {
        ContactRequest {
            link: LinkBudgetRequest {
                trajectory: run_placeholder_trajectory(),
                terminal: ground_terminal(),
                spacecraft_comms: spacecraft_comms(),
                direction: LinkDirection::Downlink,
                transmitter: "sc-tx".to_string(),
                receiver: "gs-rx".to_string(),
                bit_rate_bps: 2.0e6,
                required_ebn0_db: 4.4,
                time_span: (0.0, 120.0),
                sample_step_s: 60.0,
                rf_propagation: RfPropagationConfig::FreeSpaceOnly,
                central_mu_km3_s2: 0.0,
                modem: None,
            },
            closure_threshold_db: -1.0e6,
            access_config: AccessConfig::default(),
            attitude: None,
        }
    }

    fn run_placeholder_trajectory() -> Trajectory {
        let spice = IdentitySpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = context(&spice, &bodies);
        run_unified_simulation_with_state("placeholder", [8000.0, 0.0, 0.0], [0.0, 7.0, 0.0], ctx)
            .spacecraft_by_id("placeholder")
            .expect("placeholder should exist")
            .trajectory()
            .expect("placeholder trajectory should exist")
            .clone()
    }

    #[test]
    fn state_provider_returns_spacecraft_trajectory_from_unified_run() {
        let spice = IdentitySpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = context(&spice, &bodies);
        let run = run_unified_simulation(ctx);
        let provider = run
            .trajectory_analysis()
            .state_provider(SPACECRAFT_ID)
            .expect("spacecraft state provider should resolve");

        let state = provider
            .state_at(0.0, &context(&spice, &bodies))
            .expect("provider should sample the run trajectory");

        assert_eq!(&state[0..3], &[6678.137, 0.0, 0.0]);
    }

    #[test]
    fn ground_contact_analysis_uses_spacecraft_trajectory_from_unified_run() {
        let spice = IdentitySpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = context(&spice, &bodies);
        let run = run_unified_simulation(ctx);
        let request = run
            .trajectory_analysis()
            .with_ground_contact_trajectory(SPACECRAFT_ID, placeholder_contact_request())
            .expect("ground contact request should resolve the spacecraft trajectory");

        let result = ContactService::compute(request, &[], context(&spice, &bodies))
            .expect("contact analysis should consume the unified-run trajectory");

        assert!(
            (result.series[0].range_km - 300.0).abs() < 1.0e-9,
            "first contact sample should use the unified run trajectory, got range {} km",
            result.series[0].range_km
        );
    }

    #[test]
    fn comms_simulation_request_uses_spacecraft_trajectory_from_unified_run() {
        let spice = IdentitySpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = context(&spice, &bodies);
        let run = run_unified_simulation(ctx);
        let request = CommsDataFlowRequest {
            source: ContactSource::Ground(placeholder_contact_request()),
            generation: crate::comms::simulation::DataGenerationProfile::ConstantRate {
                rate_bps: 1000.0,
            },
            recorder: crate::mission::comms::RecorderSpec::new(1.0e9, 1.0e8)
                .expect("recorder should validate"),
            sim_step_s: None,
            overhead_efficiency: 1.0,
            power: None,
            spacecraft: None,
            schedule: None,
        };
        let request = run
            .trajectory_analysis()
            .with_ground_source_trajectory(SPACECRAFT_ID, request)
            .expect("comms request should resolve the spacecraft trajectory");

        let response = CommsDataFlowService::simulate(request, context(&spice, &bodies))
            .expect("comms data-flow should consume the unified-run trajectory");

        assert_eq!(response.summary.sample_count, 3);
    }

    #[test]
    fn missing_spacecraft_id_fails_loudly() {
        let spice = IdentitySpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = context(&spice, &bodies);
        let run = run_unified_simulation(ctx);

        let err = run
            .trajectory_analysis()
            .trajectory("unknown")
            .expect_err("unknown spacecraft id should fail");

        assert!(
            err.to_string()
                .contains("simulation run has no spacecraft result with id 'unknown'"),
            "unexpected error: {err}"
        );
    }
}
