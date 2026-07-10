//! AOCS component-kernel request (M4/M5/M6).
//!
//! `AocsComponentRunRequest` is an internal compiler vocabulary. The public
//! entry point is the unified spacecraft-centric simulation API.
//!
//! K5: FSW requests carry no truth seeds and no truth-segment integration
//! configuration; the lane dynamics component is the single writer of truth
//! and performs all truth integration. The request describes flight
//! software only (estimator, sensors, environment belief, guidance,
//! controller, allocators, cadence, seed).
//!
//! FROZEN conventions: scalar-first Hamilton quaternion `[qw, qx, qy, qz]`,
//! body-to-inertial; translational km, km/s; rotational SI units (rad,
//! rad/s, N*m*s); seeded RNG substreams derive from `seed` via
//! `math/rng.rs` only.

use super::super::{
    allocation::{CmgSteeringConfig, WheelAllocatorConfig},
    control::{ControllerConfig, MomentumManagerConfig},
    estimation::MekfConfig,
    fsw_control::{FswControlInputs, FswControlSpec},
    guidance::{GuidanceModeConfig, ModeTimeline, SlewConfig},
    sensors::{AocsEnvironmentSpec, SensorSuiteSpec},
};
use crate::{
    dynamics::attitude::RigidBodySpec,
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        validation::{Validatable, Validated},
    },
};

/// Validated executable input for one closed-loop ADCS component run.
///
/// FSW-only (K5): the request carries the estimator, sensor suite,
/// environment belief, guidance timeline, controller, allocators, control
/// cadence, and determinism seed. Truth initial state and truth integration
/// are lane properties (`LaneDynamicsSpec` plus the `SimulationSpec`
/// `PropagationOptions`), never request fields.
#[derive(Debug, Clone)]
pub(crate) struct AocsComponentRunRequest {
    /// Rigid-body plant specification (attitude-only layout): the FSW's
    /// knowledge of the vehicle (actuator suites, layout) used for
    /// allocation and estimation. Truth dynamics live on the lane.
    pub rigid_body: RigidBodySpec,
    /// Simulation start time, seconds.
    pub t_start_s: f64,
    /// Control tick length, seconds.
    pub control_dt_s: f64,
    /// Number of control ticks to run.
    pub tick_count: usize,
    /// Estimator configuration.
    pub estimator: EstimatorConfig,
    /// Sensor suite specification (the `Default` empty suite means no
    /// sensors, the M4-equivalent behavior).
    pub sensors: SensorSuiteSpec,
    /// AOCS environment specification (the `Default` all-`None` spec
    /// builds the null environment).
    pub environment: AocsEnvironmentSpec,
    /// Guidance mode timeline.
    pub guidance: ModeTimeline,
    /// Controller configuration.
    pub controller: ControllerConfig,
    /// Torque allocator configuration.
    pub allocator: WheelAllocatorConfig,
    /// Eigenaxis slew shaping configuration applied on guidance mode
    /// transitions (M6); `None` preserves the M5 instantaneous-reference
    /// behavior.
    pub slew: Option<SlewConfig>,
    /// CMG steering allocator configuration (M6): `Some` selects the CMG
    /// cluster as the PRIMARY torque actuator (at least 3 CMGs / gimbal
    /// states; reaction wheels become optional), `None` keeps the wheel
    /// pseudoinverse primary (at least 3 wheels).
    pub cmg_allocator: Option<CmgSteeringConfig>,
    /// Wheel momentum manager configuration (M6, MTQ/RCS desaturation);
    /// requires a non-empty wheel suite and at least one desaturation
    /// authority (MTQs plus an FSW environment field, or an RCS stage plus
    /// an RCS suite).
    pub momentum_manager: Option<MomentumManagerConfig>,
    /// Master determinism seed (all RNG substreams derive from it).
    pub seed: u64,
}

/// Estimator configuration: the explicit debug estimator, deliberately NOT
/// a `Default` so requests must name it (plan decision: closed-loop results
/// are never silently produced with perfect knowledge).
#[derive(Debug, Clone)]
pub enum EstimatorConfig {
    /// Perfect navigation (truth echoed as the estimate).
    PerfectNav,
    /// Multiplicative EKF (M5, `crate::adcs::estimation::mekf`).
    Mekf(MekfConfig),
}

impl EstimatorConfig {
    /// Structural validation of the estimator configuration.
    pub fn validate(&self) -> LeibnizResult<()> {
        match self {
            EstimatorConfig::PerfectNav => Ok(()),
            EstimatorConfig::Mekf(config) => config.validate(),
        }
    }
}

impl AocsComponentRunRequest {
    /// Compile the shared validated control policy consumed by both request
    /// validation and the private ADCS compiler.
    pub(crate) fn fsw_control_spec(&self) -> LeibnizResult<FswControlSpec> {
        FswControlSpec::compile(
            &self.rigid_body,
            FswControlInputs {
                control_dt_s: self.control_dt_s,
                tick_count: self.tick_count,
                estimator: &self.estimator,
                sensors: &self.sensors,
                environment: &self.environment,
                controller: &self.controller,
                allocator: &self.allocator,
                slew: self.slew.as_ref(),
                cmg_allocator: self.cmg_allocator.as_ref(),
                momentum_manager: self.momentum_manager.as_ref(),
                seed: self.seed,
            },
            "aocs component-run request",
        )
    }
}

impl Validatable for AocsComponentRunRequest {
    fn validate(self) -> LeibnizResult<Validated<Self>> {
        let fsw = self.fsw_control_spec()?;
        fsw.validate_time_grid(self.t_start_s, "aocs component-run request")?;

        if self.guidance.first_start_s() > self.t_start_s {
            return Err(LeibnizError::validation(format!(
                "aocs component-run request: guidance timeline first start {} s is \
                 after t_start_s {} s — a guidance mode must be active at every \
                 control tick",
                self.guidance.first_start_s(),
                self.t_start_s,
            )));
        }

        // Sun-consuming guidance pairing: SunPointing anywhere in the
        // timeline needs the environment's sun direction.
        if self.environment.sun.is_none()
            && self
                .guidance
                .entries()
                .iter()
                .any(|entry| matches!(entry.mode, GuidanceModeConfig::SunPointing { .. }))
        {
            return Err(LeibnizError::validation(
                "aocs component-run request: the guidance timeline contains a \
                 SunPointing mode but environment.sun is None — sun-pointing \
                 guidance needs the environment's sun direction",
            ));
        }

        Ok(Validated::new(self))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        adcs::{
            control::{
                BdotConfig, PdGains, RcsDesatConfig, ScriptedControllerConfig, ScriptedOutputKind,
            },
            estimation::InitialAttitude,
            guidance::ModeTimelineEntry,
        },
        dynamics::attitude::{
            ActuatorSuiteSpec, ReferenceOrbit, commands::MAX_ZOH_COMMAND_TICKS,
            torques::TorqueModelConfig,
        },
        environment::{eclipse::EclipseModel, magnetics::MagneticFieldConfig},
        math::numerics::quaternion::QUAT_IDENTITY,
        mission::{
            attitude::{
                CmgSpec, GyroSpec, MagnetometerSpec, MagnetorquerSpec, MassProperties,
                ReactionWheelSpec, StarTrackerSpec,
            },
            scenario::BodyRegistryKey,
            spacecraft::{FuelTank, PropulsionSystem, ThrusterSpec},
        },
        runtime::{
            rigid_body_layout::RigidBodyLayout,
            units::{AreaM2, BodyRadiusKm},
        },
    };

    const MU_EARTH_KM3_S2: f64 = 398600.4418;

    fn mass_properties() -> MassProperties {
        MassProperties::new(
            [[10.0, 0.0, 0.0], [0.0, 10.0, 0.0], [0.0, 0.0, 8.0]],
            [0.0; 3],
        )
        .expect("SPD inertia builds")
    }

    fn wheel(name: &str, axis: [f64; 3]) -> ReactionWheelSpec {
        ReactionWheelSpec::new(name, axis, 0.2, 50.0, 0.05).expect("wheel spec builds")
    }

    /// Body-axis wheel suite: x, y, z (then repeats for count > 3).
    fn suite(count: usize) -> ActuatorSuiteSpec {
        let axes = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        ActuatorSuiteSpec {
            reaction_wheels: (0..count)
                .map(|i| wheel(&format!("rw-{i}"), axes[i % 3]))
                .collect(),
            magnetorquers: Vec::new(),
            magnetic_field: None,
            rcs: None,
            cmgs: Vec::new(),
        }
    }

    fn kepler() -> ReferenceOrbit {
        ReferenceOrbit::Kepler {
            mu_km3_s2: MU_EARTH_KM3_S2,
            r0_km: [7000.0, 0.0, 0.0],
            v0_km_s: [0.0, (MU_EARTH_KM3_S2 / 7000.0).sqrt(), 0.0],
        }
    }

    fn rigid_body(wheels: u8) -> RigidBodySpec {
        RigidBodySpec {
            mass_properties: mass_properties(),
            layout: RigidBodyLayout::new(false, false, wheels, 0).expect("layout builds"),
            torques: Vec::new(),
            reference_orbit: Some(kepler()),
            actuators: Some(suite(wheels as usize)),
        }
    }

    fn timeline_at(start_s: f64) -> ModeTimeline {
        ModeTimeline::new(vec![ModeTimelineEntry {
            start_s,
            mode: GuidanceModeConfig::InertialHold {
                q_ri: QUAT_IDENTITY,
            },
        }])
        .expect("timeline builds")
    }

    fn base_request() -> AocsComponentRunRequest {
        AocsComponentRunRequest {
            rigid_body: rigid_body(3),
            t_start_s: 0.0,
            control_dt_s: 1.0,
            tick_count: 10,
            estimator: EstimatorConfig::PerfectNav,
            sensors: SensorSuiteSpec::default(),
            environment: AocsEnvironmentSpec::default(),
            guidance: timeline_at(0.0),
            controller: ControllerConfig::QuaternionFeedbackPd {
                gains: PdGains {
                    kp_nm_per_rad: [0.1; 3],
                    kd_nms_per_rad: [1.0; 3],
                },
            },
            allocator: WheelAllocatorConfig {
                null_space_unload_per_s: 0.0,
            },
            slew: None,
            cmg_allocator: None,
            momentum_manager: None,
            seed: 42,
        }
    }

    /// Assert the request is rejected with a validation error whose message
    /// contains every needle.
    fn expect_validation_containing(request: AocsComponentRunRequest, needles: &[&str]) {
        let err = match request.validate() {
            Ok(_) => panic!("request must be rejected"),
            Err(err) => err,
        };
        assert!(
            matches!(err, LeibnizError::Validation(_)),
            "expected LeibnizError::Validation, got {err:?}"
        );
        let msg = err.to_string();
        for needle in needles {
            assert!(
                msg.contains(needle),
                "error message {msg:?} does not contain {needle:?}"
            );
        }
    }

    #[test]
    fn well_formed_request_validates() {
        base_request().validate().expect("baseline validates");
    }

    #[test]
    fn srp_torque_config_rejected_without_environment() {
        let mut request = base_request();
        request.rigid_body.torques = vec![TorqueModelConfig::Srp {
            occulting_body: BodyRegistryKey::new("earth").expect("body id builds"),
            cr: 1.2,
            area_m2: AreaM2::new(2.0),
            cp_offset_b_m: [0.3, -0.2, 0.5],
            occulting_body_radius_km: BodyRadiusKm::new(6378.0),
            sun_radius_km: BodyRadiusKm::new(696_340.0),
            eclipse_model: EclipseModel::Conical,
        }];
        // The message must say the plumbing is deferred to a later
        // milestone — NOT promise it "arrives with the M7 transport
        // milestone" (M7 shipped without it).
        expect_validation_containing(request, &["Srp", "environment", "deferred"]);
    }

    /// Wheel suite plus a magnetorquer triad and its truth-side field.
    fn suite_with_mtqs(max_dipole_a_m2: f64) -> ActuatorSuiteSpec {
        let mut actuators = suite(3);
        let axes = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        actuators.magnetorquers = axes
            .iter()
            .enumerate()
            .map(|(i, &axis)| {
                MagnetorquerSpec::new(format!("mtq-{i}"), axis, max_dipole_a_m2)
                    .expect("mtq spec builds")
            })
            .collect();
        actuators.magnetic_field = Some(dipole_field());
        actuators
    }

    fn dipole_field() -> MagneticFieldConfig {
        MagneticFieldConfig::Dipole {
            epoch_decimal_year: 2025.0,
            gmst0_rad: 0.0,
        }
    }

    #[test]
    fn mtq_and_rcs_suites_are_allowed_in_attitude_only_truth() {
        // MTQs (with the mandatory truth-side field) validate.
        let mut with_mtqs = base_request();
        with_mtqs.rigid_body.actuators = Some(suite_with_mtqs(20.0));
        with_mtqs
            .validate()
            .expect("a magnetorquer suite validates in attitude-only truth");

        // Attitude-only RCS stays torque-only (M3 semantics) and validates.
        let mut with_rcs = base_request();
        let mut actuators = suite(3);
        actuators.rcs = Some(
            PropulsionSystem::new(
                vec![FuelTank::new("tank", 10.0).expect("tank builds")],
                vec![
                    ThrusterSpec::new("thr", [0.5, 0.0, 0.0], [1.0, 0.0, 0.0], 1.0, 220.0)
                        .expect("thruster builds"),
                ],
                vec![0],
            )
            .expect("propulsion system builds"),
        );
        with_rcs.rigid_body.actuators = Some(actuators);
        with_rcs
            .validate()
            .expect("an RCS suite validates in attitude-only truth");
    }

    #[test]
    fn bdot_requires_environment_field_and_magnetorquers() {
        let bdot = ControllerConfig::Bdot {
            config: BdotConfig {
                gain_a_m2_s_per_t: 2.0e6,
                filter_time_constant_s: 20.0,
            },
        };

        // No environment field: rejected naming the environment seam.
        let mut no_field = base_request();
        no_field.rigid_body.actuators = Some(suite_with_mtqs(20.0));
        no_field.controller = bdot.clone();
        expect_validation_containing(no_field, &["Bdot", "environment.magnetic_field"]);

        // Environment field but no magnetorquers: dipole unrealizable.
        let mut no_mtqs = base_request();
        no_mtqs.environment.magnetic_field = Some(dipole_field());
        no_mtqs.controller = bdot.clone();
        expect_validation_containing(no_mtqs, &["Bdot", "magnetorquer"]);

        // Both present: validates.
        let mut wired = base_request();
        wired.rigid_body.actuators = Some(suite_with_mtqs(20.0));
        wired.environment.magnetic_field = Some(dipole_field());
        wired.controller = bdot;
        wired
            .validate()
            .expect("a fully wired B-dot request validates");
    }

    /// Scripted controller config emitting the given output kind (trivial
    /// zero expressions; the pairing rule only reads the output kind).
    fn scripted_controller(output: ScriptedOutputKind) -> ControllerConfig {
        ControllerConfig::Scripted {
            config: ScriptedControllerConfig {
                tau_x: "0".to_string(),
                tau_y: "0".to_string(),
                tau_z: "0".to_string(),
                params: Vec::new(),
                output,
                integral_leak_per_s: 0.0,
                integral_limit_rad_s: 1.0,
                output_limit: [1.0; 3],
            },
        }
    }

    #[test]
    fn scripted_dipole_requires_magnetorquers() {
        // Dipole output with no magnetorquers: rejected naming the
        // magnetorquer requirement.
        let mut no_mtqs = base_request();
        no_mtqs.controller = scripted_controller(ScriptedOutputKind::Dipole);
        expect_validation_containing(no_mtqs, &["Scripted", "Dipole", "magnetorquer"]);

        // A script that provably does not read magnetic-field slots needs no
        // FSW environment field.
        let mut wired = base_request();
        wired.rigid_body.actuators = Some(suite_with_mtqs(20.0));
        wired.controller = scripted_controller(ScriptedOutputKind::Dipole);
        assert!(wired.environment.magnetic_field.is_none());
        wired
            .validate()
            .expect("a Scripted-Dipole request with suite magnetorquers validates");

        // BodyTorque output needs no magnetorquers at all.
        let mut torque = base_request();
        torque.controller = scripted_controller(ScriptedOutputKind::BodyTorque);
        torque
            .validate()
            .expect("a Scripted-BodyTorque request validates without magnetorquers");
    }

    #[test]
    fn scripted_magnetic_slot_dependency_requires_environment_field_at_preparation() {
        let mut request = base_request();
        let ControllerConfig::Scripted { mut config } =
            scripted_controller(ScriptedOutputKind::BodyTorque)
        else {
            unreachable!("helper returns scripted controller")
        };
        config.tau_x = "y[16]".to_string();
        request.controller = ControllerConfig::Scripted {
            config: config.clone(),
        };
        expect_validation_containing(
            request.clone(),
            &["Scripted", "y[16]..y[18]", "environment.magnetic_field"],
        );

        request.environment.magnetic_field = Some(dipole_field());
        request
            .validate()
            .expect("a scripted magnetic-slot reader with a configured field validates");
    }

    /// The scripted integral leak obeys the same discrete-stability bound
    /// as the allocator's null-space unload gain: leak*dt must stay below
    /// 2 or the per-tick update (1 - leak*dt) i + e*dt grows the stored
    /// integral instead of bleeding it.
    #[test]
    fn scripted_integral_leak_times_control_dt_at_or_above_two_rejected() {
        let scripted_with_leak = |leak_per_s: f64, control_dt_s: f64| {
            let mut request = base_request();
            request.control_dt_s = control_dt_s;
            let mut controller = scripted_controller(ScriptedOutputKind::BodyTorque);
            if let ControllerConfig::Scripted { config } = &mut controller {
                config.integral_leak_per_s = leak_per_s;
            }
            request.controller = controller;
            request
        };

        // leak 3.0 * dt 1.0 = 3 >= 2: rejected naming both fields.
        expect_validation_containing(
            scripted_with_leak(3.0, 1.0),
            &["integral_leak_per_s", "control_dt_s", "leak*dt"],
        );
        // leak 0.5 * dt 5.0 = 2.5 >= 2: the pairing (not either value
        // alone) is what must be rejected.
        expect_validation_containing(
            scripted_with_leak(0.5, 5.0),
            &["integral_leak_per_s", "control_dt_s"],
        );
        // leak 0.5 * dt 1.0 = 0.5 < 2: validates.
        scripted_with_leak(0.5, 1.0)
            .validate()
            .expect("a stable scripted leak/dt pairing validates");
    }

    /// Spanning RCS system: the first `count` thrusters of a 4-thruster
    /// fixture whose torque columns span three axes from count 3 up
    /// (geometry mirrored from the composite allocator tests).
    fn rcs_system(count: usize) -> PropulsionSystem {
        let thruster = |name: &str, position: [f64; 3], direction: [f64; 3]| {
            ThrusterSpec::new(name, position, direction, 10.0, 220.0).expect("thruster builds")
        };
        let all = vec![
            thruster("t1", [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
            thruster("t2", [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]),
            thruster("t3", [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]),
            thruster("t4", [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]),
        ];
        PropulsionSystem::new(
            vec![FuelTank::new("tank", 5.0).expect("tank builds")],
            all.into_iter().take(count).collect(),
            vec![0; count],
        )
        .expect("propulsion builds")
    }

    #[test]
    fn one_or_two_magnetorquers_rejected_at_the_request_boundary() {
        // The suite spec accepts any non-empty magnetorquer set, but
        // prepare() builds an MtqAllocator whenever ANY magnetorquers are
        // declared and three-axis dipole allocation needs at least 3: the
        // request boundary must reject the count, naming the field.
        let mut request = base_request();
        let mut actuators = suite(3);
        actuators.magnetorquers = vec![
            MagnetorquerSpec::new("mtq-x", [1.0, 0.0, 0.0], 20.0).expect("mtq builds"),
            MagnetorquerSpec::new("mtq-y", [0.0, 1.0, 0.0], 20.0).expect("mtq builds"),
        ];
        actuators.magnetic_field = Some(dipole_field());
        request.rigid_body.actuators = Some(actuators);
        expect_validation_containing(
            request,
            &["rigid_body.actuators.magnetorquers", "at least 3"],
        );
    }

    #[test]
    fn momentum_manager_rcs_stage_without_an_rcs_suite_rejected() {
        // MTQ authority is satisfied, so the authority OR passes — but an
        // RCS stage with no RCS suite would abort mid-run at the first
        // open desat window (the composite has no RcsAllocator for the
        // staged torque request).
        let mut request = base_request();
        request.rigid_body.actuators = Some(suite_with_mtqs(100.0));
        request.environment.magnetic_field = Some(dipole_field());
        request.momentum_manager = Some(MomentumManagerConfig {
            h_trigger_nms: 3.0,
            h_target_nms: 1.0,
            k_mtq_per_s: 0.002,
            rcs: Some(RcsDesatConfig { k_per_s: 0.01 }),
        });
        expect_validation_containing(request, &["momentum_manager.rcs", "actuators.rcs"]);
    }

    #[test]
    fn momentum_manager_rcs_stage_with_fewer_than_three_thrusters_rejected() {
        // An RCS desat stage needs three-axis torque authority: the
        // allocator prepare() builds requires at least 3 thrusters, so
        // the request boundary must reject the count, naming the field.
        let mut request = base_request();
        let mut actuators = suite(3);
        actuators.rcs = Some(rcs_system(2));
        request.rigid_body.actuators = Some(actuators);
        request.momentum_manager = Some(MomentumManagerConfig {
            h_trigger_nms: 3.0,
            h_target_nms: 1.0,
            k_mtq_per_s: 0.0,
            rcs: Some(RcsDesatConfig { k_per_s: 0.01 }),
        });
        expect_validation_containing(request, &["momentum_manager.rcs", "at least 3"]);
    }

    #[test]
    fn momentum_manager_positive_mtq_gain_without_suite_mtqs_rejected() {
        // RCS authority is satisfied, so the authority OR passes — but a
        // positive MTQ gain with no suite magnetorquers would merge a
        // desat dipole the composite cannot allocate the moment a window
        // opens with an FSW field sample present (the environment field
        // can exist independently, e.g. for a magnetometer).
        let mut request = base_request();
        let mut actuators = suite(3);
        actuators.rcs = Some(rcs_system(4));
        request.rigid_body.actuators = Some(actuators);
        request.environment.magnetic_field = Some(dipole_field());
        request.momentum_manager = Some(MomentumManagerConfig {
            h_trigger_nms: 3.0,
            h_target_nms: 1.0,
            k_mtq_per_s: 0.002,
            rcs: Some(RcsDesatConfig { k_per_s: 0.01 }),
        });
        expect_validation_containing(request, &["k_mtq_per_s", "magnetorquer"]);

        // Zeroing the gain makes it a valid RCS-only pairing.
        let mut rcs_only = base_request();
        let mut actuators = suite(3);
        actuators.rcs = Some(rcs_system(4));
        rcs_only.rigid_body.actuators = Some(actuators);
        rcs_only.momentum_manager = Some(MomentumManagerConfig {
            h_trigger_nms: 3.0,
            h_target_nms: 1.0,
            k_mtq_per_s: 0.0,
            rcs: Some(RcsDesatConfig { k_per_s: 0.01 }),
        });
        rcs_only
            .validate()
            .expect("an RCS-only momentum manager over a spanning suite validates");
    }

    #[test]
    fn momentum_manager_requires_wheels_and_an_authority() {
        let manager = MomentumManagerConfig {
            h_trigger_nms: 3.0,
            h_target_nms: 1.0,
            k_mtq_per_s: 0.002,
            rcs: None,
        };

        // MTQ authority (gain + suite MTQs + environment field): validates.
        let mut wired = base_request();
        wired.rigid_body.actuators = Some(suite_with_mtqs(100.0));
        wired.environment.magnetic_field = Some(dipole_field());
        wired.momentum_manager = Some(manager.clone());
        wired
            .validate()
            .expect("MTQ-authority momentum manager validates");

        // MTQs in the suite but NO environment field: no authority.
        let mut no_env_field = base_request();
        no_env_field.rigid_body.actuators = Some(suite_with_mtqs(100.0));
        no_env_field.momentum_manager = Some(manager.clone());
        expect_validation_containing(no_env_field, &["momentum_manager", "authority"]);

        // Environment field but no MTQs in the suite: no authority.
        let mut no_mtqs = base_request();
        no_mtqs.environment.magnetic_field = Some(dipole_field());
        no_mtqs.momentum_manager = Some(manager);
        expect_validation_containing(no_mtqs, &["momentum_manager", "authority"]);

        // An RCS stage config without an RCS suite: no authority. The MTQ
        // gain is zeroed, so the config itself needs the rcs stage.
        let mut rcs_config_only = base_request();
        rcs_config_only.momentum_manager = Some(MomentumManagerConfig {
            h_trigger_nms: 3.0,
            h_target_nms: 1.0,
            k_mtq_per_s: 0.0,
            rcs: Some(RcsDesatConfig { k_per_s: 0.01 }),
        });
        expect_validation_containing(rcs_config_only, &["momentum_manager", "authority"]);
    }

    #[test]
    fn momentum_manager_without_wheels_rejected() {
        // A CMG-only layout: momentum manager has no wheel momentum to
        // manage.
        let mut request = base_request();
        request.rigid_body.layout =
            RigidBodyLayout::new(false, false, 0, 4).expect("cmg layout builds");
        request.rigid_body.actuators = Some(cmg_suite(4));
        request.cmg_allocator = Some(CmgSteeringConfig {
            lambda0_n2m2s2: 0.01,
            singularity_measure_scale: 0.5,
        });
        request.momentum_manager = Some(MomentumManagerConfig {
            h_trigger_nms: 3.0,
            h_target_nms: 1.0,
            k_mtq_per_s: 0.002,
            rcs: None,
        });
        expect_validation_containing(request, &["momentum_manager", "wheel"]);
    }

    /// CMG-only actuator suite (pyramid geometry mirrored from
    /// `dynamics/attitude/composition.rs` tests).
    fn cmg_suite(count: usize) -> ActuatorSuiteSpec {
        ActuatorSuiteSpec {
            reaction_wheels: Vec::new(),
            magnetorquers: Vec::new(),
            magnetic_field: None,
            rcs: None,
            cmgs: (0..count)
                .map(|j| {
                    let psi = std::f64::consts::FRAC_PI_2 * j as f64;
                    let beta = 54.73_f64.to_radians();
                    CmgSpec::new(
                        format!("cmg-{j}"),
                        [beta.sin() * psi.cos(), beta.sin() * psi.sin(), beta.cos()],
                        [-psi.sin(), psi.cos(), 0.0],
                        5.0,
                        1.5,
                        None,
                    )
                    .expect("cmg spec builds")
                })
                .collect(),
        }
    }

    #[test]
    fn cmg_allocator_pairing_rules() {
        // cmg_allocator on a wheel-only layout (no gimbal states) rejected.
        let mut wheel_only = base_request();
        wheel_only.cmg_allocator = Some(CmgSteeringConfig {
            lambda0_n2m2s2: 0.01,
            singularity_measure_scale: 0.5,
        });
        expect_validation_containing(wheel_only, &["cmg_allocator", "gimbal"]);

        // A 4-CMG layout with the steering config validates, wheels absent
        // (the wheel primary rule is waived).
        let mut cmg_request = base_request();
        cmg_request.rigid_body.layout =
            RigidBodyLayout::new(false, false, 0, 4).expect("cmg layout builds");
        cmg_request.rigid_body.actuators = Some(cmg_suite(4));
        cmg_request.cmg_allocator = Some(CmgSteeringConfig {
            lambda0_n2m2s2: 0.01,
            singularity_measure_scale: 0.5,
        });
        cmg_request
            .validate()
            .expect("a wheel-free CMG request validates");
    }

    #[test]
    fn sun_pointing_timeline_without_environment_sun_rejected() {
        let mut request = base_request();
        request.guidance = ModeTimeline::new(vec![ModeTimelineEntry {
            start_s: 0.0,
            mode: GuidanceModeConfig::SunPointing {
                boresight_b: [1.0, 0.0, 0.0],
                secondary_b: [0.0, 1.0, 0.0],
            },
        }])
        .expect("timeline builds");
        expect_validation_containing(request, &["SunPointing", "environment.sun"]);
    }

    #[test]
    fn fewer_than_three_wheels_rejected() {
        let mut request = base_request();
        request.rigid_body = rigid_body(2);
        expect_validation_containing(request, &["at least 3", "got 2"]);
    }

    #[test]
    fn tick_count_bounds_rejected() {
        let mut zero = base_request();
        zero.tick_count = 0;
        expect_validation_containing(zero, &["tick_count", "at least 1"]);

        let mut oversized = base_request();
        oversized.tick_count = MAX_ZOH_COMMAND_TICKS + 1;
        expect_validation_containing(oversized, &["tick_count", "limit"]);
    }

    #[test]
    fn timeline_starting_after_t_start_rejected() {
        let mut request = base_request();
        request.guidance = timeline_at(10.0);
        expect_validation_containing(request, &["guidance timeline", "t_start_s"]);
    }

    #[test]
    fn unstable_null_space_unload_gain_rejected() {
        // k * dt = 2.5: the discrete null-space update (1 - k*dt) h grows.
        let mut unstable = base_request();
        unstable.control_dt_s = 5.0;
        unstable.allocator.null_space_unload_per_s = 0.5;
        expect_validation_containing(
            unstable,
            &["null_space_unload_per_s", "control_dt_s", "k*dt"],
        );

        // k * dt = 2 exactly: momentum flips sign forever, never bleeds.
        let mut marginal = base_request();
        marginal.control_dt_s = 1.0;
        marginal.allocator.null_space_unload_per_s = 2.0;
        expect_validation_containing(marginal, &["null_space_unload_per_s"]);

        // k * dt < 2 is stable and accepted.
        let mut stable = base_request();
        stable.control_dt_s = 1.0;
        stable.allocator.null_space_unload_per_s = 1.9;
        stable.validate().expect("stable unload gain validates");
    }

    fn gyro_at(rate_hz: f64) -> GyroSpec {
        GyroSpec::new("imu", rate_hz, 1.0e-4, 1.0e-6, 1.0e-4, None).expect("gyro spec builds")
    }

    fn mekf_config(initial_attitude: InitialAttitude) -> MekfConfig {
        MekfConfig {
            sigma_v_rad_per_sqrt_s: 1.0e-4,
            sigma_u_rad_per_s_per_sqrt_s: 1.0e-6,
            initial_attitude,
            sigma_att0_rad: 1.0e-2,
            sigma_bias0_rad_s: 1.0e-4,
            gate_chi2: None,
        }
    }

    #[test]
    fn gyro_rate_not_integer_multiple_of_control_rate_rejected() {
        // 33 Hz gyro at 10 Hz ticks: rate * control_dt_s = 3.3.
        let mut request = base_request();
        request.control_dt_s = 0.1;
        request.sensors.gyros = vec![gyro_at(33.0)];
        expect_validation_containing(request, &["gyro 'imu'", "33", "integer"]);

        // 1010x the control rate: integer but above the multiplicity cap.
        let mut oversized = base_request();
        oversized.control_dt_s = 0.1;
        oversized.sensors.gyros = vec![gyro_at(10_100.0)];
        expect_validation_containing(oversized, &["gyro 'imu'", "maximum"]);
    }

    #[test]
    fn non_gyro_rate_not_dividing_control_rate_rejected() {
        // 3 Hz star tracker at 10 Hz ticks: 1/(rate*dt) = 3.33...
        let mut request = base_request();
        request.control_dt_s = 0.1;
        request.sensors.star_trackers = vec![
            StarTrackerSpec::new("st", 3.0, QUAT_IDENTITY, 1.0e-4, 3.0e-4, 0.0, 0.0, 10.0)
                .expect("star tracker spec builds"),
        ];
        expect_validation_containing(request, &["star tracker 'st'", "divide"]);
    }

    #[test]
    fn magnetometer_without_magnetic_field_rejected() {
        let mut request = base_request();
        request.sensors.magnetometers = vec![
            MagnetometerSpec::new("mag", 1.0, 1.0e-7, [0.0; 3], None)
                .expect("magnetometer spec builds"),
        ];
        expect_validation_containing(request, &["magnetometer", "magnetic_field"]);
    }

    #[test]
    fn mekf_without_gyro_rejected() {
        let mut request = base_request();
        request.estimator =
            EstimatorConfig::Mekf(mekf_config(InitialAttitude::Quaternion(QUAT_IDENTITY)));
        expect_validation_containing(request, &["Mekf", "gyro"]);
    }

    #[test]
    fn triad_without_same_tick_vector_sources_rejected() {
        // A gyro alone cannot seed TRIAD.
        let mut request = base_request();
        request.sensors.gyros = vec![gyro_at(1.0)];
        request.estimator = EstimatorConfig::Mekf(mekf_config(InitialAttitude::Triad));
        expect_validation_containing(request, &["TRIAD", "same-tick"]);

        // A star tracker at the control rate (divisor 1) satisfies the
        // rule.
        let mut with_star = base_request();
        with_star.sensors.gyros = vec![gyro_at(1.0)];
        with_star.sensors.star_trackers = vec![
            StarTrackerSpec::new("st", 1.0, QUAT_IDENTITY, 1.0e-4, 3.0e-4, 0.0, 0.0, 10.0)
                .expect("star tracker spec builds"),
        ];
        with_star.estimator = EstimatorConfig::Mekf(mekf_config(InitialAttitude::Triad));
        with_star
            .validate()
            .expect("a divisor-1 star tracker enables TRIAD initialization");

        // A star tracker slower than the control rate (divisor 2) does
        // NOT satisfy it: it is not guaranteed at tick 0's boundary pair
        // partner cadence for later re-initialization semantics.
        let mut slow_star = base_request();
        slow_star.sensors.gyros = vec![gyro_at(1.0)];
        slow_star.sensors.star_trackers = vec![
            StarTrackerSpec::new("st", 0.5, QUAT_IDENTITY, 1.0e-4, 3.0e-4, 0.0, 0.0, 10.0)
                .expect("star tracker spec builds"),
        ];
        slow_star.estimator = EstimatorConfig::Mekf(mekf_config(InitialAttitude::Triad));
        expect_validation_containing(slow_star, &["TRIAD", "same-tick"]);
    }

    #[test]
    fn control_dt_below_time_grid_resolution_rejected() {
        // dt far below the ulp of t_start: tick times collapse bitwise.
        let mut collapsed = base_request();
        collapsed.t_start_s = 1.0e15;
        collapsed.control_dt_s = 1.0e-3;
        expect_validation_containing(collapsed, &["control_dt_s", "resolution"]);

        // dt barely above the ulp of t_start (0.125 at 1e15): distinct
        // times but an unresolvable sliver — the 4-ulp margin catches it.
        let mut sliver = base_request();
        sliver.t_start_s = 1.0e15;
        sliver.control_dt_s = 0.1;
        expect_validation_containing(sliver, &["control_dt_s", "resolution"]);

        // A comfortably resolvable dt at the same epoch is accepted.
        let mut fine = base_request();
        fine.t_start_s = 1.0e15;
        fine.control_dt_s = 10.0;
        fine.validate().expect("resolvable dt validates");

        // Overflowing grids are named explicitly (10 ticks of 1e308 s).
        let mut overflow = base_request();
        overflow.control_dt_s = 1.0e308;
        expect_validation_containing(overflow, &["overflows"]);
    }
}
