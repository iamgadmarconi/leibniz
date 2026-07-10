//! M2 cross-model integration tests: registry construction with a resolved
//! environment, attitude-only and coupled propagation over the M2 torque
//! stack through `prepare_dynamics`, fallible environment plumbing, and the
//! deterministic-replay (bit-identical rebuild) invariant.

use std::sync::Arc;

use super::{
    BodyAttitudeSnapshot, TorqueModel, TorqueModelConfig,
    build::build_torque_models,
    diagnostics::{TorqueDiagnosticsProvider, collect_torque_diagnostics},
    magnetic::MagneticTorque,
};
use crate::{
    dynamics::{
        attitude::{ReferenceOrbit, RigidBodySpec, rigid_body::RigidBodyDynamics},
        dynamics::{
            DynamicsRequest, ModelFactory, ModelSpec, PropagationDynamics,
            perturbations::{PerturbationStepContext, ephemeris::EphemerisProvider, srp::AU_KM},
            prepare_dynamics,
            providers::{
                EnvironmentQuery, ProviderWorldQuery, ResolvedDynamicsData, ResolvedEnvironment,
            },
        },
    },
    environment::{
        atmosphere::AtmosphereConfig,
        bodies::{BodyRegistry, CelestialBody},
        eclipse::EclipseModel,
        magnetics::{MagneticFieldConfig, build_magnetic_field},
    },
    math::numerics::quaternion::{Quat, quat_from_axis_angle, quat_norm, quat_normalize},
    mission::{attitude::MassProperties, scenario::BodyRegistryKey},
    runtime::{
        errors::LeibnizError,
        rigid_body_layout::RigidBodyLayout,
        state_layout::StateLayout,
        units::{AreaM2, BodyRadiusKm, GravitationalParameterKm3S2},
        validation::Validatable,
    },
};

const MU_EARTH_KM3_S2: f64 = 398600.4418;
const A_KM: f64 = 7000.0;

fn diag(a: f64, b: f64, c: f64) -> [[f64; 3]; 3] {
    [[a, 0.0, 0.0], [0.0, b, 0.0], [0.0, 0.0, c]]
}

fn mass_properties() -> MassProperties {
    MassProperties::new(diag(120.0, 100.0, 80.0), [0.0; 3]).expect("SPD inertia should build")
}

fn rigid_layout(coupled: bool) -> RigidBodyLayout {
    RigidBodyLayout::new(coupled, false, 0, 0).expect("layout should build")
}

/// Circular 7000 km LEO in the inertial xy-plane (mirrors the M1 service.rs
/// reference orbit).
fn circular_kepler() -> ReferenceOrbit {
    ReferenceOrbit::Kepler {
        mu_km3_s2: MU_EARTH_KM3_S2,
        r0_km: [A_KM, 0.0, 0.0],
        v0_km_s: [0.0, (MU_EARTH_KM3_S2 / A_KM).sqrt(), 0.0],
    }
}

fn two_body_spec() -> ModelSpec {
    ModelSpec::TwoBody {
        mu: GravitationalParameterKm3S2::new(MU_EARTH_KM3_S2)
            .expect("Earth gravitational parameter should be valid"),
    }
}

fn earth_body() -> CelestialBody {
    BodyRegistry::default_solar_system()
        .get("earth")
        .expect("earth should exist in the default catalog")
        .clone()
}

/// Fixed sun with explicit state samples covering the replay interval.
fn fixed_sun_provider() -> Arc<EphemerisProvider> {
    Arc::new(
        EphemerisProvider::new_with_state_samples(
            Arc::<[f64]>::from(vec![AU_KM, 0.0, 0.0, AU_KM, 0.0, 0.0]),
            Arc::<[f64]>::from(vec![0.0; 6]),
            Arc::<[f64]>::from(vec![0.0, 600.0]),
        )
        .expect("sun provider should build"),
    )
}

/// ResolvedEnvironment with a fixed sun provider (mirrors the service.rs
/// earth_environment_with_provider helper; no central-body ephemeris, so the
/// SRP torque treats the occulting body as the propagation origin exactly
/// like the force path).
fn sun_environment() -> ResolvedEnvironment {
    ResolvedEnvironment::new(
        ResolvedDynamicsData::TwoBody {
            mu: GravitationalParameterKm3S2::new(MU_EARTH_KM3_S2)
                .expect("Earth gravitational parameter should be valid"),
        },
        Some(earth_body()),
        Vec::new(),
        Some(fixed_sun_provider()),
        None,
        None,
    )
}

fn gravity_gradient_config() -> TorqueModelConfig {
    TorqueModelConfig::GravityGradient {
        mu_km3_s2: MU_EARTH_KM3_S2,
    }
}

const RESIDUAL_DIPOLE_A_M2: [f64; 3] = [1.5, -0.4, 0.8];

fn magnetic_field_config() -> MagneticFieldConfig {
    MagneticFieldConfig::Dipole {
        epoch_decimal_year: 2025.0,
        gmst0_rad: 0.0,
    }
}

fn magnetic_config() -> TorqueModelConfig {
    TorqueModelConfig::Magnetic {
        residual_dipole_b_a_m2: RESIDUAL_DIPOLE_A_M2,
        field: magnetic_field_config(),
    }
}

fn aero_config() -> TorqueModelConfig {
    TorqueModelConfig::Aero {
        body: BodyRegistryKey::new("earth").expect("body id should build"),
        cd: 2.2,
        area_m2: AreaM2::new(10.0),
        cp_offset_b_m: [0.4, -0.1, 0.25],
        body_radius_km: BodyRadiusKm::new(6378.0),
        omega_rad_s: [0.0, 0.0, 7.292_115_0e-5],
        atmosphere: AtmosphereConfig::exponential(3.614e-13, 700.0, 88.667),
    }
}

fn srp_config() -> TorqueModelConfig {
    TorqueModelConfig::Srp {
        occulting_body: BodyRegistryKey::new("earth").expect("body id should build"),
        cr: 1.2,
        area_m2: AreaM2::new(2.0),
        cp_offset_b_m: [0.3, -0.2, 0.5],
        occulting_body_radius_km: BodyRadiusKm::new(6378.0),
        sun_radius_km: BodyRadiusKm::new(696_340.0),
        eclipse_model: EclipseModel::Conical,
    }
}

/// Hand-rolled fixed-step RK4 (self-contained; mirrors the integrate helper
/// role in the service.rs test module). Returns `(times, states_flat)` with
/// one row per step boundary including both endpoints.
fn rk4_propagate(
    model: &dyn PropagationDynamics,
    y0: &[f64],
    t_end: f64,
    h: f64,
) -> (Vec<f64>, Vec<f64>) {
    let dim = model.dim();
    assert_eq!(
        y0.len(),
        dim,
        "initial state must match the model dimension"
    );
    let steps = (t_end / h).round() as usize;

    let rhs = |t: f64, y: &[f64]| -> Vec<f64> {
        let mut dy = vec![0.0; dim];
        model.rhs(t, y, &mut dy).expect("rhs should succeed");
        dy
    };

    let mut times = Vec::with_capacity(steps + 1);
    let mut states_flat = Vec::with_capacity((steps + 1) * dim);
    let mut y = y0.to_vec();
    times.push(0.0);
    states_flat.extend_from_slice(&y);

    for i in 0..steps {
        let t = i as f64 * h;
        let k1 = rhs(t, &y);
        let y2: Vec<f64> = y.iter().zip(&k1).map(|(v, k)| v + 0.5 * h * k).collect();
        let k2 = rhs(t + 0.5 * h, &y2);
        let y3: Vec<f64> = y.iter().zip(&k2).map(|(v, k)| v + 0.5 * h * k).collect();
        let k3 = rhs(t + 0.5 * h, &y3);
        let y4: Vec<f64> = y.iter().zip(&k3).map(|(v, k)| v + h * k).collect();
        let k4 = rhs(t + h, &y4);
        for j in 0..dim {
            y[j] += h / 6.0 * (k1[j] + 2.0 * k2[j] + 2.0 * k3[j] + k4[j]);
        }
        times.push((i + 1) as f64 * h);
        states_flat.extend_from_slice(&y);
    }
    (times, states_flat)
}

fn quat_row(states_flat: &[f64], dim: usize, index: usize) -> Quat {
    states_flat[index * dim..index * dim + 4]
        .try_into()
        .expect("quaternion block")
}

/// (4) The full M2 variant set builds through the registry against a resolved
/// environment carrying a fixed sun; term ids come back in config order.
#[test]
fn build_constructs_all_four_torque_models_with_environment() {
    let environment = sun_environment();
    let props = mass_properties();
    let configs = [
        gravity_gradient_config(),
        magnetic_config(),
        aero_config(),
        srp_config(),
    ];

    let models = build_torque_models(
        &configs,
        &props,
        Some(&environment as &dyn ProviderWorldQuery),
    )
    .expect("all four M2 torque models should build");
    let term_ids: Vec<&str> = models.iter().map(|model| model.term_id()).collect();
    assert_eq!(term_ids, ["gravity_gradient", "magnetic", "aero", "srp"]);
}

/// (5) Attitude-only propagation over a circular Kepler reference orbit with
/// a single magnetic torque: diagnostics declare exactly torque.magnetic.0,
/// every sample is finite, the quaternion norm drift stays at or below 1e-9
/// over 600 s, and the t = 0 sample matches a direct MagneticTorque
/// evaluation within 1e-12 relative.
#[test]
fn attitude_only_magnetic_torque_reports_diagnostics() {
    let props = mass_properties();
    let torques = build_torque_models(&[magnetic_config()], &props, None)
        .expect("magnetic torque should build without an environment");
    // Concrete construction: TorqueDiagnosticsProvider is not part of
    // PropagationDynamics, so the concrete RigidBodyDynamics type is needed
    // (M1 gotcha; mirrors the service.rs diagnostics test).
    let model = RigidBodyDynamics::attitude_only(
        &props,
        rigid_layout(false),
        torques,
        circular_kepler(),
        None,
        None,
    )
    .expect("attitude-only model should build");

    let q0 = quat_from_axis_angle([1.0, -2.0, 0.5], 0.9).expect("axis-angle quat");
    let y0 = [q0[0], q0[1], q0[2], q0[3], 0.01, -0.02, 0.005];
    let (times, states_flat) = rk4_propagate(&model, &y0, 600.0, 1.0);

    for (i, t) in times.iter().enumerate() {
        let drift = (quat_norm(quat_row(&states_flat, 7, i)) - 1.0).abs();
        assert!(
            drift <= 1.0e-9,
            "sample {i} (t = {t}): quaternion norm drift {drift:e} > 1e-9",
        );
    }

    let diagnostics = collect_torque_diagnostics(&model, &times, &states_flat, 7, times.len())
        .expect("torque diagnostics should collect");
    assert_eq!(diagnostics.term_ids(), &["torque.magnetic.0".to_string()]);
    assert_eq!(diagnostics.sample_times().len(), times.len());
    assert!(
        diagnostics
            .values_flat()
            .iter()
            .all(|value| value.is_finite()),
        "every torque diagnostics sample must be finite",
    );

    // t = 0 sample vs a direct MagneticTorque evaluation, 1e-12 relative.
    let direct = MagneticTorque::new(
        RESIDUAL_DIPOLE_A_M2,
        build_magnetic_field(&magnetic_field_config()).expect("field model should build"),
    )
    .expect("direct magnetic torque should build");
    let (r0_km, v0_km_s) = circular_kepler()
        .state_at(0.0)
        .expect("reference orbit state at t = 0");
    let snapshot = BodyAttitudeSnapshot {
        position_i_km: r0_km,
        velocity_i_km_s: v0_km_s,
        q_bi: quat_normalize(q0).expect("q0 should normalize"),
        omega_b_rad_s: [y0[4], y0[5], y0[6]],
    };
    let mut step = PerturbationStepContext::default();
    let expected = direct
        .torque_b_nm(0.0, &snapshot, &mut step)
        .expect("direct torque should evaluate")
        .torque_b_nm;
    assert!(
        expected.iter().any(|&component| component != 0.0),
        "test geometry must produce a nonzero magnetic torque",
    );
    for (k, &reference) in expected.iter().enumerate() {
        let actual = diagnostics.values_flat()[k];
        let err = (actual - reference).abs();
        assert!(
            err <= 1.0e-12 * reference.abs().max(1.0e-30),
            "t = 0 torque component {k}: actual {actual:e} vs direct {reference:e} \
             (err {err:e})",
        );
    }
}

/// (6) A coupled rigid-body request with the M2 torques [GravityGradient,
/// Srp, Aero] prepares through the service (dim 13, finite RHS at a LEO
/// state); a direct concrete construction with the same torques declares the
/// index-disambiguated channels in config order.
#[test]
fn coupled_rigid_body_with_all_m2_torques_prepares_through_service() {
    let props = mass_properties();
    let torques = vec![gravity_gradient_config(), srp_config(), aero_config()];
    let spec = RigidBodySpec {
        mass_properties: props.clone(),
        layout: rigid_layout(true),
        torques: torques.clone(),
        reference_orbit: None,
        actuators: None,
    };
    let request = DynamicsRequest::new(
        two_body_spec(),
        Some(Arc::new(sun_environment()) as Arc<dyn EnvironmentQuery>),
        Vec::new(),
        Vec::new(),
        StateLayout::RigidBody(rigid_layout(true)),
        Some(crate::environment::frames::InertialAxes::J2000),
    )
    .with_rigid_body(spec);
    let validated = Validatable::validate(request).expect("rigid-body request should validate");
    let prepared = prepare_dynamics(validated).expect("rigid-body request should prepare");

    assert_eq!(prepared.model.dim(), 13);
    // LEO coupled state: [r, v] ++ [1, 0, 0, 0] ++ omega.
    let y0 = [
        A_KM,
        0.0,
        0.0, // r, km
        0.0,
        7.546053287267,
        0.0, // v, km/s
        1.0,
        0.0,
        0.0,
        0.0, // q
        0.0,
        1.0e-3,
        2.0e-2, // omega, rad/s
    ];
    let mut dy = vec![0.0; 13];
    prepared
        .model
        .rhs(0.0, &y0, &mut dy)
        .expect("rhs should succeed");
    assert!(
        dy.iter().all(|value| value.is_finite()),
        "every RHS component must be finite: {dy:?}",
    );

    // Direct concrete construction (same torques) for the diagnostics
    // channels: torque.{term_id}.{index} in config order.
    let environment = sun_environment();
    let built = build_torque_models(
        &torques,
        &props,
        Some(&environment as &dyn ProviderWorldQuery),
    )
    .expect("torque models should build");
    let base = ModelFactory::build(&two_body_spec()).expect("two-body base should build");
    let concrete = RigidBodyDynamics::coupled(base, &props, rigid_layout(true), built, None, None)
        .expect("coupled model should build");
    let channels = concrete
        .declared_torque_terms()
        .expect("torque diagnostic terms should declare");
    assert_eq!(
        channels,
        vec![
            "torque.gravity_gradient.0".to_string(),
            "torque.srp.1".to_string(),
            "torque.aero.2".to_string(),
        ],
    );
}

/// (7) An attitude-only request carrying an Srp torque with environment None
/// fails preparation cleanly (validation error naming the missing resolved
/// environment; no panic).
#[test]
fn attitude_only_srp_without_environment_fails_cleanly() {
    let spec = RigidBodySpec {
        mass_properties: mass_properties(),
        layout: rigid_layout(false),
        torques: vec![srp_config()],
        reference_orbit: Some(circular_kepler()),
        actuators: None,
    };
    let request = DynamicsRequest::new(
        two_body_spec(),
        None,
        Vec::new(),
        Vec::new(),
        StateLayout::RigidBody(rigid_layout(false)),
        Some(crate::environment::frames::InertialAxes::J2000),
    )
    .with_rigid_body(spec);
    // The config is structurally valid; the missing environment surfaces at
    // preparation (torque build) time.
    let validated = Validatable::validate(request).expect("request should validate structurally");
    let err = match prepare_dynamics(validated) {
        Ok(_) => panic!("srp torque without an environment must fail preparation"),
        Err(err) => err,
    };
    assert!(
        matches!(err, LeibnizError::Validation(_)),
        "expected a validation error, got {err:?}",
    );
    assert!(
        err.to_string().contains("resolved environment"),
        "error must name the missing resolved environment: {err}",
    );
}

/// (8) Deterministic-replay invariant: building the four-model stack twice
/// from identical inputs yields bit-identical torques (f64::to_bits,
/// tolerance 0) at 3 fixed snapshots. M2 uses no RNG.
#[test]
fn torque_stack_is_bit_identical_across_rebuilds() {
    let environment = sun_environment();
    let props = mass_properties();
    let configs = [
        gravity_gradient_config(),
        magnetic_config(),
        aero_config(),
        srp_config(),
    ];
    let build = || {
        build_torque_models(
            &configs,
            &props,
            Some(&environment as &dyn ProviderWorldQuery),
        )
        .expect("torque stack should build")
    };
    let stack_a = build();
    let stack_b = build();
    assert_eq!(stack_a.len(), 4);
    assert_eq!(stack_b.len(), 4);

    let snapshots: [(f64, BodyAttitudeSnapshot); 3] = [
        (
            0.0,
            BodyAttitudeSnapshot {
                position_i_km: [6778.0, 0.0, 0.0],
                velocity_i_km_s: [0.0, 7.67, 0.0],
                q_bi: quat_from_axis_angle([0.2, -1.0, 0.4], 0.9).expect("quat"),
                omega_b_rad_s: [0.01, -0.02, 0.005],
            },
        ),
        (
            300.0,
            BodyAttitudeSnapshot {
                position_i_km: [6000.0, 2000.0, 3000.0],
                velocity_i_km_s: [0.5, 7.0, 1.5],
                q_bi: quat_from_axis_angle([1.0, 0.7, -0.3], -1.3).expect("quat"),
                omega_b_rad_s: [0.0, 1.0e-3, 2.0e-2],
            },
        ),
        (
            600.0,
            BodyAttitudeSnapshot {
                position_i_km: [-500.0, 6900.0, -1500.0],
                velocity_i_km_s: [-7.2, -0.5, 1.0],
                q_bi: quat_from_axis_angle([0.3, -0.5, 0.8], 2.4).expect("quat"),
                omega_b_rad_s: [-0.005, 0.015, -0.01],
            },
        ),
    ];

    for (snapshot_index, (t, snapshot)) in snapshots.iter().enumerate() {
        for (model_index, (model_a, model_b)) in stack_a.iter().zip(stack_b.iter()).enumerate() {
            let mut step_a = PerturbationStepContext::default();
            let mut step_b = PerturbationStepContext::default();
            let tau_a = model_a
                .torque_b_nm(*t, snapshot, &mut step_a)
                .expect("first torque stack should evaluate")
                .torque_b_nm;
            let tau_b = model_b
                .torque_b_nm(*t, snapshot, &mut step_b)
                .expect("second torque stack should evaluate")
                .torque_b_nm;
            for k in 0..3 {
                assert_eq!(
                    tau_a[k].to_bits(),
                    tau_b[k].to_bits(),
                    "snapshot {snapshot_index}, model {model_index} \
                     ({}), component {k}: {:e} vs {:e} must be bit-identical",
                    model_a.term_id(),
                    tau_a[k],
                    tau_b[k],
                );
            }
        }
    }
}
