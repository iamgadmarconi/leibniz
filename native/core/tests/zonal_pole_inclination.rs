//! Regression gates for zonal gravity's frame contract.
//!
//! Zonal harmonics are evaluated on body-fixed axes. Propagated positions and
//! returned accelerations remain on the scenario's exact inertial axes, so the
//! resolved scenario-to-body-fixed transform must be applied in both
//! directions at the evaluation epoch. Catalog pole metadata must never
//! override that resolved transform: its historical coordinates were J2000
//! specific and tilted ECLIPJ2000 scenarios by the obliquity.
//!
//! Physical criterion (FROZEN re-baselining policy: physics, not bit-parity):
//! under a correctly-oriented J2 field the osculating inclination of a
//! circular 53 deg LEO only exhibits short-period oscillations of order
//! `J2 * sin(2i) ~ 0.06 deg` peak-to-peak; there is NO secular term. Two
//! orbits must therefore keep the sampled inclination inside a 0.1 deg band.
//! The companion test changes catalog pole metadata while keeping the
//! resolved transform fixed and proves that metadata cannot override it.

use std::sync::Arc;

use native_core::{
    dynamics::{
        dynamics::perturbations::{
            Perturbation, gravity::ZonalHarmonics, rotation::RotationProvider,
        },
        integrators::{IntegratorConfig, IntegratorMethod},
        propagation::{DiagnosticsOptions, EventOptions, NativeEventConfig, PropagationOptions},
    },
    environment::{
        bodies::BodyRegistry,
        frames::ecliptic::{eclipj2000_to_j2000_matrix, j2000_to_eclipj2000_matrix},
        spice::{SpiceBackend, SpiceCapabilities, SpiceCapability},
    },
    mission::{
        scenario::{
            BodyRegistryKey, DynamicsSpec, GravityPerturbationDecl, PerturbationSpec, ScenarioSpec,
        },
        spacecraft::{FrameSpec, PhysicalProperties, Spacecraft, SpacecraftState, TimeTag},
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        validation::Validated,
    },
    simulation::{
        LaneDynamicsSpec, SimulatedObjectId, SimulatedSpacecraft, Simulation, SimulationRun,
        SimulationSpec,
    },
};

const MU_EARTH_KM3_S2: f64 = 398600.4418;
const ORBIT_RADIUS_KM: f64 = 7000.0;
const INCLINATION_DEG: f64 = 53.0;

#[derive(Clone, Copy)]
enum RotationBehavior {
    Identity,
    Physical,
    Unavailable,
    Incompatible,
}

#[derive(Clone, Copy)]
struct TestSpice {
    behavior: RotationBehavior,
}

impl TestSpice {
    const fn identity() -> Self {
        Self {
            behavior: RotationBehavior::Identity,
        }
    }

    const fn physical() -> Self {
        Self {
            behavior: RotationBehavior::Physical,
        }
    }

    const fn unavailable() -> Self {
        Self {
            behavior: RotationBehavior::Unavailable,
        }
    }

    const fn incompatible() -> Self {
        Self {
            behavior: RotationBehavior::Incompatible,
        }
    }
}

fn multiply_matrices(lhs: [[f64; 3]; 3], rhs: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    std::array::from_fn(|row| {
        std::array::from_fn(|column| {
            (0..3)
                .map(|inner| lhs[row][inner] * rhs[inner][column])
                .sum()
        })
    })
}

fn rotate_vector(matrix: [[f64; 3]; 3], vector: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|row| {
        matrix[row][0] * vector[0] + matrix[row][1] * vector[1] + matrix[row][2] * vector[2]
    })
}

fn j2000_to_body_fixed(et: f64) -> [[f64; 3]; 3] {
    let (sin_angle, cos_angle) = (0.3 + 1.0e-3 * et).sin_cos();
    [
        [cos_angle, sin_angle, 0.0],
        [-sin_angle, cos_angle, 0.0],
        [0.0, 0.0, 1.0],
    ]
}

fn j2000_to_body_fixed_rate(et: f64) -> [[f64; 3]; 3] {
    let angular_rate = 1.0e-3;
    let (sin_angle, cos_angle) = (0.3 + angular_rate * et).sin_cos();
    [
        [-angular_rate * sin_angle, angular_rate * cos_angle, 0.0],
        [-angular_rate * cos_angle, -angular_rate * sin_angle, 0.0],
        [0.0, 0.0, 0.0],
    ]
}

fn state_transform(rotation: [[f64; 3]; 3], rate: [[f64; 3]; 3]) -> [[f64; 6]; 6] {
    std::array::from_fn(|row| {
        std::array::from_fn(|column| match (row < 3, column < 3) {
            (true, true) => rotation[row][column],
            (true, false) => 0.0,
            (false, true) => rate[row - 3][column],
            (false, false) => rotation[row - 3][column - 3],
        })
    })
}

impl SpiceBackend for TestSpice {
    fn capabilities(&self) -> SpiceCapabilities {
        SpiceCapabilities::only(SpiceCapability::FrameTransforms)
    }

    fn load_kernels(&self) -> LeibnizResult<()> {
        Ok(())
    }

    fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
        Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
    }

    fn pxform(&self, from: &str, to: &str, et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
        if to != "IAU_EARTH" {
            return Err(LeibnizError::runtime(format!(
                "test backend only provides transforms to IAU_EARTH, got '{to}'"
            )));
        }
        match self.behavior {
            RotationBehavior::Identity => Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]),
            RotationBehavior::Physical => {
                let j2000_to_fixed = j2000_to_body_fixed(et);
                match from {
                    "J2000" | "ICRF" => Ok(j2000_to_fixed),
                    "ECLIPJ2000" => Ok(multiply_matrices(
                        j2000_to_fixed,
                        eclipj2000_to_j2000_matrix(),
                    )),
                    other => Err(LeibnizError::runtime(format!(
                        "test backend has no transform from '{other}'"
                    ))),
                }
            }
            RotationBehavior::Unavailable => Err(LeibnizError::runtime(
                "scenario-to-body-fixed transform intentionally unavailable",
            )),
            RotationBehavior::Incompatible => {
                Ok([[2.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
            }
        }
    }

    fn sxform(&self, from: &str, to: &str, et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
        if to != "IAU_EARTH" {
            return Err(LeibnizError::runtime(format!(
                "test backend only provides transforms to IAU_EARTH, got '{to}'"
            )));
        }
        match self.behavior {
            RotationBehavior::Identity => Ok(state_transform(
                [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
                [[0.0; 3]; 3],
            )),
            RotationBehavior::Physical => {
                let rotation = j2000_to_body_fixed(et);
                let rate = j2000_to_body_fixed_rate(et);
                match from {
                    "J2000" | "ICRF" => Ok(state_transform(rotation, rate)),
                    "ECLIPJ2000" => {
                        let eclip_to_j2000 = eclipj2000_to_j2000_matrix();
                        Ok(state_transform(
                            multiply_matrices(rotation, eclip_to_j2000),
                            multiply_matrices(rate, eclip_to_j2000),
                        ))
                    }
                    other => Err(LeibnizError::runtime(format!(
                        "test backend has no transform from '{other}'"
                    ))),
                }
            }
            RotationBehavior::Unavailable => Err(LeibnizError::runtime(
                "scenario-to-body-fixed transform intentionally unavailable",
            )),
            RotationBehavior::Incompatible => Ok(state_transform(
                [[2.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
                [[0.0; 3]; 3],
            )),
        }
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
            "TestSpice does not provide ephemeris states",
        ))
    }
}

fn earth_j2_scenario(frame: &str) -> Validated<ScenarioSpec> {
    ScenarioSpec::new(
        DynamicsSpec::TwoBody,
        frame,
        Some(0.0),
        Some(BodyRegistryKey::new("earth").expect("earth id is valid")),
        vec![BodyRegistryKey::new("earth").expect("earth id is valid")],
        vec![PerturbationSpec::ZonalGravity(GravityPerturbationDecl {
            body: BodyRegistryKey::new("earth").expect("earth id is valid"),
            degree: 2,
        })],
    )
    .expect("J2 scenario validates")
}

/// Sampled osculating-inclination range (max - min, degrees) of a circular
/// 53 deg orbit propagated for two periods under the registry's J2 field.
fn two_orbit_inclination_range_deg(bodies: &BodyRegistry) -> f64 {
    let period_s = std::f64::consts::TAU * (ORBIT_RADIUS_KM.powi(3) / MU_EARTH_KM3_S2).sqrt();
    let t_end_s = 2.0 * period_s;
    let n_samples = 241_usize;
    let t_eval: Vec<f64> = (0..n_samples)
        .map(|k| t_end_s * k as f64 / (n_samples - 1) as f64)
        .collect();

    let v_circ = (MU_EARTH_KM3_S2 / ORBIT_RADIUS_KM).sqrt();
    let (sin_i, cos_i) = INCLINATION_DEG.to_radians().sin_cos();
    let state = SpacecraftState::translational(
        TimeTag::EphemerisTime(0.0),
        FrameSpec::physical("J2000"),
        [ORBIT_RADIUS_KM, 0.0, 0.0],
        [0.0, v_circ * cos_i, v_circ * sin_i],
    )
    .expect("translational state builds");
    let spacecraft =
        Spacecraft::new(PhysicalProperties::new(500.0, 10.0, 2.2, 1.2).expect("props build"))
            .expect("spacecraft builds");
    let options = PropagationOptions::new(
        t_eval,
        IntegratorConfig {
            method: IntegratorMethod::Dop853,
            order: 8,
            rtol: 1.0e-10,
            atol: 1.0e-10,
            max_step: 60.0,
            min_step: 1.0e-6,
            max_steps: 1_000_000,
        },
        NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
        DiagnosticsOptions::default(),
    )
    .expect("options validate");
    let object = SimulatedSpacecraft::from_dynamics(
        SimulatedObjectId::new("zonal-spacecraft").expect("object id should build"),
        spacecraft,
        state,
        LaneDynamicsSpec::scenario(),
    )
    .expect("zonal simulation lane should build");
    let spec = SimulationSpec::new(earth_j2_scenario("J2000"), vec![object], options)
        .expect("zonal simulation spec should build");

    let spice = TestSpice::identity();
    let ctx = Context::new(&spice, bodies);
    let run = Simulation::run(spec, ctx, None).expect("J2 simulation runs");

    let trajectory = run
        .trajectory_analysis()
        .trajectory("zonal-spacecraft")
        .expect("zonal trajectory should exist");
    let dim = trajectory.dim();
    let states = trajectory.states_flat();
    let mut min_i_deg = f64::INFINITY;
    let mut max_i_deg = f64::NEG_INFINITY;
    for sample in 0..trajectory.n_points() {
        let row = &states[sample * dim..sample * dim + 6];
        let (r, v) = (&row[0..3], &row[3..6]);
        let h = [
            r[1] * v[2] - r[2] * v[1],
            r[2] * v[0] - r[0] * v[2],
            r[0] * v[1] - r[1] * v[0],
        ];
        let h_mag = (h[0] * h[0] + h[1] * h[1] + h[2] * h[2]).sqrt();
        let inclination_deg = (h[2] / h_mag).acos().to_degrees();
        min_i_deg = min_i_deg.min(inclination_deg);
        max_i_deg = max_i_deg.max(inclination_deg);
    }
    max_i_deg - min_i_deg
}

fn zonal_response(
    frame: &str,
    position: [f64; 3],
    velocity: [f64; 3],
    spice: &impl SpiceBackend,
) -> LeibnizResult<SimulationRun> {
    let state = SpacecraftState::translational(
        TimeTag::EphemerisTime(0.0),
        FrameSpec::physical(frame),
        position,
        velocity,
    )?;
    let spacecraft = Spacecraft::new(PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)?)?;
    let options = PropagationOptions::new(
        vec![0.0, 120.0],
        IntegratorConfig {
            method: IntegratorMethod::Dop853,
            order: 8,
            rtol: 1.0e-11,
            atol: 1.0e-12,
            max_step: 20.0,
            min_step: 1.0e-9,
            max_steps: 100_000,
        },
        NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
        DiagnosticsOptions {
            return_accel_diagnostics: true,
            return_torque_diagnostics: false,
            max_points: 2,
        },
    )?;
    let object = SimulatedSpacecraft::from_dynamics(
        SimulatedObjectId::new("zonal-spacecraft")?,
        spacecraft,
        state,
        LaneDynamicsSpec::scenario(),
    )?;
    let spec = SimulationSpec::new(earth_j2_scenario(frame), vec![object], options)?;
    let bodies = BodyRegistry::default_solar_system();
    Simulation::run(spec, Context::new(spice, &bodies), None)
}

fn zonal_acceleration(run: &SimulationRun, sample_index: usize) -> [f64; 3] {
    let diagnostics = run
        .spacecraft_by_id("zonal-spacecraft")
        .and_then(|spacecraft| spacecraft.accel_diagnostics())
        .expect("zonal acceptance run requests acceleration diagnostics");
    let term_index = diagnostics
        .term_ids()
        .iter()
        .position(|term| term == "pert.gravity.zonal.0")
        .expect("zonal diagnostic term should be present");
    let offset = (sample_index * diagnostics.term_ids().len() + term_index) * 3;
    diagnostics.values_flat()[offset..offset + 3]
        .try_into()
        .expect("one acceleration diagnostic contains three components")
}

fn assert_transform_equivalent(actual: [f64; 3], expected: [f64; 3], tolerance: f64) {
    for component in 0..3 {
        let error = (actual[component] - expected[component]).abs();
        let scale = expected[component].abs().max(1.0e-30);
        assert!(
            error <= tolerance * scale,
            "component {component}: actual={:.16e}, expected={:.16e}, relative error={:.3e}",
            actual[component],
            expected[component],
            error / scale
        );
    }
}

fn flattened_rotations(matrices: impl IntoIterator<Item = [[f64; 3]; 3]>) -> Arc<[f64]> {
    matrices
        .into_iter()
        .flat_map(|matrix| matrix.into_iter().flatten())
        .collect::<Vec<_>>()
        .into()
}

/// A J2-only run using an equator-aligned resolved body-fixed transform has no
/// secular inclination drift, so two orbits stay within a 0.1 deg band
/// (short-period J2 wobble is ~0.06 deg peak-to-peak).
#[test]
fn j2_at_53_deg_inclination_has_no_secular_inclination_drift() {
    let bodies = BodyRegistry::default_solar_system();
    let range_deg = two_orbit_inclination_range_deg(&bodies);
    assert!(
        range_deg < 0.1,
        "two-orbit inclination range must stay under 0.1 deg with the resolved \
         body-fixed transform, got {range_deg} deg"
    );
}

/// Catalog pole metadata is not a frame transform. Even deliberately tilting
/// it must not replace the resolved scenario-to-body-fixed provider.
#[test]
fn catalog_pole_metadata_does_not_override_resolved_zonal_rotation() {
    let mut bodies = BodyRegistry::default_solar_system();
    let mut tilted_earth = bodies
        .get("earth")
        .expect("earth is in the catalog")
        .clone();
    tilted_earth.physical.pole_dec_deg = 66.56;
    bodies
        .register(
            tilted_earth,
            native_core::environment::bodies::RegistrationPolicy::ReplaceExplicit,
        )
        .expect("explicit Earth replacement should succeed");

    let range_deg = two_orbit_inclination_range_deg(&bodies);
    assert!(
        range_deg < 0.1,
        "resolved body-fixed rotation must remain authoritative over unqualified \
         catalog pole metadata, got {range_deg} deg"
    );
}

#[test]
fn zonal_acceleration_is_frame_equivalent_between_j2000_and_eclipj2000() {
    let spice = TestSpice::physical();
    let position_j2000 = [7000.0, 1200.0, 1800.0];
    let velocity_j2000 = [-1.2, 6.8, 2.4];
    let j2000_to_eclip = j2000_to_eclipj2000_matrix();
    let position_eclip = rotate_vector(j2000_to_eclip, position_j2000);
    let velocity_eclip = rotate_vector(j2000_to_eclip, velocity_j2000);

    let j2000 = zonal_response("J2000", position_j2000, velocity_j2000, &spice)
        .expect("J2000 zonal scenario should propagate");
    let eclip = zonal_response("ECLIPJ2000", position_eclip, velocity_eclip, &spice)
        .expect("ECLIPJ2000 zonal scenario should propagate");
    let expected_eclip = rotate_vector(j2000_to_eclip, zonal_acceleration(&j2000, 0));

    assert_transform_equivalent(zonal_acceleration(&eclip, 0), expected_eclip, 1.0e-12);
}

#[test]
fn time_varying_body_fixed_orientation_remains_frame_equivalent() {
    let sample_times: Arc<[f64]> = vec![0.0, 120.0].into();
    let eclip_to_j2000 = eclipj2000_to_j2000_matrix();
    let j2000_to_eclip = j2000_to_eclipj2000_matrix();
    let j2000_rotations = [j2000_to_body_fixed(0.0), j2000_to_body_fixed(120.0)];
    let eclip_rotations =
        j2000_rotations.map(|rotation| multiply_matrices(rotation, eclip_to_j2000));
    let j2000_model = ZonalHarmonics::new(
        MU_EARTH_KM3_S2,
        6378.1363,
        vec![1.08262668e-3, -2.532153e-6, -1.6109876e-6],
        Arc::new(
            RotationProvider::new_sampled(
                flattened_rotations(j2000_rotations),
                sample_times.clone(),
            )
            .expect("J2000 sampled rotations should be valid"),
        ),
        None,
    )
    .expect("valid J2000 zonal model");
    let eclip_model = ZonalHarmonics::new(
        MU_EARTH_KM3_S2,
        6378.1363,
        vec![1.08262668e-3, -2.532153e-6, -1.6109876e-6],
        Arc::new(
            RotationProvider::new_sampled(flattened_rotations(eclip_rotations), sample_times)
                .expect("ECLIPJ2000 sampled rotations should be valid"),
        ),
        None,
    )
    .expect("valid ECLIPJ2000 zonal model");
    let position_j2000 = [7000.0, 1200.0, 1800.0];
    let position_eclip = rotate_vector(j2000_to_eclip, position_j2000);

    for epoch in [0.0, 120.0] {
        let mut acceleration_j2000 = [0.0; 3];
        j2000_model
            .acceleration(epoch, &position_j2000, &[0.0; 3], &mut acceleration_j2000)
            .expect("J2000 zonal acceleration should evaluate");
        let mut acceleration_eclip = [0.0; 3];
        eclip_model
            .acceleration(epoch, &position_eclip, &[0.0; 3], &mut acceleration_eclip)
            .expect("ECLIPJ2000 zonal acceleration should evaluate");
        let expected_eclip = rotate_vector(j2000_to_eclip, acceleration_j2000);
        assert_transform_equivalent(acceleration_eclip, expected_eclip, 1.0e-12);
    }
}

#[test]
fn zonal_resolution_rejects_unavailable_scenario_transform() {
    let error = zonal_response(
        "J2000",
        [7000.0, 1200.0, 1800.0],
        [-1.2, 6.8, 2.4],
        &TestSpice::unavailable(),
    )
    .err()
    .expect("an unavailable scenario-to-body-fixed transform must fail");
    let message = error.to_string();

    assert!(message.contains("scenario-to-body-fixed transform"));
    assert!(message.contains("unavailable"));
}

#[test]
fn zonal_resolution_rejects_incompatible_scenario_transform() {
    let error = zonal_response(
        "J2000",
        [7000.0, 1200.0, 1800.0],
        [-1.2, 6.8, 2.4],
        &TestSpice::incompatible(),
    )
    .err()
    .expect("a non-rotation scenario-to-body-fixed transform must fail");

    assert!(error.to_string().contains("incompatible"));
}
