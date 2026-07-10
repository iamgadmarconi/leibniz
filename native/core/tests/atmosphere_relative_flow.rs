use std::sync::Arc;

use native_core::{
    dynamics::dynamics::perturbations::{
        PerturbationStepContext, atmospheric_flow::AtmosphericRelativeFlowEvaluator,
        ephemeris::EphemerisProvider, rotation::RotationProvider,
    },
    environment::{
        atmosphere::{AtmosphereError, AtmosphereModel, DensitySample, DensitySource},
        frames::ecliptic::{eclipj2000_to_j2000_matrix, j2000_to_eclipj2000_matrix},
    },
    math::numerics::math::{add3, cross3, mul_mat3_vec3, sub3},
};

struct FixedAtmosphere;

impl AtmosphereModel for FixedAtmosphere {
    fn source(&self) -> DensitySource {
        DensitySource::Other("relative-flow-test")
    }

    fn density_sample(
        &self,
        _t: f64,
        _altitude_km: f64,
        _lat_rad: f64,
        _lon_rad: f64,
    ) -> Result<DensitySample, AtmosphereError> {
        DensitySample::primary(2.0e-12, self.source())
    }
}

fn moving_body() -> Arc<EphemerisProvider> {
    moving_body_in_axes([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
}

fn moving_body_in_axes(j2000_to_axes: [[f64; 3]; 3]) -> Arc<EphemerisProvider> {
    let positions = [[100.0, -50.0, 20.0], [120.0, -20.0, 10.0]]
        .into_iter()
        .flat_map(|position| mul_mat3_vec3(j2000_to_axes, position))
        .collect::<Vec<_>>();
    let velocities = [[2.0, 3.0, -1.0]; 2]
        .into_iter()
        .flat_map(|velocity| mul_mat3_vec3(j2000_to_axes, velocity))
        .collect::<Vec<_>>();
    Arc::new(
        EphemerisProvider::new_with_state_samples(
            Arc::<[f64]>::from(positions),
            Arc::<[f64]>::from(velocities),
            Arc::<[f64]>::from(vec![0.0, 10.0]),
        )
        .expect("moving body provider should build"),
    )
}

fn evaluator(omega_rad_s: [f64; 3]) -> AtmosphericRelativeFlowEvaluator {
    evaluator_in_axes(
        omega_rad_s,
        moving_body(),
        [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
    )
}

fn evaluator_in_axes(
    omega_rad_s: [f64; 3],
    body: Arc<EphemerisProvider>,
    inertial_to_fixed: [[f64; 3]; 3],
) -> AtmosphericRelativeFlowEvaluator {
    let matrices = [inertial_to_fixed, inertial_to_fixed]
        .into_iter()
        .flatten()
        .flatten()
        .collect::<Vec<_>>();
    let angular_velocities = [omega_rad_s, omega_rad_s]
        .into_iter()
        .flatten()
        .collect::<Vec<_>>();
    AtmosphericRelativeFlowEvaluator::new(
        6378.0,
        omega_rad_s,
        Some(body),
        Some(Arc::new(
            RotationProvider::new_sampled_kinematics(
                Arc::from(matrices),
                Arc::from(angular_velocities),
                Arc::from([0.0, 10.0]),
            )
            .expect("test rotation should provide coherent orientation and angular velocity"),
        )),
        Box::new(FixedAtmosphere),
    )
    .expect("flow evaluator should build")
}

#[test]
fn relative_flow_subtracts_atmosphere_body_velocity() {
    let t = 5.0;
    let omega = [0.0, 0.0, 0.01];
    let relative_position = [7000.0, 100.0, -50.0];
    let body_position = [110.0, -35.0, 15.0];
    let body_velocity = [2.0, 3.0, -1.0];
    let expected_flow = [0.25, -0.5, 0.75];
    let spacecraft_position = add3(body_position, relative_position);
    let spacecraft_velocity = add3(
        body_velocity,
        add3(cross3(omega, relative_position), expected_flow),
    );

    let mut step = PerturbationStepContext::default();
    let sample = evaluator(omega)
        .sample(t, spacecraft_position, spacecraft_velocity, &mut step)
        .expect("flow should evaluate above the body surface");

    for (actual, expected) in sample.flow_velocity_i_km_s().into_iter().zip(expected_flow) {
        assert!((actual - expected).abs() <= 1.0e-12);
    }
    assert_eq!(sample.body_position_i_km(), body_position);
    assert_eq!(sample.body_velocity_i_km_s(), body_velocity);
    assert_eq!(sample.relative_position_i_km(), relative_position);
    assert_eq!(
        sample.relative_velocity_i_km_s(),
        sub3(spacecraft_velocity, body_velocity)
    );
}

#[test]
fn co_moving_atmosphere_body_yields_exactly_zero_flow_and_drag() {
    let t = 5.0;
    let omega = [0.0, 0.0, 0.01];
    let relative_position = [7000.0, 100.0, -50.0];
    let body_position = [110.0, -35.0, 15.0];
    let body_velocity = [2.0, 3.0, -1.0];
    let spacecraft_position = add3(body_position, relative_position);
    let spacecraft_velocity = add3(body_velocity, cross3(omega, relative_position));

    let mut step = PerturbationStepContext::default();
    let sample = evaluator(omega)
        .sample(t, spacecraft_position, spacecraft_velocity, &mut step)
        .expect("flow should evaluate above the body surface");

    assert_eq!(sample.flow_velocity_i_km_s(), [0.0; 3]);
    assert_eq!(
        sample
            .drag_force_i_n(2.2, 10.0)
            .expect("zero flow is a valid force sample"),
        [0.0; 3]
    );
}

#[test]
fn atmospheric_relative_flow_rejects_singular_or_inside_body_geometry() {
    let body_position = [110.0, -35.0, 15.0];
    let body_velocity = [2.0, 3.0, -1.0];

    let singular_error = evaluator([0.0; 3])
        .sample(
            5.0,
            body_position,
            body_velocity,
            &mut PerturbationStepContext::default(),
        )
        .expect_err("coincident spacecraft/body geometry must fail explicitly");
    assert!(singular_error.to_string().contains("singular"));

    let inside_error = evaluator([0.0; 3])
        .sample(
            5.0,
            add3(body_position, [1_000.0, 0.0, 0.0]),
            body_velocity,
            &mut PerturbationStepContext::default(),
        )
        .expect_err("inside-body atmosphere geometry must fail explicitly");
    assert!(
        inside_error
            .to_string()
            .contains("inside the configured body")
    );
}

#[test]
fn atmospheric_relative_flow_propagates_ephemeris_coverage_and_velocity_errors() {
    let out_of_coverage = evaluator([0.0; 3])
        .sample(
            10.001,
            [7_000.0, 0.0, 0.0],
            [0.0, 7.5, 0.0],
            &mut PerturbationStepContext::default(),
        )
        .expect_err("body ephemeris query beyond prepared coverage must fail");
    assert!(
        out_of_coverage
            .to_string()
            .contains("outside closed sampled interval")
    );

    let position_only_body = Arc::new(
        EphemerisProvider::new(
            Arc::<[f64]>::from(vec![0.0, 0.0, 0.0]),
            Arc::<[f64]>::from(vec![0.0]),
        )
        .expect("single position provider should build"),
    );
    let evaluator = AtmosphericRelativeFlowEvaluator::new(
        6378.0,
        [0.0; 3],
        Some(position_only_body),
        None,
        Box::new(FixedAtmosphere),
    )
    .expect("flow evaluator should build before provider evaluation");
    let missing_velocity = evaluator
        .sample(
            0.0,
            [7_000.0, 0.0, 0.0],
            [0.0, 7.5, 0.0],
            &mut PerturbationStepContext::default(),
        )
        .expect_err("one position sample cannot fabricate body velocity");
    assert!(
        missing_velocity
            .to_string()
            .contains("at least two position samples")
    );
}

#[test]
fn atmospheric_relative_flow_is_transform_equivalent_between_j2000_and_eclipj2000() {
    let j2000_to_eclipj2000 = j2000_to_eclipj2000_matrix();
    let eclipj2000_to_j2000 = eclipj2000_to_j2000_matrix();
    let omega_j2000 = [1.5e-5, -2.0e-5, 7.0e-5];
    let omega_eclipj2000 = mul_mat3_vec3(j2000_to_eclipj2000, omega_j2000);
    let spacecraft_position_j2000 = [7_100.0, 250.0, -125.0];
    let spacecraft_velocity_j2000 = [1.25, 7.4, 0.8];
    let spacecraft_position_eclipj2000 =
        mul_mat3_vec3(j2000_to_eclipj2000, spacecraft_position_j2000);
    let spacecraft_velocity_eclipj2000 =
        mul_mat3_vec3(j2000_to_eclipj2000, spacecraft_velocity_j2000);

    let mut j2000_step = PerturbationStepContext::default();
    let j2000 = evaluator_in_axes(
        omega_j2000,
        moving_body(),
        [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
    )
    .sample(
        5.0,
        spacecraft_position_j2000,
        spacecraft_velocity_j2000,
        &mut j2000_step,
    )
    .expect("J2000 flow should evaluate above the body surface");

    let mut eclipj2000_step = PerturbationStepContext::default();
    let eclipj2000 = evaluator_in_axes(
        omega_eclipj2000,
        moving_body_in_axes(j2000_to_eclipj2000),
        eclipj2000_to_j2000,
    )
    .sample(
        5.0,
        spacecraft_position_eclipj2000,
        spacecraft_velocity_eclipj2000,
        &mut eclipj2000_step,
    )
    .expect("ECLIPJ2000 flow should evaluate above the body surface");

    let expected_eclipj2000_flow = mul_mat3_vec3(j2000_to_eclipj2000, j2000.flow_velocity_i_km_s());
    for (actual, expected) in eclipj2000
        .flow_velocity_i_km_s()
        .into_iter()
        .zip(expected_eclipj2000_flow)
    {
        assert!((actual - expected).abs() <= 2.0e-15);
    }
    for (actual, expected) in eclipj2000
        .position_fixed_km()
        .into_iter()
        .zip(j2000.position_fixed_km())
    {
        assert!((actual - expected).abs() <= 2.0e-12);
    }
    assert!((eclipj2000.altitude_km() - j2000.altitude_km()).abs() <= 2.0e-12);
    assert_eq!(
        eclipj2000.density().density_kg_m3(),
        j2000.density().density_kg_m3()
    );
}
