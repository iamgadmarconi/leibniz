use std::f64::consts::PI;

use native_core::{
    dynamics::{
        dynamics::context::UnitSystem,
        events::EventEdge,
        integrators::{EventFn, IntegrationResult, IntegratorConfig, IntegratorMethod, dispatch},
        propagation::{DiagnosticsOptions, EventOptions, NativeEventConfig, PropagationOptions},
        trajectory::{Trajectory, TrajectoryMetadata},
        transfers::{LambertRequest, LambertService, MultiRevBranch, TransferPath},
    },
    environment::{
        bodies::BodyRegistry,
        frames::{Frame, FrameAxes, FrameOrigin, InertialAxes},
        spice::{SpiceBackend, SpiceCapabilities, SpiceCapability},
    },
    mission::{
        scenario::{BodyRegistryKey, DynamicsSpec, ScenarioSpec},
        spacecraft::{FrameSpec, PhysicalProperties, Spacecraft, SpacecraftState, TimeTag},
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        state_layout::StateLayout,
    },
    simulation::{
        LaneDynamicsSpec, SimulatedObjectId, SimulatedSpacecraft, Simulation, SimulationSpec,
    },
};

const EARTH_MU_KM3_S2: f64 = 398_600.435_507;
const LEO_RADIUS_KM: f64 = 6_778.0;

struct ValidationSpice;

impl ValidationSpice {
    fn absolute_state(target: &str, et: f64) -> LeibnizResult<[f64; 6]> {
        let id = target.parse::<f64>().map_err(|_| {
            LeibnizError::validation(format!(
                "validation SPICE expected numeric target id, got '{target}'"
            ))
        })?;
        Ok([
            10.0 * id + 1.0e-3 * et,
            -5.0 * id + 2.0e-3 * et,
            2.5 * id - 5.0e-4 * et,
            1.0e-3,
            2.0e-3,
            -5.0e-4,
        ])
    }
}

impl SpiceBackend for ValidationSpice {
    fn capabilities(&self) -> SpiceCapabilities {
        SpiceCapabilities::only(SpiceCapability::EphemerisStates)
            .with(SpiceCapability::FrameTransforms)
    }

    fn load_kernels(&self) -> LeibnizResult<()> {
        Ok(())
    }

    fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
        Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
    }

    fn pxform(&self, _from_frame: &str, _to_frame: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
        Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
    }

    fn sxform(&self, _from_frame: &str, _to_frame: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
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

fn validation_context<'a>(spice: &'a ValidationSpice, bodies: &'a BodyRegistry) -> Context<'a> {
    Context::new(spice, bodies)
}

fn integrator_config(method: IntegratorMethod) -> IntegratorConfig {
    IntegratorConfig {
        method,
        order: 4,
        rtol: 1.0e-12,
        atol: 1.0e-12,
        max_step: 120.0,
        min_step: 1.0e-12,
        max_steps: 1_000_000,
    }
}

fn integrate_with<F>(
    method: IntegratorMethod,
    y0: &[f64],
    t_eval: &[f64],
    mut rhs: F,
) -> LeibnizResult<IntegrationResult>
where
    F: FnMut(f64, &[f64], &mut [f64]) -> LeibnizResult<()>,
{
    dispatch(
        integrator_config(method),
        &mut rhs,
        y0,
        t_eval,
        false,
        None,
        &EventOptions::default(),
    )
}

fn final_state(result: &IntegrationResult) -> &[f64] {
    let start = (result.times.len() - 1) * result.dim;
    &result.states_flat[start..start + result.dim]
}

fn assert_state_abs_close(actual: &[f64], expected: &[f64], tolerance: f64) {
    assert_eq!(actual.len(), expected.len());
    for (idx, (&actual, &expected)) in actual.iter().zip(expected).enumerate() {
        let error = (actual - expected).abs();
        assert!(
            error <= tolerance,
            "component {idx} error {error:.6e} exceeds tolerance {tolerance:.6e}: actual={actual:.16e}, expected={expected:.16e}"
        );
    }
}

fn rss3(values: &[f64]) -> f64 {
    values
        .iter()
        .take(3)
        .map(|value| value * value)
        .sum::<f64>()
        .sqrt()
}

fn timespan_grid(duration: f64, steps: usize) -> Vec<f64> {
    (0..=steps)
        .map(|idx| duration * idx as f64 / steps as f64)
        .collect()
}

fn harmonic_oscillator_error(method: IntegratorMethod, steps: usize) -> f64 {
    let result = integrate_with(
        method,
        &[1.0, 0.0],
        &timespan_grid(2.0 * PI, steps),
        |_t, y, dy| {
            dy[0] = y[1];
            dy[1] = -y[0];
            Ok(())
        },
    )
    .expect("harmonic oscillator validation integration should succeed");
    let actual = final_state(&result);
    ((actual[0] - 1.0).powi(2) + actual[1].powi(2)).sqrt()
}

fn two_body_rhs(mu: f64, _t: f64, y: &[f64], dy: &mut [f64]) -> LeibnizResult<()> {
    let r2 = y[0] * y[0] + y[1] * y[1] + y[2] * y[2];
    let r = r2.sqrt();
    let factor = -mu / (r * r2);
    dy[0] = y[3];
    dy[1] = y[4];
    dy[2] = y[5];
    dy[3] = factor * y[0];
    dy[4] = factor * y[1];
    dy[5] = factor * y[2];
    Ok(())
}

fn two_body_specific_energy(mu: f64, state: &[f64]) -> f64 {
    let r = rss3(&state[..3]);
    let v2 = state[3] * state[3] + state[4] * state[4] + state[5] * state[5];
    0.5 * v2 - mu / r
}

fn two_body_angular_momentum(state: &[f64]) -> [f64; 3] {
    [
        state[1] * state[5] - state[2] * state[4],
        state[2] * state[3] - state[0] * state[5],
        state[0] * state[4] - state[1] * state[3],
    ]
}

fn cr3bp_rhs(mu: f64, _t: f64, y: &[f64], dy: &mut [f64]) -> LeibnizResult<()> {
    let mu1 = 1.0 - mu;
    let dx1 = y[0] + mu;
    let dx2 = y[0] - mu1;
    let r1_sq = dx1 * dx1 + y[1] * y[1] + y[2] * y[2];
    let r2_sq = dx2 * dx2 + y[1] * y[1] + y[2] * y[2];
    let r1_3 = r1_sq.sqrt() * r1_sq;
    let r2_3 = r2_sq.sqrt() * r2_sq;
    dy[0] = y[3];
    dy[1] = y[4];
    dy[2] = y[5];
    dy[3] = 2.0 * y[4] + y[0] - mu1 * dx1 / r1_3 - mu * dx2 / r2_3;
    dy[4] = -2.0 * y[3] + y[1] - mu1 * y[1] / r1_3 - mu * y[1] / r2_3;
    dy[5] = -mu1 * y[2] / r1_3 - mu * y[2] / r2_3;
    Ok(())
}

fn cr3bp_jacobi_constant(state: &[f64; 6], mu: f64) -> f64 {
    let mu1 = 1.0 - mu;
    let dx1 = state[0] + mu;
    let dx2 = state[0] - mu1;
    let r1 = (dx1 * dx1 + state[1] * state[1] + state[2] * state[2]).sqrt();
    let r2 = (dx2 * dx2 + state[1] * state[1] + state[2] * state[2]).sqrt();
    let v2 = state[3] * state[3] + state[4] * state[4] + state[5] * state[5];
    state[0] * state[0] + state[1] * state[1] + 2.0 * mu1 / r1 + 2.0 * mu / r2 - v2
}

fn spacecraft() -> Spacecraft {
    Spacecraft::new(
        PhysicalProperties::new(500.0, 10.0, 2.2, 1.2)
            .expect("validation spacecraft properties should build"),
    )
    .expect("validation spacecraft should build")
}

fn earth_two_body_scenario() -> native_core::runtime::validation::Validated<ScenarioSpec> {
    ScenarioSpec::new(
        DynamicsSpec::TwoBody,
        "J2000",
        Some(0.0),
        Some(BodyRegistryKey::new("earth").expect("earth body id should build")),
        vec![BodyRegistryKey::new("earth").expect("earth body id should build")],
        Vec::new(),
    )
    .expect("validation two-body scenario should build")
}

fn propagation_options(t_eval: Vec<f64>) -> PropagationOptions {
    PropagationOptions::new(
        t_eval,
        integrator_config(IntegratorMethod::Dop853),
        NativeEventConfig::from_parts(None, 0, 0.0, EventOptions::default()),
        DiagnosticsOptions::default(),
    )
    .expect("validation propagation options should build")
}

#[test]
fn analytic_harmonic_oscillator_dop853_matches_closed_form_solution() {
    let period = 2.0 * PI;
    let y0 = [1.0, 0.0];
    let t_eval = (0..=64)
        .map(|idx| period * idx as f64 / 64.0)
        .collect::<Vec<_>>();

    let result = integrate_with(IntegratorMethod::Dop853, &y0, &t_eval, |_t, y, dy| {
        dy[0] = y[1];
        dy[1] = -y[0];
        Ok(())
    })
    .expect("harmonic oscillator integration should succeed");

    let actual = final_state(&result);
    assert_state_abs_close(actual, &[1.0, 0.0], 1.0e-10);
}

#[test]
fn fixed_rk4_harmonic_oscillator_order_error_scales_at_fourth_order() {
    let coarse_error = harmonic_oscillator_error(IntegratorMethod::Rk4, 16);
    let fine_error = harmonic_oscillator_error(IntegratorMethod::Rk4, 32);

    assert!(
        fine_error > 0.0,
        "fine-grid RK4 validation error should be measurable"
    );
    assert!(
        coarse_error / fine_error > 12.0,
        "RK4 convergence ratio too small: coarse={coarse_error:.6e}, fine={fine_error:.6e}"
    );
}

#[test]
fn gmat_style_two_body_forward_backward_closure_returns_to_initial_state() {
    let y0 = [
        7_000.0,
        0.0,
        0.0,
        0.0,
        (EARTH_MU_KM3_S2 / 7_000.0).sqrt(),
        0.0,
    ];
    let duration = 7_200.0;
    let forward = integrate_with(
        IntegratorMethod::Dop853,
        &y0,
        &[0.0, duration],
        |t, y, dy| two_body_rhs(EARTH_MU_KM3_S2, t, y, dy),
    )
    .expect("forward two-body integration should succeed");
    let yf = final_state(&forward).to_vec();

    let backward = integrate_with(
        IntegratorMethod::Dop853,
        &yf,
        &[0.0, duration],
        |t, y, dy| {
            two_body_rhs(EARTH_MU_KM3_S2, t, y, dy)?;
            for value in dy.iter_mut() {
                *value = -*value;
            }
            Ok(())
        },
    )
    .expect("time-reversed two-body integration should succeed");

    let closed = final_state(&backward);
    assert_state_abs_close(&closed[..3], &y0[..3], 1.0e-6);
    assert_state_abs_close(&closed[3..6], &y0[3..6], 1.0e-9);
}

#[test]
fn two_body_eccentric_orbit_invariants_preserve_energy_and_angular_momentum() {
    let semi_major_axis_km = 10_000.0_f64;
    let eccentricity = 0.25_f64;
    let periapsis_radius_km = semi_major_axis_km * (1.0 - eccentricity);
    let periapsis_speed_km_s =
        (EARTH_MU_KM3_S2 * (2.0 / periapsis_radius_km - 1.0 / semi_major_axis_km)).sqrt();
    let y0 = [
        periapsis_radius_km,
        0.0,
        0.0,
        0.0,
        periapsis_speed_km_s,
        0.0,
    ];
    let period = 2.0 * PI * (semi_major_axis_km.powi(3) / EARTH_MU_KM3_S2).sqrt();

    let result = integrate_with(
        IntegratorMethod::Dop853,
        &y0,
        &timespan_grid(period, 360),
        |t, y, dy| two_body_rhs(EARTH_MU_KM3_S2, t, y, dy),
    )
    .expect("eccentric two-body validation integration should succeed");

    let energy0 = two_body_specific_energy(EARTH_MU_KM3_S2, &y0);
    let h0 = two_body_angular_momentum(&y0);
    let h0_norm = rss3(&h0);
    let (max_energy_error, max_h_error) = result
        .states_flat
        .chunks_exact(6)
        .map(|state| {
            let energy_error = (two_body_specific_energy(EARTH_MU_KM3_S2, state) - energy0).abs();
            let h = two_body_angular_momentum(state);
            let h_error = rss3(&[h[0] - h0[0], h[1] - h0[1], h[2] - h0[2]]);
            (energy_error, h_error)
        })
        .fold((0.0_f64, 0.0_f64), |acc, current| {
            (acc.0.max(current.0), acc.1.max(current.1))
        });

    assert!(
        max_energy_error < 1.0e-9,
        "specific orbital energy drift exceeded tolerance: {max_energy_error:.6e}"
    );
    assert!(
        max_h_error / h0_norm < 1.0e-10,
        "specific angular momentum relative drift exceeded tolerance: {:.6e}",
        max_h_error / h0_norm
    );
}

#[test]
fn orekit_style_two_body_one_period_closure_closes_on_analytic_period() {
    let spice = ValidationSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = validation_context(&spice, &bodies);
    let circular_speed = (EARTH_MU_KM3_S2 / LEO_RADIUS_KM).sqrt();
    let period = 2.0 * PI * (LEO_RADIUS_KM.powi(3) / EARTH_MU_KM3_S2).sqrt();
    let initial = SpacecraftState::translational(
        TimeTag::EphemerisTime(0.0),
        FrameSpec::physical("J2000"),
        [LEO_RADIUS_KM, 0.0, 0.0],
        [0.0, circular_speed, 0.0],
    )
    .expect("validation initial state should build");
    let object = SimulatedSpacecraft::from_dynamics(
        SimulatedObjectId::new("validation-spacecraft").expect("object id should build"),
        spacecraft(),
        initial,
        LaneDynamicsSpec::scenario(),
    )
    .expect("validation simulation lane should build");
    let spec = SimulationSpec::new(
        earth_two_body_scenario(),
        vec![object],
        propagation_options((0..=240).map(|idx| period * idx as f64 / 240.0).collect()),
    )
    .expect("validation simulation spec should build");

    let run = Simulation::run(spec, ctx, None).expect("validation propagation should succeed");
    let trajectory = run
        .trajectory_analysis()
        .trajectory("validation-spacecraft")
        .expect("validation trajectory should exist");
    let initial = trajectory
        .state_at_index(0)
        .expect("trajectory should have an initial state");
    let final_state = trajectory
        .state_at_index(trajectory.n_points() - 1)
        .expect("trajectory should have a final state");
    let position_error = [
        final_state[0] - initial[0],
        final_state[1] - initial[1],
        final_state[2] - initial[2],
    ];
    let velocity_error = [
        final_state[3] - initial[3],
        final_state[4] - initial[4],
        final_state[5] - initial[5],
    ];

    assert!(
        rss3(&position_error) < 1.0e-3,
        "position RSS closure error exceeded tolerance: {:.6e} km",
        rss3(&position_error)
    );
    assert!(
        rss3(&velocity_error) < 1.0e-6,
        "velocity RSS closure error exceeded tolerance: {:.6e} km/s",
        rss3(&velocity_error)
    );
}

#[test]
fn frame_inertial_round_trip_preserves_translational_trajectory() {
    let spice = ValidationSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = validation_context(&spice, &bodies);
    let trajectory = Trajectory::new(
        vec![0.0, 60.0],
        vec![
            7_000.0, 10.0, -20.0, 0.0, 7.5, 0.1, 6_990.0, 460.0, -14.0, -0.5, 7.48, 0.1,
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
    .expect("validation trajectory should build");

    let ecliptic = Frame::new(
        FrameOrigin::CentralBody("earth".into()),
        FrameAxes::Inertial(InertialAxes::EclipJ2000),
    );
    let transformed = trajectory
        .transform_frame(&ecliptic, &ctx, None)
        .expect("J2000 to ecliptic transform should succeed");
    let round_tripped = transformed
        .transform_frame(&Frame::body_j2000("earth"), &ctx, None)
        .expect("ecliptic to J2000 transform should succeed");

    assert_state_abs_close(
        round_tripped.states_flat(),
        trajectory.states_flat(),
        1.0e-12,
    );
}

#[test]
fn spice_body_state_contract_uses_naif_ids_and_observer_relative_state() {
    let spice = ValidationSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = validation_context(&spice, &bodies);
    let earth = bodies.get("earth").expect("earth should exist");
    let sun = bodies.get("sun").expect("sun should exist");

    let state = earth
        .state_at(12_345.0, sun, "J2000", &ctx)
        .expect("body state lookup should call validation SPICE");

    assert_state_abs_close(&state, &[3_890.0, -1_945.0, 972.5, 0.0, 0.0, 0.0], 0.0);
}

#[test]
fn event_plane_crossing_refinement_refines_linear_root_to_reference_time() {
    let t_eval = timespan_grid(2.0, 8);
    let mut event_callback = |_t: f64, y: &[f64]| Ok(y[0]);
    let mut event_fn = EventFn::Custom(&mut event_callback);
    let mut rhs = |_t: f64, _y: &[f64], dy: &mut [f64]| {
        dy[0] = 1.0;
        Ok(())
    };
    let result = dispatch(
        integrator_config(IntegratorMethod::Rk4),
        &mut rhs,
        &[-1.0],
        &t_eval,
        false,
        Some(&mut event_fn),
        &EventOptions {
            direction: 1,
            terminal: true,
            xtol: 1.0e-13,
            gtol: 1.0e-13,
        },
    )
    .expect("linear event validation integration should succeed");

    assert!(
        result.event_hit(),
        "plane-crossing event should be detected"
    );
    assert_eq!(result.event_edge(), Some(EventEdge::Rising));
    assert!(
        (result.event_time().expect("event time should be present") - 1.0).abs() < 1.0e-12,
        "event time should match the analytic root"
    );
    assert_state_abs_close(
        result.event_state().expect("event state should be present"),
        &[0.0],
        1.0e-12,
    );
}

#[test]
fn lambert_vallado_single_revolution_matches_departure_and_arrival_velocities() {
    let solution = LambertService::solve(LambertRequest {
        r1: [5_000.0, 10_000.0, 2_100.0],
        r2: [-14_600.0, 2_500.0, 7_000.0],
        tof_seconds: 3_600.0,
        revolutions: 0,
        mu: 398_600.441_8,
        prograde: true,
        path: TransferPath::ShortWay,
        branch: MultiRevBranch::Right,
    })
    .expect("Lambert Vallado validation case should converge");

    assert_state_abs_close(
        &solution.v1(),
        &[
            -5.992_495_020_058_077,
            1.925_366_714_190_401_8,
            3.245_638_050_488_973,
        ],
        1.0e-9,
    );
    assert_state_abs_close(
        &solution.v2(),
        &[
            -3.312_458_502_994_089_4,
            -4.196_619_007_811_476,
            -0.385_289_059_836_177_9,
        ],
        1.0e-9,
    );
}

#[test]
fn cr3bp_jacobi_conservation_preserves_jacobi_constant_over_short_arc() {
    let mu = 0.012_150_585_609_624;
    let y0 = [0.82, 0.0, 0.03, 0.0, 0.18, 0.0];
    let t_eval = (0..=200).map(|idx| idx as f64 * 0.005).collect::<Vec<_>>();

    let result = integrate_with(IntegratorMethod::Dop853, &y0, &t_eval, |t, y, dy| {
        cr3bp_rhs(mu, t, y, dy)
    })
    .expect("CR3BP validation integration should succeed");

    let c0 = cr3bp_jacobi_constant(&y0, mu);
    let max_abs_error = result
        .states_flat
        .chunks_exact(6)
        .map(|state| {
            let state: [f64; 6] = state.try_into().expect("CR3BP state chunks should be 6D");
            (cr3bp_jacobi_constant(&state, mu) - c0).abs()
        })
        .fold(0.0_f64, f64::max);

    assert!(
        max_abs_error < 1.0e-9,
        "Jacobi constant drift exceeded tolerance: {max_abs_error:.6e}"
    );
}

#[test]
fn cr3bp_triangular_libration_geometry_l4_has_zero_rotating_frame_rhs() {
    let mu = 0.012_150_585_609_624;
    let y = [0.5 - mu, 3.0_f64.sqrt() / 2.0, 0.0, 0.0, 0.0, 0.0];
    let mut dy = [0.0; 6];

    cr3bp_rhs(mu, 0.0, &y, &mut dy).expect("CR3BP RHS should evaluate at L4");

    assert_state_abs_close(&dy, &[0.0; 6], 1.0e-12);
}
