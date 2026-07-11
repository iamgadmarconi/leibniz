//! P6 gate reproductions: the run-to-power-analysis bridge
//! (`SimulationRunPowerAdapter` + `SimulationRun::power_analysis()`).
//!
//! Mirrors the comms adapter contract (`simulation/comms.rs`): resolve
//! trajectories/state providers by simulation object id with loud
//! validation errors, materialize owned request fields only at the
//! power request boundary, and build attitude sources ONLY through the
//! `analysis/adcs` seam with the no-silent-fallback presence rule.
//!
//! This file compiles as its own crate: only `pub` items of
//! native-core are reachable. Two guards that a completed kernel run
//! cannot reach from this public surface (a lane without a trajectory
//! output, and a non-central-body frame origin) are exercised through
//! the pub helper seams `require_trajectory_output` /
//! `trajectory_central_body`, which the adapter methods delegate to —
//! see the per-test comments.

use std::sync::Arc;

use native_core::{
    analysis::access::StateProvider,
    dynamics::{
        dynamics::context::{StateLayout, UnitSystem},
        integrators::{IntegratorConfig, IntegratorMethod},
        propagation::{DiagnosticsOptions, EventOptions, NativeEventConfig, PropagationOptions},
        trajectory::{Trajectory, TrajectoryMetadata},
    },
    environment::{
        bodies::BodyRegistry,
        eclipse::EclipseModel,
        frames::{Frame, FrameAxes, FrameOrigin, InertialAxes},
        spice::{SpiceBackend, SpiceCapabilities, SpiceCapability},
    },
    mission::{
        scenario::{BodyRegistryKey, DynamicsSpec, ScenarioSpec},
        spacecraft::{FrameSpec, PhysicalProperties, Spacecraft, SpacecraftState, TimeTag},
    },
    power::simulation::PowerSimulationRequest,
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        validation::Validated,
    },
    simulation::{
        LaneDynamicsSpec, SimulatedObjectId, SimulatedSpacecraft, Simulation, SimulationRun,
        SimulationSpec,
        power::{attitude_samples_to_source, require_trajectory_output, trajectory_central_body},
    },
};

// ---------------------------------------------------------------------------
// Minimal translational kernel fixture (copied from simulation/comms.rs tests)
// ---------------------------------------------------------------------------

const SPACECRAFT_ID: &str = "sat-power";

/// SPICE stub: the two-body earth-centered J2000 fixture never resolves
/// ephemeris states, only identity frame transforms.
#[derive(Clone, Copy)]
struct IdentitySpice;

impl SpiceBackend for IdentitySpice {
    fn capabilities(&self) -> SpiceCapabilities {
        SpiceCapabilities::only(SpiceCapability::FrameTransforms)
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

fn context<'a>(spice: &'a IdentitySpice, bodies: &'a BodyRegistry) -> Context<'a> {
    Context::new(spice, bodies)
}

fn scenario() -> Validated<ScenarioSpec> {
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

fn initial_state() -> SpacecraftState {
    SpacecraftState::translational(
        TimeTag::EphemerisTime(0.0),
        FrameSpec::physical("J2000"),
        [6678.137, 0.0, 0.0],
        [0.0, 7.72585, 0.0],
    )
    .expect("initial state should validate")
}

fn simulated_spacecraft(id: &str) -> SimulatedSpacecraft {
    SimulatedSpacecraft::new(
        SimulatedObjectId::new(id).expect("id should validate"),
        spacecraft_model(),
        initial_state(),
        Vec::new(),
        LaneDynamicsSpec::scenario(),
    )
    .expect("simulated spacecraft should validate")
}

fn run_unified_simulation(ctx: Context<'_>) -> SimulationRun {
    let spec = SimulationSpec::new(
        scenario(),
        vec![simulated_spacecraft(SPACECRAFT_ID)],
        propagation_options(),
    )
    .expect("simulation spec should validate");
    Simulation::run(spec, ctx, None).expect("simulation should run")
}

// ---------------------------------------------------------------------------
// Non-run fixtures
// ---------------------------------------------------------------------------

/// Directly constructed two-knot trajectory with an arbitrary frame origin
/// (no kernel needed) for the central-body let-else guard.
fn straight_line_trajectory(origin: FrameOrigin) -> Trajectory {
    let times = vec![0.0, 60.0];
    let states = vec![
        7000.0, 0.0, 0.0, 0.0, 7.5, 0.0, //
        7000.0, 450.0, 0.0, 0.0, 7.5, 0.0,
    ];
    let frame = Frame {
        origin,
        axes: FrameAxes::Inertial(InertialAxes::J2000),
    };
    let metadata = TrajectoryMetadata {
        epoch_et: Some(0.0),
        state_layout: StateLayout::Translational6,
        accepted_steps: 2,
        rejected_steps: 0,
    };
    Trajectory::new(
        times,
        states,
        6,
        frame,
        UnitSystem::DimensionalKm,
        metadata,
        None,
    )
    .expect("trajectory should build")
}

/// Placeholder request provider replaced by `with_run_state`: sampling it
/// is an error, so the test fails loudly if the run provider is not swapped
/// in.
struct PlaceholderProvider;

impl StateProvider for PlaceholderProvider {
    fn state_at(&self, _epoch_et: f64, _ctx: &Context<'_>) -> LeibnizResult<[f64; 6]> {
        Err(LeibnizError::runtime(
            "placeholder provider must be replaced by with_run_state",
        ))
    }

    fn frame(&self) -> Frame {
        Frame::body_j2000("earth")
    }

    fn time_bounds(&self) -> (f64, f64) {
        (f64::NEG_INFINITY, f64::INFINITY)
    }
}

fn placeholder_request() -> PowerSimulationRequest {
    PowerSimulationRequest {
        state_provider: Arc::new(PlaceholderProvider),
        central_body: "placeholder".to_string(),
        time_span: (0.0, 120.0),
        step_s: 60.0,
        power: None,
        spacecraft: None,
        attitude: None,
        panels: None,
        eclipse_model: EclipseModel::Cylindrical,
        loads: None,
    }
}

/// Distinct exactly-representable unit quaternions (scalar-first Hamilton
/// body-to-inertial) for the bit-exact node-hit assertions.
const QUATS: [[f64; 4]; 3] = [
    [1.0, 0.0, 0.0, 0.0],
    [0.5, 0.5, 0.5, 0.5],
    [0.0, 1.0, 0.0, 0.0],
];

fn assert_quat_bits_eq(actual: [f64; 4], expected: [f64; 4]) {
    for (component, (a, e)) in actual.iter().zip(expected.iter()).enumerate() {
        assert_eq!(
            a.to_bits(),
            e.to_bits(),
            "quaternion component {component} should match bit-exactly: {a} vs {e}"
        );
    }
}

// ---------------------------------------------------------------------------
// Adapter lookups over a kernel run
// ---------------------------------------------------------------------------

#[test]
fn adapter_resolves_state_provider_and_central_body() {
    let spice = IdentitySpice;
    let bodies = BodyRegistry::default_solar_system();
    let run = run_unified_simulation(context(&spice, &bodies));
    let adapter = run.power_analysis();

    let provider = adapter
        .state_provider_arc(SPACECRAFT_ID)
        .expect("spacecraft state provider should resolve");
    let trajectory = adapter
        .trajectory(SPACECRAFT_ID)
        .expect("spacecraft trajectory should resolve");

    // Bit-for-bit parity with the canonical trajectory's StateProvider
    // sample at the first grid instant: the Arc handle is a clone of the
    // SAME trajectory, so every component matches exactly.
    let t0 = run.time_grid_s()[0];
    let ctx = context(&spice, &bodies);
    let provider_state = provider
        .state_at(t0, &ctx)
        .expect("run provider should sample the trajectory");
    let trajectory_state =
        StateProvider::state_at(trajectory, t0, &ctx).expect("canonical trajectory should sample");
    for (component, (p, t)) in provider_state
        .iter()
        .zip(trajectory_state.iter())
        .enumerate()
    {
        assert_eq!(
            p.to_bits(),
            t.to_bits(),
            "state component {component} should match bit-for-bit: {p} vs {t}"
        );
    }

    let central = adapter
        .central_body(SPACECRAFT_ID)
        .expect("central body should resolve");
    assert_eq!(central, "earth");
}

#[test]
fn adapter_missing_spacecraft_id_is_loud() {
    let spice = IdentitySpice;
    let bodies = BodyRegistry::default_solar_system();
    let run = run_unified_simulation(context(&spice, &bodies));

    let err = run
        .power_analysis()
        .trajectory("unknown")
        .expect_err("unknown spacecraft id should fail");

    assert!(
        err.to_string()
            .contains("simulation run has no spacecraft result with id 'unknown'"),
        "unexpected error: {err}"
    );
}

#[test]
fn adapter_missing_trajectory_is_loud() {
    // A COMPLETED kernel run publishes a trajectory for every lane (the
    // single-truth-writer invariant records the trajectory payload
    // unconditionally at component finalize), so a run whose spacecraft
    // lacks a trajectory output cannot be built through the public kernel
    // surface. The adapter's `trajectory()` delegates its `None` arm to the
    // pub `require_trajectory_output` seam, which this test exercises
    // directly for the attach-guidance message.
    let err = require_trajectory_output(SPACECRAFT_ID, None)
        .expect_err("missing trajectory output should fail");

    assert!(
        err.to_string().contains(
            "simulation result 'sat-power' has no trajectory output; \
             attach a trajectory component before running power analysis"
        ),
        "unexpected error: {err}"
    );

    // The Some arm passes the borrow through untouched.
    let trajectory = straight_line_trajectory(FrameOrigin::CentralBody(
        BodyRegistryKey::new("earth").expect("earth id should be valid"),
    ));
    let resolved = require_trajectory_output(SPACECRAFT_ID, Some(&trajectory))
        .expect("present trajectory should resolve");
    assert!(std::ptr::eq(resolved, &trajectory));
}

#[test]
fn adapter_non_central_body_origin_is_loud() {
    // A kernel run always centers its lanes on the scenario central body,
    // so a non-central-body frame origin cannot be produced by a run from
    // this public surface. The adapter's `central_body()` delegates the
    // let-else guard to the pub `trajectory_central_body` seam, tested here
    // through directly constructed trajectories (no kernel needed).
    for origin in [FrameOrigin::Sun, FrameOrigin::Opaque("mystery".to_string())] {
        let trajectory = straight_line_trajectory(origin.clone());
        let err =
            trajectory_central_body(&trajectory).expect_err("non-central-body origin should fail");
        let message = err.to_string();
        assert!(
            message.contains(
                "power evaluation needs a central-body-centered trajectory frame \
                 (FrameOrigin::CentralBody)"
            ),
            "unexpected error: {message}"
        );
        assert!(
            message.contains(&format!("{origin:?}")),
            "error should print the actual origin {origin:?}: {message}"
        );
    }

    // Central-body origins resolve to the body name.
    let trajectory = straight_line_trajectory(FrameOrigin::CentralBody(
        BodyRegistryKey::new("earth").expect("earth id should be valid"),
    ));
    assert_eq!(
        trajectory_central_body(&trajectory).expect("central-body origin should resolve"),
        "earth"
    );
}

#[test]
fn with_run_state_fills_request_fields() {
    let spice = IdentitySpice;
    let bodies = BodyRegistry::default_solar_system();
    let run = run_unified_simulation(context(&spice, &bodies));
    let adapter = run.power_analysis();

    let request = adapter
        .with_run_state(SPACECRAFT_ID, placeholder_request())
        .expect("request should fill from the run");

    // The placeholder provider (infinite bounds, erroring state_at) was
    // replaced by the run trajectory provider: time bounds match the
    // canonical trajectory and sampling succeeds.
    let trajectory = adapter
        .trajectory(SPACECRAFT_ID)
        .expect("spacecraft trajectory should resolve");
    assert_eq!(
        request.state_provider.time_bounds(),
        trajectory.time_bounds()
    );
    request
        .state_provider
        .state_at(0.0, &context(&spice, &bodies))
        .expect("run provider should sample where the placeholder errored");

    assert_eq!(request.central_body, "earth");
    // Untouched request fields pass through.
    assert_eq!(request.time_span, (0.0, 120.0));
    assert_eq!(request.step_s, 60.0);
}

// ---------------------------------------------------------------------------
// attitude_samples_to_source (free fn, no kernel needed)
// ---------------------------------------------------------------------------

#[test]
fn attitude_samples_all_none_returns_none() {
    let times_s = [0.0, 10.0, 20.0];
    let attitudes: [Option<[f64; 4]>; 3] = [None, None, None];

    let source = attitude_samples_to_source(&times_s, &attitudes, 0.0)
        .expect("all-None samples are the translational lane");

    assert!(
        source.is_none(),
        "translational lanes must fall back to analytic pointing (None source)"
    );
}

#[test]
fn attitude_samples_all_some_builds_source_bit_exact_at_nodes() {
    let epoch_et_s = 1_000.0;
    let times_s = [0.0, 10.0, 20.0];
    let attitudes: Vec<Option<[f64; 4]>> = QUATS.iter().copied().map(Some).collect();

    let source = attitude_samples_to_source(&times_s, &attitudes, epoch_et_s)
        .expect("all-Some samples should build a source")
        .expect("source should be present");

    // FROZEN from_samples node-hit contract: querying epoch + node returns
    // the stored quaternion bit-exactly.
    for (node, expected) in times_s.iter().zip(QUATS.iter()) {
        let quat = source
            .attitude_at(epoch_et_s + node)
            .expect("node epoch should be in bounds");
        assert_quat_bits_eq(quat, *expected);
    }
}

#[test]
fn attitude_samples_mixed_presence_rejected() {
    let times_s = [0.0, 10.0, 20.0];
    let attitudes = [Some(QUATS[0]), None, Some(QUATS[2])];

    let err = attitude_samples_to_source(&times_s, &attitudes, 0.0)
        .expect_err("mixed presence must not silently drop attitude");

    assert!(
        err.to_string().contains("sample 1"),
        "error should name the first inconsistent sample index: {err}"
    );
}

#[test]
fn attitude_samples_length_mismatch_rejected() {
    let times_s = [0.0, 10.0, 20.0];
    let attitudes = [Some(QUATS[0]), Some(QUATS[1])];

    let err = attitude_samples_to_source(&times_s, &attitudes, 0.0)
        .expect_err("length mismatch should fail");

    let message = err.to_string();
    assert!(
        message.contains("3") && message.contains("2"),
        "error should name both lengths: {message}"
    );
}

// ---------------------------------------------------------------------------
// power_analysis() bridge
// ---------------------------------------------------------------------------

#[test]
fn power_analysis_method_borrows() {
    let spice = IdentitySpice;
    let bodies = BodyRegistry::default_solar_system();
    let run = run_unified_simulation(context(&spice, &bodies));

    let spacecraft_run = run
        .power_analysis()
        .spacecraft_run(SPACECRAFT_ID)
        .expect("adapter should resolve the spacecraft on a borrowed run");

    assert_eq!(spacecraft_run.id().as_str(), SPACECRAFT_ID);
    // The run stays borrowable/usable after the adapter lookup.
    assert_eq!(run.time_grid_s(), &[0.0, 60.0, 120.0]);
}
