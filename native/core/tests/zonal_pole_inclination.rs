//! Regression gate for the Earth zonal-harmonics pole orientation.
//!
//! The body catalog previously carried Earth's pole as `(RA 0.0, Dec 66.56)`
//! — the pole's ECLIPTIC latitude (90 - 23.44 deg obliquity) — instead of the
//! IAU/WGCCRE J2000 EQUATORIAL pole `(RA 0.0, Dec 90.0)`. J2 is symmetric
//! about the body spin axis, so tilting that axis 23.44 deg off the true pole
//! injected a spurious out-of-plane forcing that showed up as secular
//! inclination drift on inclined orbits.
//!
//! Physical criterion (FROZEN re-baselining policy: physics, not bit-parity):
//! under a correctly-oriented J2 field the osculating inclination of a
//! circular 53 deg LEO only exhibits short-period oscillations of order
//! `J2 * sin(2i) ~ 0.06 deg` peak-to-peak; there is NO secular term. Two
//! orbits must therefore keep the sampled inclination inside a 0.1 deg band.
//! With the tilted pole the drift blows through that band within the same
//! window (the companion test pins the discriminating power).

use native_core::{
    dynamics::{
        integrators::{IntegratorConfig, IntegratorMethod},
        propagation::{
            DiagnosticsOptions, EventOptions, NativeEventConfig, PropagationOptions,
            PropagationRequest, PropagationService,
        },
    },
    environment::{bodies::BodyRegistry, spice::SpiceBackend},
    mission::{
        scenario::{BodyId, DynamicsSpec, GravityPerturbationDecl, PerturbationSpec, ScenarioSpec},
        spacecraft::{FrameSpec, PhysicalProperties, Spacecraft, SpacecraftState, TimeTag},
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        validation::Validated,
    },
};

const MU_EARTH_KM3_S2: f64 = 398600.4418;
const ORBIT_RADIUS_KM: f64 = 7000.0;
const INCLINATION_DEG: f64 = 53.0;

/// No-op SPICE backend: the J2 pole rotation is analytic
/// (`RotationProvider::from_pole_ra_dec` built from the body catalog), so no
/// ephemeris or frame kernels are consulted.
#[derive(Clone, Copy)]
struct NoOpSpice;

impl SpiceBackend for NoOpSpice {
    fn load_kernels(&self) -> LeibnizResult<()> {
        Ok(())
    }

    fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
        Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
    }

    fn pxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
        Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
    }

    fn sxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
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

fn earth_j2_scenario() -> Validated<ScenarioSpec> {
    ScenarioSpec::new(
        DynamicsSpec::TwoBody,
        "J2000",
        Some(0.0),
        Some(BodyId::new("earth").expect("earth id is valid")),
        vec![BodyId::new("earth").expect("earth id is valid")],
        vec![PerturbationSpec::ZonalGravity(GravityPerturbationDecl {
            body: BodyId::new("earth").expect("earth id is valid"),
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
    let request = PropagationRequest::from_scenario_spec_with_spacecraft_state(
        earth_j2_scenario(),
        spacecraft,
        state,
        options,
        Default::default(),
    )
    .expect("request builds");

    let spice = NoOpSpice;
    let ctx = Context::new(&spice, bodies);
    let response = PropagationService::propagate(request, ctx).expect("J2 propagation runs");

    let trajectory = &response.trajectory;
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

/// The catalog Earth pole must be the J2000 EQUATORIAL pole: a J2-only run at
/// 53 deg inclination has no secular inclination drift, so two orbits stay
/// within a 0.1 deg band (short-period J2 wobble is ~0.06 deg peak-to-peak).
#[test]
fn j2_at_53_deg_inclination_has_no_secular_inclination_drift() {
    let bodies = BodyRegistry::default_solar_system();
    let earth = bodies.get("earth").expect("earth is in the catalog");
    assert_eq!(
        (earth.physical.pole_ra_deg, earth.physical.pole_dec_deg),
        (0.0, 90.0),
        "catalog Earth pole must be the IAU J2000 equatorial pole"
    );

    let range_deg = two_orbit_inclination_range_deg(&bodies);
    assert!(
        range_deg < 0.1,
        "two-orbit inclination range must stay under 0.1 deg with a correctly \
         oriented J2 pole, got {range_deg} deg"
    );
}

/// Discriminating power: with the old ecliptic-latitude pole (Dec 66.56) the
/// same run blows through the 0.1 deg band, so the gate above genuinely pins
/// the pole orientation and not just the integrator.
#[test]
fn tilted_j2_pole_regression_is_caught_by_the_inclination_gate() {
    let mut bodies = BodyRegistry::default_solar_system();
    let mut tilted_earth = bodies
        .get("earth")
        .expect("earth is in the catalog")
        .clone();
    tilted_earth.physical.pole_dec_deg = 66.56;
    bodies.register(tilted_earth);

    let range_deg = two_orbit_inclination_range_deg(&bodies);
    assert!(
        range_deg > 0.1,
        "a 23.44 deg pole tilt must produce an inclination excursion beyond the \
         0.1 deg gate within two orbits, got {range_deg} deg"
    );
}
