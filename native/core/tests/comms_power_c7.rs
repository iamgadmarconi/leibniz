//! C7 power subsystem and transmit-gating public-API integration tests.
//!
//! OWNER: c7-docs-validation-integration. This file compiles as a
//! separate crate: only `pub` items of native-core are reachable, so it
//! guards the re-export wiring of the C7 packages (the `mission/power`
//! spec home, the `comms/simulation/power` evaluation home, the
//! power-extended `DataFlowSim` march, the power-aware
//! `CommsDataFlowService`, and the `analysis::comms` telemetry power
//! group) and their composition with the landed C2/C6 machinery.
//!
//! FROZEN conventions under test:
//! - Solar input: `solar_irradiance_w_m2(d) · area · efficiency ·
//!   incidence · shadow_fraction` — the inverse-square irradiance at the
//!   spacecraft-to-sun range `d` (the house sun-flux convention shared
//!   with the SRP models) — with the CYLINDRICAL v1 shadow model reused
//!   VERBATIM from `environment/eclipse` (never re-derived).
//! - Battery: integrates `(input − loads)` with charge/discharge
//!   efficiencies, clamped BY CONSTRUCTION to the closed interval
//!   `[capacity·(1 − DoD), capacity]`, starting FULL.
//! - Transmit gate: evaluated deterministically at step start (ZOH —
//!   the decision is held across the whole step); transmitting requires
//!   the battery STRICTLY above the DoD floor AND the projected
//!   with-transmit step not breaching it.
//! - Gated-off intervals are recorded as `TransmitGateEvent` records
//!   (grid-quantized maximal runs).
//! - Power absent means ungated — the exact C6 behavior
//!   (regression-locked).
//! - Time is TDB `et` seconds past J2000 everywhere.
//! - Determinism: no RNG anywhere in C7 — bit-identical replay of every
//!   f64 channel, gate flag, event epoch, window epoch, and summary
//!   field is a test invariant.
//!
//! Fixtures are self-contained copies of the `comms_dataflow_c6.rs`
//! idiom: a per-file `SpiceBackend` stub with identity `sxform` (ECEF
//! equals J2000) AND an `spkezr` arm answering the sun query (target
//! NAIF `"10"`, observer earth `"399"`, frame `"J2000"`) with a
//! fabricated fixed sun state; `BodyRegistry::default_solar_system()`
//! (earth and sun present — the earth radius is read from the registry,
//! never hardcoded); the equatorial `GroundStationSpec` + X-band chain;
//! and straight-line flyby trajectories with closed-form shadow-cylinder
//! crossing epochs.

use native_core::{
    analysis::{
        access::{AccessConfig, AccessPass, StateProvider},
        comms::TransmitGateEvent,
        coverage::GroundStationSpec,
    },
    comms::{
        CommsDataFlowRequest, CommsDataFlowResponse, CommsDataFlowService, ContactRequest,
        ContactSource, DataFlowSim, DataGenerationProfile, GainPattern, GroundTerminalSpec,
        LinkBudgetRequest, LinkDirection,
        simulation::{
            DataFlowInput, PowerFlowInput, SECONDS_PER_HOUR, power::solar_irradiance_w_m2,
        },
    },
    dynamics::{
        dynamics::context::{StateLayout, UnitSystem},
        trajectory::{Trajectory, TrajectoryMetadata},
    },
    environment::{
        bodies::BodyRegistry,
        eclipse::cylindrical_shadow_fraction,
        frames::{Frame, FrameAxes, FrameOrigin, InertialAxes},
        rf::RfPropagationConfig,
        spice::{SpiceBackend, SpiceCapabilities, SpiceCapability},
    },
    math::{
        numerics::math::{norm3, sub3},
        rng::SeededRng,
    },
    mission::{
        comms::{
            AntennaSpec, CommsSubsystem, Polarization, ReceiverNoise, ReceiverSpec, RecorderSpec,
            TransmitterSpec,
        },
        power::{BatterySpec, LoadSpec, PowerSubsystem, SolarArrayPointing, SolarArraySpec},
        spacecraft::{PhysicalProperties, Spacecraft},
    },
    runtime::{context::Context, errors::LeibnizResult},
};

// ---------------------------------------------------------------------------
// SpiceBackend stub (the C6 idiom plus the fabricated sun ephemeris)
// ---------------------------------------------------------------------------

/// Identity 6x6 state transform for the sxform mock.
fn identity6() -> [[f64; 6]; 6] {
    let mut m = [[0.0; 6]; 6];
    for (i, row) in m.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    m
}

/// SPICE stub whose body-fixed rotation is the identity (ECEF equals
/// J2000, so the flyby geometry has closed forms) AND whose `spkezr`
/// answers the sun query (target NAIF `"10"`, observer earth `"399"`,
/// frame `"J2000"`) with a fabricated fixed position and zero velocity.
struct SunSpice {
    sun_pos_km: [f64; 3],
}

impl SpiceBackend for SunSpice {
    fn capabilities(&self) -> SpiceCapabilities {
        SpiceCapabilities::only(SpiceCapability::FrameTransforms)
            .with(SpiceCapability::EphemerisStates)
    }

    fn load_kernels(&self) -> LeibnizResult<()> {
        Ok(())
    }
    fn validate_body_fixed_frame(&self, _body_name: &str) -> LeibnizResult<String> {
        Ok("IAU_EARTH".to_string())
    }
    fn pxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
        Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
    }
    fn sxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
        Ok(identity6())
    }
    fn spkezr(
        &self,
        target: &str,
        _et: f64,
        frame: &str,
        _abcorr: &str,
        observer: &str,
    ) -> LeibnizResult<[f64; 6]> {
        if target == "10" && observer == "399" && frame == "J2000" {
            Ok([
                self.sun_pos_km[0],
                self.sun_pos_km[1],
                self.sun_pos_km[2],
                0.0,
                0.0,
                0.0,
            ])
        } else {
            unimplemented!("unexpected spkezr query: target {target} observer {observer}")
        }
    }
}

/// Plain identity stub with NO sun ephemeris — the exact C6 baseline
/// environment (the power-None path must never query the sun).
struct IdentitySpice;

impl SpiceBackend for IdentitySpice {
    fn capabilities(&self) -> SpiceCapabilities {
        SpiceCapabilities::only(SpiceCapability::FrameTransforms)
    }

    fn load_kernels(&self) -> LeibnizResult<()> {
        Ok(())
    }
    fn validate_body_fixed_frame(&self, _body_name: &str) -> LeibnizResult<String> {
        Ok("IAU_EARTH".to_string())
    }
    fn pxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
        Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
    }
    fn sxform(&self, _from: &str, _to: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
        Ok(identity6())
    }
    fn spkezr(
        &self,
        _target: &str,
        _et: f64,
        _frame: &str,
        _abcorr: &str,
        _observer: &str,
    ) -> LeibnizResult<[f64; 6]> {
        unimplemented!()
    }
}

// ---------------------------------------------------------------------------
// Fixtures: equatorial station, X-band chain, flyby trajectories
// ---------------------------------------------------------------------------

/// X-band downlink carrier, Hz.
const SC_FREQUENCY_HZ: f64 = 8.425e9;

/// Information bit rate, bit/s (the modem-absent scheduled drain rate).
const BIT_RATE_BPS: f64 = 2.0e6;

/// Required Eb/N0, dB.
const REQUIRED_EBN0_DB: f64 = 4.4;

/// Station elevation mask, degrees.
const MASK_DEG: f64 = 30.0;

/// Contact-search sample step, seconds — a POWER OF TWO so every
/// `rate · dt` volume and its division back are exact for dyadic rates.
const STEP_S: f64 = 64.0;

/// Fabricated sun placement (order 1 au on the −x axis): the flyby pins
/// the spacecraft at x = +7378.137 km, so the anti-sun shadow cylinder
/// extends along +x and a sample is dark iff its |y| is below the earth
/// radius.
const SUN_POS_KM: [f64; 3] = [-1.496e8, 0.0, 0.0];

/// Solar-array scalars: with `cell_efficiency = 225/1361` the lit solar
/// input is `S = solar_irradiance_w_m2(d) · 2.0 · (225/1361) ≈ 450 W`
/// (the fabricated sun sits within ~2e-4 of 1 au, so the inverse-square
/// irradiance is within ~3e-4 of the solar constant), and the lit net
/// power against the 225 W base load is ≈ +225 W.
const ARRAY_AREA_M2: f64 = 2.0;
const ARRAY_EFFICIENCY: f64 = 225.0 / 1361.0;

/// Base (housekeeping) load for the energy-balance fixture, W:
/// `225 W · 64 s / 3600 s/h = 4 Wh` per step (dyadic-exact), doubled to
/// 8 Wh by the 0.5 discharge efficiency.
const BASE_LOAD_W: f64 = 225.0;

/// Transmit load for the gating fixture, W: `225 W · 64 s / 3600 = 4 Wh`
/// per transmit step at unit efficiencies (dyadic-exact).
const TRANSMIT_LOAD_W: f64 = 225.0;

/// Earth-centered J2000 trajectory with a knot every 60 s of
/// `[0, t_end]` holding the given per-knot state closure (the C6
/// fixture idiom; linear motion interpolates exactly).
fn knotted_trajectory(t_end_s: f64, state_at: impl Fn(f64) -> [f64; 6]) -> Trajectory {
    let n_knots = (t_end_s / 60.0) as usize;
    let times: Vec<f64> = (0..=n_knots).map(|i| 60.0 * i as f64).collect();
    let mut states = Vec::with_capacity(times.len() * 6);
    for &t in &times {
        states.extend_from_slice(&state_at(t));
    }
    let frame = Frame {
        origin: FrameOrigin::CentralBody("earth".into()),
        axes: FrameAxes::Inertial(InertialAxes::J2000),
    };
    let meta = TrajectoryMetadata {
        epoch_et: Some(0.0),
        state_layout: StateLayout::Translational6,
        accepted_steps: times.len(),
        rejected_steps: 0,
    };
    Trajectory::new(
        times,
        states,
        6,
        frame,
        UnitSystem::DimensionalKm,
        meta,
        None,
    )
    .expect("fixture trajectory should build")
}

/// Straight-line flyby `[7378.137, y0 + vy·t, 0]` with knots covering
/// `[0, t_end]`.
fn flyby_trajectory(y0_km: f64, vy_km_s: f64, t_end_s: f64) -> Trajectory {
    knotted_trajectory(t_end_s, move |t| {
        [7378.137, y0_km + vy_km_s * t, 0.0, 0.0, vy_km_s, 0.0]
    })
}

/// Equatorial ground station (30 deg mask) with an X-band receive chain.
fn ground_terminal() -> GroundTerminalSpec {
    let station = GroundStationSpec::new("gs", 0.0, 0.0, 0.0, MASK_DEG, "earth", 6378.137)
        .expect("test ground station should be valid");
    GroundTerminalSpec::new(station)
        .with_antennas(vec![
            AntennaSpec::new(
                "dish",
                [0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0],
                [1.0, 0.0, 0.0],
                GainPattern::Gaussian {
                    peak_gain_dbi: 60.0,
                    half_power_beamwidth_rad: 0.02,
                },
                Polarization::Rhcp,
            )
            .expect("ground antenna should build"),
        ])
        .expect("antennas should validate")
        .with_receivers(vec![
            ReceiverSpec::new(
                "gs-rx",
                "dish",
                ReceiverNoise::SystemNoiseTemperature { temp_k: 100.0 },
                0.0,
            )
            .expect("ground receiver should build"),
        ])
        .expect("receivers should validate")
}

/// Spacecraft X-band transmit chain (transmitter name `sc-tx` — the
/// name the power loads must key).
fn spacecraft_subsystem() -> CommsSubsystem {
    CommsSubsystem::new()
        .with_antennas(vec![
            AntennaSpec::new(
                "hga",
                [0.0, 0.0, 1.0],
                [0.0, 0.0, 1.0],
                [1.0, 0.0, 0.0],
                GainPattern::Gaussian {
                    peak_gain_dbi: 40.0,
                    half_power_beamwidth_rad: 0.02,
                },
                Polarization::Rhcp,
            )
            .expect("spacecraft antenna should build"),
        ])
        .expect("antennas should validate")
        .with_transmitters(vec![
            TransmitterSpec::new("sc-tx", SC_FREQUENCY_HZ, 20.0, 1.5, "hga")
                .expect("spacecraft transmitter should build"),
        ])
        .expect("transmitters should validate")
}

/// Modem-free downlink contact search over the given flyby/span. The
/// hugely negative closure threshold makes the link gate non-binding, so
/// the windows are the 30 deg elevation windows.
fn contact_request(trajectory: Trajectory, time_span: (f64, f64)) -> ContactRequest {
    ContactRequest {
        link: LinkBudgetRequest {
            trajectory,
            terminal: ground_terminal(),
            spacecraft_comms: spacecraft_subsystem(),
            direction: LinkDirection::Downlink,
            transmitter: "sc-tx".to_string(),
            receiver: "gs-rx".to_string(),
            bit_rate_bps: BIT_RATE_BPS,
            required_ebn0_db: REQUIRED_EBN0_DB,
            time_span,
            sample_step_s: STEP_S,
            rf_propagation: RfPropagationConfig::FreeSpaceOnly,
            central_mu_km3_s2: 0.0,
            modem: None,
        },
        closure_threshold_db: -1.0e6,
        access_config: AccessConfig::default(),
        attitude: None,
    }
}

/// Recorder big enough that no in-window step ever starves and no step
/// ever overflows.
fn big_recorder() -> RecorderSpec {
    RecorderSpec::new(1.0e12, 1.0e11).expect("recorder should build")
}

/// A sun-tracking power subsystem keyed to `sc-tx`.
fn power_subsystem(battery: BatterySpec, base_load_w: f64, transmit_load_w: f64) -> PowerSubsystem {
    PowerSubsystem::new(
        SolarArraySpec::new(
            ARRAY_AREA_M2,
            ARRAY_EFFICIENCY,
            SolarArrayPointing::SunTracking,
        )
        .expect("solar array should build"),
        battery,
        LoadSpec::new(base_load_w, vec![("sc-tx".to_string(), transmit_load_w)])
            .expect("loads should build"),
    )
    .expect("power subsystem should build")
}

/// The full simulation request on the FROZEN default grid.
fn simulation_request(
    trajectory: Trajectory,
    time_span: (f64, f64),
    power: Option<PowerSubsystem>,
) -> CommsDataFlowRequest {
    CommsDataFlowRequest {
        source: ContactSource::Ground(contact_request(trajectory, time_span)),
        generation: DataGenerationProfile::ConstantRate { rate_bps: 1000.0 },
        recorder: big_recorder(),
        sim_step_s: None,
        overhead_efficiency: 1.0,
        power,
        schedule: None,
    }
}

/// ECLIPSE-CROSSING geometry: `y(t) = −8000 + 20·t` km over the span
/// `(0, 2496]` s — the spacecraft starts lit (|y| above the earth
/// radius), enters the anti-sun shadow cylinder at the closed-form epoch
/// `t1 = (8000 − R)/20` s, exits at `t2 = (8000 + R)/20` s, and stays
/// lit afterwards (a rectangular lit/dark/lit profile).
const CROSSING_Y0_KM: f64 = -8000.0;
const CROSSING_VY_KM_S: f64 = 20.0;
const CROSSING_SPAN: (f64, f64) = (0.0, 2496.0);

fn crossing_trajectory() -> Trajectory {
    flyby_trajectory(CROSSING_Y0_KM, CROSSING_VY_KM_S, 2520.0)
}

/// Energy-balance battery: capacity 32 Wh, DoD limit 0.71875 (dyadic:
/// floor exactly 32·0.28125 = 9 Wh, headroom 23 Wh — deliberately NOT a
/// multiple of the 8 Wh dark step, so the floor clamp is exercised), and
/// 0.5/0.5 efficiencies (dark step −225·64/3600/0.5 = −8 Wh exact; lit
/// step ≈ +2 Wh).
fn energy_balance_battery() -> BatterySpec {
    BatterySpec::new(32.0, 0.71875, 0.5, 0.5).expect("battery should build")
}

/// The energy-balance request: crossing geometry, base load 225 W, a
/// ZERO transmit load keyed to `sc-tx` (rule f4 satisfied; the load is
/// the base load at every step, transmitting or not, so the battery
/// trajectory is a pure lit/dark piecewise-linear closed form).
fn energy_balance_request() -> CommsDataFlowRequest {
    simulation_request(
        crossing_trajectory(),
        CROSSING_SPAN,
        Some(power_subsystem(energy_balance_battery(), BASE_LOAD_W, 0.0)),
    )
}

/// TOTAL-ECLIPSE geometry (the C6 flyby): `y(t) = −3000 + 5·t` km over
/// `(0, 1216]` s — |y| stays below the earth radius for the whole span,
/// so the solar channel is exactly 0.0 everywhere.
const ECLIPSE_Y0_KM: f64 = -3000.0;
const ECLIPSE_VY_KM_S: f64 = 5.0;
const ECLIPSE_SPAN: (f64, f64) = (0.0, 1216.0);

fn eclipse_trajectory() -> Trajectory {
    flyby_trajectory(ECLIPSE_Y0_KM, ECLIPSE_VY_KM_S, 1260.0)
}

/// The gating battery: capacity 128 Wh, DoD limit 0.25 (floor exactly
/// 96 Wh, headroom 32 Wh), unit efficiencies — with the 225 W transmit
/// load over 64 s steps (4 Wh each, dyadic-exact) exactly
/// `k = 32 / 4 = 8` in-window steps transmit before the gate closes.
fn gated_request() -> CommsDataFlowRequest {
    let battery = BatterySpec::new(128.0, 0.25, 1.0, 1.0).expect("battery should build");
    simulation_request(
        eclipse_trajectory(),
        ECLIPSE_SPAN,
        Some(power_subsystem(battery, 0.0, TRANSMIT_LOAD_W)),
    )
}

/// The same request with `power: None` (the C6 shape).
fn ungated_request() -> CommsDataFlowRequest {
    simulation_request(eclipse_trajectory(), ECLIPSE_SPAN, None)
}

// ---------------------------------------------------------------------------
// Shared helpers
// ---------------------------------------------------------------------------

/// Simulate under the sun-capable stub and the default solar-system
/// registry (earth and sun present).
fn simulate_with_sun(request: CommsDataFlowRequest) -> CommsDataFlowResponse {
    let spice = SunSpice {
        sun_pos_km: SUN_POS_KM,
    };
    let bodies = BodyRegistry::default_solar_system();
    let ctx = Context::new(&spice, &bodies);
    CommsDataFlowService::simulate(request, ctx).expect("simulate should succeed")
}

/// Simulate under the plain C6 environment (no sun ephemeris, EMPTY
/// body registry) — only valid for power-None requests.
fn simulate_c6_baseline(request: CommsDataFlowRequest) -> CommsDataFlowResponse {
    let spice = IdentitySpice;
    let bodies = BodyRegistry::new();
    let ctx = Context::new(&spice, &bodies);
    CommsDataFlowService::simulate(request, ctx).expect("simulate should succeed")
}

/// The earth radius read from the default registry (never hardcoded).
fn registry_earth_radius_km() -> f64 {
    BodyRegistry::default_solar_system()
        .get("earth")
        .expect("earth should be in the default registry")
        .radius_km
}

fn assert_bits_identical(a: &[f64], b: &[f64], channel: &str) {
    assert_eq!(a.len(), b.len(), "channel {channel} length");
    for (i, (x, y)) in a.iter().zip(b).enumerate() {
        assert_eq!(
            x.to_bits(),
            y.to_bits(),
            "channel {channel} sample {i}: {x} vs {y}"
        );
    }
}

/// Relative-tolerance assert: |got − expected| <= tol · max(1, |expected|).
fn assert_rel(got: f64, expected: f64, tol: f64, what: &str) {
    let bound = tol * f64::max(1.0, expected.abs());
    assert!(
        (got - expected).abs() <= bound,
        "{what}: got {got}, expected {expected} (tolerance {bound})"
    );
}

// ---------------------------------------------------------------------------
// (1) MILESTONE KEY TEST: energy balance — piecewise-linear breakpoints
// ---------------------------------------------------------------------------

/// MILESTONE KEY TEST (plan oracle: energy balance closed form over a
/// synthetic orbit, 1e-6 RELATIVE): a full `CommsDataFlowService` run
/// over the eclipse-crossing flyby (rectangular lit/dark/lit solar
/// profile with closed-form shadow-cylinder crossing epochs
/// `t = (8000 ∓ R)/20` s, R the REGISTRY earth radius). The `battery_wh`
/// channel is piecewise linear with the FROZEN closed-form slopes —
/// `(S − base)·charge_eff/3600` Wh/s while lit and charging,
/// `−base/discharge_eff/3600` Wh/s while dark — clamped at the DoD floor
/// and at capacity; every sample and every breakpoint (eclipse
/// entry/exit grid indices, floor/capacity clamp onsets) is asserted to
/// 1e-6 relative against the closed form. The tolerance is 1e-6 (not
/// tighter) because the lit level `S` carries the inverse-square
/// irradiance at the per-sample spacecraft-to-sun range, which drifts
/// by < 1e-7 relative across the span (~1e4 km of motion against a
/// ~1 au range); the closed form uses one representative lit level.
#[test]
fn energy_balance_piecewise_linear_breakpoints() {
    let response = simulate_with_sun(energy_balance_request());
    let telemetry = &response.telemetry;
    let n = telemetry.len();
    assert_eq!(n, 40, "the crossing span holds 40 samples on the 64 s grid");
    assert_eq!(telemetry.battery_wh.len(), n);
    assert_eq!(telemetry.solar_input_w.len(), n);
    assert_eq!(telemetry.load_w.len(), n);

    // Closed-form crossing epochs from the REGISTRY earth radius.
    let earth_radius_km = registry_earth_radius_km();
    let t1 = (-CROSSING_Y0_KM - earth_radius_km) / CROSSING_VY_KM_S;
    let t2 = (-CROSSING_Y0_KM + earth_radius_km) / CROSSING_VY_KM_S;
    // Grid indices: sample i is dark iff t1 < 64·i < t2 (the crossing
    // epochs never land exactly on the dyadic grid).
    let first_dark = (t1 / STEP_S).floor() as usize + 1;
    let last_dark = (t2 / STEP_S).ceil() as usize - 1;
    assert!(
        first_dark >= 1 && last_dark < n - 1,
        "dark segment interior"
    );
    for (i, &solar_w) in telemetry.solar_input_w.iter().enumerate() {
        if (first_dark..=last_dark).contains(&i) {
            assert_eq!(solar_w, 0.0, "sample {i} must be dark (exactly 0.0 W)");
        } else {
            assert!(solar_w > 0.0, "sample {i} must be lit");
        }
    }

    // FROZEN closed-form per-step deltas, replicating the frozen op
    // order: energy = net · dt / SECONDS_PER_HOUR, then · charge_eff
    // (charging) or / discharge_eff (discharging).
    let battery = energy_balance_battery();
    let capacity_wh = battery.capacity_wh();
    let floor_wh = battery.floor_wh();
    // Lit solar input, the frozen factor order (incidence and shadow
    // both exactly 1.0 for a lit sun-tracking sample), with the
    // inverse-square irradiance at the fixture's t = 0 spacecraft-to-sun
    // range as the representative lit level (the per-sample range drifts
    // by < 1e-8 relative across the span — covered by the 1e-6
    // tolerances below).
    let d0 = norm3(sub3(SUN_POS_KM, [7378.137, CROSSING_Y0_KM, 0.0]));
    let s_lit_w = solar_irradiance_w_m2(d0) * ARRAY_AREA_M2 * ARRAY_EFFICIENCY * 1.0 * 1.0;
    let lit_step_wh =
        (s_lit_w - BASE_LOAD_W) * STEP_S / SECONDS_PER_HOUR * battery.charge_efficiency();
    let dark_step_wh = -BASE_LOAD_W * STEP_S / SECONDS_PER_HOUR / battery.discharge_efficiency();
    assert_eq!(dark_step_wh, -8.0, "the dark step is dyadic-exact");
    // Nominal scale sanity: the ~1-au inverse-square factor shifts the
    // 2 Wh lit step by ~1.3e-4 relative.
    assert_rel(lit_step_wh, 2.0, 1e-3, "lit charge step");

    // Breakpoint indices from the closed form: the first dark STEP is
    // first_dark (battery[first_dark] still full); the floor clamp
    // onsets ceil(headroom / dark_step) steps later; recharge starts at
    // last_dark + 1; the capacity clamp onsets ceil(headroom / lit_step)
    // steps after that.
    let headroom_wh = capacity_wh - floor_wh;
    let floor_onset = first_dark + (headroom_wh / -dark_step_wh).ceil() as usize;
    let recharge_start = last_dark + 1;
    let capacity_onset = recharge_start + (headroom_wh / lit_step_wh).ceil() as usize;
    assert!(
        floor_onset < recharge_start,
        "the eclipse must reach the floor"
    );
    assert!(
        capacity_onset < n,
        "the recharge must reach capacity in-span"
    );

    // Piecewise-linear closed form at every sample, 1e-6 relative (the
    // representative-lit-level drift bound documented above).
    for (i, &got) in telemetry.battery_wh.iter().enumerate() {
        let expected = if i <= first_dark {
            // Lit and full: the charge step clamps at capacity exactly.
            capacity_wh
        } else if i <= recharge_start {
            // Dark discharge at the frozen slope, floored at the clamp.
            f64::max(
                capacity_wh + dark_step_wh * (i - first_dark) as f64,
                floor_wh,
            )
        } else {
            // Lit recharge at the frozen slope, capped at capacity.
            f64::min(
                floor_wh + lit_step_wh * (i - recharge_start) as f64,
                capacity_wh,
            )
        };
        assert_rel(got, expected, 1e-6, &format!("battery_wh[{i}]"));
    }

    // Explicit breakpoint samples, 1e-6 relative.
    assert_rel(
        telemetry.battery_wh[first_dark],
        capacity_wh,
        1e-6,
        "eclipse entry: still full",
    );
    assert_rel(
        telemetry.battery_wh[floor_onset],
        floor_wh,
        1e-6,
        "floor clamp onset",
    );
    assert!(
        telemetry.battery_wh[floor_onset - 1] > floor_wh,
        "the sample before the floor onset sits above the floor"
    );
    assert_rel(
        telemetry.battery_wh[recharge_start],
        floor_wh,
        1e-6,
        "eclipse exit: at the floor",
    );
    assert_rel(
        telemetry.battery_wh[capacity_onset],
        capacity_wh,
        1e-6,
        "capacity clamp onset",
    );
    assert!(
        telemetry.battery_wh[capacity_onset - 1] < capacity_wh,
        "the sample before the capacity onset sits below capacity"
    );

    // Slope checks on the open segments (consecutive differences).
    for i in first_dark..floor_onset - 1 {
        assert_rel(
            telemetry.battery_wh[i + 1] - telemetry.battery_wh[i],
            dark_step_wh,
            1e-6,
            &format!("dark slope at step {i}"),
        );
    }
    for i in recharge_start..capacity_onset - 1 {
        assert_rel(
            telemetry.battery_wh[i + 1] - telemetry.battery_wh[i],
            lit_step_wh,
            1e-6,
            &format!("lit slope at step {i}"),
        );
    }

    // The transmit load is zero, so the recorded load is the base load
    // at every sample (transmitting or not, gated or not).
    for (i, &load_w) in telemetry.load_w.iter().enumerate() {
        assert_eq!(load_w, BASE_LOAD_W, "load_w[{i}]");
    }
}

// ---------------------------------------------------------------------------
// (2) MILESTONE KEY TEST: eclipse fractions vs the environment reference
// ---------------------------------------------------------------------------

/// MILESTONE KEY TEST (plan oracle: eclipse fractions vs the
/// `environment/eclipse` reference; `to_bits` tolerance 0 plus the
/// closed-form crossing within one grid step): every
/// `telemetry.solar_input_w` sample bit-equals a test-side recomputation
/// through the PUBLIC `cylindrical_shadow_fraction`, the PUBLIC
/// `solar_irradiance_w_m2` inverse-square irradiance, and the PUBLIC
/// spec getters (`solar_irradiance_w_m2(d) · area · efficiency ·
/// incidence · nu`, the frozen factor order, `d` the spacecraft-to-sun
/// range through the same `sub3`/`norm3` ops) on the same sampled state
/// and fabricated sun; the dark-sample count matches the closed-form
/// shadow-cylinder crossing epochs within one grid step.
#[test]
fn eclipse_fractions_match_reference() {
    let response = simulate_with_sun(energy_balance_request());
    let telemetry = &response.telemetry;
    let n = telemetry.len();
    assert_eq!(telemetry.solar_input_w.len(), n);

    // Test-side recomputation over the SAME public code path: the
    // Trajectory StateProvider and the frozen cylindrical shadow, with
    // the spec scalars read through the public getters.
    let spice = SunSpice {
        sun_pos_km: SUN_POS_KM,
    };
    let bodies = BodyRegistry::default_solar_system();
    let ctx = Context::new(&spice, &bodies);
    let earth_radius_km = registry_earth_radius_km();
    let trajectory = crossing_trajectory();
    let array = SolarArraySpec::new(
        ARRAY_AREA_M2,
        ARRAY_EFFICIENCY,
        SolarArrayPointing::SunTracking,
    )
    .expect("solar array should build");
    assert_eq!(array.pointing(), SolarArrayPointing::SunTracking);

    let (mut lit, mut dark) = (0_usize, 0_usize);
    for i in 0..n {
        let t_i = CROSSING_SPAN.0 + i as f64 * STEP_S;
        assert_eq!(
            telemetry.times_s[i].to_bits(),
            t_i.to_bits(),
            "sample {i} grid time"
        );
        let state = StateProvider::state_at(&trajectory, t_i, &ctx).expect("state should sample");
        let sc_pos = [state[0], state[1], state[2]];
        let nu = cylindrical_shadow_fraction(sc_pos, SUN_POS_KM, [0.0; 3], earth_radius_km)
            .expect("valid eclipse geometry");
        // The frozen factor order through the PUBLIC irradiance helper
        // and spec getters; sun-tracking incidence is exactly 1.0; the
        // spacecraft-to-sun range through the same sub3/norm3 ops.
        let expected = solar_irradiance_w_m2(norm3(sub3(SUN_POS_KM, sc_pos)))
            * array.area_m2()
            * array.cell_efficiency()
            * 1.0
            * nu;
        assert_eq!(
            telemetry.solar_input_w[i].to_bits(),
            expected.to_bits(),
            "solar_input_w[{i}]: got {}, expected {expected}",
            telemetry.solar_input_w[i]
        );
        if telemetry.solar_input_w[i] == 0.0 {
            dark += 1;
        } else {
            lit += 1;
        }
    }
    assert!(
        lit >= 2 && dark >= 2,
        "non-vacuous: {lit} lit / {dark} dark"
    );

    // Dark-fraction closed form within ONE grid step: the dark dwell is
    // `(t2 − t1) = 2R/vy` seconds, so the dark-sample count matches
    // `2R/(vy·dt)` within one.
    let expected_dark_steps = 2.0 * earth_radius_km / CROSSING_VY_KM_S / STEP_S;
    assert!(
        (dark as f64 - expected_dark_steps).abs() <= 1.0,
        "dark samples {dark} vs closed form {expected_dark_steps} (within one grid step)"
    );
}

/// REGRESSION (explicit `sim_step_s` powered march): the solar series
/// must be evaluated EXACTLY on the sim grid `t_i = i · dt` — never
/// ZOH-held from the coarser contact-source grid. The crossing fixture
/// at `sim_step_s = 32` (half the 64 s contact step) places BOTH
/// shadow-cylinder edges strictly inside the FIRST half of a source
/// interval (`t1 ≈ 81.1 s` in `(64, 96)`, `t2 ≈ 718.9 s` in
/// `(704, 736)`), so the refined odd samples at 96 s (dark) and 736 s
/// (lit) disagree with their ZOH floor-index source neighbors at 64 s
/// (lit) and 704 s (dark) — a solar channel sampled through the ZOH
/// source index would still pass the length validation but flip those
/// samples and shift the battery march. Every sample bit-equals the
/// exact sim-grid recomputation, and the battery march consumes the
/// refined series (dyadic closed form at the eclipse entry).
#[test]
fn explicit_sim_step_solar_series_marches_the_sim_grid() {
    const SIM_STEP_S: f64 = 32.0;
    let mut request = energy_balance_request();
    request.sim_step_s = Some(SIM_STEP_S);
    let response = simulate_with_sun(request);
    let telemetry = &response.telemetry;
    let n = telemetry.len();
    assert_eq!(n, 79, "the 2496 s span holds 79 samples on the 32 s grid");
    assert_eq!(telemetry.solar_input_w.len(), n);
    assert_eq!(telemetry.battery_wh.len(), n);

    // Closed-form shadow-cylinder crossing epochs from the REGISTRY
    // earth radius; the fixture must place each edge strictly inside
    // the FIRST half of a source interval, where exact sim-grid
    // evaluation and a ZOH source-grid hold disagree at the refined odd
    // sample ending that half.
    let earth_radius_km = registry_earth_radius_km();
    let t1 = (-CROSSING_Y0_KM - earth_radius_km) / CROSSING_VY_KM_S;
    let t2 = (-CROSSING_Y0_KM + earth_radius_km) / CROSSING_VY_KM_S;
    assert!(64.0 < t1 && t1 < 96.0, "entry edge in (64, 96): t1 = {t1}");
    assert!(
        704.0 < t2 && t2 < 736.0,
        "exit edge in (704, 736): t2 = {t2}"
    );

    // Every sample bit-equals the exact recomputation ON THE SIM GRID
    // through the same public path (StateProvider + irradiance + frozen
    // cylindrical shadow, the frozen factor order).
    let spice = SunSpice {
        sun_pos_km: SUN_POS_KM,
    };
    let bodies = BodyRegistry::default_solar_system();
    let ctx = Context::new(&spice, &bodies);
    let trajectory = crossing_trajectory();
    for i in 0..n {
        let t_i = CROSSING_SPAN.0 + i as f64 * SIM_STEP_S;
        assert_eq!(
            telemetry.times_s[i].to_bits(),
            t_i.to_bits(),
            "sample {i} grid time"
        );
        let state = StateProvider::state_at(&trajectory, t_i, &ctx).expect("state should sample");
        let sc_pos = [state[0], state[1], state[2]];
        let nu = cylindrical_shadow_fraction(sc_pos, SUN_POS_KM, [0.0; 3], earth_radius_km)
            .expect("valid eclipse geometry");
        let expected = solar_irradiance_w_m2(norm3(sub3(SUN_POS_KM, sc_pos)))
            * ARRAY_AREA_M2
            * ARRAY_EFFICIENCY
            * 1.0
            * nu;
        assert_eq!(
            telemetry.solar_input_w[i].to_bits(),
            expected.to_bits(),
            "solar_input_w[{i}]: got {}, expected {expected}",
            telemetry.solar_input_w[i]
        );
    }

    // The eclipse-edge samples that pin the march grid: the refined odd
    // sample is dark at entry (96 s) and lit at exit (736 s) although
    // its ZOH floor-index source neighbor (64 s / 704 s) says otherwise.
    assert!(
        telemetry.solar_input_w[2] > 0.0,
        "64 s (source-coincident) must be lit"
    );
    assert_eq!(
        telemetry.solar_input_w[3], 0.0,
        "96 s (refined) must be dark — a ZOH source hold would keep it lit"
    );
    assert_eq!(
        telemetry.solar_input_w[22], 0.0,
        "704 s (source-coincident) must be dark"
    );
    assert!(
        telemetry.solar_input_w[23] > 0.0,
        "736 s (refined) must be lit — a ZOH source hold would keep it dark"
    );

    // The battery march consumes the refined series: lit charge steps
    // clamp at capacity through sample 3, then the first dark step —
    // the refined sample at 96 s — costs exactly
    // 225 W · 32 s / 3600 / 0.5 = 4 Wh (dyadic). A ZOH-held solar
    // channel would keep sample 3 lit and battery_wh[4] at capacity.
    assert_eq!(telemetry.battery_wh[3].to_bits(), 32.0_f64.to_bits());
    assert_eq!(telemetry.battery_wh[4].to_bits(), 28.0_f64.to_bits());
}

// ---------------------------------------------------------------------------
// (3) MILESTONE KEY TEST: gated-vs-ungated volume delta, analytic
// ---------------------------------------------------------------------------

/// MILESTONE KEY TEST (plan oracle: gated-vs-ungated downlink volume
/// delta, analytic; exact dyadic `to_bits`, fallback 1e-12 relative):
/// under the total-eclipse sun placement (solar exactly 0.0 everywhere)
/// with dyadic battery numbers — capacity 128 Wh, DoD 0.25 (floor
/// 96 Wh, headroom 32 Wh), unit efficiencies, transmit load 225 W over
/// 64 s steps (4 Wh each) — exactly `k = 8` in-window steps transmit
/// before the gate closes. The `total_downlinked_bits` delta between the
/// power-None and power-Some runs equals `(m − k) · rate · dt` exactly,
/// the recorded `TransmitGateEvent` interval matches the closed form,
/// and every gated sample drains exactly 0.0.
#[test]
fn gated_vs_ungated_volume_delta_analytic() {
    let gated = simulate_with_sun(gated_request());
    let ungated = simulate_with_sun(ungated_request());

    // Total eclipse: the solar channel is exactly 0.0 everywhere.
    assert!(
        gated.telemetry.solar_input_w.iter().all(|&w| w == 0.0),
        "total-eclipse placement must zero the whole solar channel"
    );
    assert_eq!(gated.windows.len(), 1, "the flyby is a single pass");

    // m: ungated in-window transmit steps (no step follows the final
    // sample); k: headroom / per-step drop = 32 Wh / 4 Wh.
    let n = ungated.telemetry.len();
    let m = (0..n - 1)
        .filter(|&i| ungated.telemetry.link_closed[i])
        .count();
    let k = 8_usize;
    assert!(m > k, "the pass must outlast the battery: m = {m}");

    // Volume delta: exact dyadic to_bits, 1e-12 relative fallback.
    let delta = ungated.summary.total_downlinked_bits - gated.summary.total_downlinked_bits;
    let expected = (m - k) as f64 * BIT_RATE_BPS * STEP_S;
    assert!(
        delta.to_bits() == expected.to_bits() || (delta - expected).abs() <= 1e-12 * expected.abs(),
        "downlink volume delta: got {delta}, expected {expected}"
    );

    // Closed-form gated interval: the single pass is contiguous, so the
    // gated samples are exactly the in-window steps after the k-th and
    // the flags collapse into ONE event spanning them.
    let first_in_window = (0..n)
        .find(|&i| ungated.telemetry.link_closed[i])
        .expect("the pass must exist");
    let gated_start = first_in_window + k;
    let gated_end = first_in_window + m - 1;
    for i in 0..n {
        let expected_gated = (gated_start..=gated_end).contains(&i);
        assert_eq!(
            gated.telemetry.transmit_gated[i], expected_gated,
            "transmit_gated[{i}]"
        );
        if expected_gated {
            assert_eq!(
                gated.telemetry.downlink_rate_bps[i], 0.0,
                "gated sample {i} must drain exactly 0.0"
            );
        }
    }
    assert_eq!(
        gated.telemetry.transmit_gate_events,
        vec![TransmitGateEvent {
            start_et_s: gated.telemetry.times_s[gated_start],
            end_et_s: gated.telemetry.times_s[gated_end],
        }],
        "the gate flags collapse into the closed-form event"
    );

    // The battery discharges to the floor bit-exactly and holds there
    // (start-full, 4 Wh per transmit step, min/max clamp).
    assert_eq!(gated.telemetry.battery_wh[0].to_bits(), 128.0_f64.to_bits());
    assert_eq!(
        gated.telemetry.battery_wh[gated_start].to_bits(),
        96.0_f64.to_bits(),
        "the k-th transmit step lands the battery exactly on the floor"
    );

    // The RF chain is untouched by the power gate.
    assert_bits_identical(
        &gated.telemetry.margin_db,
        &ungated.telemetry.margin_db,
        "margin_db",
    );
    assert_eq!(gated.telemetry.link_closed, ungated.telemetry.link_closed);
}

// ---------------------------------------------------------------------------
// (4) MILESTONE KEY TEST: battery bounds property over a seeded sweep
// ---------------------------------------------------------------------------

/// MILESTONE KEY TEST (plan oracle: battery bounds, EXACT by
/// construction of the min/max clamp): a seeded deterministic sweep
/// (`SeededRng::substream`, test-side) of 64 scenarios through the
/// PUBLIC `DataFlowSim` + `PowerFlowInput` surface — at every sample
/// `floor_wh <= battery_wh <= capacity_wh` holds EXACTLY, the battery
/// starts FULL (bit-exact), and a gated sample implies the link was
/// closed with an achieved drain of exactly 0.0.
#[test]
fn battery_bounds_property() {
    let mut rng = SeededRng::substream(7, "comms.power.c7.bounds");
    let mut gated_samples = 0_usize;
    for scenario in 0..64 {
        let capacity_wh = rng.uniform_range(50.0, 500.0);
        let dod = rng.uniform_range(0.1, 0.9);
        let charge_eff = rng.uniform_range(0.5, 1.0);
        let discharge_eff = rng.uniform_range(0.5, 1.0);
        let battery = BatterySpec::new(capacity_wh, dod, charge_eff, discharge_eff)
            .expect("battery should build");
        let base_load_w = rng.uniform_range(0.0, 200.0);
        let transmit_load_w = rng.uniform_range(0.0, 300.0);
        let step_s = rng.uniform_range(0.5, 120.0);
        let n = 256 + (rng.next_u64() % 64) as usize;

        // Solar series: a constant lit level with one contiguous
        // eclipse gap zeroed.
        let lit_w = rng.uniform_range(0.0, 800.0);
        let mut solar_input_w = vec![lit_w; n];
        let gap_start = (rng.next_u64() as usize) % n;
        let gap_len = 1 + (rng.next_u64() as usize) % (n / 2);
        let gap_end = usize::min(gap_start + gap_len, n);
        solar_input_w[gap_start..gap_end].fill(0.0);

        let link_closed: Vec<bool> = (0..n).map(|_| rng.uniform() < 0.6).collect();
        let drain_rate_bps = vec![rng.uniform_range(0.0, 2.0e6); n];
        let profile = DataGenerationProfile::ConstantRate {
            rate_bps: rng.uniform_range(0.0, 1.0e5),
        };
        let recorder =
            RecorderSpec::new(1.0e9, rng.uniform_range(0.0, 1.0e9)).expect("recorder should build");

        let out = DataFlowSim::run(&DataFlowInput {
            profile: &profile,
            recorder: &recorder,
            step_s,
            drain_rate_bps: &drain_rate_bps,
            link_closed: &link_closed,
            power: Some(PowerFlowInput {
                battery: &battery,
                base_load_w,
                transmit_load_w,
                solar_input_w: &solar_input_w,
            }),
        })
        .expect("power march should run");

        assert_eq!(out.battery_wh.len(), n, "scenario {scenario} battery_wh");
        assert_eq!(out.load_w.len(), n, "scenario {scenario} load_w");
        assert_eq!(
            out.transmit_gated.len(),
            n,
            "scenario {scenario} transmit_gated"
        );
        // Start-full convention, bit-exact.
        assert_eq!(
            out.battery_wh[0].to_bits(),
            battery.capacity_wh().to_bits(),
            "scenario {scenario} must start full"
        );
        let floor_wh = battery.floor_wh();
        for (i, (&wh, &gated)) in out.battery_wh.iter().zip(&out.transmit_gated).enumerate() {
            // EXACT bounds — the min/max clamp guarantees them by
            // construction for every (including non-dyadic) bound.
            assert!(
                floor_wh <= wh && wh <= capacity_wh,
                "scenario {scenario} battery_wh[{i}] = {wh} outside [{floor_wh}, {capacity_wh}]"
            );
            if gated {
                gated_samples += 1;
                assert!(
                    link_closed[i],
                    "scenario {scenario} sample {i}: gated implies link closed"
                );
                assert_eq!(
                    out.downlink_rate_bps[i], 0.0,
                    "scenario {scenario} sample {i}: gated implies zero drain"
                );
            }
        }
    }
    assert!(
        gated_samples > 0,
        "the sweep must exercise the transmit gate"
    );
}

// ---------------------------------------------------------------------------
// (5) power: None is the C6 behavior, regression-locked
// ---------------------------------------------------------------------------

/// C6 REGRESSION LOCK: the gated fixture with its power block removed
/// yields EMPTY power channels/events, passes the telemetry shape
/// validation, and bit-identically reproduces every C6 channel, window,
/// and summary field of a request that never mentions power — run under
/// the plain C6 environment (no sun ephemeris, EMPTY body registry), so
/// the power seam demonstrably never touches the ungated path.
#[test]
fn power_absent_is_c6_regression() {
    // The powered fixture with the power block stripped.
    let mut stripped = gated_request();
    stripped.power = None;
    let unpowered = simulate_with_sun(stripped);

    // A request that never mentions power, under the C6 environment.
    let baseline = simulate_c6_baseline(ungated_request());

    // Empty power group; the telemetry still validates.
    assert!(unpowered.telemetry.battery_wh.is_empty());
    assert!(unpowered.telemetry.solar_input_w.is_empty());
    assert!(unpowered.telemetry.load_w.is_empty());
    assert!(unpowered.telemetry.transmit_gated.is_empty());
    assert!(unpowered.telemetry.transmit_gate_events.is_empty());
    unpowered
        .telemetry
        .validate()
        .expect("the power-None telemetry must validate");

    // Every C6 channel bit-identical.
    for (a, b, name) in [
        (
            &baseline.telemetry.times_s,
            &unpowered.telemetry.times_s,
            "times_s",
        ),
        (
            &baseline.telemetry.recorder_fill_bits,
            &unpowered.telemetry.recorder_fill_bits,
            "recorder_fill_bits",
        ),
        (
            &baseline.telemetry.generation_rate_bps,
            &unpowered.telemetry.generation_rate_bps,
            "generation_rate_bps",
        ),
        (
            &baseline.telemetry.downlink_rate_bps,
            &unpowered.telemetry.downlink_rate_bps,
            "downlink_rate_bps",
        ),
        (
            &baseline.telemetry.margin_db,
            &unpowered.telemetry.margin_db,
            "margin_db",
        ),
        (
            &baseline.telemetry.cumulative_generated_bits,
            &unpowered.telemetry.cumulative_generated_bits,
            "cumulative_generated_bits",
        ),
        (
            &baseline.telemetry.cumulative_downlinked_bits,
            &unpowered.telemetry.cumulative_downlinked_bits,
            "cumulative_downlinked_bits",
        ),
        (
            &baseline.telemetry.cumulative_dropped_bits,
            &unpowered.telemetry.cumulative_dropped_bits,
            "cumulative_dropped_bits",
        ),
    ] {
        assert_bits_identical(a, b, name);
    }
    assert_eq!(
        baseline.telemetry.link_closed,
        unpowered.telemetry.link_closed
    );
    assert_eq!(
        baseline.telemetry.capacity_bits.to_bits(),
        unpowered.telemetry.capacity_bits.to_bits()
    );

    // Windows and summary bit-identical.
    assert_eq!(baseline.windows.len(), unpowered.windows.len());
    assert!(!baseline.windows.is_empty());
    for (a, b) in baseline.windows.iter().zip(&unpowered.windows) {
        assert_eq!(a.start_epoch_et().to_bits(), b.start_epoch_et().to_bits());
        assert_eq!(a.end_epoch_et().to_bits(), b.end_epoch_et().to_bits());
        assert_eq!(a.duration_s().to_bits(), b.duration_s().to_bits());
    }
    assert_eq!(
        baseline.summary.total_generated_bits.to_bits(),
        unpowered.summary.total_generated_bits.to_bits()
    );
    assert_eq!(
        baseline.summary.total_downlinked_bits.to_bits(),
        unpowered.summary.total_downlinked_bits.to_bits()
    );
    assert_eq!(
        baseline.summary.total_dropped_bits.to_bits(),
        unpowered.summary.total_dropped_bits.to_bits()
    );
    assert_eq!(baseline.summary.pass_count, unpowered.summary.pass_count);
    assert_eq!(
        baseline.summary.sample_count,
        unpowered.summary.sample_count
    );
}

// ---------------------------------------------------------------------------
// (6) determinism: bit-identical replay of a powered run
// ---------------------------------------------------------------------------

/// Determinism (`to_bits` tolerance 0): two identical powered simulate
/// calls through PUBLIC paths only replay bit-identically across every
/// f64 channel (the five power channels included), the gate flags, the
/// gate-event epochs, every window field, and every summary field (no
/// RNG anywhere in C7).
#[test]
fn determinism_bit_identical_replay() {
    let first = simulate_with_sun(gated_request());
    let second = simulate_with_sun(gated_request());

    // Non-vacuous: the gate must trip in this scenario.
    assert!(
        first.telemetry.transmit_gated.iter().any(|&gated| gated),
        "case must exercise the transmit gate"
    );

    for (a, b, name) in [
        (
            &first.telemetry.times_s,
            &second.telemetry.times_s,
            "times_s",
        ),
        (
            &first.telemetry.recorder_fill_bits,
            &second.telemetry.recorder_fill_bits,
            "recorder_fill_bits",
        ),
        (
            &first.telemetry.generation_rate_bps,
            &second.telemetry.generation_rate_bps,
            "generation_rate_bps",
        ),
        (
            &first.telemetry.downlink_rate_bps,
            &second.telemetry.downlink_rate_bps,
            "downlink_rate_bps",
        ),
        (
            &first.telemetry.margin_db,
            &second.telemetry.margin_db,
            "margin_db",
        ),
        (
            &first.telemetry.cumulative_generated_bits,
            &second.telemetry.cumulative_generated_bits,
            "cumulative_generated_bits",
        ),
        (
            &first.telemetry.cumulative_downlinked_bits,
            &second.telemetry.cumulative_downlinked_bits,
            "cumulative_downlinked_bits",
        ),
        (
            &first.telemetry.cumulative_dropped_bits,
            &second.telemetry.cumulative_dropped_bits,
            "cumulative_dropped_bits",
        ),
        (
            &first.telemetry.battery_wh,
            &second.telemetry.battery_wh,
            "battery_wh",
        ),
        (
            &first.telemetry.solar_input_w,
            &second.telemetry.solar_input_w,
            "solar_input_w",
        ),
        (&first.telemetry.load_w, &second.telemetry.load_w, "load_w"),
    ] {
        assert_bits_identical(a, b, name);
    }
    assert_eq!(first.telemetry.link_closed, second.telemetry.link_closed);
    assert_eq!(
        first.telemetry.transmit_gated,
        second.telemetry.transmit_gated
    );

    // Gate-event epochs bit-identical (and present).
    assert!(!first.telemetry.transmit_gate_events.is_empty());
    assert_eq!(
        first.telemetry.transmit_gate_events.len(),
        second.telemetry.transmit_gate_events.len()
    );
    for (a, b) in first
        .telemetry
        .transmit_gate_events
        .iter()
        .zip(&second.telemetry.transmit_gate_events)
    {
        assert_eq!(a.start_et_s.to_bits(), b.start_et_s.to_bits());
        assert_eq!(a.end_et_s.to_bits(), b.end_et_s.to_bits());
    }

    // Windows bit-identical across every field.
    assert_eq!(first.windows.len(), second.windows.len());
    for (i, (a, b)) in first.windows.iter().zip(&second.windows).enumerate() {
        assert_eq!(
            a.start_epoch_et().to_bits(),
            b.start_epoch_et().to_bits(),
            "window {i} start"
        );
        assert_eq!(
            a.end_epoch_et().to_bits(),
            b.end_epoch_et().to_bits(),
            "window {i} end"
        );
        assert_eq!(
            a.duration_s().to_bits(),
            b.duration_s().to_bits(),
            "window {i} duration"
        );
        assert_eq!(
            a.tca_epoch_et().map(f64::to_bits),
            b.tca_epoch_et().map(f64::to_bits),
            "window {i} tca epoch"
        );
        assert_eq!(
            a.tca_range_km().map(f64::to_bits),
            b.tca_range_km().map(f64::to_bits),
            "window {i} tca range"
        );
        assert_eq!(
            a.max_elevation_rad().map(f64::to_bits),
            b.max_elevation_rad().map(f64::to_bits),
            "window {i} max elevation"
        );
        assert_eq!(a.observer_id(), b.observer_id(), "window {i} observer id");
        assert_eq!(a.target_id(), b.target_id(), "window {i} target id");
    }

    // Summary bit-identical.
    let summary_bits = |r: &CommsDataFlowResponse| {
        (
            [
                r.summary.total_generated_bits,
                r.summary.total_downlinked_bits,
                r.summary.total_dropped_bits,
                r.summary.peak_fill_bits,
                r.summary.final_fill_bits,
            ]
            .map(f64::to_bits),
            r.summary.pass_count,
            r.summary.sample_count,
        )
    };
    assert_eq!(summary_bits(&first), summary_bits(&second));
}

// ---------------------------------------------------------------------------
// (7) re-export reachability
// ---------------------------------------------------------------------------

/// Every new C7 pub item is reachable at its documented public path(s),
/// with identity coercions proving that dual paths name the SAME item:
/// the `mission::power` spec home, `Spacecraft::with_power`/`power()`,
/// `PowerFlowInput` at BOTH `comms::` and
/// `comms::simulation::power::`, the `SOLAR_CONSTANT_W_M2` /
/// `SECONDS_PER_HOUR` constants, and `TransmitGateEvent` at
/// `analysis::comms`.
#[test]
fn c7_reexports_reachable() {
    use native_core::{analysis, comms};

    // mission::power spec home: all five public types construct.
    let array = SolarArraySpec::new(
        4.0,
        0.3,
        SolarArrayPointing::BodyFixedLvlh {
            normal_lvlh: [0.0, 0.0, 1.0],
        },
    )
    .expect("solar array should build");
    let battery = BatterySpec::new(100.0, 0.8, 0.95, 0.9).expect("battery should build");
    // The DoD floor single home: floor_wh = capacity · (1 − DoD).
    assert!((battery.floor_wh() - 20.0).abs() <= 1e-12 * 20.0);
    let loads = LoadSpec::new(150.0, vec![("tx".to_string(), 80.0)]).expect("loads should build");
    assert_eq!(loads.transmit_load_w("tx"), Some(80.0));
    let subsystem = PowerSubsystem::new(array, battery, loads).expect("subsystem should build");

    // Spacecraft seam: with_power builder + power() accessor.
    let physical = PhysicalProperties::new(500.0, 12.0, 2.2, 1.3).expect("physical properties");
    let spacecraft = Spacecraft::new(physical)
        .expect("spacecraft should build")
        .with_power(subsystem)
        .expect("spacecraft with power should validate");
    assert_eq!(
        spacecraft
            .power()
            .expect("power should be Some")
            .battery()
            .capacity_wh(),
        100.0
    );

    // PowerFlowInput at BOTH the comms root and its deep module path —
    // the identity coercion only compiles when the types are equal.
    let _: fn(comms::PowerFlowInput<'static>) -> comms::simulation::power::PowerFlowInput<'static> =
        |x| x;
    let _: fn(
        comms::simulation::PowerFlowInput<'static>,
    ) -> comms::simulation::power::PowerFlowInput<'static> = |x| x;

    // The named constants, equal at the simulation root and deep paths.
    assert_eq!(
        comms::simulation::SOLAR_CONSTANT_W_M2.to_bits(),
        comms::simulation::power::SOLAR_CONSTANT_W_M2.to_bits()
    );
    assert_eq!(comms::simulation::power::SOLAR_CONSTANT_W_M2, 1361.0);
    assert_eq!(
        comms::simulation::SECONDS_PER_HOUR.to_bits(),
        comms::simulation::power::SECONDS_PER_HOUR.to_bits()
    );
    assert_eq!(comms::simulation::power::SECONDS_PER_HOUR, 3600.0);

    // TransmitGateEvent at the analysis::comms root and its deep path.
    let _: fn(analysis::comms::TransmitGateEvent) -> analysis::comms::telemetry::TransmitGateEvent =
        |x| x;
    let events =
        analysis::comms::TransmitGateEvent::from_flags(&[0.0, 1.0, 2.0], &[false, true, true]);
    assert_eq!(
        events,
        vec![TransmitGateEvent {
            start_et_s: 1.0,
            end_et_s: 2.0,
        }]
    );

    // The power-flow evaluation helpers are reachable at the deep path.
    let gate_battery = BatterySpec::new(100.0, 0.5, 1.0, 1.0).expect("battery should build");
    assert!(!comms::simulation::power::transmit_gate_allows(
        &gate_battery,
        50.0, // exactly at the floor: OFF (strict rule)
        1.0e6,
        0.0,
        0.0,
        60.0,
    ));
    assert_eq!(
        comms::simulation::power::battery_delta_wh(&gate_battery, 100.0, 3600.0),
        100.0
    );
    assert_eq!(
        comms::simulation::power::battery_step_wh(&gate_battery, 99.5, 100.0, 3600.0),
        100.0
    );
    let _ = comms::simulation::power::solar_input_w(
        &SolarArraySpec::new(1.0, 0.3, SolarArrayPointing::SunTracking)
            .expect("solar array should build"),
        [7000.0, 0.0, 0.0],
        [0.0, 7.5, 0.0],
        [1.5e8, 0.0, 0.0],
        [0.0; 3],
        6378.137,
    );

    // The windows type used across the response surface stays the
    // analysis access one (compile-time check).
    let _: fn(&CommsDataFlowResponse) -> &Vec<AccessPass> = |r| &r.windows;
}
