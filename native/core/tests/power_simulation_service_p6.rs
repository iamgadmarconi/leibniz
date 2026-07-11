//! P6 standalone power simulation service tests
//! (`power/simulation/service.rs`): validation rules (a)-(j), the
//! frozen march/assembly steps, tier dispatch, and determinism.
//!
//! Fixture idioms follow the comms service test module
//! (`comms/simulation/service.rs`): a per-file `SpiceBackend` stub with
//! a fabricated fixed sun state, `StateProvider` fixtures coded against
//! the trait, and a `MockAttitudeSource` (the C9 code-against-the-trait
//! idiom). This crate never depends on comms types.
//!
//! Tolerances per the plan: steady-state SoC 1e-12 absolute with
//! `battery_i_a` exactly `0.0`; incidence oracles 1e-12;
//! assembly-vs-march and determinism `to_bits` exact; validation tests
//! assert message substrings.

use std::sync::Arc;

use native_core::{
    analysis::{access::StateProvider, adcs::AttitudeSource},
    environment::{
        bodies::{BodyRegistry, RegistrationPolicy},
        eclipse::EclipseModel,
        frames::Frame,
        spice::{SpiceBackend, SpiceCapabilities, SpiceCapability},
    },
    math::numerics::{
        math::{norm3, sub3},
        quaternion::{QUAT_IDENTITY, Quat, quat_from_axis_angle},
    },
    mission::{
        power::{
            ArrayCircuitSpec, BatteryCellSpec, BatteryPackSpec, BatterySpec, ElectricalPowerSpec,
            EpsSpec, EpsTopology, LoadSpec, PowerModelFidelity, PowerSubsystem, SolarArrayPointing,
            SolarArraySpec, SolarCellSpec,
        },
        spacecraft::{PhysicalProperties, Spacecraft},
    },
    power::{
        EnergyMarchInput, LoadSource, MAX_POWER_SIM_SAMPLES, MarchGrid, PanelArraySpec, PanelSpec,
        PayloadDutySource, PointingSource, PowerSimulationRequest, PowerSimulationResponse,
        PowerSimulationService, SolarSampleGeometry, TimeInterval,
        electrical::{BatteryPackModel, SolarArrayModel},
        energy_balance_march, evaluate_array_illumination, solar_irradiance_w_m2,
    },
    runtime::{context::Context, errors::LeibnizResult, validation::Validatable},
};

// ---------------------------------------------------------------------------
// Grid + geometry fixtures
// ---------------------------------------------------------------------------

/// March span start, TDB et seconds past J2000.
const START: f64 = 0.0;

/// March span end: 19 steps of 60 s past the start (20 samples).
const END: f64 = 1140.0;

/// March step, seconds.
const STEP_S: f64 = 60.0;

/// Sample count over the fixture span.
const N: usize = 20;

/// Fabricated fixed sun position relative to earth, J2000 km (1 au on
/// the +x axis).
const SUN_POS_KM: [f64; 3] = [1.495978707e8, 0.0, 0.0];

/// Sunlit fixed spacecraft state (sun side of earth, on the +x axis so
/// the craft-to-sun direction is exactly +x).
const SUNLIT_STATE: [f64; 6] = [7000.0, 0.0, 0.0, 0.0, 7.5, 0.0];

/// Eclipsed fixed spacecraft state (anti-sun side of earth, inside the
/// cylindrical shadow).
const ECLIPSED_STATE: [f64; 6] = [-7000.0, 0.0, 0.0, 0.0, -7.5, 0.0];

/// Lit off-axis fixed spacecraft state (perpendicular to the sun line,
/// outside the shadow cylinder).
const LIT_SIDE_STATE: [f64; 6] = [0.0, 7000.0, 0.0, -7.5, 0.0, 0.0];

/// Eclipse block of the [`EclipsingProvider`]: samples 5..=10
/// (t in [300, 600]).
const ECLIPSE_START_ET_S: f64 = 300.0;
const ECLIPSE_END_ET_S: f64 = 600.0;

// ---------------------------------------------------------------------------
// SpiceBackend stub (the comms C7 idiom: fabricated fixed sun state)
// ---------------------------------------------------------------------------

/// Identity 6x6 state transform for the sxform mock.
fn identity6() -> [[f64; 6]; 6] {
    let mut m = [[0.0; 6]; 6];
    for (i, row) in m.iter_mut().enumerate() {
        row[i] = 1.0;
    }
    m
}

/// SPICE stub whose `spkezr` answers ONLY the sun query (target NAIF
/// `"10"`, observer earth `"399"`, frame `"J2000"`) with the fabricated
/// fixed [`SUN_POS_KM`] and zero velocity.
struct SunSpice;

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
            Ok([SUN_POS_KM[0], SUN_POS_KM[1], SUN_POS_KM[2], 0.0, 0.0, 0.0])
        } else {
            unimplemented!("unexpected spkezr query: target {target} observer {observer}")
        }
    }
}

// ---------------------------------------------------------------------------
// StateProvider fixtures (coded against the trait)
// ---------------------------------------------------------------------------

/// Constant-state provider with finite time bounds.
struct FixedStateProvider {
    state: [f64; 6],
    bounds: (f64, f64),
}

impl StateProvider for FixedStateProvider {
    fn state_at(&self, _epoch_et: f64, _ctx: &Context<'_>) -> LeibnizResult<[f64; 6]> {
        Ok(self.state)
    }
    fn frame(&self) -> Frame {
        Frame::body_j2000("earth")
    }
    fn time_bounds(&self) -> (f64, f64) {
        self.bounds
    }
}

/// Provider that parks the craft on the anti-sun side of earth (body
/// between craft and sun) for the controlled eclipse sample block and
/// on a lit perpendicular offset otherwise.
struct EclipsingProvider {
    bounds: (f64, f64),
}

impl EclipsingProvider {
    /// The provider's state rule, shared with the by-hand oracle.
    fn state_for(epoch_et: f64) -> [f64; 6] {
        if (ECLIPSE_START_ET_S..=ECLIPSE_END_ET_S).contains(&epoch_et) {
            ECLIPSED_STATE
        } else {
            LIT_SIDE_STATE
        }
    }
}

impl StateProvider for EclipsingProvider {
    fn state_at(&self, epoch_et: f64, _ctx: &Context<'_>) -> LeibnizResult<[f64; 6]> {
        Ok(Self::state_for(epoch_et))
    }
    fn frame(&self) -> Frame {
        Frame::body_j2000("earth")
    }
    fn time_bounds(&self) -> (f64, f64) {
        self.bounds
    }
}

// ---------------------------------------------------------------------------
// AttitudeSource fixture (the C9 code-against-the-trait idiom)
// ---------------------------------------------------------------------------

/// Constant-quaternion attitude source with explicit bounds.
#[derive(Debug)]
struct MockAttitudeSource {
    q_bi: Quat,
    bounds: (f64, f64),
}

impl AttitudeSource for MockAttitudeSource {
    fn attitude_at(&self, _epoch_et_s: f64) -> LeibnizResult<Quat> {
        Ok(self.q_bi)
    }
    fn time_bounds(&self) -> (f64, f64) {
        self.bounds
    }
}

// ---------------------------------------------------------------------------
// Subsystem fixtures
// ---------------------------------------------------------------------------

/// Legacy solar-array scalars: 2 m^2 at 30% with ideal sun tracking.
const ARRAY_AREA_M2: f64 = 2.0;
const CELL_EFFICIENCY: f64 = 0.3;

/// Base bus load, W.
const BASE_LOAD_W: f64 = 200.0;

/// EnergyBalance-tier subsystem with the given battery capacity (Wh).
fn energy_subsystem(capacity_wh: f64) -> PowerSubsystem {
    PowerSubsystem::new(
        SolarArraySpec::new(
            ARRAY_AREA_M2,
            CELL_EFFICIENCY,
            SolarArrayPointing::SunTracking,
        )
        .expect("solar array spec"),
        BatterySpec::new(capacity_wh, 0.8, 0.95, 0.9).expect("battery spec"),
        LoadSpec::new(BASE_LOAD_W, Vec::new()).expect("load spec"),
    )
    .expect("power subsystem")
}

/// Idealized electrical spec: PPT with mppt/harness efficiency exactly
/// 1.0, a flat voc table, and zero internal resistance (the plan
/// closed-form steady-state fixture), no thermal model.
fn electrical_spec() -> ElectricalPowerSpec {
    ElectricalPowerSpec::new(
        SolarCellSpec::new(2.7, 0.52, 2.4, 0.5, 1361.0, 298.15, 0.0, 0.0).expect("cell spec"),
        ArrayCircuitSpec::new(20, 10).expect("circuit spec"),
        None,
        BatteryCellSpec::new(vec![(0.0, 3.6), (1.0, 3.6)], 0.0, 10.0, None).expect("battery cell"),
        BatteryPackSpec::new(8, 2).expect("battery pack"),
        EpsSpec::new(
            EpsTopology::PeakPowerTracking {
                mppt_efficiency: 1.0,
            },
            1.0,
            0.9,
        )
        .expect("eps spec"),
    )
    .expect("electrical spec")
}

/// Electrical-tier subsystem over the [`energy_subsystem`] scalars.
fn electrical_subsystem() -> PowerSubsystem {
    energy_subsystem(200.0)
        .with_electrical(electrical_spec())
        .expect("with_electrical")
        .with_fidelity(PowerModelFidelity::Electrical)
        .expect("with_fidelity")
}

/// Baseline request over the fixture span; sunlit fixed provider.
fn base_request(power: Option<PowerSubsystem>) -> PowerSimulationRequest {
    PowerSimulationRequest {
        state_provider: Arc::new(FixedStateProvider {
            state: SUNLIT_STATE,
            bounds: (0.0, 1.0e6),
        }),
        central_body: "earth".to_string(),
        time_span: (START, END),
        step_s: STEP_S,
        power,
        spacecraft: None,
        attitude: None,
        panels: None,
        eclipse_model: EclipseModel::Cylindrical,
        loads: None,
    }
}

/// Assert an `Err` whose message contains every needle.
fn expect_rejects<T: std::fmt::Debug>(result: LeibnizResult<T>, needles: &[&str]) {
    let err = result
        .expect_err("expected validation rejection")
        .to_string();
    for needle in needles {
        assert!(
            err.contains(needle),
            "error '{err}' should contain '{needle}'"
        );
    }
}

/// Run the service against the default registry + sun stub.
fn simulate(request: PowerSimulationRequest) -> LeibnizResult<PowerSimulationResponse> {
    let spice = SunSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = Context::new(&spice, &bodies);
    PowerSimulationService::simulate(request, ctx)
}

/// The frozen default single panel of service step 4.
fn default_panels() -> PanelArraySpec {
    PanelArraySpec::new(vec![
        PanelSpec::new("array", [0.0, 0.0, 1.0], ARRAY_AREA_M2).expect("panel spec"),
    ])
    .expect("panel array spec")
}

// ---------------------------------------------------------------------------
// Closed-form steady state (Electrical tier)
// ---------------------------------------------------------------------------

/// The plan sunlit steady-state oracle: with a PPT at mppt/harness
/// efficiency exactly 1.0, zero internal resistance, a flat voc table,
/// and the request load pinned to exactly `P_mpp * harness_eff`, the
/// per-step net is exactly zero — SoC constant at the initial value,
/// battery current exactly `0.0`, bus voltage the pack voc at the
/// initial SoC, and the delivered array power constant.
#[test]
fn service_sunlit_constant_load_steady_state_closed_form() {
    let subsystem = electrical_subsystem();
    let electrical = electrical_spec();

    // Reproduce the service's g_effective bit-for-bit: analytic sun
    // tracking incidence is exactly 1.0 and the fixture is fully lit,
    // so g_effective == irradiance exactly.
    let sun_range_km = norm3(sub3(
        SUN_POS_KM,
        [SUNLIT_STATE[0], SUNLIT_STATE[1], SUNLIT_STATE[2]],
    ));
    let g_effective = solar_irradiance_w_m2(sun_range_km);
    let array = SolarArrayModel::from_specs(electrical.solar_cell(), electrical.array_circuit())
        .expect("array model");
    let p_mpp_w = array
        .mpp(g_effective, electrical.solar_cell().t_ref_k())
        .p_w;
    assert!(p_mpp_w > 0.0, "fixture must produce power, got {p_mpp_w}");
    // harness_efficiency is exactly 1.0, so the request load is P_mpp.
    let load_w = p_mpp_w * 1.0;

    let mut request = base_request(Some(subsystem.clone()));
    request.loads = Some(vec![LoadSource::Base { load_w }]);
    let telemetry = simulate(request).expect("steady-state run").telemetry;

    let pack = BatteryPackModel::from_spec(electrical.battery_cell(), electrical.battery_pack())
        .expect("pack model");
    let expected_bus_v = pack.voc_v_at(subsystem.initial_soc());
    let initial_soc = subsystem.initial_soc();
    assert_eq!(telemetry.soc.len(), N);
    for i in 0..N {
        assert!(
            (telemetry.soc[i] - initial_soc).abs() <= 1e-12,
            "soc[{i}] = {} must stay at the initial {initial_soc} within 1e-12",
            telemetry.soc[i]
        );
        assert_eq!(
            telemetry.battery_i_a[i], 0.0,
            "battery_i_a[{i}] must be exactly 0.0 in steady state"
        );
        assert_eq!(
            telemetry.bus_v[i], expected_bus_v,
            "bus_v[{i}] must equal the pack voc at the initial soc"
        );
        assert_eq!(
            telemetry.array_p_w[i].to_bits(),
            telemetry.array_p_w[0].to_bits(),
            "array_p_w[{i}] must be constant"
        );
        assert_eq!(
            telemetry.array_p_w[i], p_mpp_w,
            "array_p_w[{i}] must be the MPP power"
        );
        assert_eq!(telemetry.load_p_w[i], load_w, "load served in full");
        assert!(!telemetry.shed[i], "no shed in steady state");
    }
    assert!(telemetry.shed_events.is_empty());
}

// ---------------------------------------------------------------------------
// Energy tier: assembly adds no arithmetic
// ---------------------------------------------------------------------------

/// Rebuild the service's step-6 energy-tier solar series by hand (same
/// frozen factor orders) over the eclipsing fixture.
fn hand_energy_series() -> (Vec<f64>, Vec<f64>, Vec<f64>, Vec<f64>) {
    let bodies = BodyRegistry::default_solar_system();
    let earth = bodies.get("earth").expect("earth in registry");
    let sun = bodies.get("sun").expect("sun in registry");
    let grid = MarchGrid::new(START, STEP_S, N).expect("march grid");
    let panels = default_panels();
    let pointing = PointingSource::attitude_first(None, SolarArrayPointing::SunTracking);
    let mut array_p_w = Vec::with_capacity(N);
    let mut solar_incident_w = Vec::with_capacity(N);
    let mut shadow_fraction = Vec::with_capacity(N);
    let mut incidence = Vec::with_capacity(N);
    for i in 0..N {
        let t_i = grid.time_at(i);
        let state = EclipsingProvider::state_for(t_i);
        let geometry = SolarSampleGeometry {
            sc_pos_i_km: [state[0], state[1], state[2]],
            sc_vel_i_km_s: [state[3], state[4], state[5]],
            sun_pos_i_km: SUN_POS_KM,
            occulting_body_pos_i_km: [0.0; 3],
            occulting_body_radius_km: earth.radius_km,
            sun_radius_km: sun.radius_km,
        };
        let illum = evaluate_array_illumination(
            &panels,
            &pointing,
            EclipseModel::Cylindrical,
            t_i,
            &geometry,
        )
        .expect("illumination");
        let irradiance = solar_irradiance_w_m2(illum.sun_range_km);
        shadow_fraction.push(illum.shadow_fraction);
        incidence.push(illum.effective_area_m2 / panels.total_area_m2());
        solar_incident_w.push(irradiance * illum.effective_area_m2 * illum.shadow_fraction);
        // The EXACT frozen C7 factor order of power::solar_input_w.
        array_p_w.push(
            irradiance
                * ARRAY_AREA_M2
                * CELL_EFFICIENCY
                * illum.incidence[0]
                * illum.shadow_fraction,
        );
    }
    (array_p_w, solar_incident_w, shadow_fraction, incidence)
}

/// Eclipsing-provider request over the fixture span.
fn eclipsing_request(power: Option<PowerSubsystem>) -> PowerSimulationRequest {
    let mut request = base_request(power);
    request.state_provider = Arc::new(EclipsingProvider {
        bounds: (0.0, 1.0e6),
    });
    request
}

#[test]
fn service_energy_tier_matches_direct_march_bit_identical() {
    let subsystem = energy_subsystem(200.0);
    let telemetry = simulate(eclipsing_request(Some(subsystem.clone())))
        .expect("energy run")
        .telemetry;

    let (array_p_w, solar_incident_w, shadow_fraction, incidence) = hand_energy_series();
    let load_w = vec![BASE_LOAD_W; N];
    let march = energy_balance_march(EnergyMarchInput {
        battery: subsystem.battery(),
        initial_battery_wh: subsystem.initial_battery_wh(),
        array_p_w: &array_p_w,
        load_w: &load_w,
        step_s: STEP_S,
    })
    .expect("direct march");

    let grid = MarchGrid::new(START, STEP_S, N).expect("march grid");
    let times = grid.times();
    for i in 0..N {
        assert_eq!(telemetry.times_s[i].to_bits(), times[i].to_bits());
        assert_eq!(telemetry.soc[i].to_bits(), march.soc[i].to_bits());
        assert_eq!(telemetry.array_p_w[i].to_bits(), array_p_w[i].to_bits());
        assert_eq!(
            telemetry.solar_incident_w[i].to_bits(),
            solar_incident_w[i].to_bits()
        );
        assert_eq!(
            telemetry.shadow_fraction[i].to_bits(),
            shadow_fraction[i].to_bits()
        );
        assert_eq!(telemetry.incidence[i].to_bits(), incidence[i].to_bits());
        assert_eq!(telemetry.load_p_w[i].to_bits(), BASE_LOAD_W.to_bits());
        assert!(!telemetry.shed[i]);
    }
    // The optional electrical group is absent on the energy tier.
    assert!(telemetry.battery_v.is_empty());
    assert!(telemetry.battery_i_a.is_empty());
    assert!(telemetry.bus_v.is_empty());
    assert!(telemetry.shunt_p_w.is_empty());
    assert!(telemetry.shed_events.is_empty());
}

// ---------------------------------------------------------------------------
// Eclipse cycle wiring
// ---------------------------------------------------------------------------

#[test]
fn service_eclipse_cycle_shadow_soc_and_metrics_wiring() {
    let telemetry = simulate(eclipsing_request(Some(energy_subsystem(200.0))))
        .expect("eclipse run")
        .telemetry;

    // Eclipse block: samples 5..=10 (t = 300..600 on the 60 s grid).
    for i in 0..N {
        let in_eclipse = (5..=10).contains(&i);
        if in_eclipse {
            assert_eq!(
                telemetry.shadow_fraction[i], 0.0,
                "shadow_fraction[{i}] must be exactly 0.0 in eclipse"
            );
            assert_eq!(
                telemetry.solar_incident_w[i], 0.0,
                "solar_incident_w[{i}] must be exactly 0.0 in eclipse"
            );
        } else {
            assert_eq!(
                telemetry.shadow_fraction[i], 1.0,
                "shadow_fraction[{i}] must be exactly 1.0 outside eclipse"
            );
            assert!(
                telemetry.solar_incident_w[i] > 0.0,
                "solar_incident_w[{i}] must be positive outside eclipse"
            );
        }
    }
    // SoC strictly decreasing across every eclipse step (ZOH: the
    // sample-i net drives the i -> i+1 update)...
    for i in 5..=10 {
        assert!(
            telemetry.soc[i + 1] < telemetry.soc[i],
            "soc must strictly decrease across eclipse step {i}: {} -> {}",
            telemetry.soc[i],
            telemetry.soc[i + 1]
        );
    }
    // ...and recovering on the first sunlit step after the block.
    assert!(
        telemetry.soc[12] > telemetry.soc[11],
        "soc must recover after eclipse: {} -> {}",
        telemetry.soc[11],
        telemetry.soc[12]
    );
    // Full battery holds before the eclipse block.
    assert_eq!(telemetry.soc[0], 1.0);
    assert_eq!(telemetry.soc[5], 1.0);
}

// ---------------------------------------------------------------------------
// Determinism
// ---------------------------------------------------------------------------

#[test]
fn service_two_identical_runs_bit_identical() {
    let build = || {
        let mut request = eclipsing_request(Some(electrical_subsystem()));
        request.loads = Some(vec![LoadSource::Base {
            load_w: BASE_LOAD_W,
        }]);
        request
    };
    let a = simulate(build()).expect("first run").telemetry;
    let b = simulate(build()).expect("second run").telemetry;

    let bits = |v: &[f64]| v.iter().map(|x| x.to_bits()).collect::<Vec<_>>();
    assert_eq!(bits(&a.times_s), bits(&b.times_s));
    assert_eq!(bits(&a.soc), bits(&b.soc));
    assert_eq!(bits(&a.battery_v), bits(&b.battery_v));
    assert_eq!(bits(&a.battery_i_a), bits(&b.battery_i_a));
    assert_eq!(bits(&a.bus_v), bits(&b.bus_v));
    assert_eq!(bits(&a.shunt_p_w), bits(&b.shunt_p_w));
    assert_eq!(bits(&a.array_p_w), bits(&b.array_p_w));
    assert_eq!(bits(&a.solar_incident_w), bits(&b.solar_incident_w));
    assert_eq!(bits(&a.load_p_w), bits(&b.load_p_w));
    assert_eq!(bits(&a.shadow_fraction), bits(&b.shadow_fraction));
    assert_eq!(bits(&a.incidence), bits(&b.incidence));
    assert_eq!(a.shed, b.shed);
    assert_eq!(a.shed_events, b.shed_events);
    assert_eq!(a.load_channels.len(), b.load_channels.len());
    for (ca, cb) in a.load_channels.iter().zip(&b.load_channels) {
        assert_eq!(ca.name, cb.name);
        assert_eq!(bits(&ca.power_w), bits(&cb.power_w));
    }
}

// ---------------------------------------------------------------------------
// P3 precedence
// ---------------------------------------------------------------------------

#[test]
fn service_precedence_explicit_power_wins_and_spacecraft_fallback() {
    let sub_a = energy_subsystem(200.0);
    let sub_b = energy_subsystem(100.0);
    let spacecraft_b = Spacecraft::new(
        PhysicalProperties::new(500.0, 2.0, 2.2, 1.8).expect("physical properties"),
    )
    .expect("spacecraft")
    .with_power(sub_b.clone())
    .expect("with_power");

    // Fallback: no explicit power, the spacecraft's subsystem runs.
    let mut fallback = eclipsing_request(None);
    fallback.spacecraft = Some(spacecraft_b.clone());
    let fallback_soc = simulate(fallback).expect("fallback run").telemetry.soc;
    let explicit_b_soc = simulate(eclipsing_request(Some(sub_b)))
        .expect("explicit B run")
        .telemetry
        .soc;
    assert_eq!(
        fallback_soc.iter().map(|x| x.to_bits()).collect::<Vec<_>>(),
        explicit_b_soc
            .iter()
            .map(|x| x.to_bits())
            .collect::<Vec<_>>(),
        "fallback must resolve the spacecraft subsystem"
    );

    // Explicit wins over the spacecraft's differing subsystem.
    let mut both = eclipsing_request(Some(sub_a.clone()));
    both.spacecraft = Some(spacecraft_b);
    let both_soc = simulate(both).expect("explicit-wins run").telemetry.soc;
    let explicit_a_soc = simulate(eclipsing_request(Some(sub_a)))
        .expect("explicit A run")
        .telemetry
        .soc;
    assert_eq!(
        both_soc.iter().map(|x| x.to_bits()).collect::<Vec<_>>(),
        explicit_a_soc
            .iter()
            .map(|x| x.to_bits())
            .collect::<Vec<_>>(),
        "explicit power must win over the spacecraft fallback"
    );
    // The distinguishing capacity effect: after the eclipse block the
    // half-capacity battery lost twice the relative charge.
    assert_ne!(
        both_soc[11].to_bits(),
        explicit_b_soc[11].to_bits(),
        "capacities 200 vs 100 Wh must produce different post-eclipse soc"
    );

    // Neither present is a loud error.
    expect_rejects(
        simulate(eclipsing_request(None)),
        &["no power subsystem", "spacecraft"],
    );
}

// ---------------------------------------------------------------------------
// Validation rules
// ---------------------------------------------------------------------------

/// A mock attitude source with unbounded validity.
fn unbounded_attitude(q_bi: Quat) -> Arc<dyn AttitudeSource> {
    Arc::new(MockAttitudeSource {
        q_bi,
        bounds: (f64::NEG_INFINITY, f64::INFINITY),
    })
}

#[test]
fn service_rejects_energy_tier_with_attitude_or_panels() {
    let mut with_attitude = base_request(Some(energy_subsystem(200.0)));
    with_attitude.attitude = Some(unbounded_attitude(QUAT_IDENTITY));
    expect_rejects(
        with_attitude.validate(),
        &["attitude", "frozen analytic C7 path"],
    );

    let mut with_panels = base_request(Some(energy_subsystem(200.0)));
    with_panels.panels = Some(default_panels());
    expect_rejects(
        with_panels.validate(),
        &["panels", "frozen analytic C7 path"],
    );
}

#[test]
fn service_rejects_true_attitude_without_panels() {
    let mut request = base_request(Some(electrical_subsystem()));
    request.attitude = Some(unbounded_attitude(QUAT_IDENTITY));
    expect_rejects(request.validate(), &["panels", "placeholder normal"]);
}

#[test]
fn service_rejects_multi_panel_analytic() {
    let mut request = base_request(Some(electrical_subsystem()));
    request.panels = Some(
        PanelArraySpec::new(vec![
            PanelSpec::new("plus-x", [1.0, 0.0, 0.0], 1.0).expect("panel"),
            PanelSpec::new("minus-x", [-1.0, 0.0, 0.0], 1.0).expect("panel"),
        ])
        .expect("panel array"),
    );
    expect_rejects(request.validate(), &["2 panels", "true attitude"]);
}

#[test]
fn service_rejects_out_of_bounds_span() {
    // Provider bounds violation.
    let mut narrow_provider = base_request(Some(energy_subsystem(200.0)));
    narrow_provider.state_provider = Arc::new(FixedStateProvider {
        state: SUNLIT_STATE,
        bounds: (0.0, 500.0),
    });
    expect_rejects(
        narrow_provider.validate(),
        &["state_provider.time_bounds()", "500"],
    );

    // Attitude bounds violation (electrical tier so attitude is legal).
    let mut narrow_attitude = base_request(Some(electrical_subsystem()));
    narrow_attitude.panels = Some(default_panels());
    narrow_attitude.attitude = Some(Arc::new(MockAttitudeSource {
        q_bi: QUAT_IDENTITY,
        bounds: (0.0, 500.0),
    }));
    expect_rejects(
        narrow_attitude.validate(),
        &["attitude.time_bounds()", "500"],
    );
}

#[test]
fn service_rejects_grid_snap_overshoot_past_attitude_bounds() {
    // span/step ratio 10079.999999995 snaps UP to 10080 (within the
    // 1e-9 relative grid-snap tolerance of `sample_count`), so the last
    // march sample lands at 604800 s — 3e-4 s past the attitude
    // coverage, far beyond the source's 1e-6 s clamp tolerance. Rule (h)
    // must reject up front on the SNAPPED grid instead of letting the
    // march die at the final attitude query.
    let end = 604_800.0 - 3.0e-4;
    let mut request = base_request(Some(electrical_subsystem()));
    request.time_span = (0.0, end);
    request.panels = Some(default_panels());
    request.attitude = Some(Arc::new(MockAttitudeSource {
        q_bi: QUAT_IDENTITY,
        bounds: (0.0, end),
    }));
    expect_rejects(request.validate(), &["attitude.time_bounds()", "604800"]);

    // Ulp-level decimal overshoot stays valid: span (0, 0.7) at step
    // 0.1 snaps to 8 samples with the last at 0.7000000000000001 —
    // inside the source's 1e-6 s clamp tolerance, so rule (h) must NOT
    // over-tighten.
    let mut decimal = base_request(Some(electrical_subsystem()));
    decimal.time_span = (0.0, 0.7);
    decimal.step_s = 0.1;
    decimal.panels = Some(default_panels());
    decimal.attitude = Some(Arc::new(MockAttitudeSource {
        q_bi: QUAT_IDENTITY,
        bounds: (0.0, 0.7),
    }));
    decimal
        .validate()
        .expect("ulp-level grid-snap overshoot within the clamp tolerance must validate");
}

#[test]
fn service_rejects_missing_bodies() {
    // Registry without the sun.
    let full = BodyRegistry::default_solar_system();
    let mut no_sun = BodyRegistry::new();
    no_sun
        .register(
            full.get("earth").expect("earth in registry").clone(),
            RegistrationPolicy::RejectExisting,
        )
        .expect("earth registers into the empty registry");
    let spice = SunSpice;
    let ctx = Context::new(&spice, &no_sun);
    expect_rejects(
        PowerSimulationService::simulate(base_request(Some(energy_subsystem(200.0))), ctx),
        &["'sun'", "body registry"],
    );

    // Central body name absent from the registry.
    let mut bad_central = base_request(Some(energy_subsystem(200.0)));
    bad_central.central_body = "not-a-body".to_string();
    expect_rejects(simulate(bad_central), &["'not-a-body'", "body registry"]);
}

// ---------------------------------------------------------------------------
// Attitude incidence oracles through the full service
// ---------------------------------------------------------------------------

#[test]
fn service_attitude_incidence_oracles() {
    // Single +x panel; craft on the sun line, so the craft-to-sun
    // direction is +x and the identity attitude aligns the panel
    // normal at the sun.
    let sunward_panels = PanelArraySpec::new(vec![
        PanelSpec::new("sunward", [1.0, 0.0, 0.0], ARRAY_AREA_M2).expect("panel"),
    ])
    .expect("panel array");

    let mut aligned = base_request(Some(electrical_subsystem()));
    aligned.panels = Some(sunward_panels.clone());
    aligned.attitude = Some(unbounded_attitude(QUAT_IDENTITY));
    let telemetry = simulate(aligned).expect("aligned run").telemetry;
    for (i, &value) in telemetry.incidence.iter().enumerate() {
        assert!(
            (value - 1.0).abs() <= 1e-12,
            "aligned incidence[{i}] = {value} must be 1.0 within 1e-12"
        );
    }

    // A fixed 30-degree off-point about +z gives cos(30 deg).
    let q_off =
        quat_from_axis_angle([0.0, 0.0, 1.0], 30.0_f64.to_radians()).expect("off-point quaternion");
    let mut off_pointed = base_request(Some(electrical_subsystem()));
    off_pointed.panels = Some(sunward_panels);
    off_pointed.attitude = Some(unbounded_attitude(q_off));
    let telemetry = simulate(off_pointed).expect("off-pointed run").telemetry;
    let expected = 30.0_f64.to_radians().cos();
    for (i, &value) in telemetry.incidence.iter().enumerate() {
        assert!(
            (value - expected).abs() <= 1e-12,
            "off-pointed incidence[{i}] = {value} must be cos(30 deg) = {expected} \
             within 1e-12"
        );
    }
}

/// A panel normal with norm 1 + 9e-10 passes the 1e-9 unit-vector spec
/// tolerance; sun-aligned under the identity attitude its rotated dot
/// product exceeds 1.0. The recorded mean incidence must be clamped to
/// the telemetry [0, 1] bound instead of failing the whole run at the
/// defensive validate.
#[test]
fn service_clamps_tolerance_grade_normal_incidence_to_one() {
    let panels = PanelArraySpec::new(vec![
        PanelSpec::new("sunward", [1.0 + 9.0e-10, 0.0, 0.0], ARRAY_AREA_M2)
            .expect("tolerance-grade panel spec must validate"),
    ])
    .expect("panel array spec");
    let mut request = base_request(Some(electrical_subsystem()));
    request.panels = Some(panels);
    request.attitude = Some(unbounded_attitude(QUAT_IDENTITY));
    let telemetry = simulate(request)
        .expect("sun-aligned tolerance-grade normal run must succeed")
        .telemetry;
    for (i, &value) in telemetry.incidence.iter().enumerate() {
        assert!(
            value <= 1.0,
            "incidence[{i}] = {value} must be clamped to at most 1.0"
        );
        assert!(
            (value - 1.0).abs() <= 1e-9,
            "incidence[{i}] = {value} must stay 1.0 within 1e-9 for the aligned panel"
        );
    }
}

/// An absurd-but-validated array area (1e307 m^2) overflows
/// `irradiance * area` to infinity; in eclipse the shadow fraction is
/// exactly 0.0 and `infinity * 0.0` is NaN without the frozen
/// `solar_input_w` never-NaN max guard. The frozen legacy tier returns
/// exactly 0.0 W there — the service recomposition must too, instead of
/// erroring out of the march on a NaN series.
#[test]
fn service_energy_tier_overflow_area_in_eclipse_is_zero_not_nan() {
    let subsystem = PowerSubsystem::new(
        SolarArraySpec::new(1.0e307, CELL_EFFICIENCY, SolarArrayPointing::SunTracking)
            .expect("overflow-scale solar array spec must validate"),
        BatterySpec::new(200.0, 0.8, 0.95, 0.9).expect("battery spec"),
        LoadSpec::new(BASE_LOAD_W, Vec::new()).expect("load spec"),
    )
    .expect("power subsystem");
    let mut request = base_request(Some(subsystem));
    request.state_provider = Arc::new(FixedStateProvider {
        state: ECLIPSED_STATE,
        bounds: (0.0, 1.0e6),
    });
    let telemetry = simulate(request)
        .expect("fully eclipsed overflow-area run must succeed")
        .telemetry;
    for i in 0..N {
        assert_eq!(
            telemetry.shadow_fraction[i], 0.0,
            "shadow_fraction[{i}] must be exactly 0.0 in the fixture eclipse"
        );
        assert_eq!(
            telemetry.array_p_w[i], 0.0,
            "array_p_w[{i}] must be exactly 0.0 W in eclipse (frozen C7 behaviour)"
        );
        assert_eq!(
            telemetry.solar_incident_w[i], 0.0,
            "solar_incident_w[{i}] must be exactly 0.0 W in eclipse"
        );
    }
}

// ---------------------------------------------------------------------------
// Load channels
// ---------------------------------------------------------------------------

#[test]
fn service_load_channels_and_default_base() {
    // Default loads: exactly one channel named "base" at the subsystem
    // base load.
    let telemetry = simulate(base_request(Some(energy_subsystem(200.0))))
        .expect("default-loads run")
        .telemetry;
    assert_eq!(telemetry.load_channels.len(), 1);
    assert_eq!(telemetry.load_channels[0].name, "base");
    for i in 0..N {
        assert_eq!(telemetry.load_channels[0].power_w[i], BASE_LOAD_W);
        assert_eq!(telemetry.load_p_w[i], BASE_LOAD_W);
    }

    // Explicit multi-source request: frozen channel names, and (energy
    // tier) load_p_w equal to the served per-sample total.
    let mut request = base_request(Some(energy_subsystem(200.0)));
    request.loads = Some(vec![
        LoadSource::Base { load_w: 50.0 },
        LoadSource::PayloadDuty(
            PayloadDutySource::new(
                "cam",
                25.0,
                vec![TimeInterval::new(120.0, 300.0).expect("window")],
            )
            .expect("payload source"),
        ),
    ]);
    let telemetry = simulate(request).expect("multi-source run").telemetry;
    let names: Vec<&str> = telemetry
        .load_channels
        .iter()
        .map(|channel| channel.name.as_str())
        .collect();
    assert_eq!(names, vec!["base", "payload:cam"]);
    for i in 0..N {
        let total: f64 = telemetry
            .load_channels
            .iter()
            .map(|channel| channel.power_w[i])
            .sum();
        assert_eq!(
            telemetry.load_p_w[i].to_bits(),
            total.to_bits(),
            "energy-tier load_p_w[{i}] must equal the served channel total"
        );
    }
    // Spot checks: samples 2..=5 (t in [120, 300]) carry the payload.
    assert_eq!(telemetry.load_p_w[0], 50.0);
    assert_eq!(telemetry.load_p_w[3], 75.0);
}

// ---------------------------------------------------------------------------
// Sample cap
// ---------------------------------------------------------------------------

#[test]
fn service_sample_cap_rejected() {
    let mut request = base_request(Some(energy_subsystem(200.0)));
    // 2,000,001 samples at 1 s over [0, 2e6] — above the 1e6 cap
    // (MAX_POWER_SIM_SAMPLES).
    request.time_span = (0.0, 2.0 * MAX_POWER_SIM_SAMPLES as f64);
    request.step_s = 1.0;
    expect_rejects(request.validate(), &["MAX_POWER_SIM_SAMPLES", "1000000"]);
}

// ---------------------------------------------------------------------------
// Response contract
// ---------------------------------------------------------------------------

#[test]
fn service_response_telemetry_validates() {
    let response =
        simulate(eclipsing_request(Some(electrical_subsystem()))).expect("electrical run");
    response
        .telemetry
        .validate()
        .expect("response telemetry must re-validate Ok");
}
