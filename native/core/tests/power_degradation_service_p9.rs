//! P9 degradation service/telemetry tests (owner: package p9-service):
//! the standalone power service degradation threading (lowering
//! `PowerSubsystem::degradation` ONCE through
//! `DegradationModels::from_spec`), the `PowerTelemetry` P9 group
//! (empty-Vec-means-absent), the tier guard, and the comms-coupled
//! transmit-model guard.
//!
//! Fixture idioms copied from the P6 service harness
//! (`power_simulation_service_p6.rs`): a per-file `SpiceBackend` stub
//! with a fabricated fixed sun state, `StateProvider` fixtures coded
//! against the trait, and the electrical-tier subsystem fixture —
//! extended here with an optional `DegradationSpec`.
//!
//! Tolerances per the plan: zero-degradation and replay bit-identity
//! `to_bits` exact (tolerance 0); closed-form degradation factors
//! 1e-12; validation tests assert message substrings.

use std::sync::Arc;

use native_core::{
    analysis::{access::StateProvider, power::PowerTelemetry},
    environment::{
        bodies::BodyRegistry, eclipse::EclipseModel, frames::Frame, spice::{SpiceBackend, SpiceCapabilities, SpiceCapability},
    },
    mission::{
        power::{
            ArrayCircuitSpec, ArrayDegradationSpec, BatteryCellSpec, BatteryDegradationSpec,
            BatteryPackSpec, BatterySpec, DegradationSpec, ElectricalPowerSpec, EpsSpec,
            EpsTopology, LoadSpec, PowerSubsystem, SolarArrayPointing, SolarArraySpec,
            SolarCellSpec,
        },
        spacecraft::{PhysicalProperties, Spacecraft},
    },
    power::{
        DegradationModels, ElectricalModel, PowerSimulationRequest, PowerSimulationResponse,
        PowerSimulationService, SECONDS_PER_JULIAN_YEAR,
    },
    runtime::{context::Context, errors::LeibnizResult},
};

// ---------------------------------------------------------------------------
// Grid + geometry fixtures (the P6 harness constants)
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

/// Base bus load, W (the loaded fixtures).
const BASE_LOAD_W: f64 = 200.0;

/// The array annual fade rate of the end-to-end degraded fixture.
const ARRAY_RATE_PER_YEAR: f64 = 0.02;

/// Elapsed mission life at span start of the degraded fixture, Julian
/// years.
const MISSION_AGE_YEARS: f64 = 5.0;

// ---------------------------------------------------------------------------
// SpiceBackend stub (the P6/C7 idiom: fabricated fixed sun state)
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
// StateProvider fixture (coded against the trait)
// ---------------------------------------------------------------------------

/// Provider that parks the craft on the anti-sun side of earth (body
/// between craft and sun) for the controlled eclipse sample block and
/// on a lit perpendicular offset otherwise — the eclipse-crossing span
/// fixture.
struct EclipsingProvider {
    bounds: (f64, f64),
}

impl StateProvider for EclipsingProvider {
    fn frame(&self) -> Frame {
        Frame::body_j2000("earth")
    }

    fn state_at(&self, epoch_et: f64, _ctx: &Context<'_>) -> LeibnizResult<[f64; 6]> {
        Ok(
            if (ECLIPSE_START_ET_S..=ECLIPSE_END_ET_S).contains(&epoch_et) {
                ECLIPSED_STATE
            } else {
                LIT_SIDE_STATE
            },
        )
    }
    fn time_bounds(&self) -> (f64, f64) {
        self.bounds
    }
}

// ---------------------------------------------------------------------------
// Subsystem fixtures (P6 harness + optional DegradationSpec)
// ---------------------------------------------------------------------------

/// Legacy solar-array scalars: 2 m^2 at 30% with ideal sun tracking.
const ARRAY_AREA_M2: f64 = 2.0;
const CELL_EFFICIENCY: f64 = 0.3;

/// Idealized electrical spec: PPT with mppt/harness efficiency exactly
/// 1.0, a flat voc table, and zero internal resistance, no thermal
/// model (the P6 harness fixture).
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

/// EnergyBalance-tier subsystem (no electrical spec attached).
fn energy_subsystem(base_load_w: f64) -> PowerSubsystem {
    PowerSubsystem::new(
        SolarArraySpec::new(
            ARRAY_AREA_M2,
            CELL_EFFICIENCY,
            SolarArrayPointing::SunTracking,
        )
        .expect("solar array spec"),
        BatterySpec::new(200.0, 0.8, 0.95, 0.9).expect("battery spec"),
        LoadSpec::new(base_load_w, Vec::new()).expect("load spec"),
    )
    .expect("power subsystem")
}

/// Electrical-tier subsystem fixture, extended with an optional
/// `DegradationSpec` (the P9 fixture-builder extension).
fn electrical_subsystem(base_load_w: f64, degradation: Option<DegradationSpec>) -> PowerSubsystem {
    let subsystem = energy_subsystem(base_load_w)
        .with_electrical(electrical_spec())
        .expect("with_electrical");
    match degradation {
        Some(degradation) => subsystem
            .with_degradation(degradation)
            .expect("with_degradation"),
        None => subsystem,
    }
}

/// Zero-rate degradation spec: array `AnnualRate` 0.0 plus battery
/// fade rates 0.0/0.0 with no prior FEC.
fn zero_rate_degradation() -> DegradationSpec {
    DegradationSpec::new(
        START,
        Some(ArrayDegradationSpec::AnnualRate { rate_per_year: 0.0 }),
        Some(BatteryDegradationSpec::new(0.0, 0.0, None).expect("battery degradation spec")),
    )
    .expect("degradation spec")
}

/// Degradation spec with BOTH components absent (legal: zero
/// degradation, the harmless-empty convention).
fn empty_degradation() -> DegradationSpec {
    DegradationSpec::new(START, None, None).expect("degradation spec")
}

/// End-to-end degraded fixture: mission start 5 Julian years BEFORE
/// the span start, array fade 2% per year, no battery component.
fn aged_array_degradation() -> DegradationSpec {
    DegradationSpec::new(
        START - MISSION_AGE_YEARS * SECONDS_PER_JULIAN_YEAR,
        Some(ArrayDegradationSpec::AnnualRate {
            rate_per_year: ARRAY_RATE_PER_YEAR,
        }),
        None,
    )
    .expect("degradation spec")
}

/// Eclipsing-provider request over the fixture span.
fn eclipsing_request(power: Option<PowerSubsystem>) -> PowerSimulationRequest {
    PowerSimulationRequest {
        state_provider: Arc::new(EclipsingProvider {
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

/// Run the service against the default registry + sun stub.
fn simulate(request: PowerSimulationRequest) -> LeibnizResult<PowerSimulationResponse> {
    let spice = SunSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = Context::new(&spice, &bodies);
    PowerSimulationService::simulate(request, ctx)
}

// ---------------------------------------------------------------------------
// Assertion helpers
// ---------------------------------------------------------------------------

/// Bit pattern of an f64 channel (tolerance-0 comparisons).
fn bits(channel: &[f64]) -> Vec<u64> {
    channel.iter().map(|x| x.to_bits()).collect()
}

/// Assert every P6 telemetry channel bit-identical (tolerance 0)
/// between two runs.
fn assert_p6_channels_bit_identical(a: &PowerTelemetry, b: &PowerTelemetry, label: &str) {
    assert_eq!(bits(&a.times_s), bits(&b.times_s), "{label}: times_s");
    assert_eq!(bits(&a.soc), bits(&b.soc), "{label}: soc");
    assert_eq!(bits(&a.battery_v), bits(&b.battery_v), "{label}: battery_v");
    assert_eq!(
        bits(&a.battery_i_a),
        bits(&b.battery_i_a),
        "{label}: battery_i_a"
    );
    assert_eq!(bits(&a.bus_v), bits(&b.bus_v), "{label}: bus_v");
    assert_eq!(bits(&a.shunt_p_w), bits(&b.shunt_p_w), "{label}: shunt_p_w");
    assert_eq!(bits(&a.array_p_w), bits(&b.array_p_w), "{label}: array_p_w");
    assert_eq!(
        bits(&a.solar_incident_w),
        bits(&b.solar_incident_w),
        "{label}: solar_incident_w"
    );
    assert_eq!(bits(&a.load_p_w), bits(&b.load_p_w), "{label}: load_p_w");
    assert_eq!(
        bits(&a.shadow_fraction),
        bits(&b.shadow_fraction),
        "{label}: shadow_fraction"
    );
    assert_eq!(bits(&a.incidence), bits(&b.incidence), "{label}: incidence");
    assert_eq!(a.shed, b.shed, "{label}: shed");
    assert_eq!(a.shed_events, b.shed_events, "{label}: shed_events");
    assert_eq!(
        a.load_channels.len(),
        b.load_channels.len(),
        "{label}: load_channels count"
    );
    for (ca, cb) in a.load_channels.iter().zip(&b.load_channels) {
        assert_eq!(ca.name, cb.name, "{label}: load channel name");
        assert_eq!(
            bits(&ca.power_w),
            bits(&cb.power_w),
            "{label}: load channel {} power_w",
            ca.name
        );
    }
}

/// Assert the degradation group is present with every factor exactly
/// 1.0 (bit-compared).
fn assert_unit_factors(telemetry: &PowerTelemetry, label: &str) {
    assert_eq!(
        telemetry.array_degradation_factor.len(),
        N,
        "{label}: array_degradation_factor length"
    );
    assert_eq!(
        telemetry.battery_capacity_factor.len(),
        N,
        "{label}: battery_capacity_factor length"
    );
    assert_eq!(
        telemetry.battery_fec.len(),
        N,
        "{label}: battery_fec length"
    );
    for i in 0..N {
        assert_eq!(
            telemetry.array_degradation_factor[i].to_bits(),
            1.0f64.to_bits(),
            "{label}: array_degradation_factor[{i}] must be exactly 1.0"
        );
        assert_eq!(
            telemetry.battery_capacity_factor[i].to_bits(),
            1.0f64.to_bits(),
            "{label}: battery_capacity_factor[{i}] must be exactly 1.0"
        );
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

// ---------------------------------------------------------------------------
// (1) MILESTONE KEY TEST: zero degradation bit-identical to P6
// ---------------------------------------------------------------------------

/// Zero-load fixture (initial SoC 1.0, no load) over the
/// eclipse-crossing span: SoC is pinned, so run (b)'s FEC counter never
/// accumulates and the spec's exact-0.0 `battery_fec` claim holds at
/// every sample. Runs: (a) degradation absent, (b) zero rates,
/// (c) both components absent. Every P6 channel bit-identical
/// (tolerance 0) across all three; (b)/(c) carry the group with unit
/// factors and zero FEC; (a) carries all three channels EMPTY.
#[test]
fn service_zero_degradation_bit_identical_to_p6() {
    let run = |degradation: Option<DegradationSpec>| {
        simulate(eclipsing_request(Some(electrical_subsystem(
            0.0,
            degradation,
        ))))
        .expect("zero-degradation run")
        .telemetry
    };
    let absent = run(None);
    let zero_rates = run(Some(zero_rate_degradation()));
    let empty_components = run(Some(empty_degradation()));

    // Every P6 channel bit-identical across all three runs.
    assert_p6_channels_bit_identical(&absent, &zero_rates, "absent vs zero-rates");
    assert_p6_channels_bit_identical(&absent, &empty_components, "absent vs empty-components");

    // Run (a): the degradation group is absent (all three EMPTY).
    assert!(absent.array_degradation_factor.is_empty());
    assert!(absent.battery_capacity_factor.is_empty());
    assert!(absent.battery_fec.is_empty());

    // Runs (b) and (c): group present, factors exactly 1.0, FEC
    // exactly 0.0.
    for (telemetry, label) in [(&zero_rates, "zero-rates"), (&empty_components, "empty")] {
        assert_unit_factors(telemetry, label);
        for i in 0..N {
            assert_eq!(
                telemetry.battery_fec[i].to_bits(),
                0.0f64.to_bits(),
                "{label}: battery_fec[{i}] must be exactly 0.0"
            );
        }
    }
}

/// The loaded companion of the key test: with a real base load the SoC
/// swings through the eclipse block, so run (b)'s FEC counter
/// accumulates — the P6 channels must STILL be bit-identical across
/// all three runs (zero-rate factors are exactly 1.0 and bit-inert),
/// (b)'s `battery_fec` starts at exactly 0.0 and is non-decreasing,
/// and (c)'s stays exactly 0.0 (no battery model).
#[test]
fn service_zero_rate_degradation_with_load_bit_identical_p6_channels() {
    let run = |degradation: Option<DegradationSpec>| {
        simulate(eclipsing_request(Some(electrical_subsystem(
            BASE_LOAD_W,
            degradation,
        ))))
        .expect("loaded zero-degradation run")
        .telemetry
    };
    let absent = run(None);
    let zero_rates = run(Some(zero_rate_degradation()));
    let empty_components = run(Some(empty_degradation()));

    // The eclipse block must actually swing the SoC — otherwise this
    // fixture proves nothing beyond the zero-load key test.
    assert!(
        absent.soc.iter().any(|&s| s < 1.0),
        "loaded fixture must discharge through the eclipse block"
    );

    assert_p6_channels_bit_identical(&absent, &zero_rates, "loaded absent vs zero-rates");
    assert_p6_channels_bit_identical(
        &absent,
        &empty_components,
        "loaded absent vs empty-components",
    );

    assert_unit_factors(&zero_rates, "loaded zero-rates");
    assert_unit_factors(&empty_components, "loaded empty");
    // (b): FEC seeds at exactly 0.0 and is non-decreasing as the SoC
    // swings.
    assert_eq!(zero_rates.battery_fec[0].to_bits(), 0.0f64.to_bits());
    for i in 1..N {
        assert!(
            zero_rates.battery_fec[i] >= zero_rates.battery_fec[i - 1],
            "battery_fec must be non-decreasing at sample {i}"
        );
    }
    assert!(
        zero_rates.battery_fec[N - 1] > 0.0,
        "the eclipse swing must accumulate FEC"
    );
    // (c): no battery model — the channel is exactly 0.0 throughout.
    for i in 0..N {
        assert_eq!(empty_components.battery_fec[i].to_bits(), 0.0f64.to_bits());
    }
}

// ---------------------------------------------------------------------------
// (2) End-to-end degraded run: closed-form array factor
// ---------------------------------------------------------------------------

#[test]
fn service_degraded_run_matches_closed_form_array_factor() {
    let telemetry = simulate(eclipsing_request(Some(electrical_subsystem(
        BASE_LOAD_W,
        Some(aged_array_degradation()),
    ))))
    .expect("degraded run")
    .telemetry;

    let mission_start = START - MISSION_AGE_YEARS * SECONDS_PER_JULIAN_YEAR;
    assert_eq!(telemetry.array_degradation_factor.len(), N);
    for i in 0..N {
        // years_i from the span start plus i times step (the frozen
        // product rule).
        let t_i = START + i as f64 * STEP_S;
        let years_i = (t_i - mission_start) / SECONDS_PER_JULIAN_YEAR;
        let expected = (1.0 - ARRAY_RATE_PER_YEAR).powf(years_i);
        let factor = telemetry.array_degradation_factor[i];
        assert!(
            (factor - expected).abs() <= 1e-12,
            "array_degradation_factor[{i}] = {factor} must match the closed form \
             {expected} within 1e-12"
        );
        // Strictly below the factor 5 years earlier, by the
        // closed-form ratio (1 - rate)^5.
        let five_years_earlier = (1.0 - ARRAY_RATE_PER_YEAR).powf(years_i - MISSION_AGE_YEARS);
        assert!(
            factor < five_years_earlier,
            "factor[{i}] = {factor} must be strictly below the 5-years-earlier \
             factor {five_years_earlier}"
        );
        let ratio_form = five_years_earlier * (1.0 - ARRAY_RATE_PER_YEAR).powf(MISSION_AGE_YEARS);
        assert!(
            (factor - ratio_form).abs() <= 1e-12,
            "factor[{i}] = {factor} must equal the 5-years-earlier factor times \
             (1 - rate)^5 = {ratio_form} within 1e-12"
        );
    }
    // No battery component: capacity factor exactly 1.0, FEC exactly
    // 0.0.
    for i in 0..N {
        assert_eq!(telemetry.battery_capacity_factor[i].to_bits(), 1.0f64.to_bits());
        assert_eq!(telemetry.battery_fec[i].to_bits(), 0.0f64.to_bits());
    }
    // Defense in depth already ran in the service; re-validate here.
    telemetry
        .validate()
        .expect("degraded telemetry must validate");
}

// ---------------------------------------------------------------------------
// (3) solar_incident_w isolation
// ---------------------------------------------------------------------------

#[test]
fn service_degradation_does_not_touch_incident_channels() {
    let degraded = simulate(eclipsing_request(Some(electrical_subsystem(
        BASE_LOAD_W,
        Some(aged_array_degradation()),
    ))))
    .expect("degraded run")
    .telemetry;
    let undegraded = simulate(eclipsing_request(Some(electrical_subsystem(
        BASE_LOAD_W,
        None,
    ))))
    .expect("undegraded run")
    .telemetry;

    // Degradation reduces electrical conversion only: the
    // pre-conversion incident channel and the geometry channels are
    // bit-identical.
    assert_eq!(
        bits(&degraded.solar_incident_w),
        bits(&undegraded.solar_incident_w),
        "solar_incident_w must be untouched by degradation"
    );
    assert_eq!(
        bits(&degraded.shadow_fraction),
        bits(&undegraded.shadow_fraction),
        "shadow_fraction must be untouched by degradation"
    );
    assert_eq!(
        bits(&degraded.incidence),
        bits(&undegraded.incidence),
        "incidence must be untouched by degradation"
    );
    // Sanity: the degraded run really did convert less power in
    // sunlight (sample 0 is lit).
    assert!(
        degraded.array_p_w[0] < undegraded.array_p_w[0],
        "degraded array power must fall below the undegraded run in sunlight"
    );
}

// ---------------------------------------------------------------------------
// (4) Telemetry contract: the P9 group validation rules
// ---------------------------------------------------------------------------

/// Minimal valid P6 telemetry (group absent).
fn base_telemetry() -> PowerTelemetry {
    PowerTelemetry {
        times_s: vec![0.0, 60.0],
        soc: vec![1.0, 0.9],
        array_p_w: vec![0.0, 0.0],
        solar_incident_w: vec![0.0, 0.0],
        load_p_w: vec![10.0, 10.0],
        shadow_fraction: vec![1.0, 1.0],
        incidence: vec![1.0, 1.0],
        shed: vec![false, false],
        ..Default::default()
    }
}

#[test]
fn telemetry_degradation_group_validation_rules() {
    // Group-absent accepted (the P6 fixture still validates).
    base_telemetry()
        .validate()
        .expect("absent degradation group must validate");

    // Partial group: one channel populated, two empty — rejected
    // naming the short channel (array populated, battery factor short).
    let mut partial = base_telemetry();
    partial.array_degradation_factor = vec![1.0, 1.0];
    expect_rejects(partial.validate(), &["battery_capacity_factor", "0", "2"]);

    // Partial group the other way round: only battery_fec populated —
    // the first short channel named is array_degradation_factor.
    let mut partial_fec = base_telemetry();
    partial_fec.battery_fec = vec![0.0, 0.5];
    expect_rejects(partial_fec.validate(), &["array_degradation_factor", "0", "2"]);

    // Full group with every channel populated is accepted.
    let mut full = base_telemetry();
    full.array_degradation_factor = vec![1.0, 0.98];
    full.battery_capacity_factor = vec![1.0, 0.99];
    full.battery_fec = vec![0.0, 0.5];
    full.validate().expect("full degradation group must validate");

    // Factor above 1.0 rejected.
    let mut above = base_telemetry();
    above.array_degradation_factor = vec![1.0, 1.5];
    above.battery_capacity_factor = vec![1.0, 1.0];
    above.battery_fec = vec![0.0, 0.0];
    expect_rejects(
        above.validate(),
        &["array_degradation_factor[1]", "within [0, 1]"],
    );

    // Negative factor rejected.
    let mut negative = base_telemetry();
    negative.array_degradation_factor = vec![1.0, 1.0];
    negative.battery_capacity_factor = vec![1.0, -0.1];
    negative.battery_fec = vec![0.0, 0.0];
    expect_rejects(
        negative.validate(),
        &["battery_capacity_factor[1]", "within [0, 1]"],
    );

    // NaN battery_fec rejected.
    let mut nan_fec = base_telemetry();
    nan_fec.array_degradation_factor = vec![1.0, 1.0];
    nan_fec.battery_capacity_factor = vec![1.0, 1.0];
    nan_fec.battery_fec = vec![f64::NAN, 0.0];
    expect_rejects(nan_fec.validate(), &["battery_fec[0]", "finite"]);
}

// ---------------------------------------------------------------------------
// (5) Tier guard + Spacecraft precedence
// ---------------------------------------------------------------------------

#[test]
fn subsystem_degradation_requires_electrical_tier_and_precedence_resolves() {
    // with_degradation without with_electrical: rejected naming the
    // tier.
    expect_rejects(
        energy_subsystem(BASE_LOAD_W).with_degradation(aged_array_degradation()),
        &["PowerModelFidelity::Electrical", "EnergyBalance"],
    );

    // The same subsystem after with_electrical is accepted.
    let degraded = energy_subsystem(BASE_LOAD_W)
        .with_electrical(electrical_spec())
        .expect("with_electrical")
        .with_degradation(aged_array_degradation())
        .expect("degradation on the electrical tier must be accepted");

    // Spacecraft::with_power carries the degraded subsystem through
    // the P3 precedence single home: identical to the explicit-field
    // run (bit-identical channels including the degradation group).
    let spacecraft = Spacecraft::new(
        PhysicalProperties::new(500.0, 2.0, 2.2, 1.8).expect("physical properties"),
    )
    .expect("spacecraft")
    .with_power(degraded.clone())
    .expect("with_power");
    let mut fallback = eclipsing_request(None);
    fallback.spacecraft = Some(spacecraft);
    let fallback_telemetry = simulate(fallback).expect("fallback run").telemetry;
    let explicit_telemetry = simulate(eclipsing_request(Some(degraded)))
        .expect("explicit run")
        .telemetry;

    assert_p6_channels_bit_identical(&fallback_telemetry, &explicit_telemetry, "precedence");
    assert_eq!(
        bits(&fallback_telemetry.array_degradation_factor),
        bits(&explicit_telemetry.array_degradation_factor),
        "precedence: array_degradation_factor"
    );
    assert_eq!(
        bits(&fallback_telemetry.battery_capacity_factor),
        bits(&explicit_telemetry.battery_capacity_factor),
        "precedence: battery_capacity_factor"
    );
    assert_eq!(
        bits(&fallback_telemetry.battery_fec),
        bits(&explicit_telemetry.battery_fec),
        "precedence: battery_fec"
    );
    assert!(
        !fallback_telemetry.array_degradation_factor.is_empty(),
        "the fallback run must carry the degradation group"
    );
}

// ---------------------------------------------------------------------------
// (6) Transmit-model guard (the comms-coupled path)
// ---------------------------------------------------------------------------

#[test]
fn transmit_electrical_model_rejects_degradation_carrying_subsystem() {
    let g_effective = vec![1361.0; 4];

    // Degradation-carrying Electrical subsystem: rejected, naming
    // degradation and pointing at the standalone service.
    expect_rejects(
        ElectricalModel::new(
            &electrical_subsystem(BASE_LOAD_W, Some(aged_array_degradation())),
            10.0,
            g_effective.clone(),
            STEP_S,
        ),
        &["degradation", "PowerSimulationService"],
    );

    // Regression: the same subsystem WITHOUT degradation still
    // constructs.
    ElectricalModel::new(
        &electrical_subsystem(BASE_LOAD_W, None),
        10.0,
        g_effective,
        STEP_S,
    )
    .expect("undegraded electrical transmit model must construct");
}

// ---------------------------------------------------------------------------
// (7) Replay determinism
// ---------------------------------------------------------------------------

#[test]
fn service_degraded_replay_bit_identical() {
    let degradation = || {
        DegradationSpec::new(
            START - MISSION_AGE_YEARS * SECONDS_PER_JULIAN_YEAR,
            Some(ArrayDegradationSpec::AnnualRate {
                rate_per_year: ARRAY_RATE_PER_YEAR,
            }),
            Some(
                BatteryDegradationSpec::new(0.05, 0.001, Some(2.0))
                    .expect("battery degradation spec"),
            ),
        )
        .expect("degradation spec")
    };
    let run = || {
        simulate(eclipsing_request(Some(electrical_subsystem(
            BASE_LOAD_W,
            Some(degradation()),
        ))))
        .expect("degraded run")
        .telemetry
    };
    let a = run();
    let b = run();

    assert_p6_channels_bit_identical(&a, &b, "replay");
    assert_eq!(
        bits(&a.array_degradation_factor),
        bits(&b.array_degradation_factor),
        "replay: array_degradation_factor"
    );
    assert_eq!(
        bits(&a.battery_capacity_factor),
        bits(&b.battery_capacity_factor),
        "replay: battery_capacity_factor"
    );
    assert_eq!(
        bits(&a.battery_fec),
        bits(&b.battery_fec),
        "replay: battery_fec"
    );
    // The fixture is genuinely degraded: both factor channels sit
    // strictly below 1.0 and FEC starts at the configured 2.0.
    assert!(a.array_degradation_factor.iter().all(|&f| f < 1.0));
    assert!(a.battery_capacity_factor.iter().all(|&f| f < 1.0));
    assert_eq!(a.battery_fec[0].to_bits(), 2.0f64.to_bits());
}

// ---------------------------------------------------------------------------
// (8) initial_fec pass-through
// ---------------------------------------------------------------------------

#[test]
fn service_initial_fec_passes_through_to_first_sample() {
    let mission_start = START - 2.0 * SECONDS_PER_JULIAN_YEAR;
    let spec = DegradationSpec::new(
        mission_start,
        None,
        Some(BatteryDegradationSpec::new(0.05, 0.01, Some(3.5)).expect("battery degradation spec")),
    )
    .expect("degradation spec");

    let telemetry = simulate(eclipsing_request(Some(electrical_subsystem(
        BASE_LOAD_W,
        Some(spec.clone()),
    ))))
    .expect("initial_fec run")
    .telemetry;

    // battery_fec[0] is the configured initial_fec, exactly.
    assert_eq!(
        telemetry.battery_fec[0].to_bits(),
        3.5f64.to_bits(),
        "battery_fec[0] must be exactly the configured initial_fec 3.5"
    );
    // The first-sample capacity factor equals the single-home
    // composition snapshot_at(span_start, 3.5) bit-exactly.
    let models = DegradationModels::from_spec(&spec).expect("degradation models");
    let snapshot = models.snapshot_at(START, 3.5);
    assert_eq!(
        telemetry.battery_capacity_factor[0].to_bits(),
        snapshot.battery_capacity_factor.to_bits(),
        "battery_capacity_factor[0] must equal snapshot_at(span_start, initial_fec) \
         bit-exactly"
    );
    assert!(
        snapshot.battery_capacity_factor < 1.0,
        "the aged fixture must actually degrade the pack"
    );
    // FEC is non-decreasing from the seeded count.
    for i in 1..telemetry.battery_fec.len() {
        assert!(
            telemetry.battery_fec[i] >= telemetry.battery_fec[i - 1],
            "battery_fec must be non-decreasing at sample {i}"
        );
    }
}
