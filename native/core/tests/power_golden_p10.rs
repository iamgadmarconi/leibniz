//! P10 golden fixed-config LEO eclipse-cycle scenario — owner
//! p10-rust-golden.
//!
//! This file compiles as a separate crate: only `pub` items of
//! native-core are reachable, so it also guards the re-export wiring of
//! the public power surface (`PowerSimulationService`, the P5 load
//! sources, the P3 mission specs, and the `analysis::power` metrics).
//!
//! FROZEN conventions under test:
//! - Determinism: the whole power pipeline is deterministic BY
//!   CONSTRUCTION — no RNG anywhere in the power code — so two
//!   in-process runs must replay every f64 channel, every shed flag,
//!   and every shed-event epoch BIT-IDENTICALLY (`to_bits` tolerance 0).
//! - SoC in [0, 1] over FULL capacity; usable floor
//!   `soc_floor = 1 - depth_of_discharge_limit`;
//!   `battery_wh = soc * capacity_wh`.
//! - March: ZOH on an explicit grid (`start + i * step` product rule);
//!   gate and shed decisions evaluated at step START; events
//!   grid-quantized.
//! - Eclipse: `EclipseModel::Cylindrical` is the frozen regression
//!   default (binary shadow fraction, closed-form crossings for a
//!   circular orbit).
//! - The `EnergyBalance` tier is the exact existing C7 math, bit-frozen
//!   forever (`comms_power_c7`, `comms_network_power_n4`,
//!   `comms_golden_c10` enforce it).
//! - Time is TDB `et` seconds past J2000 everywhere.
//!
//! REPRODUCTION CONFIG (FROZEN — the docs package quotes this table):
//!
//! | item              | value                                                       |
//! |-------------------|-------------------------------------------------------------|
//! | orbit             | circular equatorial LEO, MU = 398600.4418 km^3/s^2,         |
//! |                   | r = 7000 km, w = sqrt(MU/r^3) (~1.078e-3 rad/s),            |
//! |                   | period = 2*pi/w (~5828.5 s)                                 |
//! | sun               | fixed at [1.495978707e8, 0, 0] km relative to earth (SPICE  |
//! |                   | stub, identity rotations)                                   |
//! | bodies            | `BodyRegistry::default_solar_system()`                      |
//! | march             | time_span (0, 11700) s (just over two orbits), step 30 s,   |
//! |                   | `EclipseModel::Cylindrical`, central body "earth"           |
//! | RUN E (energy)    | SolarArraySpec(4.0 m^2, 0.30, SunTracking);                 |
//! |                   | BatterySpec(420 Wh, DoD 0.8, eff 0.95/0.92);                |
//! |                   | LoadSpec(150 W base, [("x-tx", 80 W)]); default fidelity    |
//! |                   | (EnergyBalance), initial_soc 1.0; attitude/panels/loads None|
//! | RUN L (electrical)| same legacy specs plus SolarCellSpec(2.70 V, 0.52 A,        |
//! |                   | 2.41 V, 0.50 A, 1361 W/m^2, 301.15 K, 4e-4 A/K, -6.2e-3 V/K)|
//! |                   | ArrayCircuitSpec(20 x 30); ArrayThermalSpec(0.90, 1.62,     |
//! |                   | 210 K, 9000 J/(m^2 K)); BatteryCellSpec(voc (0,3.0),        |
//! |                   | (0.5,3.6), (1,4.1); 0.05 ohm; 3.0 Ah; coulombic 0.99);      |
//! |                   | BatteryPackSpec(8s x 4p); EpsSpec(DirectEnergyTransfer,     |
//! |                   | harness 0.96, taper 0.90); initial_soc 0.65                 |
//! | RUN L loads       | Base 150 W; Modes "imaging" 90 W over [1200, 1800) and      |
//! |                   | "burst" `BURST_LOAD_W` over [8100, 8700) (inside the        |
//! |                   | second-orbit eclipse, sized to drive SoC to the DoD floor); |
//! |                   | PayloadDuty "cam" 60 W over [900, 1500)                     |
//!
//! FROZEN channel names: `base`, `modes`, `payload:cam`.
//!
//! EMBEDDED GOLDEN CONSTANTS: the `golden` module below was produced by
//! running this exact fixture once and embedding the printed values.
//! Documented tolerances (each restated inline at its assertion,
//! mirroring the P8 artifact tolerances): epochs/times 1e-9 s absolute;
//! soc and fractions 1e-12 absolute; powers/volts/amps 1e-9 absolute;
//! counts and flags exact.
//!
//! REGENERATION recipe (after an INTENDED behavior change only):
//!   cargo test -p native-core --test power_golden_p10 -- \
//!     --ignored regen_print_golden_constants --nocapture
//! then replace the whole `mod golden` block with the printed one.
//!
//! Fixture idioms are self-contained per-file copies (the established
//! separate-crate pattern): `SunSpice` from
//! power_simulation_service_p6.rs (identity rotations plus an `spkezr`
//! arm answering the sun query with a fabricated fixed sun state), a
//! `CircularLeoProvider` coded against the `StateProvider` trait, and
//! the comms_golden_c10.rs embedded-golden + ignored-regen-helper
//! recipe.

use std::sync::Arc;

use native_core::{
    analysis::{
        access::StateProvider,
        power::{
            PowerTelemetry, battery_throughput_fec, dod_margin, min_soc, per_source_energy_shares,
            worst_eclipse,
        },
    },
    environment::{
        bodies::BodyRegistry, eclipse::EclipseModel, frames::Frame, spice::{SpiceBackend, SpiceCapabilities, SpiceCapability},
    },
    mission::power::{
        ArrayCircuitSpec, ArrayThermalSpec, BatteryCellSpec, BatteryPackSpec, BatterySpec,
        ElectricalPowerSpec, EpsSpec, EpsTopology, LoadSpec, PowerSubsystem, SolarArrayPointing,
        SolarArraySpec, SolarCellSpec,
    },
    power::{
        LoadSource, ModeScheduleSpec, ModeWindow, PayloadDutySource, PowerSimulationRequest,
        PowerSimulationResponse, PowerSimulationService, TimeInterval,
    },
    runtime::{context::Context, errors::LeibnizResult},
};

// ---------------------------------------------------------------------------
// Orbit fixture (FROZEN reproduction config)
// ---------------------------------------------------------------------------

/// Earth gravitational parameter, km^3/s^2.
const MU_KM3_S2: f64 = 398600.4418;

/// Circular orbit radius, km.
const R_ORBIT_KM: f64 = 7000.0;

/// March span, TDB et seconds past J2000: just over two orbits.
const START_ET_S: f64 = 0.0;
const END_ET_S: f64 = 11_700.0;

/// March step, seconds (one grid step — the eclipse-crossing bound).
const STEP_S: f64 = 30.0;

/// Sample count over the span: 11700 / 30 + 1.
const N: usize = 391;

/// Fabricated fixed sun position relative to earth, J2000 km (1 au on
/// the +x axis).
const SUN_POS_KM: [f64; 3] = [1.495978707e8, 0.0, 0.0];

/// RUN L burst-mode load, W: sits inside the second-orbit eclipse
/// ([8100, 8700) s) and is sized to drive the SoC to the DoD floor,
/// producing at least one `LoadShedEvent` (asserted non-vacuously).
const BURST_LOAD_W: f64 = 1400.0;

/// Orbit angular rate `w = sqrt(MU / r^3)`, rad/s (~1.078e-3).
fn orbit_rate_rad_s() -> f64 {
    (MU_KM3_S2 / (R_ORBIT_KM * R_ORBIT_KM * R_ORBIT_KM)).sqrt()
}

/// Orbit period `2 * pi / w`, seconds (~5828.5).
fn orbit_period_s() -> f64 {
    2.0 * std::f64::consts::PI / orbit_rate_rad_s()
}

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

/// Circular equatorial LEO provider: the analytic two-body state at
/// orbit angle `w * t` (J2000 km, km/s).
struct CircularLeoProvider;

impl StateProvider for CircularLeoProvider {
    fn frame(&self) -> Frame {
        Frame::body_j2000("earth")
    }

    fn state_at(&self, epoch_et: f64, _ctx: &Context<'_>) -> LeibnizResult<[f64; 6]> {
        let w = orbit_rate_rad_s();
        let (sin_wt, cos_wt) = (w * epoch_et).sin_cos();
        Ok([
            R_ORBIT_KM * cos_wt,
            R_ORBIT_KM * sin_wt,
            0.0,
            -R_ORBIT_KM * w * sin_wt,
            R_ORBIT_KM * w * cos_wt,
            0.0,
        ])
    }
    fn time_bounds(&self) -> (f64, f64) {
        (0.0, 12_000.0)
    }
}

// ---------------------------------------------------------------------------
// Subsystem fixtures (FROZEN reproduction config)
// ---------------------------------------------------------------------------

/// The three shared legacy specs: array 4 m^2 at 30% sun tracking,
/// battery 420 Wh / DoD 0.8 / eff 0.95 & 0.92, loads 150 W base plus
/// the "x-tx" 80 W transmit entry.
fn legacy_specs() -> (SolarArraySpec, BatterySpec, LoadSpec) {
    (
        SolarArraySpec::new(4.0, 0.3, SolarArrayPointing::SunTracking).expect("solar array spec"),
        BatterySpec::new(420.0, 0.8, 0.95, 0.92).expect("battery spec"),
        LoadSpec::new(150.0, vec![("x-tx".to_string(), 80.0)]).expect("load spec"),
    )
}

/// RUN E subsystem: legacy specs only — the legacy constructor stays
/// `PowerModelFidelity::EnergyBalance` with default `initial_soc` 1.0.
fn energy_subsystem() -> PowerSubsystem {
    let (solar_array, battery, loads) = legacy_specs();
    PowerSubsystem::new(solar_array, battery, loads).expect("power subsystem")
}

/// RUN L electrical block (FROZEN constructor argument orders — see the
/// reproduction table).
fn electrical_spec() -> ElectricalPowerSpec {
    ElectricalPowerSpec::new(
        // voc_v, isc_a, vmp_v, imp_a, g_ref_w_m2, t_ref_k,
        // alpha_isc_a_per_k, beta_voc_v_per_k.
        SolarCellSpec::new(2.70, 0.52, 2.41, 0.50, 1361.0, 301.15, 0.0004, -0.0062)
            .expect("solar cell spec"),
        ArrayCircuitSpec::new(20, 30).expect("array circuit spec"),
        // absorptivity, emissivity_effective, sink_temperature_k,
        // areal_heat_capacity_j_per_m2_k.
        Some(ArrayThermalSpec::new(0.90, 1.62, 210.0, 9000.0).expect("array thermal spec")),
        BatteryCellSpec::new(
            vec![(0.0, 3.0), (0.5, 3.6), (1.0, 4.1)],
            0.05,
            3.0,
            Some(0.99),
        )
        .expect("battery cell spec"),
        BatteryPackSpec::new(8, 4).expect("battery pack spec"),
        EpsSpec::new(EpsTopology::DirectEnergyTransfer, 0.96, 0.90).expect("eps spec"),
    )
    .expect("electrical power spec")
}

/// RUN L subsystem: the legacy specs plus the electrical block
/// (`with_electrical` selects the Electrical tier) at initial SoC 0.65.
fn electrical_subsystem() -> PowerSubsystem {
    energy_subsystem()
        .with_electrical(electrical_spec())
        .expect("with_electrical")
        .with_initial_soc(0.65)
        .expect("with_initial_soc")
}

/// RUN L load sources (FROZEN channel names `base`, `modes`,
/// `payload:cam`): base 150 W; mode schedule "imaging" 90 W over
/// [1200, 1800) and "burst" [`BURST_LOAD_W`] over [8100, 8700); payload
/// duty "cam" 60 W over [900, 1500).
fn run_l_loads() -> Vec<LoadSource> {
    vec![
        LoadSource::Base { load_w: 150.0 },
        LoadSource::Modes(
            ModeScheduleSpec::new(
                vec![
                    ("imaging".to_string(), 90.0),
                    ("burst".to_string(), BURST_LOAD_W),
                ],
                vec![
                    ModeWindow::new(
                        "imaging",
                        TimeInterval::new(1200.0, 1800.0).expect("imaging window"),
                    )
                    .expect("imaging mode window"),
                    ModeWindow::new(
                        "burst",
                        TimeInterval::new(8100.0, 8700.0).expect("burst window"),
                    )
                    .expect("burst mode window"),
                ],
            )
            .expect("mode schedule spec"),
        ),
        LoadSource::PayloadDuty(
            PayloadDutySource::new(
                "cam",
                60.0,
                vec![TimeInterval::new(900.0, 1500.0).expect("cam window")],
            )
            .expect("payload duty source"),
        ),
    ]
}

/// RUN E request: energy tier, attitude/panels/loads all None (the
/// loads default to the subsystem base load).
fn run_e_request() -> PowerSimulationRequest {
    PowerSimulationRequest {
        state_provider: Arc::new(CircularLeoProvider),
        central_body: "earth".to_string(),
        time_span: (START_ET_S, END_ET_S),
        step_s: STEP_S,
        power: Some(energy_subsystem()),
        spacecraft: None,
        attitude: None,
        panels: None,
        eclipse_model: EclipseModel::Cylindrical,
        loads: None,
    }
}

/// RUN L request: electrical tier with the three-source load timeline.
fn run_l_request() -> PowerSimulationRequest {
    PowerSimulationRequest {
        power: Some(electrical_subsystem()),
        loads: Some(run_l_loads()),
        ..run_e_request()
    }
}

/// Run the service against the default registry + sun stub.
fn simulate(request: PowerSimulationRequest) -> PowerSimulationResponse {
    let spice = SunSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = Context::new(&spice, &bodies);
    PowerSimulationService::simulate(request, ctx).expect("power simulation run")
}

// ---------------------------------------------------------------------------
// Pinned-subsample plumbing
// ---------------------------------------------------------------------------

/// Number of pinned samples: the stride-20 subsample 0, 20, ..., 380
/// (20 indices) plus the LAST sample (index 390).
const PINNED_COUNT: usize = 21;

/// Pinned sample indices: stride 20 from 0 plus the last sample.
fn pinned_indices() -> Vec<usize> {
    let mut indices: Vec<usize> = (0..N).step_by(20).collect();
    if *indices.last().expect("non-empty indices") != N - 1 {
        indices.push(N - 1);
    }
    assert_eq!(indices.len(), PINNED_COUNT, "pinned index count");
    indices
}

/// Subsample `channel` at the pinned indices.
fn pin(channel: &[f64]) -> Vec<f64> {
    assert_eq!(channel.len(), N, "channel length before pinning");
    pinned_indices().iter().map(|&i| channel[i]).collect()
}

/// Assert `actual` within `tol` (absolute) of `expected`.
fn assert_close(actual: f64, expected: f64, tol: f64, label: &str) {
    assert!(
        (actual - expected).abs() <= tol,
        "{label}: actual {actual:e} expected {expected:e} tolerance {tol:e}"
    );
}

/// Assert every pinned entry of `channel` within `tol` (absolute) of
/// the golden array.
fn assert_pinned(channel: &[f64], expected: &[f64; PINNED_COUNT], tol: f64, label: &str) {
    let actual = pin(channel);
    for (k, (&a, &e)) in actual.iter().zip(expected.iter()).enumerate() {
        assert_close(a, e, tol, &format!("{label}[pinned {k}]"));
    }
}

// ---------------------------------------------------------------------------
// Embedded golden constants
// ---------------------------------------------------------------------------

#[rustfmt::skip]
mod golden {
    //! Produced by `regen_print_golden_constants` (see the file header
    //! for the recipe). Do not edit by hand.

    /// RUN E (EnergyBalance tier): pinned stride-20 channels.
    pub const E_TIMES_S: [f64; 21] = [
        0.00000000000000000e0,
        6.00000000000000000e2,
        1.20000000000000000e3,
        1.80000000000000000e3,
        2.40000000000000000e3,
        3.00000000000000000e3,
        3.60000000000000000e3,
        4.20000000000000000e3,
        4.80000000000000000e3,
        5.40000000000000000e3,
        6.00000000000000000e3,
        6.60000000000000000e3,
        7.20000000000000000e3,
        7.80000000000000000e3,
        8.40000000000000000e3,
        9.00000000000000000e3,
        9.60000000000000000e3,
        1.02000000000000000e4,
        1.08000000000000000e4,
        1.14000000000000000e4,
        1.17000000000000000e4,
    ];
    pub const E_SOC: [f64; 21] = [
        1.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
        9.41770186335402770e-1,
        8.77070393374739243e-1,
        8.12370600414075605e-1,
        9.66009516695258474e-1,
        1.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
        9.87060041407867295e-1,
        9.22360248447203657e-1,
        8.57660455486540130e-1,
        7.92960662525876492e-1,
        1.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
    ];
    pub const E_ARRAY_P_W: [f64; 21] = [
        1.63335285247598449e3,
        1.63332197532075725e3,
        1.63324182283706591e3,
        1.63314478288377359e3,
        0.00000000000000000e0,
        0.00000000000000000e0,
        0.00000000000000000e0,
        1.63317191870395709e3,
        1.63326813335064185e3,
        1.63333682993652587e3,
        1.63335024786358599e3,
        1.63330296417987006e3,
        1.63321408789873522e3,
        0.00000000000000000e0,
        0.00000000000000000e0,
        0.00000000000000000e0,
        0.00000000000000000e0,
        1.63320001222240035e3,
        1.63329212269948380e3,
        1.63334702160116785e3,
        1.63335268852132981e3,
    ];
    pub const E_LOAD_P_W: [f64; 21] = [
        1.50000000000000000e2,
        1.50000000000000000e2,
        1.50000000000000000e2,
        1.50000000000000000e2,
        1.50000000000000000e2,
        1.50000000000000000e2,
        1.50000000000000000e2,
        1.50000000000000000e2,
        1.50000000000000000e2,
        1.50000000000000000e2,
        1.50000000000000000e2,
        1.50000000000000000e2,
        1.50000000000000000e2,
        1.50000000000000000e2,
        1.50000000000000000e2,
        1.50000000000000000e2,
        1.50000000000000000e2,
        1.50000000000000000e2,
        1.50000000000000000e2,
        1.50000000000000000e2,
        1.50000000000000000e2,
    ];
    pub const E_SHADOW_FRACTION: [f64; 21] = [
        1.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
        0.00000000000000000e0,
        0.00000000000000000e0,
        0.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
        0.00000000000000000e0,
        0.00000000000000000e0,
        0.00000000000000000e0,
        0.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
    ];

    /// RUN E: analysis::power metrics.
    pub const E_MIN_SOC: f64 = 7.70315734989644230e-1;
    pub const E_MIN_SOC_EPOCH_ET_S: f64 = 3.99000000000000000e3;
    pub const E_DOD_MARGIN: f64 = 5.70315734989644274e-1;
    pub const E_ECLIPSE_COUNT: usize = 2;
    pub const E_WORST_ECLIPSE_DURATION_S: f64 = 2.10000000000000000e3;
    pub const E_WORST_ECLIPSE_DEPTH: f64 = 1.00000000000000000e0;
    pub const E_BATTERY_THROUGHPUT_FEC: f64 = 4.59368530020711541e-1;

    /// RUN L (Electrical tier): pinned stride-20 channels.
    pub const L_TIMES_S: [f64; 21] = [
        0.00000000000000000e0,
        6.00000000000000000e2,
        1.20000000000000000e3,
        1.80000000000000000e3,
        2.40000000000000000e3,
        3.00000000000000000e3,
        3.60000000000000000e3,
        4.20000000000000000e3,
        4.80000000000000000e3,
        5.40000000000000000e3,
        6.00000000000000000e3,
        6.60000000000000000e3,
        7.20000000000000000e3,
        7.80000000000000000e3,
        8.40000000000000000e3,
        9.00000000000000000e3,
        9.60000000000000000e3,
        1.02000000000000000e4,
        1.08000000000000000e4,
        1.14000000000000000e4,
        1.17000000000000000e4,
    ];
    pub const L_SOC: [f64; 21] = [
        6.50000000000000022e-1,
        8.04702146376887528e-1,
        9.39765740792504634e-1,
        9.80130903413593879e-1,
        9.22105927107878864e-1,
        8.53030635120722858e-1,
        7.82686799897906793e-1,
        7.85067607014269808e-1,
        9.28645477913570438e-1,
        9.86248761303072041e-1,
        9.97482261087066391e-1,
        9.99546057017580147e-1,
        9.99918531686508238e-1,
        9.86531762514866628e-1,
        4.85142348940193313e-1,
        1.99999999999999956e-1,
        1.99999999999999956e-1,
        2.88196001917034039e-1,
        4.27612174509558240e-1,
        5.75078209972368137e-1,
        6.50731957854828069e-1,
    ];
    pub const L_BATTERY_V: [f64; 21] = [
        3.11156933595117273e1,
        3.23728930770271788e1,
        3.27259519704597750e1,
        3.28770479145218602e1,
        3.16836914977970174e1,
        3.11221917511444524e1,
        3.05500384138141925e1,
        3.21140768405437385e1,
        3.30263121390195806e1,
        3.28514201782185040e1,
        3.28098471932114748e1,
        3.28017987519577616e1,
        3.28003240688551685e1,
        3.22071128181851591e1,
        2.09508302877355881e1,
        2.59200000000000017e1,
        2.59200000000000017e1,
        2.77432386167739296e1,
        2.91545067909064031e1,
        3.04940171509621436e1,
        3.11143623964838021e1,
    ];
    pub const L_BATTERY_I_A: [f64; 21] = [
        1.11569335951172608e1,
        1.13527590601207820e1,
        4.07826044119736686e0,
        2.36000687213114446e0,
        -4.93155919066009574e0,
        -5.02053329821329974e0,
        -5.11455985369060873e0,
        1.03353598442958070e1,
        7.97148315711017119e0,
        1.61430087793928934e0,
        2.99891045149481672e-1,
        5.43029581712168238e-2,
        9.75815363104080152e-3,
        -4.85141281933772994e0,
        -7.70653626209026612e1,
        0.00000000000000000e0,
        0.00000000000000000e0,
        9.76556998370400109e0,
        1.04942991561464378e1,
        1.09339147118320135e1,
        1.10850673364517895e1,
    ];
    pub const L_BUS_V: [f64; 21] = [
        3.10622135687520711e1,
        3.23204821437181096e1,
        3.29589445128980216e1,
        3.37453488144036839e1,
        3.16836914977970174e1,
        3.11221917511444524e1,
        3.05500384138141925e1,
        3.20686389308471078e1,
        3.32874181048480082e1,
        3.37799420293026458e1,
        3.38809318875316876e1,
        3.39011923949416882e1,
        3.39053781399933669e1,
        3.22071128181851591e1,
        2.09508302877355881e1,
        2.59200000000000017e1,
        2.59200000000000017e1,
        2.76933795896720554e1,
        2.91019954547441380e1,
        3.04409565607549837e1,
        3.10614349214478338e1,
    ];
    pub const L_ARRAY_P_W: [f64; 21] = [
        5.03405724578103445e2,
        5.23771655182541622e2,
        5.34076486666649544e2,
        5.46756224962142596e2,
        0.00000000000000000e0,
        0.00000000000000000e0,
        0.00000000000000000e0,
        4.88160540214385719e2,
        5.25208663388941773e2,
        5.41903086271406437e2,
        5.47052212072989164e2,
        5.48641726395445630e2,
        5.49127411711954778e2,
        0.00000000000000000e0,
        0.00000000000000000e0,
        0.00000000000000000e0,
        0.00000000000000000e0,
        4.27178538286705191e2,
        4.62206116013674659e2,
        4.89668982749762733e2,
        5.01154802295786453e2,
    ];
    pub const L_SOLAR_INCIDENT_W: [f64; 21] = [
        5.44450950825328164e3,
        5.44440658440252446e3,
        5.44413940945688682e3,
        5.44381594294591196e3,
        0.00000000000000000e0,
        0.00000000000000000e0,
        0.00000000000000000e0,
        5.44390639567985727e3,
        5.44422711116880600e3,
        5.44445609978842003e3,
        5.44450082621195361e3,
        5.44434321393290065e3,
        5.44404695966245072e3,
        0.00000000000000000e0,
        0.00000000000000000e0,
        0.00000000000000000e0,
        0.00000000000000000e0,
        5.44400004074133449e3,
        5.44430707566494584e3,
        5.44449007200389315e3,
        5.44450896173776619e3,
    ];
    pub const L_LOAD_P_W: [f64; 21] = [
        1.50000000000000000e2,
        1.50000000000000000e2,
        3.00000000000000000e2,
        1.50000000000000000e2,
        1.50000000000000000e2,
        1.50000000000000000e2,
        1.50000000000000000e2,
        1.50000000000000000e2,
        1.50000000000000000e2,
        1.50000000000000000e2,
        1.50000000000000000e2,
        1.50000000000000000e2,
        1.50000000000000000e2,
        1.50000000000000000e2,
        1.55000000000000000e3,
        0.00000000000000000e0,
        0.00000000000000000e0,
        1.50000000000000000e2,
        1.50000000000000000e2,
        1.50000000000000000e2,
        1.50000000000000000e2,
    ];
    pub const L_SHUNT_P_W: [f64; 21] = [
        0.00000000000000000e0,
        0.00000000000000000e0,
        8.81115313449984114e1,
        3.12916165948486082e2,
        0.00000000000000000e0,
        0.00000000000000000e0,
        0.00000000000000000e0,
        0.00000000000000000e0,
        1.05689972431283991e2,
        3.32621009836155849e2,
        3.80962832707022187e2,
        3.90610491689877392e2,
        3.92557341110542950e2,
        0.00000000000000000e0,
        0.00000000000000000e0,
        0.00000000000000000e0,
        0.00000000000000000e0,
        0.00000000000000000e0,
        0.00000000000000000e0,
        0.00000000000000000e0,
        0.00000000000000000e0,
    ];
    pub const L_SHADOW_FRACTION: [f64; 21] = [
        1.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
        0.00000000000000000e0,
        0.00000000000000000e0,
        0.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
        0.00000000000000000e0,
        0.00000000000000000e0,
        0.00000000000000000e0,
        0.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
    ];
    pub const L_INCIDENCE: [f64; 21] = [
        1.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
        1.00000000000000000e0,
    ];

    /// RUN L: every LoadShedEvent epoch, et seconds.
    pub const L_SHED_EVENT_START_ET_S: [f64; 1] = [
        8.55000000000000000e3,
    ];
    pub const L_SHED_EVENT_END_ET_S: [f64; 1] = [
        9.81000000000000000e3,
    ];

    /// RUN L: analysis::power metrics.
    pub const L_MIN_SOC: f64 = 1.99999999999999956e-1;
    pub const L_MIN_SOC_EPOCH_ET_S: f64 = 8.55000000000000000e3;
    pub const L_ECLIPSE_COUNT: usize = 2;
    pub const L_WORST_ECLIPSE_DURATION_S: f64 = 2.10000000000000000e3;
    pub const L_WORST_ECLIPSE_DEPTH: f64 = 1.00000000000000000e0;
    pub const L_BATTERY_THROUGHPUT_FEC: f64 = 1.04734130995206676e0;

    /// RUN L: per-source energy-share fractions in channel declaration
    /// order (`base`, `modes`, `payload:cam`).
    pub const L_ENERGY_SHARE_FRACTIONS: [f64; 3] = [
        6.53631284916201039e-1,
        3.32960893854748585e-1,
        1.34078212290502791e-2,
    ];
}

// ---------------------------------------------------------------------------
// (1) RUN E: pinned channels and metrics
// ---------------------------------------------------------------------------

#[test]
fn golden_energy_tier_pinned_channels_and_metrics() {
    let telemetry = simulate(run_e_request()).telemetry;
    assert_eq!(telemetry.times_s.len(), N, "sample count");

    // Pinned stride-20 subsample. Tolerances (FROZEN, mirroring the P8
    // artifact tolerances): epochs/times 1e-9 s absolute, soc and
    // fractions 1e-12 absolute, powers 1e-9 absolute.
    assert_pinned(&telemetry.times_s, &golden::E_TIMES_S, 1e-9, "E times_s");
    assert_pinned(&telemetry.soc, &golden::E_SOC, 1e-12, "E soc");
    assert_pinned(
        &telemetry.array_p_w,
        &golden::E_ARRAY_P_W,
        1e-9,
        "E array_p_w",
    );
    assert_pinned(&telemetry.load_p_w, &golden::E_LOAD_P_W, 1e-9, "E load_p_w");
    assert_pinned(
        &telemetry.shadow_fraction,
        &golden::E_SHADOW_FRACTION,
        1e-12,
        "E shadow_fraction",
    );

    // The optional electrical group and the P9 degradation group are
    // ABSENT on the energy tier (empty-Vec-means-absent convention).
    assert!(telemetry.battery_v.is_empty(), "E battery_v absent");
    assert!(telemetry.battery_i_a.is_empty(), "E battery_i_a absent");
    assert!(telemetry.bus_v.is_empty(), "E bus_v absent");
    assert!(telemetry.shunt_p_w.is_empty(), "E shunt_p_w absent");
    assert!(
        telemetry.array_degradation_factor.is_empty(),
        "E array_degradation_factor absent"
    );
    assert!(
        telemetry.battery_capacity_factor.is_empty(),
        "E battery_capacity_factor absent"
    );
    assert!(telemetry.battery_fec.is_empty(), "E battery_fec absent");

    // The energy tier never sheds (flags exact).
    assert_eq!(telemetry.shed.len(), N, "E shed length");
    assert!(
        telemetry.shed.iter().all(|&flag| !flag),
        "E shed must be all false"
    );
    assert!(telemetry.shed_events.is_empty(), "E shed_events empty");

    // analysis::power metrics pinned on the telemetry. soc 1e-12,
    // epochs 1e-9 s, durations 1e-9 s, fractions 1e-12, counts exact.
    let min = min_soc(&telemetry).expect("E min_soc");
    assert_close(min.soc, golden::E_MIN_SOC, 1e-12, "E min_soc.soc (1e-12)");
    assert_close(
        min.epoch_et_s,
        golden::E_MIN_SOC_EPOCH_ET_S,
        1e-9,
        "E min_soc.epoch_et_s (1e-9 s)",
    );
    // soc_floor = 1 - depth_of_discharge_limit = 1 - 0.8 (the frozen SoC
    // convention; BatterySpec::soc_floor is the single home).
    let soc_floor = 1.0 - 0.8;
    let margin = dod_margin(&telemetry, soc_floor).expect("E dod_margin");
    assert_close(margin, golden::E_DOD_MARGIN, 1e-12, "E dod_margin (1e-12)");
    let eclipse = worst_eclipse(&telemetry)
        .expect("E worst_eclipse")
        .expect("E span has eclipses");
    assert_eq!(
        eclipse.count,
        golden::E_ECLIPSE_COUNT,
        "E eclipse count exact"
    );
    assert_close(
        eclipse.worst_duration_s,
        golden::E_WORST_ECLIPSE_DURATION_S,
        1e-9,
        "E worst eclipse duration (1e-9 s)",
    );
    assert_close(
        eclipse.worst_depth,
        golden::E_WORST_ECLIPSE_DEPTH,
        1e-12,
        "E worst eclipse depth (1e-12)",
    );
    let fec = battery_throughput_fec(&telemetry).expect("E battery_throughput_fec");
    assert_close(
        fec,
        golden::E_BATTERY_THROUGHPUT_FEC,
        1e-12,
        "E battery throughput FEC (1e-12)",
    );
}

// ---------------------------------------------------------------------------
// (2) RUN L: pinned channels, shed events, load composition, metrics
// ---------------------------------------------------------------------------

/// The RUN L composed-request load total at grid time `t` (W): base
/// 150 plus the half-open mode/payload windows of [`run_l_loads`].
fn run_l_request_total_w(t: f64) -> f64 {
    let mut total = 150.0;
    if (1200.0..1800.0).contains(&t) {
        total += 90.0;
    }
    if (8100.0..8700.0).contains(&t) {
        total += BURST_LOAD_W;
    }
    if (900.0..1500.0).contains(&t) {
        total += 60.0;
    }
    total
}

#[test]
fn golden_electrical_tier_pinned_channels_events_and_metrics() {
    let telemetry = simulate(run_l_request()).telemetry;
    assert_eq!(telemetry.times_s.len(), N, "sample count");

    // Pinned stride-20 subsample. Tolerances (FROZEN): epochs/times
    // 1e-9 s absolute, soc and fractions 1e-12 absolute,
    // powers/volts/amps 1e-9 absolute.
    assert_pinned(&telemetry.times_s, &golden::L_TIMES_S, 1e-9, "L times_s");
    assert_pinned(&telemetry.soc, &golden::L_SOC, 1e-12, "L soc");
    assert_pinned(
        &telemetry.battery_v,
        &golden::L_BATTERY_V,
        1e-9,
        "L battery_v",
    );
    assert_pinned(
        &telemetry.battery_i_a,
        &golden::L_BATTERY_I_A,
        1e-9,
        "L battery_i_a",
    );
    assert_pinned(&telemetry.bus_v, &golden::L_BUS_V, 1e-9, "L bus_v");
    assert_pinned(
        &telemetry.array_p_w,
        &golden::L_ARRAY_P_W,
        1e-9,
        "L array_p_w",
    );
    assert_pinned(
        &telemetry.solar_incident_w,
        &golden::L_SOLAR_INCIDENT_W,
        1e-9,
        "L solar_incident_w",
    );
    assert_pinned(&telemetry.load_p_w, &golden::L_LOAD_P_W, 1e-9, "L load_p_w");
    assert_pinned(
        &telemetry.shunt_p_w,
        &golden::L_SHUNT_P_W,
        1e-9,
        "L shunt_p_w",
    );
    assert_pinned(
        &telemetry.shadow_fraction,
        &golden::L_SHADOW_FRACTION,
        1e-12,
        "L shadow_fraction",
    );
    assert_pinned(
        &telemetry.incidence,
        &golden::L_INCIDENCE,
        1e-12,
        "L incidence",
    );

    // Shed events: NON-EMPTY (the burst window must trip the DoD floor
    // — non-vacuity), count exact, every epoch pinned at 1e-9 s.
    assert!(
        !telemetry.shed_events.is_empty(),
        "L shed_events must be non-empty: the burst window is sized to trip the floor"
    );
    assert_eq!(
        telemetry.shed_events.len(),
        golden::L_SHED_EVENT_START_ET_S.len(),
        "L shed event count exact"
    );
    for (k, event) in telemetry.shed_events.iter().enumerate() {
        assert_close(
            event.start_et_s,
            golden::L_SHED_EVENT_START_ET_S[k],
            1e-9,
            &format!("L shed_events[{k}].start_et_s (1e-9 s)"),
        );
        assert_close(
            event.end_et_s,
            golden::L_SHED_EVENT_END_ET_S[k],
            1e-9,
            &format!("L shed_events[{k}].end_et_s (1e-9 s)"),
        );
    }

    // Per-channel load composition (FROZEN channel names) against the
    // composed request at EVERY sample, 1e-12 relative. The telemetry
    // load_p_w is the SERVED load (exactly 0.0 on shed steps), so it is
    // compared against the channel sum only on non-shed steps.
    let names: Vec<&str> = telemetry
        .load_channels
        .iter()
        .map(|channel| channel.name.as_str())
        .collect();
    assert_eq!(names, vec!["base", "modes", "payload:cam"], "channel names");
    for i in 0..N {
        let t = telemetry.times_s[i];
        let channel_sum: f64 = telemetry
            .load_channels
            .iter()
            .map(|channel| channel.power_w[i])
            .sum();
        let request_total = run_l_request_total_w(t);
        assert!(
            (channel_sum - request_total).abs() <= 1e-12 * request_total.abs().max(1.0),
            "L channel sum {channel_sum} at sample {i} (t = {t}) must equal the composed \
             request total {request_total} within 1e-12 relative"
        );
        if telemetry.shed[i] {
            assert_eq!(
                telemetry.load_p_w[i], 0.0,
                "L served load must be exactly 0.0 on shed sample {i}"
            );
        } else {
            assert!(
                (telemetry.load_p_w[i] - channel_sum).abs() <= 1e-12 * channel_sum.abs().max(1.0),
                "L served load {} at non-shed sample {i} must equal the channel sum \
                 {channel_sum} within 1e-12 relative",
                telemetry.load_p_w[i]
            );
        }
    }

    // analysis::power metrics pinned on the telemetry.
    let min = min_soc(&telemetry).expect("L min_soc");
    assert_close(min.soc, golden::L_MIN_SOC, 1e-12, "L min_soc.soc (1e-12)");
    assert_close(
        min.epoch_et_s,
        golden::L_MIN_SOC_EPOCH_ET_S,
        1e-9,
        "L min_soc.epoch_et_s (1e-9 s)",
    );
    let eclipse = worst_eclipse(&telemetry)
        .expect("L worst_eclipse")
        .expect("L span has eclipses");
    assert_eq!(
        eclipse.count,
        golden::L_ECLIPSE_COUNT,
        "L eclipse count exact"
    );
    assert_close(
        eclipse.worst_duration_s,
        golden::L_WORST_ECLIPSE_DURATION_S,
        1e-9,
        "L worst eclipse duration (1e-9 s)",
    );
    assert_close(
        eclipse.worst_depth,
        golden::L_WORST_ECLIPSE_DEPTH,
        1e-12,
        "L worst eclipse depth (1e-12)",
    );
    // Three shares (base, modes, payload:cam) summing to 1.0 within
    // 1e-12; each fraction pinned at 1e-12.
    let shares = per_source_energy_shares(&telemetry).expect("L per_source_energy_shares");
    assert_eq!(shares.len(), 3, "L energy share count exact");
    let mut fraction_sum = 0.0f64;
    for (k, share) in shares.iter().enumerate() {
        assert_eq!(share.name, names[k], "L energy share name order");
        assert_close(
            share.fraction,
            golden::L_ENERGY_SHARE_FRACTIONS[k],
            1e-12,
            &format!("L energy share fraction '{}' (1e-12)", share.name),
        );
        fraction_sum += share.fraction;
    }
    assert!(
        (fraction_sum - 1.0).abs() <= 1e-12,
        "L energy share fractions must sum to 1.0 within 1e-12, got {fraction_sum}"
    );
    let fec = battery_throughput_fec(&telemetry).expect("L battery_throughput_fec");
    assert_close(
        fec,
        golden::L_BATTERY_THROUGHPUT_FEC,
        1e-12,
        "L battery throughput FEC (1e-12)",
    );
}

// ---------------------------------------------------------------------------
// (3) Eclipse crossings vs closed form
// ---------------------------------------------------------------------------

/// Collapse the RUN E binary shadow channel into maximal dark runs:
/// `(first dark index, first re-lit index)` per run.
fn dark_runs(shadow_fraction: &[f64]) -> Vec<(usize, usize)> {
    let mut runs = Vec::new();
    let mut i = 0usize;
    while i < shadow_fraction.len() {
        if shadow_fraction[i] < 1.0 {
            let first = i;
            while i < shadow_fraction.len() && shadow_fraction[i] < 1.0 {
                i += 1;
            }
            runs.push((first, i)); // i is the first re-lit index (or n).
        } else {
            i += 1;
        }
    }
    runs
}

#[test]
fn golden_eclipse_crossings_match_closed_form() {
    let telemetry = simulate(run_e_request()).telemetry;

    // Closed-form cylindrical crossings: with the sun on +x the shadow
    // condition is orbit angle theta in (pi - alpha, pi + alpha) with
    // alpha = asin(R_EARTH / R_ORBIT); R_EARTH is the REGISTRY earth
    // radius (never hardcoded). First-orbit entry (pi - alpha) / w,
    // exit (pi + alpha) / w; the second orbit adds one period.
    let bodies = BodyRegistry::default_solar_system();
    let earth_radius_km = bodies.get("earth").expect("earth in registry").radius_km;
    let alpha = (earth_radius_km / R_ORBIT_KM).asin();
    let w = orbit_rate_rad_s();
    let period_s = orbit_period_s();
    let t_in_first = (std::f64::consts::PI - alpha) / w;
    let t_out_first = (std::f64::consts::PI + alpha) / w;

    let runs = dark_runs(&telemetry.shadow_fraction);
    assert_eq!(runs.len(), 2, "exactly two eclipse passes over the span");
    for (orbit, &(first_dark, first_lit)) in runs.iter().enumerate() {
        let t_in = t_in_first + orbit as f64 * period_s;
        let t_out = t_out_first + orbit as f64 * period_s;
        let dark_time = telemetry.times_s[first_dark];
        assert!(
            (dark_time - t_in).abs() <= STEP_S,
            "orbit {orbit}: first dark sample at {dark_time} s must land within one grid \
             step ({STEP_S} s) of the closed-form entry {t_in} s"
        );
        assert!(
            first_lit < N,
            "orbit {orbit}: the eclipse must end within the sampled span"
        );
        let lit_time = telemetry.times_s[first_lit];
        assert!(
            (lit_time - t_out).abs() <= STEP_S,
            "orbit {orbit}: first re-lit sample at {lit_time} s must land within one grid \
             step ({STEP_S} s) of the closed-form exit {t_out} s"
        );
    }

    // Non-vacuity: at least 2 lit and 2 dark samples per orbit.
    for orbit in 0..2 {
        let orbit_start = orbit as f64 * period_s;
        let orbit_end = orbit_start + period_s;
        let mut lit = 0usize;
        let mut dark = 0usize;
        for i in 0..N {
            let t = telemetry.times_s[i];
            if t >= orbit_start && t < orbit_end {
                if telemetry.shadow_fraction[i] < 1.0 {
                    dark += 1;
                } else {
                    lit += 1;
                }
            }
        }
        assert!(
            lit >= 2 && dark >= 2,
            "orbit {orbit}: need at least 2 lit and 2 dark samples, got {lit} lit / \
             {dark} dark"
        );
    }
}

// ---------------------------------------------------------------------------
// (4) Bit-identical replay (determinism by construction)
// ---------------------------------------------------------------------------

/// Assert two telemetry structs replay BIT-IDENTICALLY: every f64
/// channel (including load channels) via `to_bits` (tolerance 0), every
/// shed flag, and every shed-event epoch.
fn assert_bit_identical_replay(a: &PowerTelemetry, b: &PowerTelemetry, label: &str) {
    let bits = |v: &[f64]| v.iter().map(|x| x.to_bits()).collect::<Vec<_>>();
    assert_eq!(bits(&a.times_s), bits(&b.times_s), "{label} times_s");
    assert_eq!(bits(&a.soc), bits(&b.soc), "{label} soc");
    assert_eq!(bits(&a.battery_v), bits(&b.battery_v), "{label} battery_v");
    assert_eq!(
        bits(&a.battery_i_a),
        bits(&b.battery_i_a),
        "{label} battery_i_a"
    );
    assert_eq!(bits(&a.bus_v), bits(&b.bus_v), "{label} bus_v");
    assert_eq!(bits(&a.shunt_p_w), bits(&b.shunt_p_w), "{label} shunt_p_w");
    assert_eq!(bits(&a.array_p_w), bits(&b.array_p_w), "{label} array_p_w");
    assert_eq!(
        bits(&a.solar_incident_w),
        bits(&b.solar_incident_w),
        "{label} solar_incident_w"
    );
    assert_eq!(bits(&a.load_p_w), bits(&b.load_p_w), "{label} load_p_w");
    assert_eq!(
        bits(&a.shadow_fraction),
        bits(&b.shadow_fraction),
        "{label} shadow_fraction"
    );
    assert_eq!(bits(&a.incidence), bits(&b.incidence), "{label} incidence");
    assert_eq!(
        bits(&a.array_degradation_factor),
        bits(&b.array_degradation_factor),
        "{label} array_degradation_factor"
    );
    assert_eq!(
        bits(&a.battery_capacity_factor),
        bits(&b.battery_capacity_factor),
        "{label} battery_capacity_factor"
    );
    assert_eq!(
        bits(&a.battery_fec),
        bits(&b.battery_fec),
        "{label} battery_fec"
    );
    assert_eq!(a.shed, b.shed, "{label} shed flags");
    assert_eq!(
        a.shed_events.len(),
        b.shed_events.len(),
        "{label} shed event count"
    );
    for (k, (ea, eb)) in a.shed_events.iter().zip(&b.shed_events).enumerate() {
        assert_eq!(
            ea.start_et_s.to_bits(),
            eb.start_et_s.to_bits(),
            "{label} shed_events[{k}].start_et_s"
        );
        assert_eq!(
            ea.end_et_s.to_bits(),
            eb.end_et_s.to_bits(),
            "{label} shed_events[{k}].end_et_s"
        );
    }
    assert_eq!(
        a.load_channels.len(),
        b.load_channels.len(),
        "{label} load channel count"
    );
    for (ca, cb) in a.load_channels.iter().zip(&b.load_channels) {
        assert_eq!(ca.name, cb.name, "{label} load channel name");
        assert_eq!(
            bits(&ca.power_w),
            bits(&cb.power_w),
            "{label} load channel '{}'",
            ca.name
        );
    }
}

#[test]
fn golden_two_runs_bit_identical_replay() {
    // The no-RNG determinism invariant: two in-process runs of each
    // fixture replay bit-identically (`to_bits` equality, tolerance 0).
    let e_first = simulate(run_e_request()).telemetry;
    let e_second = simulate(run_e_request()).telemetry;
    assert_bit_identical_replay(&e_first, &e_second, "RUN E");

    let l_first = simulate(run_l_request()).telemetry;
    let l_second = simulate(run_l_request()).telemetry;
    assert_bit_identical_replay(&l_first, &l_second, "RUN L");
}

// ---------------------------------------------------------------------------
// Regeneration (ignored): prints the `mod golden` block
// ---------------------------------------------------------------------------

/// Format one f64 as a `{:.17e}` literal (17 fractional digits — more
/// than round-trip precision).
fn fmt_f64(value: f64) -> String {
    format!("{value:.17e}")
}

/// Format a pinned series as a `[f64; N]` literal body.
fn fmt_array(values: &[f64]) -> String {
    let entries: Vec<String> = values.iter().map(|&v| fmt_f64(v)).collect();
    format!("[\n        {},\n    ]", entries.join(",\n        "))
}

/// Regeneration helper (see the file-header recipe): runs both fixtures
/// once and prints a replacement `mod golden` block with `{:.17e}`
/// values.
#[test]
#[ignore = "regeneration helper: run with --ignored --nocapture and paste the printed module"]
fn regen_print_golden_constants() {
    let e = simulate(run_e_request()).telemetry;
    let l = simulate(run_l_request()).telemetry;

    let e_min = min_soc(&e).expect("E min_soc");
    let e_margin = dod_margin(&e, 1.0 - 0.8).expect("E dod_margin");
    let e_eclipse = worst_eclipse(&e)
        .expect("E worst_eclipse")
        .expect("E span has eclipses");
    let e_fec = battery_throughput_fec(&e).expect("E fec");
    let l_min = min_soc(&l).expect("L min_soc");
    let l_eclipse = worst_eclipse(&l)
        .expect("L worst_eclipse")
        .expect("L span has eclipses");
    let l_fec = battery_throughput_fec(&l).expect("L fec");
    let l_shares = per_source_energy_shares(&l).expect("L shares");
    let l_fractions: Vec<f64> = l_shares.iter().map(|share| share.fraction).collect();
    let shed_starts: Vec<f64> = l.shed_events.iter().map(|event| event.start_et_s).collect();
    let shed_ends: Vec<f64> = l.shed_events.iter().map(|event| event.end_et_s).collect();
    let shed_count = l.shed_events.len();
    assert!(
        shed_count > 0,
        "regen: RUN L must shed at least once (enlarge BURST_LOAD_W)"
    );

    println!("#[rustfmt::skip]");
    println!("mod golden {{");
    println!("    //! Produced by `regen_print_golden_constants` (see the file header");
    println!("    //! for the recipe). Do not edit by hand.");
    println!();
    println!("    /// RUN E (EnergyBalance tier): pinned stride-20 channels.");
    for (name, channel) in [
        ("E_TIMES_S", &e.times_s),
        ("E_SOC", &e.soc),
        ("E_ARRAY_P_W", &e.array_p_w),
        ("E_LOAD_P_W", &e.load_p_w),
        ("E_SHADOW_FRACTION", &e.shadow_fraction),
    ] {
        println!(
            "    pub const {name}: [f64; {PINNED_COUNT}] = {};",
            fmt_array(&pin(channel))
        );
    }
    println!();
    println!("    /// RUN E: analysis::power metrics.");
    println!("    pub const E_MIN_SOC: f64 = {};", fmt_f64(e_min.soc));
    println!(
        "    pub const E_MIN_SOC_EPOCH_ET_S: f64 = {};",
        fmt_f64(e_min.epoch_et_s)
    );
    println!("    pub const E_DOD_MARGIN: f64 = {};", fmt_f64(e_margin));
    println!(
        "    pub const E_ECLIPSE_COUNT: usize = {};",
        e_eclipse.count
    );
    println!(
        "    pub const E_WORST_ECLIPSE_DURATION_S: f64 = {};",
        fmt_f64(e_eclipse.worst_duration_s)
    );
    println!(
        "    pub const E_WORST_ECLIPSE_DEPTH: f64 = {};",
        fmt_f64(e_eclipse.worst_depth)
    );
    println!(
        "    pub const E_BATTERY_THROUGHPUT_FEC: f64 = {};",
        fmt_f64(e_fec)
    );
    println!();
    println!("    /// RUN L (Electrical tier): pinned stride-20 channels.");
    for (name, channel) in [
        ("L_TIMES_S", &l.times_s),
        ("L_SOC", &l.soc),
        ("L_BATTERY_V", &l.battery_v),
        ("L_BATTERY_I_A", &l.battery_i_a),
        ("L_BUS_V", &l.bus_v),
        ("L_ARRAY_P_W", &l.array_p_w),
        ("L_SOLAR_INCIDENT_W", &l.solar_incident_w),
        ("L_LOAD_P_W", &l.load_p_w),
        ("L_SHUNT_P_W", &l.shunt_p_w),
        ("L_SHADOW_FRACTION", &l.shadow_fraction),
        ("L_INCIDENCE", &l.incidence),
    ] {
        println!(
            "    pub const {name}: [f64; {PINNED_COUNT}] = {};",
            fmt_array(&pin(channel))
        );
    }
    println!();
    println!("    /// RUN L: every LoadShedEvent epoch, et seconds.");
    println!(
        "    pub const L_SHED_EVENT_START_ET_S: [f64; {shed_count}] = {};",
        fmt_array(&shed_starts)
    );
    println!(
        "    pub const L_SHED_EVENT_END_ET_S: [f64; {shed_count}] = {};",
        fmt_array(&shed_ends)
    );
    println!();
    println!("    /// RUN L: analysis::power metrics.");
    println!("    pub const L_MIN_SOC: f64 = {};", fmt_f64(l_min.soc));
    println!(
        "    pub const L_MIN_SOC_EPOCH_ET_S: f64 = {};",
        fmt_f64(l_min.epoch_et_s)
    );
    println!(
        "    pub const L_ECLIPSE_COUNT: usize = {};",
        l_eclipse.count
    );
    println!(
        "    pub const L_WORST_ECLIPSE_DURATION_S: f64 = {};",
        fmt_f64(l_eclipse.worst_duration_s)
    );
    println!(
        "    pub const L_WORST_ECLIPSE_DEPTH: f64 = {};",
        fmt_f64(l_eclipse.worst_depth)
    );
    println!(
        "    pub const L_BATTERY_THROUGHPUT_FEC: f64 = {};",
        fmt_f64(l_fec)
    );
    println!();
    println!("    /// RUN L: per-source energy-share fractions in channel declaration");
    println!("    /// order (`base`, `modes`, `payload:cam`).");
    println!(
        "    pub const L_ENERGY_SHARE_FRACTIONS: [f64; 3] = {};",
        fmt_array(&l_fractions)
    );
    println!("}}");
}
