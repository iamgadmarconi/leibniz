//! P10 cross-tier consistency test — owner p10-cross-tier.
//!
//! Runs `PowerSimulationService::simulate` on a MATCHED simple config
//! through both `PowerModelFidelity` tiers (`EnergyBalance` and
//! `Electrical`) and asserts agreement within a DOCUMENTED sanity bound
//! — NOT equality: the tiers model different physics.
//!
//! # Why the matched config collapses the physics differences
//!
//! The two tiers integrate genuinely different models — flat scalar
//! efficiencies (energy tier, the bit-frozen C7 math) versus an IV-curve
//! array, a Voc(SoC) coulomb-counted battery, and a topology-dispatched
//! EPS solve (electrical tier). The matched config is TUNED so every
//! modeled difference degenerates:
//!
//! * **Temperature drops out.** `SolarCellSpec` carries ZERO temperature
//!   coefficients and there is NO `ArrayThermalSpec`, so the electrical
//!   march holds the array at `t_ref_k` forever and the IV curve never
//!   shifts.
//! * **The array models are numerically identical by construction.**
//!   With `Isc` proportional to `G` and fixed `C1`/`C2`/`Voc`, the
//!   simplified IV model gives `P_mpp(G)` EXACTLY proportional to `G`
//!   (up to f64 rounding and the fixed-bracket golden-section search,
//!   whose probe sequence is `G`-independent). The energy tier computes
//!   `P = irradiance * area * cell_efficiency * incidence * nu`; the
//!   electrical PPT tier computes `P_mpp(g) * mppt_efficiency` with
//!   `g = irradiance * incidence * nu` (`power/eps/solve.rs` step 5).
//!   So the test DERIVES `CELL_EFF = p_mpp_ref / (AREA_M2 * 1361.0)`,
//!   where `p_mpp_ref` is the public
//!   `SolarArrayModel::from_specs(cell, circuit)` MPP evaluated at
//!   `(1361.0 W/m^2, 298.15 K)` — making the two array models agree up
//!   to rounding at every irradiance, not just the reference point.
//! * **The battery paths book the same energy.** The Voc table is FLAT
//!   at 3.6 V (Wh and coulomb bookkeeping become exactly proportional:
//!   `dWh = V_pack * dAh`), `r_int_ohm` is exactly `0.0` (legal per
//!   `BatteryCellSpec::validate` — the lossless case, so
//!   `I = P / voc` exactly and terminal voltage never sags), the
//!   coulombic efficiency 0.9 EQUALS the energy tier's
//!   `charge_efficiency` 0.9 (with a flat voc and zero r_int the
//!   electrical charge path loses exactly the coulombic fraction), and
//!   the energy tier's `discharge_efficiency` is exactly `1.0` (the
//!   electrical discharge path with `r = 0`, harness 1 is lossless;
//!   1.0 is an accepted fraction). Pack: 8s4p of a 3.6 V / 3 Ah cell,
//!   i.e. 28.8 V, 12 Ah, 345.6 Wh — the energy tier's `capacity_wh`.
//! * **Every conversion stage is unity.** `mppt_efficiency = 1.0` and
//!   `harness_efficiency = 1.0`, so `array_p_w = P_mpp(g)` exactly (one
//!   multiplication by 1.0, exact in IEEE 754) and the bus-side load
//!   equals the served load with zero harness loss.
//! * **Every conditional branch is provably inactive on BOTH tiers.**
//!   `soc_taper_start = 0.99` and the scenario keeps SoC below 0.95
//!   (asserted), so the charge taper never engages; SoC stays strictly
//!   above the 0.2 DoD floor plus a 0.05 margin (asserted), so neither
//!   the EPS shed rule nor either tier's floor clamp fires; `r = 0`
//!   makes the step-6b brownout guard unreachable
//!   (`voc^2 + 4*r*net >= 0` always); and the capacity clamp at full
//!   never engages. Both tiers therefore serve the full base load at
//!   every step and march the SAME net-power sequence through
//!   algebraically identical (though differently ordered and
//!   differently housed) state updates.
//!
//! # Why residual differences remain (the bound is a bound, not zero)
//!
//! * The tiers integrate DIFFERENT state variables: absolute battery
//!   Wh (`battery_step_wh`, `power/energy.rs`) versus coulomb-counted
//!   SoC through `voc(soc)` (`BatteryPackModel::delta_soc` inside the
//!   EPS step 9), related by the inexact-in-binary constant 345.6 Wh.
//! * They clamp at different homes: the energy tier's
//!   `battery_step_wh` assignment clamp onto `[floor_wh, capacity_wh]`
//!   versus the EPS step-9 assignment clamp onto `[soc_floor, 1.0]`
//!   (both inactive here, but the state-update expressions still round
//!   differently).
//! * The MPP is located by a fixed-iteration golden-section search
//!   (`MPP_BRACKET_TOL_V = 1e-9` V window); the power error is
//!   second-order in the voltage window (order 1e-19 W here), and the
//!   `G`-scaling of the probe comparisons can flip near-tie comparisons
//!   at the last ulp.
//! * f64 rounding-order differences: the factor chains
//!   `irr * area * cell_eff * inc * nu` versus
//!   `mpp((irr * inc) * nu)` and `(net * dt / 3600) * 0.9 / 345.6`
//!   versus `0.9 * (net / 28.8) * dt / (12 * 3600)` round in different
//!   orders and accumulate over the ~390 march steps.
//!
//! Documented bounds (the plan tolerances): geometry channels
//! (`shadow_fraction`, `incidence`, `solar_incident_w`) BIT-identical
//! (tier-independent step-6 loop, `power/simulation/service.rs`); lit
//! array power within 1e-6 RELATIVE, dark within 1e-9 W ABSOLUTE; SoC
//! within 1e-6 ABSOLUTE per sample; `load_p_w` exactly equal; no shed.
//!
//! # Shared fixture
//!
//! Circular equatorial orbit: MU = 398600.4418 km^3/s^2, radius
//! 7000 km, W = sqrt(MU / R^3) (period ~5828.5 s); sun fixed at
//! [1.495978707e8, 0, 0] km from earth via the `SunSpice` spkezr arm
//! (the `power_simulation_service_p6.rs` stub idiom);
//! `BodyRegistry::default_solar_system()`; central body `"earth"`;
//! span (0.0, 11700.0) at step 30 s (391 samples, ~2 orbits);
//! cylindrical eclipse (~36.5% of the period dark); no attitude, no
//! panels; one `LoadSource::Base` at 230.0 W — the FINAL energy-budget
//! sanity value: the fitted 20x25 array's MPP is ~350 W lit (higher
//! than the ~300 W first estimate because the fitted model's maximum
//! exceeds the datasheet `vmp * imp` point), and against a 230 W load
//! SoC drifts slowly DOWN from 0.7 (peak ~0.86 at the second eclipse
//! entry, minimum ~0.40 at the second eclipse exit), staying inside
//! (0.25, 0.95) over the two orbits — away from the taper band, the
//! capacity clamp, and the DoD floor. (The plan's original 200 W load
//! made SoC DRIFT UP through 0.95 near sample 253, violating the
//! taper-inactivity envelope, so per the spec ONLY the base load was
//! adjusted.) `initial_soc` 0.7 on both subsystems.

use std::sync::Arc;

use native_core::{
    analysis::{access::StateProvider, power::PowerTelemetry},
    environment::{
        bodies::BodyRegistry, eclipse::EclipseModel, frames::Frame, spice::{SpiceBackend, SpiceCapabilities, SpiceCapability},
    },
    mission::power::{
        ArrayCircuitSpec, BatteryCellSpec, BatteryPackSpec, BatterySpec, ElectricalPowerSpec,
        EpsSpec, EpsTopology, LoadSpec, PowerSubsystem, SolarArrayPointing, SolarArraySpec,
        SolarCellSpec,
    },
    power::{
        LoadSource, PowerSimulationRequest, PowerSimulationService, electrical::SolarArrayModel,
    },
    runtime::{context::Context, errors::LeibnizResult},
};

// ---------------------------------------------------------------------------
// Grid + orbit fixture (FROZEN per the p10-cross-tier spec)
// ---------------------------------------------------------------------------

/// Gravitational parameter of the circular fixture orbit, km^3/s^2.
const MU_KM3_S2: f64 = 398600.4418;

/// Circular orbit radius, km (period ~5828.5 s; cylindrical eclipse
/// covers ~36.5% of it against the 6378.137 km earth).
const R_ORBIT_KM: f64 = 7000.0;

/// March span, TDB et seconds past J2000 (~2 orbits).
const START_ET_S: f64 = 0.0;
const END_ET_S: f64 = 11700.0;

/// March step, seconds.
const STEP_S: f64 = 30.0;

/// Sample count over the fixture span (11700 / 30 + 1).
const N: usize = 391;

/// Fabricated fixed sun position relative to earth, J2000 km (1 au on
/// the +x axis).
const SUN_POS_KM: [f64; 3] = [1.495978707e8, 0.0, 0.0];

/// Legacy array area, m^2 (shared by both tiers; the electrical tier's
/// default single panel carries it too).
const AREA_M2: f64 = 2.0;

/// Base bus load, W — the FINAL energy-budget sanity value (see the
/// header: the ~350 W lit array against 230 W drifts SoC slowly DOWN
/// from 0.7, verified to stay inside (0.25, 0.95); the plan's original
/// 200 W drifted UP past the 0.95 taper-inactivity envelope, so per
/// the spec only this load was adjusted).
const BASE_LOAD_W: f64 = 230.0;

/// Initial state of charge on BOTH subsystems.
const INITIAL_SOC: f64 = 0.7;

/// Depth-of-discharge limit (both sides): soc_floor = 1 - 0.8 = 0.2.
const DOD_LIMIT: f64 = 0.8;

/// Margin above the 0.2 SoC floor that the scenario must respect so
/// the shed rule / floor clamps are provably inactive on both tiers.
const FLOOR_MARGIN: f64 = 0.05;

/// SoC ceiling the scenario must respect so the 0.99 charge-taper
/// branch (and the capacity clamp at full) are provably inactive.
const TAPER_HEADROOM_SOC: f64 = 0.95;

// The documented cross-tier bounds (plan tolerances).

/// Lit-sample array-power agreement, RELATIVE to the energy tier.
const LIT_ARRAY_REL_TOL: f64 = 1e-6;

/// Dark-sample array power, ABSOLUTE W (both tiers hard-zero eclipse).
const DARK_ARRAY_ABS_TOL_W: f64 = 1e-9;

/// Per-sample SoC agreement, ABSOLUTE (the documented cross-tier bound).
const SOC_ABS_TOL: f64 = 1e-6;

// ---------------------------------------------------------------------------
// SpiceBackend stub (the p6 SunSpice idiom: fabricated fixed sun state)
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
// Circular-orbit StateProvider (coded against the trait)
// ---------------------------------------------------------------------------

/// Circular equatorial J2000 orbit of radius [`R_ORBIT_KM`] starting at
/// the subsolar point (+x, toward the fixed sun) at et 0.
struct CircularProvider {
    bounds: (f64, f64),
}

impl StateProvider for CircularProvider {
    fn frame(&self) -> Frame {
        Frame::body_j2000("earth")
    }

    fn state_at(&self, epoch_et: f64, _ctx: &Context<'_>) -> LeibnizResult<[f64; 6]> {
        let w = (MU_KM3_S2 / (R_ORBIT_KM * R_ORBIT_KM * R_ORBIT_KM)).sqrt();
        let theta = w * epoch_et;
        let (sin_theta, cos_theta) = theta.sin_cos();
        Ok([
            R_ORBIT_KM * cos_theta,
            R_ORBIT_KM * sin_theta,
            0.0,
            -R_ORBIT_KM * w * sin_theta,
            R_ORBIT_KM * w * cos_theta,
            0.0,
        ])
    }
    fn time_bounds(&self) -> (f64, f64) {
        self.bounds
    }
}

// ---------------------------------------------------------------------------
// The MATCHED config (FROZEN tuning — see the header for the rationale)
// ---------------------------------------------------------------------------

/// Matched solar cell: ZERO temperature coefficients (and no thermal
/// spec anywhere) so the array always evaluates at `t_ref_k` and
/// temperature drops out of the cross-tier comparison.
fn matched_cell_spec() -> SolarCellSpec {
    SolarCellSpec::new(3.0, 0.52, 2.4, 0.25, 1361.0, 298.15, 0.0, 0.0).expect("cell spec")
}

/// Matched array circuit: 20 series cells x 25 parallel strings
/// (~300 W at the 1361 W/m^2 reference).
fn matched_circuit_spec() -> ArrayCircuitSpec {
    ArrayCircuitSpec::new(20, 25).expect("circuit spec")
}

/// The array-matching derivation (see the header): the electrical PPT
/// tier delivers `P_mpp(g) * 1.0` with `g = irradiance * incidence *
/// nu`, and with `Isc` proportional to `G` at fixed `C1`/`C2`/`Voc`
/// the model's `P_mpp(G)` is EXACTLY proportional to `G` — so the
/// energy tier's flat efficiency is derived from the PUBLIC
/// `SolarArrayModel::from_specs` MPP at the reference point:
/// `CELL_EFF = p_mpp_ref / (AREA_M2 * 1361.0)`, making
/// `irradiance * AREA_M2 * CELL_EFF` and `P_mpp(irradiance)`
/// numerically identical up to rounding BY CONSTRUCTION at every
/// irradiance.
fn derived_cell_efficiency() -> f64 {
    let array = SolarArrayModel::from_specs(&matched_cell_spec(), &matched_circuit_spec())
        .expect("array model");
    let p_mpp_ref_w = array.mpp(1361.0, 298.15).p_w;
    assert!(
        p_mpp_ref_w > 0.0,
        "fixture array must produce reference power, got {p_mpp_ref_w}"
    );
    p_mpp_ref_w / (AREA_M2 * 1361.0)
}

/// Matched electrical spec: flat 3.6 V voc, zero internal resistance
/// (the legal lossless case), coulombic efficiency 0.9, 8s4p pack
/// (28.8 V, 12 Ah = 345.6 Wh), PPT at unit mppt/harness efficiency,
/// taper start 0.99 (provably never reached), NO thermal spec.
fn matched_electrical_spec() -> ElectricalPowerSpec {
    ElectricalPowerSpec::new(
        matched_cell_spec(),
        matched_circuit_spec(),
        None,
        BatteryCellSpec::new(vec![(0.0, 3.6), (1.0, 3.6)], 0.0, 3.0, Some(0.9))
            .expect("battery cell spec"),
        BatteryPackSpec::new(8, 4).expect("battery pack spec"),
        EpsSpec::new(
            EpsTopology::PeakPowerTracking {
                mppt_efficiency: 1.0,
            },
            1.0,
            0.99,
        )
        .expect("eps spec"),
    )
    .expect("electrical spec")
}

/// EnergyBalance-tier subsystem: capacity 345.6 Wh (the 8s4p pack
/// energy at the flat 3.6 V), DoD 0.8, charge_efficiency 0.9 (EQUALS
/// the coulombic efficiency), discharge_efficiency exactly 1.0 (the
/// r = 0 / unit-harness electrical discharge path is lossless);
/// initial SoC 0.7.
fn energy_subsystem() -> PowerSubsystem {
    PowerSubsystem::new(
        SolarArraySpec::new(
            AREA_M2,
            derived_cell_efficiency(),
            SolarArrayPointing::SunTracking,
        )
        .expect("solar array spec"),
        BatterySpec::new(345.6, DOD_LIMIT, 0.9, 1.0).expect("battery spec"),
        LoadSpec::new(BASE_LOAD_W, Vec::new()).expect("load spec"),
    )
    .expect("power subsystem")
    .with_initial_soc(INITIAL_SOC)
    .expect("with_initial_soc")
}

/// Electrical-tier subsystem: the SAME legacy specs (same
/// `SolarArraySpec`, same `BatterySpec`, same loads, same initial SoC)
/// with the matched electrical spec attached (`with_electrical` also
/// selects `PowerModelFidelity::Electrical`).
fn electrical_subsystem() -> PowerSubsystem {
    energy_subsystem()
        .with_electrical(matched_electrical_spec())
        .expect("with_electrical")
}

// ---------------------------------------------------------------------------
// Simulation helpers
// ---------------------------------------------------------------------------

/// The shared request: circular provider, earth-central, cylindrical
/// eclipse, no attitude / no panels (both tiers on the analytic
/// sun-tracking path), one explicit base load.
fn request(power: PowerSubsystem) -> PowerSimulationRequest {
    PowerSimulationRequest {
        state_provider: Arc::new(CircularProvider {
            bounds: (0.0, 1.0e6),
        }),
        central_body: "earth".to_string(),
        time_span: (START_ET_S, END_ET_S),
        step_s: STEP_S,
        power: Some(power),
        spacecraft: None,
        attitude: None,
        panels: None,
        eclipse_model: EclipseModel::Cylindrical,
        loads: Some(vec![LoadSource::Base {
            load_w: BASE_LOAD_W,
        }]),
    }
}

/// Run the service against the default registry + sun stub.
fn simulate(request: PowerSimulationRequest) -> PowerTelemetry {
    let spice = SunSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = Context::new(&spice, &bodies);
    PowerSimulationService::simulate(request, ctx)
        .expect("power simulation run")
        .telemetry
}

/// Both tier runs over the matched config: (energy, electrical).
fn run_both_tiers() -> (PowerTelemetry, PowerTelemetry) {
    let energy = simulate(request(energy_subsystem()));
    let electrical = simulate(request(electrical_subsystem()));
    assert_eq!(energy.times_s.len(), N, "energy run sample count");
    assert_eq!(electrical.times_s.len(), N, "electrical run sample count");
    (energy, electrical)
}

// ---------------------------------------------------------------------------
// 1. Shared geometry is tier-independent (bit-identical)
// ---------------------------------------------------------------------------

/// The step-6 geometry loop of `power/simulation/service.rs` is
/// tier-independent: `shadow_fraction`, `incidence`, and
/// `solar_incident_w` must be BIT-identical (to_bits tolerance 0)
/// between the two runs.
#[test]
fn cross_tier_shared_geometry_channels_bit_identical() {
    let (energy, electrical) = run_both_tiers();
    for i in 0..N {
        assert_eq!(
            energy.shadow_fraction[i].to_bits(),
            electrical.shadow_fraction[i].to_bits(),
            "shadow_fraction[{i}] must be bit-identical across tiers: \
             {} vs {}",
            energy.shadow_fraction[i],
            electrical.shadow_fraction[i]
        );
        assert_eq!(
            energy.incidence[i].to_bits(),
            electrical.incidence[i].to_bits(),
            "incidence[{i}] must be bit-identical across tiers: {} vs {}",
            energy.incidence[i],
            electrical.incidence[i]
        );
        assert_eq!(
            energy.solar_incident_w[i].to_bits(),
            electrical.solar_incident_w[i].to_bits(),
            "solar_incident_w[{i}] must be bit-identical across tiers: \
             {} vs {}",
            energy.solar_incident_w[i],
            electrical.solar_incident_w[i]
        );
    }
}

// ---------------------------------------------------------------------------
// 2. Lit array power within the documented bound
// ---------------------------------------------------------------------------

/// On every LIT sample (cylindrical shadow_fraction exactly 1.0) the
/// two array-power channels agree within 1e-6 RELATIVE to the energy
/// tier; on every dark sample both are at most 1e-9 W ABSOLUTE.
///
/// Residual sources on the lit side (why the bound is not zero): the
/// fixed-iteration golden-section MPP localization (1e-9 V bracket
/// window — second-order in power, so its direct contribution is
/// negligible, but `G`-scaled probe comparisons can flip at the last
/// ulp) and f64 rounding-order differences between the energy tier's
/// `irr * area * cell_eff * inc * nu` factor chain and the electrical
/// tier's `P_mpp((irr * inc) * nu)` evaluation. Dark samples are
/// hard-zero on BOTH paths (the frozen never-NaN max guard against the
/// exactly-0.0 cylindrical shadow fraction), hence the tight absolute
/// bound.
#[test]
fn cross_tier_matched_config_lit_array_power_within_documented_bound() {
    let (energy, electrical) = run_both_tiers();
    for i in 0..N {
        let array_energy = energy.array_p_w[i];
        let array_elec = electrical.array_p_w[i];
        if energy.shadow_fraction[i] == 1.0 {
            assert!(
                array_energy > 0.0,
                "lit sample {i} must carry positive energy-tier array power, \
                 got {array_energy}"
            );
            let rel = (array_elec - array_energy).abs() / array_energy;
            assert!(
                rel <= LIT_ARRAY_REL_TOL,
                "lit array_p_w[{i}]: electrical {array_elec} vs energy \
                 {array_energy} differ by {rel} relative, above the \
                 documented {LIT_ARRAY_REL_TOL} cross-tier bound"
            );
        } else {
            assert_eq!(
                energy.shadow_fraction[i], 0.0,
                "cylindrical shadow_fraction[{i}] must be binary"
            );
            assert!(
                array_energy.abs() <= DARK_ARRAY_ABS_TOL_W,
                "dark energy-tier array_p_w[{i}] = {array_energy} must be \
                 at most {DARK_ARRAY_ABS_TOL_W} W"
            );
            assert!(
                array_elec.abs() <= DARK_ARRAY_ABS_TOL_W,
                "dark electrical-tier array_p_w[{i}] = {array_elec} must be \
                 at most {DARK_ARRAY_ABS_TOL_W} W"
            );
        }
    }
}

// ---------------------------------------------------------------------------
// 3. SoC within the documented bound; loads served identically
// ---------------------------------------------------------------------------

/// Per-sample SoC agreement within 1e-6 ABSOLUTE — the documented
/// cross-tier bound, NOT equality.
///
/// Why it is a BOUND: the tiers integrate different state variables
/// (absolute battery Wh through `battery_step_wh` vs coulomb-counted
/// SoC through `voc(soc)` in the EPS step), clamp at different homes
/// (the `battery_step_wh` assignment clamp onto `[floor_wh,
/// capacity_wh]` vs the EPS step-9 clamp onto `[soc_floor, 1.0]`), the
/// MPP is located by a fixed-iteration golden-section search, and f64
/// rounding-order differences accumulate over the ~390 march steps.
///
/// Why it is this TIGHT: the matched config collapses every modeled
/// physics difference — flat voc + zero r_int + unit harness + unit
/// mppt + inactive taper (SoC provably below 0.95 < 0.99) + coulombic
/// efficiency equal to charge_efficiency + discharge_efficiency 1.0 +
/// MPP exactly proportional to G — so only rounding-order residue is
/// left.
///
/// Also locks the load story: `load_p_w` identical between tiers at
/// every sample (EXACT f64 equality — the energy tier always serves and
/// the electrical run must never shed), shed all-false with no shed
/// events, and SoC strictly above the 0.2 floor plus the 0.05 margin
/// (so no floor clamp / shed branch ever fires) and strictly below
/// 0.95 (so the 0.99 taper branch is provably inactive) on both runs.
#[test]
fn cross_tier_matched_config_soc_within_documented_bound() {
    let (energy, electrical) = run_both_tiers();
    let soc_floor = 1.0 - DOD_LIMIT;
    for i in 0..N {
        let diff = (electrical.soc[i] - energy.soc[i]).abs();
        assert!(
            diff <= SOC_ABS_TOL,
            "soc[{i}]: electrical {} vs energy {} differ by {diff}, above \
             the documented {SOC_ABS_TOL} absolute cross-tier bound (a \
             BOUND, not equality: the tiers integrate different state \
             variables — Wh vs coulomb-counted SoC — clamp at different \
             homes, locate the MPP by a fixed-iteration search, and \
             accumulate rounding over ~390 steps; the matched config \
             collapses every MODELED physics difference, which is why the \
             bound is this tight)",
            electrical.soc[i],
            energy.soc[i]
        );
        // Exact f64 equality expected: the energy tier always serves
        // and the matched electrical run never sheds.
        assert_eq!(
            electrical.load_p_w[i], energy.load_p_w[i],
            "load_p_w[{i}] must be exactly equal across tiers"
        );
        assert_eq!(
            electrical.load_p_w[i], BASE_LOAD_W,
            "load_p_w[{i}] must be the full base load"
        );
        assert!(!electrical.shed[i], "electrical run must never shed ({i})");
        assert!(!energy.shed[i], "energy run must never shed ({i})");
        // Branch-inactivity envelope on BOTH runs: strictly above the
        // floor + margin (no shed / floor clamp) and strictly below
        // the taper headroom (the 0.99 taper branch never engages).
        for (tier, soc) in [("energy", energy.soc[i]), ("electrical", electrical.soc[i])] {
            assert!(
                soc > soc_floor + FLOOR_MARGIN,
                "{tier} soc[{i}] = {soc} must stay strictly above the \
                 {soc_floor} floor plus the {FLOOR_MARGIN} margin"
            );
            assert!(
                soc < TAPER_HEADROOM_SOC,
                "{tier} soc[{i}] = {soc} must stay strictly below \
                 {TAPER_HEADROOM_SOC} so the 0.99 charge-taper branch is \
                 provably inactive"
            );
        }
    }
    assert!(
        electrical.shed_events.is_empty(),
        "electrical run must produce no shed events, got {:?}",
        electrical.shed_events
    );
    assert!(
        energy.shed_events.is_empty(),
        "energy run must produce no shed events, got {:?}",
        energy.shed_events
    );
}

// ---------------------------------------------------------------------------
// 4. The two tier code paths genuinely ran, and the scenario exercises
//    both charge and discharge
// ---------------------------------------------------------------------------

/// Non-vacuity gates: the energy run's electrical channels are EMPTY
/// (the empty-Vec-means-absent convention) while the electrical run's
/// are all length n — proving the two tier code paths actually ran —
/// and the scenario carries at least 2 lit and 2 dark samples plus at
/// least one strictly-charging and one strictly-discharging step in
/// BOTH runs.
#[test]
fn cross_tier_paths_genuinely_differ_and_non_vacuous() {
    let (energy, electrical) = run_both_tiers();

    // Energy tier: the optional electrical group is absent.
    assert!(energy.battery_v.is_empty(), "energy battery_v must be empty");
    assert!(
        energy.battery_i_a.is_empty(),
        "energy battery_i_a must be empty"
    );
    assert!(energy.bus_v.is_empty(), "energy bus_v must be empty");
    assert!(
        energy.shunt_p_w.is_empty(),
        "energy shunt_p_w must be empty"
    );

    // Electrical tier: all four channels populated at full length.
    assert_eq!(electrical.battery_v.len(), N, "electrical battery_v");
    assert_eq!(electrical.battery_i_a.len(), N, "electrical battery_i_a");
    assert_eq!(electrical.bus_v.len(), N, "electrical bus_v");
    assert_eq!(electrical.shunt_p_w.len(), N, "electrical shunt_p_w");

    // The eclipse cycle is genuinely exercised.
    let lit = energy
        .shadow_fraction
        .iter()
        .filter(|&&nu| nu == 1.0)
        .count();
    let dark = energy
        .shadow_fraction
        .iter()
        .filter(|&&nu| nu == 0.0)
        .count();
    assert_eq!(
        lit + dark,
        N,
        "cylindrical shadow fractions must be binary"
    );
    assert!(lit >= 2, "need at least 2 lit samples, got {lit}");
    assert!(dark >= 2, "need at least 2 dark samples, got {dark}");

    // Both runs charge somewhere and discharge somewhere.
    for (tier, soc) in [("energy", &energy.soc), ("electrical", &electrical.soc)] {
        let charging = soc.windows(2).any(|pair| pair[1] > pair[0]);
        let discharging = soc.windows(2).any(|pair| pair[1] < pair[0]);
        assert!(
            charging,
            "{tier} run must contain at least one strictly-charging step"
        );
        assert!(
            discharging,
            "{tier} run must contain at least one strictly-discharging step"
        );
    }
}
