//! P7 per-step transmit power model tests (`power/simulation/transmit.rs`).
//!
//! Test names are frozen for the P7 VALIDATION_MATRIX rows — do not
//! rename. Fully deterministic: no RNG, no SPICE, no Context.
//!
//! FROZEN conventions under test:
//! - Units: power W, battery energy Wh, voltage V; time TDB `et`
//!   seconds past J2000.
//! - SoC in `[0, 1]` over FULL capacity; `battery_wh = soc *
//!   capacity_wh`; floor via `BatterySpec::floor_wh()` /
//!   `BatterySpec::soc_floor()` (single homes).
//! - Sign: battery current positive = CHARGING; discharge as negative
//!   charge.
//! - Gate decisions evaluated at step START (ZOH); fully
//!   deterministic — bit-identical replay (to_bits tolerance 0).
//! - EnergyBalance tier is the EXACT existing C7 math, bit-frozen
//!   forever; the Electrical tier wraps the frozen P2 EPS solve with
//!   the frozen P7 gate rule (strictly-above-floor AND projected
//!   end-of-step at-least the floor AND no candidate shed/brownout).

use native_core::{
    analysis::LeibnizError,
    mission::power::{
        ArrayCircuitSpec, ArrayThermalSpec, BatteryCellSpec, BatteryPackSpec, BatterySpec,
        ElectricalPowerSpec, EpsSpec, EpsTopology, LoadSpec, PowerSubsystem, SolarArrayPointing,
        SolarArraySpec, SolarCellSpec,
    },
    power::{
        ElectricalModel, EnergyBalanceModel, PowerFlowInput, TransmitPowerModel,
        TransmitPowerSample, battery_step_wh,
        electrical::{BatteryPackModel, FlatPlateThermalModel, SolarArrayModel},
        eps::EpsModel,
        simulation::{ElectricalMarchInput, electrical_march},
        transmit_gate_allows,
    },
};

// ---------------------------------------------------------------------------
// Shared helpers
// ---------------------------------------------------------------------------

/// Drive a model over its full grid: one step per index in
/// `0..sample_count - 1` with the per-step `requested` flag, then the
/// terminal sample. Returns the per-step gate flags and the full
/// `sample_count`-long sample sequence (step samples plus the final
/// sample).
fn drive(
    model: &mut dyn TransmitPowerModel,
    requested: &dyn Fn(usize) -> bool,
) -> (Vec<bool>, Vec<TransmitPowerSample>) {
    let n = model.sample_count();
    let mut allowed = Vec::with_capacity(n - 1);
    let mut samples = Vec::with_capacity(n);
    for i in 0..n - 1 {
        let step = model.step(i, requested(i)).expect("step should run");
        allowed.push(step.transmit_allowed);
        samples.push(step.sample);
    }
    samples.push(model.final_sample().expect("final sample should run"));
    (allowed, samples)
}

/// Energy-tier battery fixture.
fn battery(capacity_wh: f64, dod: f64, eta_c: f64, eta_d: f64) -> BatterySpec {
    BatterySpec::new(capacity_wh, dod, eta_c, eta_d).expect("battery spec should build")
}

// ---------------------------------------------------------------------------
// Energy-tier fixtures (tests 1-3, 6)
// ---------------------------------------------------------------------------

/// Test-1 grid length.
const C7_N: usize = 200;
/// Test-1 base / transmit loads, W, and step, s.
const C7_BASE_W: f64 = 50.0;
const C7_TX_W: f64 = 300.0;
const C7_STEP_S: f64 = 60.0;

/// Mixed solar series with a rectangular eclipse gap over `[60, 90)`.
fn c7_solar_series() -> Vec<f64> {
    (0..C7_N)
        .map(|i| {
            if (60..90).contains(&i) {
                0.0
            } else if i % 5 == 0 {
                137.5
            } else {
                450.25
            }
        })
        .collect()
}

/// Deterministic test-1 request pattern.
fn c7_requested(i: usize) -> bool {
    i % 3 != 1
}

/// (1) BIT-IDENTITY against the frozen C7 math: the model's per-step
/// channels replay an independent sequence of direct
/// `transmit_gate_allows` / `battery_step_wh` calls in the frozen C7
/// order (gate at step START, requested-and-allowed load composition,
/// pre-update `battery_wh`, clamped battery step) with to_bits
/// tolerance 0 on every f64 and plain equality on every bool; `soc`
/// and `bus_v` stay `None` at every sample; the final sample is the
/// frozen C7 rule (base load only, final state, no state change).
#[test]
fn p7_energy_model_replays_c7_math_bit_identically() {
    let b = battery(128.0, 0.75, 0.5, 0.5);
    let solar = c7_solar_series();
    let initial_wh = 128.0;
    let mut model = EnergyBalanceModel::new(
        PowerFlowInput {
            battery: &b,
            base_load_w: C7_BASE_W,
            transmit_load_w: C7_TX_W,
            initial_battery_wh: initial_wh,
            solar_input_w: &solar,
        },
        C7_STEP_S,
        C7_N,
    )
    .expect("energy model should build");
    assert_eq!(model.sample_count(), C7_N);

    // Independent replay of the frozen C7 order (power/energy.rs
    // single homes, called directly).
    let mut state_wh = initial_wh;
    let mut saw_allowed = false;
    let mut saw_gated = false;
    for i in 0..C7_N - 1 {
        let requested = c7_requested(i);
        let got = model.step(i, requested).expect("step should run");

        let allowed = transmit_gate_allows(&b, state_wh, solar[i], C7_BASE_W, C7_TX_W, C7_STEP_S);
        let transmitting = requested && allowed;
        let load_w = C7_BASE_W + if transmitting { C7_TX_W } else { 0.0 };
        saw_allowed |= allowed;
        saw_gated |= !allowed;

        assert_eq!(got.transmit_allowed, allowed, "gate flag at step {i}");
        assert_eq!(
            got.sample.battery_wh.to_bits(),
            state_wh.to_bits(),
            "pre-update battery_wh at step {i}"
        );
        assert_eq!(
            got.sample.load_w.to_bits(),
            load_w.to_bits(),
            "composed load at step {i}"
        );
        assert_eq!(got.sample.soc, None, "soc must be None at step {i}");
        assert_eq!(got.sample.bus_v, None, "bus_v must be None at step {i}");

        state_wh = battery_step_wh(&b, state_wh, solar[i] - load_w, C7_STEP_S);
    }
    // The fixture must exercise BOTH gate outcomes (eclipse drains the
    // battery to the floor; the lit phase recharges above it) or the
    // bit-identity is vacuous.
    assert!(saw_allowed, "fixture must produce allowed steps");
    assert!(saw_gated, "fixture must produce gated steps");

    // Frozen C7 final-sample rule: base load only, final state, no
    // state change.
    let fin = model.final_sample().expect("final sample should run");
    assert_eq!(fin.battery_wh.to_bits(), state_wh.to_bits());
    assert_eq!(fin.load_w.to_bits(), C7_BASE_W.to_bits());
    assert_eq!(fin.soc, None);
    assert_eq!(fin.bus_v, None);
}

/// Build a 2-sample energy model over one explicit step for the gate
/// truth table.
fn gate_model<'a>(
    b: &'a BatterySpec,
    initial_wh: f64,
    solar: &'a [f64],
    base_w: f64,
    tx_w: f64,
) -> EnergyBalanceModel<'a> {
    EnergyBalanceModel::new(
        PowerFlowInput {
            battery: b,
            base_load_w: base_w,
            transmit_load_w: tx_w,
            initial_battery_wh: initial_wh,
            solar_input_w: solar,
        },
        60.0,
        2,
    )
    .expect("gate model should build")
}

/// (2) FROZEN gate truth table at the boundaries, mirroring the
/// `p0_energy_math_reachable_at_new_home` part-(a) oracle values:
/// capacity 100 Wh, DoD 0.5, unit efficiencies — floor exactly 50 Wh
/// (dyadic). State exactly AT the floor gates OFF even with huge solar
/// (STRICT condition 1); a projected end-of-step landing EXACTLY on
/// the floor stays ON (AT-LEAST condition 2); a projected breach gates
/// OFF.
#[test]
fn p7_energy_model_gate_truth_table_boundaries() {
    let b = battery(100.0, 0.5, 1.0, 1.0);
    assert_eq!(b.floor_wh(), 50.0);

    // At exactly the floor: OFF even with abundant solar (strict).
    let huge_solar = [1.0e6, 1.0e6];
    let mut at_floor = gate_model(&b, 50.0, &huge_solar, 0.0, 0.0);
    let step = at_floor.step(0, true).expect("step should run");
    assert!(
        !step.transmit_allowed,
        "state exactly at the floor must gate OFF (strict rule 1)"
    );

    // Projected end-of-step EXACTLY on the floor: ON (at-least rule 2).
    // delta = -120 W * 60 s / 3600 = -2 Wh; 52 - 2 = 50 == floor.
    let dark = [0.0, 0.0];
    let mut on_floor = gate_model(&b, 52.0, &dark, 0.0, 120.0);
    let step = on_floor.step(0, true).expect("step should run");
    assert!(
        step.transmit_allowed,
        "projected exactly on the floor must stay ON (at-least rule 2)"
    );

    // Projected below the floor: OFF.
    // delta = -240 W * 60 s / 3600 = -4 Wh; 52 - 4 = 48 < 50.
    let mut breach = gate_model(&b, 52.0, &dark, 0.0, 240.0);
    let step = breach.step(0, true).expect("step should run");
    assert!(
        !step.transmit_allowed,
        "projected below the floor must gate OFF"
    );
}

/// (3) Loud construction validation: every rule rejects with a message
/// naming the field; the five checks moved from the pre-P7
/// `DataFlowSim::run` keep their frozen `data-flow power` message
/// strings verbatim, the two new P7 checks carry the
/// `transmit power model` prefix.
#[test]
fn p7_energy_model_validation_rejections() {
    let b = battery(100.0, 0.5, 1.0, 1.0);
    let solar = [10.0, 20.0, 30.0, 40.0];

    let build = |initial_wh: f64,
                 base_w: f64,
                 tx_w: f64,
                 solar: &[f64],
                 step_s: f64,
                 sample_count: usize| {
        EnergyBalanceModel::new(
            PowerFlowInput {
                battery: &b,
                base_load_w: base_w,
                transmit_load_w: tx_w,
                initial_battery_wh: initial_wh,
                solar_input_w: solar,
            },
            step_s,
            sample_count,
        )
        .map(|_| ())
    };
    let assert_rejects = |result: Result<(), LeibnizError>, substring: &str, what: &str| {
        let err = result.expect_err(&format!("{what} must be rejected"));
        assert!(
            matches!(err, LeibnizError::Validation(_)),
            "{what}: expected a validation error, got {err:?}"
        );
        let message = err.to_string();
        assert!(
            message.contains(substring),
            "{what}: message must contain `{substring}`, got: {message}"
        );
    };

    // The five moved checks: frozen `data-flow power` strings.
    assert_rejects(
        build(49.0, 0.0, 0.0, &solar, 60.0, 4),
        "data-flow power initial_battery_wh must be finite and within",
        "initial below the floor",
    );
    assert_rejects(
        build(100.5, 0.0, 0.0, &solar, 60.0, 4),
        "data-flow power initial_battery_wh must be finite and within",
        "initial above capacity",
    );
    assert_rejects(
        build(80.0, -1.0, 0.0, &solar, 60.0, 4),
        "data-flow power base_load_w must be finite and >= 0",
        "negative base load",
    );
    assert_rejects(
        build(80.0, 0.0, -1.0, &solar, 60.0, 4),
        "data-flow power transmit_load_w must be finite and >= 0",
        "negative transmit load",
    );
    assert_rejects(
        build(80.0, 0.0, 0.0, &solar[..3], 60.0, 4),
        "data-flow power solar_input_w length (3) must equal drain_rate_bps length (4)",
        "solar length mismatch",
    );
    let bad_solar = [10.0, 20.0, f64::NAN, 40.0];
    assert_rejects(
        build(80.0, 0.0, 0.0, &bad_solar, 60.0, 4),
        "data-flow power solar_input_w[2] must be finite and >= 0",
        "non-finite solar entry (message names the index)",
    );

    // The two new P7 checks: `transmit power model` prefix.
    assert_rejects(
        build(80.0, 0.0, 0.0, &solar, 0.0, 4),
        "transmit power model step_s must be finite and strictly positive",
        "zero step_s",
    );
    assert_rejects(
        build(80.0, 0.0, 0.0, &solar, 60.0, 0),
        "transmit power model sample_count must be at least 1",
        "zero sample_count",
    );
}

// ---------------------------------------------------------------------------
// Electrical-tier fixtures (tests 4-6)
// ---------------------------------------------------------------------------

/// Electrical-tier march grid (tests 4 and 6).
const EL_N: usize = 40;
const EL_STEP_S: f64 = 60.0;
const EL_BASE_W: f64 = 200.0;
const EL_TX_W: f64 = 100.0;
/// Mission-battery full capacity, Wh (the frozen-convention-2
/// `battery_wh = soc * capacity_wh` scale).
const EL_CAPACITY_WH: f64 = 200.0;

/// Idealized PPT electrical spec (the P6 service-test fixture idiom):
/// mppt/harness efficiency exactly 1.0, flat 3.6 V voc, zero internal
/// resistance, optional flat-plate thermal model.
fn electrical_spec(thermal: Option<ArrayThermalSpec>) -> ElectricalPowerSpec {
    ElectricalPowerSpec::new(
        SolarCellSpec::new(2.7, 0.52, 2.4, 0.5, 1361.0, 298.15, 0.0, 0.0).expect("cell spec"),
        ArrayCircuitSpec::new(20, 10).expect("circuit spec"),
        thermal,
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

/// Electrical-tier subsystem (200 Wh battery, DoD 0.8, 200 W base
/// load); `with_electrical` selects the Electrical fidelity.
fn electrical_subsystem(thermal: Option<ArrayThermalSpec>) -> PowerSubsystem {
    PowerSubsystem::new(
        SolarArraySpec::new(2.0, 0.3, SolarArrayPointing::SunTracking).expect("solar array spec"),
        BatterySpec::new(EL_CAPACITY_WH, 0.8, 0.95, 0.9).expect("battery spec"),
        LoadSpec::new(EL_BASE_W, Vec::new()).expect("load spec"),
    )
    .expect("power subsystem")
    .with_electrical(electrical_spec(thermal))
    .expect("with_electrical")
}

/// The test-4/6 effective-irradiance series: full sun, an eclipse gap
/// over `[12, 24)`, and periodic partial-illumination samples.
fn el_g_series() -> Vec<f64> {
    (0..EL_N)
        .map(|i| {
            if (12..24).contains(&i) {
                0.0
            } else if i % 7 == 0 {
                512.0
            } else {
                1361.0
            }
        })
        .collect()
}

/// Lower the subsystem's electrical spec through the SAME P3 single
/// homes the model (and the P6 service) uses, for the standalone
/// `electrical_march` oracle.
struct MarchModels {
    array: SolarArrayModel,
    battery: BatteryPackModel,
    eps: EpsModel,
    thermal: Option<FlatPlateThermalModel>,
    t_ref_k: f64,
}

fn march_models(subsystem: &PowerSubsystem) -> MarchModels {
    let electrical = subsystem.electrical().expect("electrical spec present");
    MarchModels {
        array: SolarArrayModel::from_specs(electrical.solar_cell(), electrical.array_circuit())
            .expect("array model"),
        battery: BatteryPackModel::from_spec(electrical.battery_cell(), electrical.battery_pack())
            .expect("battery pack model"),
        eps: EpsModel::from_spec(electrical.eps(), subsystem.battery()).expect("eps model"),
        thermal: electrical
            .array_thermal()
            .map(|spec| FlatPlateThermalModel::from_spec(spec).expect("thermal model")),
        t_ref_k: electrical.solar_cell().t_ref_k(),
    }
}

/// (4) BIT-IDENTITY against the standalone P6 `electrical_march`:
///
/// (a) `requested = false` at every step (both WITHOUT and WITH a
/// thermal spec — the two temperature-series arms of the march step
/// (1)): the model's `soc` and `bus_v` sequences equal an
/// `electrical_march` run on the same irradiance series with a
/// constant base load, to_bits tolerance 0.
///
/// (b) `requested = true` at every step with the gate never tripping
/// (the battery stays far above the floor): equals an
/// `electrical_march` fed a load series of base + transmit at every
/// sample except the LAST one at base only (the P6 final-sample
/// convention); `battery_wh` equals `soc * capacity_wh` bit-exactly
/// at every sample (frozen convention 2).
#[test]
fn p7_electrical_model_matches_electrical_march_bit_identically() {
    let g = el_g_series();

    // (a) Requested false: committed solve is the base-only step —
    // exactly the march at constant base load. Covers both
    // temperature arms (thermal None holds t_ref; thermal Some runs
    // the equilibrium seed + exponential ZOH update).
    for thermal_spec in [
        None,
        Some(ArrayThermalSpec::new(0.9, 1.7, 3.0, 8000.0).expect("thermal spec")),
    ] {
        let subsystem = electrical_subsystem(thermal_spec);
        let models = march_models(&subsystem);
        let base_series = vec![EL_BASE_W; EL_N];
        let march = electrical_march(ElectricalMarchInput {
            array: &models.array,
            battery: &models.battery,
            eps: &models.eps,
            thermal: models.thermal.as_ref(),
            t_ref_k: models.t_ref_k,
            g_effective_w_m2: &g,
            load_w: &base_series,
            initial_soc: subsystem.initial_soc(),
            step_s: EL_STEP_S,
            degradation: None,
        })
        .expect("march should run");

        let mut model = ElectricalModel::new(&subsystem, EL_TX_W, g.clone(), EL_STEP_S)
            .expect("electrical model should build");
        assert_eq!(model.sample_count(), EL_N);
        let (_, samples) = drive(&mut model, &|_| false);
        for (i, sample) in samples.iter().enumerate() {
            let soc = sample.soc.expect("electrical soc channel present");
            let bus_v = sample.bus_v.expect("electrical bus_v channel present");
            assert_eq!(
                soc.to_bits(),
                march.soc[i].to_bits(),
                "requested-false soc at sample {i}"
            );
            assert_eq!(
                bus_v.to_bits(),
                march.bus_v[i].to_bits(),
                "requested-false bus_v at sample {i}"
            );
            let expected_load = EL_BASE_W;
            assert_eq!(
                sample.load_w.to_bits(),
                expected_load.to_bits(),
                "requested-false load at sample {i}"
            );
        }
    }

    // (b) Requested true, gate never trips (battery far above the
    // floor over this short span): the march load series is base +
    // transmit everywhere except the final base-only sample.
    let subsystem = electrical_subsystem(None);
    let models = march_models(&subsystem);
    let mut tx_series = vec![EL_BASE_W + EL_TX_W; EL_N];
    tx_series[EL_N - 1] = EL_BASE_W;
    let march = electrical_march(ElectricalMarchInput {
        array: &models.array,
        battery: &models.battery,
        eps: &models.eps,
        thermal: None,
        t_ref_k: models.t_ref_k,
        g_effective_w_m2: &g,
        load_w: &tx_series,
        initial_soc: subsystem.initial_soc(),
        step_s: EL_STEP_S,
        degradation: None,
    })
    .expect("march should run");

    let mut model = ElectricalModel::new(&subsystem, EL_TX_W, g.clone(), EL_STEP_S)
        .expect("electrical model should build");
    let (allowed, samples) = drive(&mut model, &|_| true);
    assert!(
        allowed.iter().all(|&flag| flag),
        "the oversized battery must keep the gate open at every step"
    );
    for (i, sample) in samples.iter().enumerate() {
        let soc = sample.soc.expect("electrical soc channel present");
        let bus_v = sample.bus_v.expect("electrical bus_v channel present");
        assert_eq!(
            soc.to_bits(),
            march.soc[i].to_bits(),
            "requested-true soc at sample {i}"
        );
        assert_eq!(
            bus_v.to_bits(),
            march.bus_v[i].to_bits(),
            "requested-true bus_v at sample {i}"
        );
        // Frozen convention 2: battery_wh = soc * capacity_wh,
        // bit-exact at every sample.
        assert_eq!(
            sample.battery_wh.to_bits(),
            (soc * EL_CAPACITY_WH).to_bits(),
            "battery_wh = soc * capacity_wh at sample {i}"
        );
        let expected_load = if i < EL_N - 1 {
            EL_BASE_W + EL_TX_W
        } else {
            EL_BASE_W
        };
        assert_eq!(
            sample.load_w.to_bits(),
            expected_load.to_bits(),
            "requested-true load at sample {i}"
        );
    }
}

/// Fully dyadic electrical closed-form fixture: flat voc curve (both
/// table endpoints `v0_v`), pack internal resistance `r_cell_ohm`
/// (1s1p pack), PPT topology with mppt/harness efficiency exactly 1.0,
/// zero irradiance.
fn closed_form_subsystem(
    capacity_wh: f64,
    dod: f64,
    base_load_w: f64,
    v0_v: f64,
    r_cell_ohm: f64,
    capacity_ah: f64,
) -> PowerSubsystem {
    PowerSubsystem::new(
        SolarArraySpec::new(2.0, 0.3, SolarArrayPointing::SunTracking).expect("solar array spec"),
        BatterySpec::new(capacity_wh, dod, 1.0, 1.0).expect("battery spec"),
        LoadSpec::new(base_load_w, Vec::new()).expect("load spec"),
    )
    .expect("power subsystem")
    .with_electrical(
        ElectricalPowerSpec::new(
            SolarCellSpec::new(2.7, 0.52, 2.4, 0.5, 1361.0, 298.15, 0.0, 0.0).expect("cell spec"),
            ArrayCircuitSpec::new(1, 1).expect("circuit spec"),
            None,
            BatteryCellSpec::new(
                vec![(0.0, v0_v), (1.0, v0_v)],
                r_cell_ohm,
                capacity_ah,
                None,
            )
            .expect("battery cell"),
            BatteryPackSpec::new(1, 1).expect("battery pack"),
            EpsSpec::new(
                EpsTopology::PeakPowerTracking {
                    mppt_efficiency: 1.0,
                },
                1.0,
                0.9,
            )
            .expect("eps spec"),
        )
        .expect("electrical spec"),
    )
    .expect("with_electrical")
}

/// (5) Closed-form gate epochs for the frozen P7 electrical gate rule
/// (`s0` strictly above the floor AND `candidate.soc_next` at-least
/// the floor AND no candidate shed/brownout), on fully dyadic
/// fixtures so every SoC value is exact (to_bits tolerance 0):
///
/// PHASE A (floor walk, r_int 0 — the P2 quadratic degenerates to
/// `i = P / voc`, exactly): flat 4 V voc, 2 Ah pack, zero irradiance,
/// loads base 4 W + transmit 4 W, dt 450 s. Per transmitting step
/// `delta_soc = -(8 / 4) * 450 / (2 * 3600) = -0.125` exactly. With
/// `initial_soc = 1.0` and `soc_floor = 0.5` the gate flips OFF at
/// exactly `k = floor((initial_soc - soc_floor) / 0.125) = 4`: step 3
/// projects EXACTLY onto the floor and stays ON (the at-least rule);
/// step 4 starts exactly AT the floor and is OFF (the strict rule).
/// At the floor the committed base-only solve sheds (the P2
/// at-or-below-floor rule), so the SoC HOLDS at the floor bit-exactly
/// — the electrical analogue of the C7 clamp-at-floor artifact; the
/// `load_w` channel drops to the base load (requested-load
/// semantics).
///
/// PHASE B (brownout OFF-above-floor, then the base-only drain): flat
/// 6 V voc with pack resistance 0.625 ohm, 1 Ah, zero irradiance. The
/// with-transmit demand (16 W) exceeds the pack's maximum deliverable
/// power `voc^2 / (4 r) = 14.4 W` — the P2 step-(6b) brownout — so
/// `candidate.shed` gates the transmit OFF from step 0 (the flip at
/// k = 0) while the SoC is still far above the floor. With requested
/// true throughout, the committed base-only solve (9.5 W: discriminant
/// `36 - 23.75 = 12.25`, `sqrt = 3.5`, `i = -19 / 9.5 = -2 A` — all
/// exact) drains the SoC at the exact base-only rate
/// `delta_soc = -2 * 225 / 3600 = -0.125` per step until the floor
/// (0.25), where it holds (shed).
#[test]
fn p7_electrical_model_gate_epochs_closed_form() {
    // ------------------------------------------------------------------
    // PHASE A: dyadic floor walk, flip index at the closed form.
    // ------------------------------------------------------------------
    let capacity_wh = 128.0;
    let subsystem = closed_form_subsystem(capacity_wh, 0.5, 4.0, 4.0, 0.0, 2.0);
    let soc_floor = 0.5_f64;
    let transmit_delta = 0.125_f64;
    let n = 12;
    let mut model = ElectricalModel::new(&subsystem, 4.0, vec![0.0; n], 450.0)
        .expect("phase-A model should build");
    let (allowed, samples) = drive(&mut model, &|_| true);

    // The closed-form flip index.
    let k = ((1.0 - soc_floor) / transmit_delta).floor() as usize;
    assert_eq!(k, 4);
    for (i, &flag) in allowed.iter().enumerate() {
        assert_eq!(
            flag,
            i < k,
            "phase A: the gate must flip OFF at exactly step {k} (step {i})"
        );
    }
    for (i, sample) in samples.iter().enumerate() {
        // Exact dyadic SoC walk: transmit-rate ramp to the floor at
        // step k, then the bit-exact hold at the floor.
        let expected_soc = if i <= k {
            1.0 - transmit_delta * i as f64
        } else {
            soc_floor
        };
        let soc = sample.soc.expect("phase-A soc channel present");
        assert_eq!(
            soc.to_bits(),
            expected_soc.to_bits(),
            "phase A: soc at sample {i}"
        );
        assert_eq!(
            sample.battery_wh.to_bits(),
            (expected_soc * capacity_wh).to_bits(),
            "phase A: battery_wh = soc * capacity_wh at sample {i}"
        );
        // Requested-load semantics: base + transmit while
        // transmitting, base after the flip (and at the final sample).
        let expected_load: f64 = if i < k { 8.0 } else { 4.0 };
        assert_eq!(
            sample.load_w.to_bits(),
            expected_load.to_bits(),
            "phase A: load_w at sample {i}"
        );
        // Flat 4 V voc with r = 0: the PPT bus is pinned at 4 V.
        let bus_v = sample.bus_v.expect("phase-A bus_v channel present");
        assert_eq!(bus_v.to_bits(), 4.0_f64.to_bits(), "phase A: bus_v at {i}");
    }

    // ------------------------------------------------------------------
    // PHASE B: brownout flips the gate OFF above the floor (k = 0);
    // soc then decreases at the exact base-only rate.
    // ------------------------------------------------------------------
    let capacity_wh = 64.0;
    let subsystem = closed_form_subsystem(capacity_wh, 0.75, 9.5, 6.0, 0.625, 1.0);
    let soc_floor = 0.25;
    let base_delta = 0.125;
    let n = 10;
    let mut model = ElectricalModel::new(&subsystem, 6.5, vec![0.0; n], 225.0)
        .expect("phase-B model should build");
    let (allowed, samples) = drive(&mut model, &|_| true);

    // The with-transmit candidate brownout-sheds at EVERY step, so the
    // gate is OFF from step 0 — while the SoC is still strictly above
    // the floor (the electrical-only OFF path the energy tier cannot
    // produce).
    assert!(
        allowed.iter().all(|&flag| !flag),
        "phase B: the brownout must gate every step OFF"
    );
    // Steps until the floor: (1.0 - 0.25) / 0.125 = 6.
    let floor_step = 6;
    for (i, sample) in samples.iter().enumerate() {
        let expected_soc = if i <= floor_step {
            1.0 - base_delta * i as f64
        } else {
            soc_floor
        };
        let soc = sample.soc.expect("phase-B soc channel present");
        assert_eq!(
            soc.to_bits(),
            expected_soc.to_bits(),
            "phase B: soc must decrease at the exact base-only rate (sample {i})"
        );
        assert_eq!(
            sample.battery_wh.to_bits(),
            (expected_soc * capacity_wh).to_bits(),
            "phase B: battery_wh at sample {i}"
        );
        // Requested-load semantics: never transmitting, base only.
        assert_eq!(
            sample.load_w.to_bits(),
            9.5_f64.to_bits(),
            "phase B: load_w at sample {i}"
        );
        // Above the floor the base-only solve serves the load at
        // i = -2 A: bus_v = 6 + 0.625 * (-2) = 4.75 exactly. At the
        // floor the solve sheds (i = 0): bus_v relaxes to voc = 6.
        let expected_bus_v: f64 = if i < floor_step { 4.75 } else { 6.0 };
        let bus_v = sample.bus_v.expect("phase-B bus_v channel present");
        assert_eq!(
            bus_v.to_bits(),
            expected_bus_v.to_bits(),
            "phase B: bus_v at sample {i}"
        );
    }
}

/// (5b) The projected-end-of-step conjunct of the frozen P7 gate rule
/// must evaluate the UNCLAMPED coulomb-count projection `s0 +
/// battery.delta_soc(candidate.battery_i_a, step_s)` — NEVER the P2
/// solve's `candidate.soc_next`, which is assignment-clamped onto
/// `[soc_floor, 1.0]` and therefore can never sit below the floor (a
/// gate reading it would transmit straight through a projected floor
/// breach and fabricate the clamped-away energy).
///
/// Dyadic fixture whose transmit walk does NOT land exactly on the
/// floor (unlike the phase-A walk of test 5): flat 4 V voc, r_int 0
/// (the P2 quadratic degenerates to `i = P / voc` exactly), 2 Ah pack,
/// base 4 W + transmit 6 W, dt 450 s, zero irradiance, `soc_floor` =
/// 0.5. Per transmitting step `delta_soc = -(10 / 4) * 450 / (2 *
/// 3600) = -0.15625` exactly; per base-only step `-0.0625` exactly.
/// SoC walk 1.0 -> 0.84375 -> 0.6875 -> 0.53125: step 3 starts
/// STRICTLY above the floor but its unclamped with-transmit projection
/// is `0.53125 - 0.15625 = 0.375 < 0.5` — the frozen
/// projected-end-of-step rule gates it OFF (the clamped
/// `candidate.soc_next` would read exactly 0.5 and wrongly stay ON).
/// The committed base-only step then walks `0.53125 - 0.0625 =
/// 0.46875`, lifted to the floor by the P2 assignment clamp (the
/// documented clamp-at-floor artifact), and every later step is OFF by
/// the strict rule. All values dyadic — `to_bits` tolerance 0.
#[test]
fn p7_electrical_gate_denies_projected_floor_breach() {
    let capacity_wh = 8.0;
    let subsystem = closed_form_subsystem(capacity_wh, 0.5, 4.0, 4.0, 0.0, 2.0);
    let n = 8;
    let mut model = ElectricalModel::new(&subsystem, 6.0, vec![0.0; n], 450.0)
        .expect("projected-breach model should build");
    let (allowed, samples) = drive(&mut model, &|_| true);

    // Steps 0-2 project onto 0.84375 / 0.6875 / 0.53125 (all at least
    // the floor): ON. Step 3 projects onto 0.375 (BELOW the floor):
    // OFF while still strictly above the floor at step start. Steps
    // 4+ start exactly at the floor: OFF by the strict rule.
    let expected_allowed = [true, true, true, false, false, false, false];
    assert_eq!(
        allowed, expected_allowed,
        "the gate must deny the step whose UNCLAMPED projection breaches the floor"
    );

    let expected_soc: [f64; 8] = [1.0, 0.84375, 0.6875, 0.53125, 0.5, 0.5, 0.5, 0.5];
    for (i, sample) in samples.iter().enumerate() {
        let soc = sample.soc.expect("soc channel present");
        assert_eq!(
            soc.to_bits(),
            expected_soc[i].to_bits(),
            "soc at sample {i}"
        );
        assert_eq!(
            sample.battery_wh.to_bits(),
            (expected_soc[i] * capacity_wh).to_bits(),
            "battery_wh = soc * capacity_wh at sample {i}"
        );
        // Requested-load semantics: base + transmit while the gate is
        // open (steps 0-2), base only from the denied step onwards
        // (and at the final sample).
        let expected_load: f64 = if i < 3 { 10.0 } else { 4.0 };
        assert_eq!(
            sample.load_w.to_bits(),
            expected_load.to_bits(),
            "load_w at sample {i}"
        );
    }
}

/// (6) Determinism: two identical constructions of each model, driven
/// with the same request pattern, produce bit-identical gate flags and
/// samples across ALL channels (to_bits tolerance 0; no RNG anywhere).
#[test]
fn p7_transmit_models_deterministic_replay() {
    let requested = |i: usize| i % 4 != 2;

    // Energy tier.
    let b = battery(128.0, 0.75, 0.5, 0.5);
    let solar = c7_solar_series();
    let build_energy = || {
        EnergyBalanceModel::new(
            PowerFlowInput {
                battery: &b,
                base_load_w: C7_BASE_W,
                transmit_load_w: C7_TX_W,
                initial_battery_wh: 128.0,
                solar_input_w: &solar,
            },
            C7_STEP_S,
            C7_N,
        )
        .expect("energy model should build")
    };
    let (mut first, mut second) = (build_energy(), build_energy());
    let (allowed_a, samples_a) = drive(&mut first, &requested);
    let (allowed_b, samples_b) = drive(&mut second, &requested);
    assert_eq!(allowed_a, allowed_b, "energy-tier gate flags must replay");
    assert_samples_bit_identical(&samples_a, &samples_b, "energy tier");

    // Electrical tier.
    let g = el_g_series();
    let subsystem = electrical_subsystem(Some(
        ArrayThermalSpec::new(0.9, 1.7, 3.0, 8000.0).expect("thermal spec"),
    ));
    let build_electrical = || {
        ElectricalModel::new(&subsystem, EL_TX_W, g.clone(), EL_STEP_S)
            .expect("electrical model should build")
    };
    let (mut first, mut second) = (build_electrical(), build_electrical());
    let (allowed_a, samples_a) = drive(&mut first, &requested);
    let (allowed_b, samples_b) = drive(&mut second, &requested);
    assert_eq!(
        allowed_a, allowed_b,
        "electrical-tier gate flags must replay"
    );
    assert_samples_bit_identical(&samples_a, &samples_b, "electrical tier");
}

/// Bit-exact comparison across every sample channel (`to_bits`
/// tolerance 0 on the f64 channels, plain equality on the optional
/// presence).
fn assert_samples_bit_identical(a: &[TransmitPowerSample], b: &[TransmitPowerSample], what: &str) {
    assert_eq!(a.len(), b.len(), "{what}: sample counts must match");
    for (i, (sa, sb)) in a.iter().zip(b.iter()).enumerate() {
        assert_eq!(
            sa.battery_wh.to_bits(),
            sb.battery_wh.to_bits(),
            "{what}: battery_wh replay at sample {i}"
        );
        assert_eq!(
            sa.load_w.to_bits(),
            sb.load_w.to_bits(),
            "{what}: load_w replay at sample {i}"
        );
        assert_eq!(
            sa.soc.map(f64::to_bits),
            sb.soc.map(f64::to_bits),
            "{what}: soc replay at sample {i}"
        );
        assert_eq!(
            sa.bus_v.map(f64::to_bits),
            sb.bus_v.map(f64::to_bits),
            "{what}: bus_v replay at sample {i}"
        );
    }
}
