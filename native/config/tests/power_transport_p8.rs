//! P8 `simulate-power` transport tests (owner: package
//! `p8-config-transport`).
//!
//! Compiles as a separate crate: only `pub` items of leibniz-config and
//! native-core are reachable. serde_json is allowed here (serde lives
//! in native/config by the frozen layering rule).
//!
//! FROZEN cross-package interface: the operation name is
//! `simulate-power` (never resurrect the retired `simulate-comms`
//! names); all epochs absolute TDB `et` seconds; the `EnergyBalance`
//! tier output carries null electrical channels; the transport adds NO
//! arithmetic (rows are bit-identical to a direct
//! `PowerSimulationService` run, `to_bits` tolerance 0).
//!
//! SPICE mock: the comms_golden_c10.rs idiom — identity frames plus a
//! fabricated fixed sun at about 1 au on +x, so the far (-x) arc of the
//! circular equatorial LEO is eclipsed.
//!
//! GOLDEN: `golden_simulate_power_pinned_constants` pins about six
//! values of the fixed electrical-tier LEO case (abs tolerances: times
//! 1e-9 s, soc 1e-12, powers 1e-9 W, volts 1e-9 V); regenerate with
//! `cargo test -p leibniz-config --test power_transport_p8 -- \
//! --ignored regen_print_golden_constants --nocapture`.

use std::sync::Arc;

use leibniz_config::{
    Backend, OperationOutput, OutputOptions, OutputProjection,
    dto::analysis::AnalysisPropagationDto, operations::power, registry, translate,
};
use native_core::{
    analysis::power::{
        PowerTelemetry, battery_throughput_fec, dod_margin, min_soc, per_orbit_energy_balance,
        per_source_energy_shares, worst_eclipse,
    },
    environment::{
        bodies::BodyRegistry,
        eclipse::EclipseModel,
        spice::{SpiceBackend, SpiceCapabilities, SpiceCapability},
    },
    mission::power::{
        ArrayCircuitSpec, ArrayThermalSpec, BatteryCellSpec, BatteryPackSpec, BatterySpec,
        ElectricalPowerSpec, EpsSpec, EpsTopology, LoadSpec, PowerSubsystem, SolarArrayPointing,
        SolarArraySpec, SolarCellSpec,
    },
    power::{
        CommsTransmitSource, LoadSource, PayloadDutySource, PowerSimulationRequest,
        PowerSimulationService, TimeInterval,
    },
    runtime::{context::Context, errors::LeibnizResult},
    simulation::Simulation,
};
use serde_json::{Value, json};

// ---------------------------------------------------------------------------
// SPICE mock (the comms_golden_c10.rs idiom + fixed sun)
// ---------------------------------------------------------------------------

/// Fabricated sun placement, km: order 1 au on the +x axis, so the far
/// (-x) arc of the equatorial orbit is eclipsed.
const SUN_POS_KM: [f64; 3] = [1.496e8, 0.0, 0.0];

/// Identity frames plus the fabricated sun ephemeris: the sun query
/// (target NAIF "10", observer earth "399") returns a fixed state;
/// every other spkezr query is an earth-to-earth hop answered with
/// zeros.
struct MockSpice;

impl SpiceBackend for MockSpice {
    fn capabilities(&self) -> SpiceCapabilities {
        SpiceCapabilities::only(SpiceCapability::FrameTransforms)
            .with(SpiceCapability::EphemerisStates)
    }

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
        let mut m = [[0.0; 6]; 6];
        for (i, row) in m.iter_mut().enumerate() {
            row[i] = 1.0;
        }
        Ok(m)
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
            Ok([0.0; 6])
        }
    }
}

// ---------------------------------------------------------------------------
// Fixtures (circular equatorial LEO, MU 398600.4418, 60 s grid)
// ---------------------------------------------------------------------------

/// Two-body propagation block: circular equatorial LEO (r 6678 km) on a
/// 60 s output grid over [0, 5400] s (the comms golden block).
fn propagation_block() -> Value {
    json!({
        "spacecraft": { "mass_kg": 500.0, "area_m2": 10.0, "cd": 2.2, "cr": 1.2 },
        "initial_state": {
            "time": { "type": "ephemeris_time", "epoch_et_s": 0.0 },
            "frame": { "name": "J2000", "semantics": "physical_cartesian" },
            "layout": {
                "type": "translational",
                "position_km": [6678.0, 0.0, 0.0],
                "velocity_kms": [0.0, 7.72585, 0.0]
            }
        },
        "scenario": {
            "dynamics": { "type": "two_body" },
            "frame": "J2000",
            "epoch_et_s": 0.0,
            "central_body": "earth",
            "body_ids": ["earth"],
            "perturbations": []
        },
        "options": {
            "t_eval_s": { "start": 0.0, "stop": 5400.0, "num": 91 },
            "integrator": {
                "method": "dop853", "order": 8, "rtol": 1e-9, "atol": 1e-9,
                "max_step": 60.0, "min_step": 1e-6, "max_steps": 100000
            }
        }
    })
}

/// The energy-tier power block (no electrical spec: the frozen C7
/// energy-balance math).
fn power_block_energy() -> Value {
    json!({
        "solar_array": { "area_m2": 4.0, "cell_efficiency": 0.3 },
        "battery": {
            "capacity_wh": 420.0,
            "depth_of_discharge_limit": 0.8,
            "charge_efficiency": 0.95,
            "discharge_efficiency": 0.92
        },
        "loads": {
            "base_load_w": 150.0,
            "transmit_loads_w": [{ "name": "x-tx", "power_w": 80.0 }]
        }
    })
}

/// The electrical-tier power block: the energy block plus the full P3
/// electrical spec (attaching it selects the Electrical tier).
fn power_block_electrical() -> Value {
    let mut block = power_block_energy();
    block["electrical"] = json!({
        "solar_cell": {
            "voc_v": 2.7,
            "isc_a": 0.52,
            "vmp_v": 2.4,
            "imp_a": 0.5,
            "g_ref_w_m2": 1361.0,
            "t_ref_k": 298.15,
            "alpha_isc_a_per_k": 0.00032,
            "beta_voc_v_per_k": -0.0062
        },
        "array_circuit": { "cells_per_string": 20, "strings": 8 },
        "array_thermal": {
            "absorptivity": 0.92,
            "emissivity_effective": 0.85,
            "sink_temperature_k": 3.0,
            "areal_heat_capacity_j_per_m2_k": 9000.0
        },
        "battery_cell": {
            "voc_points": [[0.0, 3.0], [0.25, 3.45], [0.5, 3.7], [0.75, 3.95], [1.0, 4.2]],
            "r_int_ohm": 0.05,
            "capacity_ah": 5.2,
            "coulombic_efficiency": 0.99
        },
        "battery_pack": { "series": 8, "parallel": 3 },
        "eps": {
            "topology": { "type": "peak_power_tracking", "mppt_efficiency": 0.97 },
            "harness_efficiency": 0.98,
            "soc_taper_start": 0.9
        }
    });
    block
}

/// Minimal EnergyBalance-tier spec (loads absent: the service default
/// single base channel).
fn simulate_power_spec_energy() -> Value {
    json!({
        "propagation": propagation_block(),
        "power": power_block_energy(),
        "time_span_et_s": [0.0, 5400.0],
        "sample_step_s": 60.0
    })
}

/// The fixed electrical-tier case: explicit three-source load timeline
/// (base + `x-tx` comms transmit + imager payload duty) and the
/// per-orbit summary period.
fn simulate_power_spec_electrical() -> Value {
    json!({
        "propagation": propagation_block(),
        "power": power_block_electrical(),
        "loads": [
            { "type": "base", "load_w": 150.0 },
            {
                "type": "comms_transmit",
                "transmitter": "x-tx",
                "schedule": [{ "start_et_s": 600.0, "end_et_s": 1800.0 }]
            },
            {
                "type": "payload_duty",
                "name": "imager",
                "power_w": 45.0,
                "windows": [{ "start_et_s": 2400.0, "end_et_s": 3000.0 }]
            }
        ],
        "orbit_period_s": 5431.0,
        "time_span_et_s": [0.0, 5400.0],
        "sample_step_s": 60.0
    })
}

/// Dispatch `simulate-power` through the pub run entry point against
/// the mock backend and the default solar-system registry (earth and
/// sun present for the flux march).
fn run_op(spec: Value) -> OperationOutput {
    let spice = MockSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = Context::new(&spice, &bodies);
    let mut canonical = power::run("simulate-power", spec.clone(), ctx.clone(), Backend::Full)
        .unwrap_or_else(|e| panic!("simulate-power should run: {} at {:?}", e.message, e.path));
    let rows = registry::dispatch_with_projection(
        "simulate-power",
        spec,
        ctx,
        Backend::Full,
        &OutputOptions::default(),
        OutputProjection::NdjsonRows,
    )
    .unwrap_or_else(|e| panic!("simulate-power rows should run: {} at {:?}", e.message, e.path));
    assert!(canonical.rows.is_none());
    canonical.rows = rows.rows;
    canonical
}

/// Assert `validate` rejects `spec` at `expect_path` naming every
/// needle, and that `run` (full backend, pre-propagation) rejects the
/// SAME spec with the identical message and path.
fn assert_validate_and_run_reject(spec: Value, expect_path: &str, needles: &[&str]) {
    let validate_err =
        registry::validate_structural("simulate-power", spec.clone(), &OutputOptions::default())
            .expect_err("validate must reject the spec");
    assert_eq!(
        validate_err.path.as_deref(),
        Some(expect_path),
        "validate error path (message: {})",
        validate_err.message
    );
    for needle in needles {
        assert!(
            validate_err.message.contains(needle),
            "validate message must name '{needle}', got: {}",
            validate_err.message
        );
    }
    let spice = MockSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = Context::new(&spice, &bodies);
    let run_err = power::run("simulate-power", spec, ctx, Backend::Full)
        .expect_err("run must reject the same spec pre-propagation");
    assert_eq!(run_err.path, validate_err.path, "run/validate path parity");
    assert_eq!(
        run_err.message, validate_err.message,
        "run/validate message parity"
    );
}

/// Hand-built twin of `power_block_electrical()` through the SAME core
/// constructors the lowering calls.
fn electrical_subsystem() -> PowerSubsystem {
    let solar_array = SolarArraySpec::new(4.0, 0.3, SolarArrayPointing::SunTracking)
        .expect("solar array should build");
    let battery = BatterySpec::new(420.0, 0.8, 0.95, 0.92).expect("battery should build");
    let loads = LoadSpec::new(150.0, vec![("x-tx".to_string(), 80.0)]).expect("loads should build");
    let solar_cell = SolarCellSpec::new(2.7, 0.52, 2.4, 0.5, 1361.0, 298.15, 0.00032, -0.0062)
        .expect("solar cell should build");
    let array_circuit = ArrayCircuitSpec::new(20, 8).expect("array circuit should build");
    let array_thermal =
        ArrayThermalSpec::new(0.92, 0.85, 3.0, 9000.0).expect("array thermal should build");
    let battery_cell = BatteryCellSpec::new(
        vec![
            (0.0, 3.0),
            (0.25, 3.45),
            (0.5, 3.7),
            (0.75, 3.95),
            (1.0, 4.2),
        ],
        0.05,
        5.2,
        Some(0.99),
    )
    .expect("battery cell should build");
    let battery_pack = BatteryPackSpec::new(8, 3).expect("battery pack should build");
    let eps = EpsSpec::new(
        EpsTopology::PeakPowerTracking {
            mppt_efficiency: 0.97,
        },
        0.98,
        0.9,
    )
    .expect("eps should build");
    let electrical = ElectricalPowerSpec::new(
        solar_cell,
        array_circuit,
        Some(array_thermal),
        battery_cell,
        battery_pack,
        eps,
    )
    .expect("electrical spec should build");
    PowerSubsystem::new(solar_array, battery, loads)
        .expect("subsystem should build")
        .with_electrical(electrical)
        .expect("electrical subsystem should build")
}

/// Direct `PowerSimulationService` run of the SAME electrical-tier
/// case: the same propagation lowering, the same hand-built request.
fn direct_electrical_telemetry() -> PowerTelemetry {
    let prop_dto: AnalysisPropagationDto =
        serde_json::from_value(propagation_block()).expect("propagation block should deserialize");
    let lowered = translate::analysis_simulation_into_core(prop_dto, "/spec/propagation")
        .expect("propagation should lower");
    let (sim_spec, _scenario, object_id) = lowered.into_parts();
    let spice = MockSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = Context::new(&spice, &bodies);
    let run = Simulation::run(sim_spec, ctx.clone(), None).expect("simulation should run");
    let trajectory = run
        .trajectory_analysis()
        .trajectory(object_id.as_str())
        .expect("trajectory should resolve")
        .clone();

    let subsystem = electrical_subsystem();
    let loads = vec![
        LoadSource::Base { load_w: 150.0 },
        LoadSource::CommsTransmit(
            CommsTransmitSource::from_schedule(
                subsystem.loads(),
                "x-tx",
                vec![TimeInterval::new(600.0, 1800.0).expect("interval should build")],
            )
            .expect("comms transmit source should build"),
        ),
        LoadSource::PayloadDuty(
            PayloadDutySource::new(
                "imager",
                45.0,
                vec![TimeInterval::new(2400.0, 3000.0).expect("interval should build")],
            )
            .expect("payload duty source should build"),
        ),
    ];
    let request = PowerSimulationRequest {
        state_provider: Arc::new(trajectory),
        central_body: "earth".to_string(),
        time_span: (0.0, 5400.0),
        step_s: 60.0,
        power: Some(subsystem),
        spacecraft: None,
        attitude: None,
        panels: None,
        eclipse_model: EclipseModel::Cylindrical,
        loads: Some(loads),
    };
    PowerSimulationService::simulate(request, ctx)
        .expect("power simulation should run")
        .telemetry
}

/// Bit-exact f64 comparison (`to_bits` tolerance 0).
fn assert_bits(got: f64, expected: f64, what: &str) {
    assert_eq!(
        got.to_bits(),
        expected.to_bits(),
        "{what}: got {got}, expected {expected} (bit-exact)"
    );
}

fn row_f64(row: &Value, key: &str) -> f64 {
    row[key]
        .as_f64()
        .unwrap_or_else(|| panic!("row key '{key}' must be a number, got {:?}", row[key]))
}

// ---------------------------------------------------------------------------
// Registry / example
// ---------------------------------------------------------------------------

/// The catalog advertises `simulate-power` (frozen name, domain, flags)
/// and the analytic backend is rejected up front, anchored at `/spec`.
#[test]
fn simulate_power_is_registered_with_spice_gate() {
    let info = registry::operations()
        .iter()
        .find(|o| o.operation == "simulate-power")
        .expect("catalog must advertise 'simulate-power'");
    assert_eq!(info.domain, "power");
    assert!(
        info.requires_full_spice(),
        "simulate-power requires SPICE"
    );
    assert!(info.is_available(), "simulate-power must be implemented");

    // Analytic rejection: the config error anchors at /spec.
    let spice = MockSpice;
    let bodies = BodyRegistry::default_solar_system();
    let ctx = Context::new(&spice, &bodies);
    let err = power::run(
        "simulate-power",
        simulate_power_spec_energy(),
        ctx,
        Backend::AnalyticOnly,
    )
    .expect_err("the analytic backend must be rejected");
    assert_eq!(err.path.as_deref(), Some("/spec"));
    assert!(
        err.message.contains("SPICE"),
        "message must name the SPICE requirement, got: {}",
        err.message
    );
}

/// The registry example is present, well-formed, and validates
/// (belt-and-braces next to the roundtrip_examples auto-test).
#[test]
fn simulate_power_example_validates() {
    let example = registry::example("simulate-power").expect("registry example must be present");
    assert_eq!(example["operation"], json!("simulate-power"));
    assert_eq!(example["schema_version"], json!("1"));
    registry::validate_structural(
        "simulate-power",
        example["spec"].clone(),
        &OutputOptions::default(),
    )
    .expect("the canonical example spec must validate");
}

// ---------------------------------------------------------------------------
// Rejections (validate and run reject identically, pre-propagation)
// ---------------------------------------------------------------------------

#[test]
fn validate_rejects_unknown_eclipse_model() {
    let mut spec = simulate_power_spec_energy();
    spec["eclipse_model"] = json!("penumbral");
    assert_validate_and_run_reject(
        spec,
        "/spec/eclipse_model",
        &["penumbral", "conical", "cylindrical"],
    );
}

#[test]
fn validate_rejects_electrical_tier_without_electrical_block() {
    let mut spec = simulate_power_spec_energy();
    spec["power"]["fidelity"] = json!("electrical");
    assert_validate_and_run_reject(
        spec,
        "/spec/power/fidelity",
        &["Electrical", "electrical is None"],
    );
}

#[test]
fn validate_rejects_overlapping_mode_schedule() {
    let mut spec = simulate_power_spec_energy();
    spec["loads"] = json!([{
        "type": "mode_schedule",
        "modes": [{ "name": "science", "load_w": 60.0 }],
        "schedule": [
            { "mode": "science", "start_et_s": 0.0, "end_et_s": 600.0 },
            { "mode": "science", "start_et_s": 300.0, "end_et_s": 900.0 }
        ]
    }]);
    assert_validate_and_run_reject(
        spec,
        "/spec/loads/0",
        &["mode schedule windows", "disjoint"],
    );
}

#[test]
fn validate_rejects_bad_panel_normal() {
    let mut spec = simulate_power_spec_electrical();
    spec["panels"] = json!([{ "name": "wing", "normal_b": [0.0, 0.0, 2.0], "area_m2": 2.0 }]);
    assert_validate_and_run_reject(spec, "/spec/panels/0", &["normal_b", "unit"]);
}

#[test]
fn validate_rejects_unknown_transmitter_load() {
    let mut spec = simulate_power_spec_energy();
    spec["loads"] = json!([{
        "type": "comms_transmit",
        "transmitter": "ghost",
        "schedule": [{ "start_et_s": 0.0, "end_et_s": 600.0 }]
    }]);
    assert_validate_and_run_reject(spec, "/spec/loads/0", &["ghost", "transmit_loads_w"]);
}

#[test]
fn validate_rejects_nonpositive_sample_step() {
    let mut spec = simulate_power_spec_energy();
    spec["sample_step_s"] = json!(0.0);
    assert_validate_and_run_reject(
        spec,
        "/spec/sample_step_s",
        &["sample_step_s", "strictly positive"],
    );
}

// ---------------------------------------------------------------------------
// Rows / summary
// ---------------------------------------------------------------------------

/// EnergyBalance-tier rows carry EXPLICIT nulls in all four electrical
/// columns; the required channels are present and finite.
#[test]
fn energy_tier_rows_carry_null_electrical_columns() {
    let out = run_op(simulate_power_spec_energy());
    assert_eq!(out.json["fidelity"], json!("energy_balance"));
    let rows = out.rows.as_deref().expect("rows must be present");
    assert!(!rows.is_empty(), "the march must produce rows");
    for (i, row) in rows.iter().enumerate() {
        for key in ["battery_v", "battery_i_a", "bus_v", "shunt_p_w"] {
            assert!(
                row[key].is_null(),
                "row {i} column '{key}' must be null on the EnergyBalance tier, got {:?}",
                row[key]
            );
        }
        for key in ["soc", "array_p_w"] {
            let value = row_f64(row, key);
            assert!(
                value.is_finite(),
                "row {i} column '{key}' must be finite, got {value}"
            );
        }
    }
}

/// The transport adds NO arithmetic: every f64 channel of the op rows
/// is bit-identical (`to_bits` tolerance 0) to a direct
/// `PowerSimulationService` run of the same lowered request.
#[test]
fn rows_are_bit_identical_to_direct_service_run() {
    let out = run_op(simulate_power_spec_electrical());
    let rows = out.rows.as_deref().expect("rows must be present");
    let telemetry = direct_electrical_telemetry();
    assert_eq!(rows.len(), telemetry.times_s.len(), "sample count parity");

    for (i, row) in rows.iter().enumerate() {
        assert_bits(row_f64(row, "t_et_s"), telemetry.times_s[i], "t_et_s");
        assert_bits(row_f64(row, "soc"), telemetry.soc[i], "soc");
        assert_bits(
            row_f64(row, "battery_v"),
            telemetry.battery_v[i],
            "battery_v",
        );
        assert_bits(
            row_f64(row, "battery_i_a"),
            telemetry.battery_i_a[i],
            "battery_i_a",
        );
        assert_bits(row_f64(row, "bus_v"), telemetry.bus_v[i], "bus_v");
        assert_bits(
            row_f64(row, "shunt_p_w"),
            telemetry.shunt_p_w[i],
            "shunt_p_w",
        );
        assert_bits(
            row_f64(row, "array_p_w"),
            telemetry.array_p_w[i],
            "array_p_w",
        );
        assert_bits(
            row_f64(row, "solar_incident_w"),
            telemetry.solar_incident_w[i],
            "solar_incident_w",
        );
        assert_bits(row_f64(row, "load_p_w"), telemetry.load_p_w[i], "load_p_w");
        assert_bits(
            row_f64(row, "shadow_fraction"),
            telemetry.shadow_fraction[i],
            "shadow_fraction",
        );
        assert_bits(
            row_f64(row, "incidence"),
            telemetry.incidence[i],
            "incidence",
        );
        assert_eq!(row["shed"], json!(telemetry.shed[i]), "shed flag row {i}");

        // The loads map: the FROZEN channel key set on every row, each
        // value bit-identical to the telemetry channel.
        let loads = row["loads"].as_object().expect("loads must be an object");
        assert_eq!(
            loads.len(),
            telemetry.load_channels.len(),
            "loads key count row {i}"
        );
        for channel in &telemetry.load_channels {
            let value = loads
                .get(&channel.name)
                .unwrap_or_else(|| panic!("row {i} loads must carry '{}'", channel.name))
                .as_f64()
                .expect("loads values must be numbers");
            assert_bits(
                value,
                channel.power_w[i],
                &format!("loads[{}]", channel.name),
            );
        }
    }
}

/// The summary numbers equal the `analysis/power/metrics` single-home
/// outputs EXACTLY (same floats — the transport adds no arithmetic).
#[test]
fn summary_matches_analysis_metrics_exactly() {
    let out = run_op(simulate_power_spec_electrical());
    let summary = &out.json["summary"];
    let telemetry = direct_electrical_telemetry();
    // soc_floor via the BatterySpec single home (dod limit 0.8).
    let soc_floor = BatterySpec::new(420.0, 0.8, 0.95, 0.92)
        .expect("battery should build")
        .soc_floor();

    let expected_min = min_soc(&telemetry).expect("min_soc should compute");
    assert_bits(
        summary["min_soc"]["soc"].as_f64().expect("min_soc.soc"),
        expected_min.soc,
        "min_soc.soc",
    );
    assert_bits(
        summary["min_soc"]["epoch_et_s"]
            .as_f64()
            .expect("min_soc.epoch_et_s"),
        expected_min.epoch_et_s,
        "min_soc.epoch_et_s",
    );
    assert_eq!(
        summary["min_soc"]["sample_index"],
        json!(expected_min.sample_index)
    );

    assert_bits(
        summary["dod_margin"].as_f64().expect("dod_margin"),
        dod_margin(&telemetry, soc_floor).expect("dod_margin should compute"),
        "dod_margin",
    );
    assert_bits(
        summary["battery_throughput_fec"]
            .as_f64()
            .expect("battery_throughput_fec"),
        battery_throughput_fec(&telemetry).expect("fec should compute"),
        "battery_throughput_fec",
    );

    match worst_eclipse(&telemetry).expect("worst_eclipse should compute") {
        Some(stats) => {
            let block = &summary["worst_eclipse"];
            assert_eq!(block["count"], json!(stats.count));
            assert_bits(
                block["worst_duration_s"]
                    .as_f64()
                    .expect("worst_duration_s"),
                stats.worst_duration_s,
                "worst_eclipse.worst_duration_s",
            );
            assert_bits(
                block["worst_depth"].as_f64().expect("worst_depth"),
                stats.worst_depth,
                "worst_eclipse.worst_depth",
            );
            assert_bits(
                block["worst_start_et_s"]
                    .as_f64()
                    .expect("worst_start_et_s"),
                stats.worst_start_et_s,
                "worst_eclipse.worst_start_et_s",
            );
            assert_bits(
                block["worst_end_et_s"].as_f64().expect("worst_end_et_s"),
                stats.worst_end_et_s,
                "worst_eclipse.worst_end_et_s",
            );
        }
        None => assert!(summary["worst_eclipse"].is_null()),
    }

    let expected_shares = per_source_energy_shares(&telemetry).expect("shares should compute");
    let shares = summary["energy_shares"]
        .as_array()
        .expect("energy_shares must be an array");
    assert_eq!(shares.len(), expected_shares.len());
    for (got, expected) in shares.iter().zip(&expected_shares) {
        assert_eq!(got["name"], json!(expected.name));
        assert_bits(
            got["energy_wh"].as_f64().expect("energy_wh"),
            expected.energy_wh,
            "energy_shares.energy_wh",
        );
        assert_bits(
            got["fraction"].as_f64().expect("fraction"),
            expected.fraction,
            "energy_shares.fraction",
        );
    }

    // Shed events (grid-quantized) plus the step count.
    let shed_events = summary["shed_events"]
        .as_array()
        .expect("shed_events must be an array");
    assert_eq!(shed_events.len(), telemetry.shed_events.len());
    for (got, expected) in shed_events.iter().zip(&telemetry.shed_events) {
        assert_bits(
            got["start_et_s"].as_f64().expect("start_et_s"),
            expected.start_et_s,
            "shed_events.start_et_s",
        );
        assert_bits(
            got["end_et_s"].as_f64().expect("end_et_s"),
            expected.end_et_s,
            "shed_events.end_et_s",
        );
    }
    let expected_shed_steps = telemetry.shed.iter().filter(|&&shed| shed).count();
    assert_eq!(summary["shed_step_count"], json!(expected_shed_steps));

    // Per-orbit block: present because the spec carries orbit_period_s.
    let expected_orbits =
        per_orbit_energy_balance(&telemetry, 5431.0).expect("per-orbit should compute");
    let orbits = summary["per_orbit"]
        .as_array()
        .expect("per_orbit must be present when orbit_period_s is set");
    assert_eq!(orbits.len(), expected_orbits.len());
    for (got, expected) in orbits.iter().zip(&expected_orbits) {
        assert_eq!(got["orbit_index"], json!(expected.orbit_index));
        assert_bits(
            got["start_et_s"].as_f64().expect("start_et_s"),
            expected.start_et_s,
            "per_orbit.start_et_s",
        );
        assert_bits(
            got["end_et_s"].as_f64().expect("end_et_s"),
            expected.end_et_s,
            "per_orbit.end_et_s",
        );
        assert_bits(
            got["array_wh"].as_f64().expect("array_wh"),
            expected.array_wh,
            "per_orbit.array_wh",
        );
        assert_bits(
            got["load_wh"].as_f64().expect("load_wh"),
            expected.load_wh,
            "per_orbit.load_wh",
        );
        assert_bits(
            got["net_wh"].as_f64().expect("net_wh"),
            expected.net_wh,
            "per_orbit.net_wh",
        );
    }
}

// ---------------------------------------------------------------------------
// Golden pins
// ---------------------------------------------------------------------------

/// Pinned constants of the fixed electrical-tier LEO case (regenerate
/// via `regen_print_golden_constants`).
const GOLDEN_SAMPLE_COUNT: usize = 91;
const GOLDEN_T_MID_ET_S: f64 = 2700.0;
const GOLDEN_SOC_FIRST: f64 = 1.0;
const GOLDEN_SOC_MID: f64 = 0.8458274290652558;
const GOLDEN_SOC_LAST: f64 = 0.7579472902358146;
const GOLDEN_BATTERY_V_MID: f64 = 31.525046942779102;
// The mid sample (t = 2700 s, half an orbit from the sunlit +x start)
// sits in the cylindrical Earth shadow: the delivered array power pins
// at exactly 0.0 W (locking the eclipse geometry itself).
const GOLDEN_ARRAY_P_W_MID: f64 = 0.0;
const GOLDEN_MIN_SOC: f64 = 0.7385390928333121;

/// Absolute tolerances (the plan table): times 1e-9 s, soc 1e-12,
/// powers 1e-9 W, volts 1e-9 V.
const TOL_TIME_S: f64 = 1e-9;
const TOL_SOC: f64 = 1e-12;
const TOL_POWER_W: f64 = 1e-9;
const TOL_VOLT_V: f64 = 1e-9;

fn assert_close(got: f64, expected: f64, tol: f64, what: &str) {
    assert!(
        (got - expected).abs() <= tol,
        "{what}: got {got}, golden {expected}, |diff| {} above tolerance {tol}",
        (got - expected).abs()
    );
}

/// MILESTONE KEY TEST: the fixed electrical-tier LEO case against the
/// mock backend reproduces the pinned constants within the documented
/// absolute tolerances.
#[test]
fn golden_simulate_power_pinned_constants() {
    let out = run_op(simulate_power_spec_electrical());
    let rows = out.rows.as_deref().expect("rows must be present");
    assert_eq!(rows.len(), GOLDEN_SAMPLE_COUNT, "sample count is exact");
    let mid = rows.len() / 2;
    let last = rows.len() - 1;

    assert_close(
        row_f64(&rows[mid], "t_et_s"),
        GOLDEN_T_MID_ET_S,
        TOL_TIME_S,
        "t_et_s mid",
    );
    assert_close(
        row_f64(&rows[0], "soc"),
        GOLDEN_SOC_FIRST,
        TOL_SOC,
        "soc first",
    );
    assert_close(
        row_f64(&rows[mid], "soc"),
        GOLDEN_SOC_MID,
        TOL_SOC,
        "soc mid",
    );
    assert_close(
        row_f64(&rows[last], "soc"),
        GOLDEN_SOC_LAST,
        TOL_SOC,
        "soc last",
    );
    assert_close(
        row_f64(&rows[mid], "battery_v"),
        GOLDEN_BATTERY_V_MID,
        TOL_VOLT_V,
        "battery_v mid",
    );
    assert_close(
        row_f64(&rows[mid], "array_p_w"),
        GOLDEN_ARRAY_P_W_MID,
        TOL_POWER_W,
        "array_p_w mid",
    );
    assert_close(
        out.json["summary"]["min_soc"]["soc"]
            .as_f64()
            .expect("min_soc.soc"),
        GOLDEN_MIN_SOC,
        TOL_SOC,
        "min_soc",
    );
}

/// Regeneration helper (the comms_golden_c10 idiom): prints the pinned
/// constants of the fixed case. Run with
/// `cargo test -p leibniz-config --test power_transport_p8 -- \
/// --ignored regen_print_golden_constants --nocapture` and paste the
/// values into the `GOLDEN_*` consts above.
#[test]
#[ignore = "golden regeneration helper: prints the pinned constants"]
fn regen_print_golden_constants() {
    let out = run_op(simulate_power_spec_electrical());
    let rows = out.rows.as_deref().expect("rows must be present");
    let mid = rows.len() / 2;
    let last = rows.len() - 1;
    println!("const GOLDEN_SAMPLE_COUNT: usize = {};", rows.len());
    println!(
        "const GOLDEN_T_MID_ET_S: f64 = {:?};",
        row_f64(&rows[mid], "t_et_s")
    );
    println!(
        "const GOLDEN_SOC_FIRST: f64 = {:?};",
        row_f64(&rows[0], "soc")
    );
    println!(
        "const GOLDEN_SOC_MID: f64 = {:?};",
        row_f64(&rows[mid], "soc")
    );
    println!(
        "const GOLDEN_SOC_LAST: f64 = {:?};",
        row_f64(&rows[last], "soc")
    );
    println!(
        "const GOLDEN_BATTERY_V_MID: f64 = {:?};",
        row_f64(&rows[mid], "battery_v")
    );
    println!(
        "const GOLDEN_ARRAY_P_W_MID: f64 = {:?};",
        row_f64(&rows[mid], "array_p_w")
    );
    println!(
        "const GOLDEN_MIN_SOC: f64 = {:?};",
        out.json["summary"]["min_soc"]["soc"]
            .as_f64()
            .expect("min_soc.soc")
    );
}

// ---------------------------------------------------------------------------
// NDJSON framing
// ---------------------------------------------------------------------------

/// The top-level json carries `ok: true` (the ndjson framing
/// requirement), the operation name, and a `sample_count` equal to the
/// row count.
#[test]
fn ndjson_json_carries_ok_true_and_counts() {
    let out = run_op(simulate_power_spec_energy());
    assert_eq!(out.json["ok"], json!(true));
    assert_eq!(out.json["operation"], json!("simulate-power"));
    let rows = out.rows.as_deref().expect("rows must be present");
    assert_eq!(out.json["sample_count"], json!(rows.len()));
    assert_eq!(out.json["time_span_et_s"], json!([0.0, 5400.0]));
}
