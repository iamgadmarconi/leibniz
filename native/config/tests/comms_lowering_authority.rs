//! Architectural regression gates for the comms transport/lowering boundary.

use leibniz_config::{Backend, ErrorKind, operations::comms};
use native_core::{
    environment::{bodies::BodyRegistry, spice::SpiceBackend},
    runtime::{context::Context, errors::LeibnizResult},
};
use serde_json::{Value, json};

struct NullSpice;

impl SpiceBackend for NullSpice {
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
        Ok([0.0; 6])
    }
}

fn example_spec(operation: &str) -> Value {
    comms::example(operation).expect("registered comms example")["spec"].clone()
}

fn relay_contacts_spec() -> Value {
    let mut spec = example_spec("comms-contacts");
    let object = spec
        .as_object_mut()
        .expect("contacts spec must be an object");
    for station_only in ["link", "tracking_limits", "extra_constraints", "attitude"] {
        object.remove(station_only);
    }
    spec["ground_terminals"][0]["transmitters"] = json!([{
        "name": "x-up",
        "frequency_hz": 7.15e9,
        "rf_power_w": 200.0,
        "line_loss_db": 0.5,
        "antenna": "dish-34m"
    }]);
    spec["spacecraft_comms"] = json!({
        "antennas": [
            {
                "name": "up-ant",
                "boresight_b": [0.0, 0.0, -1.0],
                "reference_b": [1.0, 0.0, 0.0],
                "pattern": {
                    "type": "gaussian",
                    "peak_gain_dbi": 27.0,
                    "half_power_beamwidth_deg": 4.0
                },
                "polarization": "rhcp"
            },
            {
                "name": "down-ant",
                "boresight_b": [0.0, 0.0, 1.0],
                "reference_b": [1.0, 0.0, 0.0],
                "pattern": {
                    "type": "gaussian",
                    "peak_gain_dbi": 27.0,
                    "half_power_beamwidth_deg": 4.0
                },
                "polarization": "rhcp"
            }
        ],
        "transmitters": [{
            "name": "relay-tx",
            "frequency_hz": 8.425e9,
            "rf_power_w": 20.0,
            "line_loss_db": 1.5,
            "antenna": "down-ant"
        }],
        "receivers": [{
            "name": "relay-rx",
            "antenna": "up-ant",
            "noise": { "type": "system_noise_temperature", "temp_k": 300.0 },
            "line_loss_db": 0.5
        }],
        "transponders": [{
            "name": "xpond",
            "receive_antenna": "up-ant",
            "transmit_antenna": "down-ant",
            "translation_frequency_hz": 1.275e9,
            "gain_db": 100.0
        }]
    });
    spec["relay"] = json!({
        "legs": [
            {
                "tx": { "type": "ground", "station_id": "dss-14" },
                "rx": { "type": "relay" },
                "transmitter": "x-up",
                "receiver": "relay-rx"
            },
            {
                "tx": { "type": "relay" },
                "rx": { "type": "ground", "station_id": "dss-14" },
                "transmitter": "relay-tx",
                "receiver": "x-down"
            }
        ],
        "transponders": ["xpond"],
        "bit_rate_bps": 1.0e6,
        "required_ebn0_db": 4.4,
        "occluders": []
    });
    spec
}

fn assert_validate_run_rejection_parity(operation: &str, spec: Value) -> (Option<String>, String) {
    let validate_error =
        comms::validate(operation, spec.clone()).expect_err("validate must reject fixture");
    let spice = NullSpice;
    let bodies = BodyRegistry::new();
    let context = Context::new(&spice, &bodies);
    let run_error = comms::run(operation, spec, context, Backend::Full)
        .expect_err("run must reject fixture before simulation");

    assert_eq!(validate_error.kind, ErrorKind::Validation);
    assert_eq!(run_error.kind, validate_error.kind);
    assert_eq!(run_error.path, validate_error.path);
    assert_eq!(run_error.message, validate_error.message);

    (validate_error.path, validate_error.message)
}

fn assert_relay_rejection_before_simulation(spec: Value, needle: &str) {
    // The relay fixture has no occluders and the shared helper runs with an
    // empty body registry. If this deterministic rejection escaped lowering,
    // Earth resolution for the propagation would fail with a different error.
    let (path, message) = assert_validate_run_rejection_parity("comms-contacts", spec);
    assert_eq!(path.as_deref(), Some("/spec/relay"));
    assert!(
        message.contains(needle),
        "relay rejection '{message}' must contain '{needle}'"
    );
}

fn rust_item_body<'a>(source: &'a str, declaration: &str) -> &'a str {
    let declaration_start = source
        .find(declaration)
        .unwrap_or_else(|| panic!("missing Rust item declaration `{declaration}`"));
    let open = declaration_start
        + source[declaration_start..]
            .find('{')
            .unwrap_or_else(|| panic!("missing body for Rust item `{declaration}`"));
    let mut depth = 0_u32;
    for (offset, character) in source[open..].char_indices() {
        match character {
            '{' => depth += 1,
            '}' => {
                depth -= 1;
                if depth == 0 {
                    return &source[open + 1..open + offset];
                }
            }
            _ => {}
        }
    }
    panic!("unterminated Rust item `{declaration}`");
}

#[test]
fn link_budget_validate_and_run_share_rejection() {
    let mut spec = example_spec("comms-link-budget");
    spec["link"]["transmitter"] = json!("missing-transmitter");

    assert_validate_run_rejection_parity("comms-link-budget", spec);
}

#[test]
fn contacts_validate_and_run_share_rejection() {
    let mut spec = example_spec("comms-contacts");
    spec["config"] = json!({ "brent_max_iter": 0 });

    assert_validate_run_rejection_parity("comms-contacts", spec);
}

#[test]
fn relay_missing_transponder_is_rejected_before_simulation_on_both_paths() {
    let mut spec = relay_contacts_spec();
    spec["relay"]["transponders"][0] = json!("missing-transponder");

    assert_relay_rejection_before_simulation(spec, "transponder 'missing-transponder' not found");
}

#[test]
fn relay_missing_receiver_is_rejected_before_simulation_on_both_paths() {
    let mut spec = relay_contacts_spec();
    spec["relay"]["legs"][0]["receiver"] = json!("missing-receiver");

    assert_relay_rejection_before_simulation(spec, "receiver 'missing-receiver' not found");
}

#[test]
fn relay_missing_transmitter_is_rejected_before_simulation_on_both_paths() {
    let mut spec = relay_contacts_spec();
    spec["relay"]["legs"][1]["transmitter"] = json!("missing-transmitter");

    assert_relay_rejection_before_simulation(spec, "transmitter 'missing-transmitter' not found");
}

#[test]
fn relay_transponder_wiring_is_rejected_before_simulation_on_both_paths() {
    let mut spec = relay_contacts_spec();
    spec["spacecraft_comms"]["transponders"][0]["receive_antenna"] = json!("down-ant");

    assert_relay_rejection_before_simulation(spec, "receive_antenna 'down-ant'");
}

#[test]
fn relay_carrier_translation_is_rejected_before_simulation_on_both_paths() {
    let mut spec = relay_contacts_spec();
    spec["spacecraft_comms"]["transponders"][0]["translation_frequency_hz"] =
        json!(1.275e9 + 100.0);

    assert_relay_rejection_before_simulation(spec, "carrier translation is inconsistent");
}

#[test]
fn schedule_validate_and_run_share_rejection() {
    let mut spec = example_spec("comms-schedule");
    spec["spacecraft"][1]["id"] = spec["spacecraft"][0]["id"].clone();

    assert_validate_run_rejection_parity("comms-schedule", spec);
}

#[test]
fn schedule_central_body_consistency_is_structural_and_shared() {
    let mut spec = example_spec("comms-schedule");
    spec["spacecraft"][1]["propagation"]["scenario"]["central_body"] = json!("moon");
    spec["spacecraft"][1]["propagation"]["scenario"]["body_ids"] = json!(["moon"]);

    assert_validate_run_rejection_parity("comms-schedule", spec);
}

#[test]
fn link_selection_domain_invariants_are_shared_before_execution() {
    for (field, value, expected_path, expected_message) in [
        (
            "transmitter",
            json!(" \t"),
            "/spec/link/transmitter",
            "transmitter name must be non-empty",
        ),
        (
            "receiver",
            json!(""),
            "/spec/link/receiver",
            "receiver name must be non-empty",
        ),
        (
            "bit_rate_bps",
            json!(0.0),
            "/spec/link/bit_rate_bps",
            "bit_rate_bps must be finite and strictly positive",
        ),
    ] {
        for operation in ["comms-link-budget", "comms-contacts", "comms-schedule"] {
            let mut spec = example_spec(operation);
            spec["link"][field] = value.clone();

            let (path, message) = assert_validate_run_rejection_parity(operation, spec);
            assert_eq!(path.as_deref(), Some(expected_path));
            assert!(
                message.contains(expected_message),
                "{operation} rejection `{message}` must contain `{expected_message}`"
            );
        }
    }
}

#[test]
fn lowered_comms_requests_are_transport_dto_free() {
    let analysis = include_str!("../src/operations/analysis.rs");
    let contacts = include_str!("../src/operations/comms/contacts.rs");
    let link_budget = include_str!("../src/operations/comms/link_budget.rs");
    let schedule = include_str!("../src/operations/comms/schedule.rs");
    let validation = include_str!("../src/operations/comms/validation.rs");

    let lowered_items = [
        (
            validation,
            "struct LoweredLinkSelection",
            "closed link selection",
        ),
        (
            analysis,
            "enum LoweredAccessConstraint",
            "closed access constraint",
        ),
        (
            link_budget,
            "struct LoweredCommsLinkBudget",
            "link-budget request",
        ),
        (contacts, "struct LoweredRelayLeg", "relay leg"),
        (
            contacts,
            "struct LoweredStationContacts",
            "station contacts request",
        ),
        (
            contacts,
            "struct LoweredRelayContacts",
            "relay contacts request",
        ),
        (contacts, "enum LoweredCommsContacts", "contacts request"),
        (
            schedule,
            "struct LoweredScheduleSpacecraft",
            "schedule spacecraft",
        ),
        (schedule, "struct LoweredCommsSchedule", "schedule request"),
    ];
    for (source, declaration, label) in lowered_items {
        let body = rust_item_body(source, declaration);
        assert!(
            !body.contains("Dto"),
            "{label} must not retain a transport DTO:\n{body}"
        );
    }

    let lowered_link = rust_item_body(validation, "struct LoweredLinkSelection");
    assert!(lowered_link.contains("direction: LinkDirection"));
    for (source, declaration) in [
        (link_budget, "struct LoweredCommsLinkBudget"),
        (contacts, "struct LoweredStationContacts"),
        (schedule, "struct LoweredCommsSchedule"),
    ] {
        assert!(
            rust_item_body(source, declaration).contains("link: LoweredLinkSelection"),
            "{declaration} must retain only the closed link-selection domain value"
        );
    }

    let lowered_constraint = rust_item_body(analysis, "enum LoweredAccessConstraint");
    assert!(lowered_constraint.contains("station: GroundStationSpec"));
    assert!(lowered_constraint.contains("body: BodyRegistryKey"));
    assert!(lowered_constraint.contains("bodies: Vec<BodyRegistryKey>"));
    assert!(
        rust_item_body(contacts, "struct LoweredStationContacts")
            .contains("extra_constraints: Vec<LoweredAccessConstraint>")
    );

    let lowering_sources = [analysis, contacts, link_budget, schedule, validation].join("\n");
    for forbidden in ["LoweredContactConstraint", "constraint.dto"] {
        assert!(
            !lowering_sources.contains(forbidden),
            "lowered execution must not reconstruct transport through `{forbidden}`"
        );
    }
}

#[test]
fn comms_has_no_direct_or_legacy_propagation_path() {
    let sources = [
        include_str!("../src/operations/comms.rs"),
        include_str!("../src/operations/comms/contacts.rs"),
        include_str!("../src/operations/comms/link_budget.rs"),
        include_str!("../src/operations/comms/schedule.rs"),
        include_str!("../src/operations/comms/validation.rs"),
    ];
    let joined = sources.join("\n");

    for forbidden in [
        "PropagationService",
        "PropagationRequest",
        "run_simulation_trajectory(",
        "Simulation::run(",
        "AnalysisPropagationDto",
    ] {
        assert!(
            !joined.contains(forbidden),
            "comms must not contain legacy/direct propagation token {forbidden}"
        );
    }
    assert_eq!(
        joined.matches("run_lowered_simulation_trajectory(").count(),
        5
    );
}

#[test]
fn validation_dispatch_uses_only_shared_operation_lowering() {
    let validation = include_str!("../src/operations/comms/validation.rs");

    for constructor in [
        "lower_comms_link_budget(dto)",
        "lower_comms_contacts(dto)",
        "lower_comms_schedule(dto)",
    ] {
        assert!(
            validation.contains(constructor),
            "validation must delegate to {constructor}"
        );
    }
    for forbidden in [
        "analysis_simulation_into_core(",
        "run_lowered_simulation_trajectory(",
        "ground_terminal_into_core(",
        "comms_subsystem_into_core(",
        "access_config_into_core(",
    ] {
        assert!(
            !validation.contains(forbidden),
            "validation must not duplicate structural step {forbidden}"
        );
    }
}
