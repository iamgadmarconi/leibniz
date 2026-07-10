//! S03: the v1 JSON/config spacecraft transport has the same propulsion and
//! payload-name expressiveness as the Python facade.

use leibniz_config::{dto::SpacecraftDto, translate::spacecraft_into_core};
use serde_json::json;

fn complete_spacecraft_value() -> serde_json::Value {
    json!({
        "mass_kg": 520.0,
        "area_m2": 12.0,
        "cd": 2.1,
        "cr": 1.3,
        "propulsion": {
            "thrusters": [
                {
                    "name": "main-a",
                    "position_b": [0.0, 1.0, 0.0],
                    "direction_b": [1.0, 0.0, 0.0],
                    "max_thrust_n": 8.0,
                    "isp_s": 230.0
                },
                {
                    "name": "main-b",
                    "position_b": [0.0, -1.0, 0.0],
                    "direction_b": [1.0, 0.0, 0.0],
                    "max_thrust_n": 8.0,
                    "isp_s": 230.0
                }
            ],
            "tanks": [
                { "name": "tank-a", "fuel_mass_kg": 12.5 },
                { "name": "tank-b", "fuel_mass_kg": 7.5 }
            ],
            "thruster_tank_map": [0, 1]
        },
        "payloads": ["camera", "spectrometer"]
    })
}

#[test]
fn config_v1_round_trips_python_spacecraft_capabilities_into_core() {
    let dto: SpacecraftDto =
        serde_json::from_value(complete_spacecraft_value()).expect("v1 transport should parse");
    let spacecraft =
        spacecraft_into_core(dto, "/spec/spacecraft").expect("v1 transport should lower");

    let propulsion = spacecraft
        .propulsion()
        .expect("explicit propulsion must survive lowering");
    assert_eq!(propulsion.thrusters().len(), 2);
    assert_eq!(propulsion.tanks().len(), 2);
    assert_eq!(propulsion.thruster_tank_map(), &[0, 1]);
    assert_eq!(spacecraft.payloads().len(), 2);
    assert_eq!(spacecraft.payloads()[0].name(), "camera");
    assert_eq!(spacecraft.payloads()[1].name(), "spectrometer");
}

#[test]
fn config_v1_propulsion_validation_reports_nested_transport_path() {
    let mut value = complete_spacecraft_value();
    value["propulsion"]["thrusters"][1]["direction_b"] = json!([2.0, 0.0, 0.0]);
    let dto: SpacecraftDto = serde_json::from_value(value).expect("shape remains parseable");
    let error = spacecraft_into_core(dto, "/spec/spacecraft")
        .expect_err("non-unit thruster direction must fail core validation");

    assert_eq!(
        error.path.as_deref(),
        Some("/spec/spacecraft/propulsion/thrusters/1")
    );
}
