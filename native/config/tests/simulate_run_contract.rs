use leibniz_config::{Backend, operations::simulate};
use native_core::{
    environment::{bodies::BodyRegistry, spice::SpiceBackend},
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
    },
};
use serde_json::Value;

struct NoSpice;

impl SpiceBackend for NoSpice {
    fn load_kernels(&self) -> LeibnizResult<()> {
        Err(LeibnizError::runtime("unexpected kernel load"))
    }

    fn validate_body_fixed_frame(&self, _body_name: &str) -> LeibnizResult<String> {
        Err(LeibnizError::runtime("unexpected frame lookup"))
    }

    fn pxform(&self, _from_frame: &str, _to_frame: &str, _et: f64) -> LeibnizResult<[[f64; 3]; 3]> {
        Err(LeibnizError::runtime("unexpected frame transform"))
    }

    fn sxform(&self, _from_frame: &str, _to_frame: &str, _et: f64) -> LeibnizResult<[[f64; 6]; 6]> {
        Err(LeibnizError::runtime("unexpected state transform"))
    }

    fn spkezr(
        &self,
        _target: &str,
        _et: f64,
        _frame: &str,
        _abcorr: &str,
        _observer: &str,
    ) -> LeibnizResult<[f64; 6]> {
        Err(LeibnizError::runtime("unexpected ephemeris lookup"))
    }
}

fn as_array<'a>(value: &'a Value, field: &str) -> &'a [Value] {
    value[field]
        .as_array()
        .unwrap_or_else(|| panic!("'{field}' must be an array"))
}

#[test]
fn cli_simulate_serializes_all_authoritative_state_samples_and_records() {
    let spec = simulate::example()["spec"].clone();
    let spice = NoSpice;
    let bodies = BodyRegistry::default_solar_system();
    let output = simulate::run(spec, Context::new(&spice, &bodies), Backend::AnalyticOnly)
        .expect("the canonical simulate example should run");
    let payload = output.json;

    assert_eq!(payload["ok"], true);
    assert_eq!(payload["operation"], "simulate");
    assert_eq!(payload["schema_version"], "3");
    assert_eq!(payload["spacecraft_count"], 2);
    assert_eq!(
        payload["time_grid_s"],
        serde_json::json!([0.0, 200.0, 400.0, 600.0])
    );

    for lane in as_array(&payload, "spacecraft") {
        assert_eq!(lane["valid_until_s"], 600.0);
        for required in [
            "trajectory",
            "event",
            "maneuver_report",
            "accel_diagnostics",
            "torque_diagnostics",
            "state_records",
            "object_state_samples",
            "object_state_layout",
            "components",
        ] {
            assert!(
                lane.get(required).is_some(),
                "lane '{}' is missing canonical field '{required}'",
                lane["id"],
            );
        }
        for removed in ["provider_cache_stats", "egm_cache_stats"] {
            assert!(
                lane.get(removed).is_none(),
                "lane '{}' must not expose removed run-local cache telemetry '{removed}'",
                lane["id"],
            );
        }

        let samples = as_array(lane, "object_state_samples");
        let records: Vec<_> = as_array(lane, "state_records")
            .iter()
            .filter(|record| {
                record["channel"] == "object_state" && record["quantity"] == "object_state"
            })
            .collect();
        assert_eq!(samples.len(), records.len());
        assert!(!samples.is_empty());
        let layout = &lane["object_state_layout"];
        let dim = layout["dim"].as_u64().expect("layout dimension") as usize;
        assert_eq!(lane["trajectory"]["units"], "dimensional_km");
        assert_eq!(
            lane["trajectory"]["metadata"]["state_layout"],
            "translational6"
        );

        for (index, (sample, record)) in samples.iter().zip(records).enumerate() {
            assert_eq!(sample["sample_index"], index);
            assert_eq!(record["history_index"], index);
            assert_eq!(sample["state"]["layout"], layout["name"]);
            assert!(
                sample.get("state_vector").is_none(),
                "schema v3 stores the value-bearing vector only under state"
            );
            assert_eq!(as_array(&sample["state"], "state_vector").len(), dim);
            assert_eq!(record["payload_type"], "object_state_sample");
        }
    }
}
