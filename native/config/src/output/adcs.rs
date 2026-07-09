//! Serializable response DTOs for the ADCS component nested under `simulate`.
//!
//! Reads the core response's public fields into serde DTOs and surfaces
//! per-sample rows through `OperationOutput.rows` for ndjson emission. Optional
//! telemetry channels follow the frozen empty-equals-absent convention: an empty
//! channel is serialized as an empty array in the JSON body and omitted from the
//! ndjson rows.

use native_core::adcs::{AocsComponentRunResponse, SensorTelemetry, SensorTelemetryData};
use serde::Serialize;
use serde_json::{Value, json};

use crate::{error::CliError, registry::OperationOutput};

/// Telemetry channels (frozen `AdcsTelemetryView` SoA contract,
/// `analysis/adcs/telemetry.rs`). Per-wheel flat channels are sample-major
/// (`[sample * wheel_count + wheel]`).
#[derive(Debug, Serialize)]
struct TelemetryDto {
    /// Sample times, seconds.
    times_s: Vec<f64>,
    /// True body-to-inertial quaternion per sample, scalar-first Hamilton.
    q_true_bi: Vec<[f64; 4]>,
    /// Reference (commanded) attitude per sample.
    q_ref_bi: Vec<[f64; 4]>,
    /// True body angular rate per sample, rad/s.
    omega_true_b_rad_s: Vec<[f64; 3]>,
    /// Reference body angular rate per sample, rad/s (empty = absent).
    omega_ref_b_rad_s: Vec<[f64; 3]>,
    /// Commanded body control torque per sample, N*m (empty = absent).
    torque_cmd_b_nm: Vec<[f64; 3]>,
    /// Achieved body control torque per sample, N*m (empty = absent).
    torque_achieved_b_nm: Vec<[f64; 3]>,
    /// Commanded TOTAL body-frame magnetorquer dipole per sample, A*m^2
    /// (empty = absent — no magnetorquers configured).
    mtq_dipole_cmd_b_a_m2: Vec<[f64; 3]>,
    /// Number of reaction wheels (columns of the flat wheel channels).
    wheel_count: usize,
    /// Per-wheel momentum, N*m*s, sample-major flat (empty = absent).
    wheel_momentum_nms: Vec<f64>,
    /// Per-wheel torque, N*m, sample-major flat (empty = absent).
    wheel_torque_nm: Vec<f64>,
}

/// Raw measurement telemetry of one configured attitude sensor. Rows sit
/// on the sensor's DUE control ticks (no terminal row); `valid[i]` false =
/// the due sample dropped out and the measurement row repeats the last
/// valid value (hold seed before the first valid sample) — consumers gate
/// on `valid`. For sensors sampling faster than the control tick (gyro
/// cadence) each row reflects ONLY the tick-boundary sub-sample; the nav
/// dropout ledger counts every sub-sample dropout, so its per-sensor
/// counts can disagree with this mask — reconcile dropout statistics
/// against `nav.dropout_count`, not `valid`. Exactly one kind-specific
/// measurement array family is serialized per sensor (the others are
/// skipped).
///
/// SHARED shape (`pub(super)`): the RPO component's `sensors` block
/// (`output/rpo.rs`) serializes the chaser's raw sensor telemetry through
/// this SAME DTO, so the two payloads carry byte-identical per-sensor
/// keys, kind strings, and units by construction.
#[derive(Debug, Serialize)]
pub(super) struct SensorDto {
    /// Sensor instance name (suite-unique).
    id: String,
    /// Sensor kind: `gyro`, `star_tracker`, `magnetometer`, `sun_sensor`,
    /// or `orbit` (frozen strings).
    kind: &'static str,
    /// Due control-tick times, seconds.
    times_s: Vec<f64>,
    /// Per-row validity (false = dropout at the due sample).
    valid: Vec<bool>,
    /// Gyro: measured body angular rate, rad/s.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    omega_meas_b_rad_s: Vec<[f64; 3]>,
    /// Star tracker: measured body-to-inertial quaternion, scalar-first
    /// Hamilton.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    q_meas_bi: Vec<[f64; 4]>,
    /// Magnetometer: measured body-frame magnetic field, tesla.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    b_meas_b_t: Vec<[f64; 3]>,
    /// Sun sensor: measured unit body sun direction.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    sun_meas_b: Vec<[f64; 3]>,
    /// Orbit knowledge: measured inertial position, km.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    r_meas_i_km: Vec<[f64; 3]>,
    /// Orbit knowledge: measured inertial velocity, km/s.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    v_meas_i_km_s: Vec<[f64; 3]>,
}

impl SensorDto {
    /// Shape one core sensor-telemetry channel into its DTO.
    pub(super) fn from_core(sensor: &SensorTelemetry) -> Self {
        let mut dto = SensorDto {
            id: sensor.id.clone(),
            kind: sensor.kind.as_str(),
            times_s: sensor.times_s.clone(),
            valid: sensor.valid.clone(),
            omega_meas_b_rad_s: Vec::new(),
            q_meas_bi: Vec::new(),
            b_meas_b_t: Vec::new(),
            sun_meas_b: Vec::new(),
            r_meas_i_km: Vec::new(),
            v_meas_i_km_s: Vec::new(),
        };
        match &sensor.data {
            SensorTelemetryData::Gyro { omega_meas_b_rad_s } => {
                dto.omega_meas_b_rad_s = omega_meas_b_rad_s.clone();
            }
            SensorTelemetryData::StarTracker { q_meas_bi } => {
                dto.q_meas_bi = q_meas_bi.clone();
            }
            SensorTelemetryData::Magnetometer { b_meas_b_t } => {
                dto.b_meas_b_t = b_meas_b_t.clone();
            }
            SensorTelemetryData::SunSensor { sun_meas_b } => {
                dto.sun_meas_b = sun_meas_b.clone();
            }
            SensorTelemetryData::Orbit {
                r_meas_i_km,
                v_meas_i_km_s,
            } => {
                dto.r_meas_i_km = r_meas_i_km.clone();
                dto.v_meas_i_km_s = v_meas_i_km_s.clone();
            }
        }
        dto
    }
}

/// One guidance mode transition.
#[derive(Debug, Serialize)]
struct ModeTransitionDto {
    /// Transition time, seconds.
    time_s: f64,
    /// Mode name before the transition.
    from_mode: String,
    /// Mode name after the transition.
    to_mode: String,
}

/// One momentum desaturation event.
#[derive(Debug, Serialize)]
struct DesatEventDto {
    /// Desaturation start time, seconds.
    start_time_s: f64,
    /// Desaturation end time, seconds.
    end_time_s: f64,
    /// Total wheel momentum removed, N*m*s.
    delta_momentum_nms: f64,
}

/// Navigation telemetry (one row per control tick, no terminal row;
/// covariance-family channels empty = absent per the frozen convention).
#[derive(Debug, Serialize)]
struct NavDto {
    /// Control tick times, seconds.
    times_s: Vec<f64>,
    /// Estimated body-to-inertial quaternion per tick.
    q_est_bi: Vec<[f64; 4]>,
    /// Estimated body angular rate per tick, rad/s.
    omega_est_b_rad_s: Vec<[f64; 3]>,
    /// Estimated gyro bias per tick, rad/s (empty = absent).
    bias_est_rad_s: Vec<[f64; 3]>,
    /// Error-state covariance diagonal per tick (empty = absent).
    cov_diag: Vec<[f64; 6]>,
    /// True attitude error per tick, rad (empty = absent).
    attitude_err_rad: Vec<[f64; 3]>,
    /// Normalized estimation error squared per tick (empty = absent).
    nees: Vec<f64>,
    /// Number of sensor dropouts over the run.
    dropout_count: usize,
}

/// Full ADCS component response body.
#[derive(Debug, Serialize)]
struct AdcsResponseDto {
    /// Master determinism seed the run used.
    seed: u64,
    /// Final simulation time, seconds.
    t_final_s: f64,
    /// Terminal attitude-block convenience state, the suffix of the canonical
    /// flat layout: `[q(4), omega(3), h_wheels(N), delta_gimbals(M)]`.
    /// K6 (frozen convention 7): the translational r/v (and mass) prefix was
    /// deleted; authoritative absolute state lives only on the run trace.
    final_attitude_flat: Vec<f64>,
    /// Number of control ticks run (the nav telemetry row count).
    tick_count: usize,
    /// Telemetry channels.
    telemetry: TelemetryDto,
    /// Guidance mode transitions.
    mode_transitions: Vec<ModeTransitionDto>,
    /// Momentum desaturation events.
    desat_events: Vec<DesatEventDto>,
    /// Navigation telemetry.
    nav: NavDto,
    /// Raw per-sensor measurement telemetry, one entry per configured
    /// sensor (empty = no sensors configured).
    sensors: Vec<SensorDto>,
}

/// Shape a closed-loop AOCS component response into a nested output.
///
/// The JSON body carries the full telemetry SoA plus the per-sensor raw
/// measurement channels (`sensors`, JSON body ONLY — sensor rows sit on
/// per-sensor due-tick grids, not the telemetry sample grid, so they never
/// join the ndjson rows); the ndjson rows carry one object per telemetry
/// sample with the required channels (`i`, `t`, `q_true`, `omega_true`,
/// `q_ref`) plus each optional channel (`omega_ref`, `torque_cmd`,
/// `torque_achieved`, `mtq_dipole_cmd`, `wheel_momentum`, `wheel_torque`)
/// ONLY when it is present (frozen empty-equals-absent convention).
/// Per-wheel momentum and torque rows carry `wheel_count` values sliced
/// from the sample-major flat channels.
pub fn build_adcs_output(response: AocsComponentRunResponse) -> Result<OperationOutput, CliError> {
    let telemetry = &response.telemetry;
    let wheel_count = telemetry.wheel_count;

    let mut rows: Vec<Value> = Vec::with_capacity(telemetry.times_s.len());
    for (i, &t) in telemetry.times_s.iter().enumerate() {
        let mut row = json!({
            "i": i,
            "t": t,
            "q_true": telemetry.q_true_bi[i],
            "omega_true": telemetry.omega_true_b_rad_s[i],
            "q_ref": telemetry.q_ref_bi[i],
        });
        let fields = row.as_object_mut().expect("row is a JSON object");
        if !telemetry.omega_ref_b_rad_s.is_empty() {
            fields.insert("omega_ref".into(), json!(telemetry.omega_ref_b_rad_s[i]));
        }
        if !telemetry.torque_cmd_b_nm.is_empty() {
            fields.insert("torque_cmd".into(), json!(telemetry.torque_cmd_b_nm[i]));
        }
        if !telemetry.torque_achieved_b_nm.is_empty() {
            fields.insert(
                "torque_achieved".into(),
                json!(telemetry.torque_achieved_b_nm[i]),
            );
        }
        if !telemetry.mtq_dipole_cmd_b_a_m2.is_empty() {
            fields.insert(
                "mtq_dipole_cmd".into(),
                json!(telemetry.mtq_dipole_cmd_b_a_m2[i]),
            );
        }
        if !telemetry.wheel_momentum_nms.is_empty() {
            let momenta = &telemetry.wheel_momentum_nms[i * wheel_count..(i + 1) * wheel_count];
            fields.insert("wheel_momentum".into(), json!(momenta));
        }
        if !telemetry.wheel_torque_nm.is_empty() {
            let torques = &telemetry.wheel_torque_nm[i * wheel_count..(i + 1) * wheel_count];
            fields.insert("wheel_torque".into(), json!(torques));
        }
        rows.push(row);
    }

    let dto = AdcsResponseDto {
        seed: response.seed,
        t_final_s: response.t_final_s,
        final_attitude_flat: response.final_attitude_flat.clone(),
        tick_count: response.nav.times_s.len(),
        telemetry: TelemetryDto {
            times_s: telemetry.times_s.clone(),
            q_true_bi: telemetry.q_true_bi.clone(),
            q_ref_bi: telemetry.q_ref_bi.clone(),
            omega_true_b_rad_s: telemetry.omega_true_b_rad_s.clone(),
            omega_ref_b_rad_s: telemetry.omega_ref_b_rad_s.clone(),
            torque_cmd_b_nm: telemetry.torque_cmd_b_nm.clone(),
            torque_achieved_b_nm: telemetry.torque_achieved_b_nm.clone(),
            mtq_dipole_cmd_b_a_m2: telemetry.mtq_dipole_cmd_b_a_m2.clone(),
            wheel_count,
            wheel_momentum_nms: telemetry.wheel_momentum_nms.clone(),
            wheel_torque_nm: telemetry.wheel_torque_nm.clone(),
        },
        mode_transitions: telemetry
            .mode_transitions
            .iter()
            .map(|transition| ModeTransitionDto {
                time_s: transition.time_s,
                from_mode: transition.from_mode.clone(),
                to_mode: transition.to_mode.clone(),
            })
            .collect(),
        desat_events: telemetry
            .desat_events
            .iter()
            .map(|event| DesatEventDto {
                start_time_s: event.start_time_s,
                end_time_s: event.end_time_s,
                delta_momentum_nms: event.delta_momentum_nms,
            })
            .collect(),
        nav: NavDto {
            times_s: response.nav.times_s.clone(),
            q_est_bi: response.nav.q_est_bi.clone(),
            omega_est_b_rad_s: response.nav.omega_est_b_rad_s.clone(),
            bias_est_rad_s: response.nav.bias_est_rad_s.clone(),
            cov_diag: response.nav.cov_diag.clone(),
            attitude_err_rad: response.nav.attitude_err_rad.clone(),
            nees: response.nav.nees.clone(),
            dropout_count: response.nav.dropouts.len(),
        },
        sensors: response.sensors.iter().map(SensorDto::from_core).collect(),
    };

    let json = serde_json::to_value(&dto).map_err(CliError::from)?;
    Ok(OperationOutput {
        json,
        rows: Some(rows),
    })
}

#[cfg(test)]
mod tests {
    use native_core::{
        adcs::{NavTelemetry, SensorKind, SensorTelemetry, SensorTelemetryData},
        analysis::adcs::AdcsTelemetryView,
    };

    use super::*;

    const Q_ID: [f64; 4] = [1.0, 0.0, 0.0, 0.0];

    /// Synthetic two-sample response with EVERY optional channel present:
    /// one wheel, an MTQ command channel, a full covariance-family nav row,
    /// and one sensor of EVERY kind (gyro, star tracker, magnetometer,
    /// sun sensor, orbit) so each kind-specific key family stays pinned.
    fn full_response() -> AocsComponentRunResponse {
        AocsComponentRunResponse {
            telemetry: AdcsTelemetryView {
                times_s: vec![0.0, 1.0],
                q_true_bi: vec![Q_ID; 2],
                q_ref_bi: vec![Q_ID; 2],
                omega_true_b_rad_s: vec![[0.01, 0.0, 0.0]; 2],
                omega_ref_b_rad_s: vec![[0.0; 3]; 2],
                torque_cmd_b_nm: vec![[0.1, 0.0, 0.0]; 2],
                torque_achieved_b_nm: vec![[0.1, 0.0, 0.0]; 2],
                mtq_dipole_cmd_b_a_m2: vec![[5.0, -2.0, 0.5]; 2],
                wheel_count: 1,
                wheel_momentum_nms: vec![0.5, 0.6],
                wheel_torque_nm: vec![0.05, 0.06],
                mode_transitions: vec![],
                desat_events: vec![],
            },
            final_attitude_flat: vec![1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.5],
            t_final_s: 1.0,
            seed: 7,
            nav: NavTelemetry {
                times_s: vec![0.0],
                q_est_bi: vec![Q_ID],
                omega_est_b_rad_s: vec![[0.01, 0.0, 0.0]],
                bias_est_rad_s: vec![[1.0e-5, 0.0, 0.0]],
                cov_diag: vec![[1.0e-6; 6]],
                attitude_err_rad: vec![[1.0e-3, 0.0, 0.0]],
                nees: vec![6.0],
                update_records: vec![],
                dropouts: vec![],
            },
            sensors: vec![
                SensorTelemetry {
                    id: "imu".to_string(),
                    kind: SensorKind::Gyro,
                    times_s: vec![0.0],
                    valid: vec![true],
                    data: SensorTelemetryData::Gyro {
                        omega_meas_b_rad_s: vec![[0.011, 0.0, 0.0]],
                    },
                },
                SensorTelemetry {
                    id: "st".to_string(),
                    kind: SensorKind::StarTracker,
                    times_s: vec![0.0],
                    valid: vec![false],
                    data: SensorTelemetryData::StarTracker {
                        q_meas_bi: vec![Q_ID],
                    },
                },
                SensorTelemetry {
                    id: "mag".to_string(),
                    kind: SensorKind::Magnetometer,
                    times_s: vec![0.0],
                    valid: vec![true],
                    data: SensorTelemetryData::Magnetometer {
                        b_meas_b_t: vec![[2.5e-5, -1.0e-5, 3.0e-6]],
                    },
                },
                SensorTelemetry {
                    id: "css".to_string(),
                    kind: SensorKind::SunSensor,
                    times_s: vec![0.0],
                    valid: vec![false],
                    data: SensorTelemetryData::SunSensor {
                        sun_meas_b: vec![[0.0, 0.0, 0.0]],
                    },
                },
                SensorTelemetry {
                    id: "orbit_knowledge".to_string(),
                    kind: SensorKind::Orbit,
                    times_s: vec![0.0],
                    valid: vec![true],
                    data: SensorTelemetryData::Orbit {
                        r_meas_i_km: vec![[7000.0, 0.0, 0.0]],
                        v_meas_i_km_s: vec![[0.0, 7.5, 0.0]],
                    },
                },
            ],
        }
    }

    /// Sorted key list of a JSON object.
    fn sorted_keys(value: &Value) -> Vec<&str> {
        let mut keys: Vec<&str> = value
            .as_object()
            .expect("JSON object")
            .keys()
            .map(String::as_str)
            .collect();
        keys.sort_unstable();
        keys
    }

    /// PINNED body/telemetry/sensor JSON keys (frozen transport contract):
    /// additive fields require updating these pins DELIBERATELY.
    #[test]
    fn response_body_keys_are_pinned() {
        let output = build_adcs_output(full_response()).expect("synthetic response shapes");
        let body = &output.json;

        let mut expected_body = vec![
            "seed",
            "t_final_s",
            "final_attitude_flat",
            "tick_count",
            "telemetry",
            "mode_transitions",
            "desat_events",
            "nav",
            "sensors",
        ];
        expected_body.sort_unstable();
        assert_eq!(sorted_keys(body), expected_body);

        let mut expected_telemetry = vec![
            "times_s",
            "q_true_bi",
            "q_ref_bi",
            "omega_true_b_rad_s",
            "omega_ref_b_rad_s",
            "torque_cmd_b_nm",
            "torque_achieved_b_nm",
            "mtq_dipole_cmd_b_a_m2",
            "wheel_count",
            "wheel_momentum_nms",
            "wheel_torque_nm",
        ];
        expected_telemetry.sort_unstable();
        assert_eq!(sorted_keys(&body["telemetry"]), expected_telemetry);

        let mut expected_nav = vec![
            "times_s",
            "q_est_bi",
            "omega_est_b_rad_s",
            "bias_est_rad_s",
            "cov_diag",
            "attitude_err_rad",
            "nees",
            "dropout_count",
        ];
        expected_nav.sort_unstable();
        assert_eq!(sorted_keys(&body["nav"]), expected_nav);
    }

    /// PINNED sensors-block keys and frozen kind strings: the common keys
    /// (`id`, `kind`, `times_s`, `valid`) plus EXACTLY the kind-specific
    /// measurement arrays present for that kind.
    #[test]
    fn sensor_block_keys_and_kind_strings_are_pinned() {
        let output = build_adcs_output(full_response()).expect("synthetic response shapes");
        let sensors = output.json["sensors"].as_array().expect("sensors array");
        assert_eq!(sensors.len(), 5);

        let gyro = &sensors[0];
        assert_eq!(gyro["id"], "imu");
        assert_eq!(gyro["kind"], "gyro");
        let mut expected_gyro = vec!["id", "kind", "times_s", "valid", "omega_meas_b_rad_s"];
        expected_gyro.sort_unstable();
        assert_eq!(sorted_keys(gyro), expected_gyro);
        assert_eq!(gyro["valid"], json!([true]));
        assert_eq!(gyro["omega_meas_b_rad_s"], json!([[0.011, 0.0, 0.0]]));

        let star = &sensors[1];
        assert_eq!(star["id"], "st");
        assert_eq!(star["kind"], "star_tracker");
        let mut expected_star = vec!["id", "kind", "times_s", "valid", "q_meas_bi"];
        expected_star.sort_unstable();
        assert_eq!(sorted_keys(star), expected_star);
        assert_eq!(star["valid"], json!([false]));

        let mag = &sensors[2];
        assert_eq!(mag["id"], "mag");
        assert_eq!(mag["kind"], "magnetometer");
        let mut expected_mag = vec!["id", "kind", "times_s", "valid", "b_meas_b_t"];
        expected_mag.sort_unstable();
        assert_eq!(sorted_keys(mag), expected_mag);
        assert_eq!(mag["b_meas_b_t"], json!([[2.5e-5, -1.0e-5, 3.0e-6]]));

        let sun = &sensors[3];
        assert_eq!(sun["id"], "css");
        assert_eq!(sun["kind"], "sun_sensor");
        let mut expected_sun = vec!["id", "kind", "times_s", "valid", "sun_meas_b"];
        expected_sun.sort_unstable();
        assert_eq!(sorted_keys(sun), expected_sun);
        assert_eq!(sun["valid"], json!([false]));
        assert_eq!(sun["sun_meas_b"], json!([[0.0, 0.0, 0.0]]));

        let orbit = &sensors[4];
        assert_eq!(orbit["id"], "orbit_knowledge");
        assert_eq!(orbit["kind"], "orbit");
        let mut expected_orbit = vec![
            "id",
            "kind",
            "times_s",
            "valid",
            "r_meas_i_km",
            "v_meas_i_km_s",
        ];
        expected_orbit.sort_unstable();
        assert_eq!(sorted_keys(orbit), expected_orbit);
        assert_eq!(orbit["r_meas_i_km"], json!([[7000.0, 0.0, 0.0]]));
        assert_eq!(orbit["v_meas_i_km_s"], json!([[0.0, 7.5, 0.0]]));
    }

    /// PINNED ndjson row keys: the required channels always, every optional
    /// channel (including `mtq_dipole_cmd`) when present — and absent
    /// optional channels leave NO row keys behind.
    #[test]
    fn row_keys_are_pinned_and_follow_empty_equals_absent() {
        let output = build_adcs_output(full_response()).expect("synthetic response shapes");
        let rows = output.rows.as_ref().expect("rows present");
        assert_eq!(rows.len(), 2);
        let mut expected_row = vec![
            "i",
            "t",
            "q_true",
            "omega_true",
            "q_ref",
            "omega_ref",
            "torque_cmd",
            "torque_achieved",
            "mtq_dipole_cmd",
            "wheel_momentum",
            "wheel_torque",
        ];
        expected_row.sort_unstable();
        assert_eq!(sorted_keys(&rows[0]), expected_row);
        assert_eq!(rows[1]["mtq_dipole_cmd"], json!([5.0, -2.0, 0.5]));

        // A response with every optional channel absent keeps only the
        // required row keys and serializes `sensors` as [].
        let mut minimal = full_response();
        minimal.telemetry.omega_ref_b_rad_s = Vec::new();
        minimal.telemetry.torque_cmd_b_nm = Vec::new();
        minimal.telemetry.torque_achieved_b_nm = Vec::new();
        minimal.telemetry.mtq_dipole_cmd_b_a_m2 = Vec::new();
        minimal.telemetry.wheel_count = 0;
        minimal.telemetry.wheel_momentum_nms = Vec::new();
        minimal.telemetry.wheel_torque_nm = Vec::new();
        minimal.sensors = Vec::new();
        let output = build_adcs_output(minimal).expect("minimal response shapes");
        let rows = output.rows.as_ref().expect("rows present");
        let mut expected_minimal = vec!["i", "t", "q_true", "omega_true", "q_ref"];
        expected_minimal.sort_unstable();
        assert_eq!(sorted_keys(&rows[0]), expected_minimal);
        assert_eq!(output.json["sensors"], json!([]));
    }
}
