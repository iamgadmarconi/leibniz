//! The comms analysis operations: `comms-link-budget`, `comms-contacts`,
//! and `comms-schedule`.
//!
//! Recipe (mirrors `operations/analysis.rs`): deserialize the envelope
//! spec into the mirror DTO, lower the shared propagation/RF/terminal
//! blocks through validated core constructors, dispatch the appropriate
//! link/contact/scheduling service, then shape the result into
//! [`OperationOutput`].
//!
//! FROZEN deg-in convention: angles are degrees at the DTO boundary and
//! radians in core (the lowering here converts). Link direction is frozen:
//! uplink = ground to space, downlink = space to ground; the link's
//! transmitter/receiver names resolve on the direction-appropriate ends.
//! Margin sign is frozen: `margin_db = achieved - required`, and the link
//! closes iff `margin_db >= closure_threshold_db`.
//!
//! `comms-contacts` supports station mode and relay mode. Station mode
//! can carry optional attitude telemetry; relay mode stays ideal-pointing
//! in v1. `comms-schedule` computes pairwise direct spacecraft-to-ground
//! opportunities and schedules them greedily against ground-terminal
//! antenna capacity.
//!
//! The operations resolve real body rotations (station geometry), so they
//! require a full SPICE backend; the analytic `NullSpice` backend is
//! rejected up front with an actionable message.

use std::sync::Arc;

use native_core::{
    analysis::{
        access::{AccessConfig, AccessConstraint, AccessPass, OcclusionConstraint, StateProvider},
        adcs::{AttitudeSource, TelemetryAttitudeSource},
        budget::SampleGrid,
        comms::{AchievedContactReport, PairStatus, achieved_vs_geometric},
        coverage::GroundStationSpec,
    },
    comms::{
        AcmConfig, CommsInputBudget, ContactBatchItem, ContactBatchItemResult, ContactBatchService,
        ContactBatchShape, ContactRequest, ContactResult, ContactSamplePoint, ContactScheduler,
        ContactService, CrosslinkSamplePoint, DopplerTrackableConstraint, GainPattern,
        GreedyPriorityScheduler, GroundTerminalSpec, LinkAnalysisService, LinkBudgetRequest,
        LinkDirection, LinkEnd, LinkSpec, ModemConfig, RejectedOpportunity, RelayContactRequest,
        RelayContactResult, RelayContactService, RelayEndToEndSample, RelayLegContact, RelayPath,
        Schedule, ScheduleMetrics, ScheduledContact, StationCapacity, TrackingLimits,
        link::{LinkBudgetSamplePoint, LinkBudgetSeries},
    },
    dynamics::trajectory::Trajectory,
    environment::rf::{RainPolarization, RfPropagationConfig},
    mission::{
        comms::{
            AntennaSpec, CommsSubsystem, Polarization, ReceiverNoise, ReceiverSpec,
            TransmitterSpec, TransponderSpec,
        },
        scenario::BodyRegistryKey,
    },
    runtime::context::Context,
};
use serde::Serialize;
use serde_json::{Value, json};

use crate::{
    dto::{
        analysis::AccessConstraintDto,
        comms::{
            AcmDto, AntennaDto, AttitudeTelemetryDto, CommsContactsDto, CommsLinkBudgetDto,
            CommsScheduleDto, CommsSubsystemDto, GainPatternDto, GroundTerminalDto,
            LinkDirectionDto, LinkSelectionDto, ModemDto, PolarizationDto, RainPolarizationDto,
            ReceiverDto, ReceiverNoiseDto, RelayDto, RelayEndDto, RelayLegDto, RfPropagationDto,
            ScheduleSpacecraftDto, TrackingLimitsDto, TransmitterDto, TransponderDto,
        },
    },
    error::{CliError, deserialize_spec},
    operations::analysis::{
        GroundedEndpoint, LoweredAccessConstraint, absolute_trajectory_span,
        access_config_into_core, check_grounded_endpoint_blocker, lower_access_constraint,
        resolve_lowered_constraint_into_core, run_lowered_simulation_trajectory,
    },
    registry::{Backend, OperationOutput, OutputProjection},
    translate::{LoweredAnalysisSimulation, analysis_simulation_into_core},
};

mod contacts;
mod examples;
mod link_budget;
mod lowering;
mod output;
mod schedule;
mod validation;

pub use contacts::run_comms_contacts;
use contacts::run_comms_contacts_with_projection;
pub use examples::example;
pub use link_budget::run_comms_link_budget;
use link_budget::run_comms_link_budget_with_projection;
pub use output::{
    ContactRowDto, ContactSampleRowDto, LinkBudgetRowDto, LostIntervalRowDto,
    RelayLegContactRowDto, RelayLegSampleRowDto, RelayPathContactRowDto, RelayPathSampleRowDto,
};
use schedule::run_comms_schedule_with_projection;
pub use schedule::{RejectedOpportunityRowDto, ScheduledContactRowDto};
pub use validation::validate;

// ── Dispatch entry point ──────────────────────────────────────────────────────

/// Route a comms operation by name.
pub fn run(
    operation: &str,
    spec: Value,
    ctx: Context<'_>,
    backend: Backend,
) -> Result<OperationOutput, CliError> {
    run_with_projection(
        operation,
        spec,
        ctx,
        backend,
        OutputProjection::CanonicalJson,
    )
}

/// Route a comms operation while constructing only the selected output.
pub(crate) fn run_with_projection(
    operation: &str,
    spec: Value,
    ctx: Context<'_>,
    backend: Backend,
    projection: OutputProjection,
) -> Result<OperationOutput, CliError> {
    match operation {
        "comms-link-budget" => {
            run_comms_link_budget_with_projection(spec, ctx, backend, projection)
        }
        "comms-contacts" => run_comms_contacts_with_projection(spec, ctx, backend, projection),
        "comms-schedule" => run_comms_schedule_with_projection(spec, ctx, backend, projection),
        other => Err(CliError::unsupported(format!(
            "operation '{other}' is not a comms operation"
        ))),
    }
}

#[cfg(test)]
mod tests {
    use native_core::{
        environment::{bodies::BodyRegistry, spice::SpiceBackend},
        runtime::errors::LeibnizResult,
    };

    use super::{examples::*, lowering::*, output::*, schedule::*, validation::*, *};
    use crate::error::ErrorKind;

    fn combine_projection_outputs(
        mut canonical: OperationOutput,
        rows: OperationOutput,
    ) -> OperationOutput {
        assert!(canonical.rows.is_none());
        assert_eq!(rows.json, json!({ "ok": true }));
        canonical.rows = rows.rows;
        canonical
    }

    /// Analytic backend: identity frames, zero ephemeris. Only used to
    /// exercise the dispatch wildcard (never a real link evaluation).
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

    fn example_spec() -> Value {
        comms_link_budget_example()["spec"].clone()
    }

    #[test]
    fn comms_link_budget_example_validates() {
        validate("comms-link-budget", example_spec())
            .expect("canonical example spec should validate");
    }

    #[test]
    fn validate_rejects_wrong_end_transmitter() {
        // Under direction downlink the transmitter must resolve in the
        // spacecraft subsystem; 'x-up' does not exist there.
        let mut spec = example_spec();
        spec["link"]["transmitter"] = json!("x-up");
        let err = validate("comms-link-budget", spec)
            .expect_err("downlink transmitter must resolve in spacecraft_comms");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/link/transmitter"));
        assert!(
            err.message.contains("x-up"),
            "message must name the element, got: {}",
            err.message
        );
        assert!(
            err.message.contains("downlink"),
            "message must name the direction, got: {}",
            err.message
        );
    }

    #[test]
    fn validate_rejects_bad_numbers() {
        let mut spec = example_spec();
        spec["link"]["bit_rate_bps"] = json!(0.0);
        let err = validate("comms-link-budget", spec).expect_err("zero bit rate must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/link/bit_rate_bps"));

        let mut spec = example_spec();
        spec["sample_step_s"] = json!(0.0);
        let err =
            validate("comms-link-budget", spec).expect_err("zero sample step must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/sample_step_s"));

        let mut spec = example_spec();
        spec["time_span_et_s"] = json!([100.0, 100.0]);
        let err = validate("comms-link-budget", spec)
            .expect_err("start == end time span must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/time_span_et_s"));

        // Degenerate station body radius: zero/negative values would put
        // the site at the body center / antipode with silently wrong
        // geometry, so the core station validation must surface here.
        for bad in [0.0, -6378.137] {
            let mut spec = example_spec();
            spec["ground_terminal"]["station"]["body_radius_km"] = json!(bad);
            let err = validate("comms-link-budget", spec)
                .expect_err("degenerate body radius must be rejected");
            assert_eq!(err.kind, ErrorKind::Validation);
            assert_eq!(err.path.as_deref(), Some("/spec/ground_terminal/station"));
            assert!(
                err.message.contains("body_radius_km"),
                "message should name body_radius_km, got: {}",
                err.message
            );
        }
    }

    #[test]
    fn validate_rejects_bad_pattern_and_chain() {
        // Degenerate Gaussian beamwidth inside the spacecraft chain: the
        // core GainPattern::validate surfaces through the lowering.
        let mut spec = example_spec();
        spec["spacecraft_comms"]["antennas"][0]["pattern"] = json!({
            "type": "gaussian",
            "peak_gain_dbi": 27.0,
            "half_power_beamwidth_deg": 0.0
        });
        let err = validate("comms-link-budget", spec).expect_err("zero beamwidth must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        let path = err.path.as_deref().expect("error should carry a path");
        assert!(
            path.starts_with("/spec/spacecraft_comms"),
            "unexpected path {path}"
        );

        // A ground receiver referencing an absent antenna: the shared
        // validate_rf_chain rules surface through the terminal builders.
        let mut spec = example_spec();
        spec["ground_terminal"]["receivers"][0]["antenna"] = json!("absent");
        let err = validate("comms-link-budget", spec)
            .expect_err("unknown antenna reference must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        let path = err.path.as_deref().expect("error should carry a path");
        assert!(
            path.starts_with("/spec/ground_terminal"),
            "unexpected path {path}"
        );
    }

    #[test]
    fn lowering_converts_degrees_to_radians() {
        let gaussian = gain_pattern_into_core(
            GainPatternDto::Gaussian {
                peak_gain_dbi: 27.0,
                half_power_beamwidth_deg: 4.0,
            },
            "/spec/spacecraft_comms/antennas/0/pattern",
        )
        .expect("gaussian pattern should lower");
        match gaussian {
            GainPattern::Gaussian {
                peak_gain_dbi,
                half_power_beamwidth_rad,
            } => {
                assert_eq!(peak_gain_dbi, 27.0);
                assert!((half_power_beamwidth_rad - 4.0_f64.to_radians()).abs() < 1e-15);
            }
            other => panic!("expected gaussian, got {other:?}"),
        }

        // 180 deg lowers to exactly PI, satisfying the core rule that a
        // tabulated pattern covers to at least PI rad.
        let tabulated = gain_pattern_into_core(
            GainPatternDto::Tabulated {
                points: vec![(0.0, 3.0), (180.0, -20.0)],
            },
            "/spec/spacecraft_comms/antennas/0/pattern",
        )
        .expect("tabulated pattern covering to 180 deg should lower");
        match tabulated {
            GainPattern::Tabulated { points } => {
                assert_eq!(points.len(), 2);
                assert_eq!(points[0], (0.0, 3.0));
                assert!((points[1].0 - std::f64::consts::PI).abs() < 1e-15);
                assert_eq!(points[1].1, -20.0);
            }
            other => panic!("expected tabulated, got {other:?}"),
        }
    }

    /// Build a sample point with a given elevation/mask flag and margin;
    /// the remaining chain terms are irrelevant to the summary logic.
    fn summary_sample(
        t_et_s: f64,
        elevation_rad: f64,
        above_min_elevation: bool,
        margin_db: f64,
    ) -> native_core::comms::link::LinkBudgetSamplePoint {
        native_core::comms::link::LinkBudgetSamplePoint {
            t_et_s,
            azimuth_rad: 0.0,
            elevation_rad,
            range_km: 1000.0,
            range_rate_km_s: 0.0,
            doppler_hz: 0.0,
            doppler_rate_hz_s: 0.0,
            selected_modcod: None,
            achieved_info_rate_bps: None,
            above_min_elevation,
            breakdown: native_core::comms::LinkBudgetBreakdown {
                frequency_hz: 8.425e9,
                bit_rate_bps: 1.0e6,
                range_km: 1000.0,
                tx_off_boresight_rad: 0.0,
                rx_off_boresight_rad: 0.0,
                tx_power_dbw: 13.0,
                tx_line_loss_db: 1.5,
                tx_gain_dbi: 27.0,
                eirp_dbw: 38.5,
                fspl_db: 170.9,
                atmospheric_db: 0.0,
                polarization_db: 0.0,
                rx_gain_dbi: 68.0,
                rx_line_loss_db: 0.2,
                g_over_t_db_k: 54.5,
                cn0_dbhz: 90.0,
                ebn0_db: margin_db + 4.4,
                required_ebn0_db: 4.4,
                margin_db,
            },
        }
    }

    /// The summary must gate on the elevation mask: below-mask samples
    /// (physically not visible, e.g. through-Earth geometry) never count
    /// as closed and never contribute to the margin extrema.
    #[test]
    fn link_budget_summary_gates_on_elevation_mask() {
        let series = LinkBudgetSeries {
            samples: vec![
                summary_sample(0.0, 1.0, true, 3.5),
                summary_sample(60.0, -0.5, false, 80.0),
            ],
        };
        let out = combine_projection_outputs(
            build_link_budget_output(
                LinkDirection::Downlink,
                false,
                &series,
                OutputProjection::CanonicalJson,
            )
            .expect("canonical output should build"),
            build_link_budget_output(
                LinkDirection::Downlink,
                false,
                &series,
                OutputProjection::NdjsonRows,
            )
            .expect("row output should build"),
        );
        assert_eq!(out.json["modem_enabled"], json!(false));
        assert_eq!(out.json["sample_count"], json!(2));
        assert_eq!(out.json["visible_sample_count"], json!(1));
        assert_eq!(out.json["closed_sample_count"], json!(1));
        assert_eq!(out.json["min_margin_db"], json!(3.5));
        assert_eq!(out.json["max_margin_db"], json!(3.5));
        // Rows still carry every sample plus the mask flag so downstream
        // consumers can filter.
        let rows = out.rows.expect("rows should stream");
        assert_eq!(rows.len(), 2);
        assert_eq!(rows[0]["above_min_elevation"], json!(true));
        assert_eq!(rows[1]["above_min_elevation"], json!(false));
        assert_eq!(rows[1]["margin_db"], json!(80.0));

        // A pass that never rises above the mask: zero closed samples and
        // null margin summary (no +/-infinity leakage).
        let none_visible = LinkBudgetSeries {
            samples: vec![summary_sample(0.0, -0.5, false, 80.0)],
        };
        let out = build_link_budget_output(
            LinkDirection::Downlink,
            false,
            &none_visible,
            OutputProjection::CanonicalJson,
        )
        .expect("output should build");
        assert_eq!(out.json["visible_sample_count"], json!(0));
        assert_eq!(out.json["closed_sample_count"], json!(0));
        assert!(out.json["min_margin_db"].is_null());
        assert!(out.json["max_margin_db"].is_null());
    }

    #[test]
    fn unknown_comms_operation_is_unsupported() {
        let spice = NullSpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let err = run("comms-bogus", json!({}), ctx, Backend::Full)
            .expect_err("unknown operation must be unsupported");
        assert_eq!(err.kind, ErrorKind::Unsupported);

        let err =
            validate("comms-bogus", json!({})).expect_err("unknown operation must be unsupported");
        assert_eq!(err.kind, ErrorKind::Unsupported);

        assert!(example("comms-bogus").is_none());
    }

    // ── comms-contacts (C2) ──────────────────────────────────────────────────

    fn contacts_example_spec() -> Value {
        comms_contacts_example()["spec"].clone()
    }

    /// MILESTONE KEY TEST (C2): the canonical `comms-contacts` example —
    /// including the occlusion extra constraint (the C2 constraint-DTO gap
    /// closure) — passes the full validate chain.
    #[test]
    fn comms_contacts_example_validates() {
        validate("comms-contacts", contacts_example_spec())
            .expect("canonical comms-contacts example spec should validate");
    }

    /// Run-time containment guard the structural validate chain cannot see
    /// (C9): with no explicit `time_span_et_s` the run defaults the link
    /// span to the FULL trajectory span, and `ContactRequest::validate`
    /// rejects any span not contained in the attitude time bounds — so the
    /// shipped example's attitude channel must cover the whole propagation
    /// `t_eval_s` grid or every real run of the canonical example fails at
    /// run time (the `roundtrip_examples` auto-test never propagates the
    /// trajectory, so it cannot catch this).
    #[test]
    fn comms_contacts_example_attitude_covers_default_time_span() {
        let spec = contacts_example_spec();
        let dto: CommsContactsDto =
            serde_json::from_value(spec).expect("canonical example spec should deserialize");

        let attitude = dto
            .attitude
            .expect("the canonical example carries the C9 attitude block");
        let source =
            attitude_into_core(attitude, "/spec/attitude").expect("attitude block should lower");
        let (att_start, att_end) = source.time_bounds();

        // The effective span the run would evaluate: the explicit
        // time_span_et_s when present, otherwise the absolute trajectory
        // span — scenario epoch plus the t_eval_s grid ends (the exact
        // absolute_trajectory_span arithmetic for an epoch-anchored grid).
        let (span_start, span_end) = match dto.time_span_et_s {
            Some([start, end]) => (start, end),
            None => {
                let epoch_et_s = dto.propagation.scenario.epoch_et_s.unwrap_or(0.0);
                let options = &comms_contacts_example()["spec"]["propagation"]["options"];
                let t_eval = &options["t_eval_s"];
                (
                    epoch_et_s + t_eval["start"].as_f64().expect("t_eval start"),
                    epoch_et_s + t_eval["stop"].as_f64().expect("t_eval stop"),
                )
            }
        };

        assert!(
            span_start >= att_start && span_end <= att_end,
            "the example's attitude time bounds ({att_start}, {att_end}) must contain the \
             effective link time span ({span_start}, {span_end}): ContactRequest::validate \
             rejects the run otherwise"
        );
    }

    #[test]
    fn comms_contacts_rejects_aggregate_terminal_sample_work_during_lowering() {
        let mut spec = contacts_example_spec();
        spec["time_span_et_s"] = json!([0.0, 600_000.0]);
        spec["sample_step_s"] = json!(1.0);

        let error = validate("comms-contacts", spec)
            .expect_err("attitude-aware contact work must be bounded before terminal lowering");
        assert_eq!(error.path.as_deref(), Some("/spec/ground_terminals"));
        assert!(error.message.contains("aggregate sample work"));
    }

    #[test]
    fn validate_rejects_empty_terminals() {
        let mut spec = contacts_example_spec();
        spec["ground_terminals"] = json!([]);
        let err =
            validate("comms-contacts", spec).expect_err("empty ground_terminals must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/ground_terminals"));
    }

    /// Per-terminal link-end resolution: with two terminals where only the
    /// second lacks the named receiver, the error is anchored at the second
    /// terminal's index and names the element, the terminal's station id,
    /// and the direction.
    #[test]
    fn validate_rejects_wrong_end_per_terminal() {
        let mut spec = contacts_example_spec();
        let mut second = spec["ground_terminals"][0].clone();
        second["station"]["id"] = json!("dss-43");
        second["receivers"][0]["name"] = json!("other-rx");
        spec["ground_terminals"]
            .as_array_mut()
            .expect("ground_terminals should be an array")
            .push(second);
        let err = validate("comms-contacts", spec)
            .expect_err("second terminal lacking the named receiver must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/ground_terminals/1"));
        assert!(
            err.message.contains("x-down"),
            "message must name the receiver, got: {}",
            err.message
        );
        assert!(
            err.message.contains("dss-43"),
            "message must name the terminal's station id, got: {}",
            err.message
        );
        assert!(
            err.message.contains("downlink"),
            "message must name the direction, got: {}",
            err.message
        );
    }

    /// The closure threshold must be finite. JSON cannot encode a NaN
    /// literal (serde rejects it before any domain check can run), so the
    /// guard `validate` runs is exercised directly with Rust-side NaN /
    /// infinities.
    #[test]
    fn validate_rejects_bad_threshold() {
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let err = validate_closure_threshold(bad)
                .expect_err("non-finite closure_threshold_db must be rejected");
            assert_eq!(err.kind, ErrorKind::Validation);
            assert_eq!(err.path.as_deref(), Some("/spec/closure_threshold_db"));
            assert!(
                err.message.contains("closure_threshold_db"),
                "message must name the field, got: {}",
                err.message
            );
        }
        validate_closure_threshold(3.0).expect("finite threshold must be accepted");
        validate_closure_threshold(0.0).expect("the serde default threshold must be accepted");
        validate_closure_threshold(-2.5).expect("negative finite thresholds are allowed");
    }

    #[test]
    fn validate_rejects_bad_extra_constraint() {
        // The trivially-true empty occluder list is core/bindings-only; the
        // JSON surface requires an explicit list.
        let mut spec = contacts_example_spec();
        spec["extra_constraints"] = json!([{ "type": "occlusion", "bodies": [] }]);
        let err =
            validate("comms-contacts", spec).expect_err("empty occluder list must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        let path = err.path.as_deref().expect("error should carry a path");
        assert!(
            path.starts_with("/spec/extra_constraints/0"),
            "unexpected path {path}"
        );

        // A canonical unknown identity is structurally valid; catalog
        // membership is resolved against the caller's runtime context.
        let mut spec = contacts_example_spec();
        spec["extra_constraints"] = json!([{ "type": "occlusion", "bodies": ["krypton"] }]);
        validate("comms-contacts", spec).expect("static validation has no catalog context");
        let spice = NullSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let id = BodyRegistryKey::new("krypton").expect("identity should canonicalize");
        let err = OcclusionConstraint::validate_bodies_in(&[id], &ctx)
            .map(|_| ())
            .expect_err("runtime context does not contain krypton");
        assert!(
            err.to_string().contains("krypton"),
            "message must name the unknown body, got: {err}"
        );
    }

    /// Duplicate station ids make every row and the per-station summary
    /// ambiguous (rows are attributed solely by station_id), so validate
    /// must reject them — including the default-id-twice form, where both
    /// terminals silently share the `"station"` default.
    #[test]
    fn validate_rejects_duplicate_station_ids() {
        // An unchanged clone: identical RF chain (so link ends resolve) and
        // the identical station id.
        let mut spec = contacts_example_spec();
        let second = spec["ground_terminals"][0].clone();
        spec["ground_terminals"]
            .as_array_mut()
            .expect("ground_terminals should be an array")
            .push(second);
        let err =
            validate("comms-contacts", spec).expect_err("duplicate station ids must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/ground_terminals"));
        assert!(
            err.message.contains("dss-14"),
            "message must name the duplicated id, got: {}",
            err.message
        );

        // Two terminals both omitting the id collide on the "station"
        // default.
        let mut spec = contacts_example_spec();
        let mut first = spec["ground_terminals"][0].clone();
        first["station"]
            .as_object_mut()
            .expect("station should be an object")
            .remove("id");
        let mut second = first.clone();
        second["station"]["lat_deg"] = json!(-35.4);
        spec["ground_terminals"] = json!([first, second]);
        let err = validate("comms-contacts", spec)
            .expect_err("two default-id terminals must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/ground_terminals"));
        assert!(
            err.message.contains("station"),
            "message must name the duplicated default id, got: {}",
            err.message
        );

        // Distinct ids on otherwise identical terminals stay accepted.
        let mut spec = contacts_example_spec();
        let mut second = spec["ground_terminals"][0].clone();
        second["station"]["id"] = json!("dss-43");
        spec["ground_terminals"]
            .as_array_mut()
            .expect("ground_terminals should be an array")
            .push(second);
        validate("comms-contacts", spec).expect("distinct station ids must validate");
    }

    /// A zero-altitude station may touch its own body's blocking sphere, while
    /// a positive skimming altitude may not strictly contain the station.
    #[test]
    fn validate_allows_surface_station_occluder_but_rejects_inside_skimming_sphere() {
        let mut spec = contacts_example_spec();
        spec["ground_terminals"][0]["station"]["alt_km"] = json!(0.0);
        validate("comms-contacts", spec.clone())
            .expect("static validation has no catalog context for blocker validation");
        let dto: CommsContactsDto =
            serde_json::from_value(spec).expect("contact spec should deserialize");
        let terminals: Vec<GroundTerminalSpec> = dto
            .ground_terminals
            .into_iter()
            .enumerate()
            .map(|(i, terminal)| {
                ground_terminal_into_core(terminal, &format!("/spec/ground_terminals/{i}"))
            })
            .collect::<Result<_, _>>()
            .expect("terminals should lower");
        let constraints: Vec<LoweredAccessConstraint> = dto
            .extra_constraints
            .into_iter()
            .enumerate()
            .map(|(i, constraint)| {
                lower_access_constraint(constraint, &format!("/spec/extra_constraints/{i}"))
            })
            .collect::<Result<_, _>>()
            .expect("constraints should lower");
        let spice = NullSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        check_terminal_blockers(&terminals, &constraints, &ctx)
            .expect("zero-altitude station may touch its same-body occluder");

        let inside_constraint = lower_access_constraint(
            serde_json::from_value(json!({
                "type": "occlusion",
                "bodies": ["earth"],
                "skimming_altitude_km": 0.5
            }))
            .expect("inside-sphere fixture should deserialize"),
            "/spec/extra_constraints/0",
        )
        .expect("inside-sphere fixture should lower");
        let err = check_terminal_blockers(&terminals, &[inside_constraint], &ctx)
            .expect_err("station inside a skimming sphere must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/extra_constraints/0"));
        assert!(
            err.message.contains("blocking"),
            "message must explain the blocking sphere, got: {}",
            err.message
        );
        assert!(
            err.message.contains("dss-14"),
            "message must name the contained station, got: {}",
            err.message
        );

        // Control: without the same-body occluder the zero-altitude station
        // is fine.
        let mut spec = contacts_example_spec();
        spec["ground_terminals"][0]["station"]["alt_km"] = json!(0.0);
        spec["extra_constraints"] = json!([]);
        validate("comms-contacts", spec)
            .expect("a zero-altitude station without a same-body occluder must validate");
    }

    fn synthetic_window(start: f64, end: f64, max_elevation_rad: Option<f64>) -> AccessPass {
        AccessPass::new(
            native_core::analysis::interval::EphemerisInterval::new(start, end).unwrap(),
            Some(
                native_core::analysis::access::AccessCharacterization::new(
                    0.5 * (start + end),
                    1234.5,
                    max_elevation_rad,
                )
                .unwrap(),
            ),
        )
        .unwrap()
    }

    fn synthetic_sample(t_et_s: f64, margin_db: f64) -> ContactSamplePoint {
        ContactSamplePoint {
            t_et_s,
            azimuth_rad: 1.25,
            elevation_rad: 0.5,
            range_km: 900.0,
            range_rate_km_s: -3.2,
            doppler_hz: 89_900.0,
            doppler_rate_hz_s: 0.0,
            selected_modcod: None,
            achieved_info_rate_bps: None,
            margin_db,
            // Deliberately nonzero so the row-shaping tests prove the C3
            // passthrough (0.0 would be indistinguishable from a dropped
            // field defaulting).
            atmospheric_db: 0.75,
            off_boresight_rad: None,
            pointing_loss_db: None,
            above_min_elevation: true,
        }
    }

    /// Wrap a synthetic result as attitude-free per-station builder input.
    fn station_data(station_id: &str, result: ContactResult) -> StationContactData {
        StationContactData {
            station_id: station_id.to_string(),
            result,
            attitude: None,
        }
    }

    /// Output shaping from synthetic per-terminal results: row order is
    /// per-terminal (contacts in window order, then samples in time order),
    /// rows carry `kind` discriminators and station-id tags, the top json
    /// carries totals plus the per-station summary, and an absent maximum
    /// elevation omits the key entirely.
    #[test]
    fn contacts_output_orders_and_counts_rows() {
        let station_results = vec![
            station_data(
                "dss-14",
                ContactResult {
                    windows: vec![
                        synthetic_window(100.0, 220.0, Some(0.9)),
                        synthetic_window(300.0, 360.0, None),
                    ],
                    series: vec![synthetic_sample(100.0, 3.5), synthetic_sample(160.0, 4.1)],
                },
            ),
            station_data(
                "dss-43",
                ContactResult {
                    windows: vec![synthetic_window(400.0, 700.0, None)],
                    // A below-mask sample: the free-space margin is still a
                    // finite number, so the row MUST carry the mask flag for
                    // consumers to discard it.
                    series: vec![ContactSamplePoint {
                        elevation_rad: -0.2,
                        above_min_elevation: false,
                        ..synthetic_sample(400.0, -1.0)
                    }],
                },
            ),
        ];
        let out = combine_projection_outputs(
            build_comms_contacts_output(
                LinkDirection::Downlink,
                false,
                false,
                false,
                &station_results,
                OutputProjection::CanonicalJson,
            )
            .expect("canonical output should build"),
            build_comms_contacts_output(
                LinkDirection::Downlink,
                false,
                false,
                false,
                &station_results,
                OutputProjection::NdjsonRows,
            )
            .expect("row output should build"),
        );

        assert_eq!(out.json["ok"], json!(true));
        assert_eq!(out.json["operation"], json!("comms-contacts"));
        assert_eq!(out.json["direction"], json!("downlink"));
        assert_eq!(out.json["modem_enabled"], json!(false));
        assert_eq!(out.json["tracking_limits_enabled"], json!(false));
        assert_eq!(out.json["station_count"], json!(2));
        assert_eq!(out.json["contact_count"], json!(3));
        assert_eq!(out.json["sample_count"], json!(3));

        let stations = out.json["stations"].as_array().expect("stations array");
        assert_eq!(stations.len(), 2);
        assert_eq!(stations[0]["station_id"], json!("dss-14"));
        assert_eq!(stations[0]["contact_count"], json!(2));
        // total_contact_duration_s sums the station's window durations.
        assert_eq!(stations[0]["total_contact_duration_s"], json!(180.0));
        assert_eq!(stations[1]["station_id"], json!("dss-43"));
        assert_eq!(stations[1]["contact_count"], json!(1));
        assert_eq!(stations[1]["total_contact_duration_s"], json!(300.0));

        // Row order: station A contacts, station A samples, station B
        // contacts, station B samples — discriminated by `kind`.
        let rows = out.rows.expect("rows should stream");
        assert_eq!(rows.len(), 6);
        let kinds: Vec<&str> = rows
            .iter()
            .map(|r| r["kind"].as_str().expect("kind should be a string"))
            .collect();
        assert_eq!(
            kinds,
            [
                "contact", "contact", "sample", "sample", "contact", "sample"
            ]
        );
        let station_ids: Vec<&str> = rows
            .iter()
            .map(|r| r["station_id"].as_str().expect("station_id string"))
            .collect();
        assert_eq!(
            station_ids,
            ["dss-14", "dss-14", "dss-14", "dss-14", "dss-43", "dss-43"]
        );

        // Contact rows mirror the window fields; a populated max elevation
        // serializes, an absent one omits the key entirely.
        assert_eq!(rows[0]["start_epoch_et_s"], json!(100.0));
        assert_eq!(rows[0]["end_epoch_et_s"], json!(220.0));
        assert_eq!(rows[0]["duration_s"], json!(120.0));
        assert_eq!(rows[0]["tca_epoch_et_s"], json!(160.0));
        assert_eq!(rows[0]["tca_range_km"], json!(1234.5));
        assert_eq!(rows[0]["max_elevation_rad"], json!(0.9));
        assert!(
            rows[1].get("max_elevation_rad").is_none(),
            "absent max elevation must omit the key"
        );
        assert!(
            rows[4].get("max_elevation_rad").is_none(),
            "absent max elevation must omit the key"
        );

        // Sample rows carry the geometry / Doppler / margin series plus the
        // mask flag (C1 self-describing-row invariant: a below-mask sample
        // still streams a finite margin, so the flag is the only in-row way
        // to discard nonphysical through-planet geometry).
        assert_eq!(rows[2]["t_et_s"], json!(100.0));
        assert_eq!(rows[2]["azimuth_rad"], json!(1.25));
        assert_eq!(rows[2]["elevation_rad"], json!(0.5));
        assert_eq!(rows[2]["range_km"], json!(900.0));
        assert_eq!(rows[2]["range_rate_km_s"], json!(-3.2));
        assert_eq!(rows[2]["doppler_hz"], json!(89_900.0));
        assert_eq!(rows[2]["margin_db"], json!(3.5));
        assert_eq!(rows[2]["above_min_elevation"], json!(true));
        assert_eq!(rows[5]["margin_db"], json!(-1.0));
        assert_eq!(rows[5]["above_min_elevation"], json!(false));
    }

    // ── rf_propagation (C3) ──────────────────────────────────────────────────

    /// MILESTONE KEY TEST (C3): both canonical examples carry an
    /// `rf_propagation` block (`itu_analytic` on the link budget,
    /// `free_space_only` on contacts, so both surfaces are exercised) and
    /// pass the full validate chain (also auto-covered by
    /// `roundtrip_examples.rs`).
    #[test]
    fn examples_validate_with_rf_propagation() {
        let spec = example_spec();
        assert_eq!(spec["rf_propagation"]["type"], json!("itu_analytic"));
        validate("comms-link-budget", spec)
            .expect("canonical link-budget example with itu_analytic should validate");

        let spec = contacts_example_spec();
        assert_eq!(spec["rf_propagation"]["type"], json!("free_space_only"));
        validate("comms-contacts", spec)
            .expect("canonical contacts example with free_space_only should validate");
    }

    /// An `itu_analytic` block that only sets `rain_rate_mm_h` picks up the
    /// serde defaults for everything else: water 7.5 g/m^3, exceedance
    /// 0.01 percent, height 4.0 km, circular polarization.
    #[test]
    fn rf_propagation_defaults_apply() {
        let dto: RfPropagationDto = serde_json::from_value(json!({
            "type": "itu_analytic",
            "rain_rate_mm_h": 12.0
        }))
        .expect("partial itu_analytic block should deserialize with defaults");
        assert_eq!(
            rf_propagation_into_core(Some(dto)),
            RfPropagationConfig::ItuAnalytic {
                water_vapor_density_g_m3: 7.5,
                rain_rate_mm_h: 12.0,
                rain_exceedance_percent: 0.01,
                rain_height_km: 4.0,
                rain_polarization: RainPolarization::Circular,
            }
        );
    }

    /// An omitted `rf_propagation` key keeps the C1/C2 behavior: the spec
    /// still validates and the lowering yields exactly `FreeSpaceOnly`
    /// (as does an explicit `free_space_only` block).
    #[test]
    fn omitted_block_lowers_to_free_space() {
        let mut spec = example_spec();
        spec.as_object_mut()
            .expect("spec should be an object")
            .remove("rf_propagation");
        let dto: CommsLinkBudgetDto = serde_json::from_value(spec.clone())
            .expect("spec without rf_propagation should deserialize");
        assert!(dto.rf_propagation.is_none());
        assert_eq!(
            rf_propagation_into_core(dto.rf_propagation),
            RfPropagationConfig::FreeSpaceOnly
        );
        validate("comms-link-budget", spec).expect("spec without rf_propagation should validate");

        // Explicit free_space_only lowers identically to the omitted form.
        assert_eq!(
            rf_propagation_into_core(Some(RfPropagationDto::FreeSpaceOnly)),
            RfPropagationConfig::FreeSpaceOnly
        );
    }

    /// Out-of-window `itu_analytic` numbers are rejected at validate time
    /// with the core message (naming the field) anchored at
    /// `/spec/rf_propagation`.
    #[test]
    fn validate_rejects_bad_rf_config() {
        let cases = [
            ("water_vapor_density_g_m3", json!(-1.0)),
            ("rain_exceedance_percent", json!(0.0)),
        ];
        for (field, bad) in cases {
            let mut spec = example_spec();
            spec["rf_propagation"][field] = bad;
            let err = validate("comms-link-budget", spec)
                .expect_err("out-of-window rf_propagation numbers must be rejected");
            assert_eq!(err.kind, ErrorKind::Validation);
            assert_eq!(err.path.as_deref(), Some("/spec/rf_propagation"));
            assert!(
                err.message.contains(field),
                "message must name {field}, got: {}",
                err.message
            );
        }
    }

    /// A transmitter carrier outside the `itu_analytic` frequency-validity
    /// windows is rejected at validate time (the carrier is resolvable
    /// from the link ends without any `Context`), anchored at
    /// `/spec/rf_propagation`: 94 GHz violates the gaseous 1-57 GHz
    /// window; 45 GHz violates the rain 1-40 GHz window while the
    /// example's rain rate (5 mm/h) is active but passes once the rain
    /// term is disabled; `free_space_only` imposes no window at all.
    #[test]
    fn validate_rejects_out_of_window_carrier() {
        let carrier_cases = [
            (94.0e9, "gaseous model validity window"),
            (45.0e9, "rain model validity window"),
        ];
        for (carrier_hz, needle) in carrier_cases {
            let mut spec = example_spec();
            spec["spacecraft_comms"]["transmitters"][0]["frequency_hz"] = json!(carrier_hz);
            let err = validate("comms-link-budget", spec)
                .expect_err("out-of-window itu_analytic carrier must be rejected");
            assert_eq!(err.kind, ErrorKind::Validation);
            assert_eq!(err.path.as_deref(), Some("/spec/rf_propagation"));
            assert!(
                err.message.contains(needle),
                "message must contain '{needle}', got: {}",
                err.message
            );
        }

        // Rain disabled: 45 GHz sits inside the gaseous-only window.
        let mut spec = example_spec();
        spec["spacecraft_comms"]["transmitters"][0]["frequency_hz"] = json!(45.0e9);
        spec["rf_propagation"]["rain_rate_mm_h"] = json!(0.0);
        validate("comms-link-budget", spec).expect("gaseous-only 45 GHz carrier should validate");

        // free_space_only imposes no carrier window (94 GHz W-band ok).
        let mut spec = example_spec();
        spec["spacecraft_comms"]["transmitters"][0]["frequency_hz"] = json!(94.0e9);
        spec["rf_propagation"] = json!({ "type": "free_space_only" });
        validate("comms-link-budget", spec)
            .expect("free_space_only imposes no carrier validity window");

        // The contacts surface runs the same check per resolved carrier.
        let mut spec = contacts_example_spec();
        spec["spacecraft_comms"]["transmitters"][0]["frequency_hz"] = json!(94.0e9);
        spec["rf_propagation"] = json!({ "type": "itu_analytic" });
        let err = validate("comms-contacts", spec)
            .expect_err("out-of-window contacts carrier must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/rf_propagation"));
        assert!(
            err.message.contains("gaseous model validity window"),
            "message must name the gaseous window, got: {}",
            err.message
        );
    }

    /// `deny_unknown_fields` holds at the new enum: an `rf_propagation`
    /// block carrying an unknown key fails deserialization, both directly
    /// and through the full spec surface.
    #[test]
    fn unknown_field_rejected() {
        let err = serde_json::from_value::<RfPropagationDto>(json!({
            "type": "itu_analytic",
            "rain_rate_mm_h": 5.0,
            "bogus_knob": 1.0
        }))
        .expect_err("unknown itu_analytic field must be rejected");
        assert!(
            err.to_string().contains("bogus_knob"),
            "message must name the unknown field, got: {err}"
        );

        let mut spec = example_spec();
        spec["rf_propagation"]["bogus_knob"] = json!(1.0);
        let err = validate("comms-link-budget", spec)
            .expect_err("unknown rf_propagation field must fail deserialization");
        assert_eq!(err.kind, ErrorKind::Parse);
        assert_eq!(err.path.as_deref(), Some("/spec/rf_propagation/bogus_knob"));
    }

    /// The contact sample rows pass the per-instant atmospheric loss
    /// through: the fixture's deliberately nonzero 0.75 dB shows up
    /// verbatim in the streamed row JSON (no service run needed).
    #[test]
    fn contacts_row_carries_atmospheric_db() {
        let station_results = vec![station_data(
            "dss-14",
            ContactResult {
                windows: vec![synthetic_window(100.0, 220.0, Some(0.9))],
                series: vec![synthetic_sample(100.0, 3.5)],
            },
        )];
        let out = build_comms_contacts_output(
            LinkDirection::Downlink,
            false,
            false,
            false,
            &station_results,
            OutputProjection::NdjsonRows,
        )
        .expect("output should build");
        let rows = out.rows.expect("rows should stream");
        assert_eq!(rows.len(), 2);
        assert_eq!(rows[1]["kind"], json!("sample"));
        assert_eq!(rows[1]["atmospheric_db"], json!(0.75));
    }

    // ── modem / tracking limits / central mu (C4) ────────────────────────────

    /// MILESTONE KEY TEST (C4 transport): both extended canonical examples
    /// carry their C4 blocks — the 4-rung DVB-S2 modem ladder under
    /// threshold-hysteresis ACM on `comms-link-budget`, the 250 kHz
    /// tracking limit on `comms-contacts` — and pass the full `validate`
    /// chain (also auto-covered by `roundtrip_examples.rs`).
    #[test]
    fn examples_validate_with_modem_and_tracking() {
        let spec = example_spec();
        assert_eq!(spec["modem"]["symbol_rate_hz"], json!(2.0e6));
        assert_eq!(
            spec["modem"]["modcods"],
            json!([
                "dvbs2-qpsk-1/2",
                "dvbs2-qpsk-3/4",
                "dvbs2-8psk-3/4",
                "dvbs2-16apsk-3/4"
            ])
        );
        assert_eq!(spec["modem"]["acm"]["type"], json!("threshold_hysteresis"));
        assert_eq!(spec["modem"]["acm"]["up_threshold_db"], json!(3.0));
        // The 4.0 dB hold band clears the 4-rung ladder's largest
        // adjacent-rung margin delta (~3.875 dB): the frozen no-chatter
        // requirement enforced by core validation.
        assert_eq!(spec["modem"]["acm"]["down_threshold_db"], json!(-1.0));
        validate("comms-link-budget", spec)
            .expect("canonical link-budget example with the modem block should validate");

        let spec = contacts_example_spec();
        assert_eq!(
            spec["tracking_limits"]["max_abs_doppler_hz"],
            json!(250000.0)
        );
        validate("comms-contacts", spec)
            .expect("canonical contacts example with tracking_limits should validate");
    }

    /// A modem ladder naming an unknown MODCOD id is rejected at
    /// `/spec/modem` with the core message naming the id.
    #[test]
    fn validate_rejects_unknown_modcod_id() {
        let mut spec = example_spec();
        spec["modem"]["modcods"][1] = json!("no-such-modcod");
        let err =
            validate("comms-link-budget", spec).expect_err("unknown modcod id must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/modem"));
        assert!(
            err.message.contains("no-such-modcod"),
            "message must name the unknown id, got: {}",
            err.message
        );

        // The contacts surface runs the same lowering.
        let mut spec = contacts_example_spec();
        spec["modem"] = example_spec()["modem"].clone();
        spec["modem"]["modcods"][1] = json!("no-such-modcod");
        let err = validate("comms-contacts", spec).expect_err("unknown modcod id must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/modem"));
        assert!(
            err.message.contains("no-such-modcod"),
            "message must name the unknown id, got: {}",
            err.message
        );
    }

    /// `threshold_hysteresis` with `up_threshold_db` equal to
    /// `down_threshold_db` violates the frozen strict-inequality band and
    /// is rejected at `/spec/modem` naming both fields.
    #[test]
    fn validate_rejects_equal_acm_thresholds() {
        let mut spec = example_spec();
        spec["modem"]["acm"] = json!({
            "type": "threshold_hysteresis",
            "up_threshold_db": 2.0,
            "down_threshold_db": 2.0
        });
        let err =
            validate("comms-link-budget", spec).expect_err("equal ACM thresholds must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/modem"));
        assert!(
            err.message.contains("up_threshold_db") && err.message.contains("down_threshold_db"),
            "message must name both threshold fields, got: {}",
            err.message
        );
    }

    /// A `tracking_limits` block with no bound set gates nothing and is
    /// rejected at `/spec/tracking_limits` (the core message names both
    /// bound fields).
    #[test]
    fn validate_rejects_empty_tracking_limits() {
        let mut spec = contacts_example_spec();
        spec["tracking_limits"] = json!({});
        let err = validate("comms-contacts", spec)
            .expect_err("an empty tracking_limits block must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/tracking_limits"));
        assert!(
            err.message.contains("max_abs_doppler_hz")
                && err.message.contains("max_abs_doppler_rate_hz_s"),
            "message must name both bound fields, got: {}",
            err.message
        );
    }

    /// An explicit `central_mu_km3_s2` must be finite and at least 0.0:
    /// negative values are rejected through the JSON surface on BOTH
    /// operations, and NaN/infinities through the guard directly (JSON
    /// cannot encode non-finite literals), all anchored at
    /// `/spec/central_mu_km3_s2`.
    #[test]
    fn validate_rejects_bad_central_mu() {
        for (operation, mut spec) in [
            ("comms-link-budget", example_spec()),
            ("comms-contacts", contacts_example_spec()),
        ] {
            spec["central_mu_km3_s2"] = json!(-398600.4418);
            let err = validate(operation, spec).expect_err("negative central mu must be rejected");
            assert_eq!(err.kind, ErrorKind::Validation);
            assert_eq!(err.path.as_deref(), Some("/spec/central_mu_km3_s2"));
            assert!(
                err.message.contains("central_mu_km3_s2"),
                "message must name the field, got: {}",
                err.message
            );
        }
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let err = validate_explicit_central_mu(bad)
                .expect_err("non-finite central mu must be rejected");
            assert_eq!(err.kind, ErrorKind::Validation);
            assert_eq!(err.path.as_deref(), Some("/spec/central_mu_km3_s2"));
        }
        // 0.0 (force-free) and positive finite values are accepted.
        validate_explicit_central_mu(0.0).expect("0.0 = force-free must be accepted");
        validate_explicit_central_mu(398600.4418).expect("finite positive mu must be accepted");
    }

    /// FROZEN central-mu precedence at the resolution helper: an explicit
    /// value wins over the registry body; an absent value resolves the
    /// scenario central body from the caller's context. Force-free operation
    /// requires an explicit zero, and missing body metadata is rejected.
    #[test]
    fn central_mu_resolution_precedence() {
        let spice = NullSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let earth_mu = ctx
            .bodies()
            .get("earth")
            .expect("registry has earth")
            .mu_km3_s2;
        // (1) Explicit wins, even over a resolvable central body.
        assert_eq!(
            resolve_central_mu(Some(1.0), Some("earth"), &ctx).expect("explicit mu resolves"),
            1.0
        );
        // (2) Registry fallback takes the central body's mu.
        assert_eq!(
            resolve_central_mu(None, Some("earth"), &ctx).expect("registry mu resolves"),
            earth_mu
        );
        // (3) Force-free is explicit, never inferred from missing metadata.
        assert_eq!(
            resolve_central_mu(Some(0.0), None, &ctx).expect("explicit force-free mu resolves"),
            0.0
        );
        assert!(resolve_central_mu(None, None, &ctx).is_err());
        assert!(resolve_central_mu(None, Some("no-such-body"), &ctx).is_err());
    }

    /// Omitted C4 blocks keep the C3 behavior: the specs still validate,
    /// `modem`/`central_mu_km3_s2`/`tracking_limits` all deserialize to
    /// `None`, and the lowered request values are the C3 neutrals
    /// (`modem = None`; mu resolution handles the absent value at run
    /// time).
    #[test]
    fn omitted_c4_blocks_validate_and_lower_to_none() {
        let mut spec = example_spec();
        let obj = spec.as_object_mut().expect("spec should be an object");
        obj.remove("modem");
        obj.remove("central_mu_km3_s2");
        let dto: CommsLinkBudgetDto = serde_json::from_value(spec.clone())
            .expect("spec without the C4 blocks should deserialize");
        assert!(dto.modem.is_none());
        assert!(dto.central_mu_km3_s2.is_none());
        assert!(
            dto.modem
                .map(|modem| modem_into_core(modem, "/spec/modem"))
                .transpose()
                .expect("lowers")
                .is_none()
        );
        validate("comms-link-budget", spec)
            .expect("spec without the C4 blocks should validate (C3-compatible)");

        let mut spec = contacts_example_spec();
        let obj = spec.as_object_mut().expect("spec should be an object");
        obj.remove("modem");
        obj.remove("central_mu_km3_s2");
        obj.remove("tracking_limits");
        let dto: CommsContactsDto = serde_json::from_value(spec.clone())
            .expect("contacts spec without the C4 blocks should deserialize");
        assert!(dto.modem.is_none());
        assert!(dto.central_mu_km3_s2.is_none());
        assert!(dto.tracking_limits.is_none());
        assert!(
            dto.tracking_limits
                .map(tracking_limits_into_core)
                .transpose()
                .expect("lowers")
                .is_none()
        );
        validate("comms-contacts", spec)
            .expect("contacts spec without the C4 blocks should validate (C3-compatible)");
    }

    /// Row shaping (C4): with the modem absent the two modem columns
    /// serialize as EXPLICIT nulls (keys present — the deliberate contrast
    /// with `max_elevation_rad`, which omits its key), and with the modem
    /// present the values round-trip verbatim, on BOTH row surfaces.
    #[test]
    fn rows_serialize_modem_columns_as_explicit_nulls_or_values() {
        // Contact sample rows: modem-None...
        let none_sample = synthetic_sample(100.0, 3.5);
        let row = serde_json::to_value(contact_sample_row("dss-14", &none_sample))
            .expect("row should serialize");
        let obj = row.as_object().expect("row should be an object");
        assert!(obj.contains_key("selected_modcod"), "key must be present");
        assert!(
            obj.contains_key("achieved_info_rate_bps"),
            "key must be present"
        );
        assert!(row["selected_modcod"].is_null(), "explicit null expected");
        assert!(
            row["achieved_info_rate_bps"].is_null(),
            "explicit null expected"
        );
        assert_eq!(row["doppler_rate_hz_s"], json!(0.0));

        // ...and modem-Some round-trips the values (plus the rate column).
        let some_sample = ContactSamplePoint {
            doppler_rate_hz_s: -42.5,
            selected_modcod: Some("dvbs2-8psk-3/4"),
            achieved_info_rate_bps: Some(4.456e6),
            ..synthetic_sample(160.0, 4.1)
        };
        let row = serde_json::to_value(contact_sample_row("dss-14", &some_sample))
            .expect("row should serialize");
        assert_eq!(row["selected_modcod"], json!("dvbs2-8psk-3/4"));
        assert_eq!(row["achieved_info_rate_bps"], json!(4.456e6));
        assert_eq!(row["doppler_rate_hz_s"], json!(-42.5));

        // Link-budget rows: same explicit-null convention.
        let none_sample = summary_sample(0.0, 1.0, true, 3.5);
        let row =
            serde_json::to_value(link_budget_row(&none_sample)).expect("row should serialize");
        let obj = row.as_object().expect("row should be an object");
        assert!(obj.contains_key("selected_modcod"), "key must be present");
        assert!(row["selected_modcod"].is_null(), "explicit null expected");
        assert!(
            row["achieved_info_rate_bps"].is_null(),
            "explicit null expected"
        );

        let mut some_sample = summary_sample(60.0, 1.0, true, 3.5);
        some_sample.range_rate_km_s = -3.2;
        some_sample.doppler_hz = 89_900.0;
        some_sample.doppler_rate_hz_s = -42.5;
        some_sample.selected_modcod = Some("dvbs2-qpsk-1/2");
        some_sample.achieved_info_rate_bps = Some(1.977e6);
        let row =
            serde_json::to_value(link_budget_row(&some_sample)).expect("row should serialize");
        assert_eq!(row["range_rate_km_s"], json!(-3.2));
        assert_eq!(row["doppler_hz"], json!(89_900.0));
        assert_eq!(row["doppler_rate_hz_s"], json!(-42.5));
        assert_eq!(row["selected_modcod"], json!("dvbs2-qpsk-1/2"));
        assert_eq!(row["achieved_info_rate_bps"], json!(1.977e6));
    }

    // ── relay mode (C5) ──────────────────────────────────────────────────────

    /// A complete relay-mode `comms-contacts` spec: a two-leg
    /// ground-to-relay-to-ground bent pipe over one dss-14-like terminal,
    /// the junction transponder wired `up-ant` to `down-ant` with a
    /// translation exactly consistent with the two carriers
    /// (8.425 GHz - 7.15 GHz = 1.275 GHz).
    fn relay_spec() -> Value {
        json!({
            "propagation": crate::operations::analysis::leo_propagation_block(),
            "ground_terminals": [{
                "station": {
                    "id": "dss-14",
                    "lat_deg": 35.426,
                    "lon_deg": -116.89,
                    "alt_km": 1.002,
                    "min_elevation_deg": 6.0
                },
                "antennas": [{
                    "name": "dish-34m",
                    "boresight_b": [0.0, 0.0, 1.0],
                    "reference_b": [1.0, 0.0, 0.0],
                    "pattern": {
                        "type": "parabolic",
                        "diameter_m": 34.0,
                        "aperture_efficiency": 0.7
                    },
                    "polarization": "rhcp"
                }],
                "transmitters": [{
                    "name": "x-up",
                    "frequency_hz": 7.15e9,
                    "rf_power_w": 200.0,
                    "line_loss_db": 0.5,
                    "antenna": "dish-34m"
                }],
                "receivers": [{
                    "name": "x-down",
                    "antenna": "dish-34m",
                    "noise": { "type": "system_noise_temperature", "temp_k": 21.0 },
                    "line_loss_db": 0.2
                }]
            }],
            "spacecraft_comms": {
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
            },
            "relay": {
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
                "occluders": ["earth"]
            },
            "rf_propagation": { "type": "free_space_only" },
            "closure_threshold_db": 0.0,
            "sample_step_s": 60.0
        })
    }

    fn expect_relay_rejection(spec: Value, path: &str, needle: &str) {
        let err = validate("comms-contacts", spec).expect_err("spec must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some(path));
        assert!(
            err.message.contains(needle),
            "message must contain '{needle}', got: {}",
            err.message
        );
    }

    /// MILESTONE KEY TEST (C5 transport): the complete relay-mode spec —
    /// two-leg ground-to-relay-to-ground bent pipe, junction transponder
    /// wired with a translation consistent with the two carriers — passes
    /// the full validate chain.
    #[test]
    fn relay_mode_spec_validates() {
        validate("comms-contacts", relay_spec()).expect("relay-mode spec should validate");
    }

    /// Mode exclusivity: both `link` and `relay` present anchors at
    /// `/spec/link`; neither anchors at `/spec`.
    #[test]
    fn validate_rejects_both_and_neither_mode() {
        let mut spec = relay_spec();
        spec["link"] = contacts_example_spec()["link"].clone();
        expect_relay_rejection(spec, "/spec/link", "exactly one of link or relay");

        let mut spec = contacts_example_spec();
        spec.as_object_mut()
            .expect("spec should be an object")
            .remove("link");
        expect_relay_rejection(spec, "/spec", "exactly one of link or relay");
    }

    /// v1 rejections: `modem`, `tracking_limits`, and non-empty
    /// `extra_constraints` are not supported in relay mode.
    #[test]
    fn validate_rejects_station_only_blocks_in_relay_mode() {
        let mut spec = relay_spec();
        spec["modem"] = example_spec()["modem"].clone();
        expect_relay_rejection(spec, "/spec/modem", "not supported in relay mode (v1)");

        let mut spec = relay_spec();
        spec["tracking_limits"] = json!({ "max_abs_doppler_hz": 250000.0 });
        expect_relay_rejection(
            spec,
            "/spec/tracking_limits",
            "not supported in relay mode (v1)",
        );

        let mut spec = relay_spec();
        spec["extra_constraints"] = json!([{ "type": "occlusion", "bodies": ["earth"] }]);
        expect_relay_rejection(
            spec,
            "/spec/extra_constraints",
            "not supported in relay mode (v1)",
        );
    }

    /// A `Ground` leg end whose station id matches no lowered terminal is
    /// rejected at the offending end, naming the id.
    #[test]
    fn validate_rejects_unknown_relay_station_id() {
        let mut spec = relay_spec();
        spec["relay"]["legs"][1]["rx"]["station_id"] = json!("dss-43");
        expect_relay_rejection(spec, "/spec/relay/legs/1/rx", "dss-43");
    }

    /// A `user` leg end without the user blocks is rejected at
    /// `/spec/relay/user_propagation` (checked before `user_comms`).
    #[test]
    fn validate_rejects_user_end_without_user_blocks() {
        let mut spec = relay_spec();
        spec["relay"]["legs"][1]["rx"] = json!({ "type": "user" });
        spec["relay"]["legs"][1]["receiver"] = json!("user-rx");
        expect_relay_rejection(spec, "/spec/relay/user_propagation", "user_propagation");
    }

    /// Transponder-count mismatch and a single leg are structural
    /// pre-check rejections (the leg-count check runs first).
    #[test]
    fn validate_rejects_relay_structure_errors() {
        let mut spec = relay_spec();
        spec["relay"]["transponders"] = json!([]);
        expect_relay_rejection(spec, "/spec/relay/transponders", "one per junction");

        let mut spec = relay_spec();
        let first_leg = spec["relay"]["legs"][0].clone();
        spec["relay"]["legs"] = json!([first_leg]);
        expect_relay_rejection(spec, "/spec/relay/legs", "at least 2 legs");
    }

    /// A ground-to-ground leg is rejected naming the leg index.
    #[test]
    fn validate_rejects_ground_to_ground_relay_leg() {
        let mut spec = relay_spec();
        spec["relay"]["legs"][1]["tx"] = json!({ "type": "ground", "station_id": "dss-14" });
        expect_relay_rejection(spec, "/spec/relay/legs/1", "ground-to-ground");
    }

    /// An occluder key that fails `BodyRegistryKey::new` (empty string) is
    /// rejected at its index at validate time, and an occluder that
    /// lowers but resolves against no caller-context body is rejected by the
    /// runtime constraint — even though the bent-pipe fixture has no
    /// crosslink leg.
    #[test]
    fn validate_rejects_bad_relay_occluder() {
        let mut spec = relay_spec();
        spec["relay"]["occluders"] = json!([""]);
        expect_relay_rejection(spec, "/spec/relay/occluders/0", "non-empty");

        let mut spec = relay_spec();
        spec["relay"]["occluders"] = json!(["mun"]);
        validate("comms-contacts", spec).expect("static validation has no catalog context");
        let spice = NullSpice;
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let id = BodyRegistryKey::new("mun").expect("identity should canonicalize");
        let err = OcclusionConstraint::validate_bodies_in(&[id], &ctx)
            .map(|_| ())
            .expect_err("runtime context does not contain mun");
        assert!(err.to_string().contains("mun"));
    }

    /// The end-kind junction rules are enforced by RUN exactly like
    /// validate (run must reject everything validate rejects): a
    /// mis-joined relay path — ground-to-relay then user-to-ground, so
    /// junction 0's receive end kind 'relay' differs from the next
    /// transmit end kind 'user' — errors at `/spec/relay/legs/1/tx`
    /// BEFORE any propagation or LinkSpec is built. Without the run-side
    /// junction check this spec would proceed to lowering (and, with
    /// JSON-identical user/relay chains, silently compute a junction
    /// spanning two different spacecraft).
    #[test]
    fn run_rejects_misjoined_relay_junction_like_validate() {
        let mut spec = relay_spec();
        spec["relay"]["legs"][1]["tx"] = json!({ "type": "user" });

        // Validate rejects it...
        let err = validate("comms-contacts", spec.clone()).expect_err("validate must reject");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/relay/legs/1/tx"));
        assert!(
            err.message.contains("junction"),
            "message must name the junction rule, got: {}",
            err.message
        );

        // ...and run rejects it with the SAME path and rule.
        let spice = NullSpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let err = run("comms-contacts", spec, ctx, Backend::Full)
            .expect_err("run must reject the mis-joined junction too");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/relay/legs/1/tx"));
        assert!(
            err.message.contains("junction"),
            "message must name the junction rule, got: {}",
            err.message
        );
    }

    /// Station-mode regression: the canonical example is untouched by C5
    /// — it still validates, deserializes into the station mode (`link`
    /// present, `relay` absent, empty transponder list), and its
    /// row/summary shaping stays on the `contact`/`sample` kinds.
    #[test]
    fn station_mode_canonical_example_unchanged() {
        let spec = contacts_example_spec();
        assert!(
            spec.get("relay").is_none(),
            "the canonical example must stay a station-mode envelope"
        );
        let dto: CommsContactsDto =
            serde_json::from_value(spec.clone()).expect("example should deserialize");
        assert!(dto.link.is_some(), "station mode carries a link block");
        assert!(dto.relay.is_none(), "station mode carries no relay block");
        assert!(
            dto.spacecraft_comms.transponders.is_empty(),
            "pre-C5 specs lower with an empty transponder list"
        );
        validate("comms-contacts", spec).expect("canonical example should keep validating");
    }

    /// Relay leg-sample rows serialize the FIXED self-describing column
    /// set (the C4 explicit-null precedent): ground legs null `occluded`,
    /// crosslink legs null the four ground columns; no modem columns
    /// exist on relay rows (frozen v1: relay legs carry no modem).
    #[test]
    fn relay_leg_sample_rows_serialize_explicit_nulls_per_leg_kind() {
        // Ground leg: the crosslink column is the explicit null.
        let row = serde_json::to_value(relay_ground_leg_sample_row(
            0,
            &synthetic_sample(100.0, 3.5),
        ))
        .expect("ground leg row should serialize");
        let obj = row.as_object().expect("row should be an object");
        for key in [
            "azimuth_rad",
            "elevation_rad",
            "above_min_elevation",
            "atmospheric_db",
            "occluded",
        ] {
            assert!(obj.contains_key(key), "key '{key}' must be present");
        }
        assert_eq!(row["kind"], json!("leg_sample"));
        assert_eq!(row["leg_index"], json!(0));
        assert_eq!(row["azimuth_rad"], json!(1.25));
        assert_eq!(row["elevation_rad"], json!(0.5));
        assert_eq!(row["above_min_elevation"], json!(true));
        assert_eq!(row["atmospheric_db"], json!(0.75));
        assert!(row["occluded"].is_null(), "explicit null expected");
        assert_eq!(row["margin_db"], json!(3.5));
        assert!(
            obj.get("selected_modcod").is_none() && obj.get("achieved_info_rate_bps").is_none(),
            "relay leg rows carry no modem columns (frozen v1)"
        );

        // Crosslink leg: the four ground columns are the explicit nulls.
        let crosslink_sample = CrosslinkSamplePoint {
            t_et_s: 160.0,
            range_km: 4000.0,
            range_rate_km_s: 1.5,
            doppler_hz: -42_150.0,
            doppler_rate_hz_s: 0.25,
            selected_modcod: None,
            achieved_info_rate_bps: None,
            margin_db: 2.5,
            occluded: true,
        };
        let row = serde_json::to_value(relay_crosslink_leg_sample_row(1, &crosslink_sample))
            .expect("crosslink leg row should serialize");
        let obj = row.as_object().expect("row should be an object");
        for key in [
            "azimuth_rad",
            "elevation_rad",
            "above_min_elevation",
            "atmospheric_db",
        ] {
            assert!(obj.contains_key(key), "key '{key}' must be present");
            assert!(row[key].is_null(), "'{key}' must be an explicit null");
        }
        assert_eq!(row["leg_index"], json!(1));
        assert_eq!(row["occluded"], json!(true));
        assert_eq!(row["range_km"], json!(4000.0));
        assert_eq!(row["range_rate_km_s"], json!(1.5));
        assert_eq!(row["doppler_hz"], json!(-42_150.0));
        assert_eq!(row["doppler_rate_hz_s"], json!(0.25));
        assert_eq!(row["margin_db"], json!(2.5));
    }

    /// Relay output shaping from a synthetic result: row order is
    /// per-leg (`leg_contact` then `leg_sample`) in path order, then
    /// `path_contact`, then `path_sample`; end descriptors are compact
    /// (`ground:<id>`, `relay`, `user`); `path_contact` rows carry NO tca
    /// keys (an intersected interval has no meaningful tca); the top-level
    /// json carries the mode, the per-leg summary, and counts only.
    #[test]
    fn relay_output_orders_rows_and_shapes_summary() {
        let leg_dtos = vec![
            RelayLegDto {
                tx: RelayEndDto::Ground {
                    station_id: "dss-14".to_string(),
                },
                rx: RelayEndDto::Relay,
                transmitter: "x-up".to_string(),
                receiver: "relay-rx".to_string(),
            },
            RelayLegDto {
                tx: RelayEndDto::Relay,
                rx: RelayEndDto::User,
                transmitter: "relay-tx".to_string(),
                receiver: "user-rx".to_string(),
            },
        ];
        let crosslink_sample = CrosslinkSamplePoint {
            t_et_s: 100.0,
            range_km: 4000.0,
            range_rate_km_s: 1.5,
            doppler_hz: -42_150.0,
            doppler_rate_hz_s: 0.25,
            selected_modcod: None,
            achieved_info_rate_bps: None,
            margin_db: 2.5,
            occluded: false,
        };
        let result = RelayContactResult {
            legs: vec![
                RelayLegContact::Ground(ContactResult {
                    windows: vec![synthetic_window(100.0, 220.0, Some(0.9))],
                    series: vec![synthetic_sample(100.0, 3.5)],
                }),
                RelayLegContact::Crosslink(native_core::comms::CrosslinkContactResult {
                    windows: vec![synthetic_window(150.0, 260.0, None)],
                    series: vec![crosslink_sample],
                }),
            ],
            end_to_end_windows: vec![synthetic_window(150.0, 220.0, None)],
            series: vec![RelayEndToEndSample {
                t_et_s: 100.0,
                cn0_dbhz: 70.25,
                ebn0_db: 10.25,
                margin_db: 5.85,
                closed: true,
                all_legs_feasible: false,
            }],
        };
        let lowered_legs: Vec<contacts::LoweredRelayLeg> =
            leg_dtos.into_iter().map(Into::into).collect();
        let out = combine_projection_outputs(
            build_relay_contacts_output(&lowered_legs, &result, OutputProjection::CanonicalJson)
                .expect("canonical relay output should build"),
            build_relay_contacts_output(&lowered_legs, &result, OutputProjection::NdjsonRows)
                .expect("relay row output should build"),
        );

        // Top-level json: mode, per-leg summary, counts — no row vectors.
        assert_eq!(out.json["ok"], json!(true));
        assert_eq!(out.json["operation"], json!("comms-contacts"));
        assert_eq!(out.json["mode"], json!("relay"));
        assert_eq!(out.json["leg_count"], json!(2));
        assert_eq!(out.json["path_contact_count"], json!(1));
        assert_eq!(out.json["path_total_contact_duration_s"], json!(70.0));
        assert_eq!(out.json["sample_count"], json!(1));
        let legs = out.json["legs"].as_array().expect("legs array");
        assert_eq!(legs.len(), 2);
        assert_eq!(legs[0]["leg_index"], json!(0));
        assert_eq!(legs[0]["kind"], json!("ground"));
        assert_eq!(legs[0]["direction"], json!("uplink"));
        assert_eq!(legs[0]["contact_count"], json!(1));
        assert_eq!(legs[0]["total_contact_duration_s"], json!(120.0));
        assert_eq!(legs[1]["kind"], json!("crosslink"));
        assert_eq!(legs[1]["direction"], json!("crosslink"));
        assert_eq!(legs[1]["total_contact_duration_s"], json!(110.0));

        // Row order and kinds.
        let rows = out.rows.expect("rows should stream");
        let kinds: Vec<&str> = rows
            .iter()
            .map(|r| r["kind"].as_str().expect("kind should be a string"))
            .collect();
        assert_eq!(
            kinds,
            [
                "leg_contact",
                "leg_sample",
                "leg_contact",
                "leg_sample",
                "path_contact",
                "path_sample"
            ]
        );

        // Leg-contact rows carry the compact end descriptors and the
        // max-elevation omission convention.
        assert_eq!(rows[0]["leg_index"], json!(0));
        assert_eq!(rows[0]["tx"], json!("ground:dss-14"));
        assert_eq!(rows[0]["rx"], json!("relay"));
        assert_eq!(rows[0]["max_elevation_rad"], json!(0.9));
        assert_eq!(rows[2]["tx"], json!("relay"));
        assert_eq!(rows[2]["rx"], json!("user"));
        assert!(
            rows[2].get("max_elevation_rad").is_none(),
            "absent max elevation must omit the key"
        );

        // Path-contact rows: window fields only, NO tca keys.
        let path_contact = rows[4].as_object().expect("row should be an object");
        assert_eq!(path_contact["start_epoch_et_s"], json!(150.0));
        assert_eq!(path_contact["end_epoch_et_s"], json!(220.0));
        assert_eq!(path_contact["duration_s"], json!(70.0));
        assert!(
            path_contact.get("tca_epoch_et_s").is_none()
                && path_contact.get("tca_range_km").is_none(),
            "path_contact rows must not carry tca fields"
        );

        // Path-sample rows: the composed end-to-end chain columns.
        assert_eq!(rows[5]["t_et_s"], json!(100.0));
        assert_eq!(rows[5]["cn0_dbhz"], json!(70.25));
        assert_eq!(rows[5]["ebn0_db"], json!(10.25));
        assert_eq!(rows[5]["margin_db"], json!(5.85));
        assert_eq!(rows[5]["closed"], json!(true));
        assert_eq!(rows[5]["all_legs_feasible"], json!(false));
    }

    // ── comms-schedule (C8) ──────────────────────────────────────────────────    // ── comms-schedule (C8) ──────────────────────────────────────────────────

    use native_core::comms::{
        ContactOpportunity, RejectionReason, SpacecraftVolume, StationUtilization,
    };

    fn schedule_example_spec() -> Value {
        comms_schedule_example()["spec"].clone()
    }

    /// MILESTONE KEY TEST (C8 transport): the canonical `comms-schedule`
    /// example — two spacecraft with distinct priorities and initial
    /// states contending for one capacity-limited terminal, with the
    /// trimming floor set — passes the full Context-free validate chain
    /// (also auto-covered by `roundtrip_examples.rs` on both feature
    /// builds).
    #[test]
    fn comms_schedule_example_validates() {
        validate("comms-schedule", schedule_example_spec())
            .expect("canonical comms-schedule example spec should validate");
    }

    /// Spacecraft-list rejections:    /// Spacecraft-list rejections: empty list, duplicate ids, NaN
    /// priority (unreachable from JSON, so checked through the helper),
    /// and a stray key inside an entry (`deny_unknown_fields`).
    #[test]
    fn comms_schedule_rejects_bad_spacecraft_entries() {
        // Empty spacecraft list.
        let mut spec = schedule_example_spec();
        spec["spacecraft"] = json!([]);
        let err =
            validate("comms-schedule", spec).expect_err("empty spacecraft list must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/spacecraft"));

        // Duplicate spacecraft ids anchor at the second occurrence.
        let mut spec = schedule_example_spec();
        spec["spacecraft"][1]["id"] = json!("sat-a");
        let err =
            validate("comms-schedule", spec).expect_err("duplicate spacecraft id must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/spacecraft/1/id"));
        assert!(
            err.message.contains("duplicate") && err.message.contains("sat-a"),
            "message must name the duplicate id, got: {}",
            err.message
        );

        // Empty id.
        let mut spec = schedule_example_spec();
        spec["spacecraft"][0]["id"] = json!("  ");
        let err =
            validate("comms-schedule", spec).expect_err("blank spacecraft id must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/spacecraft/0/id"));

        // NaN priority is unreachable from JSON (json! rejects NaN), so
        // the list checker is exercised directly on hand-built entries.
        let sat_a: ScheduleSpacecraftDto =
            serde_json::from_value(schedule_example_spec()["spacecraft"][0].clone())
                .expect("example entry should deserialize");
        let mut sat_b: ScheduleSpacecraftDto =
            serde_json::from_value(schedule_example_spec()["spacecraft"][1].clone())
                .expect("example entry should deserialize");
        sat_b.priority = f64::NAN;
        let err = validate_schedule_spacecraft_entries(&[sat_a, sat_b])
            .expect_err("NaN priority must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/spacecraft/1/priority"));
        assert!(
            err.message.contains("priority"),
            "message must name the field, got: {}",
            err.message
        );

        // `deny_unknown_fields` holds inside a spacecraft entry.
        let mut spec = schedule_example_spec();
        spec["spacecraft"][0]["thruster"] = json!("main");
        let err = validate("comms-schedule", spec)
            .expect_err("a stray key inside a spacecraft entry must fail deserialization");
        assert_eq!(err.kind, ErrorKind::Parse);
        assert_eq!(err.path.as_deref(), Some("/spec/spacecraft/0/thruster"));
        assert!(
            err.message.contains("thruster"),
            "message must name the unknown field, got: {}",
            err.message
        );
    }

    /// Terminal rejections: empty list, duplicate station ids, and bad
    /// C8 capacity fields (`antenna_count` 0, negative `setup_s`) with
    /// the core message bubbled at the terminal's index.
    #[test]
    fn comms_schedule_rejects_bad_terminals() {
        // Empty terminal list.
        let mut spec = schedule_example_spec();
        spec["ground_terminals"] = json!([]);
        let err =
            validate("comms-schedule", spec).expect_err("empty terminal list must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/ground_terminals"));

        // Duplicate station ids.
        let mut spec = schedule_example_spec();
        let terminal = spec["ground_terminals"][0].clone();
        spec["ground_terminals"] = json!([terminal.clone(), terminal]);
        let err =
            validate("comms-schedule", spec).expect_err("duplicate station ids must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/ground_terminals"));
        assert!(
            err.message.contains("dss-14"),
            "message must name the duplicate station id, got: {}",
            err.message
        );

        // `antenna_count` 0: the core capacity validation bubbles at the
        // terminal's index.
        let mut spec = schedule_example_spec();
        spec["ground_terminals"][0]["antenna_count"] = json!(0);
        let err = validate("comms-schedule", spec).expect_err("antenna_count 0 must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/ground_terminals/0"));
        assert!(
            err.message.contains("antenna_count"),
            "the core message must name antenna_count, got: {}",
            err.message
        );

        // A huge `antenna_count` (raw usize from JSON): the core
        // MAX_ANTENNA_COUNT resource cap rejects it structurally at the
        // terminal's index — never a multi-terabyte scheduler occupancy
        // allocation (or an all-antenna scan hang) at run time.
        let mut spec = schedule_example_spec();
        spec["ground_terminals"][0]["antenna_count"] = json!(100_000_000_000_000_u64);
        let err =
            validate("comms-schedule", spec).expect_err("a huge antenna_count must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/ground_terminals/0"));
        assert!(
            err.message.contains("antenna_count") && err.message.contains("at most"),
            "the core message must name antenna_count and the cap, got: {}",
            err.message
        );

        // Negative `setup_s`: same bubbling.
        let mut spec = schedule_example_spec();
        spec["ground_terminals"][0]["setup_s"] = json!(-5.0);
        let err = validate("comms-schedule", spec).expect_err("negative setup_s must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/ground_terminals/0"));
        assert!(
            err.message.contains("setup_s"),
            "the core message must name setup_s, got: {}",
            err.message
        );
    }

    /// The optional trimming floor must be finite and strictly positive:
    /// 0.0 and negative values reject through the spec surface; NaN is
    /// unreachable from JSON and is checked through the helper.
    #[test]
    fn comms_schedule_rejects_bad_trim_floor() {
        for bad in [0.0, -120.0] {
            let mut spec = schedule_example_spec();
            spec["trim_min_contact_s"] = json!(bad);
            let err = validate("comms-schedule", spec)
                .expect_err("non-positive trim floor must be rejected");
            assert_eq!(err.kind, ErrorKind::Validation);
            assert_eq!(err.path.as_deref(), Some("/spec/trim_min_contact_s"));
            assert!(
                err.message.contains("trim_min_contact_s"),
                "message must name the field, got: {}",
                err.message
            );
        }
        let err = validate_trim_floor(Some(f64::NAN)).expect_err("NaN trim floor must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/trim_min_contact_s"));

        // `None` disables trimming and passes (the example carries the
        // floor; dropping it must still validate).
        let mut spec = schedule_example_spec();
        spec.as_object_mut()
            .expect("spec should be an object")
            .remove("trim_min_contact_s");
        validate("comms-schedule", spec).expect("a floor-free spec should validate");
    }

    /// The structural contact-batch cap mirror: spacecraft count times
    /// terminal count above `MAX_CONTACT_BATCH_SIZE` rejects in the
    /// shared Context-free chain (so `validate` catches at spec time
    /// what `run` would otherwise only hit AFTER propagating the whole
    /// constellation), with an anchored path and a message naming both
    /// counts and the limit; the product AT the limit still validates.
    #[test]
    fn comms_schedule_rejects_oversized_batch_structurally() {
        // Build n spacecraft / m terminals by cloning the canonical
        // entries with unique ids.
        let expand = |spec: &mut Value, n_spacecraft: usize, n_terminals: usize| {
            let sc_template = spec["spacecraft"][0].clone();
            let spacecraft: Vec<Value> = (0..n_spacecraft)
                .map(|i| {
                    let mut sc = sc_template.clone();
                    sc["id"] = json!(format!("sat-{i}"));
                    sc
                })
                .collect();
            spec["spacecraft"] = Value::Array(spacecraft);
            let terminal_template = spec["ground_terminals"][0].clone();
            let terminals: Vec<Value> = (0..n_terminals)
                .map(|i| {
                    let mut terminal = terminal_template.clone();
                    terminal["station"]["id"] = json!(format!("gs-{i}"));
                    terminal
                })
                .collect();
            spec["ground_terminals"] = Value::Array(terminals);
        };

        // 40 x 26 = 1040 > 1000: rejected structurally.
        let mut spec = schedule_example_spec();
        expand(&mut spec, 40, 26);
        let err = validate("comms-schedule", spec)
            .expect_err("an oversized spacecraft-terminal product must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/spacecraft"));
        assert!(
            err.message.contains("40")
                && err.message.contains("26")
                && err.message.contains("1040")
                && err.message.contains("exceeds the supported limit")
                && err.message.contains("1000"),
            "message must name both counts, the product, and the limit, got: {}",
            err.message
        );

        // 40 x 25 = 1000 = the limit exactly: still valid (the cap is
        // exclusive above, mirroring the core batch guard).
        let mut spec = schedule_example_spec();
        expand(&mut spec, 40, 25);
        validate("comms-schedule", spec).expect("a product at the limit should validate");
    }

    #[test]
    fn comms_schedule_rejects_aggregate_pair_sample_work_during_lowering() {
        let mut spec = schedule_example_spec();
        spec["time_span_et_s"] = json!([0.0, 600_000.0]);
        spec["sample_step_s"] = json!(1.0);

        let error = validate("comms-schedule", spec)
            .expect_err("schedule pair grids must share one aggregate work ceiling");
        assert_eq!(error.path.as_deref(), Some("/spec/spacecraft"));
        assert!(error.message.contains("aggregate sample work"));
    }

    /// Per-spacecraft link-end resolution: the shared link's transmitter
    /// resolves for sat-a but NOT for sat-b, so the error is re-anchored
    /// at sat-b's comms block (the path names the spacecraft index) and
    /// the message names the spacecraft id and the element.
    #[test]
    fn comms_schedule_rejects_unresolved_link_end_per_spacecraft() {
        let mut spec = schedule_example_spec();
        spec["spacecraft"][1]["comms"]["transmitters"][0]["name"] = json!("s-tx");
        let err = validate("comms-schedule", spec)
            .expect_err("a transmitter unresolved on one spacecraft must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/spacecraft/1/comms"));
        assert!(
            err.message.contains("sat-b") && err.message.contains("x-tx"),
            "message must name the spacecraft and the element, got: {}",
            err.message
        );

        // The ground end keeps its per-terminal path (the shared
        // validate_contact_link_ends behavior).
        let mut spec = schedule_example_spec();
        spec["link"]["receiver"] = json!("ka-down");
        let err = validate("comms-schedule", spec)
            .expect_err("a receiver unresolved on the terminal must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/ground_terminals/0"));
        assert!(
            err.message.contains("ka-down") && err.message.contains("dss-14"),
            "message must name the element and the station, got: {}",
            err.message
        );
    }

    /// MILESTONE KEY TEST (C8 transport): output shaping from a
    /// hand-built schedule (2 placed contacts, 1 opportunity rejected
    /// below the trimming floor) and hand-built metrics — every row
    /// key/value exactly, contacts before rejected, and the top-level
    /// json carries counts/metrics/summary arrays with NO duplicated row
    /// vectors.
    #[test]
    fn schedule_row_shaping_exact() {
        let schedule = Schedule {
            contacts: vec![
                ScheduledContact {
                    spacecraft_id: "sat-a".to_string(),
                    station_id: "dss-14".to_string(),
                    antenna_index: 0,
                    start_et_s: 1000.0,
                    end_et_s: 1600.0,
                    busy_start_et_s: 880.0,
                    busy_end_et_s: 1660.0,
                    trimmed: false,
                    mean_rate_bps: 1.0e6,
                    peak_rate_bps: 1.5e6,
                    priority: 2.0,
                    scheduled_volume_bits: 6.0e8,
                },
                ScheduledContact {
                    spacecraft_id: "sat-b".to_string(),
                    station_id: "dss-14".to_string(),
                    antenna_index: 0,
                    start_et_s: 1780.0,
                    end_et_s: 2080.0,
                    busy_start_et_s: 1660.0,
                    busy_end_et_s: 2140.0,
                    trimmed: true,
                    mean_rate_bps: 8.0e5,
                    peak_rate_bps: 1.2e6,
                    priority: 1.0,
                    scheduled_volume_bits: 2.4e8,
                },
            ],
            rejected: vec![RejectedOpportunity {
                opportunity: ContactOpportunity {
                    spacecraft_id: "sat-b".to_string(),
                    station_id: "dss-14".to_string(),
                    start_et_s: 1500.0,
                    end_et_s: 1650.0,
                    mean_rate_bps: 5.0e5,
                    peak_rate_bps: 9.0e5,
                    priority: 1.0,
                },
                reason: RejectionReason::TrimBelowFloor,
            }],
        };
        let metrics = ScheduleMetrics {
            scheduled_count: 2,
            rejected_count: 1,
            satisfied_fraction: 2.0 / 3.0,
            conflict_count: 1,
            station_utilization: vec![StationUtilization {
                station_id: "dss-14".to_string(),
                scheduled_contacts: 2,
                busy_s: 1260.0,
                utilization: 0.35,
            }],
            spacecraft_volume: vec![
                SpacecraftVolume {
                    spacecraft_id: "sat-a".to_string(),
                    scheduled_contacts: 1,
                    scheduled_volume_bits: 6.0e8,
                },
                SpacecraftVolume {
                    spacecraft_id: "sat-b".to_string(),
                    scheduled_contacts: 1,
                    scheduled_volume_bits: 2.4e8,
                },
            ],
        };
        let out = combine_projection_outputs(
            build_comms_schedule_output(
                2,
                1,
                &schedule,
                &metrics,
                (0.0, 3600.0),
                OutputProjection::CanonicalJson,
            )
            .expect("canonical output should build"),
            build_comms_schedule_output(
                2,
                1,
                &schedule,
                &metrics,
                (0.0, 3600.0),
                OutputProjection::NdjsonRows,
            )
            .expect("row output should build"),
        );

        // Row order and exact shape: contacts (schedule order) before
        // rejected opportunities (schedule order); whole-object equality
        // pins every key and value.
        let rows = out.rows.expect("rows should stream");
        assert_eq!(rows.len(), 3);
        assert_eq!(
            rows[0],
            json!({
                "kind": "scheduled_contact",
                "spacecraft_id": "sat-a",
                "station_id": "dss-14",
                "antenna_index": 0,
                "start_et_s": 1000.0,
                "end_et_s": 1600.0,
                "duration_s": 600.0,
                "busy_start_et_s": 880.0,
                "busy_end_et_s": 1660.0,
                "trimmed": false,
                "priority": 2.0,
                "mean_rate_bps": 1.0e6,
                "peak_rate_bps": 1.5e6,
                "scheduled_volume_bits": 6.0e8
            })
        );
        assert_eq!(
            rows[1],
            json!({
                "kind": "scheduled_contact",
                "spacecraft_id": "sat-b",
                "station_id": "dss-14",
                "antenna_index": 0,
                "start_et_s": 1780.0,
                "end_et_s": 2080.0,
                "duration_s": 300.0,
                "busy_start_et_s": 1660.0,
                "busy_end_et_s": 2140.0,
                "trimmed": true,
                "priority": 1.0,
                "mean_rate_bps": 8.0e5,
                "peak_rate_bps": 1.2e6,
                "scheduled_volume_bits": 2.4e8
            })
        );
        assert_eq!(
            rows[2],
            json!({
                "kind": "rejected_opportunity",
                "spacecraft_id": "sat-b",
                "station_id": "dss-14",
                "start_et_s": 1500.0,
                "end_et_s": 1650.0,
                "duration_s": 150.0,
                "priority": 1.0,
                "mean_rate_bps": 5.0e5,
                "peak_rate_bps": 9.0e5,
                "reason": "trim_below_floor"
            })
        );

        // Top-level json: counts, metrics, horizon, and summary arrays —
        // no duplicated row vectors (13 keys exactly).
        assert_eq!(out.json["ok"], json!(true));
        assert_eq!(out.json["operation"], json!("comms-schedule"));
        assert_eq!(out.json["spacecraft_count"], json!(2));
        assert_eq!(out.json["station_count"], json!(1));
        assert_eq!(out.json["opportunity_count"], json!(3));
        assert_eq!(out.json["scheduled_count"], json!(2));
        assert_eq!(out.json["rejected_count"], json!(1));
        assert_eq!(out.json["conflict_count"], json!(1));
        assert_eq!(out.json["satisfied_fraction"], json!(2.0 / 3.0));
        assert_eq!(out.json["total_scheduled_volume_bits"], json!(8.4e8));
        assert_eq!(out.json["time_span_et_s"], json!([0.0, 3600.0]));
        assert_eq!(
            out.json["station_utilization"],
            json!([{
                "station_id": "dss-14",
                "scheduled_contacts": 2,
                "busy_s": 1260.0,
                "utilization": 0.35
            }])
        );
        assert_eq!(
            out.json["spacecraft_volume"],
            json!([
                {
                    "spacecraft_id": "sat-a",
                    "scheduled_contacts": 1,
                    "scheduled_volume_bits": 6.0e8
                },
                {
                    "spacecraft_id": "sat-b",
                    "scheduled_contacts": 1,
                    "scheduled_volume_bits": 2.4e8
                }
            ])
        );
        let top = out.json.as_object().expect("json should be an object");
        assert_eq!(
            top.len(),
            13,
            "the top-level json must not duplicate the row vectors, got keys: {:?}",
            top.keys().collect::<Vec<_>>()
        );
    }

    /// The C8 capacity fields round-trip through the lowering: explicit
    /// values echo through the core getters, and the serde defaults
    /// lower to `1` / `0.0` / `0.0` — so the pre-C8 canonical examples
    /// (whose terminals carry no capacity keys) lower unchanged
    /// (regression).
    #[test]
    fn capacity_lowering_roundtrip() {
        let mut terminal = schedule_example_spec()["ground_terminals"][0].clone();
        terminal["antenna_count"] = json!(3);
        terminal["setup_s"] = json!(120.0);
        terminal["teardown_s"] = json!(60.0);
        let dto: GroundTerminalDto =
            serde_json::from_value(terminal).expect("terminal DTO should deserialize");
        let spec = ground_terminal_into_core(dto, "/spec/ground_terminals/0")
            .expect("terminal should lower");
        assert_eq!(spec.antenna_count(), 3);
        assert_eq!(spec.setup_s(), 120.0);
        assert_eq!(spec.teardown_s(), 60.0);

        // Defaults: the comms-link-budget and comms-contacts canonical
        // terminals carry no capacity keys and lower to the documented
        // pre-C8 values.
        for (terminal_value, path) in [
            (
                example_spec()["ground_terminal"].clone(),
                "/spec/ground_terminal",
            ),
            (
                contacts_example_spec()["ground_terminals"][0].clone(),
                "/spec/ground_terminals/0",
            ),
        ] {
            let dto: GroundTerminalDto = serde_json::from_value(terminal_value)
                .expect("pre-C8 terminal DTO should deserialize");
            let spec = ground_terminal_into_core(dto, path).expect("terminal should lower");
            assert_eq!(spec.antenna_count(), 1);
            assert_eq!(spec.setup_s(), 0.0);
            assert_eq!(spec.teardown_s(), 0.0);
        }
    }

    // ── attitude coupling (C9) ───────────────────────────────────────────────

    /// A well-formed minimal attitude block (two identity-quaternion
    /// samples, absolute times).
    fn attitude_block() -> Value {
        json!({
            "times_s": [0.0, 5400.0],
            "q_true_bi": [[1.0, 0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]],
            "epoch_et_s": 0.0
        })
    }

    /// An identity attitude quaternion for hand-built lowering cases.
    const Q_ID: [f64; 4] = [1.0, 0.0, 0.0, 0.0];

    /// C9 rejection surface: serde rejects unknown fields inside the
    /// attitude block (`deny_unknown_fields`); the lowering — core as the
    /// SINGLE validation source — rejects a channel length mismatch,
    /// non-increasing times, a non-unit quaternion (norm 1.01), and a
    /// non-finite epoch, every error anchored at `/spec/attitude` with a
    /// message naming the offending field; relay mode plus attitude
    /// rejects at `/spec/attitude` with the frozen message on BOTH the
    /// validate and run paths, BEFORE dispatching to the relay path.
    #[test]
    fn attitude_dto_rejections() {
        // serde: an unknown field inside the attitude block fails the
        // deserialization of the whole spec at the exact offending pointer.
        let mut spec = contacts_example_spec();
        spec["attitude"]["bogus"] = json!(1.0);
        let err = validate("comms-contacts", spec)
            .expect_err("an unknown attitude field must be rejected");
        assert_eq!(err.kind, ErrorKind::Parse);
        assert_eq!(err.path.as_deref(), Some("/spec/attitude/bogus"));
        assert!(
            err.message.contains("bogus"),
            "message must name the unknown field, got: {}",
            err.message
        );
        // The same rejection on the bare DTO (dto-level serde check).
        let mut block = attitude_block();
        block["bogus"] = json!(1.0);
        let err = serde_json::from_value::<AttitudeTelemetryDto>(block)
            .expect_err("deny_unknown_fields must hold on the attitude DTO");
        assert!(
            err.to_string().contains("bogus"),
            "serde message must name the unknown field, got: {err}"
        );

        // Lowering rejections: each error carries /spec/attitude and a
        // message naming the offending field (the core messages).
        let cases: Vec<(AttitudeTelemetryDto, &str)> = vec![
            // Channel length mismatch (2 times vs 1 quaternion).
            (
                AttitudeTelemetryDto {
                    times_s: vec![0.0, 1.0],
                    q_true_bi: vec![Q_ID],
                    epoch_et_s: 0.0,
                },
                "q_bi",
            ),
            // Non-increasing times.
            (
                AttitudeTelemetryDto {
                    times_s: vec![0.0, 0.0],
                    q_true_bi: vec![Q_ID; 2],
                    epoch_et_s: 0.0,
                },
                "times_s",
            ),
            // Non-unit quaternion (norm 1.01, well past the 1e-9
            // tolerance).
            (
                AttitudeTelemetryDto {
                    times_s: vec![0.0, 1.0],
                    q_true_bi: vec![Q_ID, [1.01, 0.0, 0.0, 0.0]],
                    epoch_et_s: 0.0,
                },
                "q_bi[1]",
            ),
            // Non-finite epoch (unreachable from JSON; the helper still
            // guards it).
            (
                AttitudeTelemetryDto {
                    times_s: vec![0.0, 1.0],
                    q_true_bi: vec![Q_ID; 2],
                    epoch_et_s: f64::NAN,
                },
                "epoch_et_s",
            ),
        ];
        for (dto, needle) in cases {
            let err = attitude_into_core(dto, "/spec/attitude")
                .expect_err("the bad attitude block must be rejected by the core lowering");
            assert_eq!(err.kind, ErrorKind::Validation);
            assert_eq!(err.path.as_deref(), Some("/spec/attitude"));
            assert!(
                err.message.contains(needle),
                "message must name '{needle}', got: {}",
                err.message
            );
        }
        // The non-unit case names the offending norm value too.
        let err = attitude_into_core(
            AttitudeTelemetryDto {
                times_s: vec![0.0, 1.0],
                q_true_bi: vec![Q_ID, [1.01, 0.0, 0.0, 0.0]],
                epoch_et_s: 0.0,
            },
            "/spec/attitude",
        )
        .expect_err("a non-unit quaternion must be rejected");
        assert!(
            err.message.contains("1.01") && err.message.contains("unit quaternion"),
            "message must name the value and the unit rule, got: {}",
            err.message
        );

        // Relay mode plus attitude: the frozen v1 rejection, at
        // /spec/attitude, on the validate path...
        let mut spec = relay_spec();
        spec["attitude"] = attitude_block();
        let err = validate("comms-contacts", spec.clone())
            .expect_err("relay mode plus attitude must be rejected");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/attitude"));
        assert!(
            err.message
                .contains("relay mode does not support attitude in v1")
                && err.message.contains("ideal-pointing"),
            "message must carry the frozen relay rejection, got: {}",
            err.message
        );
        // ...and on the run path, BEFORE dispatching to the relay path
        // (NullSpice: nothing beyond the structural gate may run).
        let spice = NullSpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let err = run("comms-contacts", spec, ctx, Backend::Full)
            .expect_err("relay mode plus attitude must be rejected on the run path");
        assert_eq!(err.kind, ErrorKind::Validation);
        assert_eq!(err.path.as_deref(), Some("/spec/attitude"));
    }

    /// C9 row shaping: with attitude absent every sample row serializes
    /// `off_boresight_rad` / `pointing_loss_db` as EXPLICIT nulls (the C4
    /// fixed-column-set precedent) and the top json carries
    /// `attitude_enabled: false` with NO geometric summary keys and no
    /// geometric/lost rows; with populated samples the values round-trip
    /// exactly.
    #[test]
    fn contacts_rows_carry_pointing_columns() {
        let station_results = vec![station_data(
            "dss-14",
            ContactResult {
                windows: vec![synthetic_window(100.0, 220.0, Some(0.9))],
                series: vec![synthetic_sample(100.0, 3.5), synthetic_sample(160.0, 4.1)],
            },
        )];
        let out = combine_projection_outputs(
            build_comms_contacts_output(
                LinkDirection::Downlink,
                false,
                false,
                false,
                &station_results,
                OutputProjection::CanonicalJson,
            )
            .expect("canonical output should build"),
            build_comms_contacts_output(
                LinkDirection::Downlink,
                false,
                false,
                false,
                &station_results,
                OutputProjection::NdjsonRows,
            )
            .expect("row output should build"),
        );

        assert_eq!(out.json["attitude_enabled"], json!(false));
        let station = out.json["stations"][0]
            .as_object()
            .expect("station summary should be an object");
        for key in [
            "geometric_contact_count",
            "geometric_total_duration_s",
            "achieved_total_duration_s",
            "efficiency",
            "degraded_count",
            "lost_count",
        ] {
            assert!(
                !station.contains_key(key),
                "attitude-absent summaries must not carry '{key}'"
            );
        }

        let rows = out.rows.expect("rows should stream");
        assert_eq!(rows.len(), 3);
        assert!(
            rows.iter().all(|r| {
                let kind = r["kind"].as_str().expect("kind should be a string");
                kind != "geometric_contact" && kind != "lost_interval"
            }),
            "attitude-absent runs must emit no geometric/lost rows"
        );
        for row in &rows[1..] {
            let obj = row.as_object().expect("sample row should be an object");
            assert_eq!(row["kind"], json!("sample"));
            for key in ["off_boresight_rad", "pointing_loss_db"] {
                assert!(obj.contains_key(key), "key '{key}' must be present");
                assert!(
                    matches!(obj.get(key), Some(Value::Null)),
                    "'{key}' must be an explicit JSON null"
                );
            }
        }

        // Populated pointing columns round-trip the values exactly.
        let populated = ContactSamplePoint {
            off_boresight_rad: Some(0.0125),
            pointing_loss_db: Some(1.75),
            ..synthetic_sample(160.0, 2.5)
        };
        let row = serde_json::to_value(contact_sample_row("dss-14", &populated))
            .expect("row should serialize");
        assert_eq!(row["off_boresight_rad"], json!(0.0125));
        assert_eq!(row["pointing_loss_db"], json!(1.75));
    }

    /// C9 report shaping: hand-built geometric/achieved window lists flow
    /// through the report-enabled output builder — `geometric_contact`
    /// and `lost_interval` rows appear in the documented per-terminal
    /// order (contact, geometric_contact, lost_interval, sample) with
    /// exact epochs, and the per-station summary matches an in-test
    /// `achieved_vs_geometric` recompute EXACTLY on the f64 fields;
    /// row-count arithmetic stays consistent.
    #[test]
    fn attitude_report_block_shape() {
        // geometric: [100, 200]      [300, 400]
        // achieved:     [120, 200]              (second window fully lost)
        let geometric = vec![
            synthetic_window(100.0, 200.0, Some(0.9)),
            synthetic_window(300.0, 400.0, None),
        ];
        let achieved = vec![synthetic_window(120.0, 200.0, Some(0.8))];
        let report = achieved_vs_geometric(&geometric, &achieved, 1e-3);
        let station_results = vec![StationContactData {
            station_id: "dss-14".to_string(),
            result: ContactResult {
                windows: achieved.clone(),
                series: vec![ContactSamplePoint {
                    off_boresight_rad: Some(0.02),
                    pointing_loss_db: Some(0.5),
                    ..synthetic_sample(150.0, 3.0)
                }],
            },
            attitude: Some(StationAttitudeReport {
                geometric_windows: geometric.clone(),
                report,
            }),
        }];
        let out = combine_projection_outputs(
            build_comms_contacts_output(
                LinkDirection::Downlink,
                false,
                false,
                true,
                &station_results,
                OutputProjection::CanonicalJson,
            )
            .expect("canonical output should build"),
            build_comms_contacts_output(
                LinkDirection::Downlink,
                false,
                false,
                true,
                &station_results,
                OutputProjection::NdjsonRows,
            )
            .expect("row output should build"),
        );

        assert_eq!(out.json["attitude_enabled"], json!(true));
        // Row-count arithmetic: 1 achieved contact + 2 geometric + 2 lost
        // intervals + 1 sample, in the documented per-terminal order.
        let rows = out.rows.expect("rows should stream");
        assert_eq!(rows.len(), 6);
        let kinds: Vec<&str> = rows
            .iter()
            .map(|r| r["kind"].as_str().expect("kind should be a string"))
            .collect();
        assert_eq!(
            kinds,
            [
                "contact",
                "geometric_contact",
                "geometric_contact",
                "lost_interval",
                "lost_interval",
                "sample"
            ]
        );

        // The contact row carries the ACHIEVED window.
        assert_eq!(rows[0]["start_epoch_et_s"], json!(120.0));
        assert_eq!(rows[0]["end_epoch_et_s"], json!(200.0));
        // Geometric rows: the exact ContactRowDto field set with the
        // swapped kind, in window order, exact epochs.
        assert_eq!(rows[1]["station_id"], json!("dss-14"));
        assert_eq!(rows[1]["start_epoch_et_s"], json!(100.0));
        assert_eq!(rows[1]["end_epoch_et_s"], json!(200.0));
        assert_eq!(rows[1]["duration_s"], json!(100.0));
        assert_eq!(rows[1]["tca_epoch_et_s"], json!(150.0));
        assert_eq!(rows[1]["tca_range_km"], json!(1234.5));
        assert_eq!(rows[1]["max_elevation_rad"], json!(0.9));
        assert_eq!(rows[2]["start_epoch_et_s"], json!(300.0));
        assert_eq!(rows[2]["end_epoch_et_s"], json!(400.0));
        // Lost intervals: the exact set difference, in time order.
        assert_eq!(rows[3]["station_id"], json!("dss-14"));
        assert_eq!(rows[3]["start_epoch_et_s"], json!(100.0));
        assert_eq!(rows[3]["end_epoch_et_s"], json!(120.0));
        assert_eq!(rows[3]["duration_s"], json!(20.0));
        assert_eq!(rows[4]["start_epoch_et_s"], json!(300.0));
        assert_eq!(rows[4]["end_epoch_et_s"], json!(400.0));
        assert_eq!(rows[4]["duration_s"], json!(100.0));
        // Sample rows stream last and carry the populated pointing
        // columns.
        assert_eq!(rows[5]["off_boresight_rad"], json!(0.02));
        assert_eq!(rows[5]["pointing_loss_db"], json!(0.5));

        // The per-station summary matches the in-test recompute EXACTLY
        // (f64 equality on the report fields).
        let expected = achieved_vs_geometric(&geometric, &achieved, 1e-3);
        assert_eq!(expected.geometric_total_s, 200.0);
        assert_eq!(expected.achieved_total_s, 80.0);
        assert_eq!(expected.efficiency, 0.4);
        let station = &out.json["stations"][0];
        assert_eq!(station["station_id"], json!("dss-14"));
        assert_eq!(station["contact_count"], json!(1));
        assert_eq!(station["geometric_contact_count"], json!(2));
        assert_eq!(
            station["geometric_total_duration_s"],
            json!(expected.geometric_total_s)
        );
        assert_eq!(
            station["achieved_total_duration_s"],
            json!(expected.achieved_total_s)
        );
        assert_eq!(station["efficiency"], json!(expected.efficiency));
        assert_eq!(station["degraded_count"], json!(1));
        assert_eq!(station["lost_count"], json!(1));
        // Top-level counts stay achieved-only.
        assert_eq!(out.json["contact_count"], json!(1));
        assert_eq!(out.json["sample_count"], json!(1));
        assert_eq!(out.json["station_count"], json!(1));
    }

    /// MILESTONE KEY TEST (C9 transport): the canonical `comms-contacts`
    /// example now carries the minimal inline attitude block and passes
    /// the full validate chain (also auto-covered by
    /// `roundtrip_examples.rs` on both feature builds, schema_version
    /// "1").
    #[test]
    fn contacts_example_validates() {
        let spec = contacts_example_spec();
        // The attitude channel must cover the FULL default link span (the
        // 0..5400 s propagation grid): see
        // `comms_contacts_example_attitude_covers_default_time_span`.
        assert_eq!(spec["attitude"]["times_s"], json!([0.0, 5400.0]));
        assert_eq!(
            spec["attitude"]["q_true_bi"],
            json!([[1.0, 0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]])
        );
        assert_eq!(spec["attitude"]["epoch_et_s"], json!(0.0));
        validate("comms-contacts", spec)
            .expect("canonical comms-contacts example with the attitude block should validate");
    }
}
