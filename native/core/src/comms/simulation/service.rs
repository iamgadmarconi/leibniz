//! `CommsSimulationService` (C6, application layer): bridges the C2
//! `ContactService` / C5 `RelayContactService` into the recorder
//! fill/drain march ([`DataFlowSim`]) and assembles the analysis-layer
//! [`CommsTelemetry`].
//!
//! FROZEN conventions: v1 scope is IDEAL POINTING and NO POWER GATING
//! (the C9 attitude seam and C7 power seam, respectively);
//! `margin_db = achieved - required` and the link closes iff
//! `margin_db >= closure_threshold_db`; time is TDB `et` seconds; fully
//! deterministic — no RNG (bit-identical replay is a test invariant).
//!
//! FROZEN service choices (each documented at its step inside
//! [`CommsSimulationService::simulate`]):
//! - `sim_step_s = None` selects the FROZEN default march grid: the
//!   source's own contact sample grid, with INDEX-identical series
//!   lookup (`j = i`, no float math — the grids share the single-home
//!   `sample_count` / `start + i * step` construction);
//! - an explicit `sim_step_s` marches its own grid with ZOH floor-index
//!   lookup into the source series, computed on the RELATIVE offset
//!   `i * dt` with an integer snap (see [`zoh_source_index`]) — never
//!   on absolute grid times, whose epoch-scale rounding can floor to
//!   the previous source sample;
//! - the drain gate is response-window membership with BOTH endpoints
//!   inclusive (`t >= start_epoch_et && t <= end_epoch_et`); window
//!   edges between grid samples quantize to the grid (the documented v1
//!   ZOH approximation, matching `comms/simulation/flow.rs`);
//! - scheduled drain rate: the C4 modem achieved information rate
//!   (`rate * (1 - FER)`) when the modem layer is present, else the raw
//!   information bit rate (FER `0.0` — ideal coding); relay paths
//!   always use the path bit rate (no modem on relay paths in v1 — the
//!   C5 freeze); the scheduled rate is then scaled by the request's
//!   `overhead_efficiency` (the FROZEN throughput convention's
//!   framing/protocol overhead as a single efficiency factor — no
//!   protocol stack in v1).

use crate::{
    analysis::{access::AccessWindow, comms::CommsTelemetry},
    comms::{
        contacts::{ContactRequest, ContactSamplePoint, ContactService},
        link::service::{SAMPLE_GRID_SNAP_REL_TOL, sample_count},
        relay::{RelayContactRequest, RelayContactService, RelayEndToEndSample},
        simulation::{
            flow::{DataFlowInput, DataFlowSim, MAX_DATA_FLOW_SAMPLES},
            profile::DataGenerationProfile,
        },
    },
    mission::comms::RecorderSpec,
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        observability::run_observed,
        validation::{Validatable, Validated},
    },
};

/// Which contact machinery supplies the RF-feasible windows and the
/// per-sample drain rates for the data-flow march: one link or one
/// bent-pipe relay path feeds the recorder drain.
///
/// The service is deliberately direction-agnostic — the drain schedule
/// abstracts which end owns the buffer — and the transport layer
/// restricts the v1 operation to downlink.
#[expect(
    clippy::large_enum_variant,
    reason = "one request per simulation run, never stored in bulk; the \
              two-variant shape is the frozen C6 scaffold contract"
)]
#[derive(Debug, Clone)]
pub enum ContactSource {
    /// Direct space-to-ground contact search (C2 `ContactService`).
    Ground(ContactRequest),
    /// Bent-pipe relay contact search (C5 `RelayContactService`).
    Relay(RelayContactRequest),
}

impl ContactSource {
    /// Absolute `(start_et_s, end_et_s)` evaluation span of the embedded
    /// contact search, TDB seconds.
    fn time_span(&self) -> (f64, f64) {
        match self {
            Self::Ground(request) => request.link.time_span,
            Self::Relay(request) => request.time_span,
        }
    }

    /// Contact-search sample step of the embedded request, seconds — the
    /// FROZEN default march grid when `sim_step_s` is `None` (plan: step
    /// from config, default tied to contact sampling).
    fn sample_step_s(&self) -> f64 {
        match self {
            Self::Ground(request) => request.link.sample_step_s,
            Self::Relay(request) => request.sample_step_s,
        }
    }

    /// The modem-absent fallback drain rate, bit/s: the raw information
    /// bit rate (FROZEN fallback — FER `0.0`, ideal coding). Ground
    /// sources use the link's rate; relay sources use the path's
    /// end-to-end rate read from `legs()[0]` — bit-equal across every
    /// leg by `RelayPath::validate` rule 8 (the C5 freeze: one
    /// end-to-end information rate).
    fn fallback_rate_bps(&self) -> f64 {
        match self {
            Self::Ground(request) => request.link.bit_rate_bps,
            Self::Relay(request) => request.path.legs()[0].bit_rate_bps,
        }
    }
}

/// Validated-input request for one comms data-flow simulation.
#[derive(Debug, Clone)]
pub struct CommsSimulationRequest {
    /// The contact search supplying windows and per-sample drain rates.
    pub source: ContactSource,
    /// Onboard data-generation profile (times relative to sim start).
    pub generation: DataGenerationProfile,
    /// Onboard recorder capacity / initial-fill spec.
    pub recorder: RecorderSpec,
    /// Data-flow march step, seconds; `None` selects the FROZEN default:
    /// the recorder march runs on the source's own contact sample grid.
    pub sim_step_s: Option<f64>,
    /// Framing/protocol overhead as a single efficiency factor in
    /// `(0.0, 1.0]` (the FROZEN throughput convention — no protocol
    /// stack in v1): the scheduled drain rate handed to the march is
    /// `rate * (1 - FER) * overhead_efficiency`. `1.0` means no
    /// overhead. The Eb/N0 chain is NOT affected (the factor scales the
    /// drained volume, never the RF-side bit rate).
    pub overhead_efficiency: f64,
}

/// Scalar summary of one comms data-flow simulation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CommsSimulationSummary {
    /// Total generated volume, bits.
    pub total_generated_bits: f64,
    /// Total downlinked volume, bits.
    pub total_downlinked_bits: f64,
    /// Total dropped (overflow) volume, bits.
    pub total_dropped_bits: f64,
    /// Peak recorder fill, bits.
    pub peak_fill_bits: f64,
    /// Recorder fill at the final sample, bits.
    pub final_fill_bits: f64,
    /// Number of RF-feasible contact windows in the run.
    pub pass_count: usize,
    /// Number of samples in the marched series.
    pub sample_count: usize,
}

/// Full response of one comms data-flow simulation: the telemetry SoA,
/// the contact windows, and the scalar summary.
#[derive(Debug, Clone)]
pub struct CommsSimulationResponse {
    /// Per-sample telemetry SoA (analysis-layer frozen C6 contract).
    pub telemetry: CommsTelemetry,
    /// RF-feasible contact windows from the underlying search (the C5
    /// end-to-end windows for a relay source).
    pub windows: Vec<AccessWindow>,
    /// Scalar summary of the run.
    pub summary: CommsSimulationSummary,
}

impl Validatable for CommsSimulationRequest {
    /// Validate the request: the embedded contact-source request (at ITS
    /// OWN `Validatable` boundary), the generation profile, the recorder
    /// spec, and the optional explicit march step.
    ///
    /// Rules, in check order (every rejection names the field):
    /// - (a) the embedded [`ContactRequest`] / [`RelayContactRequest`]
    ///   passes its own validation (the validated inner is re-wrapped);
    /// - (b) the [`DataGenerationProfile`] validates;
    /// - (c) the [`RecorderSpec`] validates (defense in depth: an
    ///   invalid spec is unconstructible through its public API);
    /// - (d) `sim_step_s`, when `Some(dt)`: `dt` finite and strictly
    ///   positive, and the derived sim sample count over the source time
    ///   span (single-home grid-snap `sample_count`) at most
    ///   [`MAX_DATA_FLOW_SAMPLES`];
    /// - (e) `overhead_efficiency` finite, strictly positive, and at
    ///   most `1.0`.
    fn validate(self) -> LeibnizResult<Validated<Self>> {
        let Self {
            source,
            generation,
            recorder,
            sim_step_s,
            overhead_efficiency,
        } = self;

        // (a) The embedded source request validates at its own boundary.
        let source = match source {
            ContactSource::Ground(request) => {
                ContactSource::Ground(request.validate()?.into_inner())
            }
            ContactSource::Relay(request) => ContactSource::Relay(request.validate()?.into_inner()),
        };

        // (b) Generation profile.
        generation.validate()?;

        // (c) Recorder spec (defense in depth — see the doc above).
        recorder.validate()?;

        // (d) Explicit march step: finite, strictly positive, and within
        //     the sample cap over the source span. The `None` default
        //     needs no cap check here: the source's own grid is already
        //     capped by its request validation, and `DataFlowSim::run`
        //     re-guards the cap defensively.
        if let Some(dt) = sim_step_s {
            if !dt.is_finite() || dt <= 0.0 {
                return Err(LeibnizError::validation(format!(
                    "comms simulation sim_step_s must be finite and > 0, got {dt}"
                )));
            }
            let (start, end) = source.time_span();
            let count = sample_count(start, end, dt);
            if count > MAX_DATA_FLOW_SAMPLES as f64 {
                return Err(LeibnizError::validation(format!(
                    "comms simulation sim_step_s = {dt} yields {count} samples over the source \
                     time span ({start}, {end}), exceeding the supported limit \
                     MAX_DATA_FLOW_SAMPLES = {MAX_DATA_FLOW_SAMPLES}"
                )));
            }
        }

        // (e) Overhead efficiency: a single factor in (0.0, 1.0] (the
        //     FROZEN throughput convention's framing/protocol overhead).
        if !overhead_efficiency.is_finite()
            || overhead_efficiency <= 0.0
            || overhead_efficiency > 1.0
        {
            return Err(LeibnizError::validation(format!(
                "comms simulation overhead_efficiency must be finite, > 0, and <= 1, \
                 got {overhead_efficiency}"
            )));
        }

        Ok(Validated::new(Self {
            source,
            generation,
            recorder,
            sim_step_s,
            overhead_efficiency,
        }))
    }
}

/// The engine-produced per-sample source series feeding the march's ZOH
/// lookup (module-private): both variants expose the margin column; only
/// ground series carry the C4 modem achieved-rate column.
enum SourceSeries {
    /// C2 ground contact series.
    Ground(Vec<ContactSamplePoint>),
    /// C5 composed end-to-end relay series.
    Relay(Vec<RelayEndToEndSample>),
}

impl SourceSeries {
    /// Number of samples in the source series.
    fn len(&self) -> usize {
        match self {
            Self::Ground(series) => series.len(),
            Self::Relay(series) => series.len(),
        }
    }

    /// Link margin of sample `j`, dB (FROZEN sign: `margin_db =
    /// achieved - required`; the relay variant carries the composed
    /// transparent-transponder margin).
    fn margin_db(&self, j: usize) -> f64 {
        match self {
            Self::Ground(series) => series[j].margin_db,
            Self::Relay(series) => series[j].margin_db,
        }
    }

    /// SCHEDULED drain rate of sample `j`, bit/s. Ground samples use the
    /// C4 modem column (`achieved_info_rate_bps`, `rate * (1 - FER)`)
    /// when the modem layer is present, else `fallback_rate_bps` (FROZEN
    /// modem-absent fallback: the raw information bit rate, FER `0.0` —
    /// ideal coding). Relay samples always use `fallback_rate_bps` (no
    /// modem on relay paths in v1 — the C5 freeze). The closure gate is
    /// NOT applied here: `DataFlowSim` gates on `link_closed`. The
    /// caller scales the result by the request's `overhead_efficiency`.
    fn scheduled_drain_rate_bps(&self, j: usize, fallback_rate_bps: f64) -> f64 {
        match self {
            Self::Ground(series) => series[j]
                .achieved_info_rate_bps
                .unwrap_or(fallback_rate_bps),
            Self::Relay(_) => fallback_rate_bps,
        }
    }
}

/// ZOH source-series index for sim sample `i` on an explicit march grid:
/// `floor(i * dt / source_step_s)`, clamped to the series end.
///
/// The ratio is computed on the RELATIVE offset `i * dt` — NEVER on the
/// absolute grid time `t_i - start`: for realistic `et` epochs (ulp of
/// order 1e-7 s near 8e8 s) that subtraction rounds at the epoch's ulp
/// and can land just below a source-knot boundary, flooring to the
/// PREVIOUS source sample even when the sim timestamp is bit-identical
/// to the source sample's. A ratio within [`SAMPLE_GRID_SNAP_REL_TOL`]
/// (relative) of an integer snaps to it before flooring — the same
/// single-home snap rule as the grid-count formula — so grid-coincident
/// sim samples always map to the coincident source sample.
fn zoh_source_index(i: usize, dt: f64, source_step_s: f64, series_len: usize) -> usize {
    let ratio = i as f64 * dt / source_step_s;
    let nearest = ratio.round();
    let snapped = if (ratio - nearest).abs() <= SAMPLE_GRID_SNAP_REL_TOL * nearest.max(1.0) {
        nearest
    } else {
        ratio.floor()
    };
    (snapped as usize).min(series_len - 1)
}

/// Application service: contact search, then data-flow march, then
/// telemetry assembly.
pub struct CommsSimulationService;

impl CommsSimulationService {
    /// Run one comms data-flow simulation over the requested contacts.
    ///
    /// Steps (FROZEN choices restated inline):
    /// 1. validate the request and destructure it;
    /// 2. read the source scalars (`time_span`, `sample_step_s`, the
    ///    modem-absent fallback rate) BEFORE moving the request into the
    ///    engine;
    /// 3. run the engine: ground sources through
    ///    `ContactService::compute` (no extra constraints), relay
    ///    sources through `RelayContactService::compute` whose
    ///    `end_to_end_windows` become the response windows; engine
    ///    errors propagate loudly (service convention);
    /// 4. build the sim grid `t_i = start + i * dt` with
    ///    `dt = sim_step_s.unwrap_or(source_step)` and the single-home
    ///    grid-snap `sample_count` (never re-derived);
    /// 5. build the per-sample margin / link-closed / scheduled-drain
    ///    vectors (index-identical lookup on the default grid, ZOH floor
    ///    index — [`zoh_source_index`], relative-offset arithmetic with
    ///    integer snap — on an explicit grid; the closure gate is window
    ///    membership with both endpoints inclusive; the scheduled drain
    ///    is scaled by `overhead_efficiency`);
    /// 6. march [`DataFlowSim`] (which applies the closure gate);
    /// 7. assemble [`CommsTelemetry`] and DEFENSIVELY re-validate it
    ///    (defense in depth — errors propagate);
    /// 8. reduce the summary from the marched channels;
    /// 9. respond.
    ///
    /// # Errors
    ///
    /// Request validation errors, engine errors, march input errors, and
    /// telemetry-shape errors all propagate loudly.
    pub fn simulate(
        request: CommsSimulationRequest,
        ctx: Context<'_>,
    ) -> LeibnizResult<CommsSimulationResponse> {
        run_observed("comms.simulate", || {
            // (1) Validate and destructure.
            let CommsSimulationRequest {
                source,
                generation,
                recorder,
                sim_step_s,
                overhead_efficiency,
            } = request.validate()?.into_inner();

            // (2) Source scalars, read BEFORE the move into the engine.
            let (start, end) = source.time_span();
            let source_step_s = source.sample_step_s();
            let fallback_rate_bps = source.fallback_rate_bps();

            // (3) Run the engine; errors propagate loudly.
            let (windows, series) = match source {
                ContactSource::Ground(contact_request) => {
                    let result = ContactService::compute(contact_request, &[], ctx)?;
                    (result.windows, SourceSeries::Ground(result.series))
                }
                ContactSource::Relay(relay_request) => {
                    let result = RelayContactService::compute(relay_request, ctx)?;
                    (
                        result.end_to_end_windows,
                        SourceSeries::Relay(result.series),
                    )
                }
            };

            // (4) Sim grid: the single-home grid-snap counter, never
            //     re-derived. On the default grid the count equals the
            //     source series length by construction (identical
            //     formula) — checked defensively, mirroring the relay
            //     grid-contract convention.
            let dt = sim_step_s.unwrap_or(source_step_s);
            let n = sample_count(start, end, dt) as usize;
            let series_len = series.len();
            if series_len == 0 {
                return Err(LeibnizError::runtime(
                    "comms simulation: the contact engine returned an empty series; the \
                     deterministic sample grid contract was violated",
                ));
            }
            if sim_step_s.is_none() && series_len != n {
                return Err(LeibnizError::runtime(format!(
                    "comms simulation: source series length {series_len} differs from the \
                     derived grid count {n}; the shared deterministic sample grid contract was \
                     violated"
                )));
            }

            // (5) Per-sample parallel vectors.
            let mut times_s = Vec::with_capacity(n);
            let mut margin_db = Vec::with_capacity(n);
            let mut link_closed = Vec::with_capacity(n);
            let mut drain_rate_bps = Vec::with_capacity(n);
            for i in 0..n {
                // Grid time as the PRODUCT (never repeated addition):
                // the exact formula the contact engines march, so the
                // default grid reproduces the source times bit-for-bit.
                let t_i = start + i as f64 * dt;
                // (5a) Source-series index: FROZEN — the default grid
                // uses j = i DIRECTLY (no float math; the lengths agree
                // by construction, checked above); an explicit grid does
                // a ZOH floor-index lookup on the RELATIVE offset i * dt
                // with an integer snap (never on t_i - start, whose
                // epoch-scale rounding can floor to the previous source
                // sample), clamped to the series end.
                let j = if sim_step_s.is_none() {
                    i
                } else {
                    zoh_source_index(i, dt, source_step_s, series_len)
                };
                times_s.push(t_i);
                // (5b) Margin column (both variants expose it).
                margin_db.push(series.margin_db(j));
                // (5c) FROZEN closure gate: t_i inside ANY response
                // window, BOTH endpoints inclusive — the plan's drain
                // during contact intervals from the C2/C5 windows.
                // Window edges between grid samples quantize to the
                // grid (documented v1 ZOH approximation).
                link_closed.push(
                    windows
                        .iter()
                        .any(|w| t_i >= w.start_epoch_et && t_i <= w.end_epoch_et),
                );
                // (5d) Scheduled drain rate, scaled by the FROZEN
                // framing/protocol overhead efficiency factor; the
                // closure gate itself is applied INSIDE DataFlowSim via
                // link_closed.
                drain_rate_bps.push(
                    series.scheduled_drain_rate_bps(j, fallback_rate_bps) * overhead_efficiency,
                );
            }

            // (6) The recorder march.
            let flow = DataFlowSim::run(&DataFlowInput {
                profile: &generation,
                recorder: &recorder,
                step_s: dt,
                drain_rate_bps: &drain_rate_bps,
                link_closed: &link_closed,
            })?;

            // (7) Telemetry assembly plus DEFENSIVE shape re-validation
            //     (defense in depth; errors propagate).
            let telemetry = CommsTelemetry {
                times_s,
                capacity_bits: recorder.capacity_bits(),
                recorder_fill_bits: flow.fill_bits,
                generation_rate_bps: flow.generation_rate_bps,
                downlink_rate_bps: flow.downlink_rate_bps,
                margin_db,
                link_closed,
                cumulative_generated_bits: flow.cumulative_generated_bits,
                cumulative_downlinked_bits: flow.cumulative_downlinked_bits,
                cumulative_dropped_bits: flow.cumulative_dropped_bits,
            };
            telemetry.validate()?;

            // (8) Summary: totals from the LAST cumulative entries; the
            //     peak is a max-fold over the fill channel (NaN-free by
            //     construction — the telemetry just validated).
            let last = n - 1;
            let summary = CommsSimulationSummary {
                total_generated_bits: telemetry.cumulative_generated_bits[last],
                total_downlinked_bits: telemetry.cumulative_downlinked_bits[last],
                total_dropped_bits: telemetry.cumulative_dropped_bits[last],
                peak_fill_bits: telemetry
                    .recorder_fill_bits
                    .iter()
                    .copied()
                    .fold(f64::NEG_INFINITY, f64::max),
                final_fill_bits: telemetry.recorder_fill_bits[last],
                pass_count: windows.len(),
                sample_count: n,
            };

            // (9) Response.
            Ok(CommsSimulationResponse {
                telemetry,
                windows,
                summary,
            })
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        analysis::{access::AccessConfig, coverage::station::GroundStationSpec},
        comms::{
            link::{budget::LinkDirection, pattern::GainPattern, service::LinkBudgetRequest},
            modem::{ModemConfig, acm::AcmConfig},
            network::{
                link::{LinkEnd, LinkSpec},
                relay::RelayPath,
                terminal::GroundTerminalSpec,
            },
        },
        dynamics::{
            dynamics::context::{StateLayout, UnitSystem},
            trajectory::{Trajectory, TrajectoryMetadata},
        },
        environment::{
            bodies::BodyRegistry,
            frames::{Frame, FrameAxes, FrameOrigin, InertialAxes},
            rf::RfPropagationConfig,
            spice::SpiceBackend,
        },
        mission::comms::{
            AntennaSpec, CommsSubsystem, Polarization, ReceiverNoise, ReceiverSpec,
            TransmitterSpec, TransponderSpec,
        },
    };

    // -----------------------------------------------------------------
    // Per-module SpiceBackend stub (contacts.rs / relay.rs test idiom)
    // -----------------------------------------------------------------

    fn identity6() -> [[f64; 6]; 6] {
        let mut m = [[0.0; 6]; 6];
        for (i, row) in m.iter_mut().enumerate() {
            row[i] = 1.0;
        }
        m
    }

    /// SPICE stub whose body-fixed rotation is the identity, so ECEF
    /// equals J2000 and the flyby geometry has closed forms.
    struct IdentitySpice;
    impl SpiceBackend for IdentitySpice {
        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }
        fn validate_body_fixed_frame(&self, _: &str) -> LeibnizResult<String> {
            Ok("IAU_EARTH".to_string())
        }
        fn pxform(&self, _: &str, _: &str, _: f64) -> LeibnizResult<[[f64; 3]; 3]> {
            unimplemented!()
        }
        fn sxform(&self, _: &str, _: &str, _: f64) -> LeibnizResult<[[f64; 6]; 6]> {
            Ok(identity6())
        }
        fn spkezr(&self, _: &str, _: f64, _: &str, _: &str, _: &str) -> LeibnizResult<[f64; 6]> {
            unimplemented!()
        }
    }

    // -----------------------------------------------------------------
    // Fixtures: the contacts.rs flyby chain (Gaussian antennas, station
    // at lat 0, lon 0, 30 deg mask) and the relay.rs bent pipe
    // -----------------------------------------------------------------

    const GROUND_FREQUENCY_HZ: f64 = 7.15e9;
    const GROUND_POWER_W: f64 = 100.0;
    const GROUND_PEAK_GAIN_DBI: f64 = 60.0;
    const GROUND_TEMP_K: f64 = 100.0;
    const SC_FREQUENCY_HZ: f64 = 8.425e9;
    const SC_POWER_W: f64 = 20.0;
    const SC_LINE_LOSS_DB: f64 = 1.5;
    const SC_PEAK_GAIN_DBI: f64 = 40.0;
    const BIT_RATE_BPS: f64 = 2.0e6;
    const REQUIRED_EBN0_DB: f64 = 4.4;
    const MASK_DEG: f64 = 30.0;

    /// Flyby geometry constants: `y(t) = FLYBY_Y0 + FLYBY_VY * t` km with
    /// the spacecraft x pinned 1000 km above the station under the
    /// identity rotation; the 30 deg mask window is approximately
    /// [253.59, 946.41] s.
    const FLYBY_Y0_KM: f64 = -3000.0;
    const FLYBY_VY_KM_S: f64 = 5.0;

    /// Ground-source span/step. The step is a POWER OF TWO so
    /// `(rate * dt) / dt == rate` bit-exactly for every finite rate —
    /// the achieved (post-clamp) drain rate round-trips the scheduled
    /// rate wherever the recorder is not starving.
    const GROUND_SPAN: (f64, f64) = (0.0, 1216.0);
    const GROUND_STEP_S: f64 = 64.0;

    /// Relay-source span/step (the relay.rs fixture values; `2e6 * 60`
    /// and its division back by 60 are exact in f64).
    const RELAY_SPAN: (f64, f64) = (0.0, 1200.0);
    const RELAY_STEP_S: f64 = 60.0;

    fn gaussian(peak_gain_dbi: f64) -> GainPattern {
        GainPattern::Gaussian {
            peak_gain_dbi,
            half_power_beamwidth_rad: 0.02,
        }
    }

    fn ground_terminal() -> GroundTerminalSpec {
        let station = GroundStationSpec::new("gs", 0.0, 0.0).with_min_elevation_deg(MASK_DEG);
        GroundTerminalSpec::new(station)
            .with_antennas(vec![
                AntennaSpec::new(
                    "dish",
                    [0.0, 0.0, 0.0],
                    [0.0, 0.0, 1.0],
                    [1.0, 0.0, 0.0],
                    gaussian(GROUND_PEAK_GAIN_DBI),
                    Polarization::Rhcp,
                )
                .expect("ground antenna should build"),
            ])
            .expect("antennas should validate")
            .with_transmitters(vec![
                TransmitterSpec::new("gs-tx", GROUND_FREQUENCY_HZ, GROUND_POWER_W, 0.0, "dish")
                    .expect("ground transmitter should build"),
            ])
            .expect("transmitters should validate")
            .with_receivers(vec![
                ReceiverSpec::new(
                    "gs-rx",
                    "dish",
                    ReceiverNoise::SystemNoiseTemperature {
                        temp_k: GROUND_TEMP_K,
                    },
                    0.0,
                )
                .expect("ground receiver should build"),
            ])
            .expect("receivers should validate")
    }

    fn spacecraft_subsystem() -> CommsSubsystem {
        CommsSubsystem::new()
            .with_antennas(vec![
                AntennaSpec::new(
                    "hga",
                    [0.0, 0.0, 1.0],
                    [0.0, 0.0, 1.0],
                    [1.0, 0.0, 0.0],
                    gaussian(SC_PEAK_GAIN_DBI),
                    Polarization::Rhcp,
                )
                .expect("spacecraft antenna should build"),
            ])
            .expect("antennas should validate")
            .with_transmitters(vec![
                TransmitterSpec::new("sc-tx", SC_FREQUENCY_HZ, SC_POWER_W, SC_LINE_LOSS_DB, "hga")
                    .expect("spacecraft transmitter should build"),
            ])
            .expect("transmitters should validate")
            .with_receivers(vec![
                ReceiverSpec::new(
                    "sc-rx",
                    "hga",
                    ReceiverNoise::SystemNoiseTemperature { temp_k: 300.0 },
                    0.5,
                )
                .expect("spacecraft receiver should build"),
            ])
            .expect("receivers should validate")
    }

    /// Earth-centered J2000 trajectory with a knot every 60 s of
    /// `[0, t_end]` holding the given per-knot state closure (the
    /// contacts.rs fixture idiom).
    fn knotted_trajectory(t_end_s: f64, state_at: impl Fn(f64) -> [f64; 6]) -> Trajectory {
        let n_knots = (t_end_s / 60.0) as usize;
        let times: Vec<f64> = (0..=n_knots).map(|i| 60.0 * i as f64).collect();
        let mut states = Vec::with_capacity(times.len() * 6);
        for &t in &times {
            states.extend_from_slice(&state_at(t));
        }
        let frame = Frame {
            origin: FrameOrigin::CentralBody("earth".into()),
            axes: FrameAxes::Inertial(InertialAxes::J2000),
        };
        let meta = TrajectoryMetadata {
            epoch_et: Some(0.0),
            state_layout: StateLayout::Translational6,
            accepted_steps: times.len(),
            rejected_steps: 0,
        };
        Trajectory::new(
            times,
            states,
            6,
            frame,
            UnitSystem::DimensionalKm,
            meta,
            None,
        )
        .expect("fixture trajectory should build")
    }

    /// Straight-line flyby: position `[7378.137, y0 + vy*t, 0]`, velocity
    /// `[0, vy, 0]`, knots covering the ground span.
    fn flyby_trajectory() -> Trajectory {
        knotted_trajectory(1260.0, |t| {
            [
                7378.137,
                FLYBY_Y0_KM + FLYBY_VY_KM_S * t,
                0.0,
                0.0,
                FLYBY_VY_KM_S,
                0.0,
            ]
        })
    }

    /// C4 modem fixture (the contacts.rs 4-rung DVB-S2 ladder under
    /// threshold-hysteresis ACM).
    fn modem_config() -> ModemConfig {
        ModemConfig {
            symbol_rate_hz: 5.0e6,
            modcod_ids: [
                "dvbs2-qpsk-1/2",
                "dvbs2-qpsk-3/4",
                "dvbs2-8psk-3/4",
                "dvbs2-16apsk-3/4",
            ]
            .iter()
            .map(|id| id.to_string())
            .collect(),
            acm: AcmConfig::ThresholdHysteresis {
                up_threshold_db: 3.0,
                down_threshold_db: -1.0,
                initial_modcod_id: None,
            },
        }
    }

    /// Ground contact source over the flyby: downlink with a hugely
    /// negative threshold, so the windows equal the 30 deg elevation
    /// windows (one pass).
    fn ground_contact_request(modem: Option<ModemConfig>) -> ContactRequest {
        ContactRequest {
            link: LinkBudgetRequest {
                trajectory: flyby_trajectory(),
                terminal: ground_terminal(),
                spacecraft_comms: spacecraft_subsystem(),
                direction: LinkDirection::Downlink,
                transmitter: "sc-tx".to_string(),
                receiver: "gs-rx".to_string(),
                bit_rate_bps: BIT_RATE_BPS,
                required_ebn0_db: REQUIRED_EBN0_DB,
                time_span: GROUND_SPAN,
                sample_step_s: GROUND_STEP_S,
                rf_propagation: RfPropagationConfig::FreeSpaceOnly,
                central_mu_km3_s2: 0.0,
                modem,
            },
            closure_threshold_db: -1.0e6,
            access_config: AccessConfig::default(),
        }
    }

    /// Recorder big enough that no in-window step ever starves (drain per
    /// step at most ~1e9 bits against a 1e11 initial stock).
    fn big_recorder() -> RecorderSpec {
        RecorderSpec::new(1.0e12, 1.0e11).expect("recorder should build")
    }

    fn ground_request(
        modem: Option<ModemConfig>,
        sim_step_s: Option<f64>,
    ) -> CommsSimulationRequest {
        CommsSimulationRequest {
            source: ContactSource::Ground(ground_contact_request(modem)),
            generation: DataGenerationProfile::ConstantRate { rate_bps: 1000.0 },
            recorder: big_recorder(),
            sim_step_s,
            overhead_efficiency: 1.0,
        }
    }

    // ----- Relay fixture (the relay.rs symmetric bent pipe) -----------

    fn relay_antenna(name: &str) -> AntennaSpec {
        AntennaSpec::new(
            name,
            [0.0, 0.0, 1.0],
            [0.0, 0.0, 1.0],
            [1.0, 0.0, 0.0],
            gaussian(SC_PEAK_GAIN_DBI),
            Polarization::Rhcp,
        )
        .expect("antenna should build")
    }

    /// Relay-side ground terminal (mirrored chains on one carrier both
    /// directions; translation 0.0 is allowed).
    fn relay_ground_terminal() -> GroundTerminalSpec {
        let station = GroundStationSpec::new("gs", 0.0, 0.0).with_min_elevation_deg(MASK_DEG);
        GroundTerminalSpec::new(station)
            .with_antennas(vec![relay_antenna("dish")])
            .expect("antennas should validate")
            .with_transmitters(vec![
                TransmitterSpec::new(
                    "gs-tx",
                    SC_FREQUENCY_HZ,
                    SC_POWER_W,
                    SC_LINE_LOSS_DB,
                    "dish",
                )
                .expect("ground transmitter should build"),
            ])
            .expect("transmitters should validate")
            .with_receivers(vec![
                ReceiverSpec::new(
                    "gs-rx",
                    "dish",
                    ReceiverNoise::SystemNoiseTemperature { temp_k: 300.0 },
                    0.5,
                )
                .expect("ground receiver should build"),
            ])
            .expect("receivers should validate")
    }

    /// Relay node: uplink receiver on `up-ant`, downlink transmitter on
    /// `down-ant`, junction transponder with translation 0.
    fn relay_subsystem() -> CommsSubsystem {
        CommsSubsystem::new()
            .with_antennas(vec![relay_antenna("up-ant"), relay_antenna("down-ant")])
            .expect("antennas should validate")
            .with_transmitters(vec![
                TransmitterSpec::new(
                    "relay-tx",
                    SC_FREQUENCY_HZ,
                    SC_POWER_W,
                    SC_LINE_LOSS_DB,
                    "down-ant",
                )
                .expect("relay transmitter should build"),
            ])
            .expect("transmitters should validate")
            .with_receivers(vec![
                ReceiverSpec::new(
                    "relay-rx",
                    "up-ant",
                    ReceiverNoise::SystemNoiseTemperature { temp_k: 300.0 },
                    0.5,
                )
                .expect("relay receiver should build"),
            ])
            .expect("receivers should validate")
            .with_transponders(vec![
                TransponderSpec::new("xpond", "up-ant", "down-ant", 0.0, 100.0)
                    .expect("transponder should build"),
            ])
            .expect("transponders should validate")
    }

    /// Flyby covering the relay span (relay.rs fixture geometry).
    fn relay_flyby_trajectory() -> Trajectory {
        knotted_trajectory(1200.0, |t| {
            [
                7378.137,
                FLYBY_Y0_KM + FLYBY_VY_KM_S * t,
                0.0,
                0.0,
                FLYBY_VY_KM_S,
                0.0,
            ]
        })
    }

    fn relay_leg(tx: LinkEnd, transmitter: &str, rx: LinkEnd, receiver: &str) -> LinkSpec {
        LinkSpec {
            tx,
            transmitter: transmitter.to_string(),
            rx,
            receiver: receiver.to_string(),
            bit_rate_bps: BIT_RATE_BPS,
            required_ebn0_db: REQUIRED_EBN0_DB,
            rf_propagation: RfPropagationConfig::FreeSpaceOnly,
            modem: None,
        }
    }

    /// The two-leg ground-relay-ground bent pipe over the SAME station
    /// with mirrored chains (relay.rs fixture).
    fn bent_pipe_path() -> RelayPath {
        let uplink = relay_leg(
            LinkEnd::GroundTerminal {
                terminal: relay_ground_terminal(),
            },
            "gs-tx",
            LinkEnd::SpacecraftAntenna {
                trajectory: relay_flyby_trajectory(),
                comms: relay_subsystem(),
            },
            "relay-rx",
        );
        let downlink = relay_leg(
            LinkEnd::SpacecraftAntenna {
                trajectory: relay_flyby_trajectory(),
                comms: relay_subsystem(),
            },
            "relay-tx",
            LinkEnd::GroundTerminal {
                terminal: relay_ground_terminal(),
            },
            "gs-rx",
        );
        RelayPath::new(vec![uplink, downlink], vec!["xpond".to_string()])
            .expect("bent-pipe path should build")
    }

    fn relay_contact_request() -> RelayContactRequest {
        RelayContactRequest {
            path: bent_pipe_path(),
            occluders: Vec::new(),
            skimming_altitude_km: 0.0,
            closure_threshold_db: 0.0,
            time_span: RELAY_SPAN,
            sample_step_s: RELAY_STEP_S,
            central_mu_km3_s2: 0.0,
            access_config: AccessConfig::default(),
        }
    }

    fn relay_request() -> CommsSimulationRequest {
        CommsSimulationRequest {
            source: ContactSource::Relay(relay_contact_request()),
            generation: DataGenerationProfile::ConstantRate { rate_bps: 1000.0 },
            recorder: big_recorder(),
            sim_step_s: None,
            overhead_efficiency: 1.0,
        }
    }

    // ----- Shared helpers ----------------------------------------------

    fn simulate_with_identity_spice(
        request: CommsSimulationRequest,
    ) -> LeibnizResult<CommsSimulationResponse> {
        let spice = IdentitySpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        CommsSimulationService::simulate(request, ctx)
    }

    /// Whether `t` lies inside any window (both endpoints inclusive —
    /// the FROZEN closure-gate rule).
    fn in_any_window(windows: &[AccessWindow], t: f64) -> bool {
        windows
            .iter()
            .any(|w| t >= w.start_epoch_et && t <= w.end_epoch_et)
    }

    fn expect_rejects(request: CommsSimulationRequest, needles: &[&str]) {
        let err = request
            .validate()
            .map(|_| ())
            .expect_err("request should be rejected")
            .to_string();
        for needle in needles {
            assert!(
                err.contains(needle),
                "error '{err}' should contain '{needle}'"
            );
        }
    }

    fn assert_bits_identical(a: &[f64], b: &[f64], channel: &str) {
        assert_eq!(a.len(), b.len(), "channel {channel} length");
        for (i, (x, y)) in a.iter().zip(b).enumerate() {
            assert_eq!(
                x.to_bits(),
                y.to_bits(),
                "channel {channel} sample {i}: {x} vs {y}"
            );
        }
    }

    // -----------------------------------------------------------------
    // Tests
    // -----------------------------------------------------------------

    /// Every request-validation rule rejects with a message naming the
    /// offending field: NaN/zero/negative `sim_step_s`, an oversize
    /// derived sim sample count, an invalid profile, and an invalid
    /// embedded source request (both variants). An invalid `RecorderSpec`
    /// cannot be constructed through its public API (private fields,
    /// validating constructor), so the recorder re-validation in rule (c)
    /// is defense in depth with no reachable test path — the flow.rs
    /// precedent.
    #[test]
    fn request_validation_rejections() {
        // sim_step_s numeric rules.
        expect_rejects(
            ground_request(None, Some(f64::NAN)),
            &["sim_step_s", "finite"],
        );
        expect_rejects(ground_request(None, Some(0.0)), &["sim_step_s", "> 0"]);
        expect_rejects(ground_request(None, Some(-2.0)), &["sim_step_s", "> 0"]);

        // Derived sim sample count above MAX_DATA_FLOW_SAMPLES: 1e-6 s
        // over the 1216 s span is ~1.2e9 samples.
        expect_rejects(
            ground_request(None, Some(1.0e-6)),
            &["sim_step_s", "MAX_DATA_FLOW_SAMPLES", "exceeding"],
        );

        // overhead_efficiency numeric rules: finite, > 0, <= 1.
        for bad in [0.0, -0.25, 1.5, f64::NAN, f64::INFINITY] {
            let mut request = ground_request(None, None);
            request.overhead_efficiency = bad;
            expect_rejects(request, &["overhead_efficiency", "<= 1"]);
        }

        // Invalid generation profile bubbles its core message.
        let mut request = ground_request(None, None);
        request.generation = DataGenerationProfile::ConstantRate { rate_bps: -5.0 };
        expect_rejects(request, &["ConstantRate", "rate_bps"]);

        // Invalid embedded GROUND source request bubbles its core
        // message (NaN closure threshold names the field).
        let mut request = ground_request(None, None);
        if let ContactSource::Ground(contact) = &mut request.source {
            contact.closure_threshold_db = f64::NAN;
        } else {
            panic!("fixture should be a ground source");
        }
        expect_rejects(request, &["closure_threshold_db"]);

        // Invalid embedded RELAY source request bubbles its core message
        // (inverted span names the field).
        let mut request = relay_request();
        if let ContactSource::Relay(relay) = &mut request.source {
            relay.time_span = (1200.0, 0.0);
        } else {
            panic!("fixture should be a relay source");
        }
        expect_rejects(request, &["time_span"]);
    }

    /// FROZEN default grid (`to_bits` tolerance 0): `sim_step_s = None`
    /// gives `times_s` bit-equal to the contact series `t_et_s` column
    /// and `margin_db` bit-equal to the series margin column.
    #[test]
    fn default_grid_reuses_contact_grid_bit_exactly() {
        let contact_request = ground_contact_request(None);
        let response = simulate_with_identity_spice(ground_request(None, None))
            .expect("simulate should succeed");

        let spice = IdentitySpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let contact =
            ContactService::compute(contact_request, &[], ctx).expect("contact should compute");

        assert_eq!(response.telemetry.len(), contact.series.len());
        assert!(!contact.series.is_empty());
        for (i, sample) in contact.series.iter().enumerate() {
            assert_eq!(
                response.telemetry.times_s[i].to_bits(),
                sample.t_et_s.to_bits(),
                "sample {i} time"
            );
            assert_eq!(
                response.telemetry.margin_db[i].to_bits(),
                sample.margin_db.to_bits(),
                "sample {i} margin"
            );
        }
    }

    /// The drain is gated on the response windows: `downlink_rate_bps`
    /// is exactly `0.0` at every sample outside all windows; inside the
    /// single pass (away from starvation, before the final sample) it
    /// equals the scheduled rate exactly (power-of-two step: the rate
    /// round-trips the per-step integral bit-exactly).
    #[test]
    fn drain_only_inside_windows() {
        let response = simulate_with_identity_spice(ground_request(None, None))
            .expect("simulate should succeed");
        assert_eq!(response.windows.len(), 1, "the flyby is a single pass");

        let telemetry = &response.telemetry;
        let n = telemetry.len();
        let (mut inside_count, mut outside_count) = (0usize, 0usize);
        for i in 0..n {
            let t_i = telemetry.times_s[i];
            let inside = in_any_window(&response.windows, t_i);
            assert_eq!(telemetry.link_closed[i], inside, "sample {i} gate");
            if !inside {
                outside_count += 1;
                assert_eq!(
                    telemetry.downlink_rate_bps[i], 0.0,
                    "sample {i} outside all windows must not drain"
                );
            } else if i < n - 1 {
                inside_count += 1;
                // The big recorder never starves, so the achieved rate
                // equals the scheduled fallback rate exactly.
                assert_eq!(
                    telemetry.downlink_rate_bps[i].to_bits(),
                    BIT_RATE_BPS.to_bits(),
                    "sample {i} inside the window must drain at the scheduled rate"
                );
            }
        }
        assert!(
            inside_count >= 5 && outside_count >= 5,
            "non-vacuous: {inside_count} inside / {outside_count} outside"
        );
    }

    /// FROZEN scheduled-rate rules (`to_bits` on rates): without a modem
    /// the in-window scheduled drain equals `link.bit_rate_bps`; with a
    /// C4 modem block it bit-equals the series `achieved_info_rate_bps`
    /// at the (index-identical) ZOH index.
    #[test]
    fn modem_absent_falls_back_to_bit_rate_and_modem_present_uses_achieved() {
        // Modem-absent: the fallback is the raw information bit rate.
        let bare = simulate_with_identity_spice(ground_request(None, None))
            .expect("modem-free simulate should succeed");
        let n = bare.telemetry.len();
        let mut checked = 0usize;
        for i in 0..n - 1 {
            if bare.telemetry.link_closed[i] {
                assert_eq!(
                    bare.telemetry.downlink_rate_bps[i].to_bits(),
                    BIT_RATE_BPS.to_bits(),
                    "sample {i}: modem-absent fallback"
                );
                checked += 1;
            }
        }
        assert!(checked >= 5, "non-vacuous: {checked} in-window samples");

        // Modem-present: the scheduled drain is the C4 achieved column.
        let contact_request = ground_contact_request(Some(modem_config()));
        let response = simulate_with_identity_spice(ground_request(Some(modem_config()), None))
            .expect("modem simulate should succeed");
        let spice = IdentitySpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let contact =
            ContactService::compute(contact_request, &[], ctx).expect("contact should compute");
        assert_eq!(response.telemetry.len(), contact.series.len());

        let mut checked = 0usize;
        for (i, sample) in contact.series.iter().enumerate() {
            if response.telemetry.link_closed[i] && i < contact.series.len() - 1 {
                let achieved = sample
                    .achieved_info_rate_bps
                    .expect("modem column should be present");
                assert_eq!(
                    response.telemetry.downlink_rate_bps[i].to_bits(),
                    achieved.to_bits(),
                    "sample {i}: modem achieved rate"
                );
                checked += 1;
            }
        }
        assert!(checked >= 5, "non-vacuous: {checked} in-window samples");
    }

    /// Explicit `sim_step_s` at half the contact step: every margin (and
    /// in-window drain) entry equals the source value at the ZOH floor
    /// index `i / 2`, and the count matches the single-home
    /// `sample_count` formula.
    #[test]
    fn explicit_sim_step_zoh_indexing() {
        let half_step_s = GROUND_STEP_S / 2.0;
        let contact_request = ground_contact_request(Some(modem_config()));
        let response =
            simulate_with_identity_spice(ground_request(Some(modem_config()), Some(half_step_s)))
                .expect("simulate should succeed");

        let spice = IdentitySpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let contact =
            ContactService::compute(contact_request, &[], ctx).expect("contact should compute");

        // Count: the single-home formula over the source span.
        let expected_n = sample_count(GROUND_SPAN.0, GROUND_SPAN.1, half_step_s) as usize;
        assert_eq!(response.summary.sample_count, expected_n);
        assert_eq!(response.telemetry.len(), expected_n);
        assert_eq!(expected_n, 2 * (contact.series.len() - 1) + 1);

        let n = response.telemetry.len();
        for i in 0..n {
            let t_i = GROUND_SPAN.0 + i as f64 * half_step_s;
            assert_eq!(
                response.telemetry.times_s[i].to_bits(),
                t_i.to_bits(),
                "sample {i} grid time"
            );
            let j = i / 2; // the ZOH floor index at half step
            assert_eq!(
                response.telemetry.margin_db[i].to_bits(),
                contact.series[j].margin_db.to_bits(),
                "sample {i} margin at ZOH index {j}"
            );
            if response.telemetry.link_closed[i] && i < n - 1 {
                let achieved = contact.series[j]
                    .achieved_info_rate_bps
                    .expect("modem column should be present");
                assert_eq!(
                    response.telemetry.downlink_rate_bps[i].to_bits(),
                    achieved.to_bits(),
                    "sample {i} drain at ZOH index {j}"
                );
            }
        }
    }

    /// REGRESSION (ZOH index at realistic epochs): an explicit 0.1 s sim
    /// step against a 0.2 s source grid anchored at et = 8e8 s (grid ulp
    /// ~1.2e-7 s) must map every sim sample to the source index
    /// `floor(i / 2)`. Deriving the index from the ABSOLUTE offset
    /// `t_i - start` rounds at the epoch's ulp and floors to the previous
    /// source index at i = 4, 8, ... even though those sim timestamps are
    /// bit-identical to the coincident source samples'.
    #[test]
    fn explicit_sim_step_zoh_indexing_at_large_epoch() {
        const BIG_EPOCH_ET: f64 = 8.0e8;
        const SOURCE_STEP_S: f64 = 0.2;
        const SIM_STEP_S: f64 = 0.1;
        let span = (BIG_EPOCH_ET, BIG_EPOCH_ET + 2.0);

        // Near-overhead micro-flyby: knots every second (relative to the
        // big epoch) covering [0, 10] s, y sweeping -5..45 km at 1000 km
        // above the station — elevation far above the 30 deg mask, so the
        // whole span is one window.
        let big_epoch_trajectory = || {
            let times: Vec<f64> = (0..=10).map(f64::from).collect();
            let mut states = Vec::with_capacity(times.len() * 6);
            for &t in &times {
                states.extend_from_slice(&[
                    7378.137,
                    -5.0 + FLYBY_VY_KM_S * t,
                    0.0,
                    0.0,
                    FLYBY_VY_KM_S,
                    0.0,
                ]);
            }
            let frame = Frame {
                origin: FrameOrigin::CentralBody("earth".into()),
                axes: FrameAxes::Inertial(InertialAxes::J2000),
            };
            let meta = TrajectoryMetadata {
                epoch_et: Some(BIG_EPOCH_ET),
                state_layout: StateLayout::Translational6,
                accepted_steps: times.len(),
                rejected_steps: 0,
            };
            Trajectory::new(
                times,
                states,
                6,
                frame,
                UnitSystem::DimensionalKm,
                meta,
                None,
            )
            .expect("big-epoch fixture trajectory should build")
        };
        let contact_request = || ContactRequest {
            link: LinkBudgetRequest {
                trajectory: big_epoch_trajectory(),
                terminal: ground_terminal(),
                spacecraft_comms: spacecraft_subsystem(),
                direction: LinkDirection::Downlink,
                transmitter: "sc-tx".to_string(),
                receiver: "gs-rx".to_string(),
                bit_rate_bps: BIT_RATE_BPS,
                required_ebn0_db: REQUIRED_EBN0_DB,
                time_span: span,
                sample_step_s: SOURCE_STEP_S,
                rf_propagation: RfPropagationConfig::FreeSpaceOnly,
                central_mu_km3_s2: 0.0,
                modem: None,
            },
            closure_threshold_db: -1.0e6,
            access_config: AccessConfig::default(),
        };

        let response = simulate_with_identity_spice(CommsSimulationRequest {
            source: ContactSource::Ground(contact_request()),
            generation: DataGenerationProfile::ConstantRate { rate_bps: 1000.0 },
            recorder: big_recorder(),
            sim_step_s: Some(SIM_STEP_S),
            overhead_efficiency: 1.0,
        })
        .expect("big-epoch simulate should succeed");

        let spice = IdentitySpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let contact =
            ContactService::compute(contact_request(), &[], ctx).expect("contact should compute");
        assert_eq!(contact.series.len(), 11);
        assert_eq!(response.telemetry.len(), 21);

        // Non-vacuous: adjacent source margins differ, so any index slip
        // flips margin bits.
        for j in 0..contact.series.len() - 1 {
            assert_ne!(
                contact.series[j].margin_db.to_bits(),
                contact.series[j + 1].margin_db.to_bits(),
                "fixture margins must differ across source samples {j} and {}",
                j + 1
            );
        }

        for i in 0..response.telemetry.len() {
            let j = i / 2; // intended ZOH index at half step
            if i % 2 == 0 {
                // Grid-coincident sim samples carry timestamps
                // bit-identical to the source sample's.
                assert_eq!(
                    response.telemetry.times_s[i].to_bits(),
                    contact.series[j].t_et_s.to_bits(),
                    "sample {i} must be grid-coincident with source sample {j}"
                );
            }
            assert_eq!(
                response.telemetry.margin_db[i].to_bits(),
                contact.series[j].margin_db.to_bits(),
                "sample {i} margin must come from source index {j}"
            );
        }
    }

    /// FROZEN throughput convention: framing/protocol overhead is a
    /// single efficiency factor scaling the SCHEDULED drain. At 0.5 (a
    /// power of two — every scaling below is exact) each in-window
    /// achieved rate is exactly half the modem-absent fallback rate and
    /// the downlinked total halves bit-exactly; the margin chain is
    /// untouched.
    #[test]
    fn overhead_efficiency_scales_scheduled_drain() {
        let full = simulate_with_identity_spice(ground_request(None, None))
            .expect("full-efficiency simulate should succeed");
        let mut request = ground_request(None, None);
        request.overhead_efficiency = 0.5;
        let half = simulate_with_identity_spice(request)
            .expect("half-efficiency simulate should succeed");

        let n = half.telemetry.len();
        assert_eq!(full.telemetry.len(), n);
        let mut checked = 0usize;
        for i in 0..n - 1 {
            if half.telemetry.link_closed[i] {
                // The big recorder never starves: the achieved rate is
                // the scheduled rate, scaled by the overhead factor.
                assert_eq!(
                    half.telemetry.downlink_rate_bps[i].to_bits(),
                    (0.5 * BIT_RATE_BPS).to_bits(),
                    "sample {i}: overhead-scaled scheduled rate"
                );
                checked += 1;
            }
            // The RF chain is untouched by the overhead factor.
            assert_eq!(
                half.telemetry.margin_db[i].to_bits(),
                full.telemetry.margin_db[i].to_bits(),
                "sample {i}: margin must not depend on overhead_efficiency"
            );
        }
        assert!(checked >= 5, "non-vacuous: {checked} in-window samples");
        assert!(half.summary.total_downlinked_bits > 0.0);
        assert_eq!(
            (half.summary.total_downlinked_bits * 2.0).to_bits(),
            full.summary.total_downlinked_bits.to_bits(),
            "the downlinked total must halve exactly at efficiency 0.5"
        );
    }

    /// Relay source: the response windows bit-equal the C5
    /// `end_to_end_windows`, the margin channel bit-equals the composed
    /// series margins, and the in-window drain rate equals the path bit
    /// rate exactly (no modem on relay paths in v1).
    #[test]
    fn relay_source_uses_end_to_end_windows_and_composed_margin() {
        let response =
            simulate_with_identity_spice(relay_request()).expect("relay simulate should succeed");

        let spice = IdentitySpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        let direct = RelayContactService::compute(relay_contact_request(), ctx)
            .expect("relay contact should compute");

        // Windows bit-equal the end-to-end windows.
        assert!(!direct.end_to_end_windows.is_empty());
        assert_eq!(response.windows.len(), direct.end_to_end_windows.len());
        for (i, (got, oracle)) in response
            .windows
            .iter()
            .zip(&direct.end_to_end_windows)
            .enumerate()
        {
            assert_eq!(
                got.start_epoch_et.to_bits(),
                oracle.start_epoch_et.to_bits(),
                "window {i} start"
            );
            assert_eq!(
                got.end_epoch_et.to_bits(),
                oracle.end_epoch_et.to_bits(),
                "window {i} end"
            );
            assert_eq!(
                got.duration_s.to_bits(),
                oracle.duration_s.to_bits(),
                "window {i} duration"
            );
        }

        // Margin channel bit-equals the composed end-to-end series.
        assert_eq!(response.telemetry.len(), direct.series.len());
        let mut in_window_drains = 0usize;
        for (i, sample) in direct.series.iter().enumerate() {
            assert_eq!(
                response.telemetry.times_s[i].to_bits(),
                sample.t_et_s.to_bits(),
                "sample {i} time"
            );
            assert_eq!(
                response.telemetry.margin_db[i].to_bits(),
                sample.margin_db.to_bits(),
                "sample {i} composed margin"
            );
            // In-window drain (away from starvation, before the final
            // sample) equals the path bit rate exactly.
            if response.telemetry.link_closed[i] && i < direct.series.len() - 1 {
                assert_eq!(
                    response.telemetry.downlink_rate_bps[i].to_bits(),
                    BIT_RATE_BPS.to_bits(),
                    "sample {i} relay drain rate"
                );
                in_window_drains += 1;
            }
        }
        assert!(
            in_window_drains >= 2,
            "non-vacuous: {in_window_drains} in-window drains"
        );
    }

    /// Summary reduction is exact: totals equal the LAST cumulative
    /// entries, the peak equals the max over fill, the final fill equals
    /// the last fill entry, `pass_count` equals the window count, and
    /// `sample_count` equals the times length.
    #[test]
    fn summary_consistent_with_channels() {
        let response = simulate_with_identity_spice(ground_request(None, None))
            .expect("simulate should succeed");
        let telemetry = &response.telemetry;
        let summary = &response.summary;
        let last = telemetry.len() - 1;

        assert_eq!(
            summary.total_generated_bits.to_bits(),
            telemetry.cumulative_generated_bits[last].to_bits()
        );
        assert_eq!(
            summary.total_downlinked_bits.to_bits(),
            telemetry.cumulative_downlinked_bits[last].to_bits()
        );
        assert_eq!(
            summary.total_dropped_bits.to_bits(),
            telemetry.cumulative_dropped_bits[last].to_bits()
        );
        let peak = telemetry
            .recorder_fill_bits
            .iter()
            .copied()
            .fold(f64::NEG_INFINITY, f64::max);
        assert_eq!(summary.peak_fill_bits.to_bits(), peak.to_bits());
        assert_eq!(
            summary.final_fill_bits.to_bits(),
            telemetry.recorder_fill_bits[last].to_bits()
        );
        assert_eq!(summary.pass_count, response.windows.len());
        assert_eq!(summary.sample_count, telemetry.times_s.len());
        // Non-vacuous: the pass actually moved data.
        assert!(summary.total_downlinked_bits > 0.0);
        assert!(summary.total_generated_bits > 0.0);
    }

    /// The assembled telemetry passes its own shape validation, and two
    /// identical simulate calls replay bit-identically across every f64
    /// channel, the gate flags, the window epochs, and the summary
    /// (`to_bits` tolerance 0 — the determinism invariant).
    #[test]
    fn telemetry_validates_and_service_is_deterministic() {
        let make = || ground_request(Some(modem_config()), None);
        let first = simulate_with_identity_spice(make()).expect("first run should succeed");
        let second = simulate_with_identity_spice(make()).expect("second run should succeed");

        first
            .telemetry
            .validate()
            .expect("response telemetry must validate");

        let channels = |t: &CommsTelemetry| {
            [
                t.times_s.clone(),
                t.recorder_fill_bits.clone(),
                t.generation_rate_bps.clone(),
                t.downlink_rate_bps.clone(),
                t.margin_db.clone(),
                t.cumulative_generated_bits.clone(),
                t.cumulative_downlinked_bits.clone(),
                t.cumulative_dropped_bits.clone(),
            ]
        };
        let names = [
            "times_s",
            "recorder_fill_bits",
            "generation_rate_bps",
            "downlink_rate_bps",
            "margin_db",
            "cumulative_generated_bits",
            "cumulative_downlinked_bits",
            "cumulative_dropped_bits",
        ];
        for ((a, b), name) in channels(&first.telemetry)
            .iter()
            .zip(channels(&second.telemetry).iter())
            .zip(names)
        {
            assert_bits_identical(a, b, name);
        }
        assert_eq!(first.telemetry.link_closed, second.telemetry.link_closed);
        assert_eq!(
            first.telemetry.capacity_bits.to_bits(),
            second.telemetry.capacity_bits.to_bits()
        );

        assert_eq!(first.windows.len(), second.windows.len());
        for (a, b) in first.windows.iter().zip(&second.windows) {
            assert_eq!(a.start_epoch_et.to_bits(), b.start_epoch_et.to_bits());
            assert_eq!(a.end_epoch_et.to_bits(), b.end_epoch_et.to_bits());
            assert_eq!(a.duration_s.to_bits(), b.duration_s.to_bits());
        }

        let summary_bits = |s: &CommsSimulationSummary| {
            (
                [
                    s.total_generated_bits,
                    s.total_downlinked_bits,
                    s.total_dropped_bits,
                    s.peak_fill_bits,
                    s.final_fill_bits,
                ]
                .map(f64::to_bits),
                s.pass_count,
                s.sample_count,
            )
        };
        assert_eq!(summary_bits(&first.summary), summary_bits(&second.summary));
    }
}
