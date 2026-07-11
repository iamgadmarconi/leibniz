//! `CommsDataFlowService` (C6, application layer): bridges the C2
//! `ContactService` / C5 `RelayContactService` into the recorder
//! fill/drain march ([`DataFlowSim`]) and assembles the analysis-layer
//! [`CommsTelemetry`].
//!
//! FROZEN conventions: v1 scope is IDEAL POINTING (the C9 attitude
//! seam); `margin_db = achieved - required` and the link closes iff
//! `margin_db >= closure_threshold_db`; time is TDB `et` seconds; fully
//! deterministic — no RNG (bit-identical replay is a test invariant).
//!
//! C7 POWER GATE (FROZEN): an optional [`PowerSubsystem`] on the request
//! gates the transmit (drain) side — v1 supports GROUND DOWNLINK sources
//! only (relay-fed power gating is a documented deferral, matching the
//! C5 no-modem-on-relay precedent). The gate is decided at step start
//! and held across the step (ZOH); the battery starts FULL; the eclipse
//! model is the CYLINDRICAL binary shadow (`environment/eclipse` —
//! conical is a documented future extension); gated intervals surface as
//! grid-quantized [`TransmitGateEvent`] runs on the telemetry. `None`
//! reproduces the C6 behavior exactly (regression-locked: the five
//! power telemetry channels stay empty).
//!
//! C8 SCHEDULE GATE (FROZEN): an optional `schedule` on the request
//! (absolute `et` second intervals) restricts the drain to scheduled
//! INTERSECT link-closed intervals — the frozen throughput convention
//! `achieved_bits` = integral of `rate * (1 - FER)` over scheduled
//! INTERSECT link-closed intervals — so the comms data-flow service can
//! consume `comms-schedule` output. With a schedule present the telemetry
//! `link_closed` channel carries the DRAIN-ELIGIBILITY gate (scheduled
//! AND RF-closed): the schedule enters ONLY through those flags —
//! [`DataFlowSim`] itself is unchanged and keeps gating on them. The
//! gate windows come from the single-home [`schedule_gate_windows`]
//! (`comms/intervals.rs`, never re-derived) applied to the RAW
//! RF-feasible response windows and the schedule intervals; zero-length
//! (touching) overlaps are dropped there, and unsorted/overlapping
//! schedule inputs are defensively coalesced there. `response.windows`
//! stays the RAW RF-feasible windows and `summary.pass_count` counts
//! them. The gate is SOURCE-AGNOSTIC (Ground AND Relay; the rule (f)
//! power-gating ground-only restriction is unchanged and independent).
//! `None` reproduces the C6/C7 behavior exactly (regression-locked).
//!
//! N1 PER-DIRECTION ROUTING (FROZEN): the (a2) downlink-only scope gate
//! (commit `f08cf579`) is REMOVED — the service now routes on the
//! source direction immediately after validation. DOWNLINK ground and
//! RELAY sources run the existing recorder-drain path
//! character-for-character (the bit-identical regression lock: the
//! untouched c6/c7/c8/golden suites). An UPLINK ground source lowers
//! into the integer-bit 2-node network engine
//! (`NetworkDataFlowService`, `comms/network/sim.rs`): FDD, the
//! ground queue [`BufferCapacity::Infinite`] with fill `0`, the
//! spacecraft store from [`buffer_spec_from_recorder`] (whole bits at
//! most `2^53` — validation rule (a2'), the integer-engine boundary:
//! rejected loudly, never rounded), the C8 schedule passed through
//! per-direction. The response maps back into the UNCHANGED
//! [`CommsTelemetry`] / [`CommsDataFlowSummary`] shapes:
//! `recorder_fill_bits` carries the spacecraft UPLINK store fill;
//! `downlink_rate_bps` is the frozen C6 telemetry id whose semantics
//! generalize to the achieved TRANSFER RATE ACROSS THE REQUESTED LINK
//! (`transferred_bits_step[i] / dt`, final sample `0.0`);
//! `cumulative_downlinked_bits` counts bits transferred to the link's
//! receiving end (delivered); the five C7 power channels stay EMPTY
//! (rule (f3) keeps power downlink-only, so power + uplink rejects
//! with the existing (f3) message). Every integer channel converts
//! `u64 -> f64` exactly (at most `2^53` — checked loudly). The
//! transport-level downlink gate in `native/config` intentionally
//! stays until N4 (no DTO changes in N1).
//!
//! FROZEN service choices (each documented at its step inside
//! [`CommsDataFlowService::simulate`]):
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
//!   protocol stack in v1);
//! - the C8 schedule gate: when `schedule` is `Some`, the step (5c)
//!   membership list becomes `schedule_gate_windows(&windows,
//!   schedule)` — the RAW response windows on the a-side (tca
//!   inheritance from the real windows), the schedule intervals lifted
//!   into `AccessPass` values on the b-side; when `None` the
//!   membership list stays the raw response windows (the C6/C7 code
//!   path, bit-identical).

use crate::{
    analysis::{
        access::{AccessPass, StateProvider},
        comms::{CommsTelemetry, FlowDirection, TransmitGateEvent},
    },
    comms::{
        contacts::{ContactRequest, ContactSamplePoint, ContactService},
        intervals::schedule_gate_windows,
        link::{
            budget::LinkDirection,
            service::{sample_count, zoh_source_index},
        },
        network::{
            channel::{Duplex, MAX_EXACT_F64_BITS},
            flow::DirectedFlowSeries,
            node::{BufferCapacity, BufferSpec, buffer_spec_from_recorder},
            sim::{
                DirectedChannelReport, NetworkChannelRequest, NetworkDataFlowRequest,
                NetworkDataFlowService,
            },
        },
        relay::{RelayContactRequest, RelayContactService, RelayEndToEndSample},
        simulation::{
            flow::{DataFlowInput, DataFlowSim, MAX_DATA_FLOW_SAMPLES},
            profile::DataGenerationProfile,
        },
    },
    environment::{eclipse::EclipseModel, frames::FrameOrigin},
    mission::{
        comms::RecorderSpec,
        power::{PowerModelFidelity, PowerSubsystem, resolve_power_subsystem},
        spacecraft::Spacecraft,
    },
    power::{
        energy::{PowerFlowInput, validated_solar_input_w},
        geometry::{PointingSource, SolarSampleGeometry},
        simulation::{
            flux::{default_panel_array, evaluate_solar_flux_sample},
            transmit::ElectricalModel,
        },
    },
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
        observability::run_observed,
        validation::{Validatable, Validated},
    },
};

/// Which contact machinery supplies the RF-feasible windows and the
/// per-sample transfer rates for the data-flow march: one link or one
/// bent-pipe relay path feeds the flow.
///
/// N1 PER-DIRECTION SEMANTICS: ground sources route on
/// `link.direction` — DOWNLINK drains the onboard recorder over the
/// existing C6 march (as do relay sources), UPLINK fills the onboard
/// store through the integer-bit 2-node network engine
/// (`comms/network`). The crosslink direction is unrepresentable here
/// (`LinkBudgetRequest` rejects it at its own boundary). The
/// transport-level downlink gate in `native/config` intentionally
/// stays until N4.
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
pub struct CommsDataFlowRequest {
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
    /// Optional C7 power subsystem gating the transmit (drain) side; v1
    /// gates only ground downlink sources. `None` means ungated — the
    /// exact C6 behavior (regression-locked) — UNLESS the request is
    /// gate-eligible (ground downlink) and `spacecraft` carries a power
    /// subsystem: validation rule (a3) then adopts the spacecraft's
    /// subsystem here (the documented P3 precedence — after validation
    /// this field carries the EFFECTIVE subsystem). Since P7 BOTH
    /// fidelity tiers run: `EnergyBalance` marches the bit-frozen C7
    /// energy math; `Electrical` marches the P7
    /// [`crate::power::simulation::transmit::ElectricalModel`] and
    /// additionally populates the telemetry `soc` / `bus_v` channels.
    /// The march starts the battery at the subsystem's
    /// `initial_battery_wh()` (`initial_soc * capacity_wh`; the default
    /// `1.0` reproduces the frozen pre-P3 start-full behavior
    /// bit-identically).
    pub power: Option<PowerSubsystem>,
    /// Optional spacecraft carrying a fallback power subsystem — the P3
    /// precedence seam (validation rule (a3), through the single home
    /// `mission::power::resolve_power_subsystem`): the explicit `power`
    /// field wins; the fallback is adopted ONLY for gate-eligible
    /// (ground downlink) requests. Relay/uplink requests never adopt it
    /// and simply run ungated (the exact C6 path).
    pub spacecraft: Option<Spacecraft>,
    /// Optional C8 schedule intervals, absolute `et` seconds
    /// `(start, end)`: when present the recorder drains only over
    /// scheduled INTERSECT link-closed intervals (the frozen throughput
    /// convention), and the telemetry `link_closed` channel carries that
    /// composed DRAIN-ELIGIBILITY gate. Intervals need NOT be sorted or
    /// disjoint — they are defensively coalesced downstream through the
    /// single-home interval math (`comms/intervals.rs`); an EMPTY vec is
    /// valid and means zero scheduled contact time (the drain gate is
    /// never open). `None` means ungated by schedule — the exact C6/C7
    /// behavior (regression-locked).
    pub schedule: Option<Vec<(f64, f64)>>,
}

/// Scalar summary of one comms data-flow simulation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CommsDataFlowSummary {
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
pub struct CommsDataFlowResponse {
    /// Per-sample telemetry SoA (analysis-layer frozen C6 contract).
    pub telemetry: CommsTelemetry,
    /// RF-feasible contact windows from the underlying search (the C5
    /// end-to-end windows for a relay source). Always the RAW windows,
    /// even when a C8 `schedule` is present — the schedule gate surfaces
    /// only through the telemetry `link_closed` channel (which then
    /// carries the scheduled INTERSECT closed drain-eligibility gate).
    pub windows: Vec<AccessPass>,
    /// Scalar summary of the run.
    pub summary: CommsDataFlowSummary,
}

impl Validatable for CommsDataFlowRequest {
    /// Validate the request: the embedded contact-source request (at ITS
    /// OWN `Validatable` boundary), the generation profile, the recorder
    /// spec, and the optional explicit march step.
    ///
    /// Rules, in check order (every rejection names the field):
    /// - (a) the embedded [`ContactRequest`] / [`RelayContactRequest`]
    ///   passes its own validation (the validated inner is re-wrapped);
    /// - (a2') N1 integer-engine boundary (REPLACES the removed (a2)
    ///   downlink-only scope gate of commit `f08cf579`): a Ground
    ///   source with `link.direction` = [`LinkDirection::Uplink`]
    ///   lowers into the integer-bit network engine, so the recorder
    ///   capacity and initial fill must be whole numbers of bits at
    ///   most `2^53` (checked through [`buffer_spec_from_recorder`] —
    ///   rejected loudly, never rounded). Downlink and relay sources
    ///   keep the float-bit C6 path and are NOT subject to this rule;
    /// - (a3) P3 power precedence (a documented NORMALIZATION rule, not
    ///   a silent fallback): when `power` is `None` and the request is
    ///   gate-ELIGIBLE — a [`ContactSource::Ground`] source with
    ///   `link.direction` = [`LinkDirection::Downlink`] — the
    ///   spacecraft's own subsystem ([`Spacecraft::power`]) is adopted
    ///   into the `power` slot through the SINGLE precedence home
    ///   [`resolve_power_subsystem`], so the (f) rules below apply
    ///   unchanged to the RESOLVED subsystem and, after validation,
    ///   `power` carries the effective subsystem. The EXPLICIT `power`
    ///   field always wins. Eligibility ASYMMETRY (deliberate): an
    ///   EXPLICIT `power` field on a relay or uplink request keeps the
    ///   loud (f2)/(f3) rejections below (regression-locked), but the
    ///   `Spacecraft.power` FALLBACK is intentionally NOT adopted for
    ///   relay/uplink requests — a spacecraft that owns a power
    ///   subsystem (e.g. for the P6 standalone power sim) must not make
    ///   its non-gateable comms requests invalid; such requests simply
    ///   run ungated, exactly the C6 path. The N4 network path
    ///   (`comms/network`) is explicitly OUT of this rule's scope:
    ///   per-node initial SoC and network-side `Spacecraft` precedence
    ///   are a documented P7 deferral (`NodePowerModel` is
    ///   scaffold-frozen);
    /// - (b) the [`DataGenerationProfile`] validates;
    /// - (c) the [`RecorderSpec`] validates (defense in depth: an
    ///   invalid spec is unconstructible through its public API);
    /// - (d) `sim_step_s`, when `Some(dt)`: `dt` finite and strictly
    ///   positive, and the derived sim sample count over the source time
    ///   span (single-home grid-snap `sample_count`) at most
    ///   [`MAX_DATA_FLOW_SAMPLES`];
    /// - (e) `overhead_efficiency` finite, strictly positive, and at
    ///   most `1.0`;
    /// - (f) `power`, when `Some`: (f1) the [`PowerSubsystem`] validates
    ///   (defense in depth: an invalid subsystem is unconstructible
    ///   through its public API); (f1') the subsystem's fidelity tier is
    ///   consumed with an exhaustive match on the closed convention-5
    ///   enum (no wildcard arm — a new tier fails to compile until
    ///   handled) and BOTH tiers are ACCEPTED since P7:
    ///   [`PowerModelFidelity::EnergyBalance`] runs the bit-frozen C7
    ///   energy-balance math and [`PowerModelFidelity::Electrical`] runs
    ///   the P7 electrical model
    ///   ([`crate::power::simulation::transmit::ElectricalModel`]; the
    ///   per-tier selection lives at steps (2c)/(6) of
    ///   [`CommsDataFlowService::simulate`]). The Electrical arm needs
    ///   no extra presence check: [`PowerSubsystem::validate`] (rule
    ///   (f1) above) already guarantees an
    ///   [`crate::mission::power::ElectricalPowerSpec`] is configured
    ///   for that tier;
    ///   (f2) the source is
    ///   [`ContactSource::Ground`] — power gating v1 supports ground
    ///   downlink sources only (relay-fed power gating is a documented
    ///   deferral, matching the C5 no-modem-on-relay precedent);
    ///   (f3) the ground link's `direction` is
    ///   [`LinkDirection::Downlink`] (the spacecraft transmits; an
    ///   uplink-driven power gate is meaningless in v1); (f4) the loads
    ///   spec carries a transmit load entry keyed by the ground link's
    ///   `transmitter` name; (f5) an `Electrical`-tier subsystem
    ///   REJECTS a contact `attitude` source (a documented P7
    ///   deferral): the comms power precompute evaluates the FROZEN
    ///   default single panel, whose placeholder normal is meaningless
    ///   under true attitude (the P6 power-service rule (f)
    ///   precedent), so accepting the request would silently violate
    ///   the frozen attitude-first incidence convention by falling
    ///   back to the analytic pointing model while the RF chain uses
    ///   the true attitude. The `EnergyBalance` tier keeps accepting
    ///   an attitude source (the bit-frozen C7 solar math never
    ///   consumed attitude — regression-locked);
    /// - (g) `schedule`, when `Some`: every interval `(start, end)` at
    ///   index `i` has both endpoints finite and `start` strictly before
    ///   `end` (rejections name `schedule[i]` and the values). An EMPTY
    ///   vec is VALID and means zero scheduled contact time — the drain
    ///   gate is never open; the C6 conservation identity (generated =
    ///   downlinked + stored + dropped) still holds with zero downlinked
    ///   volume. Intervals need NOT be sorted or disjoint: they are
    ///   defensively coalesced downstream through the single-home
    ///   interval math (`comms/intervals.rs`).
    fn validate(self) -> LeibnizResult<Validated<Self>> {
        let Self {
            source,
            generation,
            recorder,
            sim_step_s,
            overhead_efficiency,
            power,
            spacecraft,
            schedule,
        } = self;

        // (a) The embedded source request validates at its own boundary.
        let source = match source {
            ContactSource::Ground(request) => {
                ContactSource::Ground(request.validate()?.into_inner())
            }
            ContactSource::Relay(request) => ContactSource::Relay(request.validate()?.into_inner()),
        };

        // (a2') N1 integer-engine boundary (the (a2) downlink-only scope
        // gate of commit f08cf579 is REMOVED — uplink ground sources now
        // carry correct per-direction semantics through the network
        // engine): an uplink recorder becomes the spacecraft's
        // integer-bit uplink store, so its capacity and initial fill
        // must be whole numbers of bits at most 2^53 — the
        // buffer_spec_from_recorder bridge rejects loudly and NEVER
        // rounds (bits_per_step in comms/network/channel.rs stays the
        // single rounding point). Downlink/relay sources keep the
        // float-bit C6 march and skip this rule.
        if let ContactSource::Ground(request) = &source
            && request.link.direction == LinkDirection::Uplink
        {
            buffer_spec_from_recorder(&recorder)?;
        }

        // (a3) P3 power precedence: gate-ELIGIBLE (ground downlink)
        // requests resolve their effective subsystem through the single
        // precedence home — the explicit `power` field wins, the
        // spacecraft's own subsystem is the fallback — BEFORE the (f)
        // rules run, so (f1)-(f4) apply to the RESOLVED subsystem.
        // Relay/uplink requests NEVER adopt the fallback (they run
        // ungated — the C6 path), while an EXPLICIT power block there
        // still hits the loud (f2)/(f3) rejections below.
        let power = match &source {
            ContactSource::Ground(contact) if contact.link.direction == LinkDirection::Downlink => {
                resolve_power_subsystem(power.as_ref(), spacecraft.as_ref()).cloned()
            }
            _ => power,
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
                    "comms data-flow sim_step_s must be finite and > 0, got {dt}"
                )));
            }
            let (start, end) = source.time_span();
            let count = sample_count(start, end, dt);
            if count > MAX_DATA_FLOW_SAMPLES as f64 {
                return Err(LeibnizError::validation(format!(
                    "comms data-flow sim_step_s = {dt} yields {count} samples over the source \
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
                "comms data-flow overhead_efficiency must be finite, > 0, and <= 1, \
                 got {overhead_efficiency}"
            )));
        }

        // (f) The optional C7 power subsystem: v1 gates ground downlink
        //     sources only.
        if let Some(subsystem) = &power {
            // (f1) The subsystem validates (defense in depth — an
            //      invalid PowerSubsystem is unconstructible through its
            //      public API, mirroring the recorder rule (c)).
            subsystem.validate()?;
            // (f1') Fidelity tier: exhaustive match on the closed
            //       convention-5 enum (no wildcard arm — a new tier
            //       fails to compile until handled here). BOTH tiers
            //       are ACCEPTED since P7 — the per-tier model
            //       selection lives at steps (2c)/(6) of `simulate`.
            //       Defensive note: the Electrical arm needs no extra
            //       check because `PowerSubsystem::validate` (rule (f1)
            //       above) already guarantees an `ElectricalPowerSpec`
            //       is configured for that tier.
            match subsystem.fidelity() {
                PowerModelFidelity::EnergyBalance => {}
                PowerModelFidelity::Electrical => {}
            }
            // (f2) Ground sources only: relay-fed power gating is a
            //      documented v1 deferral.
            let contact = match &source {
                ContactSource::Ground(contact) => contact,
                ContactSource::Relay(_) => {
                    return Err(LeibnizError::validation(
                        "comms data-flow power gating v1 supports ground downlink \
                         sources only, got a Relay source with a power block \
                         (relay-fed power gating is a documented deferral, matching \
                         the C5 no-modem-on-relay precedent)",
                    ));
                }
            };
            // (f3) The spacecraft transmits: downlink only in v1.
            if contact.link.direction != LinkDirection::Downlink {
                return Err(LeibnizError::validation(format!(
                    "comms data-flow power gating requires link.direction = downlink \
                     (the spacecraft transmits; an uplink-driven power gate is \
                     meaningless in v1), got {}",
                    contact.link.direction.as_str(),
                )));
            }
            // (f4) The loads spec must key the transmitting transmitter.
            if subsystem
                .loads()
                .transmit_load_w(&contact.link.transmitter)
                .is_none()
            {
                return Err(LeibnizError::validation(format!(
                    "comms data-flow power loads carry no transmit load entry for \
                     transmitter '{}': the mission/power.rs LoadSpec must key it",
                    contact.link.transmitter,
                )));
            }
            // (f5) P7 Electrical-tier attitude deferral (exhaustive
            //      match on the closed convention-5 enum — no wildcard
            //      arm): the electrical power precompute evaluates the
            //      FROZEN default single panel, whose placeholder
            //      normal is meaningless under true attitude (the P6
            //      power-service rule (f) precedent). Accepting the
            //      request but silently dropping the C9 attitude
            //      source for the incidence math would violate the
            //      frozen attitude-first convention (telemetry wins
            //      whenever provided; the analytic fallback exists
            //      only for runs that carry NO attitude source), so
            //      the combination is rejected loudly. The
            //      EnergyBalance tier keeps accepting an attitude
            //      source: the bit-frozen C7 solar math never consumed
            //      attitude (regression-locked).
            match subsystem.fidelity() {
                PowerModelFidelity::EnergyBalance => {}
                PowerModelFidelity::Electrical => {
                    if contact.attitude.is_some() {
                        return Err(LeibnizError::validation(
                            "comms data-flow power gating on the Electrical fidelity \
                             tier does not support a contact attitude source \
                             (request.attitude) in P7: the comms power precompute \
                             evaluates the frozen default single panel, whose \
                             placeholder normal is meaningless under true attitude, \
                             and a silent analytic fallback would violate the frozen \
                             attitude-first incidence convention. Drop the attitude \
                             source, use the EnergyBalance tier, or run the \
                             standalone power simulation service with explicit \
                             panels",
                        ));
                    }
                }
            }
        }

        // (g) The optional C8 schedule: every interval well-formed; an
        //     empty vec is valid (zero scheduled contact time — the
        //     drain gate is never open). Sorting/disjointness is NOT
        //     required here: the single-home interval math coalesces
        //     defensively downstream.
        if let Some(intervals) = &schedule {
            for (index, &(start_et, end_et)) in intervals.iter().enumerate() {
                if !start_et.is_finite() || !end_et.is_finite() {
                    return Err(LeibnizError::validation(format!(
                        "comms data-flow schedule[{index}] endpoints must be finite, \
                         got ({start_et}, {end_et})"
                    )));
                }
                if start_et >= end_et {
                    return Err(LeibnizError::validation(format!(
                        "comms data-flow schedule[{index}] start must be strictly \
                         before end, got ({start_et}, {end_et})"
                    )));
                }
            }
        }

        Ok(Validated::new(Self {
            source,
            generation,
            recorder,
            sim_step_s,
            overhead_efficiency,
            power,
            spacecraft,
            schedule,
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

/// Application service: contact search, then data-flow march, then
/// telemetry assembly.
pub struct CommsDataFlowService;

impl CommsDataFlowService {
    /// Run one comms data-flow simulation over the requested contacts.
    ///
    /// Steps (FROZEN choices restated inline):
    /// 1. validate the request and destructure it; then ROUTE on the
    ///    source direction (the N1 per-direction semantics): an UPLINK
    ///    ground source diverts into
    ///    [`Self::simulate_uplink_ground`] (the integer-bit network
    ///    lowering; `power` is `None` there by rule (f3)), while
    ///    downlink ground and relay sources continue through steps 2-9
    ///    below CHARACTER-FOR-CHARACTER (the bit-identical C6/C7/C8
    ///    regression lock);
    /// 2. read the source scalars (`time_span`, `sample_step_s`, the
    ///    modem-absent fallback rate) and derive the sim grid scalars
    ///    `dt = sim_step_s.unwrap_or(source_step)` and the single-home
    ///    grid-snap `sample_count` (never re-derived) BEFORE moving the
    ///    request into the engine; when `power` is `Some` (a ground
    ///    downlink source by validation), precompute the per-sample
    ///    solar series on the sim grid `t_i = start + i * dt` (grid
    ///    time as the PRODUCT — the frozen grid rule): spacecraft
    ///    states through [`StateProvider::state_at`] on the request's
    ///    trajectory, the sun state through the SPICE-backed
    ///    `CelestialBody::state_at` relative to the trajectory frame's
    ///    central body (both looked up ONCE from `ctx.bodies()`), the
    ///    central body — at the origin of the trajectory frame — as the
    ///    occulting body (CYLINDRICAL shadow, the frozen v1 eclipse
    ///    model); the trajectory frame origin must be
    ///    `FrameOrigin::CentralBody` and both body lookups must
    ///    resolve, else a loud validation error. The recorded series
    ///    are selected PER FIDELITY TIER (exhaustive match on the
    ///    closed convention-5 enum): the `EnergyBalance` tier records
    ///    the bit-frozen C7 series through the fallible
    ///    [`validated_solar_input_w`] boundary (the valid-input bits
    ///    are frozen — the `comms_power_c7` / `comms_golden_c10`
    ///    goldens prove bit-identity; malformed geometry is rejected
    ///    before any series sample is published); the
    ///    `Electrical` tier evaluates the P7 flux single home
    ///    [`evaluate_solar_flux_sample`] (`power/simulation/flux.rs` —
    ///    the P4 illumination plus the FROZEN mean-incidence /
    ///    g_effective / solar_incident compositions, shared with the
    ///    P6 power service, never re-derived here) over the frozen
    ///    DEFAULT single panel ([`default_panel_array`] — `"array"`,
    ///    normal `[0, 0, 1]`, the legacy `SolarArraySpec::area_m2`)
    ///    with the FROZEN attitude-first pointing
    ///    `PointingSource::attitude_first(None, ..)` — ALWAYS the
    ///    ANALYTIC path here, ENFORCED by validation rule (f5): a
    ///    powered Electrical-tier request carrying a C9 attitude
    ///    source is rejected at the request boundary, never silently
    ///    downgraded — and records TWO series: `g_effective[i]` (the
    ///    plane-of-array contract of `EpsStepInput`) and
    ///    `solar_incident[i]` (incident-on-array W);
    /// 3. run the engine: ground sources through
    ///    `ContactService::compute` (no extra constraints), relay
    ///    sources through `RelayContactService::compute` whose
    ///    `end_to_end_windows` become the response windows; engine
    ///    errors propagate loudly (service convention);
    /// 4. check the sim grid against the engine series (the shared
    ///    deterministic sample grid contract);
    /// 5. build the per-sample margin / link-closed / scheduled-drain
    ///    vectors (index-identical lookup on the default grid, ZOH floor
    ///    index — [`zoh_source_index`], relative-offset arithmetic with
    ///    integer snap — on an explicit grid; the closure gate is window
    ///    membership with both endpoints inclusive over the C8 GATE
    ///    windows: the raw response windows when `schedule` is `None`
    ///    — the C6/C7 path, bit-identical — else their single-home
    ///    `intersect_windows` intersection with the schedule intervals,
    ///    response windows as the a-side, so the `link_closed` channel
    ///    carries the scheduled-AND-closed drain-eligibility gate for
    ///    BOTH source variants; the scheduled drain is scaled by
    ///    `overhead_efficiency`);
    /// 6. march [`DataFlowSim`], selecting the transmit power model PER
    ///    FIDELITY TIER (exhaustive match on the closed convention-5
    ///    enum). `EnergyBalance` (and `power: None`) runs
    ///    [`DataFlowSim::run`] VERBATIM (bit-frozen: the
    ///    `comms_power_c7` / `comms_golden_c10` goldens) — the C7
    ///    transmit power gate enters through a [`PowerFlowInput`] built
    ///    from the subsystem's battery, base load, the transmitter's
    ///    transmit load, the precomputed solar series, and the P3 march
    ///    start state
    ///    `initial_battery_wh = subsystem.initial_battery_wh()` — the
    ///    mission single home, `initial_soc * capacity_wh`: the battery
    ///    starts at `initial_soc` times capacity, and the default
    ///    `initial_soc = 1.0` is BIT-IDENTICAL to the frozen pre-P3
    ///    start-full behavior (an IEEE multiply by exactly `1.0` is
    ///    exact), which is why the goldens stay byte-green.
    ///    `Electrical` builds
    ///    [`ElectricalModel::new`] over the subsystem, the transmit
    ///    load, the precomputed `g_effective` series, and `dt`, then
    ///    runs [`DataFlowSim::run_with_model`] with a
    ///    [`DataFlowInput`] whose `power` field is `None` (documented:
    ///    the MODEL carries the power source — a `Some` there is the
    ///    ambiguous double-source rejection);
    /// 7. assemble [`CommsTelemetry`] — the OPTIONAL power channels are
    ///    filled from the march (plus
    ///    [`TransmitGateEvent::from_flags`] over the gate flags) when
    ///    `power` is `Some` and stay empty otherwise (C6-identical,
    ///    regression-locked). The `solar_input_w` channel carries the
    ///    step (2c) precomputed series with TIER-DEPENDENT semantics
    ///    (recorded in the power.md docs): the CONVERTED array input W
    ///    on the energy tier, the INCIDENT-on-array W
    ///    (`solar_incident`) on the electrical tier. The P7 electrical
    ///    channels `soc` / `bus_v` forward `flow.soc` / `flow.bus_v`
    ///    (populated exactly on the electrical tier; empty for the
    ///    energy tier and for `power: None`). DEFENSIVELY re-validate
    ///    the telemetry (defense in depth — errors propagate);
    /// 8. reduce the summary from the marched channels;
    /// 9. respond.
    ///
    /// # Errors
    ///
    /// Request validation errors, power-precompute resolution errors
    /// (non-central-body trajectory frame origin, a central body or sun
    /// missing from the body registry, provider/SPICE state failures,
    /// invalid or non-finite solar geometry), engine errors, march input
    /// errors, and telemetry-shape errors all propagate loudly.
    pub fn simulate(
        request: CommsDataFlowRequest,
        ctx: Context<'_>,
    ) -> LeibnizResult<CommsDataFlowResponse> {
        run_observed("comms.simulate", || {
            // (1) Validate and destructure.
            let CommsDataFlowRequest {
                source,
                generation,
                recorder,
                sim_step_s,
                overhead_efficiency,
                power,
                // Consumed by validation rule (a3): the RESOLVED
                // effective subsystem already sits in `power`.
                spacecraft: _,
                schedule,
            } = request.validate()?.into_inner();

            // (1b) FROZEN N1 per-direction routing: an UPLINK ground
            //      source lowers into the integer-bit 2-node network
            //      engine (`power` is None here — rule (f3) rejected
            //      power + uplink above). Downlink ground and relay
            //      sources fall through to the UNTOUCHED C6 path below.
            let source = match source {
                ContactSource::Ground(contact)
                    if contact.link.direction == LinkDirection::Uplink =>
                {
                    return Self::simulate_uplink_ground(
                        contact,
                        generation,
                        recorder,
                        sim_step_s,
                        overhead_efficiency,
                        schedule,
                        ctx,
                    );
                }
                source => source,
            };

            // (2) Source scalars, read BEFORE the move into the engine,
            //     and the sim grid scalars: the single-home grid-snap
            //     counter, never re-derived.
            let (start, end) = source.time_span();
            let source_step_s = source.sample_step_s();
            let fallback_rate_bps = source.fallback_rate_bps();
            let dt = sim_step_s.unwrap_or(source_step_s);
            let n = sample_count(start, end, dt) as usize;

            // (2c) Power precompute — BEFORE the source (and its
            //      trajectory) moves into the engine. The source is a
            //      ground downlink request by validation rule (f). The
            //      shared resolution (frame-origin guard, hoisted body
            //      lookups, transmit-load lookup) sits ABOVE the P7
            //      per-tier match so both tiers reject with identical
            //      messages; the recorded series split by tier.
            struct PowerPrecompute {
                /// The `solar_input_w` telemetry channel series —
                /// TIER-DEPENDENT semantics: the CONVERTED array input
                /// W on the energy tier (the bit-frozen C7 series), the
                /// INCIDENT-on-array W on the electrical tier.
                solar_series: Vec<f64>,
                /// Effective plane-of-array irradiance series, W/m^2
                /// (the `EpsStepInput` contract); electrical tier only
                /// — EMPTY on the energy tier.
                g_effective_w_m2: Vec<f64>,
                transmit_load_w: f64,
            }
            let mut precomputed = match &power {
                None => None,
                Some(subsystem) => {
                    let ContactSource::Ground(contact) = &source else {
                        return Err(LeibnizError::runtime(
                            "comms data-flow: a relay source with a power block \
                             escaped request validation",
                        ));
                    };
                    let trajectory = &contact.link.trajectory;
                    // The occulting body is the central body at the
                    // origin of the trajectory frame.
                    let origin = &trajectory.frame().origin;
                    let FrameOrigin::CentralBody(central_name) = origin else {
                        return Err(LeibnizError::validation(format!(
                            "comms data-flow power evaluation needs a \
                             central-body-centered trajectory \
                             (FrameOrigin::CentralBody), got frame origin {origin:?}"
                        )));
                    };
                    // Both body lookups hoisted out of the sample loop.
                    let central = ctx.bodies().get_by_key(central_name).ok_or_else(|| {
                        LeibnizError::validation(format!(
                            "comms data-flow power evaluation: central body \
                             '{central_name}' is not in the body registry"
                        ))
                    })?;
                    let sun = ctx.bodies().get("sun").ok_or_else(|| {
                        LeibnizError::validation(
                            "comms data-flow power evaluation needs 'sun' in the \
                             body registry",
                        )
                    })?;
                    // Defensive: validation rule (f4) already guaranteed
                    // the entry exists. Shared by BOTH tier arms.
                    let transmit_load_w = subsystem
                        .loads()
                        .transmit_load_w(&contact.link.transmitter)
                        .ok_or_else(|| {
                            LeibnizError::runtime(format!(
                                "comms data-flow: transmitter '{}' lost its transmit \
                                 load entry after request validation",
                                contact.link.transmitter,
                            ))
                        })?;
                    // P7 per-tier series — exhaustive match on the
                    // closed convention-5 enum (no wildcard arm).
                    match subsystem.fidelity() {
                        // The bit-frozen C7 energy-balance precompute,
                        // CHARACTER-FOR-CHARACTER (the comms_power_c7 /
                        // comms_golden_c10 goldens prove bit-identity).
                        PowerModelFidelity::EnergyBalance => {
                            let mut solar_series = Vec::with_capacity(n);
                            for i in 0..n {
                                // Grid time as the PRODUCT (the frozen grid rule).
                                let t_i = start + i as f64 * dt;
                                // Spacecraft state: the Trajectory StateProvider
                                // (offsets by the metadata epoch, normalizes axes
                                // to J2000); errors propagate loudly.
                                let state = StateProvider::state_at(trajectory, t_i, &ctx)?;
                                // Sun state relative to the central body via the
                                // SPICE path (spkezr, NAIF ids, abcorr NONE);
                                // errors propagate loudly.
                                let sun_state = sun.state_at(t_i, central, "J2000", &ctx)?;
                                let solar_input_w = validated_solar_input_w(
                                    subsystem.solar_array(),
                                    [state[0], state[1], state[2]],
                                    [state[3], state[4], state[5]],
                                    [sun_state[0], sun_state[1], sun_state[2]],
                                    [0.0; 3],
                                    central.radius_km,
                                )
                                .map_err(|error| {
                                    LeibnizError::validation(format!(
                                        "comms data-flow solar-input sample {i} at epoch \
                                         {t_i} is invalid: {error}"
                                    ))
                                })?;
                                solar_series.push(solar_input_w);
                            }
                            Some(PowerPrecompute {
                                solar_series,
                                g_effective_w_m2: Vec::new(),
                                transmit_load_w,
                            })
                        }
                        // The P7 electrical precompute: the flux single
                        // home (power/simulation/flux.rs — SHARED with
                        // `power/simulation/service.rs` steps (4)/(6),
                        // never re-derived here) over the frozen
                        // DEFAULT single panel on the same grid.
                        PowerModelFidelity::Electrical => {
                            // FROZEN attitude-first pointing rule —
                            // ALWAYS the ANALYTIC path here: validation
                            // rule (f5) rejects a powered
                            // Electrical-tier request that carries a
                            // C9 attitude source (the default single
                            // panel's placeholder normal is
                            // meaningless under true attitude), so
                            // `contact.attitude` is None on this path
                            // by construction — never a silent
                            // downgrade of provided telemetry.
                            let pointing = PointingSource::attitude_first(
                                None,
                                subsystem.solar_array().pointing(),
                            );
                            // The frozen DEFAULT single panel through
                            // the single home (the placeholder normal
                            // is ignored by both analytic pointing
                            // variants).
                            let panels = default_panel_array(subsystem.solar_array().area_m2())?;
                            let mut solar_series = Vec::with_capacity(n);
                            let mut g_effective_w_m2 = Vec::with_capacity(n);
                            for i in 0..n {
                                // Grid time as the PRODUCT (the frozen grid rule).
                                let t_i = start + i as f64 * dt;
                                // Spacecraft state (J2000 km, km/s);
                                // errors propagate loudly.
                                let state = StateProvider::state_at(trajectory, t_i, &ctx)?;
                                // Sun state relative to the central body;
                                // errors propagate loudly.
                                let sun_state = sun.state_at(t_i, central, "J2000", &ctx)?;
                                let geometry = SolarSampleGeometry {
                                    sc_pos_i_km: [state[0], state[1], state[2]],
                                    sc_vel_i_km_s: [state[3], state[4], state[5]],
                                    sun_pos_i_km: [sun_state[0], sun_state[1], sun_state[2]],
                                    // The central body sits at the
                                    // trajectory frame origin — the
                                    // frozen comms convention.
                                    occulting_body_pos_i_km: [0.0; 3],
                                    occulting_body_radius_km: central.radius_km,
                                    sun_radius_km: sun.radius_km,
                                };
                                // The flux single home; CYLINDRICAL is
                                // the frozen comms v1 eclipse model.
                                // Attitude errors cannot occur on the
                                // analytic path; degenerate
                                // translational geometry fail-softs to
                                // the zeroed sample.
                                let flux = evaluate_solar_flux_sample(
                                    &panels,
                                    &pointing,
                                    EclipseModel::Cylindrical,
                                    t_i,
                                    &geometry,
                                )?;
                                // The plane-of-array contract of
                                // `EpsStepInput` and the
                                // incident-on-array W series, both
                                // composed in the single home.
                                g_effective_w_m2.push(flux.g_effective_w_m2);
                                solar_series.push(flux.solar_incident_w);
                            }
                            Some(PowerPrecompute {
                                solar_series,
                                g_effective_w_m2,
                                transmit_load_w,
                            })
                        }
                    }
                }
            };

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

            // (4) Sim grid check (dt and n derived at step (2) from the
            //     single-home grid-snap counter). On the default grid
            //     the count equals the source series length by
            //     construction (identical formula) — checked
            //     defensively, mirroring the relay grid-contract
            //     convention.
            let series_len = series.len();
            if series_len == 0 {
                return Err(LeibnizError::runtime(
                    "comms data-flow: the contact engine returned an empty series; the \
                     deterministic sample grid contract was violated",
                ));
            }
            if sim_step_s.is_none() && series_len != n {
                return Err(LeibnizError::runtime(format!(
                    "comms data-flow: source series length {series_len} differs from the \
                     derived grid count {n}; the shared deterministic sample grid contract was \
                     violated"
                )));
            }

            // (5-pre) FROZEN C8 schedule gate windows: the single-home
            // `intervals::schedule_gate_windows` (never re-derived).
            // `None` leaves the step (5c) membership list as the RAW
            // response windows — the C6/C7 code path, bit-identical
            // (regression-locked). An empty schedule yields no gate
            // windows — the drain gate is never open. The gate is
            // source-agnostic (Ground AND Relay): the schedule enters
            // the march ONLY through the `link_closed` flags.
            let schedule_gate = schedule_gate_windows(&windows, schedule.as_deref())?;
            let gate_windows: &[AccessPass] = schedule_gate.as_deref().unwrap_or(&windows);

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
                // (5c) FROZEN closure gate: t_i inside ANY gate window,
                // BOTH endpoints inclusive — the plan's drain during
                // contact intervals from the C2/C5 windows. Without a
                // schedule the gate windows ARE the response windows
                // (C6/C7-identical); with one they are the scheduled
                // INTERSECT RF-feasible intervals, so this channel
                // carries the drain-eligibility gate (scheduled AND
                // closed — the frozen throughput convention). Window
                // edges between grid samples quantize to the grid
                // (documented v1 ZOH approximation).
                link_closed.push(
                    gate_windows
                        .iter()
                        .any(|w| t_i >= w.start_epoch_et() && t_i <= w.end_epoch_et()),
                );
                // (5d) Scheduled drain rate, scaled by the FROZEN
                // framing/protocol overhead efficiency factor; the
                // closure gate itself is applied INSIDE DataFlowSim via
                // link_closed.
                drain_rate_bps.push(
                    series.scheduled_drain_rate_bps(j, fallback_rate_bps) * overhead_efficiency,
                );
            }

            // (6) The recorder march, power-gated when the request
            //     carries a power subsystem, with the transmit power
            //     model selected PER FIDELITY TIER (exhaustive match on
            //     the closed convention-5 enum — no wildcard arm). The
            //     Electrical arm builds the P7 `ElectricalModel` here
            //     (its `g_effective` series moves out of the
            //     precompute; the `solar_series` stays for step (7)).
            let electrical_model = match (&power, precomputed.as_mut()) {
                (Some(subsystem), Some(pre)) => match subsystem.fidelity() {
                    // The energy tier stays on the bit-frozen
                    // `DataFlowSim::run` adapter path below.
                    PowerModelFidelity::EnergyBalance => None,
                    PowerModelFidelity::Electrical => Some(ElectricalModel::new(
                        subsystem,
                        pre.transmit_load_w,
                        core::mem::take(&mut pre.g_effective_w_m2),
                        dt,
                    )?),
                },
                _ => None,
            };
            let flow = match electrical_model {
                // Electrical tier: `DataFlowSim::run_with_model` with a
                // `power: None` input — the MODEL carries the power
                // source (a `Some` there is the ambiguous double-source
                // rejection).
                Some(mut model) => DataFlowSim::run_with_model(
                    &DataFlowInput {
                        profile: &generation,
                        recorder: &recorder,
                        step_s: dt,
                        drain_rate_bps: &drain_rate_bps,
                        link_closed: &link_closed,
                        power: None,
                    },
                    &mut model,
                )?,
                // EnergyBalance tier (and `power: None`): the frozen C7
                // `DataFlowSim::run` call, VERBATIM (bit-frozen — the
                // comms_power_c7 / comms_golden_c10 goldens).
                None => DataFlowSim::run(&DataFlowInput {
                    profile: &generation,
                    recorder: &recorder,
                    step_s: dt,
                    drain_rate_bps: &drain_rate_bps,
                    link_closed: &link_closed,
                    power: power
                        .as_ref()
                        .zip(precomputed.as_ref())
                        .map(|(subsystem, pre)| PowerFlowInput {
                            battery: subsystem.battery(),
                            base_load_w: subsystem.loads().base_load_w(),
                            transmit_load_w: pre.transmit_load_w,
                            // P3: the march start state through the mission
                            // single home (`initial_soc * capacity_wh`; the
                            // default 1.0 is bit-identical to the frozen
                            // pre-P3 start-full behavior).
                            initial_battery_wh: subsystem.initial_battery_wh(),
                            solar_input_w: &pre.solar_series,
                        }),
                })?,
            };

            // (7) Telemetry assembly plus DEFENSIVE shape re-validation
            //     (defense in depth; errors propagate). The OPTIONAL C7
            //     power group: the march channels are populated exactly
            //     when `power` is `Some` (empty otherwise — the
            //     C6-identical, regression-locked shape), the gate
            //     events collapse the flags into grid-quantized maximal
            //     runs (computed BEFORE the flags move into the view),
            //     and the solar channel is the precomputed series with
            //     TIER-DEPENDENT semantics (documented in power.md):
            //     the CONVERTED array input W on the energy tier, the
            //     INCIDENT-on-array W on the electrical tier. The P7
            //     electrical channels `soc` / `bus_v` forward the march
            //     channels verbatim (populated exactly on the
            //     electrical tier; empty for the energy tier and for
            //     `power: None`).
            let transmit_gate_events =
                TransmitGateEvent::from_flags(&times_s, &flow.transmit_gated);
            let solar_input_w_channel = match precomputed {
                Some(pre) => pre.solar_series,
                None => Vec::new(),
            };
            let telemetry = CommsTelemetry {
                times_s,
                capacity_bits: recorder.capacity_bits(),
                // C6 fill semantics: the fill channel is the SOURCE
                // recorder; downlinked bits leave it.
                direction: FlowDirection::Downlink,
                recorder_fill_bits: flow.fill_bits,
                generation_rate_bps: flow.generation_rate_bps,
                downlink_rate_bps: flow.downlink_rate_bps,
                margin_db,
                link_closed,
                cumulative_generated_bits: flow.cumulative_generated_bits,
                cumulative_downlinked_bits: flow.cumulative_downlinked_bits,
                cumulative_dropped_bits: flow.cumulative_dropped_bits,
                battery_wh: flow.battery_wh,
                solar_input_w: solar_input_w_channel,
                load_w: flow.load_w,
                transmit_gated: flow.transmit_gated,
                transmit_gate_events,
                soc: flow.soc,
                bus_v: flow.bus_v,
            };
            telemetry.validate()?;

            // (8) Summary: the single-home step 8 reduction
            //     (`summarize` — shared with the uplink path).
            let summary = summarize(&telemetry, windows.len());

            // (9) Response.
            Ok(CommsDataFlowResponse {
                telemetry,
                windows,
                summary,
            })
        })
    }

    /// Lower one UPLINK ground request into the integer-bit 2-node
    /// network engine and map the result back into the
    /// [`CommsTelemetry`] / [`CommsDataFlowSummary`] shapes (the N1
    /// per-direction routing target — see the module header), with
    /// `telemetry.direction = FlowDirection::Uplink` marking the
    /// inverted fill semantics for consumers.
    ///
    /// FROZEN lowering (the P4 seam contract):
    /// - the network request carries ONLY the uplink direction:
    ///   `NetworkChannelRequest { contact, generation (the GROUND queue
    ///   profile), source_buffer: Infinite/0 (the FROZEN ground-queue
    ///   convention), destination_store: buffer_spec_from_recorder
    ///   (whole bits — validated at rule (a2'), re-run here
    ///   defensively), schedule }`, `duplex: Fdd`, and the request's
    ///   `sim_step_s` / `overhead_efficiency` verbatim;
    /// - `times_s` comes from the network response (one shared
    ///   single-home grid — never re-derived here);
    /// - `recorder_fill_bits` = the uplink DESTINATION store fill (the
    ///   spacecraft store; `u64 -> f64` exact at most `2^53` — the
    ///   (a2') boundary). Delivered bits ENTER this channel (`fill =
    ///   fill0 + delivered`), the INVERSE of the C6 downlink drain —
    ///   marked by `direction: FlowDirection::Uplink` so the
    ///   downlink-FIFO analysis metrics gate loudly instead of silently
    ///   mis-computing. The ground-queue backlog (the network engine's
    ///   `source_fill_bits`) is NOT carried as a channel; consumers
    ///   recover it exactly as `generated - downlinked - dropped` (the
    ///   C6 conservation identity does NOT hold among the reported
    ///   channels in this direction);
    /// - `generation_rate_bps[i]` = `profile.rate_bps(i * dt)` with the
    ///   relative grid time computed as the PRODUCT (the frozen grid
    ///   rule, mirroring `DataFlowSim` step 2);
    /// - `downlink_rate_bps[i]` = `transferred_bits_step[i] / dt` — the
    ///   frozen C6 channel id, semantics generalized to the achieved
    ///   transfer rate across the REQUESTED link (the final sample is
    ///   `0.0`: the flow contract puts no step after it);
    /// - `margin_db` / `link_closed` from the report (`link_closed` =
    ///   the drain-eligibility gate including the C8 schedule, as in
    ///   C6);
    /// - the three cumulative channels from the integer series
    ///   (`cumulative_downlinked_bits` = delivered — bits transferred
    ///   to the link's receiving end), converted exactly;
    /// - the five C7 power channels stay EMPTY (rule (f3) rejects
    ///   power + uplink);
    /// - summary: totals from the LAST cumulative entries, peak/final
    ///   fill from the store channel, `pass_count` = RAW uplink window
    ///   count, `sample_count` = the shared grid length (the C6 step 8
    ///   reduction, verbatim).
    ///
    /// # Errors
    ///
    /// Network-engine errors (validation, contact search, channel
    /// lowering, flow march) propagate loudly; a missing uplink report
    /// or an integer channel above `2^53` is a loud runtime error —
    /// the mapping never rounds or placeholders.
    fn simulate_uplink_ground(
        contact: ContactRequest,
        generation: DataGenerationProfile,
        recorder: RecorderSpec,
        sim_step_s: Option<f64>,
        overhead_efficiency: f64,
        schedule: Option<Vec<(f64, f64)>>,
        ctx: Context<'_>,
    ) -> LeibnizResult<CommsDataFlowResponse> {
        // Grid step read BEFORE the contact moves into the engine
        // (dt = sim_step_s.unwrap_or(source_step) — the shared frozen
        // grid rule; the network service derives the same grid).
        let dt = sim_step_s.unwrap_or(contact.link.sample_step_s);
        // The integer-engine boundary: rule (a2') already validated
        // this bridge; re-run defensively for the value (never rounds).
        let destination_store = buffer_spec_from_recorder(&recorder)?;

        let network_request = NetworkDataFlowRequest {
            downlink: None,
            uplink: Some(NetworkChannelRequest {
                contact,
                generation: generation.clone(),
                // FROZEN ground-queue convention: infinite source
                // buffer, initially empty.
                source_buffer: BufferSpec::new(BufferCapacity::Infinite, 0)?,
                destination_store,
                schedule,
            }),
            duplex: Duplex::Fdd,
            sim_step_s,
            overhead_efficiency,
        };
        let response = NetworkDataFlowService::simulate(network_request, ctx)?;

        let Some(report) = response.uplink else {
            return Err(LeibnizError::runtime(
                "comms data-flow: the network engine returned no uplink report for an \
                 uplink request; the N1 lowering contract was violated",
            ));
        };
        let DirectedChannelReport {
            windows,
            margin_db,
            closed: link_closed,
            series:
                DirectedFlowSeries {
                    destination_fill_bits,
                    transferred_bits_step,
                    cumulative_generated_bits,
                    cumulative_delivered_bits,
                    cumulative_dropped_bits,
                    ..
                },
            ..
        } = report;

        let times_s = response.times_s;
        let n = times_s.len();
        if n == 0 {
            return Err(LeibnizError::runtime(
                "comms data-flow: the network engine returned an empty grid; the \
                 deterministic sample grid contract was violated",
            ));
        }

        // Telemetry mapping. Every integer channel converts exactly
        // (at most 2^53 — checked loudly); per-step transfers are
        // bounded by 2^53 at the bits_per_step rounding point, so the
        // rate division is exact-input by construction.
        let generation_rate_bps: Vec<f64> = (0..n)
            // Relative grid time as the PRODUCT (the frozen grid rule).
            .map(|i| generation.rate_bps(i as f64 * dt))
            .collect();
        let downlink_rate_bps: Vec<f64> = transferred_bits_step
            .iter()
            .map(|&bits| bits as f64 / dt)
            .collect();
        let telemetry = CommsTelemetry {
            times_s,
            capacity_bits: recorder.capacity_bits(),
            // N1 fill semantics marker: the fill channel is the
            // DESTINATION store (delivered bits enter it) — the
            // direction gate for the downlink-FIFO analysis metrics.
            direction: FlowDirection::Uplink,
            recorder_fill_bits: exact_bits_channel(
                "destination_fill_bits",
                &destination_fill_bits,
            )?,
            generation_rate_bps,
            downlink_rate_bps,
            margin_db,
            link_closed,
            cumulative_generated_bits: exact_bits_channel(
                "cumulative_generated_bits",
                &cumulative_generated_bits,
            )?,
            cumulative_downlinked_bits: exact_bits_channel(
                "cumulative_delivered_bits",
                &cumulative_delivered_bits,
            )?,
            cumulative_dropped_bits: exact_bits_channel(
                "cumulative_dropped_bits",
                &cumulative_dropped_bits,
            )?,
            // The five C7 power channels (and the two P7 electrical
            // channels) stay EMPTY: rule (f3) keeps the transmit power
            // gate downlink-only in v1.
            battery_wh: Vec::new(),
            solar_input_w: Vec::new(),
            load_w: Vec::new(),
            transmit_gated: Vec::new(),
            transmit_gate_events: Vec::new(),
            soc: Vec::new(),
            bus_v: Vec::new(),
        };
        // DEFENSIVE shape re-validation (defense in depth, the C6 step
        // 7 convention: lengths, monotonic times, fill within capacity).
        telemetry.validate()?;

        // Summary: the single-home step 8 reduction (`summarize` —
        // shared with the downlink path), pass_count = RAW uplink
        // window count.
        let summary = summarize(&telemetry, windows.len());

        Ok(CommsDataFlowResponse {
            telemetry,
            windows,
            summary,
        })
    }
}

/// The C6 step 8 summary reduction — THE single home shared by the
/// downlink (recorder-drain) and uplink (network-lowered) paths:
/// totals from the LAST cumulative entries, the peak a max-fold over
/// the fill channel (NaN-free by construction — the caller validates
/// the telemetry first), `pass_count` = the RAW window count, and
/// `sample_count` = the shared grid length (`telemetry.times_s` —
/// validated non-empty and parallel to every channel).
fn summarize(telemetry: &CommsTelemetry, pass_count: usize) -> CommsDataFlowSummary {
    let n = telemetry.times_s.len();
    let last = n - 1;
    CommsDataFlowSummary {
        total_generated_bits: telemetry.cumulative_generated_bits[last],
        total_downlinked_bits: telemetry.cumulative_downlinked_bits[last],
        total_dropped_bits: telemetry.cumulative_dropped_bits[last],
        peak_fill_bits: telemetry
            .recorder_fill_bits
            .iter()
            .copied()
            .fold(f64::NEG_INFINITY, f64::max),
        final_fill_bits: telemetry.recorder_fill_bits[last],
        pass_count,
        sample_count: n,
    }
}

/// Convert one integer-bit network channel into the frozen f64
/// telemetry representation: every entry must be at most `2^53` (the
/// f64 exact-integer bound, [`MAX_EXACT_F64_BITS`]) so the conversion
/// is EXACT — an entry above the bound is a loud runtime error naming
/// the channel and index; the mapping NEVER rounds (the N1 single
/// rounding point stays `bits_per_step`).
fn exact_bits_channel(name: &str, bits: &[u64]) -> LeibnizResult<Vec<f64>> {
    // 2^53 is exactly representable in f64, so the as-cast of the
    // shared crate const is lossless.
    let bound = MAX_EXACT_F64_BITS as u64;
    bits.iter()
        .enumerate()
        .map(|(index, &value)| {
            if value > bound {
                return Err(LeibnizError::runtime(format!(
                    "comms data-flow: {name}[{index}] = {value} bits exceeds 2^53 \
                     ({bound} bits), the f64 exact-integer bound of the frozen \
                     CommsTelemetry contract — the integer-to-float mapping never rounds"
                )));
            }
            Ok(value as f64)
        })
        .collect()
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
            eclipse::cylindrical_shadow_fraction,
            frames::{Frame, FrameAxes, FrameOrigin, InertialAxes},
            rf::RfPropagationConfig,
            spice::SpiceBackend,
        },
        math::numerics::math::{norm3, sub3},
        mission::{
            comms::{
                AntennaSpec, CommsSubsystem, Polarization, ReceiverNoise, ReceiverSpec,
                TransmitterSpec, TransponderSpec,
            },
            power::{BatterySpec, LoadSpec, SolarArrayPointing, SolarArraySpec},
        },
        power::energy::solar_irradiance_w_m2,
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
        fn capabilities(&self) -> crate::environment::spice::SpiceCapabilities {
            crate::environment::spice::SpiceCapabilities::only(
                crate::environment::spice::SpiceCapability::EphemerisStates,
            )
            .with(crate::environment::spice::SpiceCapability::FrameTransforms)
        }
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
        let station = GroundStationSpec::new("gs", 0.0, 0.0, 0.0, MASK_DEG, "earth", 6378.137)
            .expect("test ground station should be valid");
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
            attitude: None,
        }
    }

    /// Recorder big enough that no in-window step ever starves (drain per
    /// step at most ~1e9 bits against a 1e11 initial stock).
    fn big_recorder() -> RecorderSpec {
        RecorderSpec::new(1.0e12, 1.0e11).expect("recorder should build")
    }

    fn ground_request(modem: Option<ModemConfig>, sim_step_s: Option<f64>) -> CommsDataFlowRequest {
        CommsDataFlowRequest {
            source: ContactSource::Ground(ground_contact_request(modem)),
            generation: DataGenerationProfile::ConstantRate { rate_bps: 1000.0 },
            recorder: big_recorder(),
            sim_step_s,
            overhead_efficiency: 1.0,
            power: None,
            spacecraft: None,
            schedule: None,
        }
    }

    /// The ground fixture re-pointed UPLINK (ground transmitter to
    /// spacecraft receiver) so the embedded contact request validates
    /// on its own and the N1 per-direction rules are attributable.
    fn uplink_ground_request() -> CommsDataFlowRequest {
        let mut request = ground_request(None, None);
        let ContactSource::Ground(contact) = &mut request.source else {
            panic!("fixture should be a ground source");
        };
        contact.link.direction = LinkDirection::Uplink;
        contact.link.transmitter = "gs-tx".to_string();
        contact.link.receiver = "sc-rx".to_string();
        request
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
        let station = GroundStationSpec::new("gs", 0.0, 0.0, 0.0, MASK_DEG, "earth", 6378.137)
            .expect("test ground station should be valid");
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

    fn relay_request() -> CommsDataFlowRequest {
        CommsDataFlowRequest {
            source: ContactSource::Relay(relay_contact_request()),
            generation: DataGenerationProfile::ConstantRate { rate_bps: 1000.0 },
            recorder: big_recorder(),
            sim_step_s: None,
            overhead_efficiency: 1.0,
            power: None,
            spacecraft: None,
            schedule: None,
        }
    }

    // ----- C7 power fixtures -------------------------------------------

    /// Transmit load: `225 W * 64 s / 3600 s/h = 4 Wh` per transmit step
    /// (dyadic-exact in f64 with discharge efficiency `1.0`).
    const POWER_TRANSMIT_LOAD_W: f64 = 225.0;
    const POWER_ARRAY_AREA_M2: f64 = 2.0;
    const POWER_ARRAY_EFFICIENCY: f64 = 0.25;

    /// Fabricated sun placement (order 1 au on the -x axis): the C6
    /// flyby pins the spacecraft at x = +7378.137 km with |y| below the
    /// earth radius throughout the pass, so the whole pass sits inside
    /// the earth shadow cylinder — total eclipse, solar exactly 0.0.
    const SUN_ECLIPSE_POS_KM: [f64; 3] = [-1.496e8, 0.0, 0.0];

    /// SPICE stub extending the per-module idiom: identity body-fixed
    /// rotation PLUS a fabricated sun ephemeris answering the
    /// `CelestialBody::state_at` sun query (target NAIF `"10"`, observer
    /// earth `"399"`, frame `"J2000"`) with a fixed position and zero
    /// velocity.
    struct SunSpice {
        sun_pos_km: [f64; 3],
    }
    impl SpiceBackend for SunSpice {
        fn capabilities(&self) -> crate::environment::spice::SpiceCapabilities {
            crate::environment::spice::SpiceCapabilities::only(
                crate::environment::spice::SpiceCapability::EphemerisStates,
            )
            .with(crate::environment::spice::SpiceCapability::FrameTransforms)
        }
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
        fn spkezr(
            &self,
            target: &str,
            _et: f64,
            frame: &str,
            _abcorr: &str,
            observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            if target == "10" && observer == "399" && frame == "J2000" {
                Ok([
                    self.sun_pos_km[0],
                    self.sun_pos_km[1],
                    self.sun_pos_km[2],
                    0.0,
                    0.0,
                    0.0,
                ])
            } else {
                unimplemented!("unexpected spkezr query: target {target} observer {observer}")
            }
        }
    }

    /// Sun-tracking power subsystem keyed to the ground fixture's
    /// spacecraft transmitter, base load 0.0, symmetric unit
    /// efficiencies (dyadic-exact battery math).
    fn power_subsystem(capacity_wh: f64, depth_of_discharge_limit: f64) -> PowerSubsystem {
        PowerSubsystem::new(
            SolarArraySpec::new(
                POWER_ARRAY_AREA_M2,
                POWER_ARRAY_EFFICIENCY,
                SolarArrayPointing::SunTracking,
            )
            .expect("solar array should build"),
            BatterySpec::new(capacity_wh, depth_of_discharge_limit, 1.0, 1.0)
                .expect("battery should build"),
            LoadSpec::new(0.0, vec![("sc-tx".to_string(), POWER_TRANSMIT_LOAD_W)])
                .expect("loads should build"),
        )
        .expect("power subsystem should build")
    }

    /// The C6 ground fixture with a power block attached.
    fn powered_ground_request(
        capacity_wh: f64,
        depth_of_discharge_limit: f64,
    ) -> CommsDataFlowRequest {
        let mut request = ground_request(None, None);
        request.power = Some(power_subsystem(capacity_wh, depth_of_discharge_limit));
        request
    }

    // ----- Shared helpers ----------------------------------------------

    fn simulate_with_identity_spice(
        request: CommsDataFlowRequest,
    ) -> LeibnizResult<CommsDataFlowResponse> {
        let spice = IdentitySpice;
        let bodies = BodyRegistry::new();
        let ctx = Context::new(&spice, &bodies);
        CommsDataFlowService::simulate(request, ctx)
    }

    /// Simulate under the sun-capable stub and the default solar-system
    /// registry (earth and sun present; the earth radius is read from
    /// the registry, never hardcoded).
    fn simulate_with_sun(
        request: CommsDataFlowRequest,
        sun_pos_km: [f64; 3],
    ) -> LeibnizResult<CommsDataFlowResponse> {
        let spice = SunSpice { sun_pos_km };
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        CommsDataFlowService::simulate(request, ctx)
    }

    /// Whether `t` lies inside any window (both endpoints inclusive —
    /// the FROZEN closure-gate rule).
    fn in_any_window(windows: &[AccessPass], t: f64) -> bool {
        windows
            .iter()
            .any(|w| t >= w.start_epoch_et() && t <= w.end_epoch_et())
    }

    fn expect_rejects(request: CommsDataFlowRequest, needles: &[&str]) {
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

    /// N1 rule (a2') — the (a2) downlink-only scope gate of commit
    /// f08cf579 is REMOVED: an uplink ground source with a whole-bit
    /// recorder now VALIDATES (the per-direction routing lowers it into
    /// the network engine instead of rejecting it), while a fractional
    /// or above-2^53 recorder capacity / initial fill rejects loudly
    /// through the `buffer_spec_from_recorder` integer-engine boundary
    /// — never rounded. A DOWNLINK source keeps the float-bit C6 path:
    /// the same fractional recorder stays valid there
    /// (regression-locking the rule's uplink-only scope).
    #[test]
    fn uplink_validates_and_integer_boundary_gates_the_recorder() {
        // Whole-bit recorder (the 1e12 / 1e11 fixture): accepted.
        uplink_ground_request()
            .validate()
            .expect("a whole-bit uplink request must validate");

        // Fractional capacity rejects naming the capacity field.
        let mut request = uplink_ground_request();
        request.recorder =
            RecorderSpec::new(1.0e9 + 0.5, 0.0).expect("fractional recorder should build");
        expect_rejects(request, &["capacity"]);

        // Fractional initial fill rejects naming the fill field.
        let mut request = uplink_ground_request();
        request.recorder =
            RecorderSpec::new(1.0e9, 0.25).expect("fractional-fill recorder should build");
        expect_rejects(request, &["initial"]);

        // Above the 2^53 exact-integer bound rejects (2^54 is a whole
        // number of bits, but not exactly bridgeable).
        let mut request = uplink_ground_request();
        request.recorder = RecorderSpec::new(2.0 * MAX_EXACT_F64_BITS, 0.0)
            .expect("oversize recorder should build");
        expect_rejects(request, &["capacity"]);

        // The SAME fractional recorder on a DOWNLINK source stays valid
        // (the rule is uplink-scoped; C6 keeps float bits).
        let mut request = ground_request(None, None);
        request.recorder =
            RecorderSpec::new(1.0e9 + 0.5, 0.0).expect("fractional recorder should build");
        request
            .validate()
            .expect("a fractional downlink recorder must keep validating");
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
            attitude: None,
        };

        let response = simulate_with_identity_spice(CommsDataFlowRequest {
            source: ContactSource::Ground(contact_request()),
            generation: DataGenerationProfile::ConstantRate { rate_bps: 1000.0 },
            recorder: big_recorder(),
            sim_step_s: Some(SIM_STEP_S),
            overhead_efficiency: 1.0,
            power: None,
            spacecraft: None,
            schedule: None,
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
        let half =
            simulate_with_identity_spice(request).expect("half-efficiency simulate should succeed");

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
                got.start_epoch_et().to_bits(),
                oracle.start_epoch_et().to_bits(),
                "window {i} start"
            );
            assert_eq!(
                got.end_epoch_et().to_bits(),
                oracle.end_epoch_et().to_bits(),
                "window {i} end"
            );
            assert_eq!(
                got.duration_s().to_bits(),
                oracle.duration_s().to_bits(),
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
            assert_eq!(a.start_epoch_et().to_bits(), b.start_epoch_et().to_bits());
            assert_eq!(a.end_epoch_et().to_bits(), b.end_epoch_et().to_bits());
            assert_eq!(a.duration_s().to_bits(), b.duration_s().to_bits());
        }

        let summary_bits = |s: &CommsDataFlowSummary| {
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

    // -----------------------------------------------------------------
    // C7 power tests
    // -----------------------------------------------------------------

    /// C7 request-validation rules (f2)-(f4) reject with messages naming
    /// the offending field. Rule (f1) is defense in depth — an invalid
    /// `PowerSubsystem` is unconstructible through its public API (the
    /// recorder rule (c) precedent) — so the mission/power.rs message
    /// that would bubble is asserted at the only reachable boundary
    /// (spec construction: `cell_efficiency` above 1).
    #[test]
    fn power_request_validation_rejections() {
        // (f2) A relay source with a power block.
        let mut request = relay_request();
        request.power = Some(power_subsystem(128.0, 0.25));
        expect_rejects(
            request,
            &[
                "power gating v1 supports ground downlink sources only",
                "Relay",
            ],
        );

        // (f3) An uplink ground source WITH a power block: the N1
        // per-direction routing accepts uplink data flow (the (a2)
        // downlink-only scope gate is REMOVED), but the C7 transmit
        // power gate stays downlink-only — the spacecraft transmits —
        // so the rejection now comes from rule (f3) and names the
        // direction rule. The big_recorder fixture is whole-bit, so
        // rule (a2') passes and the rejection is attributable to (f3)
        // alone.
        let mut request = uplink_ground_request();
        request.power = Some(power_subsystem(128.0, 0.25));
        expect_rejects(
            request,
            &["power gating requires link.direction = downlink", "uplink"],
        );

        // (f4) The loads spec must key the ground link's transmitter:
        // the rejection names the transmitter and the LoadSpec home.
        let mut request = ground_request(None, None);
        request.power = Some(
            PowerSubsystem::new(
                SolarArraySpec::new(
                    POWER_ARRAY_AREA_M2,
                    POWER_ARRAY_EFFICIENCY,
                    SolarArrayPointing::SunTracking,
                )
                .expect("solar array should build"),
                BatterySpec::new(128.0, 0.25, 1.0, 1.0).expect("battery should build"),
                LoadSpec::new(0.0, vec![("other-tx".to_string(), 10.0)])
                    .expect("loads should build"),
            )
            .expect("power subsystem should build"),
        );
        expect_rejects(request, &["transmit load", "'sc-tx'", "LoadSpec"]);

        // (f1) The message an invalid subsystem would bubble, asserted
        // at the spec boundary (the request-level re-validation has no
        // reachable public construction path).
        let err = SolarArraySpec::new(POWER_ARRAY_AREA_M2, 1.5, SolarArrayPointing::SunTracking)
            .expect_err("cell_efficiency above 1 must be rejected")
            .to_string();
        for needle in ["cell_efficiency", "<= 1"] {
            assert!(
                err.contains(needle),
                "error '{err}' should contain '{needle}'"
            );
        }
    }

    #[test]
    fn invalid_solar_geometry_aborts_power_march_without_battery_or_zero_power_output() {
        let error = simulate_with_sun(powered_ground_request(128.0, 0.25), [f64::NAN, 0.0, 0.0])
            .expect_err("non-finite solar geometry must abort the service")
            .to_string();

        for needle in [
            "solar-input sample 0",
            "sun_pos_i_km must be finite",
            "validation",
        ] {
            assert!(
                error.contains(needle),
                "error '{error}' should contain '{needle}'"
            );
        }
    }

    /// MILESTONE KEY TEST (eclipse fractions consistent with
    /// `environment/eclipse`, `to_bits` tolerance 0): the
    /// crossing-geometry flyby (y0 = -8000 km, vy = 10 km/s, sun on -x)
    /// enters the earth shadow cylinder at the closed-form epoch
    /// `t* = (8000 - R) / 10` s where R is the registry earth radius —
    /// a rectangular lit/dark transition mid-span. Every telemetry solar
    /// sample bit-equals the test-side recomputation
    /// `solar_irradiance_w_m2(d) * area * efficiency * incidence *
    /// cylindrical_shadow_fraction` (the frozen factor order, with the
    /// inverse-square irradiance at the spacecraft-to-sun range) on the
    /// same sampled state and fabricated sun (same public code path),
    /// and the dark-sample count matches the closed-form crossing epoch
    /// within one grid step.
    #[test]
    fn solar_series_matches_eclipse_recomputation_bit_exactly() {
        let crossing_trajectory = || {
            knotted_trajectory(1260.0, |t| {
                [7378.137, -8000.0 + 10.0 * t, 0.0, 0.0, 10.0, 0.0]
            })
        };
        let mut contact = ground_contact_request(None);
        contact.link.trajectory = crossing_trajectory();
        let request = CommsDataFlowRequest {
            source: ContactSource::Ground(contact),
            generation: DataGenerationProfile::ConstantRate { rate_bps: 1000.0 },
            recorder: big_recorder(),
            sim_step_s: None,
            overhead_efficiency: 1.0,
            // Huge battery: the gate never interferes with the oracle.
            power: Some(power_subsystem(1.0e6, 0.5)),
            spacecraft: None,
            schedule: None,
        };
        let response = simulate_with_sun(request, SUN_ECLIPSE_POS_KM)
            .expect("crossing simulate should succeed");
        let telemetry = &response.telemetry;
        let n = telemetry.len();
        assert_eq!(telemetry.solar_input_w.len(), n);

        // Test-side recomputation over the SAME public code path: the
        // Trajectory StateProvider and the frozen eclipse shadow.
        let spice = SunSpice {
            sun_pos_km: SUN_ECLIPSE_POS_KM,
        };
        let bodies = BodyRegistry::default_solar_system();
        let ctx = Context::new(&spice, &bodies);
        let earth_radius_km = bodies
            .get("earth")
            .expect("earth should be in the default registry")
            .radius_km;
        let trajectory = crossing_trajectory();
        let (mut lit, mut dark) = (0_usize, 0_usize);
        for i in 0..n {
            let t_i = GROUND_SPAN.0 + i as f64 * GROUND_STEP_S;
            let state =
                StateProvider::state_at(&trajectory, t_i, &ctx).expect("state should sample");
            let sc_pos = [state[0], state[1], state[2]];
            let nu =
                cylindrical_shadow_fraction(sc_pos, SUN_ECLIPSE_POS_KM, [0.0; 3], earth_radius_km)
                    .expect("valid eclipse geometry");
            // The frozen factor order, spacecraft-to-sun range through
            // the same sub3/norm3 ops the implementation runs.
            let expected = solar_irradiance_w_m2(norm3(sub3(SUN_ECLIPSE_POS_KM, sc_pos)))
                * POWER_ARRAY_AREA_M2
                * POWER_ARRAY_EFFICIENCY
                * 1.0
                * nu;
            assert_eq!(
                telemetry.solar_input_w[i].to_bits(),
                expected.to_bits(),
                "solar_input_w[{i}]: got {}, expected {expected}",
                telemetry.solar_input_w[i]
            );
            if telemetry.solar_input_w[i] == 0.0 {
                dark += 1;
            } else {
                lit += 1;
            }
        }

        // Dark-sample count against the closed-form crossing epoch,
        // within one grid step.
        let t_star = (8000.0 - earth_radius_km) / 10.0;
        let expected_dark = (0..n)
            .filter(|&i| GROUND_SPAN.0 + i as f64 * GROUND_STEP_S > t_star)
            .count();
        assert!(
            dark.abs_diff(expected_dark) <= 1,
            "dark samples {dark} vs closed form {expected_dark} (t* = {t_star})"
        );
        assert!(
            lit >= 2 && dark >= 2,
            "non-vacuous: {lit} lit / {dark} dark"
        );
    }

    /// MILESTONE KEY TEST (gated-vs-ungated downlink volume delta,
    /// analytic, `to_bits` tolerance 0): total-eclipse sun placement
    /// (solar exactly 0.0 everywhere), base load 0.0, dyadic battery —
    /// capacity 128 Wh, DoD 0.25 (floor 96 Wh, headroom 32 Wh), unit
    /// efficiencies — and transmit load 225 W over 64 s steps (4 Wh per
    /// transmit step), so exactly `k = 32 / 4 = 8` in-window steps
    /// transmit before the gate closes. The downlink total against the
    /// SAME request with `power: None` differs by exactly
    /// `(m - k) * rate * dt`; the gate events match the closed-form
    /// gated interval; every gated sample drains exactly 0.0.
    #[test]
    fn gated_vs_ungated_downlink_volume_delta_analytic() {
        let gated = simulate_with_sun(powered_ground_request(128.0, 0.25), SUN_ECLIPSE_POS_KM)
            .expect("gated simulate should succeed");
        let ungated = simulate_with_sun(ground_request(None, None), SUN_ECLIPSE_POS_KM)
            .expect("ungated simulate should succeed");

        // Total eclipse: the solar channel is exactly 0.0 everywhere.
        assert!(
            gated.telemetry.solar_input_w.iter().all(|&w| w == 0.0),
            "total-eclipse placement must zero the whole solar channel"
        );
        assert_eq!(gated.windows.len(), 1, "the flyby is a single pass");

        // m: ungated in-window transmit steps (the final sample never
        // steps; here the pass closes well before the span end).
        let n = ungated.telemetry.len();
        let m = (0..n - 1)
            .filter(|&i| ungated.telemetry.link_closed[i])
            .count();
        // k: headroom / per-step drop = 32 Wh / 4 Wh, closed form.
        let k = 8_usize;
        assert!(m > k, "the pass must outlast the battery: m = {m}");

        // Exact volume delta.
        let delta = ungated.summary.total_downlinked_bits - gated.summary.total_downlinked_bits;
        let expected = (m - k) as f64 * BIT_RATE_BPS * GROUND_STEP_S;
        assert_eq!(
            delta.to_bits(),
            expected.to_bits(),
            "downlink volume delta: got {delta}, expected {expected}"
        );

        // Closed-form gated interval: the single pass is contiguous, so
        // the gated samples are exactly the in-window steps after the
        // k-th, and the flags collapse into ONE event spanning them.
        let first_in_window = (0..n)
            .find(|&i| ungated.telemetry.link_closed[i])
            .expect("the pass must exist");
        let gated_start = first_in_window + k;
        let gated_end = first_in_window + m - 1;
        for i in 0..n {
            let expected_gated = i >= gated_start && i <= gated_end;
            assert_eq!(
                gated.telemetry.transmit_gated[i], expected_gated,
                "transmit_gated[{i}]"
            );
            if expected_gated {
                assert_eq!(
                    gated.telemetry.downlink_rate_bps[i], 0.0,
                    "gated sample {i} must drain exactly 0.0"
                );
            }
        }
        assert_eq!(
            gated.telemetry.transmit_gate_events,
            vec![TransmitGateEvent {
                start_et_s: gated.telemetry.times_s[gated_start],
                end_et_s: gated.telemetry.times_s[gated_end],
            }],
        );

        // The RF chain is untouched by the power gate.
        assert_bits_identical(
            &gated.telemetry.margin_db,
            &ungated.telemetry.margin_db,
            "margin_db",
        );
        assert_eq!(gated.telemetry.link_closed, ungated.telemetry.link_closed);
    }

    /// C6 REGRESSION: `power: None` leaves all five power fields EMPTY
    /// and the response otherwise bit-identical (shared channels,
    /// windows, summary) to the same request run through the plain C6
    /// stub with an EMPTY body registry — the power seam must not touch
    /// the ungated path (no sun query, no registry dependency).
    #[test]
    fn power_none_keeps_c6_response_shape() {
        let baseline = simulate_with_identity_spice(ground_request(None, None))
            .expect("baseline C6 simulate should succeed");
        let unpowered = simulate_with_sun(ground_request(None, None), SUN_ECLIPSE_POS_KM)
            .expect("power-None simulate should succeed");

        assert!(unpowered.telemetry.battery_wh.is_empty());
        assert!(unpowered.telemetry.solar_input_w.is_empty());
        assert!(unpowered.telemetry.load_w.is_empty());
        assert!(unpowered.telemetry.transmit_gated.is_empty());
        assert!(unpowered.telemetry.transmit_gate_events.is_empty());

        for (a, b, name) in [
            (
                &baseline.telemetry.times_s,
                &unpowered.telemetry.times_s,
                "times_s",
            ),
            (
                &baseline.telemetry.recorder_fill_bits,
                &unpowered.telemetry.recorder_fill_bits,
                "recorder_fill_bits",
            ),
            (
                &baseline.telemetry.generation_rate_bps,
                &unpowered.telemetry.generation_rate_bps,
                "generation_rate_bps",
            ),
            (
                &baseline.telemetry.downlink_rate_bps,
                &unpowered.telemetry.downlink_rate_bps,
                "downlink_rate_bps",
            ),
            (
                &baseline.telemetry.margin_db,
                &unpowered.telemetry.margin_db,
                "margin_db",
            ),
            (
                &baseline.telemetry.cumulative_generated_bits,
                &unpowered.telemetry.cumulative_generated_bits,
                "cumulative_generated_bits",
            ),
            (
                &baseline.telemetry.cumulative_downlinked_bits,
                &unpowered.telemetry.cumulative_downlinked_bits,
                "cumulative_downlinked_bits",
            ),
            (
                &baseline.telemetry.cumulative_dropped_bits,
                &unpowered.telemetry.cumulative_dropped_bits,
                "cumulative_dropped_bits",
            ),
        ] {
            assert_bits_identical(a, b, name);
        }
        assert_eq!(
            baseline.telemetry.link_closed,
            unpowered.telemetry.link_closed
        );
        assert_eq!(
            baseline.telemetry.capacity_bits.to_bits(),
            unpowered.telemetry.capacity_bits.to_bits()
        );

        assert_eq!(baseline.windows.len(), unpowered.windows.len());
        for (a, b) in baseline.windows.iter().zip(&unpowered.windows) {
            assert_eq!(a.start_epoch_et().to_bits(), b.start_epoch_et().to_bits());
            assert_eq!(a.end_epoch_et().to_bits(), b.end_epoch_et().to_bits());
            assert_eq!(a.duration_s().to_bits(), b.duration_s().to_bits());
        }

        assert_eq!(
            baseline.summary.total_downlinked_bits.to_bits(),
            unpowered.summary.total_downlinked_bits.to_bits()
        );
        assert_eq!(
            baseline.summary.total_generated_bits.to_bits(),
            unpowered.summary.total_generated_bits.to_bits()
        );
        assert_eq!(baseline.summary.pass_count, unpowered.summary.pass_count);
        assert_eq!(
            baseline.summary.sample_count,
            unpowered.summary.sample_count
        );
    }

    /// Determinism (`to_bits` tolerance 0): two identical power runs
    /// replay bit-identically across every f64 channel INCLUDING the
    /// power channels, the gate flags, and the gate-event epochs.
    #[test]
    fn powered_runs_replay_bit_identically() {
        let make = || powered_ground_request(128.0, 0.25);
        let first =
            simulate_with_sun(make(), SUN_ECLIPSE_POS_KM).expect("first run should succeed");
        let second =
            simulate_with_sun(make(), SUN_ECLIPSE_POS_KM).expect("second run should succeed");

        // Non-vacuous: the gate must trip in this scenario.
        assert!(
            first.telemetry.transmit_gated.iter().any(|&gated| gated),
            "case must exercise the transmit gate"
        );

        for (a, b, name) in [
            (
                &first.telemetry.times_s,
                &second.telemetry.times_s,
                "times_s",
            ),
            (
                &first.telemetry.recorder_fill_bits,
                &second.telemetry.recorder_fill_bits,
                "recorder_fill_bits",
            ),
            (
                &first.telemetry.downlink_rate_bps,
                &second.telemetry.downlink_rate_bps,
                "downlink_rate_bps",
            ),
            (
                &first.telemetry.margin_db,
                &second.telemetry.margin_db,
                "margin_db",
            ),
            (
                &first.telemetry.cumulative_downlinked_bits,
                &second.telemetry.cumulative_downlinked_bits,
                "cumulative_downlinked_bits",
            ),
            (
                &first.telemetry.battery_wh,
                &second.telemetry.battery_wh,
                "battery_wh",
            ),
            (
                &first.telemetry.solar_input_w,
                &second.telemetry.solar_input_w,
                "solar_input_w",
            ),
            (&first.telemetry.load_w, &second.telemetry.load_w, "load_w"),
        ] {
            assert_bits_identical(a, b, name);
        }
        assert_eq!(
            first.telemetry.transmit_gated,
            second.telemetry.transmit_gated
        );
        assert!(!first.telemetry.transmit_gate_events.is_empty());
        assert_eq!(
            first.telemetry.transmit_gate_events.len(),
            second.telemetry.transmit_gate_events.len()
        );
        for (a, b) in first
            .telemetry
            .transmit_gate_events
            .iter()
            .zip(&second.telemetry.transmit_gate_events)
        {
            assert_eq!(a.start_et_s.to_bits(), b.start_et_s.to_bits());
            assert_eq!(a.end_et_s.to_bits(), b.end_et_s.to_bits());
        }
    }

    /// Battery telemetry sanity: `battery_wh[0]` equals the capacity
    /// bit-exactly (the FROZEN start-full convention) and every sample
    /// stays within the closed interval `floor..=capacity`; the fixture
    /// actually discharges down to the floor (non-vacuous).
    #[test]
    fn battery_telemetry_starts_full_and_stays_within_bounds() {
        let capacity_wh = 128.0;
        let floor_wh = 96.0; // 128 * (1 - 0.25), dyadic-exact
        let response = simulate_with_sun(
            powered_ground_request(capacity_wh, 0.25),
            SUN_ECLIPSE_POS_KM,
        )
        .expect("powered simulate should succeed");
        let telemetry = &response.telemetry;

        assert_eq!(telemetry.battery_wh.len(), telemetry.len());
        assert_eq!(
            telemetry.battery_wh[0].to_bits(),
            capacity_wh.to_bits(),
            "the battery must start full"
        );
        for (i, &wh) in telemetry.battery_wh.iter().enumerate() {
            assert!(
                (floor_wh..=capacity_wh).contains(&wh),
                "battery_wh[{i}] = {wh} outside [{floor_wh}, {capacity_wh}]"
            );
        }
        assert!(
            telemetry.battery_wh.contains(&floor_wh),
            "non-vacuous: the run must discharge to the floor"
        );
    }

    // -----------------------------------------------------------------
    // C8 schedule-gate tests
    // -----------------------------------------------------------------

    /// The C6 ground fixture with a schedule attached.
    fn scheduled_ground_request(schedule: Option<Vec<(f64, f64)>>) -> CommsDataFlowRequest {
        let mut request = ground_request(None, None);
        request.schedule = schedule;
        request
    }

    /// Assert two responses are fully bit-identical: every f64 telemetry
    /// channel (`to_bits` tolerance 0), every bool channel, the gate
    /// events, the windows, and the summary.
    fn assert_responses_bit_identical(a: &CommsDataFlowResponse, b: &CommsDataFlowResponse) {
        let channels = |t: &CommsTelemetry| {
            [
                ("times_s", t.times_s.clone()),
                ("recorder_fill_bits", t.recorder_fill_bits.clone()),
                ("generation_rate_bps", t.generation_rate_bps.clone()),
                ("downlink_rate_bps", t.downlink_rate_bps.clone()),
                ("margin_db", t.margin_db.clone()),
                (
                    "cumulative_generated_bits",
                    t.cumulative_generated_bits.clone(),
                ),
                (
                    "cumulative_downlinked_bits",
                    t.cumulative_downlinked_bits.clone(),
                ),
                ("cumulative_dropped_bits", t.cumulative_dropped_bits.clone()),
                ("battery_wh", t.battery_wh.clone()),
                ("solar_input_w", t.solar_input_w.clone()),
                ("load_w", t.load_w.clone()),
            ]
        };
        for ((name, x), (_, y)) in channels(&a.telemetry).iter().zip(channels(&b.telemetry)) {
            assert_bits_identical(x, &y, name);
        }
        assert_eq!(
            a.telemetry.capacity_bits.to_bits(),
            b.telemetry.capacity_bits.to_bits()
        );
        assert_eq!(a.telemetry.link_closed, b.telemetry.link_closed);
        assert_eq!(a.telemetry.transmit_gated, b.telemetry.transmit_gated);
        assert_eq!(
            a.telemetry.transmit_gate_events,
            b.telemetry.transmit_gate_events
        );

        assert_eq!(a.windows.len(), b.windows.len());
        for (i, (wa, wb)) in a.windows.iter().zip(&b.windows).enumerate() {
            assert_eq!(
                wa.start_epoch_et().to_bits(),
                wb.start_epoch_et().to_bits(),
                "window {i} start"
            );
            assert_eq!(
                wa.end_epoch_et().to_bits(),
                wb.end_epoch_et().to_bits(),
                "window {i} end"
            );
            assert_eq!(
                wa.duration_s().to_bits(),
                wb.duration_s().to_bits(),
                "window {i} duration"
            );
            assert_eq!(
                wa.tca_epoch_et().map(f64::to_bits),
                wb.tca_epoch_et().map(f64::to_bits),
                "window {i} tca epoch"
            );
            assert_eq!(
                wa.tca_range_km().map(f64::to_bits),
                wb.tca_range_km().map(f64::to_bits),
                "window {i} tca range"
            );
        }

        let summary_bits = |s: &CommsDataFlowSummary| {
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
        assert_eq!(summary_bits(&a.summary), summary_bits(&b.summary));
    }

    /// MILESTONE KEY TEST (C8 gate-seam regression lock, `to_bits`
    /// tolerance 0): the same request run with `schedule: None` and with
    /// a schedule covering the whole source span produces bit-identical
    /// telemetry channels (every f64, every bool), identical windows,
    /// and an identical summary — the gate seam is exact when the
    /// schedule excludes nothing.
    #[test]
    fn schedule_full_span_bit_identical_to_none() {
        let baseline = simulate_with_identity_spice(scheduled_ground_request(None))
            .expect("unscheduled simulate should succeed");
        let scheduled =
            simulate_with_identity_spice(scheduled_ground_request(Some(vec![GROUND_SPAN])))
                .expect("full-span scheduled simulate should succeed");

        // Non-vacuous: the run drains data through the gate.
        assert!(scheduled.summary.total_downlinked_bits > 0.0);
        assert_responses_bit_identical(&baseline, &scheduled);
    }

    /// MILESTONE KEY TEST (scheduled INTERSECT closed, analytic dyadic,
    /// exact): constant generation, the single RF flyby window, and a
    /// dyadic-grid schedule `[c, d]` strictly inside it. `link_closed`
    /// is true exactly at grid samples inside `[c, d]` (both endpoints
    /// inclusive), the downlinked total equals `drain_rate * dt *
    /// draining_steps` exactly (the DataFlowSim step convention: a
    /// sample drains iff gated true and not the final sample), and the
    /// margin channel is bit-identical to the unscheduled run — the
    /// schedule never touches the RF chain.
    #[test]
    fn scheduled_intersect_closed_analytic() {
        // Dyadic grid points: 384 = 6 * 64, 640 = 10 * 64.
        const SCHED: (f64, f64) = (384.0, 640.0);

        let unscheduled = simulate_with_identity_spice(scheduled_ground_request(None))
            .expect("unscheduled simulate should succeed");
        assert_eq!(unscheduled.windows.len(), 1, "the flyby is a single pass");
        let window = &unscheduled.windows[0];
        assert!(
            window.start_epoch_et() < SCHED.0 && SCHED.1 < window.end_epoch_et(),
            "the schedule must sit strictly inside the RF window \
             [{}, {}]",
            window.start_epoch_et(),
            window.end_epoch_et()
        );

        let response = simulate_with_identity_spice(scheduled_ground_request(Some(vec![SCHED])))
            .expect("scheduled simulate should succeed");

        // The response windows stay the RAW RF-feasible windows.
        assert_eq!(response.windows.len(), 1);
        assert_eq!(
            response.windows[0].start_epoch_et().to_bits(),
            window.start_epoch_et().to_bits()
        );
        assert_eq!(
            response.windows[0].end_epoch_et().to_bits(),
            window.end_epoch_et().to_bits()
        );
        assert_eq!(response.summary.pass_count, 1);

        // Gate membership: true exactly at grid samples inside [c, d],
        // both endpoints inclusive (the schedule is strictly inside the
        // RF window, so the intersection is exactly [c, d]).
        let telemetry = &response.telemetry;
        let n = telemetry.len();
        let mut draining_steps = 0usize;
        let mut rf_only = 0usize;
        for i in 0..n {
            let t_i = GROUND_SPAN.0 + i as f64 * GROUND_STEP_S;
            let scheduled = t_i >= SCHED.0 && t_i <= SCHED.1;
            assert_eq!(
                telemetry.link_closed[i], scheduled,
                "link_closed[{i}] at t = {t_i}"
            );
            if scheduled && i < n - 1 {
                draining_steps += 1;
            }
            if in_any_window(&response.windows, t_i) && !scheduled {
                rf_only += 1;
                assert_eq!(
                    telemetry.downlink_rate_bps[i], 0.0,
                    "RF-closed but unscheduled sample {i} must not drain"
                );
            }
        }
        // 384, 448, 512, 576, 640 — five draining step-start samples.
        assert_eq!(draining_steps, 5, "dyadic schedule step count");
        assert!(
            rf_only >= 2,
            "non-vacuous: {rf_only} RF-closed-but-unscheduled samples"
        );

        // Exact downlinked total per the DataFlowSim step convention
        // (the big recorder never starves; overhead efficiency 1.0).
        assert_eq!(
            response.summary.total_downlinked_bits.to_bits(),
            (draining_steps as f64 * BIT_RATE_BPS * GROUND_STEP_S).to_bits(),
            "downlinked total must equal drain_rate * dt * draining steps exactly"
        );

        // The schedule never touches the RF chain.
        assert_bits_identical(
            &response.telemetry.margin_db,
            &unscheduled.telemetry.margin_db,
            "margin_db",
        );
    }

    /// An EMPTY schedule is valid and means zero scheduled contact time:
    /// all-false `link_closed`, a downlinked total of exactly `0.0`, and
    /// the C6 conservation identity (generated = downlinked + stored +
    /// dropped) holding exactly at the final sample.
    #[test]
    fn empty_schedule_drains_nothing() {
        let response = simulate_with_identity_spice(scheduled_ground_request(Some(vec![])))
            .expect("empty-schedule simulate should succeed");
        let telemetry = &response.telemetry;

        assert!(
            telemetry.link_closed.iter().all(|&closed| !closed),
            "the drain gate must never open under an empty schedule"
        );
        assert_eq!(
            response.summary.total_downlinked_bits.to_bits(),
            0.0_f64.to_bits()
        );

        // C6 conservation identity, exact at the final sample.
        let last = telemetry.len() - 1;
        let stored = telemetry.recorder_fill_bits[last] - telemetry.recorder_fill_bits[0];
        assert_eq!(
            telemetry.cumulative_generated_bits[last].to_bits(),
            (telemetry.cumulative_downlinked_bits[last]
                + telemetry.cumulative_dropped_bits[last]
                + stored)
                .to_bits(),
            "generated must equal downlinked + dropped + stored exactly"
        );
        assert!(
            response.summary.total_generated_bits > 0.0,
            "non-vacuous: data must be generated"
        );

        // The RAW RF-feasible windows still surface.
        assert_eq!(response.summary.pass_count, 1);
        assert_eq!(response.windows.len(), 1);
    }

    /// Unsorted, overlapping schedule intervals are coalesced through
    /// the single-home interval math: the run is bit-identical to the
    /// equivalent sorted disjoint single-interval schedule.
    #[test]
    fn unsorted_overlapping_schedule_coalesced() {
        // (448, 704) and (384, 512) overlap and arrive out of order;
        // their union is (384, 704).
        let messy = simulate_with_identity_spice(scheduled_ground_request(Some(vec![
            (448.0, 704.0),
            (384.0, 512.0),
        ])))
        .expect("messy-schedule simulate should succeed");
        let clean =
            simulate_with_identity_spice(scheduled_ground_request(Some(vec![(384.0, 704.0)])))
                .expect("clean-schedule simulate should succeed");

        // Non-vacuous: the gate opens and data flows.
        assert!(messy.telemetry.link_closed.iter().any(|&closed| closed));
        assert!(messy.summary.total_downlinked_bits > 0.0);
        assert_responses_bit_identical(&messy, &clean);
    }

    /// Rule (g) rejections name `schedule[i]` and the values, and they
    /// arrive from `request.validate()` alone — before any engine work
    /// (`expect_rejects` never builds a `Context`).
    #[test]
    fn schedule_validation_rejections() {
        // NaN endpoint names the index and the finiteness rule.
        let mut request = ground_request(None, None);
        request.schedule = Some(vec![(0.0, 100.0), (f64::NAN, 200.0)]);
        expect_rejects(request, &["schedule[1]", "finite", "NaN"]);

        let mut request = ground_request(None, None);
        request.schedule = Some(vec![(0.0, f64::INFINITY)]);
        expect_rejects(request, &["schedule[0]", "finite", "inf"]);

        // start not strictly before end: degenerate and inverted.
        let mut request = ground_request(None, None);
        request.schedule = Some(vec![(300.0, 300.0)]);
        expect_rejects(request, &["schedule[0]", "strictly", "(300, 300)"]);

        let mut request = ground_request(None, None);
        request.schedule = Some(vec![(0.0, 100.0), (500.0, 400.0)]);
        expect_rejects(request, &["schedule[1]", "strictly", "(500, 400)"]);
    }

    /// C7 interaction: a powered downlink run with a sub-interval
    /// schedule respects the power gate and the schedule gate
    /// simultaneously — downlink happens only at samples that are
    /// scheduled AND RF-closed AND power-ungated, gated samples drain
    /// exactly `0.0`, and the analytic step counts hold (dyadic battery:
    /// 32 Wh headroom / 4 Wh per transmit step = 8 transmit steps).
    #[test]
    fn schedule_gate_composes_with_power() {
        // 384 is a dyadic grid point inside the RF pass; 946 lands just
        // inside the RF window end (~946.41 s), so the schedule excludes
        // the pass's first in-window sample (t = 320) and keeps nine
        // (t = 384..896) — one more than the battery headroom allows.
        const SCHED: (f64, f64) = (384.0, 946.0);
        let mut request = powered_ground_request(128.0, 0.25);
        request.schedule = Some(vec![SCHED]);
        let response = simulate_with_sun(request, SUN_ECLIPSE_POS_KM)
            .expect("powered scheduled simulate should succeed");
        let telemetry = &response.telemetry;
        let n = telemetry.len();
        assert_eq!(response.windows.len(), 1, "the flyby is a single pass");

        let mut draining = 0usize;
        let mut power_gated = 0usize;
        let mut rf_only = 0usize;
        for i in 0..n {
            let t_i = GROUND_SPAN.0 + i as f64 * GROUND_STEP_S;
            let scheduled = t_i >= SCHED.0 && t_i <= SCHED.1;
            let rf_closed = in_any_window(&response.windows, t_i);
            // The composed drain-eligibility gate: scheduled AND closed.
            assert_eq!(
                telemetry.link_closed[i],
                scheduled && rf_closed,
                "link_closed[{i}] at t = {t_i}"
            );
            if rf_closed && !scheduled {
                rf_only += 1;
                assert_eq!(
                    telemetry.downlink_rate_bps[i], 0.0,
                    "unscheduled sample {i} must not drain"
                );
                assert!(
                    !telemetry.transmit_gated[i],
                    "unscheduled sample {i} never wants to transmit"
                );
            }
            if telemetry.transmit_gated[i] {
                power_gated += 1;
                assert!(
                    telemetry.link_closed[i],
                    "power-gated sample {i} implies scheduled AND closed"
                );
                assert_eq!(
                    telemetry.downlink_rate_bps[i], 0.0,
                    "power-gated sample {i} must drain exactly 0.0"
                );
            }
            if telemetry.downlink_rate_bps[i] > 0.0 {
                draining += 1;
                assert!(
                    scheduled && rf_closed && !telemetry.transmit_gated[i],
                    "draining sample {i} must be scheduled AND closed AND power-ungated"
                );
            }
        }

        // Analytic counts: t = 320 is RF-closed but unscheduled; the
        // nine scheduled in-window steps split 8 transmitting (headroom
        // 32 Wh / 4 Wh per step) + 1 power-gated.
        assert!(rf_only >= 1, "non-vacuous: {rf_only} unscheduled samples");
        assert_eq!(draining, 8, "exactly k = 8 scheduled steps transmit");
        assert_eq!(power_gated, 1, "the ninth scheduled step is power-gated");
        assert_eq!(
            response.summary.total_downlinked_bits.to_bits(),
            (8.0 * BIT_RATE_BPS * GROUND_STEP_S).to_bits(),
            "the downlinked total must match the composed gate exactly"
        );
    }
}
