//! Context-free validation for comms operations.

use super::{
    contacts::lower_comms_contacts, link_budget::lower_comms_link_budget, lowering::*,
    schedule::lower_comms_schedule, *,
};

/// Link selection after the transport boundary.
///
/// Construction closes the DTO's open string/numeric shape into a domain value
/// with a closed direction and validated element names/rate parameters.
#[derive(Debug, Clone)]
pub(super) struct LoweredLinkSelection {
    direction: LinkDirection,
    transmitter: String,
    receiver: String,
    bit_rate_bps: f64,
    required_ebn0_db: f64,
}

impl LoweredLinkSelection {
    pub(super) fn new(dto: LinkSelectionDto) -> Result<Self, CliError> {
        if dto.transmitter.trim().is_empty() {
            return Err(
                CliError::validation("link transmitter name must be non-empty")
                    .at("/spec/link/transmitter"),
            );
        }
        if dto.receiver.trim().is_empty() {
            return Err(CliError::validation("link receiver name must be non-empty")
                .at("/spec/link/receiver"));
        }
        validate_link_rate_numbers("link", dto.bit_rate_bps, dto.required_ebn0_db, "/spec/link")?;
        Ok(Self {
            direction: direction_into_core(&dto.direction),
            transmitter: dto.transmitter,
            receiver: dto.receiver,
            bit_rate_bps: dto.bit_rate_bps,
            required_ebn0_db: dto.required_ebn0_db,
        })
    }

    pub(super) fn direction(&self) -> LinkDirection {
        self.direction
    }

    pub(super) fn transmitter(&self) -> &str {
        &self.transmitter
    }

    pub(super) fn receiver(&self) -> &str {
        &self.receiver
    }

    pub(super) fn bit_rate_bps(&self) -> f64 {
        self.bit_rate_bps
    }

    pub(super) fn required_ebn0_db(&self) -> f64 {
        self.required_ebn0_db
    }
}

// ── RF chain lowering ────────────────────────────────────────────────────────

/// Lower a gain pattern, converting DTO degrees to core radians (FROZEN
/// deg-in convention), and surface the core pattern validation eagerly.

pub(super) fn validate_rf_propagation(
    dto: Option<RfPropagationDto>,
) -> Result<RfPropagationConfig, CliError> {
    let config = rf_propagation_into_core(dto);
    config
        .validate()
        .map_err(|e| CliError::from(e).at("/spec/rf_propagation"))?;
    Ok(config)
}

/// Cross-check the lowered RF propagation config against a resolved
/// transmitter carrier frequency (core single source:
/// [`RfPropagationConfig::validate_carrier_frequency_hz`]), so `validate`
/// rejects e.g. a 94 GHz carrier under `itu_analytic` up front instead of
/// letting the run silently evaluate a flat-clamped model.
pub(super) fn validate_rf_carrier(
    config: &RfPropagationConfig,
    carrier_hz: f64,
) -> Result<(), CliError> {
    config
        .validate_carrier_frequency_hz(carrier_hz)
        .map_err(|e| CliError::from(e).at("/spec/rf_propagation"))
}

/// Cross-check every DIRECTION-RESOLVED transmitting carrier against
/// the lowered RF propagation model's frequency-validity windows — the
/// ONE validate-time rule body shared by `comms-link-budget`,
/// `comms-contacts`, `comms-schedule`, and the network ground edges:
/// downlink resolves `transmitter` in each spacecraft chain, uplink in
/// each terminal (an unresolved name is NOT an error here — the
/// link-end resolution rules own that rejection). Carrier-window
/// errors re-anchor at `rf_path`; the defensive crosslink arm
/// (unreachable from JSON — `LinkDirectionDto` has only
/// uplink/downlink) says `{operation} link.direction must be 'uplink'
/// or 'downlink'` anchored at `direction_path` (labels and paths kept
/// byte-identical to the four pre-extraction copies).
#[expect(
    clippy::too_many_arguments,
    reason = "one parameter per per-surface anchor (operation label, direction pointer, RF pointer); the four frozen call shapes pin every argument"
)]
pub(super) fn validate_direction_carrier(
    rf_config: &RfPropagationConfig,
    direction: LinkDirection,
    transmitter: &str,
    spacecraft: &[&CommsSubsystem],
    terminals: &[GroundTerminalSpec],
    operation: &str,
    direction_path: &str,
    rf_path: &str,
) -> Result<(), CliError> {
    match direction {
        LinkDirection::Downlink => {
            for comms in spacecraft {
                if let Some(tx) = comms.transmitter(transmitter) {
                    validate_rf_carrier(rf_config, tx.frequency_hz()).map_err(|e| e.at(rf_path))?;
                }
            }
        }
        LinkDirection::Uplink => {
            for terminal in terminals {
                if let Some(tx) = terminal.transmitter(transmitter) {
                    validate_rf_carrier(rf_config, tx.frequency_hz()).map_err(|e| e.at(rf_path))?;
                }
            }
        }
        LinkDirection::Crosslink => {
            return Err(CliError::validation(format!(
                "{operation} link.direction must be 'uplink' or 'downlink'"
            ))
            .at(direction_path));
        }
    }
    Ok(())
}

// ── Modem / Doppler lowering (C4) ────────────────────────────────────────────

/// Lower the modem block one-to-one onto the core [`ModemConfig`] /
/// [`AcmConfig`] and run the CORE `ModemConfig::validate` as the single
/// numeric source (symbol rate, ladder resolution against the embedded
/// `ModCodRegistry`, ladder order, ACM thresholds, policy dry run);
/// errors anchor at `path` (`/spec/modem` on the single-link
/// operations, the per-edge `/spec/edges/<k>/ground/modem` /
/// `/spec/edges/<k>/crosslink/modem` on the network surface).

pub(super) fn validate_relay_attitude_rejection(dto: &CommsContactsDto) -> Result<(), CliError> {
    if dto.relay.is_some() && dto.attitude.is_some() {
        return Err(CliError::validation(
            "comms-contacts relay mode does not support attitude in v1; the relay ground legs \
             are frozen ideal-pointing",
        )
        .at("/spec/attitude"));
    }
    Ok(())
}

/// Check an explicit `central_mu_km3_s2` DTO value: it must be finite and
/// at least 0.0 (`0.0` = force-free); errors anchor at
/// `/spec/central_mu_km3_s2`.

pub(super) fn validate_link_ends(
    link: &LoweredLinkSelection,
    direction: LinkDirection,
    terminal: &GroundTerminalSpec,
    spacecraft_comms: &CommsSubsystem,
) -> Result<(), CliError> {
    let (tx_resolved, rx_resolved, tx_end, rx_end) = match direction {
        LinkDirection::Downlink => (
            spacecraft_comms.transmitter(link.transmitter()).is_some(),
            terminal.receiver(link.receiver()).is_some(),
            "spacecraft_comms",
            "ground_terminal",
        ),
        LinkDirection::Uplink => (
            terminal.transmitter(link.transmitter()).is_some(),
            spacecraft_comms.receiver(link.receiver()).is_some(),
            "ground_terminal",
            "spacecraft_comms",
        ),
        // Defensive: LinkDirectionDto has only uplink/downlink, so this
        // arm is unreachable from JSON (crosslinks use the C5 relay
        // surface, not the single-terminal link operations).
        LinkDirection::Crosslink => {
            return Err(CliError::validation(
                "comms-contacts link.direction must be 'uplink' or 'downlink'",
            )
            .at("/spec/link/direction"));
        }
    };
    if !tx_resolved {
        return Err(CliError::validation(format!(
            "link transmitter '{}' does not resolve in {tx_end} (the transmitting end for \
             direction '{}')",
            link.transmitter(),
            direction.as_str()
        ))
        .at("/spec/link/transmitter"));
    }
    if !rx_resolved {
        return Err(CliError::validation(format!(
            "link receiver '{}' does not resolve in {rx_end} (the receiving end for \
             direction '{}')",
            link.receiver(),
            direction.as_str()
        ))
        .at("/spec/link/receiver"));
    }
    Ok(())
}

/// Enforce direction-based name resolution for the multi-terminal contact
/// search: the spacecraft-side element resolves once against
/// `spacecraft_comms`, while the ground-side element must resolve in EVERY
/// terminal (per-index error paths naming the element, the terminal's
/// station id, and the direction).
///
/// This deliberately does not reuse [`validate_link_ends`], which assumes
/// a single terminal and `/spec/ground_terminal`-anchored paths.
pub(super) fn validate_contact_link_ends(
    link: &LoweredLinkSelection,
    direction: LinkDirection,
    terminals: &[GroundTerminalSpec],
    spacecraft_comms: &CommsSubsystem,
) -> Result<(), CliError> {
    // Spacecraft end, checked once.
    let spacecraft_end_resolved = match direction {
        LinkDirection::Downlink => spacecraft_comms.transmitter(link.transmitter()).is_some(),
        LinkDirection::Uplink => spacecraft_comms.receiver(link.receiver()).is_some(),
        // Defensive: unreachable from JSON (LinkDirectionDto has only
        // uplink/downlink).
        LinkDirection::Crosslink => {
            return Err(CliError::validation(
                "comms-contacts link.direction must be 'uplink' or 'downlink'",
            )
            .at("/spec/link/direction"));
        }
    };
    if !spacecraft_end_resolved {
        let (what, name, end, path) = match direction {
            LinkDirection::Downlink => (
                "transmitter",
                link.transmitter(),
                "transmitting",
                "/spec/link/transmitter",
            ),
            LinkDirection::Uplink => (
                "receiver",
                link.receiver(),
                "receiving",
                "/spec/link/receiver",
            ),
            // Defensive: unreachable from JSON (LinkDirectionDto has only
            // uplink/downlink).
            LinkDirection::Crosslink => {
                return Err(CliError::validation(
                    "comms-contacts link.direction must be 'uplink' or 'downlink'",
                )
                .at("/spec/link/direction"));
            }
        };
        return Err(CliError::validation(format!(
            "link {what} '{name}' does not resolve in spacecraft_comms (the {end} end for \
             direction '{}')",
            direction.as_str()
        ))
        .at(path));
    }
    // Ground end, checked in every terminal.
    for (i, terminal) in terminals.iter().enumerate() {
        let (what, name, end, resolved) = match direction {
            LinkDirection::Downlink => (
                "receiver",
                link.receiver(),
                "receiving",
                terminal.receiver(link.receiver()).is_some(),
            ),
            LinkDirection::Uplink => (
                "transmitter",
                link.transmitter(),
                "transmitting",
                terminal.transmitter(link.transmitter()).is_some(),
            ),
            // Defensive: unreachable from JSON (LinkDirectionDto has only
            // uplink/downlink).
            LinkDirection::Crosslink => {
                return Err(CliError::validation(
                    "comms-contacts link.direction must be 'uplink' or 'downlink'",
                )
                .at("/spec/link/direction"));
            }
        };
        if !resolved {
            return Err(CliError::validation(format!(
                "link {what} '{name}' does not resolve in ground terminal '{}' (the {end} end \
                 for direction '{}')",
                terminal.station().id(),
                direction.as_str()
            ))
            .at(&format!("/spec/ground_terminals/{i}")));
        }
    }
    Ok(())
}

/// Check a link's numeric rate parameters (finite, direction-agnostic
/// bounds) — the ONE rule body shared by the `link` selections and the
/// network crosslink edges: messages name `{label} bit_rate_bps` /
/// `{label} required_ebn0_db` and anchor at `{base}/bit_rate_bps` /
/// `{base}/required_ebn0_db`.
pub(super) fn validate_link_rate_numbers(
    label: &str,
    bit_rate_bps: f64,
    required_ebn0_db: f64,
    base: &str,
) -> Result<(), CliError> {
    if !bit_rate_bps.is_finite() || bit_rate_bps <= 0.0 {
        return Err(CliError::validation(format!(
            "{label} bit_rate_bps must be finite and strictly positive, got {bit_rate_bps}"
        ))
        .at(&format!("{base}/bit_rate_bps")));
    }
    if !required_ebn0_db.is_finite() {
        return Err(CliError::validation(format!(
            "{label} required_ebn0_db must be finite, got {required_ebn0_db}"
        ))
        .at(&format!("{base}/required_ebn0_db")));
    }
    Ok(())
}

/// Check the sampling parameters: strictly positive finite step and, when
/// present, a finite absolute time span with `start < end`.
pub(super) fn validate_sampling(
    sample_step_s: f64,
    time_span_et_s: Option<[f64; 2]>,
) -> Result<(), CliError> {
    if !sample_step_s.is_finite() || sample_step_s <= 0.0 {
        return Err(CliError::validation(format!(
            "sample_step_s must be finite and strictly positive, got {sample_step_s}"
        ))
        .at("/spec/sample_step_s"));
    }
    if let Some([start, end]) = time_span_et_s
        && (!start.is_finite() || !end.is_finite() || start >= end)
    {
        return Err(CliError::validation(format!(
            "time_span_et_s must be finite with start < end, got [{start}, {end}]"
        ))
        .at("/spec/time_span_et_s"));
    }
    Ok(())
}

/// Check the closure threshold is finite (FROZEN margin rule: the link
/// closes iff `margin_db >= closure_threshold_db`).
pub(super) fn validate_closure_threshold(closure_threshold_db: f64) -> Result<(), CliError> {
    if !closure_threshold_db.is_finite() {
        return Err(CliError::validation(format!(
            "closure_threshold_db must be finite, got {closure_threshold_db}"
        ))
        .at("/spec/closure_threshold_db"));
    }
    Ok(())
}

/// Reject duplicate station ids across the lowered ground terminals: every
/// contact and sample row is attributed solely by `station_id` (as is the
/// per-station summary in `build_comms_contacts_output`), so two terminals
/// sharing an id — e.g. both left at the `"station"` default — would make
/// the streamed rows for two physical sites silently indistinguishable.
pub(super) fn validate_unique_station_ids(
    terminals: &[GroundTerminalSpec],
) -> Result<(), CliError> {
    let mut seen = std::collections::HashSet::new();
    for terminal in terminals {
        let id = terminal.station().id();
        if !seen.insert(id) {
            return Err(CliError::validation(format!(
                "duplicate ground terminal station id '{id}': contact/sample rows and the \
                 per-station summary are attributed by station id, so every terminal needs a \
                 unique one (set station.id explicitly)"
            ))
            .at("/spec/ground_terminals"));
        }
    }
    Ok(())
}

/// Describe the lowered ground terminals as grazing-guard endpoints and
/// reject `occlusion` / `line_of_sight` extra constraints whose blocking
/// sphere reaches a station on the same body (a zero-altitude station
/// against its own parent-body occluder sits exactly ON the sphere, which
/// silently empties or noise-fragments every contact window).
pub(super) fn check_terminal_grazing(
    terminals: &[GroundTerminalSpec],
    extra_constraints: &[LoweredAccessConstraint],
    ctx: &Context<'_>,
) -> Result<(), CliError> {
    let grounded: Vec<GroundedEndpoint> = terminals
        .iter()
        .enumerate()
        .filter_map(|(i, terminal)| {
            let station = terminal.station();
            let id = station.body_name();
            Some(GroundedEndpoint {
                body_key: id.clone(),
                radius_from_center_km: station.body_radius_km() + station.alt_km(),
                label: format!(
                    "/spec/ground_terminals/{i} (station '{}' on '{}' at alt_km {})",
                    station.id(),
                    id.as_str(),
                    station.alt_km()
                ),
            })
        })
        .collect();
    for (i, constraint) in extra_constraints.iter().enumerate() {
        check_grounded_endpoint_grazing(
            constraint,
            &grounded,
            &format!("/spec/extra_constraints/{i}"),
            ctx,
        )?;
    }
    Ok(())
}

// ── Validation dispatch ──────────────────────────────────────────────────────

/// Deserialize and construct the same complete context-free domain request
/// that `run` consumes, without executing its simulation truth blocks.
pub fn validate(operation: &str, spec: Value) -> Result<(), CliError> {
    match operation {
        "comms-link-budget" => {
            let dto: CommsLinkBudgetDto = deserialize_spec(spec)?;
            lower_comms_link_budget(dto).map(drop)
        }
        "comms-contacts" => {
            let dto: CommsContactsDto = deserialize_spec(spec)?;
            lower_comms_contacts(dto).map(drop)
        }
        "comms-schedule" => {
            let dto: CommsScheduleDto = deserialize_spec(spec)?;
            lower_comms_schedule(dto).map(drop)
        }
        other => Err(CliError::unsupported(format!(
            "operation '{other}' is not a comms operation"
        ))),
    }
}
