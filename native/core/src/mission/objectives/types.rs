/// Types for objective-based maneuver planning.
///
/// An *objective* is a declarative description of what the user wants to achieve
/// (e.g., "raise apoapsis to 42 164 km"). The planning system decomposes it into
/// concrete impulsive burns via recipes and solvers.
use std::{fmt, sync::Arc};

use crate::{
    dynamics::{
        dynamics::{ModelSpec, n_body::NBody, providers::EnvironmentQuery},
        integrators::IntegratorConfig,
        maneuvers::types::{EventCondition, ImpulsiveBurnSpec, ManeuverCommand, ManeuverPlan},
        propagation::SharedPropagationContext,
        transfers::{
            flyby::{bplane_frame, bplane_from_state, rp_beta_from_bplane, types::BPlane},
            scan::PreparedBodyEphemeris,
        },
    },
    environment::{bodies::CelestialBody, frames::Frame},
    math::{
        numerics::math::{add3, norm3, scale3, split_pos_vel, sub3},
        optimization::types::TerminationReason,
    },
    mission::scenario::BodyRegistryKey,
    runtime::errors::{LeibnizError, LeibnizResult},
};

// ---------------------------------------------------------------------------
// Supporting enums and structs
// ---------------------------------------------------------------------------

/// Specify a distance as either altitude above the central body or absolute radius.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum AltitudeOrRadius {
    Altitude(f64),
    Radius(f64),
}

impl AltitudeOrRadius {
    pub fn validate(&self) -> LeibnizResult<()> {
        let (label, value, allow_zero) = match self {
            Self::Altitude(value) => ("target altitude", *value, true),
            Self::Radius(value) => ("target radius", *value, false),
        };
        if !value.is_finite() || value < 0.0 || (!allow_zero && value == 0.0) {
            return Err(LeibnizError::validation(format!(
                "{label} must be finite and {}",
                if allow_zero {
                    "nonnegative"
                } else {
                    "positive"
                }
            )));
        }
        Ok(())
    }

    /// Resolve to an absolute radius given the central body's equatorial radius.
    pub fn to_radius(&self, body_radius: f64) -> f64 {
        match self {
            Self::Altitude(alt) => body_radius + alt,
            Self::Radius(r) => *r,
        }
    }
}

/// Where to perform a circularization burn.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CircularizeLocation {
    Apoapsis,
    Periapsis,
    /// Let the optimizer choose.
    Optimal,
}

/// How to determine a reference body's orbital elements.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum EpochRef {
    /// Evaluate body elements at a fixed epoch (ET seconds).
    Fixed(f64),
    /// Evaluate at the optimizer-chosen maneuver time.
    AtManeuver,
}

/// Time window for body-relative objectives.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TimeWindow {
    pub earliest: f64,
    pub latest: f64,
}

impl TimeWindow {
    pub fn new(earliest: f64, latest: f64) -> LeibnizResult<Self> {
        let window = Self { earliest, latest };
        window.validate()?;
        Ok(window)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        if !self.earliest.is_finite() || !self.latest.is_finite() {
            return Err(LeibnizError::validation(
                "time window bounds must be finite",
            ));
        }
        if self.latest <= self.earliest {
            return Err(LeibnizError::validation(
                "time window latest must be greater than earliest",
            ));
        }
        Ok(())
    }
}

/// Specify departure energy as C3 or V-infinity.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum C3OrVinf {
    C3(f64),
    VInfinity(f64),
}

impl C3OrVinf {
    pub fn to_c3(&self) -> LeibnizResult<f64> {
        let c3 = match self {
            Self::C3(c3) => *c3,
            Self::VInfinity(v_inf) => {
                if !v_inf.is_finite() || *v_inf < 0.0 {
                    return Err(LeibnizError::validation(
                        "escape v-infinity must be finite and nonnegative",
                    ));
                }
                v_inf * v_inf
            }
        };
        if !c3.is_finite() || c3 < 0.0 {
            return Err(LeibnizError::validation(
                "escape C3 must be finite and nonnegative",
            ));
        }
        Ok(c3)
    }

    pub fn to_vinf(&self) -> LeibnizResult<f64> {
        Ok(self.to_c3()?.sqrt())
    }
}

/// Orbital element representation system.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ElementRepr {
    Keplerian,
    Equinoctial,
}

impl ElementRepr {
    pub const fn supports(self, element: OrbitalElement) -> bool {
        match self {
            Self::Keplerian => matches!(
                element,
                OrbitalElement::SemiMajorAxis
                    | OrbitalElement::Eccentricity
                    | OrbitalElement::Inclination
                    | OrbitalElement::Raan
                    | OrbitalElement::ArgPeriapsis
                    | OrbitalElement::TrueAnomaly
            ),
            Self::Equinoctial => matches!(
                element,
                OrbitalElement::SemiLatusRectum
                    | OrbitalElement::H
                    | OrbitalElement::K
                    | OrbitalElement::P
                    | OrbitalElement::Q
            ),
        }
    }

    pub fn validate_targets(self, targets: &[ElementTarget]) -> LeibnizResult<()> {
        validate_target_list(targets, "target orbit")?;
        for target in targets {
            if !self.supports(target.element) {
                return Err(LeibnizError::validation(format!(
                    "target {:?} is not part of the {self:?} element representation",
                    target.element
                )));
            }
        }
        Ok(())
    }
}

/// Which orbital element to target.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum OrbitalElement {
    // Keplerian
    SemiMajorAxis,
    Eccentricity,
    Inclination,
    Raan,
    ArgPeriapsis,
    TrueAnomaly,
    // Equinoctial
    SemiLatusRectum,
    H,
    K,
    P,
    Q,
}

/// A single element target: which element and what value.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ElementTarget {
    pub element: OrbitalElement,
    pub value: f64,
}

impl ElementTarget {
    pub fn new(element: OrbitalElement, value: f64) -> LeibnizResult<Self> {
        let target = Self { element, value };
        target.validate()?;
        Ok(target)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        if !self.value.is_finite() {
            return Err(LeibnizError::validation(format!(
                "target {:?} value must be finite",
                self.element
            )));
        }
        match self.element {
            OrbitalElement::SemiMajorAxis | OrbitalElement::SemiLatusRectum
                if self.value <= 0.0 =>
            {
                Err(LeibnizError::validation(format!(
                    "target {:?} value must be positive",
                    self.element
                )))
            }
            OrbitalElement::Eccentricity if self.value < 0.0 => Err(LeibnizError::validation(
                "target eccentricity must be nonnegative",
            )),
            _ => Ok(()),
        }
    }
}

/// Geometry owned by a selected body encounter.
#[derive(Debug, Clone, PartialEq)]
pub(crate) enum EncounterGeometry {
    /// Position and velocity matching at the body's authoritative state.
    Rendezvous,
    /// A body-relative hyperbolic handoff governed by one B-plane target.
    Hyperbolic {
        periapsis_km: f64,
        b_plane: BPlane,
        inbound_v_inf: [f64; 3],
    },
}

/// Requested unpowered hyperbolic encounter before its executable handoff is
/// resolved. The periapsis radius is fixed by the objective, while the B-plane
/// orientation is selected by the Lambert boundary-value solve so no arrival
/// impulse is needed to manufacture the encounter state.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct BallisticEncounterIntent {
    body: BodyRegistryKey,
    epoch: f64,
    body_state: [f64; 6],
    reference_inbound_v_inf: [f64; 3],
    periapsis_km: f64,
    body_mu: f64,
    minimum_radius_km: f64,
}

impl BallisticEncounterIntent {
    #[allow(
        clippy::too_many_arguments,
        reason = "The constructor atomically binds all physical encounter invariants."
    )]
    pub(crate) fn new(
        body: BodyRegistryKey,
        epoch: f64,
        body_state: [f64; 6],
        reference_inbound_v_inf: [f64; 3],
        periapsis_km: f64,
        body_mu: f64,
        minimum_radius_km: f64,
    ) -> LeibnizResult<Self> {
        validate_encounter_epoch_and_state(epoch, &body_state)?;
        validate_hyperbolic_encounter_request(
            reference_inbound_v_inf,
            periapsis_km,
            body_mu,
            minimum_radius_km,
        )?;
        Ok(Self {
            body,
            epoch,
            body_state,
            reference_inbound_v_inf,
            periapsis_km,
            body_mu,
            minimum_radius_km,
        })
    }

    /// Point on the complete requested-periapsis sphere.
    ///
    /// The reference asymptote defines only a stable coordinate basis; it
    /// does not constrain the resolved Lambert endpoint to the reference
    /// hyperbola's one-dimensional periapsis cone.
    pub(crate) fn periapsis_position(
        &self,
        azimuth_rad: f64,
        polar_rad: f64,
    ) -> LeibnizResult<[f64; 3]> {
        if !azimuth_rad.is_finite()
            || !polar_rad.is_finite()
            || !(0.0..=std::f64::consts::PI).contains(&polar_rad)
        {
            return Err(LeibnizError::validation(
                "ballistic periapsis sphere angles must be finite with polar angle in [0, pi]",
            ));
        }
        let (s_axis, t_axis, r_axis) = bplane_frame(self.reference_inbound_v_inf)?;
        let transverse = add3(
            scale3(t_axis, azimuth_rad.cos()),
            scale3(r_axis, azimuth_rad.sin()),
        );
        let direction = add3(
            scale3(s_axis, polar_rad.cos()),
            scale3(transverse, polar_rad.sin()),
        );
        let (body_position, _) = split_pos_vel(&self.body_state);
        Ok(add3(body_position, scale3(direction, self.periapsis_km)))
    }

    pub(crate) fn body(&self) -> &BodyRegistryKey {
        &self.body
    }

    pub(crate) fn epoch(&self) -> f64 {
        self.epoch
    }

    pub(crate) fn body_state(&self) -> [f64; 6] {
        self.body_state
    }

    pub(crate) fn periapsis_km(&self) -> f64 {
        self.periapsis_km
    }

    pub(crate) fn body_mu(&self) -> f64 {
        self.body_mu
    }

    pub(crate) fn minimum_radius_km(&self) -> f64 {
        self.minimum_radius_km
    }
}

/// Exact departure paired with an unpowered encounter intent whose B-plane
/// orientation and handoff velocity still have to be solved together.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct SelectedBallisticEncounter {
    departure_epoch: f64,
    intent: BallisticEncounterIntent,
}

impl SelectedBallisticEncounter {
    pub(crate) fn new(
        departure_epoch: f64,
        intent: BallisticEncounterIntent,
    ) -> LeibnizResult<Self> {
        if !departure_epoch.is_finite() || departure_epoch >= intent.epoch() {
            return Err(LeibnizError::validation(format!(
                "selected ballistic encounter departure {departure_epoch} must be finite and precede arrival {}",
                intent.epoch()
            )));
        }
        Ok(Self {
            departure_epoch,
            intent,
        })
    }

    pub(crate) fn departure_epoch(&self) -> f64 {
        self.departure_epoch
    }

    pub(crate) fn intent(&self) -> &BallisticEncounterIntent {
        &self.intent
    }

    pub(crate) fn time_of_flight(&self) -> f64 {
        self.intent.epoch() - self.departure_epoch
    }
}

/// One invariant-bearing target shared by Lambert, flyby, insertion, and
/// capture planning.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct EncounterTarget {
    body: BodyRegistryKey,
    epoch: f64,
    body_state: [f64; 6],
    handoff_state: [f64; 6],
    geometry: EncounterGeometry,
}

impl EncounterTarget {
    pub(crate) fn rendezvous(
        body: BodyRegistryKey,
        epoch: f64,
        body_state: [f64; 6],
    ) -> LeibnizResult<Self> {
        validate_encounter_epoch_and_state(epoch, &body_state)?;
        Ok(Self {
            body,
            epoch,
            body_state,
            handoff_state: body_state,
            geometry: EncounterGeometry::Rendezvous,
        })
    }

    pub(crate) fn from_hyperbolic_handoff(
        body: BodyRegistryKey,
        epoch: f64,
        body_state: [f64; 6],
        handoff_state: [f64; 6],
        body_mu: f64,
        minimum_radius_km: f64,
    ) -> LeibnizResult<Self> {
        validate_encounter_epoch_and_state(epoch, &body_state)?;
        if handoff_state.iter().any(|value| !value.is_finite()) {
            return Err(LeibnizError::validation(
                "encounter handoff state must be finite",
            ));
        }
        let (body_position, body_velocity) = split_pos_vel(&body_state);
        let (handoff_position, handoff_velocity) = split_pos_vel(&handoff_state);
        let relative_position = sub3(handoff_position, body_position);
        let relative_velocity = sub3(handoff_velocity, body_velocity);
        let (b_plane, inbound_v_inf) =
            bplane_from_state(relative_position, relative_velocity, body_mu)?;
        let (periapsis_km, _) =
            rp_beta_from_bplane(b_plane.b_t, b_plane.b_r, norm3(inbound_v_inf), body_mu)?;
        let target = Self {
            body,
            epoch,
            body_state,
            handoff_state,
            geometry: EncounterGeometry::Hyperbolic {
                periapsis_km,
                b_plane,
                inbound_v_inf,
            },
        };
        target.validate_hyperbolic_geometry(body_mu, minimum_radius_km)?;
        Ok(target)
    }

    pub(crate) fn body(&self) -> &BodyRegistryKey {
        &self.body
    }

    pub(crate) fn epoch(&self) -> f64 {
        self.epoch
    }

    pub(crate) fn body_state(&self) -> [f64; 6] {
        self.body_state
    }

    pub(crate) fn handoff_state(&self) -> [f64; 6] {
        self.handoff_state
    }

    pub(crate) fn geometry(&self) -> &EncounterGeometry {
        &self.geometry
    }

    pub(crate) fn require_handoff(&self, epoch: f64, state: &[f64; 6]) -> LeibnizResult<()> {
        if epoch.to_bits() != self.epoch.to_bits() {
            return Err(LeibnizError::validation(format!(
                "encounter for '{}' requires exact epoch {}, got {epoch}",
                self.body, self.epoch
            )));
        }
        for (index, (actual, expected)) in state.iter().zip(self.handoff_state).enumerate() {
            // The N-body corrector contracts on a one-kilometre terminal
            // position tolerance; the handoff may not demand more precision
            // than its producing solver can establish.
            let tolerance = if index < 3 { 1.0 } else { 1.0e-8 };
            if !actual.is_finite() || (actual - expected).abs() > tolerance {
                return Err(LeibnizError::validation(format!(
                    "encounter handoff state for '{}' diverges at component {index}",
                    self.body
                )));
            }
        }
        Ok(())
    }

    fn validate_hyperbolic_geometry(
        &self,
        body_mu: f64,
        minimum_radius_km: f64,
    ) -> LeibnizResult<()> {
        let EncounterGeometry::Hyperbolic {
            periapsis_km,
            b_plane,
            inbound_v_inf,
        } = &self.geometry
        else {
            return Err(LeibnizError::validation(
                "hyperbolic encounter requires hyperbolic geometry",
            ));
        };
        validate_hyperbolic_encounter_inputs(
            *inbound_v_inf,
            *periapsis_km,
            b_plane.beta,
            body_mu,
            minimum_radius_km,
        )?;
        let recovered =
            rp_beta_from_bplane(b_plane.b_t, b_plane.b_r, norm3(*inbound_v_inf), body_mu)?;
        if (recovered.0 - periapsis_km).abs() > 1.0e-7 * periapsis_km.max(1.0)
            || (recovered.1 - b_plane.beta).abs() > 1.0e-10
        {
            return Err(LeibnizError::validation(
                "encounter B-plane is inconsistent with its periapsis target",
            ));
        }
        Ok(())
    }
}

/// An exact departure paired with the one encounter it is intended to reach.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct SelectedEncounter {
    departure_epoch: f64,
    target: EncounterTarget,
}

impl SelectedEncounter {
    pub(crate) fn new(departure_epoch: f64, target: EncounterTarget) -> LeibnizResult<Self> {
        if !departure_epoch.is_finite() || departure_epoch >= target.epoch() {
            return Err(LeibnizError::validation(format!(
                "selected encounter departure {departure_epoch} must be finite and precede arrival {}",
                target.epoch()
            )));
        }
        Ok(Self {
            departure_epoch,
            target,
        })
    }

    pub(crate) fn departure_epoch(&self) -> f64 {
        self.departure_epoch
    }

    pub(crate) fn target(&self) -> &EncounterTarget {
        &self.target
    }

    pub(crate) fn time_of_flight(&self) -> f64 {
        self.target.epoch() - self.departure_epoch
    }
}

fn validate_encounter_epoch_and_state(epoch: f64, body_state: &[f64; 6]) -> LeibnizResult<()> {
    if !epoch.is_finite() || body_state.iter().any(|value| !value.is_finite()) {
        return Err(LeibnizError::validation(
            "encounter epoch and authoritative body state must be finite",
        ));
    }
    Ok(())
}

fn validate_hyperbolic_encounter_inputs(
    inbound_v_inf: [f64; 3],
    periapsis_km: f64,
    beta_rad: f64,
    body_mu: f64,
    minimum_radius_km: f64,
) -> LeibnizResult<()> {
    validate_hyperbolic_encounter_request(inbound_v_inf, periapsis_km, body_mu, minimum_radius_km)?;
    if !beta_rad.is_finite() {
        return Err(LeibnizError::validation(
            "encounter B-plane angle must be finite",
        ));
    }
    Ok(())
}

fn validate_hyperbolic_encounter_request(
    inbound_v_inf: [f64; 3],
    periapsis_km: f64,
    body_mu: f64,
    minimum_radius_km: f64,
) -> LeibnizResult<()> {
    if inbound_v_inf.iter().any(|value| !value.is_finite()) || norm3(inbound_v_inf) <= 1.0e-12 {
        return Err(LeibnizError::validation(
            "encounter inbound asymptote must be finite and non-zero",
        ));
    }
    if !body_mu.is_finite() || body_mu <= 0.0 {
        return Err(LeibnizError::validation(
            "encounter body mu must be finite and physical",
        ));
    }
    if !minimum_radius_km.is_finite()
        || minimum_radius_km <= 0.0
        || !periapsis_km.is_finite()
        || periapsis_km <= minimum_radius_km
    {
        return Err(LeibnizError::validation(format!(
            "encounter periapsis {periapsis_km} km must exceed body radius {minimum_radius_km} km"
        )));
    }
    Ok(())
}

/// Departure direction constraints for escape maneuvers.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DepartureDirection {
    pub declination_deg: Option<f64>,
    pub raan_deg: Option<f64>,
}

impl DepartureDirection {
    pub fn to_unit_vector(self) -> LeibnizResult<[f64; 3]> {
        if self.declination_deg.is_none() && self.raan_deg.is_none() {
            return Err(LeibnizError::validation(
                "escape direction must specify declination or right ascension",
            ));
        }
        let declination_deg = self.declination_deg.unwrap_or(0.0);
        let right_ascension_deg = self.raan_deg.unwrap_or(0.0);
        if !declination_deg.is_finite() || !right_ascension_deg.is_finite() {
            return Err(LeibnizError::validation(
                "escape direction angles must be finite",
            ));
        }
        let declination = declination_deg.to_radians();
        let right_ascension = right_ascension_deg.to_radians();
        Ok([
            declination.cos() * right_ascension.cos(),
            declination.cos() * right_ascension.sin(),
            declination.sin(),
        ])
    }
}

/// Per-leg specification for a multi-body tour.
#[derive(Debug, Clone, PartialEq)]
pub struct TourLeg {
    pub body: BodyRegistryKey,
    pub arrival: ArrivalType,
    pub window: TimeWindow,
}

/// What happens when arriving at a body in a tour.
#[derive(Debug, Clone, PartialEq)]
pub enum ArrivalType {
    Flyby { periapsis_km: f64 },
    Rendezvous,
    OrbitInsertion { orbit: Vec<ElementTarget> },
}

impl ArrivalType {
    fn validate(&self) -> LeibnizResult<()> {
        match self {
            Self::Flyby { periapsis_km } => {
                require_positive_finite_value(*periapsis_km, "flyby periapsis_km")
            }
            Self::Rendezvous => Ok(()),
            Self::OrbitInsertion { orbit } => validate_bound_orbit(orbit, "orbit insertion"),
        }
    }
}

impl TourLeg {
    pub fn validate(&self) -> LeibnizResult<()> {
        self.arrival.validate()?;
        self.window.validate()
    }
}

// ---------------------------------------------------------------------------
// Wait conditions for sequencing
// ---------------------------------------------------------------------------

/// Condition that gates the next step in a mission script.
#[derive(Debug, Clone, PartialEq)]
pub enum WaitCondition {
    /// Wait for the Nth occurrence of an orbital event.
    Event {
        event: EventCondition,
        occurrence: u32,
    },
    /// Coast for a fixed duration (seconds).
    Duration(f64),
    /// Coast until an absolute epoch (seconds from t0).
    Epoch(f64),
}

impl WaitCondition {
    pub fn validate(&self) -> LeibnizResult<()> {
        match self {
            Self::Event { event, occurrence } => {
                if *occurrence == 0 {
                    return Err(LeibnizError::validation(
                        "wait event occurrence must be at least 1",
                    ));
                }
                validate_objective_event(event)
            }
            Self::Duration(seconds) => {
                require_positive_finite_value(*seconds, "wait duration seconds")
            }
            Self::Epoch(epoch) => require_finite_value(*epoch, "wait epoch"),
        }
    }

    fn collect_referenced_body_ids(&self, out: &mut Vec<BodyRegistryKey>) -> LeibnizResult<()> {
        if let Self::Event { event, .. } = self {
            event.collect_referenced_body_ids(out)?;
        }
        Ok(())
    }
}

// ---------------------------------------------------------------------------
// The main objective enum
// ---------------------------------------------------------------------------

/// Declarative description of what the user wants to achieve.
#[derive(Debug, Clone, PartialEq)]
pub enum ManeuverObjective {
    // --- Tier 1: Element targeting ---
    SetApoapsis {
        target: AltitudeOrRadius,
    },
    SetPeriapsis {
        target: AltitudeOrRadius,
    },
    SetSemiMajorAxis {
        target_km: f64,
    },
    SetEccentricity {
        target: f64,
    },
    SetInclination {
        target_deg: f64,
    },
    SetRaan {
        target_deg: f64,
    },
    SetArgPeriapsis {
        target_deg: f64,
    },
    SetPeriod {
        target_seconds: f64,
    },
    Circularize {
        at: CircularizeLocation,
    },
    TargetOrbit {
        targets: Vec<ElementTarget>,
        repr: ElementRepr,
    },

    // --- Tier 2: Standard transfers ---
    HohmannTransfer {
        target: AltitudeOrRadius,
    },
    BiEllipticTransfer {
        target: AltitudeOrRadius,
        intermediate: AltitudeOrRadius,
    },
    PhasingManeuver {
        target_phase_deg: f64,
        n_revs: Option<u32>,
    },
    GeneralTransfer {
        target_orbit: Vec<ElementTarget>,
    },

    // --- Tier 3: Body-relative ---
    MatchElement {
        body: BodyRegistryKey,
        element: OrbitalElement,
        epoch_ref: EpochRef,
    },
    MatchPlane {
        body: BodyRegistryKey,
        epoch_ref: EpochRef,
    },
    CoplanarTransfer {
        body: BodyRegistryKey,
        epoch_ref: EpochRef,
    },
    Rendezvous {
        body: BodyRegistryKey,
        window: TimeWindow,
    },
    Flyby {
        body: BodyRegistryKey,
        periapsis_km: f64,
        window: TimeWindow,
    },
    OrbitInsertion {
        body: BodyRegistryKey,
        target_orbit: Vec<ElementTarget>,
        window: TimeWindow,
    },

    // --- Tier 4: Escape/Capture ---
    Escape {
        energy: C3OrVinf,
        direction: Option<DepartureDirection>,
    },
    Capture {
        body: BodyRegistryKey,
        target_orbit: Vec<ElementTarget>,
    },

    // --- Conditions ---
    /// Wait for a condition before the next objective in a sequence.
    WaitFor {
        condition: WaitCondition,
    },

    // --- Composite ---
    Sequence {
        objectives: Vec<ManeuverObjective>,
    },
    MultiBodyTour {
        legs: Vec<TourLeg>,
    },
}

/// Aggregate shape authority for declarative maneuver-objective trees.
///
/// The same limits apply at every adapter and before every recursive lowering
/// boundary so a syntactically valid objective cannot create unbounded stack or
/// planning work.
pub const MAX_OBJECTIVE_TREE_NODES: usize = 10_000;
pub const MAX_OBJECTIVE_TREE_LEAVES: usize = 10_000;
pub const MAX_OBJECTIVE_TREE_DEPTH: usize = 128;
/// Maximum number of element constraints carried by one objective payload.
///
/// There are eleven supported [`OrbitalElement`] variants. Repeating an
/// element is ambiguous rather than additional intent, so no valid payload
/// needs more than eleven entries.
pub const MAX_OBJECTIVE_ELEMENT_TARGETS: usize = 11;
/// Maximum total element-target payload entries retained by one objective tree.
pub const MAX_OBJECTIVE_TREE_ELEMENT_TARGETS: usize = 10_000;
/// Maximum aggregate element-solver work admitted by one objective tree.
///
/// A sequence partitions the same planning budget; it does not receive one
/// full solver allowance per leaf.
pub const MAX_OBJECTIVE_SOLVER_WORK: usize = 100_000_000;

const ELEMENT_DECISIONS_PER_BURN: usize = 4;
pub(crate) const ELEMENT_LOCAL_ITERATIONS: usize = 200;
pub(crate) const ELEMENT_MAX_GEOMETRY_WARM_STARTS: usize = 3;
pub(crate) const ELEMENT_HYBRID_MAX_HOPS: usize = 64;
pub(crate) const ELEMENT_GLOBAL_GENERATIONS: usize = 500;
pub(crate) const ELEMENT_GLOBAL_FINALISTS: usize = 3;
pub(crate) const ELEMENT_DE_POPULATION_PER_DECISION: usize = 15;
const ELEMENT_MAX_LOCAL_STARTS: usize = 1 + ELEMENT_MAX_GEOMETRY_WARM_STARTS;
const ELEMENT_MAX_GLOBAL_LOCAL_STARTS: usize =
    1 + ELEMENT_GLOBAL_FINALISTS + ELEMENT_MAX_GEOMETRY_WARM_STARTS;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ObjectiveTreeBudget {
    node_count: usize,
    leaf_work_count: usize,
    max_depth: usize,
    element_target_count: usize,
    solver_work_count: usize,
}

impl ObjectiveTreeBudget {
    pub fn try_new(
        node_count: usize,
        leaf_work_count: usize,
        max_depth: usize,
    ) -> LeibnizResult<Self> {
        Self::try_new_with_work(node_count, leaf_work_count, max_depth, 0, 0)
    }

    /// Validate the complete retained and executable shape of an objective
    /// tree. Adapters use this before recursive lowering or cloning, and the
    /// planner repeats it with the selected solver strategy before preparation
    /// or execution.
    pub fn try_new_with_work(
        node_count: usize,
        leaf_work_count: usize,
        max_depth: usize,
        element_target_count: usize,
        solver_work_count: usize,
    ) -> LeibnizResult<Self> {
        if node_count == 0 || node_count > MAX_OBJECTIVE_TREE_NODES {
            return Err(LeibnizError::validation(format!(
                "objective tree node count must be in 1..={MAX_OBJECTIVE_TREE_NODES}, got {node_count}"
            )));
        }
        if leaf_work_count > MAX_OBJECTIVE_TREE_LEAVES {
            return Err(LeibnizError::validation(format!(
                "objective tree leaf work must not exceed {MAX_OBJECTIVE_TREE_LEAVES}, got {leaf_work_count}"
            )));
        }
        if max_depth == 0 || max_depth > MAX_OBJECTIVE_TREE_DEPTH {
            return Err(LeibnizError::validation(format!(
                "objective tree depth must be in 1..={MAX_OBJECTIVE_TREE_DEPTH}, got {max_depth}"
            )));
        }
        if element_target_count > MAX_OBJECTIVE_TREE_ELEMENT_TARGETS {
            return Err(LeibnizError::validation(format!(
                "objective tree element-target count must not exceed {MAX_OBJECTIVE_TREE_ELEMENT_TARGETS}, got {element_target_count}"
            )));
        }
        if solver_work_count > MAX_OBJECTIVE_SOLVER_WORK {
            return Err(LeibnizError::validation(format!(
                "objective tree aggregate solver work must not exceed {MAX_OBJECTIVE_SOLVER_WORK}, got {solver_work_count}"
            )));
        }
        Ok(Self {
            node_count,
            leaf_work_count,
            max_depth,
            element_target_count,
            solver_work_count,
        })
    }

    pub fn validate_element_target_count(target_count: usize) -> LeibnizResult<()> {
        if target_count == 0 || target_count > MAX_OBJECTIVE_ELEMENT_TARGETS {
            return Err(LeibnizError::validation(format!(
                "objective element-target count must be in 1..={MAX_OBJECTIVE_ELEMENT_TARGETS}, got {target_count}"
            )));
        }
        Ok(())
    }

    /// Return `(decision_count, solver_work)` for one element-targeting solve.
    /// This is the single work formula used by both leaf execution and
    /// aggregate objective-tree preflight.
    pub fn element_solver_work(
        burn_count: usize,
        target_count: usize,
        strategy: SolverStrategy,
    ) -> LeibnizResult<(usize, usize)> {
        if burn_count == 0 || burn_count > MAX_OBJECTIVE_BURNS as usize {
            return Err(LeibnizError::validation(format!(
                "element targeting decision burns must be in 1..={MAX_OBJECTIVE_BURNS}, got {burn_count}"
            )));
        }
        Self::validate_element_target_count(target_count)?;
        let decision_count = burn_count
            .checked_mul(ELEMENT_DECISIONS_PER_BURN)
            .ok_or_else(|| {
                LeibnizError::validation("element targeting decision count overflowed")
            })?;
        let callback_width = target_count
            .checked_add(1)
            .ok_or_else(|| LeibnizError::validation("element callback width overflowed"))?;
        let local_work = decision_count
            .checked_mul(2)
            .and_then(|work| work.checked_mul(callback_width))
            .and_then(|work| work.checked_mul(ELEMENT_LOCAL_ITERATIONS))
            .ok_or_else(|| LeibnizError::validation("element local-solver work overflowed"))?;
        let solver_work = match strategy {
            SolverStrategy::Global => {
                let population = decision_count
                    .checked_mul(ELEMENT_DE_POPULATION_PER_DECISION)
                    .ok_or_else(|| {
                        LeibnizError::validation("element global population size overflowed")
                    })?;
                let global_work = ELEMENT_GLOBAL_GENERATIONS
                    .checked_add(1)
                    .and_then(|generations| generations.checked_mul(population))
                    .ok_or_else(|| {
                        LeibnizError::validation("element global-solver work overflowed")
                    })?;
                local_work
                    .checked_mul(ELEMENT_MAX_GLOBAL_LOCAL_STARTS)
                    .and_then(|work| work.checked_add(global_work))
                    .ok_or_else(|| {
                        LeibnizError::validation("element hybrid global/local work overflowed")
                    })?
            }
            SolverStrategy::Hybrid => local_work
                .checked_mul(ELEMENT_HYBRID_MAX_HOPS)
                .ok_or_else(|| LeibnizError::validation("element basin-hopping work overflowed"))?,
            SolverStrategy::Auto | SolverStrategy::Analytical | SolverStrategy::Local => local_work
                .checked_mul(ELEMENT_MAX_LOCAL_STARTS)
                .ok_or_else(|| {
                    LeibnizError::validation("element local multistart work overflowed")
                })?,
        };
        if solver_work > MAX_OBJECTIVE_SOLVER_WORK {
            return Err(LeibnizError::validation(format!(
                "element targeting solver work {solver_work} exceeds ceiling {MAX_OBJECTIVE_SOLVER_WORK}"
            )));
        }
        Ok((decision_count, solver_work))
    }

    pub fn validate_sequence_width(objective_count: usize) -> LeibnizResult<()> {
        if objective_count == 0 || objective_count > MAX_OBJECTIVE_TREE_NODES {
            return Err(LeibnizError::validation(format!(
                "objective sequence size must be in 1..={MAX_OBJECTIVE_TREE_NODES}, got {objective_count}"
            )));
        }
        Ok(())
    }

    pub fn validate_tour_width(leg_count: usize) -> LeibnizResult<()> {
        if leg_count == 0 || leg_count > MAX_OBJECTIVE_TREE_LEAVES {
            return Err(LeibnizError::validation(format!(
                "multi-body tour size must be in 1..={MAX_OBJECTIVE_TREE_LEAVES}, got {leg_count}"
            )));
        }
        Ok(())
    }

    pub fn for_objective(root: &ManeuverObjective) -> LeibnizResult<Self> {
        Self::for_objective_with_strategy(root, SolverStrategy::Auto)
    }

    pub fn for_objective_with_strategy(
        root: &ManeuverObjective,
        strategy: SolverStrategy,
    ) -> LeibnizResult<Self> {
        let mut node_count = 0usize;
        let mut leaf_work_count = 0usize;
        let mut max_depth = 0usize;
        let mut element_target_count = 0usize;
        let mut solver_work_count = 0usize;
        let mut pending = vec![(root, 1usize)];

        while let Some((objective, depth)) = pending.pop() {
            node_count = node_count.checked_add(1).ok_or_else(|| {
                LeibnizError::validation("objective tree node count overflowed usize")
            })?;
            max_depth = max_depth.max(depth);
            Self::try_new_with_work(
                node_count,
                leaf_work_count,
                max_depth,
                element_target_count,
                solver_work_count,
            )?;

            match objective {
                ManeuverObjective::Sequence { objectives } => {
                    Self::validate_sequence_width(objectives.len())?;
                    let projected_nodes = node_count
                        .checked_add(pending.len())
                        .and_then(|count| count.checked_add(objectives.len()))
                        .ok_or_else(|| {
                            LeibnizError::validation(
                                "objective tree pending node count overflowed usize",
                            )
                        })?;
                    if projected_nodes > MAX_OBJECTIVE_TREE_NODES {
                        return Err(LeibnizError::validation(format!(
                            "objective tree node count must not exceed {MAX_OBJECTIVE_TREE_NODES}, projected at least {projected_nodes}"
                        )));
                    }
                    let child_depth = depth.checked_add(1).ok_or_else(|| {
                        LeibnizError::validation("objective tree depth overflowed usize")
                    })?;
                    if child_depth > MAX_OBJECTIVE_TREE_DEPTH {
                        return Err(LeibnizError::validation(format!(
                            "objective tree depth must not exceed {MAX_OBJECTIVE_TREE_DEPTH}, projected at least {child_depth}"
                        )));
                    }
                    pending.extend(
                        objectives
                            .iter()
                            .rev()
                            .map(|objective| (objective, child_depth)),
                    );
                }
                ManeuverObjective::MultiBodyTour { legs } => {
                    Self::validate_tour_width(legs.len())?;
                    leaf_work_count = leaf_work_count.checked_add(legs.len()).ok_or_else(|| {
                        LeibnizError::validation("objective tree leaf work overflowed usize")
                    })?;
                    for leg in legs {
                        let (targets, work) = Self::tour_leg_work(leg, strategy)?;
                        element_target_count =
                            element_target_count.checked_add(targets).ok_or_else(|| {
                                LeibnizError::validation(
                                    "objective tree element-target count overflowed usize",
                                )
                            })?;
                        solver_work_count =
                            solver_work_count.checked_add(work).ok_or_else(|| {
                                LeibnizError::validation(
                                    "objective tree solver-work count overflowed usize",
                                )
                            })?;
                        Self::try_new_with_work(
                            node_count,
                            leaf_work_count,
                            max_depth,
                            element_target_count,
                            solver_work_count,
                        )?;
                    }
                }
                _ => {
                    leaf_work_count = leaf_work_count.checked_add(1).ok_or_else(|| {
                        LeibnizError::validation("objective tree leaf work overflowed usize")
                    })?;
                    let (targets, work) = Self::objective_node_work(objective, strategy)?;
                    element_target_count =
                        element_target_count.checked_add(targets).ok_or_else(|| {
                            LeibnizError::validation(
                                "objective tree element-target count overflowed usize",
                            )
                        })?;
                    solver_work_count = solver_work_count.checked_add(work).ok_or_else(|| {
                        LeibnizError::validation(
                            "objective tree solver-work count overflowed usize",
                        )
                    })?;
                }
            }

            Self::try_new_with_work(
                node_count,
                leaf_work_count,
                max_depth,
                element_target_count,
                solver_work_count,
            )?;
        }

        Self::try_new_with_work(
            node_count,
            leaf_work_count,
            max_depth,
            element_target_count,
            solver_work_count,
        )
    }

    /// Start a preflight aggregate for a Python/config sequence before any
    /// child objective is cloned.
    pub fn sequence_root(child_count: usize) -> LeibnizResult<Self> {
        Self::validate_sequence_width(child_count)?;
        Self::try_new(1, 0, 1)
    }

    /// Add a borrowed sequence child to a preflight aggregate. The child is
    /// traversed and charged before the caller clones it.
    pub fn checked_add_sequence_child(
        self,
        child: &ManeuverObjective,
        strategy: SolverStrategy,
    ) -> LeibnizResult<Self> {
        let child = Self::for_objective_with_strategy(child, strategy)?;
        let node_count = self
            .node_count
            .checked_add(child.node_count)
            .ok_or_else(|| {
                LeibnizError::validation("objective sequence node count overflowed usize")
            })?;
        let leaf_work_count = self
            .leaf_work_count
            .checked_add(child.leaf_work_count)
            .ok_or_else(|| {
                LeibnizError::validation("objective sequence leaf work overflowed usize")
            })?;
        let child_depth = child
            .max_depth
            .checked_add(1)
            .ok_or_else(|| LeibnizError::validation("objective sequence depth overflowed usize"))?;
        let element_target_count = self
            .element_target_count
            .checked_add(child.element_target_count)
            .ok_or_else(|| {
                LeibnizError::validation("objective sequence element-target count overflowed usize")
            })?;
        let solver_work_count = self
            .solver_work_count
            .checked_add(child.solver_work_count)
            .ok_or_else(|| {
                LeibnizError::validation("objective sequence solver work overflowed usize")
            })?;
        Self::try_new_with_work(
            node_count,
            leaf_work_count,
            self.max_depth.max(child_depth),
            element_target_count,
            solver_work_count,
        )
    }

    /// Start a borrowed multi-body-tour preflight before any leg is cloned.
    pub fn tour_root(leg_count: usize) -> LeibnizResult<Self> {
        Self::validate_tour_width(leg_count)?;
        Self::try_new(1, leg_count, 1)
    }

    pub fn checked_add_tour_leg(
        self,
        leg: &TourLeg,
        strategy: SolverStrategy,
    ) -> LeibnizResult<Self> {
        let (targets, work) = Self::tour_leg_work(leg, strategy)?;
        Self::try_new_with_work(
            self.node_count,
            self.leaf_work_count,
            self.max_depth,
            self.element_target_count
                .checked_add(targets)
                .ok_or_else(|| {
                    LeibnizError::validation("objective tour element-target count overflowed usize")
                })?,
            self.solver_work_count.checked_add(work).ok_or_else(|| {
                LeibnizError::validation("objective tour solver work overflowed usize")
            })?,
        )
    }

    fn objective_node_work(
        objective: &ManeuverObjective,
        strategy: SolverStrategy,
    ) -> LeibnizResult<(usize, usize)> {
        let element_work = |burns, targets| {
            Self::element_solver_work(burns, targets, strategy).map(|(_, work)| work)
        };
        let (target_count, solver_work) = match objective {
            ManeuverObjective::SetEccentricity { .. } => (0, element_work(1, 1)?),
            ManeuverObjective::SetRaan { .. } => (0, element_work(2, 4)?),
            ManeuverObjective::SetArgPeriapsis { .. } => (0, element_work(2, 5)?),
            ManeuverObjective::TargetOrbit { targets, .. } => {
                Self::validate_element_target_count(targets.len())?;
                let burns = if targets.len() <= 2 { 1 } else { 2 };
                (targets.len(), element_work(burns, targets.len())?)
            }
            ManeuverObjective::GeneralTransfer { target_orbit } => {
                Self::validate_element_target_count(target_orbit.len())?;
                let burns = if target_orbit.len() <= 3 { 2 } else { 3 };
                (target_orbit.len(), element_work(burns, target_orbit.len())?)
            }
            ManeuverObjective::MatchElement { element, .. } => match element {
                OrbitalElement::Eccentricity => (0, element_work(2, 3)?),
                OrbitalElement::ArgPeriapsis => (0, element_work(2, 4)?),
                _ => (0, 0),
            },
            ManeuverObjective::OrbitInsertion { target_orbit, .. }
            | ManeuverObjective::Capture { target_orbit, .. } => {
                Self::validate_element_target_count(target_orbit.len())?;
                (target_orbit.len(), element_work(2, target_orbit.len())?)
            }
            _ => (0, 0),
        };
        Ok((target_count, solver_work))
    }

    fn tour_leg_work(leg: &TourLeg, strategy: SolverStrategy) -> LeibnizResult<(usize, usize)> {
        match &leg.arrival {
            ArrivalType::OrbitInsertion { orbit } => {
                Self::validate_element_target_count(orbit.len())?;
                Ok((
                    orbit.len(),
                    Self::element_solver_work(2, orbit.len(), strategy)?.1,
                ))
            }
            ArrivalType::Flyby { .. } | ArrivalType::Rendezvous => Ok((0, 0)),
        }
    }

    pub fn node_count(self) -> usize {
        self.node_count
    }

    pub fn leaf_work_count(self) -> usize {
        self.leaf_work_count
    }

    pub fn max_depth(self) -> usize {
        self.max_depth
    }

    pub fn element_target_count(self) -> usize {
        self.element_target_count
    }

    pub fn solver_work_count(self) -> usize {
        self.solver_work_count
    }
}

impl ManeuverObjective {
    pub fn validated(self) -> LeibnizResult<Self> {
        self.validate()?;
        Ok(self)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        ObjectiveTreeBudget::for_objective(self)?;
        let mut pending = vec![self];
        while let Some(objective) = pending.pop() {
            objective.validate_node()?;
            if let Self::Sequence { objectives } = objective {
                pending.extend(objectives.iter().rev());
            }
        }
        Ok(())
    }

    fn validate_node(&self) -> LeibnizResult<()> {
        match self {
            Self::SetApoapsis { target }
            | Self::SetPeriapsis { target }
            | Self::HohmannTransfer { target } => target.validate(),
            Self::BiEllipticTransfer {
                target,
                intermediate,
            } => {
                target.validate()?;
                intermediate.validate()
            }
            Self::SetSemiMajorAxis { target_km } => {
                require_positive_finite_value(*target_km, "target semi-major axis")
            }
            Self::SetEccentricity { target } => {
                if !target.is_finite() || !(0.0..1.0).contains(target) {
                    return Err(LeibnizError::validation(
                        "target eccentricity must be finite and in [0, 1)",
                    ));
                }
                Ok(())
            }
            Self::SetInclination { target_deg }
            | Self::SetRaan { target_deg }
            | Self::SetArgPeriapsis { target_deg } => {
                require_finite_value(*target_deg, "target angle")
            }
            Self::SetPeriod { target_seconds } => {
                require_positive_finite_value(*target_seconds, "target period seconds")
            }
            Self::Circularize { .. } => Ok(()),
            Self::TargetOrbit { targets, repr } => repr.validate_targets(targets),
            Self::GeneralTransfer {
                target_orbit: targets,
            } => validate_target_list(targets, "target orbit"),
            Self::PhasingManeuver {
                target_phase_deg,
                n_revs,
            } => {
                require_finite_value(*target_phase_deg, "target phase")?;
                if n_revs.is_some_and(|value| value == 0) {
                    return Err(LeibnizError::validation(
                        "phasing maneuver revolutions must be at least 1 when supplied",
                    ));
                }
                Ok(())
            }
            Self::MatchElement { epoch_ref, .. }
            | Self::MatchPlane { epoch_ref, .. }
            | Self::CoplanarTransfer { epoch_ref, .. } => validate_epoch_ref(epoch_ref),
            Self::Rendezvous { window, .. } => window.validate(),
            Self::Flyby {
                periapsis_km,
                window,
                ..
            } => {
                require_positive_finite_value(*periapsis_km, "flyby periapsis_km")?;
                window.validate()
            }
            Self::OrbitInsertion {
                target_orbit,
                window,
                ..
            } => {
                validate_bound_orbit(target_orbit, "orbit insertion")?;
                window.validate()
            }
            Self::Escape { energy, direction } => {
                energy.to_c3()?;
                if let Some(direction) = direction {
                    direction.to_unit_vector()?;
                }
                Ok(())
            }
            Self::Capture { target_orbit, .. } => validate_bound_orbit(target_orbit, "capture"),
            Self::WaitFor { condition } => condition.validate(),
            Self::Sequence { objectives } => {
                ObjectiveTreeBudget::validate_sequence_width(objectives.len())
            }
            Self::MultiBodyTour { legs } => {
                ObjectiveTreeBudget::validate_tour_width(legs.len())?;
                legs.iter().try_for_each(TourLeg::validate)
            }
        }
    }

    pub(crate) fn referenced_body_ids(&self) -> LeibnizResult<Vec<BodyRegistryKey>> {
        let budget = ObjectiveTreeBudget::for_objective(self)?;
        let mut body_ids = Vec::new();
        body_ids.reserve(budget.leaf_work_count());
        let mut pending = vec![self];
        while let Some(objective) = pending.pop() {
            match objective {
                Self::MatchElement { body, .. }
                | Self::MatchPlane { body, .. }
                | Self::CoplanarTransfer { body, .. }
                | Self::Rendezvous { body, .. }
                | Self::Flyby { body, .. }
                | Self::OrbitInsertion { body, .. }
                | Self::Capture { body, .. } => body_ids.push(body.clone()),
                Self::WaitFor { condition } => {
                    condition.collect_referenced_body_ids(&mut body_ids)?
                }
                Self::Sequence { objectives } => pending.extend(objectives.iter().rev()),
                Self::MultiBodyTour { legs } => {
                    body_ids.extend(legs.iter().map(|leg| leg.body.clone()));
                }
                Self::SetApoapsis { .. }
                | Self::SetPeriapsis { .. }
                | Self::SetSemiMajorAxis { .. }
                | Self::SetEccentricity { .. }
                | Self::SetInclination { .. }
                | Self::SetRaan { .. }
                | Self::SetArgPeriapsis { .. }
                | Self::SetPeriod { .. }
                | Self::Circularize { .. }
                | Self::TargetOrbit { .. }
                | Self::HohmannTransfer { .. }
                | Self::BiEllipticTransfer { .. }
                | Self::PhasingManeuver { .. }
                | Self::GeneralTransfer { .. }
                | Self::Escape { .. } => {}
            }
        }
        Ok(body_ids)
    }
}

fn require_finite_value(value: f64, label: &str) -> LeibnizResult<()> {
    if !value.is_finite() {
        return Err(LeibnizError::validation(format!("{label} must be finite")));
    }
    Ok(())
}

fn require_positive_finite_value(value: f64, label: &str) -> LeibnizResult<()> {
    if !value.is_finite() || value <= 0.0 {
        return Err(LeibnizError::validation(format!(
            "{label} must be finite and positive"
        )));
    }
    Ok(())
}

fn validate_epoch_ref(epoch_ref: &EpochRef) -> LeibnizResult<()> {
    match epoch_ref {
        EpochRef::Fixed(epoch) => require_finite_value(*epoch, "fixed reference epoch"),
        EpochRef::AtManeuver => Ok(()),
    }
}

fn validate_objective_event(event: &EventCondition) -> LeibnizResult<()> {
    match event {
        EventCondition::TrueAnomaly { angle_deg } => {
            require_finite_value(*angle_deg, "event true anomaly")
        }
        EventCondition::Radius { radius_km, .. } => {
            require_positive_finite_value(*radius_km, "event radius")
        }
        EventCondition::PlaneCrossing { normal } => {
            if normal.iter().any(|component| !component.is_finite())
                || normal
                    .iter()
                    .map(|component| component * component)
                    .sum::<f64>()
                    <= 0.0
            {
                return Err(LeibnizError::validation(
                    "event plane normal must be finite and non-zero",
                ));
            }
            Ok(())
        }
        EventCondition::Periapsis
        | EventCondition::Apoapsis
        | EventCondition::AscendingNode
        | EventCondition::DescendingNode
        | EventCondition::ClosestApproach { .. }
        | EventCondition::SoiEntry { .. }
        | EventCondition::SoiExit { .. }
        | EventCondition::EclipseEntry { .. }
        | EventCondition::EclipseExit { .. } => Ok(()),
        EventCondition::InOrbitalFrame { condition, .. } => {
            if !condition.is_unframed_orbital() {
                return Err(LeibnizError::validation(
                    "an explicit orbital event frame must wrap exactly one unframed apsis, node, plane-crossing, true-anomaly, or radius condition",
                ));
            }
            validate_objective_event(condition)
        }
    }
}

fn validate_target_list(targets: &[ElementTarget], label: &str) -> LeibnizResult<()> {
    ObjectiveTreeBudget::validate_element_target_count(targets.len())?;
    for (index, target) in targets.iter().enumerate() {
        if targets[..index]
            .iter()
            .any(|existing| existing.element == target.element)
        {
            return Err(LeibnizError::validation(format!(
                "{label} contains duplicate target for {:?}",
                target.element
            )));
        }
    }
    targets.iter().try_for_each(ElementTarget::validate)
}

fn validate_bound_orbit(targets: &[ElementTarget], label: &str) -> LeibnizResult<()> {
    validate_target_list(targets, label)?;
    for target in targets {
        if target.element == OrbitalElement::Eccentricity && target.value >= 1.0 {
            return Err(LeibnizError::validation(format!(
                "{label} eccentricity must be less than 1 for a bound orbit"
            )));
        }
    }
    Ok(())
}

// ---------------------------------------------------------------------------
// Planning context and constraints
// ---------------------------------------------------------------------------

/// Dynamics mode the simulation is running in.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum DynamicsMode {
    TwoBody { mu: f64 },
    Cr3bp { mu_star: f64 },
    NBody,
}

pub(crate) struct PreparedPlanningBody<'a> {
    provider: &'a Arc<crate::dynamics::dynamics::perturbations::ephemeris::EphemerisProvider>,
    body: &'a CelestialBody,
    time_origin_epoch: f64,
}

/// A dynamics model and its resolved environment prepared in one coordinate
/// system.
///
/// The fields are deliberately private. In particular, N-body central-body
/// identity is validated once at construction and can only change through
/// [`Self::centered_on`], which rebuilds the model and environment together.
#[derive(Clone)]
struct PreparedPlanningDynamics {
    mode: DynamicsMode,
    mu: f64,
    model_spec: Arc<ModelSpec>,
    time_origin_epoch: f64,
    environment: Arc<dyn EnvironmentQuery>,
    reference_frame: Option<Frame>,
}

impl PreparedPlanningDynamics {
    fn new(
        model_spec: ModelSpec,
        time_origin_epoch: f64,
        environment: Arc<dyn EnvironmentQuery>,
    ) -> LeibnizResult<Self> {
        if !time_origin_epoch.is_finite() {
            return Err(LeibnizError::validation(
                "prepared planning time origin must be finite",
            ));
        }

        let (mode, mu, reference_frame) = match &model_spec {
            ModelSpec::TwoBody { mu } => {
                let environment_mu = match environment.dynamics() {
                    crate::dynamics::dynamics::providers::ResolvedDynamicsData::TwoBody { mu } => {
                        mu.raw()
                    }
                    _ => {
                        return Err(LeibnizError::validation(
                            "two-body planning model requires a two-body prepared environment",
                        ));
                    }
                };
                if environment_mu != mu.raw() {
                    return Err(LeibnizError::validation(
                        "two-body planning model and prepared environment disagree on mu",
                    ));
                }
                (DynamicsMode::TwoBody { mu: mu.raw() }, mu.raw(), None)
            }
            ModelSpec::Cr3bp { mu, .. } => {
                let environment_mu = match environment.dynamics() {
                    crate::dynamics::dynamics::providers::ResolvedDynamicsData::Cr3bp {
                        mass_ratio,
                        ..
                    } => mass_ratio.raw(),
                    _ => {
                        return Err(LeibnizError::validation(
                            "CR3BP planning model requires a CR3BP prepared environment",
                        ));
                    }
                };
                if environment_mu != mu.raw() {
                    return Err(LeibnizError::validation(
                        "CR3BP planning model and prepared environment disagree on mass ratio",
                    ));
                }
                (DynamicsMode::Cr3bp { mu_star: mu.raw() }, mu.raw(), None)
            }
            ModelSpec::NBody {
                central_mu,
                mus,
                positions,
                velocities,
                sample_times,
            } => {
                let ephemeris = environment.nbody_ephemeris().ok_or_else(|| {
                    LeibnizError::validation(
                        "n-body planning model requires a prepared n-body environment",
                    )
                })?;
                ephemeris.validate_reference_frame()?;
                let central_body = ephemeris.central_body_id()?;
                if environment.central_body_id() != Some(central_body) {
                    return Err(LeibnizError::validation(format!(
                        "n-body planning environment central body does not match ephemeris frame origin '{central_body}'"
                    )));
                }
                if *central_mu != ephemeris.central_mu
                    || mus.as_slice() != ephemeris.third_body_mus.as_slice()
                    || positions.as_ref() != ephemeris.third_body_positions_flat.as_ref()
                    || velocities.as_ref() != ephemeris.third_body_velocities_flat.as_ref()
                    || sample_times.as_ref() != ephemeris.sample_times_rel.as_ref()
                {
                    return Err(LeibnizError::validation(
                        "n-body planning model does not match its prepared ephemeris",
                    ));
                }
                (
                    DynamicsMode::NBody,
                    ephemeris.central_mu,
                    Some(ephemeris.reference_frame.clone()),
                )
            }
            ModelSpec::Cr3bpVariational { .. } => {
                return Err(LeibnizError::validation(
                    "objective planning does not support CR3BP variational dynamics",
                ));
            }
            ModelSpec::Hamiltonian { .. } => {
                return Err(LeibnizError::validation(
                    "objective planning does not support hamiltonian dynamics",
                ));
            }
        };

        Ok(Self {
            mode,
            mu,
            model_spec: Arc::new(model_spec),
            time_origin_epoch,
            environment,
            reference_frame,
        })
    }

    fn centered_on(&self, body: &PreparedPlanningBody<'_>) -> LeibnizResult<Self> {
        let family = match self.mode {
            DynamicsMode::NBody => "n-body",
            DynamicsMode::TwoBody { .. } => "two-body",
            DynamicsMode::Cr3bp { .. } => {
                return Err(LeibnizError::validation(
                    "target-body capture cannot recenter CR3BP planning dynamics",
                ));
            }
        };
        let centered_environment = self.environment.centered_on(&body.body.key)?;
        let centered_model = centered_environment.dynamics().to_model_spec()?;
        let centered = Self::new(centered_model, self.time_origin_epoch, centered_environment)?;
        if centered.mu != body.mu() {
            return Err(LeibnizError::validation(format!(
                "centered {family} model mu does not match resolved body '{}'",
                body.body.key
            )));
        }
        Ok(centered)
    }
}

impl PreparedPlanningBody<'_> {
    pub(crate) fn mu(&self) -> f64 {
        self.body.mu_km3_s2
    }

    pub(crate) fn radius_km(&self) -> f64 {
        self.body.radius_km
    }

    pub(crate) fn state_at(&self, epoch_et: f64) -> LeibnizResult<[f64; 6]> {
        self.provider
            .try_state_at(epoch_et - self.time_origin_epoch)
    }
}

/// Everything the planner needs to formulate an optimization problem.
///
/// Cloning is cheap: every field is either `Copy` or reference-counted, so
/// step threading and optimizer closures may clone the context freely without
/// deep-copying model tables or resolved environment data.
#[derive(Clone)]
pub(crate) struct PreparedPlanningContext {
    /// Current spacecraft state [x, y, z, vx, vy, vz] (km, km/s).
    pub state: [f64; 6],
    /// Current epoch (ET seconds).
    pub epoch: f64,
    /// Integrator configuration for trajectory propagation.
    pub integrator: IntegratorConfig,
    /// Planning window prepared for time-varying body access.
    pub planning_window: TimeWindow,
    dynamics: PreparedPlanningDynamics,
    body_transfer_ephemerides: Arc<[PreparedBodyEphemeris]>,
}

impl fmt::Debug for PreparedPlanningContext {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter
            .debug_struct("PreparedPlanningContext")
            .field("state", &self.state)
            .field("epoch", &self.epoch)
            .field("mu", &self.dynamics.mu)
            .field("dynamics_mode", &self.dynamics.mode)
            .field("integrator", &self.integrator)
            .field("planning_window", &self.planning_window)
            .field(
                "body_transfer_ephemeris_count",
                &self.body_transfer_ephemerides.len(),
            )
            .field("model_spec", &self.dynamics.model_spec)
            .field("time_origin_epoch", &self.dynamics.time_origin_epoch)
            .finish_non_exhaustive()
    }
}

impl PreparedPlanningContext {
    pub(crate) fn new(
        state: [f64; 6],
        epoch: f64,
        integrator: IntegratorConfig,
        planning_window: TimeWindow,
        model_spec: ModelSpec,
        time_origin_epoch: f64,
        environment: Arc<dyn EnvironmentQuery>,
    ) -> LeibnizResult<Self> {
        if state.iter().any(|value| !value.is_finite()) || !epoch.is_finite() {
            return Err(LeibnizError::validation(
                "prepared planning state and epoch must be finite",
            ));
        }
        Ok(Self {
            state,
            epoch,
            integrator,
            planning_window,
            dynamics: PreparedPlanningDynamics::new(model_spec, time_origin_epoch, environment)?,
            body_transfer_ephemerides: Arc::from([]),
        })
    }

    pub(crate) fn with_body_transfer_ephemerides(
        mut self,
        ephemerides: Vec<PreparedBodyEphemeris>,
    ) -> Self {
        self.body_transfer_ephemerides = Arc::from(ephemerides);
        self
    }

    pub(crate) fn body_transfer_ephemeris(
        &self,
        body: &BodyRegistryKey,
        earliest_epoch: f64,
        latest_epoch: f64,
    ) -> LeibnizResult<&PreparedBodyEphemeris> {
        let central_body = self.dynamics.environment.central_body_id().ok_or_else(|| {
            LeibnizError::validation("planning transfer requires a prepared central-body identity")
        })?;
        self.body_transfer_ephemerides
            .iter()
            .find(|ephemeris| {
                ephemeris.matches(body, central_body, earliest_epoch, latest_epoch)
            })
            .ok_or_else(|| {
                LeibnizError::validation(format!(
                    "planning transfer to '{body}' has no exact ephemeris covering [{earliest_epoch}, {latest_epoch}] relative to '{central_body}'"
                ))
            })
    }

    pub(crate) fn mu(&self) -> f64 {
        self.dynamics.mu
    }

    pub(crate) fn dynamics_mode(&self) -> DynamicsMode {
        self.dynamics.mode
    }

    pub(crate) fn model_spec(&self) -> &ModelSpec {
        self.dynamics.model_spec.as_ref()
    }

    pub(crate) fn environment(&self) -> &dyn EnvironmentQuery {
        self.dynamics.environment.as_ref()
    }

    pub(crate) fn time_origin_epoch(&self) -> f64 {
        self.dynamics.time_origin_epoch
    }

    pub(crate) fn reference_frame(&self) -> Option<&Frame> {
        self.dynamics.reference_frame.as_ref()
    }

    pub(crate) fn shared_propagation_context(&self) -> SharedPropagationContext {
        SharedPropagationContext::from_resolved(
            self.dynamics.environment.clone(),
            self.dynamics.model_spec.as_ref().clone(),
        )
    }

    pub(crate) fn with_state_and_epoch(&self, state: [f64; 6], epoch: f64) -> Self {
        let mut context = self.clone();
        context.state = state;
        context.epoch = epoch;
        context
    }

    /// Recenter the state and all N-body dynamics provenance atomically.
    pub(crate) fn centered_on_body(&self, key: &BodyRegistryKey) -> LeibnizResult<Self> {
        let body = self.find_body(key).ok_or_else(|| {
            LeibnizError::validation(format!(
                "capture body '{key}' is missing prepared state or body metadata"
            ))
        })?;
        let body_state = body.state_at(self.epoch)?;
        let state = std::array::from_fn(|index| self.state[index] - body_state[index]);
        let dynamics = self.dynamics.centered_on(&body)?;
        Ok(Self {
            state,
            epoch: self.epoch,
            integrator: self.integrator.clone(),
            planning_window: self.planning_window,
            dynamics,
            body_transfer_ephemerides: self.body_transfer_ephemerides.clone(),
        })
    }

    /// Resolve an `AltitudeOrRadius` to an absolute radius.
    pub fn resolve_radius(
        &self,
        aor: &AltitudeOrRadius,
    ) -> crate::runtime::errors::LeibnizResult<f64> {
        match aor {
            AltitudeOrRadius::Radius(radius) => Ok(*radius),
            AltitudeOrRadius::Altitude(_) => {
                let central_body_radius = self.central_body_radius().ok_or_else(|| {
                    crate::runtime::errors::LeibnizError::validation(
                        "prepared planning context is missing central-body radius metadata required by an altitude target",
                    )
                })?;
                Ok(aor.to_radius(central_body_radius))
            }
        }
    }

    pub fn central_body_radius(&self) -> Option<f64> {
        self.dynamics
            .environment
            .central_body()
            .map(|body| body.radius_km)
    }

    pub(crate) fn find_body(&self, key: &BodyRegistryKey) -> Option<PreparedPlanningBody<'_>> {
        Some(PreparedPlanningBody {
            provider: self.dynamics.environment.body_provider(key)?,
            body: self.dynamics.environment.resolved_body(key)?,
            time_origin_epoch: self.dynamics.time_origin_epoch,
        })
    }

    pub(crate) fn build_nbody_model(
        &self,
        start_epoch_et: f64,
        end_epoch_et: f64,
    ) -> crate::runtime::errors::LeibnizResult<Option<NBody>> {
        let Some(ephemeris) = self.dynamics.environment.nbody_ephemeris() else {
            return Ok(None);
        };

        let start_rel = self.relative_time(start_epoch_et);
        let end_rel = self.relative_time(end_epoch_et);
        if !start_rel.is_finite() || !end_rel.is_finite() || end_rel <= start_rel {
            return Err(crate::runtime::errors::LeibnizError::validation(
                "prepared n-body planning intervals must be finite and increasing",
            ));
        }

        let data_start = *ephemeris.sample_times_rel.first().ok_or_else(|| {
            crate::runtime::errors::LeibnizError::runtime(
                "prepared n-body environment is missing sample times",
            )
        })?;
        let data_end = *ephemeris.sample_times_rel.last().ok_or_else(|| {
            crate::runtime::errors::LeibnizError::runtime(
                "prepared n-body environment is missing sample times",
            )
        })?;
        let clamped_start = start_rel.max(data_start);
        let clamped_end = end_rel.min(data_end);
        if clamped_end <= clamped_start {
            return Err(crate::runtime::errors::LeibnizError::validation(
                "prepared n-body body access does not overlap the requested planning interval",
            ));
        }

        let mut sample_times_rel: Vec<f64> = ephemeris
            .sample_times_rel
            .iter()
            .copied()
            .filter(|time| *time > clamped_start && *time < clamped_end)
            .collect();
        sample_times_rel.insert(0, clamped_start);
        if sample_times_rel
            .last()
            .copied()
            .is_none_or(|time| (time - clamped_end).abs() > 1.0e-12)
        {
            sample_times_rel.push(clamped_end);
        }

        let mut positions =
            Vec::with_capacity(ephemeris.n_third_bodies * sample_times_rel.len() * 3);
        let mut velocities =
            Vec::with_capacity(ephemeris.n_third_bodies * sample_times_rel.len() * 3);
        for (index, body_id) in ephemeris.body_ids.iter().enumerate() {
            if ephemeris.central_body_index == Some(index) {
                continue;
            }
            let Some(provider) = self.dynamics.environment.body_provider(body_id) else {
                return Err(crate::runtime::errors::LeibnizError::runtime(format!(
                    "prepared n-body planning environment is missing body provider for '{body_id}'"
                )));
            };
            for sample_time in &sample_times_rel {
                let state = provider.try_state_at(*sample_time)?;
                positions.extend_from_slice(&state[..3]);
                velocities.extend_from_slice(&state[3..]);
            }
        }

        Ok(Some(NBody::new_in_axes(
            ephemeris.central_mu,
            &ephemeris.third_body_mus,
            Arc::<[f64]>::from(positions),
            Arc::<[f64]>::from(velocities),
            Arc::<[f64]>::from(
                sample_times_rel
                    .into_iter()
                    .map(|time| time - clamped_start)
                    .collect::<Vec<_>>(),
            ),
            ephemeris.inertial_axes()?,
        )?))
    }

    fn relative_time(&self, epoch_et: f64) -> f64 {
        epoch_et - self.dynamics.time_origin_epoch
    }
}

#[cfg(test)]
mod body_state_authority_tests {
    use std::sync::Arc;

    use super::{PreparedPlanningContext, TimeWindow};
    use crate::{
        dynamics::{
            dynamics::{NBodyEphemerisData, providers::ResolvedEnvironment},
            integrators::IntegratorConfig,
        },
        environment::{
            bodies::BodyRegistryKey,
            frames::{Frame, FrameAxes, FrameOrigin, InertialAxes},
        },
    };

    fn norm(vector: [f64; 3]) -> f64 {
        vector.iter().map(|value| value * value).sum::<f64>().sqrt()
    }

    #[test]
    fn off_grid_encounter_body_state_matches_nbody_force_center() {
        const DAY: f64 = 86_400.0;
        const TIME_ORIGIN: f64 = 2_000_000.0;
        const RADIUS: f64 = 100_000.0;
        const ANGLE: f64 = 0.6;
        const FRACTION: f64 = 0.37;

        let earth = BodyRegistryKey::from_static("earth");
        let moon = BodyRegistryKey::from_static("moon");
        let angular_rate = ANGLE / DAY;
        let endpoint_position = [RADIUS * ANGLE.cos(), RADIUS * ANGLE.sin(), 0.0];
        let endpoint_velocity = [
            -RADIUS * angular_rate * ANGLE.sin(),
            RADIUS * angular_rate * ANGLE.cos(),
            0.0,
        ];
        let target_positions = vec![
            RADIUS,
            0.0,
            0.0,
            endpoint_position[0],
            endpoint_position[1],
            endpoint_position[2],
        ];
        let target_velocities = vec![
            0.0,
            RADIUS * angular_rate,
            0.0,
            endpoint_velocity[0],
            endpoint_velocity[1],
            endpoint_velocity[2],
        ];
        let mut all_positions = vec![0.0; 6];
        all_positions.extend_from_slice(&target_positions);
        let mut all_velocities = vec![0.0; 6];
        all_velocities.extend_from_slice(&target_velocities);

        let environment = ResolvedEnvironment::from_nbody_ephemeris_for_test(NBodyEphemerisData {
            reference_frame: Frame::new(
                FrameOrigin::CentralBody(earth.clone()),
                FrameAxes::Inertial(InertialAxes::J2000),
            ),
            central_mu: 398_600.441_8,
            third_body_mus: vec![4_902.800_066],
            third_body_positions_flat: Arc::from(target_positions.clone()),
            third_body_velocities_flat: Arc::from(target_velocities),
            sample_times_rel: Arc::from([0.0, DAY]),
            n_third_bodies: 1,
            all_positions_flat: all_positions,
            all_velocities_flat: all_velocities,
            all_n_bodies: 2,
            body_ids: vec![earth.clone(), moon.clone()],
            body_radii: vec![6_378.137, 1_737.4],
            soi_radii: vec![Some(924_645.0), Some(66_100.0)],
            sun_body_index: None,
            central_body_index: Some(0),
        })
        .expect("curved N-body ephemeris should prepare");
        let model_spec = environment
            .dynamics()
            .to_model_spec()
            .expect("prepared ephemeris should lower to the canonical N-body model");
        let encounter_epoch = TIME_ORIGIN + FRACTION * DAY;
        let prepared_state = environment
            .body_provider(&moon)
            .expect("target provider should be prepared")
            .try_state_at(FRACTION * DAY)
            .expect("off-grid target state should be covered");
        let mut spacecraft_state = prepared_state;
        spacecraft_state[0] += 2_000.0;
        spacecraft_state[4] += 1.0;
        let context = PreparedPlanningContext::new(
            spacecraft_state,
            encounter_epoch,
            IntegratorConfig::default(),
            TimeWindow::new(TIME_ORIGIN, TIME_ORIGIN + DAY).expect("valid planning window"),
            model_spec,
            TIME_ORIGIN,
            Arc::new(environment),
        )
        .expect("planning context should preserve the prepared N-body authority");

        let encounter_state = context
            .find_body(&moon)
            .expect("target body should remain prepared")
            .state_at(encounter_epoch)
            .expect("target state should cover the encounter epoch");
        let nbody = context
            .build_nbody_model(TIME_ORIGIN, TIME_ORIGIN + DAY)
            .expect("N-body model should rebuild from prepared states")
            .expect("N-body dynamics should produce a force model");
        let force_center_state = nbody
            .third_body_state_at(0, FRACTION * DAY)
            .expect("force-center state should cover the encounter epoch");

        assert_eq!(encounter_state, force_center_state);

        let old_linear_position: [f64; 3] = std::array::from_fn(|axis| {
            target_positions[axis]
                + FRACTION * (target_positions[3 + axis] - target_positions[axis])
        });
        let authority_shift: [f64; 3] =
            std::array::from_fn(|axis| encounter_state[axis] - old_linear_position[axis]);
        assert!(
            norm(authority_shift) > 1_000.0,
            "daily linear interpolation should expose a material off-grid origin error"
        );

        let correct_relative_position: [f64; 3] =
            std::array::from_fn(|axis| spacecraft_state[axis] - force_center_state[axis]);
        let old_relative_position: [f64; 3] =
            std::array::from_fn(|axis| spacecraft_state[axis] - old_linear_position[axis]);
        assert_eq!(correct_relative_position, [2_000.0, 0.0, 0.0]);
        assert!(
            (norm(old_relative_position) - 2_000.0).abs() > 1_000.0,
            "the former interpolated origin should produce a different periapsis radius"
        );

        let centered = context
            .centered_on_body(&moon)
            .expect("capture preparation should re-center the same body-state authority");
        assert_eq!(&centered.state[..3], [2_000.0, 0.0, 0.0]);
        assert_eq!(&centered.state[3..], [0.0, 1.0, 0.0]);
        let centered_earth_state = centered
            .find_body(&earth)
            .expect("former central body should remain prepared after re-centering")
            .state_at(encounter_epoch)
            .expect("re-centered provider should cover the encounter epoch");
        let centered_nbody = centered
            .build_nbody_model(TIME_ORIGIN, TIME_ORIGIN + DAY)
            .expect("re-centered N-body model should rebuild from prepared states")
            .expect("re-centered dynamics should retain its N-body force model");
        assert_eq!(
            centered_earth_state,
            centered_nbody
                .third_body_state_at(0, FRACTION * DAY)
                .expect("re-centered force center should cover the encounter epoch")
        );
    }
}

#[cfg(test)]
mod architecture_tests {
    use super::{
        ArrivalType, C3OrVinf, DepartureDirection, ElementRepr, ElementTarget, EncounterGeometry,
        EncounterTarget, MAX_OBJECTIVE_ELEMENT_TARGETS, MAX_OBJECTIVE_SOLVER_WORK,
        MAX_OBJECTIVE_TREE_DEPTH, MAX_OBJECTIVE_TREE_ELEMENT_TARGETS, MAX_OBJECTIVE_TREE_NODES,
        ManeuverObjective, ObjectiveConstraints, ObjectiveTreeBudget, OrbitalElement,
        SolverStrategy, TimeWindow, TourLeg, WaitCondition,
    };
    use crate::dynamics::maneuvers::types::EventCondition;

    #[test]
    fn hyperbolic_handoff_uses_the_inbound_periapsis_velocity_branch() {
        let v_inf_mag: f64 = 5.0;
        let periapsis_km: f64 = 7_000.0;
        let body_mu: f64 = 398_600.4418;
        let eccentricity = 1.0 + periapsis_km * v_inf_mag * v_inf_mag / body_mu;
        let sin_nu_inf = (1.0 - 1.0 / (eccentricity * eccentricity)).sqrt();
        let expected_inbound_v_inf = [v_inf_mag / eccentricity, v_inf_mag * sin_nu_inf, 0.0];
        let periapsis_speed = (v_inf_mag * v_inf_mag + 2.0 * body_mu / periapsis_km).sqrt();
        let handoff = [periapsis_km, 0.0, 0.0, 0.0, periapsis_speed, 0.0];

        let target = EncounterTarget::from_hyperbolic_handoff(
            crate::environment::bodies::BodyRegistryKey::from_static("earth"),
            0.0,
            [0.0; 6],
            handoff,
            body_mu,
            6_378.0,
        )
        .expect("physical Earth encounter should construct");
        let EncounterGeometry::Hyperbolic { inbound_v_inf, .. } = target.geometry() else {
            panic!("physical periapsis handoff should remain hyperbolic");
        };

        assert!(
            crate::math::numerics::math::norm3(crate::math::numerics::math::sub3(
                *inbound_v_inf,
                expected_inbound_v_inf,
            )) < 1.0e-8
        );
    }

    #[test]
    fn prepared_planning_context_binds_erased_environment_model_and_center_identity() {
        let source = include_str!("types.rs");
        let production_surface = source.split("#[cfg(test)]").next().unwrap_or(source);

        assert!(
            production_surface.contains("environment: Arc<dyn EnvironmentQuery>"),
            "prepared planning context should store Arc<dyn EnvironmentQuery>",
        );
        assert!(
            production_surface.contains("model_spec: Arc<ModelSpec>"),
            "prepared planning context should cache shared canonical model identity"
        );
        assert!(
            production_surface.contains("struct PreparedPlanningDynamics"),
            "prepared planning dynamics should be an invariant-bearing value object"
        );
        assert!(
            production_surface.contains("dynamics: PreparedPlanningDynamics"),
            "prepared planning context should bind state to one validated dynamics identity"
        );
        assert!(
            production_surface.contains("fn centered_on_body("),
            "target-body recentering should be an atomic planning-context operation"
        );
        assert!(
            !production_surface.contains("pub mu: f64")
                && !production_surface.contains("pub dynamics_mode: DynamicsMode"),
            "mu and dynamics family must not be independently mutable context fields"
        );
        assert!(
            production_surface.contains("fn model_spec(&self) -> &ModelSpec"),
            "prepared planning context should expose cached model identity"
        );
        assert!(
            production_surface
                .contains("fn shared_propagation_context(&self) -> SharedPropagationContext"),
            "prepared planning context should expose a reusable shared propagation context"
        );
        assert!(
            !production_surface.contains("ResolvedEnvironment"),
            "prepared planning context production surface should not store ResolvedEnvironment",
        );
    }

    #[test]
    fn escape_energy_rejects_nonfinite_or_negative_c3() {
        for c3 in [-1.0, f64::NAN, f64::INFINITY] {
            let error = C3OrVinf::C3(c3)
                .to_c3()
                .expect_err("invalid C3 must not lower into an escape step");
            assert_eq!(
                error.to_string(),
                "validation: escape C3 must be finite and nonnegative"
            );
        }
    }

    #[test]
    fn escape_energy_rejects_nonfinite_or_negative_v_infinity() {
        for v_inf in [-1.0, f64::NAN, f64::INFINITY] {
            let error = C3OrVinf::VInfinity(v_inf)
                .to_c3()
                .expect_err("invalid v-infinity must not lower into an escape step");
            assert_eq!(
                error.to_string(),
                "validation: escape v-infinity must be finite and nonnegative"
            );
        }
    }

    #[test]
    fn escape_energy_accepts_zero_c3_and_v_infinity() {
        assert_eq!(
            [
                C3OrVinf::C3(0.0).to_c3().unwrap(),
                C3OrVinf::VInfinity(0.0).to_c3().unwrap(),
            ],
            [0.0, 0.0]
        );
    }

    #[test]
    fn departure_direction_rejects_absent_or_nonfinite_coordinates() {
        for direction in [
            DepartureDirection {
                declination_deg: None,
                raan_deg: None,
            },
            DepartureDirection {
                declination_deg: Some(f64::NAN),
                raan_deg: Some(0.0),
            },
        ] {
            assert!(direction.to_unit_vector().is_err());
        }
    }

    #[test]
    fn objective_domain_contract_rejects_invalid_raw_variants_before_planning() {
        let invalid = [
            ManeuverObjective::SetPeriod {
                target_seconds: -1.0,
            },
            ManeuverObjective::PhasingManeuver {
                target_phase_deg: 20.0,
                n_revs: Some(0),
            },
            ManeuverObjective::WaitFor {
                condition: WaitCondition::Duration(0.0),
            },
            ManeuverObjective::WaitFor {
                condition: WaitCondition::Event {
                    event: EventCondition::Periapsis,
                    occurrence: 0,
                },
            },
            ManeuverObjective::Rendezvous {
                body: crate::environment::bodies::BodyRegistryKey::from_static("mars"),
                window: TimeWindow {
                    earliest: 20.0,
                    latest: 10.0,
                },
            },
            ManeuverObjective::Capture {
                body: crate::environment::bodies::BodyRegistryKey::from_static("mars"),
                target_orbit: vec![ElementTarget {
                    element: OrbitalElement::SemiMajorAxis,
                    value: -7_000.0,
                }],
            },
            ManeuverObjective::Capture {
                body: crate::environment::bodies::BodyRegistryKey::from_static("mars"),
                target_orbit: vec![ElementTarget {
                    element: OrbitalElement::Eccentricity,
                    value: 1.0,
                }],
            },
        ];

        for objective in invalid {
            assert!(objective.validate().is_err(), "accepted {objective:?}");
        }
    }

    #[test]
    fn objective_tree_budget_rejects_excess_depth_before_recursive_validation() {
        let mut objective = ManeuverObjective::SetPeriod {
            target_seconds: 1.0,
        };
        for _ in 0..MAX_OBJECTIVE_TREE_DEPTH {
            objective = ManeuverObjective::Sequence {
                objectives: vec![objective],
            };
        }

        let error = objective
            .validate()
            .expect_err("tree deeper than the shared objective budget must fail");
        assert!(error.to_string().contains("objective tree depth"));
    }

    #[test]
    fn objective_tree_budget_rejects_excess_width_before_child_work() {
        let error = ObjectiveTreeBudget::validate_sequence_width(MAX_OBJECTIVE_TREE_NODES + 1)
            .expect_err("wide sequence must fail before child allocation or traversal");
        assert!(error.to_string().contains("objective sequence size"));
    }

    #[test]
    fn objective_tree_budget_rejects_oversized_element_payloads() {
        let targets = vec![
            ElementTarget {
                element: OrbitalElement::Eccentricity,
                value: 0.1,
            };
            MAX_OBJECTIVE_ELEMENT_TARGETS + 1
        ];
        let objective = ManeuverObjective::TargetOrbit {
            targets,
            repr: ElementRepr::Keplerian,
        };

        let error = ObjectiveTreeBudget::for_objective(&objective)
            .expect_err("oversized target payload must fail during tree preflight");
        assert!(error.to_string().contains("element-target count"));
    }

    #[test]
    fn objective_tree_budget_counts_tour_insertion_payloads() {
        let leg = TourLeg {
            body: crate::environment::bodies::BodyRegistryKey::from_static("mars"),
            arrival: ArrivalType::OrbitInsertion {
                orbit: vec![
                    ElementTarget {
                        element: OrbitalElement::Eccentricity,
                        value: 0.1,
                    };
                    MAX_OBJECTIVE_ELEMENT_TARGETS + 1
                ],
            },
            window: TimeWindow {
                earliest: 0.0,
                latest: 1.0,
            },
        };
        let objective = ManeuverObjective::MultiBodyTour { legs: vec![leg] };

        let error = ObjectiveTreeBudget::for_objective(&objective)
            .expect_err("oversized tour insertion payload must fail during tree preflight");
        assert!(error.to_string().contains("element-target count"));
    }

    #[test]
    fn objective_tree_budget_rejects_duplicate_element_targets() {
        let objective = ManeuverObjective::TargetOrbit {
            targets: vec![
                ElementTarget {
                    element: OrbitalElement::Eccentricity,
                    value: 0.1,
                },
                ElementTarget {
                    element: OrbitalElement::Eccentricity,
                    value: 0.2,
                },
            ],
            repr: ElementRepr::Keplerian,
        };

        let error = objective
            .validate()
            .expect_err("duplicate element targets are ambiguous and must fail");
        assert!(error.to_string().contains("contains duplicate target"));
    }

    #[test]
    fn objective_tree_budget_rejects_aggregate_solver_work() {
        let leaf_work = ObjectiveTreeBudget::element_solver_work(1, 1, SolverStrategy::Auto)
            .expect("one bounded leaf should have a work estimate")
            .1;
        let leaf_count = MAX_OBJECTIVE_SOLVER_WORK / leaf_work + 1;
        let objective = ManeuverObjective::Sequence {
            objectives: (0..leaf_count)
                .map(|_| ManeuverObjective::SetEccentricity { target: 0.1 })
                .collect(),
        };

        let error =
            ObjectiveTreeBudget::for_objective_with_strategy(&objective, SolverStrategy::Auto)
                .expect_err("sequence leaves must share one aggregate solver-work budget");
        assert!(error.to_string().contains("aggregate solver work"));
    }

    #[test]
    fn objective_tree_budget_rejects_aggregate_element_payloads() {
        let error = ObjectiveTreeBudget::try_new_with_work(
            1,
            1,
            1,
            MAX_OBJECTIVE_TREE_ELEMENT_TARGETS + 1,
            0,
        )
        .expect_err("retained element targets must share one aggregate tree budget");
        assert!(error.to_string().contains("element-target count"));
    }

    #[test]
    fn objective_constraints_reject_invalid_limits_and_windows() {
        for constraints in [
            ObjectiveConstraints {
                max_burns: Some(0),
                ..ObjectiveConstraints::default()
            },
            ObjectiveConstraints {
                max_burns: Some(super::MAX_OBJECTIVE_BURNS + 1),
                ..ObjectiveConstraints::default()
            },
            ObjectiveConstraints {
                max_total_dv_km_s: Some(f64::NAN),
                ..ObjectiveConstraints::default()
            },
            ObjectiveConstraints {
                time_window: Some(TimeWindow {
                    earliest: 1.0,
                    latest: 1.0,
                }),
                ..ObjectiveConstraints::default()
            },
        ] {
            assert!(constraints.validate().is_err(), "accepted {constraints:?}");
        }
    }
}

/// Hint for how the optimizer should handle burn timing.
#[derive(Debug, Clone, PartialEq)]
pub enum BurnTimingHint {
    /// Optimizer picks the optimal timing.
    Free,
    /// Constrain the burn to occur at a specific event.
    AtEvent(EventCondition),
    /// Soft constraint: burn should occur near the given epoch.
    NearEpoch { epoch: f64, tolerance_s: f64 },
    /// Hard constraint: burn must occur within this window.
    WithinWindow(TimeWindow),
}

impl BurnTimingHint {
    pub fn validate(&self) -> LeibnizResult<()> {
        match self {
            Self::Free => Ok(()),
            Self::AtEvent(event) => validate_objective_event(event),
            Self::NearEpoch { epoch, tolerance_s } => {
                require_finite_value(*epoch, "burn timing epoch")?;
                require_positive_finite_value(*tolerance_s, "burn timing tolerance")
            }
            Self::WithinWindow(window) => window.validate(),
        }
    }

    fn collect_referenced_body_ids(&self, out: &mut Vec<BodyRegistryKey>) -> LeibnizResult<()> {
        if let Self::AtEvent(event) = self {
            event.collect_referenced_body_ids(out)?;
        }
        Ok(())
    }
}

/// User-specified constraints on the objective solution.
pub const MAX_OBJECTIVE_BURNS: u32 = 32;

#[derive(Debug, Clone, PartialEq)]
pub struct ObjectiveConstraints {
    /// Maximum command count in the complete returned plan, including any
    /// supplied prior maneuver commands.
    pub max_burns: Option<u32>,
    /// Maximum impulsive delta-v in the complete returned plan, including any
    /// supplied prior maneuver commands.
    pub max_total_dv_km_s: Option<f64>,
    /// Allowed final-step and burn epochs for the objective-generated suffix.
    /// Supplied prior commands are replayed before objective design.
    pub time_window: Option<TimeWindow>,
    /// Timing requirement for burns generated by the objective solver.
    /// Supplied prior commands retain their caller-selected triggers.
    pub burn_timing: BurnTimingHint,
    /// Run primer-vector refinement on the objective-generated suffix to check
    /// and improve fuel optimality. Only applied when that suffix has ≥2 burns;
    /// supplied prior commands remain fixed.
    pub primer_refine: bool,
}

impl Default for ObjectiveConstraints {
    fn default() -> Self {
        Self {
            max_burns: None,
            max_total_dv_km_s: None,
            time_window: None,
            burn_timing: BurnTimingHint::Free,
            primer_refine: false,
        }
    }
}

impl ObjectiveConstraints {
    pub fn validated(self) -> LeibnizResult<Self> {
        self.validate()?;
        Ok(self)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        if let Some(max_burns) = self.max_burns
            && !(1..=MAX_OBJECTIVE_BURNS).contains(&max_burns)
        {
            return Err(LeibnizError::validation(format!(
                "objective max_burns must be in 1..={MAX_OBJECTIVE_BURNS} when supplied, got {max_burns}"
            )));
        }
        if let Some(max_delta_v) = self.max_total_dv_km_s {
            if !max_delta_v.is_finite() || max_delta_v < 0.0 {
                return Err(LeibnizError::validation(
                    "objective max_total_dv_km_s must be finite and nonnegative",
                ));
            }
        }
        if let Some(window) = &self.time_window {
            window.validate()?;
        }
        self.burn_timing.validate()
    }

    pub(crate) fn referenced_body_ids(&self) -> LeibnizResult<Vec<BodyRegistryKey>> {
        let mut body_ids = Vec::new();
        self.burn_timing
            .collect_referenced_body_ids(&mut body_ids)?;
        Ok(body_ids)
    }
}

/// Solver strategy selection.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SolverStrategy {
    /// System picks the best approach for the objective + dynamics mode.
    #[default]
    Auto,
    /// Force analytical solution only (error if unavailable).
    Analytical,
    /// Local NLP (SQP).
    Local,
    /// Global search (DE) → local refinement (SQP).
    Global,
    /// Basin hopping (MBH) → local refinement (SQP).
    Hybrid,
}

// ---------------------------------------------------------------------------
// Output types
// ---------------------------------------------------------------------------

/// Diagnostics about the solver run.
#[derive(Debug, Clone)]
pub struct SolverDiagnostics {
    pub iterations: usize,
    pub f_evals: usize,
    pub termination: TerminationReason,
    pub constraint_violation: f64,
}

/// Structured output from transfer solvers — departure/arrival characterization.
///
/// Populated by escape, Lambert, and capture solvers. Other solvers leave it `None`.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct TransferMetadata {
    /// Departure v-infinity vector (km/s), body-relative.
    pub v_inf_departure: Option<[f64; 3]>,
    /// Arrival v-infinity vector (km/s), body-relative.
    pub v_inf_arrival: Option<[f64; 3]>,
    /// Departure C3 (km²/s²).
    pub c3_departure: Option<f64>,
    /// Arrival v-infinity magnitude (km/s).
    pub v_inf_arrival_mag: Option<f64>,
    /// Declination of launch asymptote (radians).
    pub dla: Option<f64>,
    /// Right ascension of launch asymptote (radians).
    pub rla: Option<f64>,
    /// Departure hyperbola eccentricity.
    pub e_departure: Option<f64>,
    /// Arrival B-plane coordinates.
    pub b_plane: Option<BPlaneInfo>,
    /// Typed marker that the owning [`StepResult`]'s final epoch and state are
    /// the executable ballistic encounter handoff.
    ///
    /// B-plane geometry alone is not sufficient: capture steps also report the
    /// incoming B-plane, but their final state is post-insertion rather than an
    /// encounter handoff.
    pub ballistic_handoff_authority: Option<BallisticHandoffAuthority>,
    /// Search method and proof limits for candidates produced by bounded discovery.
    ///
    /// `None` means this transfer was not produced by a candidate-search method.
    pub search_assessment: Option<TransferSearchAssessment>,
    /// Requested body-relative capture orbit that must still hold after every
    /// canonical replay. This is solver provenance, not a claim based on the
    /// pre-replay analytical state.
    pub capture_target: Option<CaptureTargetProvenance>,
}

/// Authority carried only by the transfer step that ends at a ballistic
/// encounter handoff.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BallisticHandoffAuthority {
    /// The owning [`StepResult::final_epoch`] and [`StepResult::final_state`]
    /// are the canonical executable handoff that downstream capture consumes.
    StepFinalState,
}

impl BallisticHandoffAuthority {
    /// Stable machine-readable authority tag.
    pub const fn method(self) -> &'static str {
        match self {
            Self::StepFinalState => "step_final_state",
        }
    }
}

/// Replay-validation authority carried by a capture result.
#[derive(Debug, Clone, PartialEq)]
pub struct CaptureTargetProvenance {
    pub body: BodyRegistryKey,
    pub target_elements: Vec<ElementTarget>,
}

/// Machine-readable limits on the search that produced a transfer candidate.
///
/// The variant encodes the proof contract instead of storing independently
/// mutable booleans that could contradict the method.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TransferSearchAssessment {
    /// Deterministic, work-bounded ballistic sphere sampling plus local root
    /// refinement. It returns replayable candidates, but proves neither a
    /// global optimum nor physical infeasibility when no candidate is found.
    BoundedDeterministicBallistic,
}

impl TransferSearchAssessment {
    /// Stable machine-readable method tag.
    pub const fn method(self) -> &'static str {
        match self {
            Self::BoundedDeterministicBallistic => "bounded_deterministic_ballistic",
        }
    }

    /// Whether the method proves that its returned candidate is globally optimal.
    pub const fn global_optimality_proven(self) -> bool {
        match self {
            Self::BoundedDeterministicBallistic => false,
        }
    }

    /// Whether an empty result from the method proves physical infeasibility.
    pub const fn physical_infeasibility_proven(self) -> bool {
        match self {
            Self::BoundedDeterministicBallistic => false,
        }
    }
}

/// B-plane coordinates for transfer metadata output.
///
/// Separate from `flyby::BPlane` to avoid coupling transfer output types
/// to the internal flyby geometry module. Fields are identical by design.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BPlaneInfo {
    /// B dot T component (km).
    pub b_t: f64,
    /// B dot R component (km).
    pub b_r: f64,
    /// Impact parameter magnitude (km).
    pub b_mag: f64,
    /// B-plane angle (radians), atan2(b_r, b_t).
    pub theta: f64,
}

/// Result of completing a single recipe step.
#[derive(Debug, Clone)]
pub struct StepResult {
    pub label: String,
    pub plan: ManeuverPlan,
    pub delta_v: f64,
    pub final_state: [f64; 6],
    pub final_epoch: f64,
    /// Transfer characterization data (C3, DLA, RLA, v_inf, B-plane).
    /// Populated by escape, Lambert, and capture solvers; `None` otherwise.
    pub metadata: Option<TransferMetadata>,
}

impl StepResult {
    pub(crate) fn from_plan(
        label: impl Into<String>,
        plan: ManeuverPlan,
        final_state: [f64; 6],
        final_epoch: f64,
        metadata: Option<TransferMetadata>,
    ) -> Self {
        let delta_v = plan.impulsive_delta_v_sum_km_s();
        Self {
            label: label.into(),
            plan,
            delta_v,
            final_state,
            final_epoch,
            metadata,
        }
    }

    pub(crate) fn from_impulsive_burns(
        label: impl Into<String>,
        burns: impl IntoIterator<Item = ImpulsiveBurnSpec>,
        final_state: [f64; 6],
        final_epoch: f64,
        metadata: Option<TransferMetadata>,
    ) -> LeibnizResult<Self> {
        let plan = ManeuverPlan::new(burns.into_iter().map(ManeuverCommand::Impulsive).collect())?
            .into_inner();
        Ok(Self::from_plan(
            label,
            plan,
            final_state,
            final_epoch,
            metadata,
        ))
    }

    pub fn command_count(&self) -> usize {
        self.plan.len()
    }
}

/// Structured report for objective planning.
#[derive(Debug, Clone)]
pub struct PlanningReport {
    pub converged: bool,
    pub recipe_used: String,
    /// Executable steps in plan order. When a planning request supplies a
    /// prior maneuver plan, its commands appear as the first step.
    pub steps_completed: Vec<StepResult>,
    pub diagnostics: Option<SolverDiagnostics>,
    /// Whether the objective-generated portion was primer-refined. Supplied
    /// prior commands, if any, remain fixed.
    pub primer_refined: bool,
    pub element_targets: Option<Vec<ElementTarget>>,
    pub capture_body: Option<BodyRegistryKey>,
}

/// Complete result of objective planning.
#[derive(Debug, Clone)]
pub struct PlanningResult {
    /// Canonical executable maneuver plan from the request's initial state.
    /// Supplied prior commands precede any objective-generated commands.
    pub plan: ManeuverPlan,
    /// Planning metadata and provenance.
    pub report: PlanningReport,
}
