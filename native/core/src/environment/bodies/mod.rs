//! Celestial body abstractions and registry.
//!
//! Provides [`CelestialBody`] (physical parameters + SPICE state queries) and
//! [`BodyRegistry`] (collection of bodies with batch query support).  The
//! static catalog in [`catalog`] populates the default solar system.
//!
//! Design follows the Orekit `CelestialBody` + `CelestialBodyFactory` pattern:
//! a body carries both physical data and ephemeris query capability, with SPICE
//! passed as a `&dyn SpiceBackend` parameter (ANISE pattern) rather than owned.

pub mod catalog;
pub mod ephemeris_source;

use std::{
    collections::{HashMap, HashSet},
    fmt,
    str::FromStr,
    sync::{Arc, OnceLock},
};

pub use ephemeris_source::{EphemerisSource, KeplerianElementsSource, TleSource};

use crate::{
    dynamics::transfers::kepler::MeanOrbitalElements,
    environment::frames::spin_angle_from_pxform,
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
    },
};

// ---------------------------------------------------------------------------
// Identity and physical data types
// ---------------------------------------------------------------------------

/// Canonical identity of a celestial body inside Leibniz.
///
/// Keys are trimmed, case-folded to ASCII lowercase, and runs of whitespace
/// are collapsed to a single underscore. Construction rejects empty names and
/// non-whitespace control characters, so invalid identity cannot enter domain
/// objects that store this type.
#[derive(Debug, Clone, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct BodyRegistryKey(String);

impl BodyRegistryKey {
    /// Construct a canonical body registry key.
    ///
    /// # Errors
    ///
    /// Returns a validation error when `value` is empty after canonicalization
    /// or contains a non-whitespace control character.
    pub fn new(value: impl AsRef<str>) -> LeibnizResult<Self> {
        let value = value.as_ref();
        if value
            .chars()
            .any(|character| character.is_control() && !character.is_whitespace())
        {
            return Err(LeibnizError::validation(
                "body registry key must not contain control characters",
            ));
        }
        let canonical = value
            .split_whitespace()
            .collect::<Vec<_>>()
            .join("_")
            .to_ascii_lowercase();
        if canonical.is_empty() {
            return Err(LeibnizError::validation(
                "body registry key must be non-empty",
            ));
        }
        Ok(Self(canonical))
    }

    /// Borrow the canonical registry spelling.
    pub fn as_str(&self) -> &str {
        &self.0
    }

    /// Construct a key from a code-owned static literal.
    ///
    /// Runtime, configuration, and binding inputs must use [`Self::new`] so
    /// invalid input remains a recoverable validation error.
    #[track_caller]
    pub fn from_static(value: &'static str) -> Self {
        Self::new(value).expect("static body registry keys must be valid")
    }
}

/// Conversion accepted by typed domain constructors.
///
/// Only an existing key, a borrowed key, or a code-owned static literal can
/// cross this infallible boundary. Runtime strings must be validated with
/// [`BodyRegistryKey::new`] first.
pub trait IntoBodyRegistryKey {
    fn into_body_registry_key(self) -> BodyRegistryKey;
}

impl IntoBodyRegistryKey for BodyRegistryKey {
    fn into_body_registry_key(self) -> BodyRegistryKey {
        self
    }
}

impl IntoBodyRegistryKey for &BodyRegistryKey {
    fn into_body_registry_key(self) -> BodyRegistryKey {
        self.clone()
    }
}

impl IntoBodyRegistryKey for &'static str {
    fn into_body_registry_key(self) -> BodyRegistryKey {
        BodyRegistryKey::from_static(self)
    }
}

impl AsRef<str> for BodyRegistryKey {
    fn as_ref(&self) -> &str {
        self.as_str()
    }
}

impl fmt::Display for BodyRegistryKey {
    fn fmt(&self, formatter: &mut fmt::Formatter<'_>) -> fmt::Result {
        formatter.write_str(self.as_str())
    }
}

impl FromStr for BodyRegistryKey {
    type Err = LeibnizError;

    fn from_str(value: &str) -> Result<Self, Self::Err> {
        Self::new(value)
    }
}

impl TryFrom<String> for BodyRegistryKey {
    type Error = LeibnizError;

    fn try_from(value: String) -> Result<Self, Self::Error> {
        Self::new(value)
    }
}

impl From<&BodyRegistryKey> for BodyRegistryKey {
    fn from(value: &BodyRegistryKey) -> Self {
        value.clone()
    }
}

impl From<&'static str> for BodyRegistryKey {
    fn from(value: &'static str) -> Self {
        Self::from_static(value)
    }
}

/// Behavior requested when a registry insertion collides with an existing key.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RegistrationPolicy {
    /// Reject key and NAIF identity collisions without mutating the registry.
    RejectExisting,
    /// Replace the body at the same key while still rejecting a NAIF ID owned
    /// by a different key.
    ReplaceExplicit,
}

/// Exponential atmosphere model parameters.
#[derive(Debug, Clone, Copy)]
pub struct AtmosphereParams {
    /// Reference density (kg/m^3) at `h0_km`.
    pub rho0: f64,
    /// Reference altitude (km).
    pub h0_km: f64,
    /// Scale height (km).
    pub scale_h_km: f64,
}

/// Physical parameters that don't change with time.
///
/// Directly equivalent to the non-ephemeris fields on Python's `LeibnizBody`.
#[derive(Debug, Clone)]
pub struct BodyPhysicalData {
    pub j2: f64,
    pub j3: f64,
    pub j4: f64,
    /// IAU/WGCCRE north-pole right ascension in J2000 equatorial axes.
    pub pole_ra_deg: f64,
    /// IAU/WGCCRE north-pole declination in J2000 equatorial axes.
    pub pole_dec_deg: f64,
    /// Signed spin rate about the catalog pole, in radians per second.
    pub rotation_rate_rad_s: f64,
    pub semi_major_axis_km: f64,
    pub orbital_parent_key: Option<BodyRegistryKey>,
    pub min_flyby_altitude_km: f64,
    pub atmosphere: Option<AtmosphereParams>,
}

/// A custom celestial body validated before registry mutation.
#[derive(Debug, Clone)]
pub struct CustomBody {
    key: BodyRegistryKey,
    display_name: String,
    naif_id: Option<i32>,
    mu_km3_s2: f64,
    radius_km: f64,
    physical: BodyPhysicalData,
    ephemeris: EphemerisSource,
}

impl CustomBody {
    /// Construct a validated custom body.
    ///
    /// SPICE-backed bodies require an explicit NAIF ID. Element-backed bodies
    /// may omit it and receive a collision-free synthetic ID at registration.
    ///
    /// # Errors
    ///
    /// Returns a validation error for invalid identity, non-finite or negative
    /// physical values, or a SPICE body without an explicit NAIF ID.
    pub fn new(
        name: impl AsRef<str>,
        naif_id: Option<i32>,
        mu_km3_s2: f64,
        radius_km: f64,
        ephemeris: EphemerisSource,
    ) -> LeibnizResult<Self> {
        let name = name.as_ref();
        let key = BodyRegistryKey::new(name)?;
        let display_name = name.trim().to_string();
        if matches!(&ephemeris, EphemerisSource::Spice) && naif_id.is_none() {
            return Err(LeibnizError::validation(
                "SPICE-backed custom bodies require an explicit NAIF ID",
            ));
        }
        validate_ephemeris_source(&ephemeris)?;
        validate_nonnegative_finite(mu_km3_s2, "custom body mu_km3_s2")?;
        validate_nonnegative_finite(radius_km, "custom body radius_km")?;
        let physical = BodyPhysicalData::default();
        validate_physical_data(&physical)?;
        Ok(Self {
            key,
            display_name,
            naif_id,
            mu_km3_s2,
            radius_km,
            physical,
            ephemeris,
        })
    }

    /// Canonical registry identity assigned to this body.
    pub fn key(&self) -> &BodyRegistryKey {
        &self.key
    }

    fn configure_physical(
        &mut self,
        configure: impl FnOnce(&mut BodyPhysicalData),
    ) -> LeibnizResult<()> {
        configure(&mut self.physical);
        validate_physical_data(&self.physical)
    }

    fn into_celestial_body(self, naif_id: i32) -> CelestialBody {
        CelestialBody {
            key: self.key,
            name: self.display_name,
            naif_id,
            mu_km3_s2: self.mu_km3_s2,
            radius_km: self.radius_km,
            physical: self.physical,
            ephemeris: self.ephemeris,
        }
    }
}

fn validate_nonnegative_finite(value: f64, field: &str) -> LeibnizResult<()> {
    if !value.is_finite() || value < 0.0 {
        return Err(LeibnizError::validation(format!(
            "{field} must be finite and nonnegative"
        )));
    }
    Ok(())
}

fn validate_ephemeris_source(source: &EphemerisSource) -> LeibnizResult<()> {
    if let EphemerisSource::Keplerian(source) = source {
        // Construction is the single invariant boundary. Reconstructing here
        // keeps low-level registry validation defensive without duplicating
        // the conic rules.
        KeplerianElementsSource::new(
            source.elements(),
            source.epoch_et_s(),
            source.center_key().clone(),
        )?;
    }
    Ok(())
}

fn ephemeris_center_key(source: &EphemerisSource) -> Option<BodyRegistryKey> {
    match source {
        EphemerisSource::Spice => None,
        EphemerisSource::Keplerian(source) => Some(source.center_key().clone()),
        EphemerisSource::Tle(_) => Some(TleSource::center_key()),
    }
}

fn validate_physical_data(physical: &BodyPhysicalData) -> LeibnizResult<()> {
    for (value, field) in [
        (physical.j2, "custom body j2"),
        (physical.j3, "custom body j3"),
        (physical.j4, "custom body j4"),
        (physical.pole_ra_deg, "custom body pole_ra_deg"),
        (physical.pole_dec_deg, "custom body pole_dec_deg"),
        (
            physical.rotation_rate_rad_s,
            "custom body rotation_rate_rad_s",
        ),
    ] {
        if !value.is_finite() {
            return Err(LeibnizError::validation(format!("{field} must be finite")));
        }
    }
    validate_nonnegative_finite(
        physical.semi_major_axis_km,
        "custom body semi_major_axis_km",
    )?;
    validate_nonnegative_finite(
        physical.min_flyby_altitude_km,
        "custom body min_flyby_altitude_km",
    )?;
    if let Some(atmosphere) = physical.atmosphere {
        validate_nonnegative_finite(atmosphere.rho0, "custom body atmosphere rho0")?;
        if !atmosphere.h0_km.is_finite() {
            return Err(LeibnizError::validation(
                "custom body atmosphere h0_km must be finite",
            ));
        }
        if !atmosphere.scale_h_km.is_finite() || atmosphere.scale_h_km <= 0.0 {
            return Err(LeibnizError::validation(
                "custom body atmosphere scale_h_km must be finite and positive",
            ));
        }
    }
    Ok(())
}

impl Default for BodyPhysicalData {
    fn default() -> Self {
        Self {
            j2: 0.0,
            j3: 0.0,
            j4: 0.0,
            pole_ra_deg: 0.0,
            pole_dec_deg: 0.0,
            rotation_rate_rad_s: 0.0,
            semi_major_axis_km: 0.0,
            orbital_parent_key: None,
            min_flyby_altitude_km: 200.0,
            atmosphere: None,
        }
    }
}

// ---------------------------------------------------------------------------
// CelestialBody
// ---------------------------------------------------------------------------

/// A celestial body: identity + physical parameters + SPICE state query capability.
///
/// Bodies are lightweight data objects.  SPICE is passed as a parameter to
/// state queries (ANISE pattern), not owned — keeps bodies `Clone`, testable,
/// and decoupled from the global SPICE singleton.
#[derive(Debug, Clone)]
pub struct CelestialBody {
    /// Catalog key (lowercase), e.g. "earth".
    pub key: BodyRegistryKey,
    /// Display name, e.g. "Earth".
    pub name: String,
    /// NAIF SPICE ID.
    pub naif_id: i32,
    /// Gravitational parameter (km^3/s^2).
    pub mu_km3_s2: f64,
    /// Mean equatorial radius (km).
    pub radius_km: f64,
    /// Additional physical parameters.
    pub physical: BodyPhysicalData,
    /// How this body's translational state is obtained (SPICE kernels by
    /// default; custom bodies may use Keplerian elements or a TLE).
    pub ephemeris: EphemerisSource,
}

impl CelestialBody {
    /// State of this body relative to `observer` at `epoch_et` in `frame`.
    ///
    /// Returns `[x, y, z, vx, vy, vz]` in km, km/s.
    pub fn state_at(
        &self,
        epoch_et: f64,
        observer: &CelestialBody,
        frame: &str,
        ctx: &Context<'_>,
    ) -> LeibnizResult<[f64; 6]> {
        Ok(self.states_at(&[epoch_et], observer, frame, ctx)?[0])
    }

    /// Batch state query — multiple epochs, single call.
    ///
    /// SPICE-backed target/observer pairs go straight to `spkezr`. When
    /// either side is element-based (Keplerian/TLE), the state is composed
    /// through the element source's anchor body: element-propagated offset
    /// (rotated into `frame`) plus the SPICE state between the anchors.
    ///
    /// Returns one `[f64; 6]` per epoch.
    pub fn states_at(
        &self,
        epochs: &[f64],
        observer: &CelestialBody,
        frame: &str,
        ctx: &Context<'_>,
    ) -> LeibnizResult<Vec<[f64; 6]>> {
        BodyStateBatchShape::new(1, epochs.len())?;
        if let Some((index, epoch)) = epochs
            .iter()
            .copied()
            .enumerate()
            .find(|(_, epoch)| !epoch.is_finite())
        {
            return Err(LeibnizError::validation(format!(
                "body-state epoch at index {index} must be finite, got {epoch}"
            )));
        }
        if self.ephemeris.is_spice() && observer.ephemeris.is_spice() {
            if self.naif_id == observer.naif_id {
                return Ok(vec![[0.0; 6]; epochs.len()]);
            }
            return ctx.spice().spkezr_batch(
                &self.naif_id.to_string(),
                epochs,
                frame,
                "NONE",
                &observer.naif_id.to_string(),
            );
        }

        let (target_anchor, target_offsets) = element_offsets_and_anchor(self, epochs, frame, ctx)?;
        let (observer_anchor, observer_offsets) =
            element_offsets_and_anchor(observer, epochs, frame, ctx)?;

        let mut states = if target_anchor == observer_anchor {
            vec![[0.0; 6]; epochs.len()]
        } else {
            ctx.spice().spkezr_batch(
                &target_anchor.to_string(),
                epochs,
                frame,
                "NONE",
                &observer_anchor.to_string(),
            )?
        };
        if let Some(offsets) = target_offsets {
            for (state, offset) in states.iter_mut().zip(&offsets) {
                for k in 0..6 {
                    state[k] += offset[k];
                }
            }
        }
        if let Some(offsets) = observer_offsets {
            for (state, offset) in states.iter_mut().zip(&offsets) {
                for k in 0..6 {
                    state[k] -= offset[k];
                }
            }
        }
        Ok(states)
    }

    /// Sphere of influence radius (Hill sphere approximation).
    ///
    /// `R_soi = a * (mu_body / (3 * mu_parent))^(1/3)`
    pub fn soi_km(&self, parent: &CelestialBody) -> LeibnizResult<f64> {
        if !self.mu_km3_s2.is_finite() || self.mu_km3_s2 < 0.0 {
            return Err(LeibnizError::validation(format!(
                "body '{}' requires a finite nonnegative gravitational parameter to define an SOI radius",
                self.key,
            )));
        }
        if !parent.mu_km3_s2.is_finite() || parent.mu_km3_s2 <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "parent body '{}' requires a finite positive gravitational parameter to define the SOI radius of '{}'",
                parent.key, self.key,
            )));
        }
        // A massless body has an exact zero-radius SOI. This is domain data,
        // not a missing-value fallback, and does not require orbital-size
        // metadata (notably TLE registrations do not store a semi-major axis).
        if self.mu_km3_s2 == 0.0 {
            return Ok(0.0);
        }
        let a = self.physical.semi_major_axis_km;
        if !a.is_finite() || a <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "body '{}' requires a finite positive semi-major axis to define an SOI radius",
                self.key,
            )));
        }
        let radius = a * (self.mu_km3_s2 / (3.0 * parent.mu_km3_s2)).cbrt();
        if !radius.is_finite() || radius <= 0.0 {
            return Err(LeibnizError::runtime(format!(
                "body '{}' SOI calculation returned invalid radius {radius}",
                self.key,
            )));
        }
        Ok(radius)
    }

    /// Minimum safe flyby periapsis (radius + min flyby altitude).
    pub fn min_flyby_radius_km(&self) -> f64 {
        self.radius_km + self.physical.min_flyby_altitude_km
    }

    /// Visual spin angle at an epoch (radians).
    ///
    /// Computes the ECLIPJ2000 → IAU body-fixed rotation via SPICE and
    /// extracts the principal spin angle.
    ///
    /// Frame-audit note: ECLIPJ2000 here is a deliberate visualization
    /// convention (the viz scene is ecliptic-based), not part of the
    /// propagation path; consumers only need the angle to be self-consistent
    /// across calls.
    pub fn spin_angle_at(&self, epoch_et: f64, ctx: &Context<'_>) -> LeibnizResult<f64> {
        if !epoch_et.is_finite() {
            return Err(LeibnizError::validation(format!(
                "body spin-angle epoch must be finite, got {epoch_et}",
            )));
        }
        let spice = ctx.spice();
        let frame = spice.validate_body_fixed_frame(self.key.as_str())?;
        let rot = spice.pxform("ECLIPJ2000", &frame, epoch_et)?;
        let angle = spin_angle_from_pxform(&rot);
        if !angle.is_finite() {
            return Err(LeibnizError::runtime(format!(
                "body '{}' spin-angle transform returned a non-finite angle at epoch {epoch_et}",
                self.key,
            )));
        }
        Ok(angle)
    }
}

/// Resolve an element-based body's anchor NAIF ID and its element-propagated
/// offsets relative to that anchor, rotated into `frame`.
///
/// SPICE-backed bodies are their own anchor with no offset.
fn element_offsets_and_anchor(
    body: &CelestialBody,
    epochs: &[f64],
    frame: &str,
    ctx: &Context<'_>,
) -> LeibnizResult<(i32, Option<Vec<[f64; 6]>>)> {
    let tle_center;
    let (center_key, native_frame): (&BodyRegistryKey, &str) = match &body.ephemeris {
        EphemerisSource::Spice => return Ok((body.naif_id, None)),
        EphemerisSource::Keplerian(src) => {
            (src.center_key(), KeplerianElementsSource::NATIVE_FRAME)
        }
        EphemerisSource::Tle(_) => {
            tle_center = TleSource::center_key();
            (&tle_center, TleSource::NATIVE_FRAME)
        }
    };

    let center = ctx.bodies().get_by_key(center_key).ok_or_else(|| {
        LeibnizError::validation(format!(
            "ephemeris center '{center_key}' of body '{}' is not in the body registry",
            body.key
        ))
    })?;
    if !center.ephemeris.is_spice() {
        return Err(LeibnizError::validation(format!(
            "ephemeris center '{center_key}' of body '{}' must be SPICE-backed \
             (chained element-based centers are not supported)",
            body.key
        )));
    }

    let mut offsets = Vec::with_capacity(epochs.len());
    match &body.ephemeris {
        EphemerisSource::Spice => unreachable!("handled above"),
        EphemerisSource::Keplerian(src) => {
            for &et in epochs {
                offsets.push(src.state_at(et, center.mu_km3_s2)?);
            }
        }
        EphemerisSource::Tle(src) => {
            for &et in epochs {
                offsets.push(src.state_at(et)?);
            }
        }
    }

    if !native_frame.eq_ignore_ascii_case(frame) {
        for (offset, &et) in offsets.iter_mut().zip(epochs) {
            // Prefer the closed-form ECLIPJ2000 ↔ J2000/ICRF reduction.
            // Analytic / NullSpice backends return identity for every sxform,
            // which would silently leave a ~23.4° obliquity error on
            // element-based bodies (Keplerian native ECLIPJ2000, TLE native
            // J2000 after TEME). Fall through to SPICE for any other pair.
            if let Some(xform) =
                crate::environment::frames::ecliptic::inertial_state_transform(native_frame, frame)
            {
                let mut rotated = [0.0; 6];
                for (i, row) in xform.iter().enumerate() {
                    rotated[i] = row.iter().zip(offset.iter()).map(|(a, b)| a * b).sum();
                }
                *offset = rotated;
            } else {
                let xform = ctx.spice().sxform(native_frame, frame, et)?;
                let mut rotated = [0.0; 6];
                for (i, row) in xform.iter().enumerate() {
                    rotated[i] = row.iter().zip(offset.iter()).map(|(a, b)| a * b).sum();
                }
                *offset = rotated;
            }
        }
    }

    Ok((center.naif_id, Some(offsets)))
}

// ---------------------------------------------------------------------------
// MultiBodyStates — result of a batch multi-body query
// ---------------------------------------------------------------------------

/// Maximum number of bodies accepted by one ephemeris batch query.
pub const MAX_BODY_STATE_BATCH_BODIES: usize = 1_000;
/// Maximum number of epochs accepted by one ephemeris batch query.
pub const MAX_BODY_STATE_BATCH_EPOCHS: usize = 250_000;
/// Maximum body-by-epoch state rows materialized by one batch query.
pub const MAX_BODY_STATE_BATCH_STATES: usize = 250_000;

/// Validated allocation shape for a multi-body ephemeris query.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BodyStateBatchShape {
    state_count: usize,
    scalar_count: usize,
}

impl BodyStateBatchShape {
    /// Validate every cardinality and checked product before allocation or
    /// ephemeris-provider work.
    pub fn new(n_bodies: usize, n_epochs: usize) -> LeibnizResult<Self> {
        if n_bodies == 0 || n_bodies > MAX_BODY_STATE_BATCH_BODIES {
            return Err(LeibnizError::validation(format!(
                "body-state batch body count must be in 1..={MAX_BODY_STATE_BATCH_BODIES}, got {n_bodies}"
            )));
        }
        if n_epochs == 0 || n_epochs > MAX_BODY_STATE_BATCH_EPOCHS {
            return Err(LeibnizError::validation(format!(
                "body-state batch epoch count must be in 1..={MAX_BODY_STATE_BATCH_EPOCHS}, got {n_epochs}"
            )));
        }
        let state_count = n_bodies.checked_mul(n_epochs).ok_or_else(|| {
            LeibnizError::validation("body-state batch cardinality arithmetic overflow")
        })?;
        if state_count > MAX_BODY_STATE_BATCH_STATES {
            return Err(LeibnizError::validation(format!(
                "body-state batch requests {state_count} states, exceeding the supported limit of {MAX_BODY_STATE_BATCH_STATES}"
            )));
        }
        let scalar_count = state_count.checked_mul(6).ok_or_else(|| {
            LeibnizError::validation("body-state batch scalar-count arithmetic overflow")
        })?;
        Ok(Self {
            state_count,
            scalar_count,
        })
    }

    /// Number of six-component state rows in the batch.
    pub const fn state_count(self) -> usize {
        self.state_count
    }

    /// Number of scalar values in the flattened core result.
    pub const fn scalar_count(self) -> usize {
        self.scalar_count
    }
}

/// Result of a multi-body batch SPICE query.
///
/// Stores states in a flat `Vec<f64>` for cache-friendly access and
/// zero-copy NumPy exposure.  Layout: `[body_0_time_0 (6 floats), body_0_time_1, ...,
/// body_1_time_0, ...]`.
#[derive(Debug, Clone)]
pub struct MultiBodyStates {
    body_names: Vec<BodyRegistryKey>,
    times: Vec<f64>,
    states_flat: Vec<f64>,
}

impl MultiBodyStates {
    /// Build a shape-checked multi-body state aggregate.
    pub fn new(
        body_names: Vec<BodyRegistryKey>,
        times: Vec<f64>,
        states_flat: Vec<f64>,
    ) -> LeibnizResult<Self> {
        let shape = BodyStateBatchShape::new(body_names.len(), times.len())?;
        if let Some((index, time)) = times
            .iter()
            .copied()
            .enumerate()
            .find(|(_, time)| !time.is_finite())
        {
            return Err(LeibnizError::validation(format!(
                "multi-body state time at index {index} must be finite, got {time}"
            )));
        }
        let mut unique_names = HashSet::with_capacity(body_names.len());
        if let Some(duplicate) = body_names
            .iter()
            .find(|name| !unique_names.insert((*name).clone()))
        {
            return Err(LeibnizError::validation(format!(
                "multi-body states contain duplicate body '{duplicate}'"
            )));
        }
        if states_flat.len() != shape.scalar_count() {
            return Err(LeibnizError::validation(format!(
                "multi-body state buffer has {} scalars, expected {} for {} bodies at {} times",
                states_flat.len(),
                shape.scalar_count(),
                body_names.len(),
                times.len()
            )));
        }
        if let Some((index, value)) = states_flat
            .iter()
            .copied()
            .enumerate()
            .find(|(_, value)| !value.is_finite())
        {
            return Err(LeibnizError::validation(format!(
                "multi-body state scalar at index {index} must be finite, got {value}"
            )));
        }
        Ok(Self {
            body_names,
            times,
            states_flat,
        })
    }

    /// Canonical body identities in query order.
    pub fn body_names(&self) -> &[BodyRegistryKey] {
        &self.body_names
    }

    /// Query epochs shared by every body row.
    pub fn times(&self) -> &[f64] {
        &self.times
    }

    /// Flat body-major state storage with six scalars per body/epoch pair.
    pub fn states_flat(&self) -> &[f64] {
        &self.states_flat
    }

    /// Number of body rows.
    pub fn n_bodies(&self) -> usize {
        self.body_names.len()
    }

    /// Number of epochs per body.
    pub fn n_times(&self) -> usize {
        self.times.len()
    }

    /// Full state slice for a single body: `&[f64]` of length `n_times * 6`.
    pub fn body_states(&self, key: impl IntoBodyRegistryKey) -> Option<&[f64]> {
        let idx = self.body_index(key)?;
        let width = self.n_times().checked_mul(6)?;
        let start = idx.checked_mul(width)?;
        let end = start.checked_add(width)?;
        self.states_flat.get(start..end)
    }

    /// Position of body at time index: `[x, y, z]`.
    pub fn body_position_at(
        &self,
        key: impl IntoBodyRegistryKey,
        time_idx: usize,
    ) -> Option<[f64; 3]> {
        if time_idx >= self.n_times() {
            return None;
        }
        let body_idx = self.body_index(key)?;
        let offset = body_idx
            .checked_mul(self.n_times())?
            .checked_add(time_idx)?
            .checked_mul(6)?;
        let state = self.states_flat.get(offset..offset + 3)?;
        Some([state[0], state[1], state[2]])
    }

    /// Full state at time index: `[x, y, z, vx, vy, vz]`.
    pub fn body_state_at(
        &self,
        key: impl IntoBodyRegistryKey,
        time_idx: usize,
    ) -> Option<[f64; 6]> {
        if time_idx >= self.n_times() {
            return None;
        }
        let body_idx = self.body_index(key)?;
        let offset = body_idx
            .checked_mul(self.n_times())?
            .checked_add(time_idx)?
            .checked_mul(6)?;
        let mut s = [0.0; 6];
        s.copy_from_slice(self.states_flat.get(offset..offset + 6)?);
        Some(s)
    }

    fn body_index(&self, key: impl IntoBodyRegistryKey) -> Option<usize> {
        let key = key.into_body_registry_key();
        self.body_names.iter().position(|name| name == &key)
    }
}

// ---------------------------------------------------------------------------
// BodyRegistry
// ---------------------------------------------------------------------------

static GLOBAL_BODY_REGISTRY: OnceLock<BodyRegistry> = OnceLock::new();

/// Base of the synthetic NAIF-style ID range handed to custom bodies that
/// are registered without an explicit ID. Chosen well clear of real NAIF
/// assignments (asteroids occupy 2_000_000 + number; permanent IDs top out
/// around 50_000_000 for spacecraft/DSN codes).
const CUSTOM_NAIF_ID_BASE: i32 = 900_000_000;

/// Access the global body registry (lazily initialized with default solar system).
pub fn global_body_registry() -> &'static BodyRegistry {
    GLOBAL_BODY_REGISTRY.get_or_init(BodyRegistry::default_solar_system)
}

/// Registry of known celestial bodies.
///
/// Populated from a static catalog via [`BodyRegistry::default_solar_system()`],
/// extensible at runtime for asteroids, comets, and custom bodies.
#[derive(Clone)]
pub struct BodyRegistry {
    bodies: HashMap<BodyRegistryKey, CelestialBody>,
}

impl BodyRegistry {
    /// Load the default solar system (planets, moons, asteroids, comets).
    pub fn default_solar_system() -> Self {
        let planets = catalog::default_bodies();
        let asteroids = catalog::default_asteroids();
        let comets = catalog::default_comets();
        let mut bodies = HashMap::with_capacity(planets.len() + asteroids.len() + comets.len());
        for body in planets.into_iter().chain(asteroids).chain(comets) {
            bodies.insert(body.key.clone(), body);
        }
        Self { bodies }
    }

    /// Create an empty registry.
    pub fn new() -> Self {
        Self {
            bodies: HashMap::new(),
        }
    }

    /// Register a body using an explicit collision policy.
    ///
    /// This lower-level entry point also validates physical values and
    /// canonicalizes the body's key. User-facing custom-body paths should
    /// construct [`CustomBody`] and call [`Self::register_custom_body`].
    ///
    /// # Errors
    ///
    /// Returns a validation error for invalid physics, a key collision under
    /// [`RegistrationPolicy::RejectExisting`], any NAIF ID collision with a
    /// body at another key, or an invalid prospective ephemeris topology.
    pub fn register(
        &mut self,
        body: CelestialBody,
        policy: RegistrationPolicy,
    ) -> LeibnizResult<BodyRegistryKey> {
        let key = body.key.clone();
        if body.name.trim().is_empty() {
            return Err(LeibnizError::validation(
                "body display name must be non-empty",
            ));
        }
        validate_nonnegative_finite(body.mu_km3_s2, "custom body mu_km3_s2")?;
        validate_nonnegative_finite(body.radius_km, "custom body radius_km")?;
        validate_physical_data(&body.physical)?;
        validate_ephemeris_source(&body.ephemeris)?;
        self.insert_validated(key, body, policy)
    }

    /// Register an already validated custom body using an explicit collision
    /// policy.
    ///
    /// # Errors
    ///
    /// Returns a validation error for key or NAIF collisions according to
    /// `policy`, or when the complete prospective registry would contain an
    /// unknown, self-referential, cyclic, or non-SPICE ephemeris center.
    pub fn register_custom_body(
        &mut self,
        body: CustomBody,
        policy: RegistrationPolicy,
    ) -> LeibnizResult<BodyRegistryKey> {
        let key = body.key.clone();
        let naif_id = body
            .naif_id
            .unwrap_or_else(|| self.allocate_custom_naif_id());
        let body = body.into_celestial_body(naif_id);
        self.insert_validated(key, body, policy)
    }

    fn insert_validated(
        &mut self,
        key: BodyRegistryKey,
        body: CelestialBody,
        policy: RegistrationPolicy,
    ) -> LeibnizResult<BodyRegistryKey> {
        if matches!(policy, RegistrationPolicy::RejectExisting) && self.bodies.contains_key(&key) {
            return Err(LeibnizError::validation(format!(
                "body registry key '{key}' is already registered"
            )));
        }
        if let Some((owner_key, _)) = self.bodies.iter().find(|(owner_key, existing)| {
            owner_key.as_str() != key.as_str() && existing.naif_id == body.naif_id
        }) {
            return Err(LeibnizError::validation(format!(
                "NAIF ID {} is already registered to body '{owner_key}'",
                body.naif_id
            )));
        }
        self.validate_prospective_ephemeris_topology(&key, &body)?;
        self.bodies.insert(key.clone(), body);
        Ok(key)
    }

    fn validate_prospective_ephemeris_topology(
        &self,
        inserted_key: &BodyRegistryKey,
        inserted_body: &CelestialBody,
    ) -> LeibnizResult<()> {
        let prospective_bodies = || {
            self.bodies
                .iter()
                .filter_map(|(key, body)| (key != inserted_key).then_some(body))
                .chain(std::iter::once(inserted_body))
        };

        // Validate reference integrity and cycles before enforcing the
        // supported one-hop shape so a cycle is diagnosed independently of
        // iteration order.
        for origin in prospective_bodies() {
            let mut path = vec![origin.key.clone()];
            let mut current = origin;
            while let Some(center_key) = ephemeris_center_key(&current.ephemeris) {
                if center_key == current.key {
                    return Err(LeibnizError::validation(format!(
                        "ephemeris center '{center_key}' of body '{}' must not reference the body itself",
                        current.key
                    )));
                }
                let center = self
                    .prospective_body(&center_key, inserted_key, inserted_body)
                    .ok_or_else(|| {
                        LeibnizError::validation(format!(
                            "ephemeris center '{center_key}' of body '{}' is not in the prospective body registry",
                            current.key
                        ))
                    })?;
                if let Some(cycle_start) = path.iter().position(|key| key == &center_key) {
                    let mut cycle = path[cycle_start..]
                        .iter()
                        .map(ToString::to_string)
                        .collect::<Vec<_>>();
                    cycle.push(center_key.to_string());
                    return Err(LeibnizError::validation(format!(
                        "ephemeris dependency cycle detected: {}",
                        cycle.join(" -> ")
                    )));
                }
                path.push(center_key);
                current = center;
            }
        }

        for dependent in prospective_bodies() {
            let Some(center_key) = ephemeris_center_key(&dependent.ephemeris) else {
                continue;
            };
            let center = self
                .prospective_body(&center_key, inserted_key, inserted_body)
                .ok_or_else(|| {
                    LeibnizError::validation(format!(
                        "ephemeris center '{center_key}' of body '{}' is not in the prospective body registry",
                        dependent.key
                    ))
                })?;
            if !center.ephemeris.is_spice() {
                return Err(LeibnizError::validation(format!(
                    "ephemeris center '{center_key}' of body '{}' must be SPICE-backed \
                     (chained element-based centers are not supported)",
                    dependent.key
                )));
            }
        }
        Ok(())
    }

    fn prospective_body<'a>(
        &'a self,
        key: &BodyRegistryKey,
        inserted_key: &BodyRegistryKey,
        inserted_body: &'a CelestialBody,
    ) -> Option<&'a CelestialBody> {
        if key == inserted_key {
            Some(inserted_body)
        } else {
            self.bodies.get(key)
        }
    }

    /// Register a custom body whose states come from mean Keplerian elements
    /// about `center_key` (ECLIPJ2000, SBDB/MPC convention).
    ///
    /// `elements` are `(sma_km, ecc, inc, raan, aop, mean_anomaly)` with
    /// angles in radians. When `naif_id` is `None` a synthetic unused ID is
    /// allocated. `policy` makes key replacement intent explicit. Returns the
    /// canonical registered key.
    #[allow(
        clippy::too_many_arguments,
        reason = "The named domain operation keeps validated physical inputs explicit; grouping them would obscure the contract."
    )]
    pub fn register_keplerian(
        &mut self,
        name: &str,
        naif_id: Option<i32>,
        mu_km3_s2: f64,
        radius_km: f64,
        elements: MeanOrbitalElements,
        epoch_et_s: f64,
        center_key: &str,
        policy: RegistrationPolicy,
    ) -> LeibnizResult<BodyRegistryKey> {
        let center_key = BodyRegistryKey::new(center_key)?;
        let source = EphemerisSource::Keplerian(Arc::new(KeplerianElementsSource::new(
            elements,
            epoch_et_s,
            center_key.clone(),
        )?));
        let parent_sma = elements.sma().abs();
        let mut body = CustomBody::new(name, naif_id, mu_km3_s2, radius_km, source)?;
        body.configure_physical(|physical| {
            physical.semi_major_axis_km = parent_sma;
            physical.orbital_parent_key = Some(center_key.clone());
        })?;
        self.register_custom_body(body, policy)
    }

    /// Register a custom Earth-orbiting body propagated from a TLE via SGP4.
    ///
    /// `policy` makes key replacement intent explicit. Returns the canonical
    /// registered key.
    pub fn register_tle(
        &mut self,
        name: &str,
        naif_id: Option<i32>,
        mu_km3_s2: f64,
        radius_km: f64,
        source: TleSource,
        policy: RegistrationPolicy,
    ) -> LeibnizResult<BodyRegistryKey> {
        let center_key = TleSource::center_key();
        let mut body = CustomBody::new(
            name,
            naif_id,
            mu_km3_s2,
            radius_km,
            EphemerisSource::Tle(Arc::new(source)),
        )?;
        body.configure_physical(|physical| {
            physical.orbital_parent_key = Some(center_key.clone());
        })?;
        self.register_custom_body(body, policy)
    }

    /// Allocate a NAIF-style ID guaranteed not to collide with any registered
    /// body. Custom element-based bodies don't need a real NAIF ID; the ID is
    /// only used as an identity token in state composition.
    fn allocate_custom_naif_id(&self) -> i32 {
        let mut candidate = CUSTOM_NAIF_ID_BASE;
        while self.bodies.values().any(|b| b.naif_id == candidate) {
            candidate += 1;
        }
        candidate
    }

    /// Lookup by external body name after canonicalization.
    pub fn get(&self, name: &str) -> Option<&CelestialBody> {
        let key = BodyRegistryKey::new(name).ok()?;
        self.get_by_key(&key)
    }

    /// Lookup by an already validated canonical body key.
    pub fn get_by_key(&self, key: &BodyRegistryKey) -> Option<&CelestialBody> {
        self.bodies.get(key)
    }

    /// Number of registered bodies.
    pub fn len(&self) -> usize {
        self.bodies.len()
    }

    pub fn is_empty(&self) -> bool {
        self.bodies.is_empty()
    }

    /// All registered body keys.
    pub fn keys(&self) -> Vec<&BodyRegistryKey> {
        self.bodies.keys().collect()
    }

    /// Multi-body batch query — single set of SPICE calls for all bodies × all times.
    ///
    /// Acquires the SPICE lock once per body (via `spkezr_batch`) rather than
    /// once per body × time.
    pub fn states_for_bodies(
        &self,
        names: &[BodyRegistryKey],
        epochs: &[f64],
        observer: &BodyRegistryKey,
        frame: &str,
        ctx: &Context<'_>,
    ) -> LeibnizResult<MultiBodyStates> {
        let shape = BodyStateBatchShape::new(names.len(), epochs.len())?;
        if let Some((index, epoch)) = epochs
            .iter()
            .copied()
            .enumerate()
            .find(|(_, epoch)| !epoch.is_finite())
        {
            return Err(LeibnizError::validation(format!(
                "body-state batch epoch at index {index} must be finite, got {epoch}"
            )));
        }
        let mut unique_names = HashSet::with_capacity(names.len());
        if let Some(duplicate) = names.iter().find(|name| !unique_names.insert(*name)) {
            return Err(LeibnizError::validation(format!(
                "body-state batch contains duplicate body '{duplicate}'"
            )));
        }
        let observer_body = self.get_by_key(observer).ok_or_else(|| {
            LeibnizError::validation(format!("Unknown observer body: '{observer}'"))
        })?;
        let n_bodies = names.len();
        let mut states_flat = Vec::with_capacity(shape.scalar_count());
        let mut body_names = Vec::with_capacity(n_bodies);

        for name in names {
            let body = self
                .get_by_key(name)
                .ok_or_else(|| LeibnizError::validation(format!("Unknown body: '{name}'")))?;
            body_names.push(body.key.clone());

            let batch = body.states_at(epochs, observer_body, frame, ctx)?;
            for st in &batch {
                states_flat.extend_from_slice(st);
            }
        }

        MultiBodyStates::new(body_names, epochs.to_vec(), states_flat)
    }

    /// Resolve SOI for a body by looking up its orbital parent in the registry.
    /// A body with no parent, or without the physical metadata needed to
    /// calculate an SOI, has no SOI value. Unknown bodies and dangling parent
    /// identities are errors.
    pub fn soi_km(&self, name: impl IntoBodyRegistryKey) -> LeibnizResult<Option<f64>> {
        let key = name.into_body_registry_key();
        let body = self.get_by_key(&key).ok_or_else(|| {
            LeibnizError::validation(format!("Unknown body '{key}' in SOI query"))
        })?;
        let parent_key = match &body.physical.orbital_parent_key {
            Some(k) => k,
            None => return Ok(None),
        };
        let parent = self.get_by_key(parent_key).ok_or_else(|| {
            LeibnizError::validation(format!(
                "body '{}' references unknown orbital parent '{parent_key}'",
                body.key,
            ))
        })?;
        let explicitly_massless = body.mu_km3_s2 == 0.0
            && matches!(
                &body.ephemeris,
                EphemerisSource::Keplerian(_) | EphemerisSource::Tle(_)
            );
        if explicitly_massless {
            return body.soi_km(parent).map(Some);
        }
        if !body.physical.semi_major_axis_km.is_finite()
            || body.physical.semi_major_axis_km <= 0.0
            || !body.mu_km3_s2.is_finite()
            || body.mu_km3_s2 <= 0.0
            || !parent.mu_km3_s2.is_finite()
            || parent.mu_km3_s2 <= 0.0
        {
            return Ok(None);
        }
        body.soi_km(parent).map(Some)
    }

    /// Infer the central body for a Lambert arc between two bodies.
    ///
    /// Mirrors Python's `infer_central_body()` logic:
    /// - Planets orbiting the Sun → "sun"
    /// - Planet + satellite → the planet
    /// - Co-orbiting satellites → their shared parent
    pub fn infer_central_body(
        &self,
        departure: &BodyRegistryKey,
        arrival: &BodyRegistryKey,
    ) -> BodyRegistryKey {
        let sun = || BodyRegistryKey::new("sun").expect("built-in sun key is valid");
        let dep = departure.clone();
        let arr = arrival.clone();

        if dep == arr || dep.as_str() == "sun" || arr.as_str() == "sun" {
            return sun();
        }

        let d = match self.get_by_key(&dep) {
            Some(b) => b,
            None => return sun(),
        };
        let a = match self.get_by_key(&arr) {
            Some(b) => b,
            None => return sun(),
        };

        // One is the parent of the other
        if a.physical.orbital_parent_key.as_ref() == Some(&dep) {
            return dep;
        }
        if d.physical.orbital_parent_key.as_ref() == Some(&arr) {
            return arr;
        }

        // Shared non-Sun parent
        if let (Some(p_d), Some(p_a)) = (
            &d.physical.orbital_parent_key,
            &a.physical.orbital_parent_key,
        ) {
            if p_d == p_a && p_d.as_str() != "sun" {
                return p_d.clone();
            }
        }

        sun()
    }

    /// Build a [`FrameBundle`] by querying SPICE for body states at the given
    /// epochs.  Each body's state is retrieved relative to the Sun in
    /// ECLIPJ2000, matching the convention used by the frame-transform engine.
    ///
    /// Frame-audit note: ECLIPJ2000 is correct here — the batch frame-bundle
    /// pipeline (display/analysis engines under `environment::frames`)
    /// defines its inertial convention as sun-relative ECLIPJ2000 and all
    /// bundle consumers share it. Propagation does not use this path; it
    /// samples providers in the scenario frame instead.
    pub(crate) fn build_frame_bundle(
        &self,
        names: &[BodyRegistryKey],
        epochs: &[f64],
        ctx: &Context<'_>,
    ) -> LeibnizResult<crate::environment::frames::FrameBundle> {
        let sun = self
            .get("sun")
            .ok_or_else(|| LeibnizError::validation("sun not found in body registry"))?;

        let mut bodies = Vec::with_capacity(names.len());
        for name in names {
            let body = self
                .get_by_key(name)
                .ok_or_else(|| LeibnizError::validation(format!("Unknown body: '{name}'")))?;

            let states = body.states_at(epochs, sun, "ECLIPJ2000", ctx)?;
            let (positions, velocities) = {
                let mut pos = Vec::with_capacity(states.len());
                let mut vel = Vec::with_capacity(states.len());
                for s in &states {
                    pos.push([s[0], s[1], s[2]]);
                    vel.push([s[3], s[4], s[5]]);
                }
                (pos, vel)
            };

            bodies.push(crate::environment::frames::FrameBody {
                name: body.key.clone(),
                positions,
                velocities: Some(velocities),
            });
        }
        crate::environment::frames::FrameBundle::new(bodies)
    }
}

impl Default for BodyRegistry {
    fn default() -> Self {
        Self::new()
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;

    fn body_key(value: &'static str) -> BodyRegistryKey {
        BodyRegistryKey::from_static(value)
    }

    fn test_registry() -> BodyRegistry {
        BodyRegistry::default_solar_system()
    }

    fn registry_snapshot(registry: &BodyRegistry) -> Vec<(String, String)> {
        let mut snapshot = registry
            .bodies
            .iter()
            .map(|(key, body)| (key.to_string(), format!("{body:?}")))
            .collect::<Vec<_>>();
        snapshot.sort_unstable_by(|left, right| left.0.cmp(&right.0));
        snapshot
    }

    fn test_keplerian_body(
        key: &'static str,
        naif_id: i32,
        center_key: &'static str,
    ) -> CelestialBody {
        CelestialBody {
            key: body_key(key),
            name: key.to_string(),
            naif_id,
            mu_km3_s2: 1.0,
            radius_km: 1.0,
            physical: BodyPhysicalData::default(),
            ephemeris: EphemerisSource::Keplerian(Arc::new(
                KeplerianElementsSource::new(
                    MeanOrbitalElements::new(10_000.0, 0.01, 0.0, 0.0, 0.0, 0.0).unwrap(),
                    0.0,
                    body_key(center_key),
                )
                .unwrap(),
            )),
        }
    }

    fn assert_spice_body_snapshot_unchanged(
        registry: &BodyRegistry,
        key: &'static str,
        expected: &CelestialBody,
    ) {
        let actual = registry.get(key).expect("snapshotted body must remain");
        assert_eq!(actual.key, expected.key);
        assert_eq!(actual.name, expected.name);
        assert_eq!(actual.naif_id, expected.naif_id);
        assert_eq!(actual.mu_km3_s2.to_bits(), expected.mu_km3_s2.to_bits());
        assert_eq!(actual.radius_km.to_bits(), expected.radius_km.to_bits());
        assert!(actual.ephemeris.is_spice());
    }

    #[test]
    fn default_solar_system_contains_planets() {
        let reg = test_registry();
        assert!(reg.get("sun").is_some());
        assert!(reg.get("earth").is_some());
        assert!(reg.get("mars").is_some());
        assert!(reg.get("jupiter").is_some());
        assert!(reg.get("saturn").is_some());
        assert!(reg.get("pluto").is_some());
    }

    #[test]
    fn default_solar_system_contains_asteroids() {
        let reg = test_registry();
        assert!(reg.get("ceres").is_some());
        assert!(reg.get("vesta").is_some());
        assert!(reg.get("eros").is_some());
        assert_eq!(reg.get("ceres").unwrap().naif_id, 2_000_001);
    }

    #[test]
    fn default_solar_system_contains_comets() {
        let reg = test_registry();
        assert!(reg.get("halley").is_some());
        assert!(reg.get("67p").is_some());
        assert!(reg.get("encke").is_some());
        assert_eq!(reg.get("halley").unwrap().naif_id, 1_000_036);
    }

    #[test]
    fn no_key_collisions_across_catalogs() {
        let reg = test_registry();
        let expected = catalog::default_bodies().len()
            + catalog::default_asteroids().len()
            + catalog::default_comets().len();
        assert_eq!(reg.len(), expected, "Key collision between catalogs");
    }

    #[test]
    fn case_insensitive_lookup() {
        let reg = test_registry();
        let e1 = reg.get("earth").unwrap();
        let e2 = reg.get("Earth").unwrap();
        let e3 = reg.get("EARTH").unwrap();
        assert_eq!(e1.naif_id, e2.naif_id);
        assert_eq!(e2.naif_id, e3.naif_id);
    }

    #[test]
    fn earth_physical_data_matches_python() {
        let reg = test_registry();
        let earth = reg.get("earth").unwrap();
        assert_eq!(earth.naif_id, 399);
        assert!((earth.mu_km3_s2 - 398600.435507).abs() < 1e-6);
        assert!((earth.radius_km - 6378.137).abs() < 1e-3);
        assert!((earth.physical.j2 - 1.08262668e-3).abs() < 1e-12);
        assert!((earth.physical.rotation_rate_rad_s - 7.2921159e-5).abs() < 1e-14);
    }

    #[test]
    fn moon_parent_is_earth() {
        let reg = test_registry();
        let moon = reg.get("moon").unwrap();
        assert_eq!(
            moon.physical
                .orbital_parent_key
                .as_ref()
                .map(BodyRegistryKey::as_str),
            Some("earth")
        );
    }

    #[test]
    fn soi_earth() {
        let reg = test_registry();
        let soi = reg
            .soi_km("earth")
            .expect("Earth SOI metadata should resolve")
            .expect("Earth has an orbital parent");
        // Hill sphere: a*(mu/(3*mu_parent))^(1/3) ≈ 1,496,000 km
        // Matches Python's LeibnizBody.soi_km exactly.
        assert!(soi > 1_400_000.0 && soi < 1_600_000.0, "Earth SOI = {soi}");
    }

    #[test]
    fn soi_massless_keplerian_body_is_exactly_zero() {
        let mut registry = test_registry();
        let elements = MeanOrbitalElements::new(2.2e8, 0.1, 0.05, 0.2, 0.3, 0.4)
            .expect("YF4 elements should validate");
        let key = registry
            .register_keplerian(
                "2024 YF4",
                None,
                0.0,
                0.05,
                elements,
                0.0,
                "sun",
                RegistrationPolicy::RejectExisting,
            )
            .expect("massless Keplerian body should register");

        let soi = registry
            .soi_km(key)
            .expect("massless body's SOI metadata should resolve")
            .expect("massless body has an orbital parent");

        assert_eq!(soi, 0.0);
    }

    #[test]
    fn soi_massless_tle_body_is_zero_without_semi_major_axis_metadata() {
        let mut registry = test_registry();
        let source = TleSource::from_lines(
            "1 25544U 98067A   24061.54890046  .00016717  00000-0  30777-3 0  9998",
            "2 25544  51.6392 199.3855 0005730  92.6265 267.5387 15.49926727441574",
            None,
        )
        .expect("TLE should parse");
        let key = registry
            .register_tle(
                "iss",
                None,
                0.0,
                0.0,
                source,
                RegistrationPolicy::RejectExisting,
            )
            .expect("massless TLE body should register");

        let soi = registry
            .soi_km(key)
            .expect("massless TLE body's SOI metadata should resolve")
            .expect("TLE body has an orbital parent");

        assert_eq!(soi, 0.0);
    }

    #[test]
    fn soi_sun_is_absent() {
        let reg = test_registry();
        assert_eq!(reg.soi_km("sun").expect("Sun lookup should succeed"), None,);
    }

    #[test]
    fn soi_catalog_body_without_orbital_size_is_absent() {
        let reg = test_registry();

        assert_eq!(
            reg.soi_km("ceres")
                .expect("missing optional SOI metadata should not be an error"),
            None,
        );
    }

    #[test]
    fn soi_catalog_body_without_gravitational_parameter_is_absent() {
        let reg = test_registry();

        assert_eq!(
            reg.soi_km("halley")
                .expect("missing optional SOI metadata should not be an error"),
            None,
        );
    }

    #[test]
    fn soi_explicitly_massless_keplerian_body_is_zero() {
        let mut registry = test_registry();
        let elements = MeanOrbitalElements::new(2.2e8, 0.1, 0.05, 0.2, 0.3, 0.4)
            .expect("test elements should validate");
        let key = registry
            .register_keplerian(
                "2024 YF4",
                None,
                0.0,
                0.05,
                elements,
                0.0,
                "sun",
                RegistrationPolicy::RejectExisting,
            )
            .expect("massless Keplerian body should register");

        assert_eq!(
            registry
                .soi_km(key)
                .expect("explicit massless SOI should resolve"),
            Some(0.0),
        );
    }

    #[test]
    fn soi_explicitly_massless_tle_body_is_zero_without_orbital_size_metadata() {
        let mut registry = test_registry();
        let source = TleSource::from_lines(
            "1 25544U 98067A   24061.54890046  .00016717  00000-0  30777-3 0  9998",
            "2 25544  51.6392 199.3855 0005730  92.6265 267.5387 15.49926727441574",
            None,
        )
        .expect("TLE should parse");
        let key = registry
            .register_tle(
                "iss",
                None,
                0.0,
                0.0,
                source,
                RegistrationPolicy::RejectExisting,
            )
            .expect("massless TLE body should register");

        assert_eq!(
            registry
                .soi_km(key)
                .expect("explicit massless SOI should resolve"),
            Some(0.0),
        );
    }

    #[test]
    fn soi_unknown_body_is_an_error() {
        let error = test_registry()
            .soi_km("not-a-body")
            .expect_err("unknown SOI body must fail");
        assert!(error.to_string().contains("Unknown body"));
    }

    #[test]
    fn infer_central_body_planet_to_planet() {
        let reg = test_registry();
        assert_eq!(
            reg.infer_central_body(&body_key("earth"), &body_key("mars"))
                .as_str(),
            "sun"
        );
    }

    #[test]
    fn infer_central_body_planet_to_moon() {
        let reg = test_registry();
        assert_eq!(
            reg.infer_central_body(&body_key("earth"), &body_key("moon"))
                .as_str(),
            "earth"
        );
        assert_eq!(
            reg.infer_central_body(&body_key("moon"), &body_key("earth"))
                .as_str(),
            "earth"
        );
    }

    #[test]
    fn infer_central_body_co_orbiting_moons() {
        let reg = test_registry();
        assert_eq!(
            reg.infer_central_body(&body_key("io"), &body_key("europa"))
                .as_str(),
            "jupiter"
        );
    }

    #[test]
    fn register_custom_body() {
        let mut reg = test_registry();
        let custom = CelestialBody {
            key: body_key("my_asteroid"),
            name: "My Asteroid".to_string(),
            naif_id: 9999999,
            mu_km3_s2: 1.0,
            radius_km: 10.0,
            physical: BodyPhysicalData {
                semi_major_axis_km: 414_010_000.0,
                orbital_parent_key: Some(body_key("sun")),
                ..Default::default()
            },
            ephemeris: EphemerisSource::Spice,
        };
        reg.register(custom, RegistrationPolicy::RejectExisting)
            .expect("custom body should register");
        assert!(reg.get("my_asteroid").is_some());
        assert_eq!(reg.get("my_asteroid").unwrap().naif_id, 9999999);
    }

    #[test]
    fn invalid_keplerian_values_cannot_reach_low_level_registration() {
        let error = MeanOrbitalElements::new(f64::NAN, 0.1, 0.0, 0.0, 0.0, 0.0)
            .expect_err("invalid elements must fail before a source or body can be constructed");

        assert!(error.to_string().contains("semi-major axis"));
    }

    #[test]
    fn body_registry_key_canonicalizes_equivalent_names_once() {
        let spaced = BodyRegistryKey::new("  Jupiter   Barycenter ")
            .expect("spaced name should canonicalize");
        let tabbed =
            BodyRegistryKey::new("jupiter\tbarycenter").expect("tabbed name should canonicalize");

        assert_eq!(spaced, tabbed);
    }

    #[test]
    fn body_registry_key_rejects_empty_identity() {
        let error = BodyRegistryKey::new(" \t\n ").expect_err("empty key must fail");

        assert!(error.to_string().contains("non-empty"));
    }

    #[test]
    fn body_registry_key_rejects_control_characters() {
        let error = BodyRegistryKey::new("earth\0alias").expect_err("control key must fail");

        assert!(error.to_string().contains("control characters"));
    }

    #[test]
    fn custom_body_rejects_non_finite_physics() {
        let error = CustomBody::new(
            "test",
            Some(9_000_001),
            f64::NAN,
            1.0,
            EphemerisSource::Spice,
        )
        .expect_err("NaN gravity must fail");

        assert!(error.to_string().contains("mu_km3_s2"));
    }

    #[test]
    fn custom_body_rejects_negative_radius() {
        let error = CustomBody::new("test", Some(9_000_001), 0.0, -1.0, EphemerisSource::Spice)
            .expect_err("negative radius must fail");

        assert!(error.to_string().contains("radius_km"));
    }

    #[test]
    fn registry_rejects_catalog_replacement_by_default() {
        let mut registry = BodyRegistry::default_solar_system();
        let replacement = CustomBody::new(" Earth ", Some(399), 1.0, 1.0, EphemerisSource::Spice)
            .expect("replacement should validate before collision check");

        let error = registry
            .register_custom_body(replacement, RegistrationPolicy::RejectExisting)
            .expect_err("catalog replacement must be rejected by default");

        assert!(error.to_string().contains("already registered"));
    }

    #[test]
    fn registry_replaces_catalog_body_only_when_explicit() {
        let mut registry = BodyRegistry::default_solar_system();
        let replacement = CustomBody::new(" Earth ", Some(399), 1.0, 1.0, EphemerisSource::Spice)
            .expect("replacement should validate");

        registry
            .register_custom_body(replacement, RegistrationPolicy::ReplaceExplicit)
            .expect("explicit replacement should succeed");

        assert_eq!(
            registry
                .get("earth")
                .expect("Earth remains registered")
                .mu_km3_s2,
            1.0
        );
    }

    #[test]
    fn registry_rejects_naif_collision_owned_by_another_key() {
        let mut registry = BodyRegistry::default_solar_system();
        let impostor = CustomBody::new("not earth", Some(399), 0.0, 0.0, EphemerisSource::Spice)
            .expect("impostor should validate before collision check");

        let error = registry
            .register_custom_body(impostor, RegistrationPolicy::ReplaceExplicit)
            .expect_err("NAIF identity cannot move to another key");

        assert!(error.to_string().contains("NAIF ID 399"));
    }

    #[test]
    fn prospective_registration_rejects_unknown_ephemeris_center_atomically_under_both_policies() {
        for policy in [
            RegistrationPolicy::RejectExisting,
            RegistrationPolicy::ReplaceExplicit,
        ] {
            let mut registry = test_registry();
            let original = registry_snapshot(&registry);
            let body = test_keplerian_body("unknown_center_probe", 901_000_001, "missing_anchor");

            let error = registry
                .register(body, policy)
                .expect_err("an unknown ephemeris center must fail");

            assert!(error.to_string().contains("missing_anchor"));
            assert!(error.to_string().contains("prospective body registry"));
            assert_eq!(registry_snapshot(&registry), original);
            assert!(registry.get("unknown_center_probe").is_none());
        }
    }

    #[test]
    fn prospective_registration_rejects_self_center_atomically_under_both_policies() {
        for policy in [
            RegistrationPolicy::RejectExisting,
            RegistrationPolicy::ReplaceExplicit,
        ] {
            let mut registry = test_registry();
            let original = registry_snapshot(&registry);
            let body =
                test_keplerian_body("self_centered_probe", 901_000_002, "self_centered_probe");

            let error = registry
                .register(body, policy)
                .expect_err("a self-centered ephemeris must fail");

            assert!(
                error
                    .to_string()
                    .contains("must not reference the body itself")
            );
            assert_eq!(registry_snapshot(&registry), original);
            assert!(registry.get("self_centered_probe").is_none());
        }
    }

    #[test]
    fn prospective_registration_rejects_chained_non_spice_center_atomically_under_both_policies() {
        for policy in [
            RegistrationPolicy::RejectExisting,
            RegistrationPolicy::ReplaceExplicit,
        ] {
            let mut registry = test_registry();
            registry
                .register(
                    test_keplerian_body("element_anchor", 901_000_007, "sun"),
                    RegistrationPolicy::RejectExisting,
                )
                .expect("valid element-backed body must register");
            let original = registry_snapshot(&registry);

            let error = registry
                .register(
                    test_keplerian_body("element_child", 901_000_008, "element_anchor"),
                    policy,
                )
                .expect_err("a chained non-SPICE center must fail");

            assert!(error.to_string().contains("must be SPICE-backed"));
            assert!(error.to_string().contains("element_child"));
            assert_eq!(registry_snapshot(&registry), original);
            assert!(registry.get("element_child").is_none());
        }
    }

    #[test]
    fn prospective_registration_rejects_self_centered_tle_replacement_atomically() {
        let mut registry = test_registry();
        let original = registry_snapshot(&registry);
        let original_earth = registry
            .get("earth")
            .expect("catalog Earth must exist")
            .clone();
        let source = TleSource::from_lines(
            "1 25544U 98067A   24061.54890046  .00016717  00000-0  30777-3 0  9998",
            "2 25544  51.6392 199.3855 0005730  92.6265 267.5387 15.49926727441574",
            None,
        )
        .expect("test TLE must parse");
        let replacement = CelestialBody {
            key: body_key("earth"),
            name: "Earth".to_string(),
            naif_id: 399,
            mu_km3_s2: original_earth.mu_km3_s2,
            radius_km: original_earth.radius_km,
            physical: original_earth.physical.clone(),
            ephemeris: EphemerisSource::Tle(Arc::new(source)),
        };

        let error = registry
            .register(replacement, RegistrationPolicy::ReplaceExplicit)
            .expect_err("Earth cannot be replaced by its own Earth-centered TLE");

        assert!(
            error
                .to_string()
                .contains("must not reference the body itself")
        );
        assert_eq!(registry_snapshot(&registry), original);
        assert_spice_body_snapshot_unchanged(&registry, "earth", &original_earth);
    }

    #[test]
    fn prospective_registration_rejects_cycles_atomically_under_both_policies() {
        let mut reject_registry = BodyRegistry::new();
        let first = test_keplerian_body("first", 901_000_003, "second");
        let first_source = match &first.ephemeris {
            EphemerisSource::Keplerian(source) => Arc::clone(source),
            _ => unreachable!("test body is Keplerian"),
        };
        reject_registry.bodies.insert(first.key.clone(), first);
        let original_reject_registry = registry_snapshot(&reject_registry);

        let error = reject_registry
            .register(
                test_keplerian_body("second", 901_000_004, "first"),
                RegistrationPolicy::RejectExisting,
            )
            .expect_err("a cycle completed by a new key must fail");

        assert!(error.to_string().contains("dependency cycle"));
        assert_eq!(
            registry_snapshot(&reject_registry),
            original_reject_registry
        );
        assert!(reject_registry.get("second").is_none());
        let retained_source = match &reject_registry
            .get("first")
            .expect("original body must remain")
            .ephemeris
        {
            EphemerisSource::Keplerian(source) => source,
            _ => unreachable!("original body remains Keplerian"),
        };
        assert!(Arc::ptr_eq(retained_source, &first_source));

        let mut replace_registry = test_registry();
        replace_registry
            .register(
                test_keplerian_body("sun_dependent", 901_000_005, "sun"),
                RegistrationPolicy::RejectExisting,
            )
            .expect("valid dependent must register");
        let original_replace_registry = registry_snapshot(&replace_registry);
        let original_sun = replace_registry
            .get("sun")
            .expect("catalog Sun must exist")
            .clone();

        let error = replace_registry
            .register(
                test_keplerian_body("sun", 10, "sun_dependent"),
                RegistrationPolicy::ReplaceExplicit,
            )
            .expect_err("a replacement that closes a cycle must fail");

        assert!(error.to_string().contains("dependency cycle"));
        assert_eq!(
            registry_snapshot(&replace_registry),
            original_replace_registry
        );
        assert_spice_body_snapshot_unchanged(&replace_registry, "sun", &original_sun);
    }

    #[test]
    fn prospective_registration_rejects_non_spice_anchor_replacement_atomically() {
        let mut registry = test_registry();
        registry
            .register(
                test_keplerian_body("anchor_dependent", 901_000_006, "sun"),
                RegistrationPolicy::RejectExisting,
            )
            .expect("valid dependent must register");
        let original = registry_snapshot(&registry);
        let original_sun = registry.get("sun").expect("catalog Sun must exist").clone();

        let error = registry
            .register(
                test_keplerian_body("sun", 10, "earth"),
                RegistrationPolicy::ReplaceExplicit,
            )
            .expect_err("a required SPICE anchor cannot become element-backed");

        assert!(error.to_string().contains("must be SPICE-backed"));
        assert!(error.to_string().contains("anchor_dependent"));
        assert_eq!(registry_snapshot(&registry), original);
        assert_spice_body_snapshot_unchanged(&registry, "sun", &original_sun);
        assert!(registry.get("anchor_dependent").is_some());
    }

    /// SPICE mock: `spkezr(target, ...)` returns `target − observer` in every
    /// component; frames are identity.
    struct ArithmeticSpice;

    impl crate::environment::spice::SpiceBackend for ArithmeticSpice {
        fn capabilities(&self) -> crate::environment::spice::SpiceCapabilities {
            crate::environment::spice::SpiceCapabilities::only(
                crate::environment::spice::SpiceCapability::EphemerisStates,
            )
            .with(crate::environment::spice::SpiceCapability::FrameTransforms)
        }
        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }

        fn validate_body_fixed_frame(&self, body_name: &str) -> LeibnizResult<String> {
            Ok(format!("IAU_{}", body_name.to_ascii_uppercase()))
        }

        fn pxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 3]; 3]> {
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }

        fn sxform(
            &self,
            _from_frame: &str,
            _to_frame: &str,
            _et: f64,
        ) -> LeibnizResult<[[f64; 6]; 6]> {
            let mut m = [[0.0; 6]; 6];
            for (i, row) in m.iter_mut().enumerate() {
                row[i] = 1.0;
            }
            Ok(m)
        }

        fn spkezr(
            &self,
            target: &str,
            et: f64,
            _frame: &str,
            _abcorr: &str,
            observer: &str,
        ) -> LeibnizResult<[f64; 6]> {
            let _ = et;
            let t = target.parse::<f64>().unwrap_or(0.0);
            let o = observer.parse::<f64>().unwrap_or(0.0);
            Ok([t - o; 6])
        }
    }

    #[test]
    fn keplerian_body_states_compose_through_center_anchor() {
        let mut reg = test_registry();
        let elements = MeanOrbitalElements::new(2.2e8, 0.1, 0.05, 0.2, 0.3, 0.4).unwrap();
        let key = reg
            .register_keplerian(
                "2024 YF4",
                None,
                0.0,
                0.05,
                elements,
                0.0,
                "sun",
                RegistrationPolicy::RejectExisting,
            )
            .unwrap();
        assert_eq!(key.as_str(), "2024_yf4");

        let spice = ArithmeticSpice;
        let ctx = Context::new(&spice, &reg);
        let yf4 = reg.get("2024_yf4").unwrap();
        let sun = reg.get("sun").unwrap();
        let earth = reg.get("earth").unwrap();
        let et = 86_400.0;

        // Relative to its own center: pure element propagation (anchors equal).
        let rel_sun = yf4.state_at(et, sun, "ECLIPJ2000", &ctx).unwrap();
        let expected_kep = KeplerianElementsSource::new(elements, 0.0, body_key("sun"))
            .unwrap()
            .state_at(et, sun.mu_km3_s2)
            .unwrap();
        for k in 0..6 {
            assert!((rel_sun[k] - expected_kep[k]).abs() < 1e-9, "component {k}");
        }

        // Relative to Earth: element offset + SPICE(sun rel earth).
        let rel_earth = yf4.state_at(et, earth, "ECLIPJ2000", &ctx).unwrap();
        let sun_rel_earth = 10.0 - 399.0;
        for k in 0..6 {
            assert!(
                (rel_earth[k] - (expected_kep[k] + sun_rel_earth)).abs() < 1e-9,
                "component {k}"
            );
        }

        // Antisymmetry: observing Earth from the custom body negates the state.
        let earth_rel_yf4 = earth.state_at(et, yf4, "ECLIPJ2000", &ctx).unwrap();
        for k in 0..6 {
            assert!(
                (earth_rel_yf4[k] + rel_earth[k]).abs() < 1e-9,
                "component {k}"
            );
        }

        // Self-observation of an element-based body is exactly zero.
        let self_rel = yf4.state_at(et, yf4, "ECLIPJ2000", &ctx).unwrap();
        assert_eq!(self_rel, [0.0; 6]);
    }

    #[test]
    fn identical_body_batch_still_validates_epoch_shape_and_finiteness() {
        let registry = test_registry();
        let spice = ArithmeticSpice;
        let context = Context::new(&spice, &registry);
        let earth = registry.get("earth").expect("earth should exist");

        assert!(earth.states_at(&[], earth, "ECLIPJ2000", &context).is_err());
        let error = earth
            .states_at(&[f64::NAN], earth, "ECLIPJ2000", &context)
            .expect_err("identity shortcut must not accept a non-finite epoch");
        assert!(error.to_string().contains("epoch at index 0"));
    }

    #[test]
    fn keplerian_j2000_query_uses_closed_form_obliquity_not_identity_sxform() {
        // ArithmeticSpice.sxform is identity — without the closed-form
        // ECLIPJ2000→J2000 reduction this would return the ecliptic state
        // unchanged and silently mislabel it as equatorial.
        let mut reg = test_registry();
        // Mean anomaly π/2 puts the body on the ecliptic Y-axis so the
        // obliquity tilt about X produces a material equatorial Z.
        let elements =
            MeanOrbitalElements::new(2.2e8, 0.0, 0.0, 0.0, 0.0, std::f64::consts::FRAC_PI_2)
                .unwrap();
        reg.register_keplerian(
            "circ",
            None,
            0.0,
            0.05,
            elements,
            0.0,
            "sun",
            RegistrationPolicy::RejectExisting,
        )
        .unwrap();
        let spice = ArithmeticSpice;
        let ctx = Context::new(&spice, &reg);
        let body = reg.get("circ").unwrap();
        let sun = reg.get("sun").unwrap();

        let ecl = body.state_at(0.0, sun, "ECLIPJ2000", &ctx).unwrap();
        let eq = body.state_at(0.0, sun, "J2000", &ctx).unwrap();
        let expected = crate::environment::frames::ecliptic::rotate_inertial_state(
            "ECLIPJ2000",
            "J2000",
            &ecl,
        )
        .unwrap();
        for k in 0..6 {
            assert!(
                (eq[k] - expected[k]).abs() < 1e-9,
                "component {k}: got {}, want {} (identity sxform must not win)",
                eq[k],
                expected[k]
            );
        }
        assert!(
            eq[2].abs() > 1.0e7,
            "J2000 z-component {} should reflect ~23° obliquity",
            eq[2]
        );
        assert!(
            (ecl[2] - eq[2]).abs() > 1.0e7,
            "ECLIPJ2000 and J2000 z must differ under obliquity"
        );
    }

    #[test]
    fn tle_eclipj2000_query_uses_closed_form_obliquity_not_identity_sxform() {
        // TLE states are native J2000 after TEME; N-body / transfer sampling
        // requests ECLIPJ2000. Identity sxform would leave equatorial
        // coordinates labeled as ecliptic.
        let mut reg = test_registry();
        let source = TleSource::from_lines(
            "1 25544U 98067A   24061.54890046  .00016717  00000-0  30777-3 0  9998",
            "2 25544  51.6392 199.3855 0005730  92.6265 267.5387 15.49926727441574",
            None,
        )
        .unwrap();
        let epoch = source.epoch_et_s();
        reg.register_tle(
            "iss",
            None,
            0.0,
            0.0,
            source,
            RegistrationPolicy::RejectExisting,
        )
        .unwrap();
        let spice = ArithmeticSpice;
        let ctx = Context::new(&spice, &reg);
        let body = reg.get("iss").unwrap();
        let earth = reg.get("earth").unwrap();

        let j2000 = body.state_at(epoch, earth, "J2000", &ctx).unwrap();
        let eclip = body.state_at(epoch, earth, "ECLIPJ2000", &ctx).unwrap();
        let expected = crate::environment::frames::ecliptic::rotate_inertial_state(
            "J2000",
            "ECLIPJ2000",
            &j2000,
        )
        .unwrap();
        for k in 0..6 {
            assert!(
                (eclip[k] - expected[k]).abs() < 1e-9,
                "component {k}: got {}, want {}",
                eclip[k],
                expected[k]
            );
        }
        assert!(
            (j2000[2] - eclip[2]).abs() > 1.0e2,
            "ECLIPJ2000 and J2000 z must differ under obliquity"
        );
    }

    #[test]
    fn register_keplerian_rejects_unknown_or_chained_center() {
        let mut reg = test_registry();
        let elements = MeanOrbitalElements::new(2.2e8, 0.1, 0.05, 0.2, 0.3, 0.4).unwrap();
        assert!(
            reg.register_keplerian(
                "x",
                None,
                0.0,
                1.0,
                elements,
                0.0,
                "not_a_body",
                RegistrationPolicy::RejectExisting,
            )
            .is_err()
        );
        reg.register_keplerian(
            "parent",
            None,
            1.0,
            1.0,
            elements,
            0.0,
            "sun",
            RegistrationPolicy::RejectExisting,
        )
        .unwrap();
        assert!(
            reg.register_keplerian(
                "child",
                None,
                0.0,
                1.0,
                elements,
                0.0,
                "parent",
                RegistrationPolicy::RejectExisting,
            )
            .is_err(),
            "chained element-based centers must be rejected"
        );
    }

    #[test]
    fn allocated_custom_naif_ids_are_unique() {
        let mut reg = test_registry();
        let elements = MeanOrbitalElements::new(2.2e8, 0.1, 0.05, 0.2, 0.3, 0.4).unwrap();
        reg.register_keplerian(
            "a",
            None,
            0.0,
            1.0,
            elements,
            0.0,
            "sun",
            RegistrationPolicy::RejectExisting,
        )
        .unwrap();
        reg.register_keplerian(
            "b",
            None,
            0.0,
            1.0,
            elements,
            0.0,
            "sun",
            RegistrationPolicy::RejectExisting,
        )
        .unwrap();
        let a = reg.get("a").unwrap().naif_id;
        let b = reg.get("b").unwrap().naif_id;
        assert_ne!(a, b);
        assert!(a >= 900_000_000 && b >= 900_000_000);
    }

    #[test]
    fn multi_body_states_indexing() {
        // Synthetic test data: 2 bodies, 3 times, 6 components each
        let states = MultiBodyStates::new(
            vec![body_key("earth"), body_key("mars")],
            vec![0.0, 1.0, 2.0],
            vec![
                // Earth: 3 states of [1,2,3,4,5,6], [7,8,9,10,11,12], [13,14,15,16,17,18]
                1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0, 11.0, 12.0, 13.0, 14.0, 15.0,
                16.0, 17.0, 18.0, // Mars: 3 states
                100.0, 200.0, 300.0, 400.0, 500.0, 600.0, 700.0, 800.0, 900.0, 1000.0, 1100.0,
                1200.0, 1300.0, 1400.0, 1500.0, 1600.0, 1700.0, 1800.0,
            ],
        )
        .expect("valid aggregate");

        assert_eq!(states.body_position_at("earth", 0), Some([1.0, 2.0, 3.0]));
        assert_eq!(
            states.body_position_at("earth", 2),
            Some([13.0, 14.0, 15.0])
        );
        assert_eq!(
            states.body_position_at("mars", 1),
            Some([700.0, 800.0, 900.0])
        );
        assert_eq!(states.body_position_at("mars", 3), None); // out of bounds

        let earth_states = states.body_states("earth").unwrap();
        assert_eq!(earth_states.len(), 18); // 3 times * 6

        assert!(states.body_states("venus").is_none());
    }

    #[test]
    fn multi_body_states_rejects_malformed_parallel_storage() {
        let bodies = vec![body_key("earth"), body_key("mars")];
        let times = vec![0.0, 1.0];
        let error = MultiBodyStates::new(bodies.clone(), times.clone(), vec![0.0; 23])
            .expect_err("short state storage must fail at construction");
        assert!(error.to_string().contains("expected 24"));

        let error = MultiBodyStates::new(
            vec![body_key("earth"), body_key("earth")],
            times.clone(),
            vec![0.0; 24],
        )
        .expect_err("duplicate bodies must fail at construction");
        assert!(error.to_string().contains("duplicate body"));

        let error = MultiBodyStates::new(bodies.clone(), vec![0.0, f64::NAN], vec![0.0; 24])
            .expect_err("non-finite times must fail at construction");
        assert!(error.to_string().contains("time at index 1"));

        let mut nonfinite = vec![0.0; 24];
        nonfinite[7] = f64::INFINITY;
        let error = MultiBodyStates::new(bodies, times, nonfinite)
            .expect_err("non-finite states must fail at construction");
        assert!(error.to_string().contains("scalar at index 7"));
    }

    #[test]
    fn body_state_batch_shape_enforces_each_axis_product_and_overflow_without_allocation() {
        let single_body_limit =
            BodyStateBatchShape::new(1, MAX_BODY_STATE_BATCH_STATES).expect("exact limit");
        assert_eq!(single_body_limit.state_count(), MAX_BODY_STATE_BATCH_STATES);
        assert_eq!(
            single_body_limit.scalar_count(),
            MAX_BODY_STATE_BATCH_STATES * 6
        );
        let many_body_limit = BodyStateBatchShape::new(
            MAX_BODY_STATE_BATCH_BODIES,
            MAX_BODY_STATE_BATCH_STATES / MAX_BODY_STATE_BATCH_BODIES,
        )
        .expect("exact many-body product limit");
        assert_eq!(many_body_limit.state_count(), MAX_BODY_STATE_BATCH_STATES);

        for (bodies, epochs) in [
            (0, 1),
            (1, 0),
            (MAX_BODY_STATE_BATCH_BODIES + 1, 1),
            (1, MAX_BODY_STATE_BATCH_EPOCHS + 1),
            (
                MAX_BODY_STATE_BATCH_BODIES,
                MAX_BODY_STATE_BATCH_STATES / MAX_BODY_STATE_BATCH_BODIES + 1,
            ),
            (usize::MAX, usize::MAX),
        ] {
            assert!(
                BodyStateBatchShape::new(bodies, epochs).is_err(),
                "shape ({bodies}, {epochs}) must be rejected"
            );
        }
    }

    #[test]
    fn global_registry_returns_same_instance() {
        let r1 = global_body_registry();
        let r2 = global_body_registry();
        // Same pointer — singleton
        assert!(std::ptr::eq(r1, r2));
        assert!(r1.get("earth").is_some());
    }
}
