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

use std::{collections::HashMap, sync::OnceLock};

use crate::{
    context::Context,
    errors::{LeibnizError, LeibnizResult},
    frames::spin_angle_from_pxform,
    transfers::mga::BodyEphemerisTable,
};

// ---------------------------------------------------------------------------
// Physical data types
// ---------------------------------------------------------------------------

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
    pub pole_ra_deg: f64,
    pub pole_dec_deg: f64,
    pub rotation_rate_rad_s: f64,
    pub semi_major_axis_km: f64,
    pub orbital_parent_key: Option<String>,
    pub min_flyby_altitude_km: f64,
    pub atmosphere: Option<AtmosphereParams>,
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
    pub key: String,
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
        if self.naif_id == observer.naif_id {
            return Ok([0.0; 6]);
        }
        ctx.spice().spkezr(
            &self.naif_id.to_string(),
            epoch_et,
            frame,
            "NONE",
            &observer.naif_id.to_string(),
        )
    }

    /// Batch state query — multiple epochs, single call.
    ///
    /// Returns one `[f64; 6]` per epoch.
    pub fn states_at(
        &self,
        epochs: &[f64],
        observer: &CelestialBody,
        frame: &str,
        ctx: &Context<'_>,
    ) -> LeibnizResult<Vec<[f64; 6]>> {
        if self.naif_id == observer.naif_id {
            return Ok(vec![[0.0; 6]; epochs.len()]);
        }
        ctx.spice().spkezr_batch(
            &self.naif_id.to_string(),
            epochs,
            frame,
            "NONE",
            &observer.naif_id.to_string(),
        )
    }

    /// Sphere of influence radius (Hill sphere approximation).
    ///
    /// `R_soi = a * (mu_body / (3 * mu_parent))^(1/3)`
    pub fn soi_km(&self, parent: &CelestialBody) -> f64 {
        let a = self.physical.semi_major_axis_km;
        if a <= 0.0 || self.mu_km3_s2 <= 0.0 || parent.mu_km3_s2 <= 0.0 {
            return 0.0;
        }
        a * (self.mu_km3_s2 / (3.0 * parent.mu_km3_s2)).cbrt()
    }

    /// Minimum safe flyby periapsis (radius + min flyby altitude).
    pub fn min_flyby_radius_km(&self) -> f64 {
        self.radius_km + self.physical.min_flyby_altitude_km
    }

    /// Visual spin angle at an epoch (radians).
    ///
    /// Computes the ECLIPJ2000 → IAU body-fixed rotation via SPICE and
    /// extracts the principal spin angle.  Returns `None` if this body has
    /// no PCK/frame coverage.
    pub fn spin_angle_at(&self, epoch_et: f64, ctx: &Context<'_>) -> Option<f64> {
        let frame = format!("IAU_{}", self.name.to_uppercase());
        let spice = ctx.spice();
        let rot = spice
            .validate_body_fixed_frame(&self.key)
            .and_then(|validated| spice.pxform("ECLIPJ2000", &validated, epoch_et))
            .or_else(|_| spice.pxform("ECLIPJ2000", &frame, epoch_et))
            .ok()?;
        Some(spin_angle_from_pxform(&rot))
    }
}

// ---------------------------------------------------------------------------
// MultiBodyStates — result of a batch multi-body query
// ---------------------------------------------------------------------------

/// Result of a multi-body batch SPICE query.
///
/// Stores states in a flat `Vec<f64>` for cache-friendly access and
/// zero-copy NumPy exposure.  Layout: `[body_0_time_0 (6 floats), body_0_time_1, ...,
/// body_1_time_0, ...]`.
#[derive(Debug, Clone)]
pub struct MultiBodyStates {
    pub body_names: Vec<String>,
    pub times: Vec<f64>,
    pub states_flat: Vec<f64>,
    pub n_bodies: usize,
    pub n_times: usize,
}

impl MultiBodyStates {
    /// Full state slice for a single body: `&[f64]` of length `n_times * 6`.
    pub fn body_states(&self, name: &str) -> Option<&[f64]> {
        let idx = self.body_index(name)?;
        let start = idx * self.n_times * 6;
        let end = start + self.n_times * 6;
        Some(&self.states_flat[start..end])
    }

    /// Position of body at time index: `[x, y, z]`.
    pub fn body_position_at(&self, name: &str, time_idx: usize) -> Option<[f64; 3]> {
        if time_idx >= self.n_times {
            return None;
        }
        let body_idx = self.body_index(name)?;
        let offset = (body_idx * self.n_times + time_idx) * 6;
        Some([
            self.states_flat[offset],
            self.states_flat[offset + 1],
            self.states_flat[offset + 2],
        ])
    }

    /// Full state at time index: `[x, y, z, vx, vy, vz]`.
    pub fn body_state_at(&self, name: &str, time_idx: usize) -> Option<[f64; 6]> {
        if time_idx >= self.n_times {
            return None;
        }
        let body_idx = self.body_index(name)?;
        let offset = (body_idx * self.n_times + time_idx) * 6;
        let mut s = [0.0; 6];
        s.copy_from_slice(&self.states_flat[offset..offset + 6]);
        Some(s)
    }

    fn body_index(&self, name: &str) -> Option<usize> {
        let lower = name.to_ascii_lowercase();
        self.body_names
            .iter()
            .position(|n| n.to_ascii_lowercase() == lower)
    }
}

// ---------------------------------------------------------------------------
// BodyRegistry
// ---------------------------------------------------------------------------

static GLOBAL_BODY_REGISTRY: OnceLock<BodyRegistry> = OnceLock::new();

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
    bodies: HashMap<String, CelestialBody>,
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

    /// Register a body. Overwrites any existing body with the same key.
    pub fn register(&mut self, body: CelestialBody) {
        self.bodies.insert(body.key.clone(), body);
    }

    /// Case-insensitive lookup by catalog key.
    pub fn get(&self, name: &str) -> Option<&CelestialBody> {
        self.bodies.get(&name.to_ascii_lowercase())
    }

    /// Number of registered bodies.
    pub fn len(&self) -> usize {
        self.bodies.len()
    }

    pub fn is_empty(&self) -> bool {
        self.bodies.is_empty()
    }

    /// All registered body keys.
    pub fn keys(&self) -> Vec<&str> {
        self.bodies.keys().map(|s| s.as_str()).collect()
    }

    /// Multi-body batch query — single set of SPICE calls for all bodies × all times.
    ///
    /// Acquires the SPICE lock once per body (via `spkezr_batch`) rather than
    /// once per body × time.
    pub fn states_for_bodies(
        &self,
        names: &[&str],
        epochs: &[f64],
        observer: &str,
        frame: &str,
        ctx: &Context<'_>,
    ) -> LeibnizResult<MultiBodyStates> {
        let observer_body = self.get(observer).ok_or_else(|| {
            LeibnizError::validation(format!("Unknown observer body: '{observer}'"))
        })?;
        let observer_id = observer_body.naif_id.to_string();
        let n_times = epochs.len();
        let n_bodies = names.len();
        let mut states_flat = Vec::with_capacity(n_bodies * n_times * 6);
        let mut body_names = Vec::with_capacity(n_bodies);

        for &name in names {
            let body = self
                .get(name)
                .ok_or_else(|| LeibnizError::validation(format!("Unknown body: '{name}'")))?;
            body_names.push(body.key.clone());

            if body.naif_id == observer_body.naif_id {
                states_flat.extend(std::iter::repeat_n(0.0, n_times * 6));
            } else {
                let batch = ctx.spice().spkezr_batch(
                    &body.naif_id.to_string(),
                    epochs,
                    frame,
                    "NONE",
                    &observer_id,
                )?;
                for st in &batch {
                    states_flat.extend_from_slice(st);
                }
            }
        }

        Ok(MultiBodyStates {
            body_names,
            times: epochs.to_vec(),
            states_flat,
            n_bodies,
            n_times,
        })
    }

    /// Resolve SOI for a body by looking up its orbital parent in the registry.
    pub fn soi_km(&self, name: &str) -> f64 {
        let body = match self.get(name) {
            Some(b) => b,
            None => return 0.0,
        };
        let parent_key = match &body.physical.orbital_parent_key {
            Some(k) => k.as_str(),
            None => return 0.0,
        };
        let parent = match self.get(parent_key) {
            Some(p) => p,
            None => return 0.0,
        };
        body.soi_km(parent)
    }

    /// Infer the central body for a Lambert arc between two bodies.
    ///
    /// Mirrors Python's `infer_central_body()` logic:
    /// - Planets orbiting the Sun → "sun"
    /// - Planet + satellite → the planet
    /// - Co-orbiting satellites → their shared parent
    pub fn infer_central_body(&self, departure: &str, arrival: &str) -> String {
        let dep = departure.to_ascii_lowercase();
        let arr = arrival.to_ascii_lowercase();

        if dep == arr || dep == "sun" || arr == "sun" {
            return "sun".to_string();
        }

        let d = match self.get(&dep) {
            Some(b) => b,
            None => return "sun".to_string(),
        };
        let a = match self.get(&arr) {
            Some(b) => b,
            None => return "sun".to_string(),
        };

        // One is the parent of the other
        if a.physical.orbital_parent_key.as_deref() == Some(&dep) {
            return dep;
        }
        if d.physical.orbital_parent_key.as_deref() == Some(&arr) {
            return arr;
        }

        // Shared non-Sun parent
        if let (Some(p_d), Some(p_a)) = (
            &d.physical.orbital_parent_key,
            &a.physical.orbital_parent_key,
        ) {
            if p_d == p_a && p_d != "sun" {
                return p_d.clone();
            }
        }

        "sun".to_string()
    }

    /// Build `BodyEphemerisTable` metadata (mu, radius, flyby altitude) for
    /// named bodies without time-series data.
    pub fn build_ephemeris_tables_from_bodies(&self, names: &[&str]) -> Vec<BodyEphemerisTable> {
        names
            .iter()
            .filter_map(|&name| {
                let body = self.get(name)?;
                Some(BodyEphemerisTable {
                    body_id: body.key.clone(),
                    mu: body.mu_km3_s2,
                    radius_km: body.radius_km,
                    soi_radius_km: self.soi_km(name),
                    min_flyby_altitude_km: body.physical.min_flyby_altitude_km,
                    times: Vec::new(),
                    positions: Vec::new(),
                    velocities: Vec::new(),
                })
            })
            .collect()
    }

    /// Build fully-populated `BodyEphemerisTable`s with SPICE state queries.
    ///
    /// Each table contains positions/velocities at `sample_times` relative to
    /// `observer` in `frame`.
    pub fn build_ephemeris_tables(
        &self,
        names: &[&str],
        sample_times: &[f64],
        observer: &str,
        frame: &str,
        ctx: &Context<'_>,
    ) -> LeibnizResult<Vec<BodyEphemerisTable>> {
        let observer_body = self.get(observer).ok_or_else(|| {
            LeibnizError::validation(format!("Unknown observer body: '{observer}'"))
        })?;
        let observer_id = observer_body.naif_id.to_string();

        let mut tables = Vec::with_capacity(names.len());
        for &name in names {
            let body = self
                .get(name)
                .ok_or_else(|| LeibnizError::validation(format!("Unknown body: '{name}'")))?;

            let (positions, velocities) = if body.naif_id == observer_body.naif_id {
                (
                    vec![0.0; sample_times.len() * 3],
                    vec![0.0; sample_times.len() * 3],
                )
            } else {
                let states = ctx.spice().spkezr_batch(
                    &body.naif_id.to_string(),
                    sample_times,
                    frame,
                    "NONE",
                    &observer_id,
                )?;
                let mut positions = Vec::with_capacity(states.len() * 3);
                let mut velocities = Vec::with_capacity(states.len() * 3);
                for st in &states {
                    positions.extend_from_slice(&st[..3]);
                    velocities.extend_from_slice(&st[3..]);
                }
                (positions, velocities)
            };

            tables.push(BodyEphemerisTable {
                body_id: body.key.clone(),
                mu: body.mu_km3_s2,
                radius_km: body.radius_km,
                soi_radius_km: self.soi_km(name),
                min_flyby_altitude_km: body.physical.min_flyby_altitude_km,
                times: sample_times.to_vec(),
                positions,
                velocities,
            });
        }
        Ok(tables)
    }

    /// Build a [`FrameBundle`] by querying SPICE for body states at the given
    /// epochs.  Each body's state is retrieved relative to the Sun in
    /// ECLIPJ2000, matching the convention used by the frame-transform engine.
    pub fn build_frame_bundle(
        &self,
        names: &[&str],
        epochs: &[f64],
        ctx: &Context<'_>,
    ) -> LeibnizResult<crate::frames::FrameBundle> {
        let sun = self
            .get("sun")
            .ok_or_else(|| LeibnizError::validation("sun not found in body registry"))?;
        let sun_id = sun.naif_id.to_string();

        let mut bodies = Vec::with_capacity(names.len());
        for &name in names {
            let body = self
                .get(name)
                .ok_or_else(|| LeibnizError::validation(format!("Unknown body: '{name}'")))?;

            let (positions, velocities) = if body.naif_id == sun.naif_id {
                let zeros_pos = vec![[0.0; 3]; epochs.len()];
                let zeros_vel = vec![[0.0; 3]; epochs.len()];
                (zeros_pos, zeros_vel)
            } else {
                let states = ctx.spice().spkezr_batch(
                    &body.naif_id.to_string(),
                    epochs,
                    "ECLIPJ2000",
                    "NONE",
                    &sun_id,
                )?;
                let mut pos = Vec::with_capacity(states.len());
                let mut vel = Vec::with_capacity(states.len());
                for s in &states {
                    pos.push([s[0], s[1], s[2]]);
                    vel.push([s[3], s[4], s[5]]);
                }
                (pos, vel)
            };

            bodies.push(crate::frames::FrameBody {
                name: body.key.clone(),
                positions,
                velocities: Some(velocities),
            });
        }
        crate::frames::FrameBundle::new(bodies)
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

    fn test_registry() -> BodyRegistry {
        BodyRegistry::default_solar_system()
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
        assert_eq!(moon.physical.orbital_parent_key.as_deref(), Some("earth"));
    }

    #[test]
    fn soi_earth() {
        let reg = test_registry();
        let soi = reg.soi_km("earth");
        // Hill sphere: a*(mu/(3*mu_parent))^(1/3) ≈ 1,496,000 km
        // Matches Python's LeibnizBody.soi_km exactly.
        assert!(soi > 1_400_000.0 && soi < 1_600_000.0, "Earth SOI = {soi}");
    }

    #[test]
    fn soi_sun_is_zero() {
        let reg = test_registry();
        // Sun has no parent, SOI should be 0
        assert_eq!(reg.soi_km("sun"), 0.0);
    }

    #[test]
    fn infer_central_body_planet_to_planet() {
        let reg = test_registry();
        assert_eq!(reg.infer_central_body("earth", "mars"), "sun");
    }

    #[test]
    fn infer_central_body_planet_to_moon() {
        let reg = test_registry();
        assert_eq!(reg.infer_central_body("earth", "moon"), "earth");
        assert_eq!(reg.infer_central_body("moon", "earth"), "earth");
    }

    #[test]
    fn infer_central_body_co_orbiting_moons() {
        let reg = test_registry();
        assert_eq!(reg.infer_central_body("io", "europa"), "jupiter");
    }

    #[test]
    fn register_custom_body() {
        let mut reg = test_registry();
        let custom = CelestialBody {
            key: "my_asteroid".to_string(),
            name: "My Asteroid".to_string(),
            naif_id: 9999999,
            mu_km3_s2: 1.0,
            radius_km: 10.0,
            physical: BodyPhysicalData {
                semi_major_axis_km: 414_010_000.0,
                orbital_parent_key: Some("sun".to_string()),
                ..Default::default()
            },
        };
        reg.register(custom);
        assert!(reg.get("my_asteroid").is_some());
        assert_eq!(reg.get("my_asteroid").unwrap().naif_id, 9999999);
    }

    #[test]
    fn multi_body_states_indexing() {
        // Synthetic test data: 2 bodies, 3 times, 6 components each
        let states = MultiBodyStates {
            body_names: vec!["earth".to_string(), "mars".to_string()],
            times: vec![0.0, 1.0, 2.0],
            states_flat: vec![
                // Earth: 3 states of [1,2,3,4,5,6], [7,8,9,10,11,12], [13,14,15,16,17,18]
                1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0, 11.0, 12.0, 13.0, 14.0, 15.0,
                16.0, 17.0, 18.0, // Mars: 3 states
                100.0, 200.0, 300.0, 400.0, 500.0, 600.0, 700.0, 800.0, 900.0, 1000.0, 1100.0,
                1200.0, 1300.0, 1400.0, 1500.0, 1600.0, 1700.0, 1800.0,
            ],
            n_bodies: 2,
            n_times: 3,
        };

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
    fn global_registry_returns_same_instance() {
        let r1 = global_body_registry();
        let r2 = global_body_registry();
        // Same pointer — singleton
        assert!(std::ptr::eq(r1, r2));
        assert!(r1.get("earth").is_some());
    }

    #[test]
    fn build_ephemeris_tables_from_bodies_structure() {
        let reg = test_registry();
        let names = &["earth", "mars"];
        let tables = reg.build_ephemeris_tables_from_bodies(names);
        assert_eq!(tables.len(), 2);
        assert_eq!(tables[0].body_id, "earth");
        assert!((tables[0].mu - 398600.435507).abs() < 1e-3);
        assert!((tables[0].radius_km - 6378.137).abs() < 1e-3);
        assert!((tables[0].min_flyby_altitude_km - 200.0).abs() < 1e-3);
        assert_eq!(tables[1].body_id, "mars");
    }
}
