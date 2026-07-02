use crate::{
    environment::bodies::CelestialBody,
    runtime::{
        context::Context,
        errors::{LeibnizError, LeibnizResult},
    },
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Cr3bpSystemId {
    EarthMoon,
    SunEarth,
    SunMars,
    SunVenus,
    SunMercury,
    SunJupiter,
    SunSaturn,
    JupiterIo,
    JupiterEuropa,
    JupiterGanymede,
    JupiterCallisto,
    SaturnTitan,
    SaturnEnceladus,
    SunPluto,
}

impl Cr3bpSystemId {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::EarthMoon => "earth_moon",
            Self::SunEarth => "sun_earth",
            Self::SunMars => "sun_mars",
            Self::SunVenus => "sun_venus",
            Self::SunMercury => "sun_mercury",
            Self::SunJupiter => "sun_jupiter",
            Self::SunSaturn => "sun_saturn",
            Self::JupiterIo => "jupiter_io",
            Self::JupiterEuropa => "jupiter_europa",
            Self::JupiterGanymede => "jupiter_ganymede",
            Self::JupiterCallisto => "jupiter_callisto",
            Self::SaturnTitan => "saturn_titan",
            Self::SaturnEnceladus => "saturn_enceladus",
            Self::SunPluto => "sun_pluto",
        }
    }

    pub fn descriptor(self) -> &'static Cr3bpSystemDescriptor {
        Cr3bpSystemRegistry::descriptor(self)
    }

    pub fn parse(value: &str) -> Option<Self> {
        let normalized = normalize_system_id(value);
        Cr3bpSystemRegistry::registry()
            .iter()
            .find(|system| system.id.as_str() == normalized)
            .map(|system| system.id)
    }

    pub fn supported_ids() -> Vec<&'static str> {
        Cr3bpSystemRegistry::registry()
            .iter()
            .map(|system| system.id.as_str())
            .collect()
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Cr3bpSystemDescriptor {
    pub id: Cr3bpSystemId,
    pub primary: &'static str,
    pub secondary: &'static str,
    pub mu_primary: f64,
    pub mu_secondary: f64,
    pub mu: f64,
    pub distance_scale_km: f64,
}

impl Cr3bpSystemDescriptor {
    /// Look up a known CR3BP system by primary and secondary body names.
    /// Returns `None` if the pair doesn't match any registered system.
    pub fn find_by_bodies(
        primary: &str,
        secondary: &str,
    ) -> Option<&'static Cr3bpSystemDescriptor> {
        let p = primary.trim().to_ascii_lowercase();
        let s = secondary.trim().to_ascii_lowercase();
        Cr3bpSystemRegistry::registry()
            .iter()
            .find(|d| d.primary == p && d.secondary == s)
    }

    pub fn mu_total(self) -> f64 {
        self.mu_primary + self.mu_secondary
    }

    pub fn mean_motion(self) -> f64 {
        (self.mu_total() / self.distance_scale_km.powi(3)).sqrt()
    }

    pub fn time_scale_s(self) -> f64 {
        1.0 / self.mean_motion()
    }

    pub fn velocity_scale_km_s(self) -> f64 {
        self.distance_scale_km * self.mean_motion()
    }
}

const fn mu(primary_mu: f64, secondary_mu: f64) -> f64 {
    secondary_mu / (primary_mu + secondary_mu)
}

/// A CR3BP system with owned data for both named and dynamic systems.
#[derive(Debug, Clone, PartialEq)]
pub struct Cr3bpDynamicSystem {
    pub named_id: Option<Cr3bpSystemId>,
    pub primary: String,
    pub secondary: String,
    pub mu_primary: f64,
    pub mu_secondary: f64,
    pub mu: f64,
    pub distance_scale_km: f64,
}

impl Cr3bpDynamicSystem {
    pub fn named(value: &str) -> LeibnizResult<Self> {
        Ok(Self::from_static(&Cr3bpSystemRegistry::named(value)?))
    }

    pub fn new(
        primary: impl Into<String>,
        secondary: impl Into<String>,
        mu_primary: f64,
        mu_secondary: f64,
        distance_scale_km: f64,
    ) -> LeibnizResult<Self> {
        let primary = normalize_body_name(primary.into())?;
        let secondary = normalize_body_name(secondary.into())?;
        if primary == secondary {
            return Err(LeibnizError::validation(
                "CR3BP dynamic systems require distinct primary and secondary bodies",
            ));
        }
        if !mu_primary.is_finite() || mu_primary <= 0.0 {
            return Err(LeibnizError::validation(
                "CR3BP dynamic system mu_primary must be finite and > 0",
            ));
        }
        if !mu_secondary.is_finite() || mu_secondary <= 0.0 {
            return Err(LeibnizError::validation(
                "CR3BP dynamic system mu_secondary must be finite and > 0",
            ));
        }
        if !distance_scale_km.is_finite() || distance_scale_km <= 0.0 {
            return Err(LeibnizError::validation(
                "CR3BP dynamic system distance_scale_km must be finite and > 0",
            ));
        }
        let mu_total = mu_primary + mu_secondary;
        let mu = mu_secondary / mu_total;
        if !mu.is_finite() || mu <= 0.0 || mu >= 1.0 {
            return Err(LeibnizError::validation(
                "CR3BP dynamic system mass ratio must be finite and in the open interval (0, 1)",
            ));
        }
        Ok(Self {
            named_id: None,
            primary,
            secondary,
            mu_primary,
            mu_secondary,
            mu,
            distance_scale_km,
        })
    }

    pub fn from_static(desc: &Cr3bpSystemDescriptor) -> Self {
        Self {
            named_id: Some(desc.id),
            primary: desc.primary.to_string(),
            secondary: desc.secondary.to_string(),
            mu_primary: desc.mu_primary,
            mu_secondary: desc.mu_secondary,
            mu: desc.mu,
            distance_scale_km: desc.distance_scale_km,
        }
    }

    /// Builds a dynamic CR3BP system from two celestial bodies.
    ///
    /// # Errors
    ///
    /// Returns [`LeibnizError::validation`] if the body masses or distance
    /// violate the CR3BP preconditions enforced by [`Cr3bpDynamicSystem::new`]
    /// (e.g. a secondary whose `mu` is not strictly less than the primary's,
    /// yielding a mass ratio outside the open interval `(0, 1)`).
    pub fn from_bodies(
        primary: &CelestialBody,
        secondary: &CelestialBody,
        distance_km: f64,
    ) -> LeibnizResult<Self> {
        Self::new(
            primary.key.clone(),
            secondary.key.clone(),
            primary.mu_km3_s2,
            secondary.mu_km3_s2,
            distance_km,
        )
    }

    pub fn from_registry(
        primary_name: &str,
        secondary_name: &str,
        ctx: &Context<'_>,
    ) -> LeibnizResult<Self> {
        if let Some(desc) = Cr3bpSystemDescriptor::find_by_bodies(primary_name, secondary_name) {
            return Ok(Self::from_static(desc));
        }

        let registry = ctx.bodies();
        let primary = registry.get(primary_name).ok_or_else(|| {
            LeibnizError::validation(format!("Unknown primary body: '{primary_name}'"))
        })?;
        let secondary = registry.get(secondary_name).ok_or_else(|| {
            LeibnizError::validation(format!("Unknown secondary body: '{secondary_name}'"))
        })?;
        let distance = secondary.physical.semi_major_axis_km;
        if distance <= 0.0 {
            return Err(LeibnizError::validation(format!(
                "Secondary body '{}' has no semi_major_axis_km for CR3BP distance scale",
                secondary_name
            )));
        }
        Self::from_bodies(primary, secondary, distance)
    }

    pub fn key(&self) -> String {
        self.named_id
            .map(|id| id.as_str().to_string())
            .unwrap_or_else(|| format!("{}_{}", self.primary, self.secondary))
    }

    pub fn frame_name(&self) -> String {
        format!("{}_ROT", self.key().to_ascii_uppercase())
    }

    pub fn descriptor(&self) -> Option<&'static Cr3bpSystemDescriptor> {
        self.named_id.map(Cr3bpSystemRegistry::descriptor)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        Self::new(
            self.primary.clone(),
            self.secondary.clone(),
            self.mu_primary,
            self.mu_secondary,
            self.distance_scale_km,
        )
        .map(|_| ())
    }

    pub fn mu_total(&self) -> f64 {
        self.mu_primary + self.mu_secondary
    }

    pub fn mean_motion(&self) -> f64 {
        (self.mu_total() / self.distance_scale_km.powi(3)).sqrt()
    }

    pub fn time_scale_s(&self) -> f64 {
        1.0 / self.mean_motion()
    }

    pub fn velocity_scale_km_s(&self) -> f64 {
        self.distance_scale_km * self.mean_motion()
    }
}

fn normalize_body_name(value: String) -> LeibnizResult<String> {
    let normalized = value.trim().to_ascii_lowercase();
    if normalized.is_empty() {
        return Err(LeibnizError::validation(
            "CR3BP body names must be non-empty",
        ));
    }
    Ok(normalized)
}

pub struct Cr3bpSystemRegistry;

impl Cr3bpSystemRegistry {
    const DESCRIPTORS: [Cr3bpSystemDescriptor; 14] = [
        Cr3bpSystemDescriptor {
            id: Cr3bpSystemId::EarthMoon,
            primary: "earth",
            secondary: "moon",
            mu_primary: 398600.435507,
            mu_secondary: 4902.800066,
            mu: 0.012150585609624,
            distance_scale_km: 384400.0,
        },
        Cr3bpSystemDescriptor {
            id: Cr3bpSystemId::SunEarth,
            primary: "sun",
            secondary: "earth",
            mu_primary: 132712440041.94,
            mu_secondary: 398600.435507,
            mu: mu(132712440041.94, 398600.435507),
            distance_scale_km: 149597870.7,
        },
        Cr3bpSystemDescriptor {
            id: Cr3bpSystemId::SunMars,
            primary: "sun",
            secondary: "mars",
            mu_primary: 132712440041.94,
            mu_secondary: 42828.375816,
            mu: mu(132712440041.94, 42828.375816),
            distance_scale_km: 227939200.0,
        },
        Cr3bpSystemDescriptor {
            id: Cr3bpSystemId::SunVenus,
            primary: "sun",
            secondary: "venus",
            mu_primary: 132712440041.94,
            mu_secondary: 324858.592,
            mu: mu(132712440041.94, 324858.592),
            distance_scale_km: 108208000.0,
        },
        Cr3bpSystemDescriptor {
            id: Cr3bpSystemId::SunMercury,
            primary: "sun",
            secondary: "mercury",
            mu_primary: 132712440041.94,
            mu_secondary: 22031.868551,
            mu: mu(132712440041.94, 22031.868551),
            distance_scale_km: 57909050.0,
        },
        Cr3bpSystemDescriptor {
            id: Cr3bpSystemId::SunJupiter,
            primary: "sun",
            secondary: "jupiter",
            mu_primary: 132712440041.94,
            mu_secondary: 126686531.9003704,
            mu: mu(132712440041.94, 126686531.9003704),
            distance_scale_km: 778479000.0,
        },
        Cr3bpSystemDescriptor {
            id: Cr3bpSystemId::SunSaturn,
            primary: "sun",
            secondary: "saturn",
            mu_primary: 132712440041.94,
            mu_secondary: 37931206.23436167,
            mu: mu(132712440041.94, 37931206.23436167),
            distance_scale_km: 1432090000.0,
        },
        Cr3bpSystemDescriptor {
            id: Cr3bpSystemId::JupiterIo,
            primary: "jupiter",
            secondary: "io",
            mu_primary: 126686531.9003704,
            mu_secondary: 5959.915466180539,
            mu: mu(126686531.9003704, 5959.915466180539),
            distance_scale_km: 421700.0,
        },
        Cr3bpSystemDescriptor {
            id: Cr3bpSystemId::JupiterEuropa,
            primary: "jupiter",
            secondary: "europa",
            mu_primary: 126686531.9003704,
            mu_secondary: 3202.712099607295,
            mu: mu(126686531.9003704, 3202.712099607295),
            distance_scale_km: 671100.0,
        },
        Cr3bpSystemDescriptor {
            id: Cr3bpSystemId::JupiterGanymede,
            primary: "jupiter",
            secondary: "ganymede",
            mu_primary: 126686531.9003704,
            mu_secondary: 9887.832752719638,
            mu: mu(126686531.9003704, 9887.832752719638),
            distance_scale_km: 1070400.0,
        },
        Cr3bpSystemDescriptor {
            id: Cr3bpSystemId::JupiterCallisto,
            primary: "jupiter",
            secondary: "callisto",
            mu_primary: 126686531.9003704,
            mu_secondary: 7179.283402579837,
            mu: mu(126686531.9003704, 7179.283402579837),
            distance_scale_km: 1882700.0,
        },
        Cr3bpSystemDescriptor {
            id: Cr3bpSystemId::SaturnTitan,
            primary: "saturn",
            secondary: "titan",
            mu_primary: 37931206.23436167,
            mu_secondary: 8978.137095521046,
            mu: mu(37931206.23436167, 8978.137095521046),
            distance_scale_km: 1221870.0,
        },
        Cr3bpSystemDescriptor {
            id: Cr3bpSystemId::SaturnEnceladus,
            primary: "saturn",
            secondary: "enceladus",
            mu_primary: 37931206.23436167,
            mu_secondary: 7.210366688598896,
            mu: mu(37931206.23436167, 7.210366688598896),
            distance_scale_km: 237948.0,
        },
        Cr3bpSystemDescriptor {
            id: Cr3bpSystemId::SunPluto,
            primary: "sun",
            secondary: "pluto",
            mu_primary: 132712440041.94,
            mu_secondary: 869.6138177608748,
            mu: mu(132712440041.94, 869.6138177608748),
            distance_scale_km: 5906380000.0,
        },
    ];

    fn registry() -> &'static [Cr3bpSystemDescriptor] {
        &Self::DESCRIPTORS
    }

    pub fn descriptors() -> Vec<Cr3bpSystemDescriptor> {
        Self::registry().to_vec()
    }

    pub fn descriptor(id: Cr3bpSystemId) -> &'static Cr3bpSystemDescriptor {
        Self::registry()
            .iter()
            .find(|descriptor| descriptor.id == id)
            .expect("descriptor must exist for known CR3BP system id")
    }

    pub fn named(value: &str) -> LeibnizResult<Cr3bpSystemDescriptor> {
        let normalized = normalize_system_id(value);
        Cr3bpSystemId::parse(&normalized)
            .map(|id| *Self::descriptor(id))
            .ok_or_else(|| LeibnizError::validation(format!("unknown CR3BP system '{value}'")))
    }
}

fn normalize_system_id(value: &str) -> String {
    value.trim().to_ascii_lowercase()
}

pub fn list_named_systems() -> Vec<Cr3bpSystemDescriptor> {
    Cr3bpSystemRegistry::descriptors()
}

pub fn named_system(value: &str) -> LeibnizResult<Cr3bpSystemDescriptor> {
    Cr3bpSystemRegistry::named(value)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        environment::{bodies::BodyRegistry, spice::SpiceBackend},
        runtime::{context::Context, errors::LeibnizResult},
    };

    struct NullSpice;
    impl SpiceBackend for NullSpice {
        fn load_kernels(&self) -> LeibnizResult<()> {
            Ok(())
        }
        fn validate_body_fixed_frame(&self, body: &str) -> LeibnizResult<String> {
            Ok(format!("IAU_{}", body.to_uppercase()))
        }
        fn pxform(&self, _: &str, _: &str, _: f64) -> LeibnizResult<[[f64; 3]; 3]> {
            Ok([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        }
        fn sxform(&self, _: &str, _: &str, _: f64) -> LeibnizResult<[[f64; 6]; 6]> {
            let mut m = [[0.0f64; 6]; 6];
            for i in 0..6 {
                m[i][i] = 1.0;
            }
            Ok(m)
        }
        fn spkezr(&self, _: &str, _: f64, _: &str, _: &str, _: &str) -> LeibnizResult<[f64; 6]> {
            Ok([0.0; 6])
        }
    }

    fn test_ctx(registry: &BodyRegistry) -> Context<'_> {
        Context::new(&NullSpice, registry)
    }

    #[test]
    fn earth_moon_matches_expected_mu() {
        let system = named_system("earth_moon").unwrap();
        assert!((system.mu - 0.012150585609624).abs() < 1.0e-12);
        assert_eq!(system.primary, "earth");
        assert_eq!(system.secondary, "moon");
        assert!((system.time_scale_s() - 375190.2619188345).abs() < 1.0e-6);
    }

    #[test]
    fn registry_descriptor_matches_id_lookup() {
        let descriptor = Cr3bpSystemId::EarthMoon.descriptor();
        assert_eq!(descriptor.id, Cr3bpSystemId::EarthMoon);
        assert_eq!(descriptor.primary, "earth");
    }

    #[test]
    fn from_bodies_matches_hardcoded_earth_moon() {
        let registry = BodyRegistry::default_solar_system();
        let earth = registry.get("earth").unwrap();
        let moon = registry.get("moon").unwrap();
        let dynamic = Cr3bpDynamicSystem::from_bodies(earth, moon, 384400.0).unwrap();
        let hardcoded = named_system("earth_moon").unwrap();

        assert_eq!(dynamic.primary, hardcoded.primary);
        assert_eq!(dynamic.secondary, hardcoded.secondary);
        // mu is recomputed from f64 division; tiny discrepancy vs. the
        // hand-tuned hardcoded constant (~1e-9 relative)
        assert!((dynamic.mu - hardcoded.mu).abs() < 1e-8);
        assert!((dynamic.mu_primary - hardcoded.mu_primary).abs() < 1e-6);
        assert!((dynamic.mu_secondary - hardcoded.mu_secondary).abs() < 1e-6);
        assert!((dynamic.distance_scale_km - hardcoded.distance_scale_km).abs() < 1e-6);
    }

    #[test]
    fn from_registry_finds_known_system() {
        let registry = BodyRegistry::default_solar_system();
        let ctx = test_ctx(&registry);
        let system = Cr3bpDynamicSystem::from_registry("earth", "moon", &ctx).unwrap();
        assert_eq!(system.primary, "earth");
        assert_eq!(system.secondary, "moon");
        assert!((system.mu - 0.012150585609624).abs() < 1e-12);
        assert_eq!(system.named_id, Some(Cr3bpSystemId::EarthMoon));
    }

    #[test]
    fn from_registry_unknown_pair_uses_bodies() {
        let registry = BodyRegistry::default_solar_system();
        let ctx = test_ctx(&registry);
        let system = Cr3bpDynamicSystem::from_registry("mars", "phobos", &ctx).unwrap();
        assert_eq!(system.primary, "mars");
        assert_eq!(system.secondary, "phobos");
        assert!(system.mu > 0.0 && system.mu < 1.0);
        assert!((system.distance_scale_km - 9376.0).abs() < 1.0);
        assert_eq!(system.named_id, None);
    }
}
