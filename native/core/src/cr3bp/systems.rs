use crate::errors::{LeibnizError, LeibnizResult};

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
    pub mu: f64,
    pub distance_scale_km: f64,
}

const fn mu(primary_mu: f64, secondary_mu: f64) -> f64 {
    secondary_mu / (primary_mu + secondary_mu)
}

pub struct Cr3bpSystemRegistry;

impl Cr3bpSystemRegistry {
    const DESCRIPTORS: [Cr3bpSystemDescriptor; 14] = [
        Cr3bpSystemDescriptor {
            id: Cr3bpSystemId::EarthMoon,
            primary: "earth",
            secondary: "moon",
            mu: 0.012150585609624,
            distance_scale_km: 384400.0,
        },
        Cr3bpSystemDescriptor {
            id: Cr3bpSystemId::SunEarth,
            primary: "sun",
            secondary: "earth",
            mu: mu(132712440041.94, 398600.435507),
            distance_scale_km: 149597870.7,
        },
        Cr3bpSystemDescriptor {
            id: Cr3bpSystemId::SunMars,
            primary: "sun",
            secondary: "mars",
            mu: mu(132712440041.94, 42828.375816),
            distance_scale_km: 227939200.0,
        },
        Cr3bpSystemDescriptor {
            id: Cr3bpSystemId::SunVenus,
            primary: "sun",
            secondary: "venus",
            mu: mu(132712440041.94, 324858.592),
            distance_scale_km: 108208000.0,
        },
        Cr3bpSystemDescriptor {
            id: Cr3bpSystemId::SunMercury,
            primary: "sun",
            secondary: "mercury",
            mu: mu(132712440041.94, 22031.868551),
            distance_scale_km: 57909050.0,
        },
        Cr3bpSystemDescriptor {
            id: Cr3bpSystemId::SunJupiter,
            primary: "sun",
            secondary: "jupiter",
            mu: mu(132712440041.94, 126686531.9003704),
            distance_scale_km: 778479000.0,
        },
        Cr3bpSystemDescriptor {
            id: Cr3bpSystemId::SunSaturn,
            primary: "sun",
            secondary: "saturn",
            mu: mu(132712440041.94, 37931206.23436167),
            distance_scale_km: 1432090000.0,
        },
        Cr3bpSystemDescriptor {
            id: Cr3bpSystemId::JupiterIo,
            primary: "jupiter",
            secondary: "io",
            mu: mu(126686531.9003704, 5959.915466180539),
            distance_scale_km: 421700.0,
        },
        Cr3bpSystemDescriptor {
            id: Cr3bpSystemId::JupiterEuropa,
            primary: "jupiter",
            secondary: "europa",
            mu: mu(126686531.9003704, 3202.712099607295),
            distance_scale_km: 671100.0,
        },
        Cr3bpSystemDescriptor {
            id: Cr3bpSystemId::JupiterGanymede,
            primary: "jupiter",
            secondary: "ganymede",
            mu: mu(126686531.9003704, 9887.832752719638),
            distance_scale_km: 1070400.0,
        },
        Cr3bpSystemDescriptor {
            id: Cr3bpSystemId::JupiterCallisto,
            primary: "jupiter",
            secondary: "callisto",
            mu: mu(126686531.9003704, 7179.283402579837),
            distance_scale_km: 1882700.0,
        },
        Cr3bpSystemDescriptor {
            id: Cr3bpSystemId::SaturnTitan,
            primary: "saturn",
            secondary: "titan",
            mu: mu(37931206.23436167, 8978.137095521046),
            distance_scale_km: 1221870.0,
        },
        Cr3bpSystemDescriptor {
            id: Cr3bpSystemId::SaturnEnceladus,
            primary: "saturn",
            secondary: "enceladus",
            mu: mu(37931206.23436167, 7.210366688598896),
            distance_scale_km: 237948.0,
        },
        Cr3bpSystemDescriptor {
            id: Cr3bpSystemId::SunPluto,
            primary: "sun",
            secondary: "pluto",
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

    #[test]
    fn earth_moon_matches_expected_mu() {
        let system = named_system("earth_moon").unwrap();
        assert!((system.mu - 0.012150585609624).abs() < 1.0e-12);
        assert_eq!(system.primary, "earth");
        assert_eq!(system.secondary, "moon");
    }

    #[test]
    fn registry_descriptor_matches_id_lookup() {
        let descriptor = Cr3bpSystemId::EarthMoon.descriptor();
        assert_eq!(descriptor.id, Cr3bpSystemId::EarthMoon);
        assert_eq!(descriptor.primary, "earth");
    }
}
