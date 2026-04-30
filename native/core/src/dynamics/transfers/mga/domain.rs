use crate::runtime::units::AltitudeKm;

/// Mission-mode objective definitions aligned with the GTOP reference.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MgaMissionMode {
    OrbitInsertion,
    TotalDvOrbitInsertion,
    Rendezvous,
    TotalDvRendezvous,
    AsteroidTarget,
    TimeToAus,
}

impl MgaMissionMode {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::OrbitInsertion => "orbit_insertion",
            Self::TotalDvOrbitInsertion => "total_dv_orbit_insertion",
            Self::Rendezvous => "rendezvous",
            Self::TotalDvRendezvous => "total_dv_rendezvous",
            Self::AsteroidTarget => "asteroid_target",
            Self::TimeToAus => "time2aus",
        }
    }

    pub fn parse(value: &str) -> Option<Self> {
        match value.trim().to_ascii_lowercase().as_str() {
            "orbit_insertion" | "insertion" => Some(Self::OrbitInsertion),
            "total_dv_orbit_insertion" | "total_insertion" | "total" => {
                Some(Self::TotalDvOrbitInsertion)
            }
            "rendezvous" | "rndv" => Some(Self::Rendezvous),
            "total_dv_rendezvous" | "total_rendezvous" | "total_rndv" => {
                Some(Self::TotalDvRendezvous)
            }
            "asteroid_target" | "asteroid" => Some(Self::AsteroidTarget),
            "time2aus" | "time_to_aus" | "sagas" => Some(Self::TimeToAus),
            _ => None,
        }
    }
}

/// Trajectory transcription model.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MgaTrajectoryModel {
    Mgadsm,
    Mga,
}

impl MgaTrajectoryModel {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Mgadsm => "mgadsm",
            Self::Mga => "mga",
        }
    }

    pub fn parse(value: &str) -> Option<Self> {
        match value.trim().to_ascii_lowercase().as_str() {
            "mgadsm" | "mga_dsm" => Some(Self::Mgadsm),
            "mga" | "plain_mga" | "normal_mga" => Some(Self::Mga),
            _ => None,
        }
    }
}

/// Options for MGA-family optimization.
#[derive(Debug, Clone)]
pub struct MgaOptimizeOptions {
    /// Trajectory transcription model.
    pub trajectory_model: MgaTrajectoryModel,
    /// Mission objective definition.
    pub mission_mode: MgaMissionMode,
    /// Departure parking orbit altitude (km), used for reporting.
    pub departure_altitude_km: AltitudeKm,
    /// Arrival capture orbit altitude above the surface (km).
    pub arrival_altitude_km: AltitudeKm,
    /// Arrival capture-orbit eccentricity for insertion modes.
    pub arrival_eccentricity: f64,
    /// Gravitational parameter of the central body (km^3/s^2).
    pub mu_central: f64,
}

impl Default for MgaOptimizeOptions {
    fn default() -> Self {
        Self {
            trajectory_model: MgaTrajectoryModel::Mgadsm,
            mission_mode: MgaMissionMode::TotalDvOrbitInsertion,
            departure_altitude_km: AltitudeKm::new(200.0),
            arrival_altitude_km: AltitudeKm::new(300.0),
            arrival_eccentricity: 0.0,
            mu_central: 132_712_440_041.94,
        }
    }
}
