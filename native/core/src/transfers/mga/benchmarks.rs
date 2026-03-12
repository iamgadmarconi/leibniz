use super::problem::{MgaCustomTargetSpec, MgaTimeToAusConfig};
use super::types::MgaMissionMode;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MgaBenchmarkEncoding {
    Direct,
    TandemFractionalTof,
}

#[derive(Debug, Clone)]
pub struct MgaBenchmarkSpec {
    pub id: &'static str,
    pub name: &'static str,
    pub sequence: Vec<&'static str>,
    pub mission_mode: MgaMissionMode,
    pub launch_window_mjd2000: [f64; 2],
    pub launch_vinf_bounds_kms: [f64; 2],
    pub tof_bounds_days_per_leg: Vec<[f64; 2]>,
    pub alpha_bounds_per_leg: Vec<[f64; 2]>,
    pub rp_bounds_per_flyby: Vec<[f64; 2]>,
    pub gamma_bounds_per_flyby: Vec<[f64; 2]>,
    pub arrival_altitude_km: f64,
    pub arrival_eccentricity: f64,
    pub custom_target: Option<MgaCustomTargetSpec>,
    pub time_to_aus: Option<MgaTimeToAusConfig>,
    pub encoding: MgaBenchmarkEncoding,
}

pub fn messenger() -> MgaBenchmarkSpec {
    MgaBenchmarkSpec {
        id: "messenger",
        name: "Messenger",
        sequence: vec!["earth", "earth", "venus", "venus", "mercury"],
        mission_mode: MgaMissionMode::TotalDvRendezvous,
        launch_window_mjd2000: [1000.0, 4000.0],
        launch_vinf_bounds_kms: [1.0, 5.0],
        tof_bounds_days_per_leg: vec![[200.0, 400.0], [30.0, 400.0], [30.0, 400.0], [30.0, 400.0]],
        alpha_bounds_per_leg: vec![[0.01, 0.99]; 4],
        rp_bounds_per_flyby: vec![[1.1, 6.0]; 3],
        gamma_bounds_per_flyby: vec![[-std::f64::consts::PI, std::f64::consts::PI]; 3],
        arrival_altitude_km: 300.0,
        arrival_eccentricity: 0.0,
        custom_target: None,
        time_to_aus: None,
        encoding: MgaBenchmarkEncoding::Direct,
    }
}

pub fn messenger_full() -> MgaBenchmarkSpec {
    MgaBenchmarkSpec {
        id: "messenger_full",
        name: "Messenger Full",
        sequence: vec!["earth", "venus", "venus", "mercury", "mercury", "mercury", "mercury"],
        mission_mode: MgaMissionMode::OrbitInsertion,
        launch_window_mjd2000: [1900.0, 2200.0],
        launch_vinf_bounds_kms: [3.0, 4.05],
        tof_bounds_days_per_leg: vec![
            [100.0, 500.0],
            [100.0, 500.0],
            [100.0, 500.0],
            [100.0, 500.0],
            [100.0, 500.0],
            [100.0, 550.0],
        ],
        alpha_bounds_per_leg: vec![[0.01, 0.99]; 6],
        rp_bounds_per_flyby: vec![[1.1, 6.0], [1.1, 6.0], [1.05, 6.0], [1.05, 6.0], [1.05, 6.0]],
        gamma_bounds_per_flyby: vec![[-std::f64::consts::PI, std::f64::consts::PI]; 5],
        arrival_altitude_km: 200.0,
        arrival_eccentricity: 0.704,
        custom_target: None,
        time_to_aus: None,
        encoding: MgaBenchmarkEncoding::Direct,
    }
}

pub fn cassini_2() -> MgaBenchmarkSpec {
    MgaBenchmarkSpec {
        id: "cassini_2",
        name: "Cassini 2",
        sequence: vec!["earth", "venus", "venus", "earth", "jupiter", "saturn"],
        mission_mode: MgaMissionMode::TotalDvRendezvous,
        launch_window_mjd2000: [-1000.0, 0.0],
        launch_vinf_bounds_kms: [3.0, 5.0],
        tof_bounds_days_per_leg: vec![
            [100.0, 400.0],
            [100.0, 500.0],
            [30.0, 300.0],
            [400.0, 1600.0],
            [800.0, 2200.0],
        ],
        alpha_bounds_per_leg: vec![[0.01, 0.9]; 5],
        rp_bounds_per_flyby: vec![[1.05, 6.0], [1.05, 6.0], [1.15, 6.5], [1.7, 291.0]],
        gamma_bounds_per_flyby: vec![[-std::f64::consts::PI, std::f64::consts::PI]; 4],
        arrival_altitude_km: 300.0,
        arrival_eccentricity: 0.0,
        custom_target: None,
        time_to_aus: None,
        encoding: MgaBenchmarkEncoding::Direct,
    }
}

pub fn rosetta() -> MgaBenchmarkSpec {
    MgaBenchmarkSpec {
        id: "rosetta",
        name: "Rosetta",
        sequence: vec!["earth", "earth", "mars", "earth", "earth", "custom_target"],
        mission_mode: MgaMissionMode::Rendezvous,
        launch_window_mjd2000: [1460.0, 1825.0],
        launch_vinf_bounds_kms: [3.0, 5.0],
        tof_bounds_days_per_leg: vec![
            [300.0, 500.0],
            [150.0, 800.0],
            [150.0, 800.0],
            [300.0, 800.0],
            [700.0, 1850.0],
        ],
        alpha_bounds_per_leg: vec![[0.01, 0.9]; 5],
        rp_bounds_per_flyby: vec![[1.05, 9.0]; 4],
        gamma_bounds_per_flyby: vec![[-std::f64::consts::PI, std::f64::consts::PI]; 4],
        arrival_altitude_km: 300.0,
        arrival_eccentricity: 0.0,
        custom_target: Some(MgaCustomTargetSpec {
            body_id: "custom_target".to_string(),
            keplerian: [3.50294972836275, 0.6319356, 7.12723, 50.92302, 11.36788, 0.0],
            epoch_et: 0.0,
            mu: 0.0,
            radius_km: 0.0,
            min_flyby_altitude_km: 0.0,
        }),
        time_to_aus: None,
        encoding: MgaBenchmarkEncoding::Direct,
    }
}

pub fn sagas() -> MgaBenchmarkSpec {
    MgaBenchmarkSpec {
        id: "sagas",
        name: "SAGAS",
        sequence: vec!["earth", "earth", "jupiter"],
        mission_mode: MgaMissionMode::TimeToAus,
        launch_window_mjd2000: [7000.0, 9100.0],
        launch_vinf_bounds_kms: [0.0, 7.0],
        tof_bounds_days_per_leg: vec![[50.0, 2000.0], [300.0, 2000.0]],
        alpha_bounds_per_leg: vec![[0.01, 0.9]; 2],
        rp_bounds_per_flyby: vec![[1.05, 7.0], [8.0, 500.0]],
        gamma_bounds_per_flyby: vec![[-std::f64::consts::PI, std::f64::consts::PI]; 2],
        arrival_altitude_km: 0.0,
        arrival_eccentricity: 0.0,
        custom_target: None,
        time_to_aus: Some(MgaTimeToAusConfig {
            au_distance: 50.0,
            dv_total_limit: 6.782,
            dv_onboard_limit: 1.782,
        }),
        encoding: MgaBenchmarkEncoding::Direct,
    }
}

pub fn tandem() -> MgaBenchmarkSpec {
    MgaBenchmarkSpec {
        id: "tandem",
        name: "TandEM",
        sequence: vec!["earth", "venus", "earth", "earth", "saturn"],
        mission_mode: MgaMissionMode::OrbitInsertion,
        launch_window_mjd2000: [5475.0, 9132.0],
        launch_vinf_bounds_kms: [2.50001, 4.9],
        tof_bounds_days_per_leg: vec![[20.0, 2500.0]; 4],
        alpha_bounds_per_leg: vec![[0.01, 0.99]; 4],
        rp_bounds_per_flyby: vec![[1.05, 10.0]; 3],
        gamma_bounds_per_flyby: vec![[-std::f64::consts::PI, std::f64::consts::PI]; 3],
        arrival_altitude_km: 20_000.0,
        arrival_eccentricity: 0.98531407996358,
        custom_target: None,
        time_to_aus: None,
        encoding: MgaBenchmarkEncoding::TandemFractionalTof,
    }
}

pub fn pagmo_benchmarks() -> Vec<MgaBenchmarkSpec> {
    vec![
        messenger(),
        messenger_full(),
        cassini_2(),
        rosetta(),
        sagas(),
        tandem(),
    ]
}
