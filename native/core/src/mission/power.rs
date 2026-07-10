//! Single home for spacecraft power hardware specs.
//!
//! FROZEN conventions: power in W, energy in Wh, areas in m^2;
//! efficiencies and the depth-of-discharge limit are dimensionless
//! fractions in the half-open interval (0, 1] (1.0 accepted, 0.0
//! rejected). The depth-of-discharge energy floor is single-homed in
//! [`BatterySpec::floor_wh`]: `floor_wh = capacity_wh * (1.0 -
//! depth_of_discharge_limit)` — consumers (`comms/simulation/power.rs`)
//! call that getter and never re-derive the formula. The
//! [`SolarArrayPointing::BodyFixedLvlh`] normal is expressed on LVLH
//! axes following the frozen M4 RSW triad (x radial, y along-track,
//! z orbit-normal). Time is TDB `et` seconds past J2000 at the
//! simulation boundary.
//!
//! Pure validated configuration data — no dynamics, no serde/PyO3.
//! Style follows `mission::attitude` / `mission::comms`: private fields,
//! `new(...) -> LeibnizResult<Self>` constructors that call `validate()`,
//! one getter per field.

use crate::{
    mission::attitude::validate_name,
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        validation::{require_non_negative_finite, require_positive_finite, require_unit_vec3},
    },
};

/// Validate a dimensionless fraction in the half-open interval (0, 1]:
/// finite, strictly above `0.0`, at most `1.0` (boundary `1.0` accepted).
fn validate_fraction_in_unit_interval(value: f64, what: &str) -> LeibnizResult<()> {
    if !value.is_finite() || value <= 0.0 || value > 1.0 {
        return Err(LeibnizError::validation(format!(
            "{what} must be finite, > 0, and <= 1, got {value}"
        )));
    }
    Ok(())
}

/// Solar-array pointing model: how the array normal is oriented.
///
/// The incidence evaluation math lives in `comms/simulation/power.rs`,
/// NOT here — this enum is pure configuration data.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SolarArrayPointing {
    /// Ideal sun tracking: incidence factor exactly 1.0 whenever sunlit.
    SunTracking,
    /// Array normal fixed in the LVLH frame (frozen M4 RSW triad:
    /// x radial, y along-track, z orbit-normal). Incidence factor =
    /// max(0, dot of the normal rotated to inertial with the
    /// spacecraft-to-sun unit vector).
    BodyFixedLvlh {
        /// Array normal, LVLH-frame unit vector (unit within 1e-9).
        normal_lvlh: [f64; 3],
    },
}

/// Solar array: collecting area, cell efficiency, pointing model.
#[derive(Debug, Clone, PartialEq)]
pub struct SolarArraySpec {
    area_m2: f64,
    cell_efficiency: f64,
    pointing: SolarArrayPointing,
}

impl SolarArraySpec {
    /// Build a validated solar-array spec.
    pub fn new(
        area_m2: f64,
        cell_efficiency: f64,
        pointing: SolarArrayPointing,
    ) -> LeibnizResult<Self> {
        let pointing = match pointing {
            SolarArrayPointing::SunTracking => SolarArrayPointing::SunTracking,
            SolarArrayPointing::BodyFixedLvlh { normal_lvlh } => {
                SolarArrayPointing::BodyFixedLvlh {
                    normal_lvlh: require_unit_vec3(normal_lvlh, "solar array normal_lvlh")?,
                }
            }
        };
        let spec = Self {
            area_m2,
            cell_efficiency,
            pointing,
        };
        spec.validate()?;
        Ok(spec)
    }

    /// Validate area, efficiency, and pointing.
    ///
    /// `area_m2` must be finite and strictly positive; `cell_efficiency`
    /// finite in (0, 1]; a [`SolarArrayPointing::BodyFixedLvlh`] normal
    /// must be a finite non-zero unit vector (1e-9 tolerance).
    pub fn validate(&self) -> LeibnizResult<()> {
        require_positive_finite(self.area_m2, "solar array area_m2")?;
        validate_fraction_in_unit_interval(self.cell_efficiency, "solar array cell_efficiency")?;
        match self.pointing {
            SolarArrayPointing::SunTracking => {}
            SolarArrayPointing::BodyFixedLvlh { normal_lvlh } => {
                require_unit_vec3(normal_lvlh, "solar array normal_lvlh")?;
            }
        }
        Ok(())
    }

    /// Collecting area, m^2.
    pub fn area_m2(&self) -> f64 {
        self.area_m2
    }

    /// Cell efficiency, dimensionless fraction.
    pub fn cell_efficiency(&self) -> f64 {
        self.cell_efficiency
    }

    /// Pointing model.
    pub fn pointing(&self) -> SolarArrayPointing {
        self.pointing
    }
}

/// Battery: capacity, depth-of-discharge limit, charge/discharge
/// efficiencies.
#[derive(Debug, Clone, PartialEq)]
pub struct BatterySpec {
    capacity_wh: f64,
    depth_of_discharge_limit: f64,
    charge_efficiency: f64,
    discharge_efficiency: f64,
}

impl BatterySpec {
    /// Build a validated battery spec.
    pub fn new(
        capacity_wh: f64,
        depth_of_discharge_limit: f64,
        charge_efficiency: f64,
        discharge_efficiency: f64,
    ) -> LeibnizResult<Self> {
        let spec = Self {
            capacity_wh,
            depth_of_discharge_limit,
            charge_efficiency,
            discharge_efficiency,
        };
        spec.validate()?;
        Ok(spec)
    }

    /// Validate capacity, DoD limit, and efficiencies.
    ///
    /// `capacity_wh` must be finite and strictly positive; the
    /// depth-of-discharge limit and both efficiencies must be finite
    /// fractions in (0, 1] (a limit of exactly `1.0` means the whole
    /// capacity is usable, floor `0.0`).
    pub fn validate(&self) -> LeibnizResult<()> {
        require_positive_finite(self.capacity_wh, "battery capacity_wh")?;
        validate_fraction_in_unit_interval(
            self.depth_of_discharge_limit,
            "battery depth_of_discharge_limit",
        )?;
        validate_fraction_in_unit_interval(self.charge_efficiency, "battery charge_efficiency")?;
        validate_fraction_in_unit_interval(
            self.discharge_efficiency,
            "battery discharge_efficiency",
        )?;
        Ok(())
    }

    /// Battery capacity, Wh.
    pub fn capacity_wh(&self) -> f64 {
        self.capacity_wh
    }

    /// Depth-of-discharge limit, dimensionless fraction of capacity.
    pub fn depth_of_discharge_limit(&self) -> f64 {
        self.depth_of_discharge_limit
    }

    /// Charge efficiency, dimensionless fraction.
    pub fn charge_efficiency(&self) -> f64 {
        self.charge_efficiency
    }

    /// Discharge efficiency, dimensionless fraction.
    pub fn discharge_efficiency(&self) -> f64 {
        self.discharge_efficiency
    }

    /// Minimum allowed stored energy, Wh: the depth-of-discharge floor.
    ///
    /// `floor_wh = capacity_wh * (1.0 - depth_of_discharge_limit)` —
    /// the ONLY home of the DoD floor formula
    /// (`comms/simulation/power.rs` calls this getter and never
    /// re-derives it). A limit of exactly `1.0` means the whole
    /// capacity is usable (floor exactly `0.0`).
    pub fn floor_wh(&self) -> f64 {
        self.capacity_wh * (1.0 - self.depth_of_discharge_limit)
    }
}

/// Electrical loads: a constant base load plus named per-transmitter
/// transmit loads.
#[derive(Debug, Clone, PartialEq)]
pub struct LoadSpec {
    base_load_w: f64,
    transmit_loads_w: Vec<(String, f64)>,
}

impl LoadSpec {
    /// Build a validated load spec.
    pub fn new(base_load_w: f64, transmit_loads_w: Vec<(String, f64)>) -> LeibnizResult<Self> {
        let spec = Self {
            base_load_w,
            transmit_loads_w,
        };
        spec.validate()?;
        Ok(spec)
    }

    /// Validate the base load and the named transmit loads.
    ///
    /// `base_load_w` must be finite and at least `0.0`; every transmit
    /// load must carry a non-empty transmitter name and a finite
    /// non-negative load; duplicate transmitter names are rejected
    /// (mirroring the `CommsSubsystem` duplicate-name rule).
    pub fn validate(&self) -> LeibnizResult<()> {
        require_non_negative_finite(self.base_load_w, "load base_load_w")?;
        let mut seen: Vec<&str> = Vec::new();
        for (name, load_w) in &self.transmit_loads_w {
            validate_name(name, "transmit load transmitter")?;
            require_non_negative_finite(*load_w, &format!("transmit_loads_w entry '{name}'"))?;
            if seen.contains(&name.as_str()) {
                return Err(LeibnizError::validation(format!(
                    "duplicate transmit load transmitter name '{name}'"
                )));
            }
            seen.push(name);
        }
        Ok(())
    }

    /// Constant base (housekeeping) load, W.
    pub fn base_load_w(&self) -> f64 {
        self.base_load_w
    }

    /// Named per-transmitter transmit loads, W.
    pub fn transmit_loads_w(&self) -> &[(String, f64)] {
        &self.transmit_loads_w
    }

    /// Transmit load of the named transmitter, W, if configured.
    pub fn transmit_load_w(&self, name: &str) -> Option<f64> {
        self.transmit_loads_w
            .iter()
            .find(|(load_name, _)| load_name == name)
            .map(|&(_, load_w)| load_w)
    }
}

/// Spacecraft power subsystem: solar array, battery, loads.
#[derive(Debug, Clone, PartialEq)]
pub struct PowerSubsystem {
    solar_array: SolarArraySpec,
    battery: BatterySpec,
    loads: LoadSpec,
}

impl PowerSubsystem {
    /// Build a validated power subsystem.
    pub fn new(
        solar_array: SolarArraySpec,
        battery: BatterySpec,
        loads: LoadSpec,
    ) -> LeibnizResult<Self> {
        let subsystem = Self {
            solar_array,
            battery,
            loads,
        };
        subsystem.validate()?;
        Ok(subsystem)
    }

    /// Validate the subsystem: the cascade of the component validates.
    pub fn validate(&self) -> LeibnizResult<()> {
        self.solar_array.validate()?;
        self.battery.validate()?;
        self.loads.validate()?;
        Ok(())
    }

    /// Solar-array spec.
    pub fn solar_array(&self) -> &SolarArraySpec {
        &self.solar_array
    }

    /// Battery spec.
    pub fn battery(&self) -> &BatterySpec {
        &self.battery
    }

    /// Load spec.
    pub fn loads(&self) -> &LoadSpec {
        &self.loads
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mission::spacecraft::{PhysicalProperties, Spacecraft};

    // ----- Fixtures ---------------------------------------------------------

    fn sun_tracking_array() -> SolarArraySpec {
        SolarArraySpec::new(4.0, 0.3, SolarArrayPointing::SunTracking)
            .expect("solar array should build")
    }

    fn battery() -> BatterySpec {
        BatterySpec::new(100.0, 0.8, 0.95, 0.9).expect("battery should build")
    }

    fn loads() -> LoadSpec {
        LoadSpec::new(
            150.0,
            vec![("tx-ka".to_string(), 80.0), ("tx-x".to_string(), 45.0)],
        )
        .expect("loads should build")
    }

    fn subsystem() -> PowerSubsystem {
        PowerSubsystem::new(sun_tracking_array(), battery(), loads())
            .expect("power subsystem should build")
    }

    fn expect_rejects<T: std::fmt::Debug>(result: LeibnizResult<T>, needles: &[&str]) {
        let err = result
            .expect_err("expected validation rejection")
            .to_string();
        for needle in needles {
            assert!(
                err.contains(needle),
                "error '{err}' should contain '{needle}'"
            );
        }
    }

    // ----- Happy paths: getters echo inputs exactly -------------------------

    #[test]
    fn solar_array_happy_path_getters_echo_inputs() {
        let normal = [0.0, 0.0, 1.0];
        let spec = SolarArraySpec::new(
            4.2,
            0.29,
            SolarArrayPointing::BodyFixedLvlh {
                normal_lvlh: normal,
            },
        )
        .expect("body-fixed array should build");
        assert_eq!(spec.area_m2(), 4.2);
        assert_eq!(spec.cell_efficiency(), 0.29);
        assert_eq!(
            spec.pointing(),
            SolarArrayPointing::BodyFixedLvlh {
                normal_lvlh: normal
            }
        );

        let tracking = SolarArraySpec::new(1.0, 1.0, SolarArrayPointing::SunTracking)
            .expect("sun-tracking array with boundary efficiency 1.0 should build");
        assert_eq!(tracking.pointing(), SolarArrayPointing::SunTracking);
        assert_eq!(tracking.cell_efficiency(), 1.0);
    }

    #[test]
    fn solar_array_stores_canonical_unit_normal() {
        let input = [1.0 + 5.0e-10, 0.0, 0.0];
        let spec = SolarArraySpec::new(
            4.0,
            0.3,
            SolarArrayPointing::BodyFixedLvlh { normal_lvlh: input },
        )
        .expect("near-unit normal should be accepted and normalized");

        let SolarArrayPointing::BodyFixedLvlh { normal_lvlh } = spec.pointing() else {
            panic!("expected body-fixed pointing");
        };
        assert_eq!(normal_lvlh, [1.0, 0.0, 0.0]);
        assert_ne!(normal_lvlh, input);
    }

    #[test]
    fn battery_happy_path_getters_echo_inputs() {
        let battery = BatterySpec::new(1200.0, 0.6, 0.95, 0.9).expect("battery should build");
        assert_eq!(battery.capacity_wh(), 1200.0);
        assert_eq!(battery.depth_of_discharge_limit(), 0.6);
        assert_eq!(battery.charge_efficiency(), 0.95);
        assert_eq!(battery.discharge_efficiency(), 0.9);
    }

    #[test]
    fn battery_floor_wh_oracle() {
        // capacity 100 Wh, DoD 0.8 -> floor 20 Wh within 1e-12 relative.
        let spec = BatterySpec::new(100.0, 0.8, 0.95, 0.9).expect("battery should build");
        let floor = spec.floor_wh();
        assert!(
            ((floor - 20.0) / 20.0).abs() <= 1e-12,
            "floor {floor} Wh should equal 20 Wh within 1e-12 relative"
        );

        // DoD exactly 1.0: whole capacity usable, floor exactly 0.
        let full_dod = BatterySpec::new(100.0, 1.0, 0.95, 0.9)
            .expect("battery with DoD limit 1.0 should build");
        assert_eq!(full_dod.floor_wh(), 0.0);
    }

    #[test]
    fn load_spec_happy_path_getters_echo_inputs() {
        let loads = LoadSpec::new(
            150.0,
            vec![("tx-ka".to_string(), 80.0), ("tx-x".to_string(), 0.0)],
        )
        .expect("loads should build");
        assert_eq!(loads.base_load_w(), 150.0);
        assert_eq!(
            loads.transmit_loads_w(),
            &[("tx-ka".to_string(), 80.0), ("tx-x".to_string(), 0.0)]
        );

        // Zero base load and an empty transmit list are valid.
        let idle = LoadSpec::new(0.0, Vec::new()).expect("zero-base empty loads should build");
        assert_eq!(idle.base_load_w(), 0.0);
        assert!(idle.transmit_loads_w().is_empty());
    }

    #[test]
    fn power_subsystem_happy_path_getters_return_components() {
        let subsystem = subsystem();
        assert_eq!(subsystem.solar_array().area_m2(), 4.0);
        assert_eq!(subsystem.battery().capacity_wh(), 100.0);
        assert_eq!(subsystem.loads().base_load_w(), 150.0);
    }

    // ----- Validation sweeps: rejections name field and bound ---------------

    #[test]
    fn solar_array_rejections_name_field_and_bound() {
        fn reject(area_m2: f64, cell_efficiency: f64, needles: &[&str]) {
            expect_rejects(
                SolarArraySpec::new(area_m2, cell_efficiency, SolarArrayPointing::SunTracking),
                needles,
            );
        }

        // Area: zero / negative / NaN / infinite.
        reject(0.0, 0.3, &["area_m2", "> 0"]);
        reject(-1.0, 0.3, &["area_m2", "> 0"]);
        reject(f64::NAN, 0.3, &["area_m2", "finite"]);
        reject(f64::INFINITY, 0.3, &["area_m2", "finite"]);

        // Cell efficiency: 0 rejects, above 1 rejects, NaN/inf reject.
        reject(4.0, 0.0, &["cell_efficiency", "> 0"]);
        reject(4.0, -0.1, &["cell_efficiency", "> 0"]);
        reject(4.0, 1.5, &["cell_efficiency", "<= 1"]);
        reject(4.0, f64::NAN, &["cell_efficiency", "finite"]);
        reject(4.0, f64::INFINITY, &["cell_efficiency", "finite"]);

        // Boundary accept: efficiency exactly 1.0.
        assert!(SolarArraySpec::new(4.0, 1.0, SolarArrayPointing::SunTracking).is_ok());

        // Pointing normal: non-unit / zero / NaN reject naming normal_lvlh.
        fn reject_normal(normal_lvlh: [f64; 3], needles: &[&str]) {
            expect_rejects(
                SolarArraySpec::new(4.0, 0.3, SolarArrayPointing::BodyFixedLvlh { normal_lvlh }),
                needles,
            );
        }
        reject_normal([0.0, 0.0, 2.0], &["normal_lvlh", "unit vector"]);
        reject_normal([0.0, 0.0, 0.0], &["normal_lvlh", "unit vector", "norm 0"]);
        reject_normal([f64::NAN, 0.0, 0.0], &["normal_lvlh", "finite"]);

        // A unit normal off the axes is accepted (within 1e-9 tolerance).
        let s = 1.0 / f64::sqrt(3.0);
        assert!(
            SolarArraySpec::new(
                4.0,
                0.3,
                SolarArrayPointing::BodyFixedLvlh {
                    normal_lvlh: [s, s, s]
                },
            )
            .is_ok()
        );
    }

    #[test]
    fn battery_rejections_name_field_and_bound() {
        fn reject(
            capacity_wh: f64,
            depth_of_discharge_limit: f64,
            charge_efficiency: f64,
            discharge_efficiency: f64,
            needles: &[&str],
        ) {
            expect_rejects(
                BatterySpec::new(
                    capacity_wh,
                    depth_of_discharge_limit,
                    charge_efficiency,
                    discharge_efficiency,
                ),
                needles,
            );
        }

        // Capacity: zero / negative / NaN / infinite.
        reject(0.0, 0.8, 0.95, 0.9, &["capacity_wh", "> 0"]);
        reject(-10.0, 0.8, 0.95, 0.9, &["capacity_wh", "> 0"]);
        reject(f64::NAN, 0.8, 0.95, 0.9, &["capacity_wh", "finite"]);
        reject(f64::INFINITY, 0.8, 0.95, 0.9, &["capacity_wh", "finite"]);

        // DoD limit: 0 rejects, above 1 rejects, NaN rejects.
        reject(100.0, 0.0, 0.95, 0.9, &["depth_of_discharge_limit", "> 0"]);
        reject(100.0, 1.5, 0.95, 0.9, &["depth_of_discharge_limit", "<= 1"]);
        reject(
            100.0,
            f64::NAN,
            0.95,
            0.9,
            &["depth_of_discharge_limit", "finite"],
        );

        // Charge efficiency window.
        reject(100.0, 0.8, 0.0, 0.9, &["charge_efficiency", "> 0"]);
        reject(100.0, 0.8, 1.5, 0.9, &["charge_efficiency", "<= 1"]);
        reject(
            100.0,
            0.8,
            f64::INFINITY,
            0.9,
            &["charge_efficiency", "finite"],
        );

        // Discharge efficiency window.
        reject(100.0, 0.8, 0.95, 0.0, &["discharge_efficiency", "> 0"]);
        reject(100.0, 0.8, 0.95, 1.5, &["discharge_efficiency", "<= 1"]);
        reject(
            100.0,
            0.8,
            0.95,
            f64::NAN,
            &["discharge_efficiency", "finite"],
        );

        // Boundary accept: DoD and both efficiencies exactly 1.0.
        assert!(BatterySpec::new(100.0, 1.0, 1.0, 1.0).is_ok());
    }

    #[test]
    fn load_spec_rejections_name_field_and_bound() {
        // Negative / NaN / infinite base load.
        expect_rejects(LoadSpec::new(-1.0, Vec::new()), &["base_load_w", ">= 0"]);
        expect_rejects(
            LoadSpec::new(f64::NAN, Vec::new()),
            &["base_load_w", "finite"],
        );
        expect_rejects(
            LoadSpec::new(f64::INFINITY, Vec::new()),
            &["base_load_w", "finite"],
        );

        // Empty transmitter name.
        expect_rejects(
            LoadSpec::new(10.0, vec![(String::new(), 5.0)]),
            &["transmit load transmitter", "non-empty"],
        );

        // Negative / NaN transmit load names the offending transmitter.
        expect_rejects(
            LoadSpec::new(10.0, vec![("tx-ka".to_string(), -5.0)]),
            &["transmit_loads_w", "tx-ka", ">= 0"],
        );
        expect_rejects(
            LoadSpec::new(10.0, vec![("tx-ka".to_string(), f64::NAN)]),
            &["transmit_loads_w", "tx-ka", "finite"],
        );

        // Duplicate transmitter name names the duplicate.
        expect_rejects(
            LoadSpec::new(
                10.0,
                vec![("tx-ka".to_string(), 80.0), ("tx-ka".to_string(), 45.0)],
            ),
            &["duplicate", "transmit load transmitter", "tx-ka"],
        );

        // Zero transmit load is accepted (non-negative window).
        assert!(LoadSpec::new(10.0, vec![("tx-ka".to_string(), 0.0)]).is_ok());
    }

    // ----- Lookup -----------------------------------------------------------

    #[test]
    fn transmit_load_lookup_present_and_absent() {
        let loads = loads();
        assert_eq!(loads.transmit_load_w("tx-ka"), Some(80.0));
        assert_eq!(loads.transmit_load_w("tx-x"), Some(45.0));
        assert_eq!(loads.transmit_load_w("tx-s"), None);
    }

    // ----- Subsystem cascade -------------------------------------------------

    #[test]
    fn power_subsystem_cascades_component_validation() {
        // Test-module privilege: build an invalid battery via the struct
        // literal (bypassing new()) so the cascade itself is exercised.
        let invalid_battery = BatterySpec {
            capacity_wh: -1.0,
            depth_of_discharge_limit: 0.8,
            charge_efficiency: 0.95,
            discharge_efficiency: 0.9,
        };
        expect_rejects(
            PowerSubsystem::new(sun_tracking_array(), invalid_battery, loads()),
            &["capacity_wh", "> 0"],
        );
    }

    // ----- Spacecraft seam ---------------------------------------------------

    #[test]
    fn spacecraft_with_power_validates_and_exposes_subsystem() {
        let physical = PhysicalProperties::new(500.0, 12.0, 2.2, 1.3).expect("physical properties");
        let spacecraft = Spacecraft::new(physical)
            .expect("spacecraft should build")
            .with_power(subsystem())
            .expect("spacecraft with power should validate");
        let power = spacecraft.power().expect("power should be Some");
        assert_eq!(power.battery().capacity_wh(), 100.0);
        assert!(spacecraft.validate().is_ok());
    }

    #[test]
    fn spacecraft_with_power_revalidates_the_aggregate() {
        let physical = PhysicalProperties::new(500.0, 12.0, 2.2, 1.3).expect("physical properties");
        // Test-module privilege: an invalid subsystem via struct literals
        // proves with_power re-runs the whole-aggregate validate.
        let invalid = PowerSubsystem {
            solar_array: SolarArraySpec {
                area_m2: -1.0,
                cell_efficiency: 0.3,
                pointing: SolarArrayPointing::SunTracking,
            },
            battery: battery(),
            loads: loads(),
        };
        expect_rejects(
            Spacecraft::new(physical)
                .expect("spacecraft should build")
                .with_power(invalid),
            &["area_m2", "> 0"],
        );
    }

    #[test]
    fn spacecraft_without_power_still_validates() {
        // C6 regression: power stays optional.
        let physical = PhysicalProperties::new(500.0, 12.0, 2.2, 1.3).expect("physical properties");
        let plain = Spacecraft::new(physical).expect("spacecraft should build");
        assert!(plain.power().is_none());
        assert!(plain.validate().is_ok());
    }

    // ----- Clone / PartialEq --------------------------------------------------

    #[test]
    fn power_subsystem_clone_partial_eq_round_trip() {
        let original = subsystem();
        let cloned = original.clone();
        assert_eq!(cloned, original);

        let different = PowerSubsystem::new(
            sun_tracking_array(),
            BatterySpec::new(200.0, 0.8, 0.95, 0.9).expect("battery should build"),
            loads(),
        )
        .expect("power subsystem should build");
        assert_ne!(different, original);
    }
}
