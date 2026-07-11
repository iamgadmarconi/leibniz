//! Single home for spacecraft power hardware specs — the P3-extended
//! spec surface.
//!
//! Since P3 this is a directory module: all pre-P3 content (the legacy
//! [`SolarArraySpec`] / [`BatterySpec`] / [`LoadSpec`] /
//! [`PowerSubsystem`] surface) lives verbatim in this file, and the P3
//! electrical component specs live in submodules, each re-exported
//! here so `mission::power::TYPE` is the single public path:
//!
//! - `solar` — [`SolarCellSpec`] (IV-curve reference points),
//!   [`ArrayCircuitSpec`] (cells-per-string x strings),
//!   [`ArrayThermalSpec`] (lumped array temperature parameters);
//! - `battery` — [`BatteryCellSpec`] (voc(soc) curve, internal
//!   resistance, capacity), [`BatteryPackSpec`] (series x parallel);
//! - `eps` — [`EpsSpec`] and the closed [`EpsTopology`] enum.
//!
//! The P3 aggregate surface added in this file: the closed
//! [`PowerModelFidelity`] tier enum, the [`ElectricalPowerSpec`]
//! aggregate of the component specs, the [`PowerSubsystem`] tier /
//! electrical / `initial_soc` fields, and the
//! [`resolve_power_subsystem`] precedence helper.
//!
//! FROZEN conventions: power in W, energy in Wh, areas in m^2;
//! efficiencies and the depth-of-discharge limit are dimensionless
//! fractions in the half-open interval (0, 1] (1.0 accepted, 0.0
//! rejected). The depth-of-discharge energy floor is single-homed in
//! [`BatterySpec::floor_wh`]: `floor_wh = capacity_wh * (1.0 -
//! depth_of_discharge_limit)` — consumers (`power/energy.rs`, the P0
//! energy-math home) call that getter and never re-derive the formula.
//! The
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
    mission::{attitude::validate_name, spacecraft::Spacecraft},
    runtime::errors::{LeibnizError, LeibnizResult},
};

/// Legal validation-helper path for `power/` domain code and this
/// module's spec submodules: the frozen P0 layering audit
/// (`power_domain_p0::p0_power_layering_source_audit`) excludes
/// `crate::runtime` from `power/`, so the crate-wide validation
/// helpers are re-exported here. A re-export of the same items, never
/// a second home.
pub(crate) use crate::runtime::validation::{
    require_non_negative_finite, require_positive_finite, require_unit_vec3,
};

pub(crate) mod battery;
pub(crate) mod degradation;
pub(crate) mod eps;
pub(crate) mod solar;

pub use battery::{BatteryCellSpec, BatteryPackSpec};
pub use degradation::{ArrayDegradationSpec, BatteryDegradationSpec, DegradationSpec};
pub use eps::{EpsSpec, EpsTopology};
pub use solar::{ArrayCircuitSpec, ArrayThermalSpec, SolarCellSpec};

/// Validate a dimensionless fraction in the half-open interval (0, 1]:
/// finite, strictly above `0.0`, at most `1.0` (boundary `1.0` accepted).
// REUSE (P1): also consumed by `power/electrical` (thermal absorptivity,
// battery coulombic efficiency) — the single fraction-validation home.
pub(crate) fn validate_fraction_in_unit_interval(value: f64, what: &str) -> LeibnizResult<()> {
    if !value.is_finite() || value <= 0.0 || value > 1.0 {
        return Err(LeibnizError::validation(format!(
            "{what} must be finite, > 0, and <= 1, got {value}"
        )));
    }
    Ok(())
}

/// Solar-array pointing model: how the array normal is oriented.
///
/// Since P4 the SunTracking / BodyFixedLvlh incidence single home is
/// `power/geometry/incidence.rs` (`power/energy.rs` `solar_input_w`
/// delegates its BodyFixedLvlh branch to `lvlh_incidence` there), NOT
/// here — this enum remains pure configuration data.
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
    /// capacity is usable, floor `0.0`). Additionally, the derived
    /// [`Self::soc_floor`] (`1.0 - depth_of_discharge_limit`) must stay
    /// STRICTLY below `1.0` after f64 rounding: a positive limit below
    /// half an ulp of `1.0` (about 5.6e-17) rounds the floor to exactly
    /// `1.0`, leaving no usable state-of-charge window — the transmit
    /// gate could never open and the P3 `EpsModel::from_spec` lowering
    /// (`validate_soc_window`, which requires the floor strictly below
    /// `1.0`) would reject a derived field the user never set, so the
    /// degenerate limit is rejected HERE, at configuration time.
    pub fn validate(&self) -> LeibnizResult<()> {
        require_positive_finite(self.capacity_wh, "battery capacity_wh")?;
        validate_fraction_in_unit_interval(
            self.depth_of_discharge_limit,
            "battery depth_of_discharge_limit",
        )?;
        if self.soc_floor() >= 1.0 {
            return Err(LeibnizError::validation(format!(
                "battery depth_of_discharge_limit ({}) is too small: the derived \
                 soc_floor (1 - depth_of_discharge_limit) rounds to exactly 1.0 in \
                 f64 arithmetic, leaving no usable state-of-charge window (the \
                 limit must exceed half an ulp of 1.0, about 5.6e-17)",
                self.depth_of_discharge_limit
            )));
        }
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
    /// (`power/energy.rs` calls this getter and never
    /// re-derives it). A limit of exactly `1.0` means the whole
    /// capacity is usable (floor exactly `0.0`).
    pub fn floor_wh(&self) -> f64 {
        self.capacity_wh * (1.0 - self.depth_of_discharge_limit)
    }

    /// Minimum allowed state of charge, in [0, 1] over FULL capacity:
    /// the SoC twin of [`BatterySpec::floor_wh`].
    ///
    /// `soc_floor = 1.0 - depth_of_discharge_limit` — the SINGLE home of
    /// the SoC-floor formula (frozen convention 2: SoC in [0, 1] over
    /// full capacity, usable floor `1 - depth_of_discharge_limit`).
    /// `power/eps` (P3 `EpsSpec` lowering) consumes this getter and never
    /// re-derives the formula. On a VALIDATED spec the floor is strictly
    /// below `1.0`: [`Self::validate`] rejects a positive limit so small
    /// that the subtraction rounds to exactly `1.0` (sub-5.6e-17), so
    /// every validated battery lowers cleanly through
    /// `EpsModel::from_spec` (`validate_soc_window` requires strictly
    /// below `1.0`).
    // Owner p3-subsystem-tier documents further; p3-eps-spec consumes.
    pub fn soc_floor(&self) -> f64 {
        1.0 - self.depth_of_discharge_limit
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

/// Spacecraft power subsystem: solar array, battery, loads, plus the P3
/// fidelity tier, the optional electrical spec, and the initial SoC.
#[derive(Debug, Clone, PartialEq)]
pub struct PowerSubsystem {
    solar_array: SolarArraySpec,
    battery: BatterySpec,
    loads: LoadSpec,
    fidelity: PowerModelFidelity,
    electrical: Option<ElectricalPowerSpec>,
    initial_soc: f64,
    degradation: Option<DegradationSpec>,
}

impl PowerSubsystem {
    /// Build a validated power subsystem.
    ///
    /// The P3 defaults keep every pre-P3 caller bit-identical:
    /// [`PowerModelFidelity::EnergyBalance`] (the exact C7 math), no
    /// electrical spec, and an initial SoC of `1.0` (battery starts FULL
    /// — the frozen v1 march start state).
    pub fn new(
        solar_array: SolarArraySpec,
        battery: BatterySpec,
        loads: LoadSpec,
    ) -> LeibnizResult<Self> {
        let subsystem = Self {
            solar_array,
            battery,
            loads,
            fidelity: PowerModelFidelity::EnergyBalance,
            electrical: None,
            initial_soc: 1.0,
            degradation: None,
        };
        subsystem.validate()?;
        Ok(subsystem)
    }

    /// Validate the subsystem: the pre-P3 component cascade, then the
    /// P3 surface.
    ///
    /// P3 rules, in order:
    ///
    /// 1. when `electrical` is present, cascade
    ///    [`ElectricalPowerSpec::validate`];
    /// 2. fidelity/electrical consistency (exhaustive match on the
    ///    closed [`PowerModelFidelity`] enum — no wildcard arm):
    ///    [`PowerModelFidelity::Electrical`] requires `electrical` to
    ///    be present; [`PowerModelFidelity::EnergyBalance`] with
    ///    `electrical` present is LEGAL — the data is carried, the
    ///    tier ignores it (e.g. after an explicit
    ///    [`Self::with_fidelity`] downgrade);
    /// 3. `initial_soc` window (frozen convention 2): finite, at most
    ///    `1.0`, and at least [`BatterySpec::soc_floor`] (the getter is
    ///    the single home — never re-derived here); both boundaries
    ///    accept exactly.
    pub fn validate(&self) -> LeibnizResult<()> {
        self.solar_array.validate()?;
        self.battery.validate()?;
        self.loads.validate()?;
        if let Some(electrical) = &self.electrical {
            electrical.validate()?;
        }
        match self.fidelity {
            PowerModelFidelity::EnergyBalance => {
                // electrical present is legal: carried but ignored by
                // the bit-frozen C7 tier.
            }
            PowerModelFidelity::Electrical => {
                if self.electrical.is_none() {
                    return Err(LeibnizError::validation(
                        "fidelity is PowerModelFidelity::Electrical but electrical is None: \
                         the electrical tier requires an ElectricalPowerSpec (attach one via \
                         with_electrical, or select PowerModelFidelity::EnergyBalance)"
                            .to_string(),
                    ));
                }
            }
        }
        let soc_floor = self.battery.soc_floor();
        if !self.initial_soc.is_finite() || self.initial_soc > 1.0 || self.initial_soc < soc_floor {
            return Err(LeibnizError::validation(format!(
                "initial_soc must be finite, <= 1, and >= the battery soc_floor {soc_floor}, \
                 got {}",
                self.initial_soc
            )));
        }
        // P9 rule 4: when degradation is present, cascade its own
        // validate (the DegradationSpec rules are single-homed there).
        if let Some(degradation) = &self.degradation {
            degradation.validate()?;
        }
        // P9 rule 5: degradation is an Electrical-tier-only feature —
        // exhaustive match on the closed fidelity enum, no wildcard.
        match self.fidelity {
            PowerModelFidelity::EnergyBalance => {
                if self.degradation.is_some() {
                    return Err(LeibnizError::validation(
                        "mission-life degradation requires PowerModelFidelity::Electrical \
                         (the EnergyBalance tier is the bit-frozen C7 path): attach an \
                         electrical spec via with_electrical before with_degradation, or \
                         drop the degradation block"
                            .to_string(),
                    ));
                }
            }
            PowerModelFidelity::Electrical => {}
        }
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

    /// Power-model fidelity tier (frozen convention 5).
    pub fn fidelity(&self) -> PowerModelFidelity {
        self.fidelity
    }

    /// Optional P3 electrical spec (present iff configured).
    pub fn electrical(&self) -> Option<&ElectricalPowerSpec> {
        self.electrical.as_ref()
    }

    /// Initial state of charge at march start, in [0, 1] over FULL
    /// capacity (frozen convention 2).
    ///
    /// Closes the battery-start-state deferral from the old `power.md`
    /// (the C7 march hard-coded a full battery). Valid window:
    /// finite, at most `1.0`, at least [`BatterySpec::soc_floor`]
    /// (both boundaries accepted exactly). The default of exactly
    /// `1.0` reproduces the pre-P3 start-full behavior bit-identically
    /// because IEEE multiplication of `capacity_wh` by exactly `1.0`
    /// is exact — see [`Self::initial_battery_wh`].
    pub fn initial_soc(&self) -> f64 {
        self.initial_soc
    }

    /// Battery energy at march start, Wh: the SINGLE home of the
    /// soc-to-Wh conversion (frozen convention 2:
    /// `battery_wh = soc * capacity_wh`).
    pub fn initial_battery_wh(&self) -> f64 {
        self.initial_soc * self.battery.capacity_wh()
    }

    /// Set the power-model fidelity tier, re-validating the aggregate.
    pub fn with_fidelity(self, fidelity: PowerModelFidelity) -> LeibnizResult<Self> {
        let subsystem = Self { fidelity, ..self };
        subsystem.validate()?;
        Ok(subsystem)
    }

    /// Attach the P3 electrical spec, re-validating the aggregate.
    ///
    /// ALSO sets the fidelity to [`PowerModelFidelity::Electrical`] —
    /// the plan's Electrical-is-default-for-new-specs rule: attaching an
    /// electrical spec selects the electrical tier unless the caller
    /// explicitly overrides via [`Self::with_fidelity`] afterwards.
    pub fn with_electrical(self, electrical: ElectricalPowerSpec) -> LeibnizResult<Self> {
        let subsystem = Self {
            electrical: Some(electrical),
            fidelity: PowerModelFidelity::Electrical,
            ..self
        };
        subsystem.validate()?;
        Ok(subsystem)
    }

    /// Set the initial state of charge, re-validating the aggregate.
    pub fn with_initial_soc(self, initial_soc: f64) -> LeibnizResult<Self> {
        let subsystem = Self {
            initial_soc,
            ..self
        };
        subsystem.validate()?;
        Ok(subsystem)
    }

    /// Optional P9 mission-life degradation spec (present iff
    /// configured).
    pub fn degradation(&self) -> Option<&DegradationSpec> {
        self.degradation.as_ref()
    }

    /// Attach the P9 mission-life degradation spec, re-validating the
    /// aggregate.
    ///
    /// Electrical tier only: `PowerModelFidelity::EnergyBalance` is
    /// the bit-frozen C7 path, so [`Self::validate`] rejects a
    /// degradation spec on that tier — attach an electrical spec via
    /// [`Self::with_electrical`] first.
    pub fn with_degradation(self, degradation: DegradationSpec) -> LeibnizResult<Self> {
        let subsystem = Self {
            degradation: Some(degradation),
            ..self
        };
        subsystem.validate()?;
        Ok(subsystem)
    }
}

/// Power-model fidelity tier (frozen convention 5): a CLOSED enum —
/// consumers match exhaustively, never with a wildcard arm.
///
/// [`PowerModelFidelity::EnergyBalance`] is the exact existing C7 Wh
/// energy-balance math in `power/energy.rs`, bit-frozen forever: the
/// `comms_power_c7`, `comms_network_power_n4`, and `comms_golden_c10`
/// goldens enforce it and must never change.
/// [`PowerModelFidelity::Electrical`] selects the P1/P2 electrical
/// component models (IV-curve array, equivalent-circuit battery, EPS
/// bus solve), consumed by the P6 power march; it requires an
/// [`ElectricalPowerSpec`] on the subsystem
/// (see [`PowerSubsystem::validate`]).
///
/// [`PowerSubsystem::new`] defaults to `EnergyBalance` (zero behavior
/// change for legacy callers); attaching an electrical spec via
/// [`PowerSubsystem::with_electrical`] switches to `Electrical` (the
/// plan's Electrical-is-default-for-new-specs rule).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PowerModelFidelity {
    /// The exact existing C7 energy-balance math (bit-frozen forever).
    EnergyBalance,
    /// The P1/P2 electrical models (IV-curve array, equivalent-circuit
    /// battery, EPS bus solve).
    Electrical,
}

/// P3 electrical power spec: the mission-layer configuration of the
/// P1/P2 electrical models (IV-curve solar cell/circuit, optional array
/// thermal model, equivalent-circuit battery cell/pack, EPS bus).
///
/// Frozen units: power W, battery energy Wh, capacity Ah, voltage V,
/// current A, temperature K.
#[derive(Debug, Clone, PartialEq)]
pub struct ElectricalPowerSpec {
    solar_cell: SolarCellSpec,
    array_circuit: ArrayCircuitSpec,
    array_thermal: Option<ArrayThermalSpec>,
    battery_cell: BatteryCellSpec,
    battery_pack: BatteryPackSpec,
    eps: EpsSpec,
}

impl ElectricalPowerSpec {
    /// Build a validated electrical power spec.
    pub fn new(
        solar_cell: SolarCellSpec,
        array_circuit: ArrayCircuitSpec,
        array_thermal: Option<ArrayThermalSpec>,
        battery_cell: BatteryCellSpec,
        battery_pack: BatteryPackSpec,
        eps: EpsSpec,
    ) -> LeibnizResult<Self> {
        let spec = Self {
            solar_cell,
            array_circuit,
            array_thermal,
            battery_cell,
            battery_pack,
            eps,
        };
        spec.validate()?;
        Ok(spec)
    }

    /// Validate the electrical spec: cascade every component validate —
    /// `solar_cell`, `array_circuit`, `array_thermal` (when present),
    /// `battery_cell`, `battery_pack`, `eps`. Each component rule is
    /// single-homed in its own spec (`mission/power/{solar,battery,eps}.rs`),
    /// never re-derived here.
    ///
    /// An absent `array_thermal` means the P6 march holds the array at
    /// the cell reference temperature [`SolarCellSpec::t_ref_k`]
    /// (scoped forward note — the P6 service implements it). Array
    /// GEOMETRY (area, pointing) still comes from the legacy
    /// [`SolarArraySpec`] until the P4 panels land.
    pub fn validate(&self) -> LeibnizResult<()> {
        self.solar_cell.validate()?;
        self.array_circuit.validate()?;
        if let Some(array_thermal) = &self.array_thermal {
            array_thermal.validate()?;
        }
        self.battery_cell.validate()?;
        self.battery_pack.validate()?;
        self.eps.validate()?;
        Ok(())
    }

    /// Solar-cell IV-curve spec.
    pub fn solar_cell(&self) -> &SolarCellSpec {
        &self.solar_cell
    }

    /// Array circuit (series/parallel) spec.
    pub fn array_circuit(&self) -> &ArrayCircuitSpec {
        &self.array_circuit
    }

    /// Optional array thermal spec.
    pub fn array_thermal(&self) -> Option<&ArrayThermalSpec> {
        self.array_thermal.as_ref()
    }

    /// Battery cell (equivalent-circuit) spec.
    pub fn battery_cell(&self) -> &BatteryCellSpec {
        &self.battery_cell
    }

    /// Battery pack (series/parallel) spec.
    pub fn battery_pack(&self) -> &BatteryPackSpec {
        &self.battery_pack
    }

    /// EPS bus spec.
    pub fn eps(&self) -> &EpsSpec {
        &self.eps
    }
}

/// Resolve the effective [`PowerSubsystem`] for one request: the SINGLE
/// documented precedence home — the EXPLICIT request field wins; the
/// spacecraft's own subsystem ([`Spacecraft::power`]) is the fallback.
///
/// Owner p3-comms-power-seam consumes (the comms data-flow service).
pub fn resolve_power_subsystem<'a>(
    explicit: Option<&'a PowerSubsystem>,
    spacecraft: Option<&'a Spacecraft>,
) -> Option<&'a PowerSubsystem> {
    explicit.or_else(|| spacecraft.and_then(Spacecraft::power))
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
    fn sub_ulp_dod_limit_rejected_soc_floor_stays_below_one() {
        // A positive DoD limit below half an ulp of 1.0 (~5.55e-17)
        // rounds soc_floor = 1 - dod to exactly 1.0: no usable SoC
        // window, and EpsModel::from_spec would reject the derived
        // floor (strictly-below-1 window) on a spec the user never
        // mis-set — rejected HERE at configuration time instead.
        for bad in [1e-17, 5e-17, f64::MIN_POSITIVE] {
            expect_rejects(
                BatterySpec::new(100.0, bad, 0.95, 0.9),
                &[
                    "depth_of_discharge_limit",
                    "soc_floor",
                    "rounds to exactly 1.0",
                ],
            );
        }

        // Just above the rounding threshold: accepted, and the derived
        // floor is strictly below 1.0 (the validated-spec guarantee the
        // EpsModel::from_spec lowering relies on).
        let tight = BatterySpec::new(100.0, 1e-16, 0.95, 0.9)
            .expect("a representable tiny DoD limit should validate");
        assert!(
            tight.soc_floor() < 1.0,
            "validated soc_floor {} must stay strictly below 1.0",
            tight.soc_floor()
        );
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
            fidelity: PowerModelFidelity::EnergyBalance,
            electrical: None,
            initial_soc: 1.0,
            degradation: None,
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
