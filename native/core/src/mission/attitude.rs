//! Single hardware/sensor spec home for the ADCS program.
//!
//! Pure validated configuration data — no dynamics, no serde/PyO3.
//! Units are SI rotational throughout: kg·m² (inertia), N·m (torque),
//! N·m·s (momentum), A·m² (magnetic dipole), T (tesla), rad and rad/s
//! (angles and rates), meters (lever arms / offsets). The one deliberate
//! exception is [`OrbitKnowledgeSpec`], whose sigmas are translational and
//! therefore follow the frozen program convention of km and km/s.
//!
//! Quaternions are scalar-first Hamilton `[qw, qx, qy, qz]` per the frozen
//! convention in `crate::math::numerics::quaternion`.
//!
//! Style follows `mission::spacecraft`: private fields, `new(...) ->
//! LeibnizResult<Self>` constructors that call `validate()`, and getter
//! methods.

use std::f64::consts::PI;

use crate::{
    math::numerics::math::{dot3, is_finite_vec3},
    mission::spacecraft::{
        MAX_SPACECRAFT_HARDWARE_ITEMS_PER_CATEGORY, has_duplicate_names, validate_item_name,
    },
    runtime::{
        errors::{LeibnizError, LeibnizResult},
        validation::{
            normalized_unit_quat, require_non_negative_finite, require_positive_finite,
            require_unit_quat, require_unit_vec3,
        },
    },
};

const INERTIA_SYMMETRY_RELATIVE_TOLERANCE: f64 = 1.0e-9;
const INERTIA_TRIANGLE_RELATIVE_TOLERANCE: f64 = 1.0e-9;
const AXIS_ORTHOGONALITY_TOLERANCE: f64 = 1.0e-9;
const MISALIGNMENT_MIN_ABS_DET: f64 = 1.0e-12;
/// Maximum aggregate attitude-sensor channels retained by one spacecraft.
pub const MAX_ATTITUDE_SENSOR_CHANNELS: usize = 256;

pub(crate) fn validate_name(name: &str, what: &str) -> LeibnizResult<()> {
    validate_item_name(name, what)
}

fn validate_finite_vec3(vector: [f64; 3], what: &str) -> LeibnizResult<()> {
    if !is_finite_vec3(vector) {
        return Err(LeibnizError::validation(format!(
            "{what} components must be finite"
        )));
    }
    Ok(())
}

fn det3(m: &[[f64; 3]; 3]) -> f64 {
    m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
        - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0])
}

fn validate_misalignment(matrix: &[[f64; 3]; 3], what: &str) -> LeibnizResult<()> {
    for row in matrix {
        if !is_finite_vec3(*row) {
            return Err(LeibnizError::validation(format!(
                "{what} misalignment entries must be finite"
            )));
        }
    }
    if det3(matrix).abs() <= MISALIGNMENT_MIN_ABS_DET {
        return Err(LeibnizError::validation(format!(
            "{what} misalignment matrix must be nonsingular"
        )));
    }
    Ok(())
}

fn validate_exclusion_angle(angle_rad: f64, what: &str) -> LeibnizResult<()> {
    if !angle_rad.is_finite() || !(0.0..=PI).contains(&angle_rad) {
        return Err(LeibnizError::validation(format!(
            "{what} must be a finite angle in [0, pi] rad"
        )));
    }
    Ok(())
}

fn validate_category<T>(
    items: &[T],
    name_for: impl for<'a> Fn(&'a T) -> &'a str,
    validate: impl Fn(&T) -> LeibnizResult<()>,
    what: &str,
) -> LeibnizResult<()> {
    if items.len() > MAX_SPACECRAFT_HARDWARE_ITEMS_PER_CATEGORY {
        return Err(LeibnizError::validation(format!(
            "attitude subsystem has {} {what} entries, exceeding ceiling {MAX_SPACECRAFT_HARDWARE_ITEMS_PER_CATEGORY}",
            items.len()
        )));
    }
    for item in items {
        validate(item)?;
    }
    if has_duplicate_names(items, name_for) {
        return Err(LeibnizError::validation(format!(
            "attitude subsystem {what} names must be unique"
        )));
    }
    Ok(())
}

/// Rigid-body mass properties: body-frame inertia tensor and CoM offset.
#[derive(Debug, Clone, PartialEq)]
pub struct MassProperties {
    inertia_b_kg_m2: [[f64; 3]; 3],
    com_offset_b_m: [f64; 3],
}

impl MassProperties {
    pub fn new(inertia_b_kg_m2: [[f64; 3]; 3], com_offset_b_m: [f64; 3]) -> LeibnizResult<Self> {
        let properties = Self {
            inertia_b_kg_m2,
            com_offset_b_m,
        };
        properties.validate()?;
        Ok(properties)
    }

    fn symmetrized_inertia(&self) -> nalgebra::Matrix3<f64> {
        let inertia = &self.inertia_b_kg_m2;
        nalgebra::Matrix3::from_fn(|row, col| 0.5 * (inertia[row][col] + inertia[col][row]))
    }

    fn sorted_principal_moments(&self) -> [f64; 3] {
        let eigen = nalgebra::SymmetricEigen::new(self.symmetrized_inertia());
        let mut moments = [
            eigen.eigenvalues[0],
            eigen.eigenvalues[1],
            eigen.eigenvalues[2],
        ];
        moments.sort_by(f64::total_cmp);
        moments
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        for row in &self.inertia_b_kg_m2 {
            if !is_finite_vec3(*row) {
                return Err(LeibnizError::validation(
                    "mass properties inertia_b_kg_m2 entries must be finite",
                ));
            }
        }

        let max_abs_entry = self
            .inertia_b_kg_m2
            .iter()
            .flatten()
            .fold(0.0_f64, |max, entry| max.max(entry.abs()));
        let symmetry_tolerance = INERTIA_SYMMETRY_RELATIVE_TOLERANCE * max_abs_entry.max(1.0);
        for i in 0..3 {
            for j in (i + 1)..3 {
                if (self.inertia_b_kg_m2[i][j] - self.inertia_b_kg_m2[j][i]).abs()
                    > symmetry_tolerance
                {
                    return Err(LeibnizError::validation(
                        "mass properties inertia_b_kg_m2 must be symmetric",
                    ));
                }
            }
        }

        let moments = self.sorted_principal_moments();
        if moments[0] <= 0.0 {
            return Err(LeibnizError::validation(
                "mass properties inertia_b_kg_m2 must be positive definite",
            ));
        }
        if moments[0] + moments[1] < moments[2] * (1.0 - INERTIA_TRIANGLE_RELATIVE_TOLERANCE) {
            return Err(LeibnizError::validation(
                "inertia principal moments violate the rigid-body triangle inequality",
            ));
        }

        validate_finite_vec3(self.com_offset_b_m, "mass properties com_offset_b_m")?;
        Ok(())
    }

    /// Body-frame inertia tensor in kg·m².
    pub fn inertia_b_kg_m2(&self) -> [[f64; 3]; 3] {
        self.inertia_b_kg_m2
    }

    /// Center-of-mass offset from the body frame origin in meters.
    pub fn com_offset_b_m(&self) -> [f64; 3] {
        self.com_offset_b_m
    }

    /// Principal moments of inertia in kg·m², sorted ascending.
    pub fn principal_moments_kg_m2(&self) -> [f64; 3] {
        self.sorted_principal_moments()
    }
}

/// Reaction wheel actuator spec (torque N·m, momentum N·m·s).
///
/// `electrical` is the optional P5 electrical parameter group (power in
/// W); `None` keeps the pre-P5 behavior (no electrical model).
#[derive(Debug, Clone, PartialEq)]
pub struct ReactionWheelSpec {
    name: String,
    spin_axis_b: [f64; 3],
    max_torque_nm: f64,
    max_momentum_nms: f64,
    rotor_inertia_kg_m2: f64,
    electrical: Option<WheelElectricalSpec>,
}

impl ReactionWheelSpec {
    pub fn new(
        name: impl Into<String>,
        spin_axis_b: [f64; 3],
        max_torque_nm: f64,
        max_momentum_nms: f64,
        rotor_inertia_kg_m2: f64,
    ) -> LeibnizResult<Self> {
        let spin_axis_b = require_unit_vec3(spin_axis_b, "reaction wheel spin_axis_b")?;
        let spec = Self {
            name: name.into(),
            spin_axis_b,
            max_torque_nm,
            max_momentum_nms,
            rotor_inertia_kg_m2,
            electrical: None,
        };
        spec.validate()?;
        Ok(spec)
    }

    /// Attaches the optional electrical parameter group, re-running
    /// validation on the extended spec (the `Spacecraft::with_power`
    /// idiom).
    pub fn with_electrical(self, electrical: WheelElectricalSpec) -> LeibnizResult<Self> {
        let spec = Self {
            electrical: Some(electrical),
            ..self
        };
        spec.validate()?;
        Ok(spec)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        validate_name(&self.name, "reaction wheel")?;
        require_unit_vec3(self.spin_axis_b, "reaction wheel spin_axis_b")?;
        require_positive_finite(self.max_torque_nm, "reaction wheel max_torque_nm")?;
        require_positive_finite(self.max_momentum_nms, "reaction wheel max_momentum_nms")?;
        require_positive_finite(
            self.rotor_inertia_kg_m2,
            "reaction wheel rotor_inertia_kg_m2",
        )?;
        if let Some(electrical) = &self.electrical {
            electrical.validate()?;
        }
        Ok(())
    }

    pub fn name(&self) -> &str {
        &self.name
    }

    /// Wheel spin axis, unit vector in the body frame.
    pub fn spin_axis_b(&self) -> [f64; 3] {
        self.spin_axis_b
    }

    pub fn max_torque_nm(&self) -> f64 {
        self.max_torque_nm
    }

    pub fn max_momentum_nms(&self) -> f64 {
        self.max_momentum_nms
    }

    pub fn rotor_inertia_kg_m2(&self) -> f64 {
        self.rotor_inertia_kg_m2
    }

    /// Optional electrical parameter group (P5); `None` means no
    /// electrical model.
    pub fn electrical(&self) -> Option<&WheelElectricalSpec> {
        self.electrical.as_ref()
    }
}

/// Single-gimbal control moment gyro spec.
///
/// `wheel_axis_b_at_zero` is the rotor spin axis at gimbal angle δ = 0; it
/// must be orthogonal to the gimbal axis.
#[derive(Debug, Clone, PartialEq)]
pub struct CmgSpec {
    name: String,
    gimbal_axis_b: [f64; 3],
    wheel_axis_b_at_zero: [f64; 3],
    rotor_momentum_nms: f64,
    max_gimbal_rate_rad_s: f64,
    gimbal_limits_rad: Option<(f64, f64)>,
}

impl CmgSpec {
    pub fn new(
        name: impl Into<String>,
        gimbal_axis_b: [f64; 3],
        wheel_axis_b_at_zero: [f64; 3],
        rotor_momentum_nms: f64,
        max_gimbal_rate_rad_s: f64,
        gimbal_limits_rad: Option<(f64, f64)>,
    ) -> LeibnizResult<Self> {
        let gimbal_axis_b = require_unit_vec3(gimbal_axis_b, "cmg gimbal_axis_b")?;
        let wheel_axis_b_at_zero =
            require_unit_vec3(wheel_axis_b_at_zero, "cmg wheel_axis_b_at_zero")?;
        let spec = Self {
            name: name.into(),
            gimbal_axis_b,
            wheel_axis_b_at_zero,
            rotor_momentum_nms,
            max_gimbal_rate_rad_s,
            gimbal_limits_rad,
        };
        spec.validate()?;
        Ok(spec)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        validate_name(&self.name, "cmg")?;
        require_unit_vec3(self.gimbal_axis_b, "cmg gimbal_axis_b")?;
        require_unit_vec3(self.wheel_axis_b_at_zero, "cmg wheel_axis_b_at_zero")?;
        if dot3(self.gimbal_axis_b, self.wheel_axis_b_at_zero).abs() > AXIS_ORTHOGONALITY_TOLERANCE
        {
            return Err(LeibnizError::validation(
                "cmg gimbal_axis_b must be orthogonal to wheel_axis_b_at_zero",
            ));
        }
        require_positive_finite(self.rotor_momentum_nms, "cmg rotor_momentum_nms")?;
        require_positive_finite(self.max_gimbal_rate_rad_s, "cmg max_gimbal_rate_rad_s")?;
        if let Some((min_rad, max_rad)) = self.gimbal_limits_rad {
            if !min_rad.is_finite() || !max_rad.is_finite() {
                return Err(LeibnizError::validation(
                    "cmg gimbal_limits_rad must be finite",
                ));
            }
            if min_rad >= max_rad {
                return Err(LeibnizError::validation(
                    "cmg gimbal_limits_rad must satisfy min < max",
                ));
            }
        }
        Ok(())
    }

    pub fn name(&self) -> &str {
        &self.name
    }

    /// Gimbal axis, unit vector in the body frame.
    pub fn gimbal_axis_b(&self) -> [f64; 3] {
        self.gimbal_axis_b
    }

    /// Rotor spin axis at zero gimbal angle, unit vector in the body frame.
    pub fn wheel_axis_b_at_zero(&self) -> [f64; 3] {
        self.wheel_axis_b_at_zero
    }

    pub fn rotor_momentum_nms(&self) -> f64 {
        self.rotor_momentum_nms
    }

    pub fn max_gimbal_rate_rad_s(&self) -> f64 {
        self.max_gimbal_rate_rad_s
    }

    /// Optional (min, max) gimbal angle limits in rad.
    pub fn gimbal_limits_rad(&self) -> Option<(f64, f64)> {
        self.gimbal_limits_rad
    }
}

/// Magnetorquer actuator spec (dipole in A·m²).
///
/// `electrical` is the optional P5 electrical parameter group (coil
/// power in W); `None` keeps the pre-P5 behavior (no electrical model).
#[derive(Debug, Clone, PartialEq)]
pub struct MagnetorquerSpec {
    name: String,
    axis_b: [f64; 3],
    max_dipole_a_m2: f64,
    electrical: Option<MtqElectricalSpec>,
}

impl MagnetorquerSpec {
    pub fn new(
        name: impl Into<String>,
        axis_b: [f64; 3],
        max_dipole_a_m2: f64,
    ) -> LeibnizResult<Self> {
        let axis_b = require_unit_vec3(axis_b, "magnetorquer axis_b")?;
        let spec = Self {
            name: name.into(),
            axis_b,
            max_dipole_a_m2,
            electrical: None,
        };
        spec.validate()?;
        Ok(spec)
    }

    /// Attaches the optional electrical parameter group, re-running
    /// validation on the extended spec (the `Spacecraft::with_power`
    /// idiom).
    pub fn with_electrical(self, electrical: MtqElectricalSpec) -> LeibnizResult<Self> {
        let spec = Self {
            electrical: Some(electrical),
            ..self
        };
        spec.validate()?;
        Ok(spec)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        validate_name(&self.name, "magnetorquer")?;
        require_unit_vec3(self.axis_b, "magnetorquer axis_b")?;
        require_positive_finite(self.max_dipole_a_m2, "magnetorquer max_dipole_a_m2")?;
        if let Some(electrical) = &self.electrical {
            electrical.validate()?;
        }
        Ok(())
    }

    pub fn name(&self) -> &str {
        &self.name
    }

    /// Torquer dipole axis, unit vector in the body frame.
    pub fn axis_b(&self) -> [f64; 3] {
        self.axis_b
    }

    pub fn max_dipole_a_m2(&self) -> f64 {
        self.max_dipole_a_m2
    }

    /// Optional electrical parameter group (P5); `None` means no
    /// electrical model.
    pub fn electrical(&self) -> Option<&MtqElectricalSpec> {
        self.electrical.as_ref()
    }
}

/// Reaction wheel electrical parameter group (P5, units: power W).
///
/// `motor_efficiency` is the mechanical-to-electrical conversion
/// fraction in the half-open interval (0, 1] (`0.0` rejected, exactly
/// `1.0` accepted — the frozen program fraction convention);
/// `idle_power_w` is the standby draw in W (finite, non-negative;
/// exactly `0.0` accepted).
///
/// These params are consumed by the P5 load-composition ADCS actuator
/// source (`power/loads/adcs.rs`): per-wheel electrical power
/// `P = |τ·ω| / motor_efficiency + idle_power_w` (formula home
/// `wheel_electrical_power_w` there, not here).
#[derive(Debug, Clone, PartialEq)]
pub struct WheelElectricalSpec {
    motor_efficiency: f64,
    idle_power_w: f64,
}

impl WheelElectricalSpec {
    pub fn new(motor_efficiency: f64, idle_power_w: f64) -> LeibnizResult<Self> {
        let spec = Self {
            motor_efficiency,
            idle_power_w,
        };
        spec.validate()?;
        Ok(spec)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        crate::mission::power::validate_fraction_in_unit_interval(
            self.motor_efficiency,
            "reaction wheel motor_efficiency",
        )?;
        require_non_negative_finite(self.idle_power_w, "reaction wheel idle_power_w")?;
        Ok(())
    }

    /// Mechanical-to-electrical motor efficiency, dimensionless
    /// fraction in (0, 1].
    pub fn motor_efficiency(&self) -> f64 {
        self.motor_efficiency
    }

    /// Standby (idle) electrical draw in W, non-negative.
    pub fn idle_power_w(&self) -> f64 {
        self.idle_power_w
    }
}

/// Magnetorquer electrical parameter group (P5, units: power W).
///
/// `moment_constant_a_m2_per_a` (A·m² per A, finite and strictly
/// positive) is the coil dipole per amp of coil current: dipole
/// `m = k·I`, so the coil current is `I = m / k`. `resistance_ohm`
/// (ohm, finite and strictly positive) is the coil winding resistance.
///
/// P5 magnetorquer power closed form: `P = Σ (mᵢ / kᵢ)² · Rᵢ` over
/// coils (ohmic dissipation of the coil current). The formula home
/// itself is `power/loads/adcs.rs` `mtq_coil_power_w` — this type is
/// pure configuration consumed by that P5 load-composition source.
#[derive(Debug, Clone, PartialEq)]
pub struct MtqElectricalSpec {
    moment_constant_a_m2_per_a: f64,
    resistance_ohm: f64,
}

impl MtqElectricalSpec {
    pub fn new(moment_constant_a_m2_per_a: f64, resistance_ohm: f64) -> LeibnizResult<Self> {
        let spec = Self {
            moment_constant_a_m2_per_a,
            resistance_ohm,
        };
        spec.validate()?;
        Ok(spec)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        require_positive_finite(
            self.moment_constant_a_m2_per_a,
            "magnetorquer moment_constant_a_m2_per_a",
        )?;
        require_positive_finite(self.resistance_ohm, "magnetorquer resistance_ohm")?;
        Ok(())
    }

    /// Coil dipole per amp of coil current, A·m² per A (strictly
    /// positive): `I = m / k`.
    pub fn moment_constant_a_m2_per_a(&self) -> f64 {
        self.moment_constant_a_m2_per_a
    }

    /// Coil winding resistance in ohm (strictly positive).
    pub fn resistance_ohm(&self) -> f64 {
        self.resistance_ohm
    }
}

/// Rate gyro sensor spec (ARW/RRW noise densities, rad-based SI units).
///
/// ARW is the angle random walk density σ_v; RRW is the rate random walk /
/// bias instability density σ_u. `misalignment` is the combined scale and
/// misalignment matrix applied to the true rate; `None` means identity.
#[derive(Debug, Clone, PartialEq)]
pub struct GyroSpec {
    name: String,
    sample_rate_hz: f64,
    arw_rad_per_sqrt_s: f64,
    rrw_rad_per_s_per_sqrt_s: f64,
    initial_bias_sigma_rad_s: f64,
    misalignment: Option<[[f64; 3]; 3]>,
}

impl GyroSpec {
    pub fn new(
        name: impl Into<String>,
        sample_rate_hz: f64,
        arw_rad_per_sqrt_s: f64,
        rrw_rad_per_s_per_sqrt_s: f64,
        initial_bias_sigma_rad_s: f64,
        misalignment: Option<[[f64; 3]; 3]>,
    ) -> LeibnizResult<Self> {
        let spec = Self {
            name: name.into(),
            sample_rate_hz,
            arw_rad_per_sqrt_s,
            rrw_rad_per_s_per_sqrt_s,
            initial_bias_sigma_rad_s,
            misalignment,
        };
        spec.validate()?;
        Ok(spec)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        validate_name(&self.name, "gyro")?;
        require_positive_finite(self.sample_rate_hz, "gyro sample_rate_hz")?;
        require_non_negative_finite(self.arw_rad_per_sqrt_s, "gyro arw_rad_per_sqrt_s")?;
        require_non_negative_finite(
            self.rrw_rad_per_s_per_sqrt_s,
            "gyro rrw_rad_per_s_per_sqrt_s",
        )?;
        require_non_negative_finite(
            self.initial_bias_sigma_rad_s,
            "gyro initial_bias_sigma_rad_s",
        )?;
        if let Some(misalignment) = &self.misalignment {
            validate_misalignment(misalignment, "gyro")?;
        }
        Ok(())
    }

    pub fn name(&self) -> &str {
        &self.name
    }

    pub fn sample_rate_hz(&self) -> f64 {
        self.sample_rate_hz
    }

    /// Angle random walk density in rad/√s.
    pub fn arw_rad_per_sqrt_s(&self) -> f64 {
        self.arw_rad_per_sqrt_s
    }

    /// Rate random walk density in (rad/s)/√s.
    pub fn rrw_rad_per_s_per_sqrt_s(&self) -> f64 {
        self.rrw_rad_per_s_per_sqrt_s
    }

    pub fn initial_bias_sigma_rad_s(&self) -> f64 {
        self.initial_bias_sigma_rad_s
    }

    /// Optional combined scale/misalignment matrix; `None` means identity.
    pub fn misalignment(&self) -> Option<[[f64; 3]; 3]> {
        self.misalignment
    }
}

/// Star tracker sensor spec.
///
/// `q_bs` is the sensor-to-body mounting quaternion (it rotates sensor-frame
/// vectors into the body frame), scalar-first Hamilton `[qw, qx, qy, qz]`
/// per the frozen convention in `crate::math::numerics::quaternion`.
#[derive(Debug, Clone, PartialEq)]
pub struct StarTrackerSpec {
    name: String,
    sample_rate_hz: f64,
    q_bs: [f64; 4],
    sigma_cross_rad: f64,
    sigma_roll_rad: f64,
    sun_exclusion_rad: f64,
    earth_exclusion_rad: f64,
    max_rate_rad_s: f64,
}

impl StarTrackerSpec {
    #[allow(
        clippy::too_many_arguments,
        reason = "The named domain operation keeps validated physical inputs explicit; grouping them would obscure the contract."
    )]
    pub fn new(
        name: impl Into<String>,
        sample_rate_hz: f64,
        q_bs: [f64; 4],
        sigma_cross_rad: f64,
        sigma_roll_rad: f64,
        sun_exclusion_rad: f64,
        earth_exclusion_rad: f64,
        max_rate_rad_s: f64,
    ) -> LeibnizResult<Self> {
        let q_bs = normalized_unit_quat(q_bs, "star tracker q_bs")?;
        let spec = Self {
            name: name.into(),
            sample_rate_hz,
            q_bs,
            sigma_cross_rad,
            sigma_roll_rad,
            sun_exclusion_rad,
            earth_exclusion_rad,
            max_rate_rad_s,
        };
        spec.validate()?;
        Ok(spec)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        validate_name(&self.name, "star tracker")?;
        require_positive_finite(self.sample_rate_hz, "star tracker sample_rate_hz")?;
        require_unit_quat(self.q_bs, "star tracker q_bs")?;
        require_non_negative_finite(self.sigma_cross_rad, "star tracker sigma_cross_rad")?;
        require_non_negative_finite(self.sigma_roll_rad, "star tracker sigma_roll_rad")?;
        validate_exclusion_angle(self.sun_exclusion_rad, "star tracker sun_exclusion_rad")?;
        validate_exclusion_angle(self.earth_exclusion_rad, "star tracker earth_exclusion_rad")?;
        require_positive_finite(self.max_rate_rad_s, "star tracker max_rate_rad_s")?;
        Ok(())
    }

    pub fn name(&self) -> &str {
        &self.name
    }

    pub fn sample_rate_hz(&self) -> f64 {
        self.sample_rate_hz
    }

    /// Sensor-to-body mounting quaternion (rotates sensor-frame vectors into
    /// the body frame), scalar-first Hamilton `[qw, qx, qy, qz]`.
    pub fn q_bs(&self) -> [f64; 4] {
        self.q_bs
    }

    pub fn sigma_cross_rad(&self) -> f64 {
        self.sigma_cross_rad
    }

    pub fn sigma_roll_rad(&self) -> f64 {
        self.sigma_roll_rad
    }

    pub fn sun_exclusion_rad(&self) -> f64 {
        self.sun_exclusion_rad
    }

    pub fn earth_exclusion_rad(&self) -> f64 {
        self.earth_exclusion_rad
    }

    pub fn max_rate_rad_s(&self) -> f64 {
        self.max_rate_rad_s
    }
}

/// Magnetometer sensor spec (field noise/bias in tesla).
#[derive(Debug, Clone, PartialEq)]
pub struct MagnetometerSpec {
    name: String,
    sample_rate_hz: f64,
    sigma_t: f64,
    bias_b_t: [f64; 3],
    misalignment: Option<[[f64; 3]; 3]>,
}

impl MagnetometerSpec {
    pub fn new(
        name: impl Into<String>,
        sample_rate_hz: f64,
        sigma_t: f64,
        bias_b_t: [f64; 3],
        misalignment: Option<[[f64; 3]; 3]>,
    ) -> LeibnizResult<Self> {
        let spec = Self {
            name: name.into(),
            sample_rate_hz,
            sigma_t,
            bias_b_t,
            misalignment,
        };
        spec.validate()?;
        Ok(spec)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        validate_name(&self.name, "magnetometer")?;
        require_positive_finite(self.sample_rate_hz, "magnetometer sample_rate_hz")?;
        require_non_negative_finite(self.sigma_t, "magnetometer sigma_t")?;
        validate_finite_vec3(self.bias_b_t, "magnetometer bias_b_t")?;
        if let Some(misalignment) = &self.misalignment {
            validate_misalignment(misalignment, "magnetometer")?;
        }
        Ok(())
    }

    pub fn name(&self) -> &str {
        &self.name
    }

    pub fn sample_rate_hz(&self) -> f64 {
        self.sample_rate_hz
    }

    /// Per-axis measurement noise sigma in tesla.
    pub fn sigma_t(&self) -> f64 {
        self.sigma_t
    }

    /// Constant body-frame bias in tesla.
    pub fn bias_b_t(&self) -> [f64; 3] {
        self.bias_b_t
    }

    /// Optional combined scale/misalignment matrix; `None` means identity.
    pub fn misalignment(&self) -> Option<[[f64; 3]; 3]> {
        self.misalignment
    }
}

/// Sun sensor spec.
#[derive(Debug, Clone, PartialEq)]
pub struct SunSensorSpec {
    name: String,
    sample_rate_hz: f64,
    boresight_b: [f64; 3],
    fov_half_angle_rad: f64,
    sigma_rad: f64,
}

impl SunSensorSpec {
    pub fn new(
        name: impl Into<String>,
        sample_rate_hz: f64,
        boresight_b: [f64; 3],
        fov_half_angle_rad: f64,
        sigma_rad: f64,
    ) -> LeibnizResult<Self> {
        let boresight_b = require_unit_vec3(boresight_b, "sun sensor boresight_b")?;
        let spec = Self {
            name: name.into(),
            sample_rate_hz,
            boresight_b,
            fov_half_angle_rad,
            sigma_rad,
        };
        spec.validate()?;
        Ok(spec)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        validate_name(&self.name, "sun sensor")?;
        require_positive_finite(self.sample_rate_hz, "sun sensor sample_rate_hz")?;
        require_unit_vec3(self.boresight_b, "sun sensor boresight_b")?;
        if !self.fov_half_angle_rad.is_finite()
            || self.fov_half_angle_rad <= 0.0
            || self.fov_half_angle_rad > PI
        {
            return Err(LeibnizError::validation(
                "sun sensor fov_half_angle_rad must be a finite angle in (0, pi] rad",
            ));
        }
        require_non_negative_finite(self.sigma_rad, "sun sensor sigma_rad")?;
        Ok(())
    }

    pub fn name(&self) -> &str {
        &self.name
    }

    pub fn sample_rate_hz(&self) -> f64 {
        self.sample_rate_hz
    }

    /// Sensor boresight, unit vector in the body frame.
    pub fn boresight_b(&self) -> [f64; 3] {
        self.boresight_b
    }

    pub fn fov_half_angle_rad(&self) -> f64 {
        self.fov_half_angle_rad
    }

    pub fn sigma_rad(&self) -> f64 {
        self.sigma_rad
    }
}

/// Orbit knowledge available to the onboard attitude system.
///
/// Translational units follow the frozen program convention: km, km/s.
#[derive(Debug, Clone, PartialEq)]
pub enum OrbitKnowledgeSpec {
    /// Perfect (truth) orbit knowledge.
    Truth,
    /// GPS-like noisy orbit knowledge.
    GpsNoise {
        position_sigma_km: f64,
        velocity_sigma_km_s: f64,
    },
}

impl OrbitKnowledgeSpec {
    pub fn validate(&self) -> LeibnizResult<()> {
        match self {
            Self::Truth => Ok(()),
            Self::GpsNoise {
                position_sigma_km,
                velocity_sigma_km_s,
            } => {
                require_non_negative_finite(
                    *position_sigma_km,
                    "orbit knowledge position_sigma_km",
                )?;
                require_non_negative_finite(
                    *velocity_sigma_km_s,
                    "orbit knowledge velocity_sigma_km_s",
                )?;
                Ok(())
            }
        }
    }
}

/// Full attitude subsystem configuration: mass properties, actuators,
/// disturbance parameters, and sensors.
#[derive(Debug, Clone, PartialEq)]
pub struct AttitudeSubsystem {
    mass_properties: MassProperties,
    reaction_wheels: Vec<ReactionWheelSpec>,
    cmgs: Vec<CmgSpec>,
    magnetorquers: Vec<MagnetorquerSpec>,
    residual_dipole_b_a_m2: [f64; 3],
    cp_offset_aero_b_m: [f64; 3],
    cp_offset_srp_b_m: [f64; 3],
    gyros: Vec<GyroSpec>,
    star_trackers: Vec<StarTrackerSpec>,
    magnetometers: Vec<MagnetometerSpec>,
    sun_sensors: Vec<SunSensorSpec>,
    orbit_knowledge: Option<OrbitKnowledgeSpec>,
}

impl AttitudeSubsystem {
    pub fn new(mass_properties: MassProperties) -> Self {
        Self {
            mass_properties,
            reaction_wheels: Vec::new(),
            cmgs: Vec::new(),
            magnetorquers: Vec::new(),
            residual_dipole_b_a_m2: [0.0; 3],
            cp_offset_aero_b_m: [0.0; 3],
            cp_offset_srp_b_m: [0.0; 3],
            gyros: Vec::new(),
            star_trackers: Vec::new(),
            magnetometers: Vec::new(),
            sun_sensors: Vec::new(),
            orbit_knowledge: None,
        }
    }

    pub fn with_reaction_wheels(
        mut self,
        reaction_wheels: Vec<ReactionWheelSpec>,
    ) -> LeibnizResult<Self> {
        self.reaction_wheels = reaction_wheels;
        self.validate()?;
        Ok(self)
    }

    pub fn with_cmgs(mut self, cmgs: Vec<CmgSpec>) -> LeibnizResult<Self> {
        self.cmgs = cmgs;
        self.validate()?;
        Ok(self)
    }

    pub fn with_magnetorquers(
        mut self,
        magnetorquers: Vec<MagnetorquerSpec>,
    ) -> LeibnizResult<Self> {
        self.magnetorquers = magnetorquers;
        self.validate()?;
        Ok(self)
    }

    /// Residual magnetic dipole in the body frame, A·m².
    pub fn with_residual_dipole(mut self, residual_dipole_b_a_m2: [f64; 3]) -> LeibnizResult<Self> {
        self.residual_dipole_b_a_m2 = residual_dipole_b_a_m2;
        self.validate()?;
        Ok(self)
    }

    /// Center-of-pressure offsets (aero and SRP) from the body origin, meters.
    pub fn with_cp_offsets(mut self, aero_b_m: [f64; 3], srp_b_m: [f64; 3]) -> LeibnizResult<Self> {
        self.cp_offset_aero_b_m = aero_b_m;
        self.cp_offset_srp_b_m = srp_b_m;
        self.validate()?;
        Ok(self)
    }

    pub fn with_gyros(mut self, gyros: Vec<GyroSpec>) -> LeibnizResult<Self> {
        self.gyros = gyros;
        self.validate()?;
        Ok(self)
    }

    pub fn with_star_trackers(
        mut self,
        star_trackers: Vec<StarTrackerSpec>,
    ) -> LeibnizResult<Self> {
        self.star_trackers = star_trackers;
        self.validate()?;
        Ok(self)
    }

    pub fn with_magnetometers(
        mut self,
        magnetometers: Vec<MagnetometerSpec>,
    ) -> LeibnizResult<Self> {
        self.magnetometers = magnetometers;
        self.validate()?;
        Ok(self)
    }

    pub fn with_sun_sensors(mut self, sun_sensors: Vec<SunSensorSpec>) -> LeibnizResult<Self> {
        self.sun_sensors = sun_sensors;
        self.validate()?;
        Ok(self)
    }

    pub fn with_orbit_knowledge(
        mut self,
        orbit_knowledge: OrbitKnowledgeSpec,
    ) -> LeibnizResult<Self> {
        self.orbit_knowledge = Some(orbit_knowledge);
        self.validate()?;
        Ok(self)
    }

    pub fn validate(&self) -> LeibnizResult<()> {
        self.mass_properties.validate()?;
        let sensor_count = self
            .gyros
            .len()
            .checked_add(self.star_trackers.len())
            .and_then(|value| value.checked_add(self.magnetometers.len()))
            .and_then(|value| value.checked_add(self.sun_sensors.len()))
            .and_then(|value| value.checked_add(usize::from(self.orbit_knowledge.is_some())))
            .ok_or_else(|| {
                LeibnizError::validation("attitude sensor-count arithmetic overflowed")
            })?;
        if sensor_count > MAX_ATTITUDE_SENSOR_CHANNELS {
            return Err(LeibnizError::validation(format!(
                "attitude subsystem has {sensor_count} sensor channels, exceeding ceiling {MAX_ATTITUDE_SENSOR_CHANNELS}"
            )));
        }
        validate_category(
            &self.reaction_wheels,
            ReactionWheelSpec::name,
            ReactionWheelSpec::validate,
            "reaction wheel",
        )?;
        validate_category(&self.cmgs, CmgSpec::name, CmgSpec::validate, "cmg")?;
        validate_category(
            &self.magnetorquers,
            MagnetorquerSpec::name,
            MagnetorquerSpec::validate,
            "magnetorquer",
        )?;
        validate_category(&self.gyros, GyroSpec::name, GyroSpec::validate, "gyro")?;
        validate_category(
            &self.star_trackers,
            StarTrackerSpec::name,
            StarTrackerSpec::validate,
            "star tracker",
        )?;
        validate_category(
            &self.magnetometers,
            MagnetometerSpec::name,
            MagnetometerSpec::validate,
            "magnetometer",
        )?;
        validate_category(
            &self.sun_sensors,
            SunSensorSpec::name,
            SunSensorSpec::validate,
            "sun sensor",
        )?;
        validate_finite_vec3(
            self.residual_dipole_b_a_m2,
            "attitude subsystem residual_dipole_b_a_m2",
        )?;
        validate_finite_vec3(
            self.cp_offset_aero_b_m,
            "attitude subsystem cp_offset_aero_b_m",
        )?;
        validate_finite_vec3(
            self.cp_offset_srp_b_m,
            "attitude subsystem cp_offset_srp_b_m",
        )?;
        if let Some(orbit_knowledge) = &self.orbit_knowledge {
            orbit_knowledge.validate()?;
        }
        Ok(())
    }

    pub fn mass_properties(&self) -> &MassProperties {
        &self.mass_properties
    }

    pub fn reaction_wheels(&self) -> &[ReactionWheelSpec] {
        &self.reaction_wheels
    }

    pub fn cmgs(&self) -> &[CmgSpec] {
        &self.cmgs
    }

    pub fn magnetorquers(&self) -> &[MagnetorquerSpec] {
        &self.magnetorquers
    }

    /// Residual magnetic dipole in the body frame, A·m².
    pub fn residual_dipole_b_a_m2(&self) -> [f64; 3] {
        self.residual_dipole_b_a_m2
    }

    /// Aerodynamic center-of-pressure offset in the body frame, meters.
    pub fn cp_offset_aero_b_m(&self) -> [f64; 3] {
        self.cp_offset_aero_b_m
    }

    /// SRP center-of-pressure offset in the body frame, meters.
    pub fn cp_offset_srp_b_m(&self) -> [f64; 3] {
        self.cp_offset_srp_b_m
    }

    pub fn gyros(&self) -> &[GyroSpec] {
        &self.gyros
    }

    pub fn star_trackers(&self) -> &[StarTrackerSpec] {
        &self.star_trackers
    }

    pub fn magnetometers(&self) -> &[MagnetometerSpec] {
        &self.magnetometers
    }

    pub fn sun_sensors(&self) -> &[SunSensorSpec] {
        &self.sun_sensors
    }

    pub fn orbit_knowledge(&self) -> Option<&OrbitKnowledgeSpec> {
        self.orbit_knowledge.as_ref()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        math::numerics::math::normalize3,
        mission::spacecraft::{PhysicalProperties, Spacecraft},
    };

    const IDENTITY_3X3: [[f64; 3]; 3] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

    fn diag(a: f64, b: f64, c: f64) -> [[f64; 3]; 3] {
        [[a, 0.0, 0.0], [0.0, b, 0.0], [0.0, 0.0, c]]
    }

    fn mass_properties() -> MassProperties {
        MassProperties::new(diag(10.0, 20.0, 25.0), [0.0; 3])
            .expect("diagonal SPD inertia should build")
    }

    fn wheel(name: &str, spin_axis_b: [f64; 3]) -> ReactionWheelSpec {
        ReactionWheelSpec::new(name, spin_axis_b, 0.2, 15.0, 0.05)
            .expect("valid reaction wheel should build")
    }

    fn magnetorquer(name: &str) -> MagnetorquerSpec {
        MagnetorquerSpec::new(name, [0.0, 0.0, 1.0], 10.0).expect("valid magnetorquer should build")
    }

    fn gyro(name: &str) -> GyroSpec {
        GyroSpec::new(name, 200.0, 1.0e-5, 1.0e-7, 1.0e-4, None).expect("valid gyro should build")
    }

    fn star_tracker(name: &str) -> StarTrackerSpec {
        StarTrackerSpec::new(
            name,
            4.0,
            [1.0, 0.0, 0.0, 0.0],
            1.0e-5,
            5.0e-5,
            0.5,
            0.3,
            0.05,
        )
        .expect("valid star tracker should build")
    }

    fn magnetometer(name: &str) -> MagnetometerSpec {
        MagnetometerSpec::new(name, 10.0, 1.0e-8, [0.0; 3], None)
            .expect("valid magnetometer should build")
    }

    fn sun_sensor(name: &str) -> SunSensorSpec {
        SunSensorSpec::new(name, 5.0, [1.0, 0.0, 0.0], 0.8, 1.0e-3)
            .expect("valid sun sensor should build")
    }

    fn cmg(name: &str) -> CmgSpec {
        CmgSpec::new(name, [0.0, 0.0, 1.0], [1.0, 0.0, 0.0], 50.0, 1.5, None)
            .expect("valid cmg should build")
    }

    #[test]
    fn attitude_hardware_and_sensor_caps_accept_exact_and_reject_plus_one() {
        let wheels = (0..MAX_SPACECRAFT_HARDWARE_ITEMS_PER_CATEGORY)
            .map(|index| wheel(&format!("rw-{index}"), [1.0, 0.0, 0.0]))
            .collect::<Vec<_>>();
        AttitudeSubsystem::new(mass_properties())
            .with_reaction_wheels(wheels.clone())
            .expect("the exact reaction-wheel category ceiling should validate");
        let mut too_many_wheels = wheels;
        too_many_wheels.push(wheel("rw-over", [1.0, 0.0, 0.0]));
        assert!(
            AttitudeSubsystem::new(mass_properties())
                .with_reaction_wheels(too_many_wheels)
                .is_err()
        );

        let gyros = (0..MAX_ATTITUDE_SENSOR_CHANNELS)
            .map(|index| gyro(&format!("gyro-{index}")))
            .collect::<Vec<_>>();
        AttitudeSubsystem::new(mass_properties())
            .with_gyros(gyros.clone())
            .expect("the exact aggregate sensor ceiling should validate");
        let mut too_many_gyros = gyros;
        too_many_gyros.push(gyro("gyro-over"));
        assert!(
            AttitudeSubsystem::new(mass_properties())
                .with_gyros(too_many_gyros)
                .is_err()
        );
    }

    #[test]
    fn attitude_item_names_are_byte_bounded() {
        let exact = "x".repeat(crate::mission::spacecraft::MAX_SPACECRAFT_ITEM_NAME_BYTES);
        assert!(ReactionWheelSpec::new(exact, [1.0, 0.0, 0.0], 0.2, 15.0, 0.05).is_ok());
        let oversized = "x".repeat(crate::mission::spacecraft::MAX_SPACECRAFT_ITEM_NAME_BYTES + 1);
        assert!(ReactionWheelSpec::new(oversized, [1.0, 0.0, 0.0], 0.2, 15.0, 0.05).is_err());
    }

    fn full_subsystem() -> AttitudeSubsystem {
        AttitudeSubsystem::new(mass_properties())
            .with_reaction_wheels(vec![
                wheel("rw1", [1.0, 0.0, 0.0]),
                wheel("rw2", [0.0, 1.0, 0.0]),
                wheel("rw3", [0.0, 0.0, 1.0]),
            ])
            .expect("reaction wheels should be accepted")
            .with_magnetorquers(vec![magnetorquer("mtq1")])
            .expect("magnetorquer should be accepted")
            .with_gyros(vec![gyro("gyro1")])
            .expect("gyro should be accepted")
            .with_star_trackers(vec![star_tracker("st1")])
            .expect("star tracker should be accepted")
    }

    #[test]
    fn constructors_store_canonical_unit_axes_and_quaternions() {
        let scale = 1.0 + 5.0e-10;

        let wheel = ReactionWheelSpec::new("rw", [scale, 0.0, 0.0], 0.2, 15.0, 0.05)
            .expect("near-unit wheel axis should be canonicalized");
        assert_eq!(wheel.spin_axis_b(), [1.0, 0.0, 0.0]);

        let cmg = CmgSpec::new("cmg", [0.0, 0.0, scale], [scale, 0.0, 0.0], 50.0, 1.5, None)
            .expect("near-unit orthogonal CMG axes should be canonicalized");
        assert_eq!(cmg.gimbal_axis_b(), [0.0, 0.0, 1.0]);
        assert_eq!(cmg.wheel_axis_b_at_zero(), [1.0, 0.0, 0.0]);

        let magnetorquer = MagnetorquerSpec::new("mtq", [0.0, scale, 0.0], 10.0)
            .expect("near-unit magnetorquer axis should be canonicalized");
        assert_eq!(magnetorquer.axis_b(), [0.0, 1.0, 0.0]);

        let tracker = StarTrackerSpec::new(
            "tracker",
            4.0,
            [0.5 * scale; 4],
            1.0e-5,
            5.0e-5,
            0.5,
            0.3,
            0.05,
        )
        .expect("near-unit tracker quaternion should be canonicalized");
        assert_eq!(tracker.q_bs(), [0.5; 4]);

        let sensor = SunSensorSpec::new("sun", 5.0, [0.0, scale, 0.0], 0.8, 1.0e-3)
            .expect("near-unit sun-sensor boresight should be canonicalized");
        assert_eq!(sensor.boresight_b(), [0.0, 1.0, 0.0]);
    }

    #[test]
    fn mass_properties_diagonal_spd_passes_and_reports_principal_moments() {
        let properties = mass_properties();

        let moments = properties.principal_moments_kg_m2();
        let expected = [10.0, 20.0, 25.0];
        for i in 0..3 {
            assert!(
                (moments[i] - expected[i]).abs() <= 1.0e-12,
                "principal moment {i} mismatch: actual={}, expected={}",
                moments[i],
                expected[i]
            );
        }
        assert_eq!(properties.com_offset_b_m(), [0.0; 3]);
    }

    #[test]
    fn mass_properties_rejects_non_symmetric_inertia() {
        let mut inertia = diag(10.0, 20.0, 25.0);
        inertia[0][1] = 1.0;
        inertia[1][0] = 2.0;

        assert!(MassProperties::new(inertia, [0.0; 3]).is_err());
    }

    #[test]
    fn mass_properties_rejects_negative_definite_inertia() {
        let err = MassProperties::new(diag(-1.0, 1.0, 1.0), [0.0; 3])
            .expect_err("negative-definite inertia should be rejected");

        assert!(err.to_string().contains("positive definite"));
    }

    #[test]
    fn mass_properties_rejects_triangle_inequality_violation() {
        let err = MassProperties::new(diag(1.0, 1.0, 3.0), [0.0; 3])
            .expect_err("1 + 1 < 3 should violate the triangle inequality");

        assert!(err.to_string().contains("triangle inequality"));
    }

    #[test]
    fn mass_properties_rejects_non_finite_entry() {
        let mut inertia = diag(10.0, 20.0, 25.0);
        inertia[2][2] = f64::NAN;

        assert!(MassProperties::new(inertia, [0.0; 3]).is_err());
    }

    #[test]
    fn mass_properties_rejects_non_finite_com_offset() {
        assert!(MassProperties::new(diag(10.0, 20.0, 25.0), [0.0, f64::INFINITY, 0.0]).is_err());
    }

    #[test]
    fn mass_properties_off_diagonal_spd_matches_nalgebra_eigenvalues() {
        let inertia = [[10.0, 1.0, 0.0], [1.0, 20.0, 2.0], [0.0, 2.0, 25.0]];

        let properties = MassProperties::new(inertia, [0.0; 3])
            .expect("off-diagonal symmetric SPD inertia should build");
        let moments = properties.principal_moments_kg_m2();

        let matrix = nalgebra::Matrix3::new(
            inertia[0][0],
            inertia[0][1],
            inertia[0][2],
            inertia[1][0],
            inertia[1][1],
            inertia[1][2],
            inertia[2][0],
            inertia[2][1],
            inertia[2][2],
        );
        let eigen = nalgebra::SymmetricEigen::new(matrix);
        let mut expected = [
            eigen.eigenvalues[0],
            eigen.eigenvalues[1],
            eigen.eigenvalues[2],
        ];
        expected.sort_by(f64::total_cmp);

        for i in 0..3 {
            assert!(
                (moments[i] - expected[i]).abs() <= 1.0e-10,
                "principal moment {i} mismatch: actual={}, expected={}",
                moments[i],
                expected[i]
            );
        }
    }

    #[test]
    fn reaction_wheel_valid_spec_passes() {
        let spec = wheel("rw1", [1.0, 0.0, 0.0]);

        assert_eq!(spec.name(), "rw1");
        assert_eq!(spec.spin_axis_b(), [1.0, 0.0, 0.0]);
        assert_eq!(spec.max_torque_nm(), 0.2);
        assert_eq!(spec.max_momentum_nms(), 15.0);
        assert_eq!(spec.rotor_inertia_kg_m2(), 0.05);
    }

    #[test]
    fn reaction_wheel_rejects_non_unit_axis() {
        assert!(ReactionWheelSpec::new("rw1", [1.0, 1.0, 0.0], 0.2, 15.0, 0.05).is_err());
    }

    #[test]
    fn reaction_wheel_rejects_zero_max_torque() {
        assert!(ReactionWheelSpec::new("rw1", [1.0, 0.0, 0.0], 0.0, 15.0, 0.05).is_err());
    }

    #[test]
    fn reaction_wheel_rejects_negative_rotor_inertia() {
        assert!(ReactionWheelSpec::new("rw1", [1.0, 0.0, 0.0], 0.2, 15.0, -0.05).is_err());
    }

    #[test]
    fn cmg_orthogonal_axes_pass() {
        let spec = cmg("cmg1");

        assert_eq!(spec.gimbal_axis_b(), [0.0, 0.0, 1.0]);
        assert_eq!(spec.wheel_axis_b_at_zero(), [1.0, 0.0, 0.0]);
        assert_eq!(spec.gimbal_limits_rad(), None);
    }

    #[test]
    fn cmg_rejects_non_orthogonal_wheel_axis() {
        let wheel_axis = normalize3([0.0, 0.1, 0.995]).expect("axis should normalize");

        let err = CmgSpec::new("cmg1", [0.0, 0.0, 1.0], wheel_axis, 50.0, 1.5, None)
            .expect_err("non-orthogonal wheel axis should be rejected");

        assert!(err.to_string().contains("orthogonal"));
    }

    #[test]
    fn cmg_rejects_inverted_gimbal_limits() {
        assert!(
            CmgSpec::new(
                "cmg1",
                [0.0, 0.0, 1.0],
                [1.0, 0.0, 0.0],
                50.0,
                1.5,
                Some((0.5, 0.1)),
            )
            .is_err()
        );
    }

    #[test]
    fn magnetorquer_rejects_empty_name_and_non_positive_dipole() {
        assert!(MagnetorquerSpec::new("   ", [0.0, 0.0, 1.0], 10.0).is_err());
        assert!(MagnetorquerSpec::new("mtq1", [0.0, 0.0, 1.0], 0.0).is_err());
        assert!(MagnetorquerSpec::new("mtq1", [0.0, 0.0, 1.0], -1.0).is_err());
    }

    #[test]
    fn sensor_specs_reject_empty_names() {
        assert!(GyroSpec::new("  ", 200.0, 1.0e-5, 1.0e-7, 1.0e-4, None).is_err());
        assert!(
            StarTrackerSpec::new(
                "",
                4.0,
                [1.0, 0.0, 0.0, 0.0],
                1.0e-5,
                5.0e-5,
                0.5,
                0.3,
                0.05,
            )
            .is_err()
        );
        assert!(MagnetometerSpec::new("", 10.0, 1.0e-8, [0.0; 3], None).is_err());
        assert!(SunSensorSpec::new("", 5.0, [1.0, 0.0, 0.0], 0.8, 1.0e-3).is_err());
    }

    #[test]
    fn sensor_specs_reject_non_positive_sample_rate() {
        assert!(GyroSpec::new("gyro1", 0.0, 1.0e-5, 1.0e-7, 1.0e-4, None).is_err());
        assert!(
            StarTrackerSpec::new(
                "st1",
                -1.0,
                [1.0, 0.0, 0.0, 0.0],
                1.0e-5,
                5.0e-5,
                0.5,
                0.3,
                0.05,
            )
            .is_err()
        );
        assert!(MagnetometerSpec::new("mag1", 0.0, 1.0e-8, [0.0; 3], None).is_err());
        assert!(SunSensorSpec::new("css1", 0.0, [1.0, 0.0, 0.0], 0.8, 1.0e-3).is_err());
    }

    #[test]
    fn sensor_specs_reject_negative_sigma() {
        assert!(GyroSpec::new("gyro1", 200.0, -1.0e-5, 1.0e-7, 1.0e-4, None).is_err());
        assert!(
            StarTrackerSpec::new(
                "st1",
                4.0,
                [1.0, 0.0, 0.0, 0.0],
                -1.0e-5,
                5.0e-5,
                0.5,
                0.3,
                0.05,
            )
            .is_err()
        );
        assert!(MagnetometerSpec::new("mag1", 10.0, -1.0e-8, [0.0; 3], None).is_err());
        assert!(SunSensorSpec::new("css1", 5.0, [1.0, 0.0, 0.0], 0.8, -1.0e-3).is_err());
    }

    #[test]
    fn star_tracker_rejects_non_unit_quaternion() {
        let err = StarTrackerSpec::new(
            "st1",
            4.0,
            [1.0, 1.0, 0.0, 0.0],
            1.0e-5,
            5.0e-5,
            0.5,
            0.3,
            0.05,
        )
        .expect_err("non-unit q_bs should be rejected");

        assert!(err.to_string().contains("unit quaternion"));
    }

    #[test]
    fn sun_sensor_rejects_fov_out_of_range() {
        assert!(SunSensorSpec::new("css1", 5.0, [1.0, 0.0, 0.0], 0.0, 1.0e-3).is_err());
        assert!(SunSensorSpec::new("css1", 5.0, [1.0, 0.0, 0.0], PI + 0.1, 1.0e-3).is_err());
        assert!(SunSensorSpec::new("css1", 5.0, [1.0, 0.0, 0.0], PI, 1.0e-3).is_ok());
    }

    #[test]
    fn gyro_rejects_singular_misalignment() {
        assert!(
            GyroSpec::new("gyro1", 200.0, 1.0e-5, 1.0e-7, 1.0e-4, Some([[0.0; 3]; 3])).is_err()
        );
        assert!(GyroSpec::new("gyro1", 200.0, 1.0e-5, 1.0e-7, 1.0e-4, Some(IDENTITY_3X3)).is_ok());
    }

    #[test]
    fn orbit_knowledge_gps_noise_rejects_negative_sigma() {
        assert!(OrbitKnowledgeSpec::Truth.validate().is_ok());
        assert!(
            OrbitKnowledgeSpec::GpsNoise {
                position_sigma_km: 0.01,
                velocity_sigma_km_s: 1.0e-5,
            }
            .validate()
            .is_ok()
        );
        assert!(
            OrbitKnowledgeSpec::GpsNoise {
                position_sigma_km: -0.01,
                velocity_sigma_km_s: 1.0e-5,
            }
            .validate()
            .is_err()
        );
    }

    #[test]
    fn attitude_subsystem_builder_chain_passes() {
        let subsystem = full_subsystem()
            .with_cmgs(vec![cmg("cmg1")])
            .expect("cmg should be accepted")
            .with_magnetometers(vec![magnetometer("mag1")])
            .expect("magnetometer should be accepted")
            .with_sun_sensors(vec![sun_sensor("css1")])
            .expect("sun sensor should be accepted")
            .with_residual_dipole([0.1, 0.0, -0.05])
            .expect("residual dipole should be accepted")
            .with_cp_offsets([0.01, 0.0, 0.0], [0.02, 0.0, 0.0])
            .expect("cp offsets should be accepted")
            .with_orbit_knowledge(OrbitKnowledgeSpec::Truth)
            .expect("orbit knowledge should be accepted");

        assert_eq!(subsystem.reaction_wheels().len(), 3);
        assert_eq!(subsystem.cmgs().len(), 1);
        assert_eq!(subsystem.magnetorquers().len(), 1);
        assert_eq!(subsystem.gyros().len(), 1);
        assert_eq!(subsystem.star_trackers().len(), 1);
        assert_eq!(subsystem.magnetometers().len(), 1);
        assert_eq!(subsystem.sun_sensors().len(), 1);
        assert_eq!(subsystem.residual_dipole_b_a_m2(), [0.1, 0.0, -0.05]);
        assert_eq!(subsystem.cp_offset_aero_b_m(), [0.01, 0.0, 0.0]);
        assert_eq!(subsystem.cp_offset_srp_b_m(), [0.02, 0.0, 0.0]);
        assert_eq!(
            subsystem.orbit_knowledge(),
            Some(&OrbitKnowledgeSpec::Truth)
        );
        assert!(subsystem.validate().is_ok());
    }

    #[test]
    fn attitude_subsystem_rejects_duplicate_wheel_names() {
        let err = AttitudeSubsystem::new(mass_properties())
            .with_reaction_wheels(vec![
                wheel("rw1", [1.0, 0.0, 0.0]),
                wheel("rw1", [0.0, 1.0, 0.0]),
            ])
            .expect_err("duplicate wheel names should be rejected");

        assert!(err.to_string().contains("unique"));
    }

    #[test]
    fn attitude_subsystem_allows_duplicate_names_across_categories() {
        let subsystem = AttitudeSubsystem::new(mass_properties())
            .with_reaction_wheels(vec![wheel("a", [1.0, 0.0, 0.0])])
            .expect("wheel named 'a' should be accepted")
            .with_magnetorquers(vec![magnetorquer("a")])
            .expect("magnetorquer named 'a' should coexist with wheel named 'a'");

        assert_eq!(subsystem.reaction_wheels()[0].name(), "a");
        assert_eq!(subsystem.magnetorquers()[0].name(), "a");
    }

    #[test]
    fn attitude_subsystem_rejects_invalid_child_spec() {
        let invalid_wheel = ReactionWheelSpec {
            name: "rw_bad".to_string(),
            spin_axis_b: [1.0, 1.0, 0.0],
            max_torque_nm: 0.2,
            max_momentum_nms: 15.0,
            rotor_inertia_kg_m2: 0.05,
            electrical: None,
        };

        let err = AttitudeSubsystem::new(mass_properties())
            .with_reaction_wheels(vec![invalid_wheel])
            .expect_err("invalid child spec should propagate a validation error");

        assert!(err.to_string().contains("unit vector"));
    }

    #[test]
    fn spacecraft_with_attitude_carries_subsystem_through() {
        let physical =
            PhysicalProperties::new(100.0, 1.0, 2.2, 1.5).expect("physical should build");

        let spacecraft = Spacecraft::new(physical)
            .expect("spacecraft should build")
            .with_attitude(full_subsystem())
            .expect("spacecraft should accept a valid attitude subsystem");

        let attitude = spacecraft
            .attitude()
            .expect("attitude subsystem should be present");
        assert_eq!(attitude.mass_properties(), &mass_properties());
        assert_eq!(attitude.reaction_wheels().len(), 3);
    }

    #[test]
    fn spacecraft_without_attitude_still_validates() {
        let physical =
            PhysicalProperties::new(100.0, 1.0, 2.2, 1.5).expect("physical should build");

        let spacecraft = Spacecraft::new(physical).expect("spacecraft should build");

        assert!(spacecraft.attitude().is_none());
        assert!(spacecraft.validate().is_ok());
    }
}
