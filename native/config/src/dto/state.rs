//! Mirror DTO for [`native_core::mission::spacecraft::SpacecraftState`].

use serde::Deserialize;

/// Mirror of a [`native_core::mission::spacecraft::SpacecraftState`].
///
/// The layout is selected by the internally tagged `layout.type` field, mapping
/// onto the public `SpacecraftState` constructors (`translational`,
/// `translational_mass`, `hamiltonian`). The `frame` carries both the name and
/// its semantics so the correct `FrameSpec` constructor is chosen.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct SpacecraftStateDto {
    /// Time tag for this state.
    pub time: TimeTagDto,
    /// Reference frame (name + semantics).
    pub frame: FrameSpecDto,
    /// State layout and its payload.
    pub layout: StateLayoutDto,
}

/// Mirror of [`native_core::mission::spacecraft::TimeTag`].
///
/// Internally tagged on `type`; the value is unit-suffixed per semantics.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum TimeTagDto {
    /// Ephemeris time (TDB seconds past J2000).
    EphemerisTime { epoch_et_s: f64 },
    /// Seconds relative to the request boundary.
    RelativeSeconds { seconds: f64 },
    /// Non-dimensional time (e.g. CR3BP).
    Nondimensional { tau: f64 },
}

/// Mirror of [`native_core::mission::spacecraft::FrameSpec`].
///
/// `semantics` selects which `FrameSpec` constructor is used.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct FrameSpecDto {
    /// Frame name (e.g. `"J2000"`).
    pub name: String,
    /// Frame semantics; defaults to physical Cartesian.
    #[serde(default)]
    pub semantics: FrameSemanticsDto,
}

/// Mirror of [`native_core::mission::spacecraft::FrameSemantics`].
#[derive(Debug, Clone, Copy, Default, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum FrameSemanticsDto {
    /// Physical Cartesian position/velocity.
    #[default]
    PhysicalCartesian,
    /// Rotating non-dimensional (CR3BP) coordinates.
    RotatingNondimensional,
    /// Hamiltonian canonical coordinates.
    HamiltonianCanonical,
}

/// Mirror of the supported [`native_core::runtime::state_layout::StateLayout`]
/// variants, carrying the encoded values inline.
///
/// Internally tagged on `type`.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum StateLayoutDto {
    /// Position + velocity (6 elements).
    Translational {
        position_km: [f64; 3],
        velocity_kms: [f64; 3],
    },
    /// Position + velocity + mass (7 elements).
    TranslationalMass {
        position_km: [f64; 3],
        velocity_kms: [f64; 3],
        mass_kg: f64,
    },
    /// Hamiltonian canonical q/p (6 elements).
    Hamiltonian { q: [f64; 3], p: [f64; 3] },
    /// Rigid-body state used by attitude, ADCS, and coupled RPO components.
    RigidBody {
        /// Whether the rigid-body layout carries translational position and
        /// velocity before the attitude state.
        coupled: bool,
        /// Whether the rigid-body layout carries a mass state after the
        /// translational block.
        has_mass: bool,
        /// Number of reaction-wheel momentum states.
        wheel_count: u8,
        /// Number of CMG gimbal-angle states.
        gimbal_count: u8,
        /// Translational state, required exactly when `coupled` is true.
        #[serde(default)]
        translational_km: Option<RigidBodyTranslationalDto>,
        /// Mass state, required exactly when `has_mass` is true.
        #[serde(default)]
        mass_kg: Option<f64>,
        /// Initial body-to-inertial quaternion, scalar-first Hamilton.
        attitude_q_bi: [f64; 4],
        /// Initial body angular rate, rad/s.
        angular_rate_rad_s: [f64; 3],
        /// Initial wheel momentum states, N*m*s.
        #[serde(default)]
        wheel_momenta_nms: Vec<f64>,
        /// Initial CMG gimbal angles, rad.
        #[serde(default)]
        gimbal_angles_rad: Vec<f64>,
    },
    /// A flat state vector decoded against an explicit core
    /// [`StateLayout`](native_core::runtime::state_layout::StateLayout). The
    /// vector length must match the layout's expected dimension; the mismatch is
    /// validated by the core `decode` path.
    StateVector {
        /// Layout selector (`translational6`, `translational_mass7`,
        /// `hamiltonian6`).
        layout: StateVectorLayoutDto,
        /// Flat state vector.
        state_vector: Vec<f64>,
    },
}

/// Translational block for a coupled rigid-body state.
#[derive(Debug, Clone, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(deny_unknown_fields)]
pub struct RigidBodyTranslationalDto {
    /// Position in the inertial frame, km.
    pub position_km: [f64; 3],
    /// Velocity in the inertial frame, km/s.
    pub velocity_kms: [f64; 3],
}

/// Selector for the core [`StateLayout`](native_core::runtime::state_layout::StateLayout)
/// variants that the public `from_state_vector` API accepts.
#[derive(Debug, Clone, Copy, Deserialize)]
#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[serde(rename_all = "snake_case")]
pub enum StateVectorLayoutDto {
    /// Position + velocity (6 elements).
    Translational6,
    /// Position + velocity + mass (7 elements).
    TranslationalMass7,
    /// Hamiltonian canonical q/p (6 elements).
    Hamiltonian6,
}
