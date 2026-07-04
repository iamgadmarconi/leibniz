# Spacecraft — Current State

## Overview

The spacecraft component defines configuration types (Spacecraft, PhysicalProperties, propulsion, payloads, optional attitude subsystem, optional comms subsystem, docking ports), a typed state value object (SpacecraftState) with multiple layout semantics, and the bindings/Python layers that transport these across the FFI boundary.

M8 adds the RPO-facing mission surface: `DockingPort` (body-fixed port with a meters lever arm and unit orthogonal boresight/reference axes), `Spacecraft::with_docking_ports` / `docking_ports`, the backward-compatible `PayloadSpec` extension (optional boresight/reference directions, FOV geometry, pointing requirement), `PointingRequirement` / `PointingStabilityRequirement`, and the relocation of `FovGeometry` to its single home `native/core/src/mission/fov.rs` (re-exported from `analysis::coverage::sensor` so every existing coverage/access call site compiles unchanged). Consumers: the RPO relative-state and target-ephemeris code ([rpo.md](rpo.md)) and the plan milestones M9–M11 (guidance, docking capture, payload assessment).

## FROZEN Conventions

- **Docking-port units**: `DockingPort::position_b_m` is the body-frame lever
  arm in SI METERS (rotational program units); orbital states stay km/km/s.
  The meters↔km conversions live at the single named conversion point inside
  `PortRelativeState::compute` (`native/core/src/dynamics/rpo/relative.rs:276`
  — see [rpo.md](rpo.md)), never in the mission types.
- **Port/payload axis conventions**: `boresight_b` is the outward approach
  (or instrument line-of-sight) axis and `reference_b` the roll-reference
  direction; both are unit vectors within `1e-9`, mutually orthogonal within
  `1e-9`, in the body frame.
- **`FovGeometry` single home**: `native/core/src/mission/fov.rs` (moved
  verbatim from `analysis/coverage/sensor.rs` in M8 so the mission-layer
  `PayloadSpec` can reference FOV geometry without a mission→analysis
  dependency); `analysis::coverage::sensor` re-exports it
  (`pub use crate::mission::fov::FovGeometry`,
  `native/core/src/analysis/coverage/sensor.rs:11`).
- **Requirement vs assessment**: `PointingRequirement` /
  `PointingStabilityRequirement` are the mission-layer DECLARATION; they
  deliberately mirror (but stay independent of) the analysis-side
  `PointingConfig` / `StabilityConfig` in
  `native/core/src/analysis/adcs/pointing.rs` — mission declares, analysis
  assesses against telemetry (M11 wires the two together).

## Native Core

### Source Files

- `native/core/src/mission/spacecraft.rs`
- `native/core/src/mission/fov.rs` — `FovGeometry` single home (M8 relocation)
- `native/core/src/runtime/state_layout.rs`

### Public Types
| Type | Location | Description |
|------|----------|-------------|
| `PhysicalProperties` | `native/core/src/mission/spacecraft.rs:110` | Mass, area, drag/reflectivity coefficients |
| `ThrusterSpec` | `native/core/src/mission/spacecraft.rs:173` | Single thruster: position, direction, thrust, Isp |
| `FuelTank` | `native/core/src/mission/spacecraft.rs:277` | Named fuel tank with mass |
| `PropulsionSystem` | `native/core/src/mission/spacecraft.rs:315` | Tanks, thrusters, and thruster-to-tank mapping |
| `DockingPort` | `native/core/src/mission/spacecraft.rs:444` | M8: body-fixed docking port — name, `position_b_m` (SI meters, body frame), unit `boresight_b` (outward approach axis), unit `reference_b` (roll reference), mutually orthogonal within `1e-9` |
| `PointingStabilityRequirement` | `native/core/src/mission/spacecraft.rs:511` | M8: sliding-window stability requirement (SI: s, rad/s, rad): `window_s` + at least one of `max_rate_rms_rad_s` / `max_drift_rad` |
| `PointingRequirement` | `native/core/src/mission/spacecraft.rs:585` | M8: payload pointing requirement — `accuracy_rad` in (0, π) + optional stability; mission-layer mirror of the analysis-side `StabilityConfig` (see FROZEN conventions) |
| `PayloadSpec` | `native/core/src/mission/spacecraft.rs:630` | Named payload; M8 extension fields (all optional, backward compatible): `boresight_b`, `reference_b`, `fov: FovGeometry`, `pointing: PointingRequirement` |
| `FovGeometry` | `native/core/src/mission/fov.rs:11` | Circular (half-angle) or Rectangular (cross/along-track half-angles) FOV; M8 single home, re-exported from `analysis::coverage::sensor` (`native/core/src/analysis/coverage/sensor.rs:11`) for compatibility |
| `Spacecraft` | `native/core/src/mission/spacecraft.rs:742` | Validated config: physical + optional propulsion + payloads + optional attitude + optional comms + M8 docking ports |
| `AttitudeSubsystem` | `native/core/src/mission/attitude.rs:779` | Attitude hardware/sensor config carried by `Spacecraft.attitude`; see [attitude.md](attitude.md) |
| `CommsSubsystem` | `native/core/src/mission/comms.rs:557` | RF hardware config (antennas, transmitters, receivers) carried by `Spacecraft.comms`; see [comms.md](comms.md) |
| `TimeTag` | `native/core/src/mission/spacecraft.rs:833` | Enum: EphemerisTime, RelativeSeconds, Nondimensional |
| `FrameSemantics` | `native/core/src/mission/spacecraft.rs:856` | Enum: PhysicalCartesian, RotatingNondimensional, HamiltonianCanonical |
| `FrameSpec` | `native/core/src/mission/spacecraft.rs:863` | Frame name + semantics pair |
| `SpacecraftState` | `native/core/src/mission/spacecraft.rs:909` | Typed state: time, frame, layout, position, velocity, extras (rigid-body arms documented in [attitude.md](attitude.md)) |
| `StateLayout` | `native/core/src/runtime/state_layout.rs:4` | Enum: Translational6, TranslationalMass7, Variational42, Hamiltonian6, RigidBody(RigidBodyLayout), Arbitrary |

### Public API
| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `PhysicalProperties::new` | `native/core/src/mission/spacecraft.rs:120` | Construct and validate physical properties |
| `PhysicalProperties::validate` | `native/core/src/mission/spacecraft.rs:131` | mass_kg finite+positive; area/cd/cr finite+non-negative |
| `PhysicalProperties::mass_kg` | `native/core/src/mission/spacecraft.rs:155` | Getter |
| `PhysicalProperties::area_m2` | `native/core/src/mission/spacecraft.rs:159` | Getter |
| `PhysicalProperties::cd` | `native/core/src/mission/spacecraft.rs:163` | Getter |
| `PhysicalProperties::cr` | `native/core/src/mission/spacecraft.rs:167` | Getter |
| `ThrusterSpec::new` | `native/core/src/mission/spacecraft.rs:182` | Construct and validate thruster |
| `ThrusterSpec::validate` | `native/core/src/mission/spacecraft.rs:204` | Direction must be finite unit vector |
| `ThrusterSpec::force_b` | `native/core/src/mission/spacecraft.rs:237` | Body-frame thrust force at given throttle |
| `ThrusterSpec::torque_b` | `native/core/src/mission/spacecraft.rs:242` | Body-frame torque from thrust at given throttle |
| `ThrusterSpec::mass_flow_rate` | `native/core/src/mission/spacecraft.rs:246` | Propellant mass flow at given throttle |
| `ThrusterSpec` getters | `native/core/src/mission/spacecraft.rs:255`-`:271` | `name`, `position_b`, `direction_b`, `max_thrust_n`, `isp_s` |
| `FuelTank::new` | `native/core/src/mission/spacecraft.rs:283` | Construct and validate tank |
| `FuelTank::validate` | `native/core/src/mission/spacecraft.rs:292` | Name non-empty; fuel_mass_kg finite+non-negative |
| `FuelTank::name` / `fuel_mass_kg` | `native/core/src/mission/spacecraft.rs:305` / `:309` | Getters |
| `PropulsionSystem::new` | `native/core/src/mission/spacecraft.rs:322` | Construct and validate propulsion system |
| `PropulsionSystem::validate` | `native/core/src/mission/spacecraft.rs:345` | Requires 1+ thruster/tank; unique names; map bounds |
| `PropulsionSystem::total_force_b` | `native/core/src/mission/spacecraft.rs:389` | Aggregate body-frame force from all thrusters |
| `PropulsionSystem::total_torque_b` | `native/core/src/mission/spacecraft.rs:400` | Aggregate body-frame torque from all thrusters |
| `PropulsionSystem::total_mass_flow` | `native/core/src/mission/spacecraft.rs:411` | Sum of all thruster mass flow rates |
| `PropulsionSystem::total_fuel_mass` | `native/core/src/mission/spacecraft.rs:421` | Total fuel across all tanks |
| `PropulsionSystem::tanks` / `thrusters` / `thruster_tank_map` | `native/core/src/mission/spacecraft.rs:425`-`:433` | Getters |
| `DockingPort::new` | `native/core/src/mission/spacecraft.rs:452` | M8: construct and validate a docking port |
| `DockingPort::validate` | `native/core/src/mission/spacecraft.rs:468` | Non-empty name; finite meters lever arm; unit boresight/reference within `1e-9`; boresight ⟂ reference within `1e-9` |
| `DockingPort::name` / `position_b_m` / `boresight_b` / `reference_b` | `native/core/src/mission/spacecraft.rs:492`-`:504` | Getters (lever arm in SI meters, body frame) |
| `PointingStabilityRequirement::new` | `native/core/src/mission/spacecraft.rs:518` | M8: construct and validate (window + optional rate-RMS/drift bounds) |
| `PointingStabilityRequirement::validate` | `native/core/src/mission/spacecraft.rs:532` | Finite positive window and bounds; at least one bound must be set (vacuous requirements rejected) |
| `PointingStabilityRequirement` getters | `native/core/src/mission/spacecraft.rs:564`-`:572` | `window_s`, `max_rate_rms_rad_s`, `max_drift_rad` |
| `PointingRequirement::new` | `native/core/src/mission/spacecraft.rs:591` | M8: construct from `accuracy_rad` (stability starts `None`) |
| `PointingRequirement::with_stability` | `native/core/src/mission/spacecraft.rs:600` | Builder: attach a stability requirement; revalidates |
| `PointingRequirement::validate` | `native/core/src/mission/spacecraft.rs:606` | `accuracy_rad` finite, positive, strictly below π; delegates to stability |
| `PointingRequirement::accuracy_rad` / `stability` | `native/core/src/mission/spacecraft.rs:620` / `:624` | Getters |
| `PayloadSpec::new` | `native/core/src/mission/spacecraft.rs:639` | Construct name-only payload (all M8 extensions `None` — backward compatible) |
| `PayloadSpec::with_boresight` | `native/core/src/mission/spacecraft.rs:651` | M8 builder: unit body-frame boresight; revalidates |
| `PayloadSpec::with_reference` | `native/core/src/mission/spacecraft.rs:657` | M8 builder: unit roll reference (requires boresight first, orthogonality enforced); revalidates |
| `PayloadSpec::with_fov` | `native/core/src/mission/spacecraft.rs:663` | M8 builder: `FovGeometry` with the same (0, π/2) angle bounds as `SensorSpec::validate`; revalidates |
| `PayloadSpec::with_pointing` | `native/core/src/mission/spacecraft.rs:669` | M8 builder: pointing requirement; revalidates |
| `PayloadSpec::validate` | `native/core/src/mission/spacecraft.rs:675` | Name non-empty; optional-field rules above (only set fields validate) |
| `PayloadSpec` getters | `native/core/src/mission/spacecraft.rs:720`-`:736` | `name`, `boresight_b`, `reference_b`, `fov`, `pointing` (Option getters for the M8 extensions) |
| `FovGeometry::max_half_angle_rad` | `native/core/src/mission/fov.rs:25` | Maximum half-angle across dimensions (bounding-circle radius for coverage culling) |
| `Spacecraft::new` | `native/core/src/mission/spacecraft.rs:751` | Construct from PhysicalProperties (attitude starts `None`, docking ports empty) |
| `Spacecraft::with_propulsion` | `native/core/src/mission/spacecraft.rs:763` | Builder: attach propulsion system |
| `Spacecraft::with_payloads` | `native/core/src/mission/spacecraft.rs:769` | Builder: attach payload specs |
| `Spacecraft::with_attitude` | `native/core/src/mission/spacecraft.rs:775` | Builder: attach `AttitudeSubsystem`; revalidates the spacecraft |
| `Spacecraft::with_comms` | `native/core/src/mission/spacecraft.rs:458` | Builder: attach `CommsSubsystem`; revalidates the spacecraft |
| `Spacecraft::with_docking_ports` | `native/core/src/mission/spacecraft.rs:781` | M8 builder: attach docking ports; revalidates (per-port rules + unique trimmed names) |
| `Spacecraft::validate` | `native/core/src/mission/spacecraft.rs:787` | Delegate validation to all sub-components (incl. attitude, comms, and docking ports); docking-port names unique after trimming |
| `Spacecraft::physical` / `propulsion` / `payloads` / `attitude` | `native/core/src/mission/spacecraft.rs:811`-`:823` | Getters |
| `Spacecraft::comms` | `native/core/src/mission/spacecraft.rs:497` | Getter: `Option<&CommsSubsystem>`; `None` when no comms subsystem is configured |
| `Spacecraft::docking_ports` | `native/core/src/mission/spacecraft.rs:827` | M8 getter: declared docking ports in input order (`&[DockingPort]`) |
| `FrameSpec::physical` | `native/core/src/mission/spacecraft.rs:869` | Construct PhysicalCartesian frame |
| `FrameSpec::rotating_nondimensional` | `native/core/src/mission/spacecraft.rs:876` | Construct RotatingNondimensional frame |
| `FrameSpec::hamiltonian` | `native/core/src/mission/spacecraft.rs:883` | Construct HamiltonianCanonical frame |
| `FrameSpec::name` / `semantics` | `native/core/src/mission/spacecraft.rs:899` / `:903` | Getters |
| `SpacecraftState::translational` | `native/core/src/mission/spacecraft.rs:922` | 6-DOF translational state constructor |
| `SpacecraftState::translational_mass` | `native/core/src/mission/spacecraft.rs:943` | 7-DOF translational + mass constructor |
| `SpacecraftState::hamiltonian` | `native/core/src/mission/spacecraft.rs:965` | Hamiltonian (q, p) state constructor |
| `SpacecraftState::rigid_body` | `native/core/src/mission/spacecraft.rs:987` | Rigid-body state constructor (M1) — documented in [attitude.md](attitude.md) |
| `SpacecraftState::from_state_vector` | `native/core/src/mission/spacecraft.rs:1061` | Decode flat vector by layout; rejects Arbitrary |
| `SpacecraftState::to_state_vector` | `native/core/src/mission/spacecraft.rs:1125` | Encode state back to flat vector |
| `SpacecraftState::validate` | `native/core/src/mission/spacecraft.rs:1187` | Check time, frame, layout fields, dimension, finiteness |
| `SpacecraftState::expected_dim` | `native/core/src/mission/spacecraft.rs:1212` | Delegates to StateLayout::expected_dim |
| `SpacecraftState::time` / `frame` / `state_layout` | `native/core/src/mission/spacecraft.rs:1216`-`:1224` | Getters |
| `SpacecraftState::mass_kg` | `native/core/src/mission/spacecraft.rs:1228` | Getter; Some for TranslationalMass7 and mass-carrying RigidBody layouts |
| `SpacecraftState::attitude` | `native/core/src/mission/spacecraft.rs:1232` | Getter; populated by rigid-body states (M1), `None` for all other layouts |
| `SpacecraftState::angular_rate` | `native/core/src/mission/spacecraft.rs:1236` | Getter; populated by rigid-body states (M1) |
| `SpacecraftState::additional_state` | `native/core/src/mission/spacecraft.rs:1240` | Getter; holds STM for Variational42, wheel/gimbal blocks for RigidBody |
| `SpacecraftState::translational_components` | `native/core/src/mission/spacecraft.rs:1244` | (pos, vel) for Trans6/Mass7/Var42/coupled RigidBody; rejects Ham6/Arbitrary/attitude-only |
| `SpacecraftState::hamiltonian_coordinates` | `native/core/src/mission/spacecraft.rs:1267` | (q, p) for Hamiltonian6 only |
| `StateLayout::expected_dim` | `native/core/src/runtime/state_layout.rs:14` | 6/7/42/6/layout.dim()/None per variant |

### Internal API
| Item | Location | Description |
|------|----------|-------------|
| `HamiltonianState6` | `native/core/src/mission/spacecraft.rs:88` | Internal decode helper for 6-element q/p vectors |
| `has_duplicate_names` / `first_duplicate_name` | `native/core/src/mission/spacecraft.rs:38` / `:52` | Trimmed-name uniqueness helpers (shared with `mission/attitude.rs`; M8 reuses them for docking-port names, naming the duplicate) |
| `validate_unit_direction` | `native/core/src/mission/spacecraft.rs:67` | Finite unit-vector check within `UNIT_VECTOR_TOLERANCE = 1e-9` (`:28`); M8 axis orthogonality uses `AXIS_ORTHOGONALITY_TOLERANCE = 1e-9` (`:32`) |

## Bindings (PyO3)

### Source Files

- `native/bindings/src/types/mission/spacecraft.rs`

### Types
| Binding Type | Location | Maps To |
|--------------|----------|---------|
| `PyThrusterSpec` | `native/bindings/src/types/mission/spacecraft.rs:143` | `ThrusterSpec` |
| `PyFuelTankSpec` | `native/bindings/src/types/mission/spacecraft.rs:186` | `FuelTank` |
| `PyPropulsionSpec` | `native/bindings/src/types/mission/spacecraft.rs:208` | `PropulsionSystem` |
| `PySpacecraftSpec` | `native/bindings/src/types/mission/spacecraft.rs:256` | `Spacecraft` |
| `PySpacecraftState` | `native/bindings/src/types/mission/spacecraft.rs:356` | `SpacecraftState` |

### Exports
| Function | Location | Description |
|----------|----------|-------------|
| `PyThrusterSpec::new` | `native/bindings/src/types/mission/spacecraft.rs:154` | Python constructor for thruster spec |
| `PyFuelTankSpec::new` | `native/bindings/src/types/mission/spacecraft.rs:194` | Python constructor for fuel tank |
| `PyPropulsionSpec::new` | `native/bindings/src/types/mission/spacecraft.rs:217` | Python constructor for propulsion spec |
| `PySpacecraftSpec::new` | `native/bindings/src/types/mission/spacecraft.rs:270` | Python constructor; delegates to `from_parts` |
| `PySpacecraftSpec::to_core` | `native/bindings/src/types/mission/spacecraft.rs:325` | Build native Spacecraft from binding fields |
| `PySpacecraftState::new` | `native/bindings/src/types/mission/spacecraft.rs:372` | Requires explicit state_layout, frame_semantics, time_tag |
| `PySpacecraftState::from_core` | `native/bindings/src/types/mission/spacecraft.rs:519` | Wrap a native SpacecraftState directly |
| `parse_state_layout_name` | `native/bindings/src/types/mission/spacecraft.rs:28` | String to StateLayout; rejects "arbitrary" |
| `state_layout_name` | `native/bindings/src/types/mission/spacecraft.rs:44` | StateLayout to string (includes arbitrary; test-only) |
| `parse_frame_spec` | `native/bindings/src/types/mission/spacecraft.rs:78` | String pair to CoreFrameSpec |
| `parse_time_tag` | `native/bindings/src/types/mission/spacecraft.rs:101` | String + value to TimeTag |

The M8 mission types (`DockingPort`, `PayloadSpec` extensions, pointing
requirements) are native-core-only in M8; their transport (DTO/bindings)
surface arrives with the M9 `simulate-rpo` operation.

## Python API

### Source Files

- `python/src/leibniz/api/mission/spacecraft.py`
- `python/src/leibniz/api/__init__.py` (re-exports at line 9)

### Classes & Methods
| Class.method | Location | Description |
|--------------|----------|-------------|
| `ThrusterSpec` | `python/src/leibniz/api/mission/spacecraft.py:13` | Frozen dataclass wrapping thruster parameters |
| `FuelTank` | `python/src/leibniz/api/mission/spacecraft.py:21` | Frozen dataclass wrapping fuel tank |
| `PropulsionSpec` | `python/src/leibniz/api/mission/spacecraft.py:27` | Frozen dataclass: thrusters, tanks, map |
| `PropulsionSpec.to_native` | `python/src/leibniz/api/mission/spacecraft.py:33` | Convert to `_native.PropulsionSpec` |
| `SpacecraftState.__init__` | `python/src/leibniz/api/mission/spacecraft.py:59` | Wrap a `_native.PySpacecraftState` |
| `SpacecraftState.translational` | `python/src/leibniz/api/mission/spacecraft.py:63` | Classmethod: 6-DOF physical Cartesian state |
| `SpacecraftState.translational_mass` | `python/src/leibniz/api/mission/spacecraft.py:82` | Classmethod: 7-DOF with mass |
| `SpacecraftState.from_state_vector` | `python/src/leibniz/api/mission/spacecraft.py:101` | Classmethod: explicit layout/semantics/time_tag |
| `SpacecraftState.hamiltonian` | `python/src/leibniz/api/mission/spacecraft.py:123` | Classmethod: Hamiltonian canonical (q, p) |
| `SpacecraftState.cr3bp` | `python/src/leibniz/api/mission/spacecraft.py:143` | Classmethod: rotating nondimensional CR3BP state |
| `SpacecraftState.from_native` | `python/src/leibniz/api/mission/spacecraft.py:162` | Classmethod: wrap existing native state |
| `SpacecraftState.native` | `python/src/leibniz/api/mission/spacecraft.py:166` | Property: unwrap to native DTO |
| `SpacecraftState.position` | `python/src/leibniz/api/mission/spacecraft.py:170` | Property: [x, y, z] |
| `SpacecraftState.velocity` | `python/src/leibniz/api/mission/spacecraft.py:174` | Property: [vx, vy, vz] |
| `SpacecraftState.q` | `python/src/leibniz/api/mission/spacecraft.py:178` | Property: Hamiltonian generalized coordinates |
| `SpacecraftState.p` | `python/src/leibniz/api/mission/spacecraft.py:182` | Property: Hamiltonian conjugate momenta |
| `SpacecraftState.mass_kg` | `python/src/leibniz/api/mission/spacecraft.py:186` | Property: optional mass |
| `SpacecraftState.attitude` | `python/src/leibniz/api/mission/spacecraft.py:190` | Property: optional quaternion |
| `SpacecraftState.angular_rate` | `python/src/leibniz/api/mission/spacecraft.py:196` | Property: optional angular velocity |
| `SpacecraftState.additional_state` | `python/src/leibniz/api/mission/spacecraft.py:201` | Property: extra state (STM rows, etc.) |
| `SpacecraftState.frame` | `python/src/leibniz/api/mission/spacecraft.py:205` | Property: frame name string |
| `SpacecraftState.epoch` | `python/src/leibniz/api/mission/spacecraft.py:209` | Property: time value |
| `SpacecraftState.state_layout` | `python/src/leibniz/api/mission/spacecraft.py:213` | Property: layout name string |
| `SpacecraftState.frame_semantics` | `python/src/leibniz/api/mission/spacecraft.py:217` | Property: semantics name string |
| `SpacecraftState.time_tag` | `python/src/leibniz/api/mission/spacecraft.py:221` | Property: time tag name string |
| `SpacecraftState.state_vector` | `python/src/leibniz/api/mission/spacecraft.py:225` | Property: full flat state vector |
| `SpacecraftState.to_native_state` | `python/src/leibniz/api/mission/spacecraft.py:229` | Return unwrapped native DTO |
| `Spacecraft.__init__` | `python/src/leibniz/api/mission/spacecraft.py:242` | Facade: name, physical props, color, propulsion |
| `Spacecraft.name` | `python/src/leibniz/api/mission/spacecraft.py:263` | Property |
| `Spacecraft.mass_kg` | `python/src/leibniz/api/mission/spacecraft.py:267` | Property |
| `Spacecraft.area_m2` | `python/src/leibniz/api/mission/spacecraft.py:271` | Property |
| `Spacecraft.cd` | `python/src/leibniz/api/mission/spacecraft.py:275` | Property |
| `Spacecraft.cr` | `python/src/leibniz/api/mission/spacecraft.py:279` | Property |
| `Spacecraft.color` | `python/src/leibniz/api/mission/spacecraft.py:283` | Property: display color (not in native) |
| `Spacecraft.instruments` | `python/src/leibniz/api/mission/spacecraft.py:287` | Property: dict of attached instruments |
| `Spacecraft.to_native_spec` | `python/src/leibniz/api/mission/spacecraft.py:290` | Convert to `_native.PySpacecraftSpec` |
| `Spacecraft.add_instrument` | `python/src/leibniz/api/mission/spacecraft.py:311` | Attach an instrument; returns self |
| `Spacecraft.remove_instrument` | `python/src/leibniz/api/mission/spacecraft.py:315` | Remove instrument by name; returns self |
| `Spacecraft.instrument` | `python/src/leibniz/api/mission/spacecraft.py:319` | Lookup instrument by name (or sole) |

## Validation Rules

- `PhysicalProperties.mass_kg`: finite and positive; `area_m2`, `cd`, `cr`
  finite and non-negative (`native/core/src/mission/spacecraft.rs:131`)
- Thruster directions: finite unit vectors within 1e-9 tolerance
  (`native/core/src/mission/spacecraft.rs:204`)
- PropulsionSystem: at least one thruster and one tank; unique thruster/tank
  names; `thruster_tank_map` must match thruster count with indices in bounds
  (`native/core/src/mission/spacecraft.rs:345`)
- `DockingPort` (M8): non-empty name; finite `position_b_m`; `boresight_b`
  and `reference_b` finite unit vectors within `1e-9`; boresight orthogonal
  to reference within `1e-9` (dot product named in the error)
  (`native/core/src/mission/spacecraft.rs:468`)
- `Spacecraft` docking ports (M8): every port validates; names unique after
  trimming (the duplicate is named)
  (`native/core/src/mission/spacecraft.rs:798`-`:807`); an empty port list
  is valid (backward compatible)
- `PointingStabilityRequirement` (M8): `window_s` finite positive; each set
  bound finite positive; at least one of `max_rate_rms_rad_s` /
  `max_drift_rad` must be set (`native/core/src/mission/spacecraft.rs:532`)
- `PointingRequirement` (M8): `accuracy_rad` finite, positive, strictly
  below π; attached stability revalidates
  (`native/core/src/mission/spacecraft.rs:606`)
- `PayloadSpec` (M8): name non-empty; `boresight_b` (when set) finite unit;
  `reference_b` requires `boresight_b` first (ordering named in the error),
  finite unit, orthogonal within `1e-9`; FOV angles in the open interval
  (0, π/2) mirroring `SensorSpec::validate` exactly; pointing requirement
  revalidates (`native/core/src/mission/spacecraft.rs:675`)
- `Spacecraft::validate` delegates to `AttitudeSubsystem::validate` when an
  attitude subsystem is attached
  (`native/core/src/mission/spacecraft.rs:795`); see
  [attitude.md](attitude.md) for its rules
- `Spacecraft::validate` delegates to `CommsSubsystem::validate` when a comms
  subsystem is attached (`native/core/src/mission/spacecraft.rs:475`); see
  [comms.md](comms.md) for its rules
- `SpacecraftState::from_state_vector` rejects `Arbitrary` layout
  (`native/core/src/mission/spacecraft.rs:1119`)
- Binding `parse_state_layout_name` rejects `"arbitrary"`
  (`native/bindings/src/types/mission/spacecraft.rs:34`)
- `Hamiltonian6` requires `HamiltonianCanonical` frame semantics (and that
  semantics is reserved for Hamiltonian6 states)
  (`native/core/src/mission/spacecraft.rs:1413`-`:1421`)
- Rigid-body state rules (M1/M3/M6) are listed in
  [attitude.md](attitude.md)

## Cross-References

- Trajectory typed queries use SpacecraftState:
  `native/core/src/dynamics/trajectory/mod.rs` (`typed_state_at_index`,
  `state_at`, `initial_state`, `final_state`) — [trajectory.md](trajectory.md)
- StateLayout enum: `native/core/src/runtime/state_layout.rs:4`
- Unit wrappers (MassKg, AreaM2, etc.): `native/core/src/runtime/units.rs:42`-`:90`
- `AttitudeSubsystem` and component specs: `native/core/src/mission/attitude.rs` — [attitude.md](attitude.md)
- `CommsSubsystem` and RF hardware specs: `native/core/src/mission/comms.rs` — [comms.md](comms.md)
- M8 RPO consumers of `DockingPort` (`PortRelativeState`,
  `TargetEphemeris::docking_port`): [rpo.md](rpo.md)
- `FovGeometry` consumers (`SensorSpec`, `FovConstraint`, footprint scan)
  via the compatibility re-export
  `native/core/src/analysis/coverage/sensor.rs:11`: [analysis.md](analysis.md)
- Analysis-side pointing assessment mirrored by `PointingRequirement`:
  `native/core/src/analysis/adcs/pointing.rs` —
  [adcs-analysis.md](adcs-analysis.md)
- Validation coverage: `validation/VALIDATION_MATRIX.md`, section
  "RPO Foundations (M8) Native Cases" (DockingPort/PayloadSpec accept/reject
  matrices)
- [propagation.md](propagation.md)
- [dynamics.md](dynamics.md)
- [scenario.md](scenario.md)
