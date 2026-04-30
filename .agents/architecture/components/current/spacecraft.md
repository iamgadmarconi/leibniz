# Spacecraft — Current State

## Overview

The spacecraft component defines configuration types (Spacecraft, PhysicalProperties, propulsion, payloads), a typed state value object (SpacecraftState) with multiple layout semantics, and the bindings/Python layers that transport these across the FFI boundary.

## Native Core

### Source Files

- `native/core/src/mission/spacecraft.rs`
- `native/core/src/runtime/state_layout.rs`

### Public Types
| Type | Location | Description |
|------|----------|-------------|
| `PhysicalProperties` | `native/core/src/mission/spacecraft.rs:47` | Mass, area, drag/reflectivity coefficients |
| `ThrusterSpec` | `native/core/src/mission/spacecraft.rs:110` | Single thruster: position, direction, thrust, Isp |
| `FuelTank` | `native/core/src/mission/spacecraft.rs:214` | Named fuel tank with mass |
| `PropulsionSystem` | `native/core/src/mission/spacecraft.rs:252` | Tanks, thrusters, and thruster-to-tank mapping |
| `PayloadSpec` | `native/core/src/mission/spacecraft.rs:372` | Named payload identifier |
| `Spacecraft` | `native/core/src/mission/spacecraft.rs:396` | Validated config: physical + optional propulsion + payloads |
| `TimeTag` | `native/core/src/mission/spacecraft.rs:450` | Enum: EphemerisTime, RelativeSeconds, Nondimensional |
| `FrameSemantics` | `native/core/src/mission/spacecraft.rs:473` | Enum: PhysicalCartesian, RotatingNondimensional, HamiltonianCanonical |
| `FrameSpec` | `native/core/src/mission/spacecraft.rs:480` | Frame name + semantics pair |
| `SpacecraftState` | `native/core/src/mission/spacecraft.rs:526` | Typed state: time, frame, layout, position, velocity, extras |
| `StateLayout` | `native/core/src/runtime/state_layout.rs:2` | Enum: Translational6, TranslationalMass7, Variational42, Hamiltonian6, Arbitrary |

### Public API
| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `PhysicalProperties::new` | `native/core/src/mission/spacecraft.rs:57` | Construct and validate physical properties |
| `PhysicalProperties::validate` | `native/core/src/mission/spacecraft.rs:68` | mass_kg finite+positive; area/cd/cr finite+non-negative |
| `PhysicalProperties::mass_kg` | `native/core/src/mission/spacecraft.rs:92` | Getter |
| `PhysicalProperties::area_m2` | `native/core/src/mission/spacecraft.rs:96` | Getter |
| `PhysicalProperties::cd` | `native/core/src/mission/spacecraft.rs:100` | Getter |
| `PhysicalProperties::cr` | `native/core/src/mission/spacecraft.rs:104` | Getter |
| `ThrusterSpec::new` | `native/core/src/mission/spacecraft.rs:119` | Construct and validate thruster |
| `ThrusterSpec::validate` | `native/core/src/mission/spacecraft.rs:141` | Direction must be finite unit vector |
| `ThrusterSpec::force_b` | `native/core/src/mission/spacecraft.rs:174` | Body-frame thrust force at given throttle |
| `ThrusterSpec::torque_b` | `native/core/src/mission/spacecraft.rs:179` | Body-frame torque from thrust at given throttle |
| `ThrusterSpec::mass_flow_rate` | `native/core/src/mission/spacecraft.rs:183` | Propellant mass flow at given throttle |
| `ThrusterSpec::name` | `native/core/src/mission/spacecraft.rs:192` | Getter |
| `ThrusterSpec::position_b` | `native/core/src/mission/spacecraft.rs:196` | Getter |
| `ThrusterSpec::direction_b` | `native/core/src/mission/spacecraft.rs:200` | Getter |
| `ThrusterSpec::max_thrust_n` | `native/core/src/mission/spacecraft.rs:204` | Getter |
| `ThrusterSpec::isp_s` | `native/core/src/mission/spacecraft.rs:208` | Getter |
| `FuelTank::new` | `native/core/src/mission/spacecraft.rs:220` | Construct and validate tank |
| `FuelTank::validate` | `native/core/src/mission/spacecraft.rs:229` | Name non-empty; fuel_mass_kg finite+non-negative |
| `FuelTank::name` | `native/core/src/mission/spacecraft.rs:242` | Getter |
| `FuelTank::fuel_mass_kg` | `native/core/src/mission/spacecraft.rs:246` | Getter |
| `PropulsionSystem::new` | `native/core/src/mission/spacecraft.rs:259` | Construct and validate propulsion system |
| `PropulsionSystem::validate` | `native/core/src/mission/spacecraft.rs:281` | Requires 1+ thruster/tank; unique names; map bounds |
| `PropulsionSystem::total_force_b` | `native/core/src/mission/spacecraft.rs:325` | Aggregate body-frame force from all thrusters |
| `PropulsionSystem::total_torque_b` | `native/core/src/mission/spacecraft.rs:335` | Aggregate body-frame torque from all thrusters |
| `PropulsionSystem::total_mass_flow` | `native/core/src/mission/spacecraft.rs:345` | Sum of all thruster mass flow rates |
| `PropulsionSystem::total_fuel_mass` | `native/core/src/mission/spacecraft.rs:354` | Total fuel across all tanks |
| `PropulsionSystem::tanks` | `native/core/src/mission/spacecraft.rs:358` | Getter |
| `PropulsionSystem::thrusters` | `native/core/src/mission/spacecraft.rs:362` | Getter |
| `PropulsionSystem::thruster_tank_map` | `native/core/src/mission/spacecraft.rs:366` | Getter |
| `PayloadSpec::new` | `native/core/src/mission/spacecraft.rs:377` | Construct and validate payload |
| `PayloadSpec::validate` | `native/core/src/mission/spacecraft.rs:383` | Name must be non-empty |
| `PayloadSpec::name` | `native/core/src/mission/spacecraft.rs:390` | Getter |
| `Spacecraft::new` | `native/core/src/mission/spacecraft.rs:403` | Construct from PhysicalProperties |
| `Spacecraft::with_propulsion` | `native/core/src/mission/spacecraft.rs:413` | Builder: attach propulsion system |
| `Spacecraft::with_payloads` | `native/core/src/mission/spacecraft.rs:419` | Builder: attach payload specs |
| `Spacecraft::validate` | `native/core/src/mission/spacecraft.rs:425` | Delegate validation to all sub-components |
| `Spacecraft::physical` | `native/core/src/mission/spacecraft.rs:436` | Getter |
| `Spacecraft::propulsion` | `native/core/src/mission/spacecraft.rs:440` | Getter |
| `Spacecraft::payloads` | `native/core/src/mission/spacecraft.rs:444` | Getter |
| `FrameSpec::physical` | `native/core/src/mission/spacecraft.rs:486` | Construct PhysicalCartesian frame |
| `FrameSpec::rotating_nondimensional` | `native/core/src/mission/spacecraft.rs:493` | Construct RotatingNondimensional frame |
| `FrameSpec::hamiltonian` | `native/core/src/mission/spacecraft.rs:500` | Construct HamiltonianCanonical frame |
| `FrameSpec::name` | `native/core/src/mission/spacecraft.rs:516` | Getter |
| `FrameSpec::semantics` | `native/core/src/mission/spacecraft.rs:520` | Getter |
| `SpacecraftState::translational` | `native/core/src/mission/spacecraft.rs:539` | 6-DOF translational state constructor |
| `SpacecraftState::translational_mass` | `native/core/src/mission/spacecraft.rs:560` | 7-DOF translational + mass constructor |
| `SpacecraftState::hamiltonian` | `native/core/src/mission/spacecraft.rs:582` | Hamiltonian (q, p) state constructor |
| `SpacecraftState::from_state_vector` | `native/core/src/mission/spacecraft.rs:603` | Decode flat vector by layout; rejects Arbitrary |
| `SpacecraftState::to_state_vector` | `native/core/src/mission/spacecraft.rs:650` | Encode state back to flat vector |
| `SpacecraftState::validate` | `native/core/src/mission/spacecraft.rs:690` | Check time, frame, layout fields, dimension, finiteness |
| `SpacecraftState::expected_dim` | `native/core/src/mission/spacecraft.rs:715` | Delegates to StateLayout::expected_dim |
| `SpacecraftState::time` | `native/core/src/mission/spacecraft.rs:719` | Getter |
| `SpacecraftState::frame` | `native/core/src/mission/spacecraft.rs:723` | Getter |
| `SpacecraftState::state_layout` | `native/core/src/mission/spacecraft.rs:727` | Getter |
| `SpacecraftState::mass_kg` | `native/core/src/mission/spacecraft.rs:731` | Getter; Some only for TranslationalMass7 |
| `SpacecraftState::attitude` | `native/core/src/mission/spacecraft.rs:735` | Getter; currently unused |
| `SpacecraftState::angular_rate` | `native/core/src/mission/spacecraft.rs:739` | Getter; currently unused |
| `SpacecraftState::additional_state` | `native/core/src/mission/spacecraft.rs:743` | Getter; holds STM for Variational42 |
| `SpacecraftState::translational_components` | `native/core/src/mission/spacecraft.rs:747` | (pos, vel) for Trans6/Mass7/Var42; rejects Ham6 |
| `SpacecraftState::hamiltonian_coordinates` | `native/core/src/mission/spacecraft.rs:761` | (q, p) for Hamiltonian6 only |
| `StateLayout::expected_dim` | `native/core/src/runtime/state_layout.rs:11` | 6/7/42/6/None for each variant |

### Internal Types
| Type | Location | Description |
|------|----------|-------------|
| `HamiltonianState6` | `native/core/src/mission/spacecraft.rs:25` | Internal decode helper for 6-element q/p vectors |

## Bindings (PyO3)

### Source Files

- `native/bindings/src/types/mission/spacecraft.rs`

### Types
| Binding Type | Location | Maps To |
|--------------|----------|---------|
| `PyThrusterSpec` | `native/bindings/src/types/mission/spacecraft.rs:129` | `ThrusterSpec` |
| `PyFuelTankSpec` | `native/bindings/src/types/mission/spacecraft.rs:172` | `FuelTank` |
| `PyPropulsionSpec` | `native/bindings/src/types/mission/spacecraft.rs:194` | `PropulsionSystem` |
| `PySpacecraftSpec` | `native/bindings/src/types/mission/spacecraft.rs:239` | `Spacecraft` |
| `PySpacecraftState` | `native/bindings/src/types/mission/spacecraft.rs:339` | `SpacecraftState` |

### Exports
| Function | Location | Description |
|----------|----------|-------------|
| `PyThrusterSpec::new` | `native/bindings/src/types/mission/spacecraft.rs:140` | Python constructor for thruster spec |
| `PyFuelTankSpec::new` | `native/bindings/src/types/mission/spacecraft.rs:180` | Python constructor for fuel tank |
| `PyPropulsionSpec::new` | `native/bindings/src/types/mission/spacecraft.rs:203` | Python constructor for propulsion spec |
| `PySpacecraftSpec::new` | `native/bindings/src/types/mission/spacecraft.rs:253` | Python constructor; delegates to `from_parts` |
| `PySpacecraftSpec::to_core_spacecraft` | `native/bindings/src/types/mission/spacecraft.rs:308` | Build native Spacecraft from binding fields |
| `PySpacecraftState::new` | `native/bindings/src/types/mission/spacecraft.rs:346` | Requires explicit state_layout, frame_semantics, time_tag |
| `PySpacecraftState::from_core_state` | `native/bindings/src/types/mission/spacecraft.rs:475` | Wrap a native SpacecraftState directly |
| `parse_state_layout_name` | `native/bindings/src/types/mission/spacecraft.rs:19` | String to StateLayout; rejects "arbitrary" |
| `state_layout_name` | `native/bindings/src/types/mission/spacecraft.rs:34` | StateLayout to string (includes arbitrary) |
| `parse_frame_spec` | `native/bindings/src/types/mission/spacecraft.rs:64` | String pair to CoreFrameSpec |
| `parse_time_tag` | `native/bindings/src/types/mission/spacecraft.rs:87` | String + value to TimeTag |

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

- `PhysicalProperties.mass_kg`: finite and positive (`native/core/src/mission/spacecraft.rs:69`)
- `PhysicalProperties.area_m2`, `cd`, `cr`: finite and non-negative (`native/core/src/mission/spacecraft.rs:74`)
- Thruster directions: finite unit vectors within 1e-9 tolerance (`native/core/src/mission/spacecraft.rs:161`)
- Thruster/tank names: unique within propulsion system (`native/core/src/mission/spacecraft.rs:297`)
- PropulsionSystem: at least one thruster and one tank (`native/core/src/mission/spacecraft.rs:282`)
- `thruster_tank_map`: must match thruster count, indices in bounds (`native/core/src/mission/spacecraft.rs:292`)
- Payload names: non-empty (`native/core/src/mission/spacecraft.rs:384`)
- `SpacecraftState::from_state_vector` rejects `Arbitrary` layout (`native/core/src/mission/spacecraft.rs:644`)
- Binding `parse_state_layout_name` rejects `"arbitrary"` (`native/bindings/src/types/mission/spacecraft.rs:25`)
- `Hamiltonian6` requires `HamiltonianCanonical` frame semantics (`native/core/src/mission/spacecraft.rs:582`)

## Cross-References

- Trajectory typed queries use SpacecraftState: `native/core/src/dynamics/trajectory/mod.rs:212` (`typed_state_at_index`), `:228` (`state_at`), `:234` (`initial_state`), `:239` (`final_state`)
- StateLayout enum: `native/core/src/runtime/state_layout.rs:2`
- Unit wrappers (MassKg, AreaM2, etc.): `native/core/src/runtime/units.rs:42`-`:90`
- [propagation.md](propagation.md)
- [trajectory.md](../trajectory.md)
- [dynamics.md](../dynamics.md)
- [scenario.md](../scenario.md)
