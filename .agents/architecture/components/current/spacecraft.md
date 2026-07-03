# Spacecraft — Current State

## Overview

The spacecraft component defines configuration types (Spacecraft, PhysicalProperties, propulsion, payloads, optional attitude subsystem, optional comms subsystem), a typed state value object (SpacecraftState) with multiple layout semantics, and the bindings/Python layers that transport these across the FFI boundary.

## Native Core

### Source Files

- `native/core/src/mission/spacecraft.rs`
- `native/core/src/runtime/state_layout.rs`

### Public Types
| Type | Location | Description |
|------|----------|-------------|
| `PhysicalProperties` | `native/core/src/mission/spacecraft.rs:53` | Mass, area, drag/reflectivity coefficients |
| `ThrusterSpec` | `native/core/src/mission/spacecraft.rs:116` | Single thruster: position, direction, thrust, Isp |
| `FuelTank` | `native/core/src/mission/spacecraft.rs:220` | Named fuel tank with mass |
| `PropulsionSystem` | `native/core/src/mission/spacecraft.rs:258` | Tanks, thrusters, and thruster-to-tank mapping |
| `PayloadSpec` | `native/core/src/mission/spacecraft.rs:382` | Named payload identifier |
| `Spacecraft` | `native/core/src/mission/spacecraft.rs:419` | Validated config: physical + optional propulsion + payloads + optional attitude + optional comms |
| `AttitudeSubsystem` | `native/core/src/mission/attitude.rs:779` | Attitude hardware/sensor config carried by `Spacecraft.attitude`; see [attitude.md](attitude.md) |
| `CommsSubsystem` | `native/core/src/mission/comms.rs:557` | RF hardware config (antennas, transmitters, receivers) carried by `Spacecraft.comms`; see [comms.md](comms.md) |
| `TimeTag` | `native/core/src/mission/spacecraft.rs:475` | Enum: EphemerisTime, RelativeSeconds, Nondimensional |
| `FrameSemantics` | `native/core/src/mission/spacecraft.rs:498` | Enum: PhysicalCartesian, RotatingNondimensional, HamiltonianCanonical |
| `FrameSpec` | `native/core/src/mission/spacecraft.rs:505` | Frame name + semantics pair |
| `SpacecraftState` | `native/core/src/mission/spacecraft.rs:551` | Typed state: time, frame, layout, position, velocity, extras |
| `StateLayout` | `native/core/src/runtime/state_layout.rs:2` | Enum: Translational6, TranslationalMass7, Variational42, Hamiltonian6, Arbitrary |

### Public API
| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `PhysicalProperties::new` | `native/core/src/mission/spacecraft.rs:63` | Construct and validate physical properties |
| `PhysicalProperties::validate` | `native/core/src/mission/spacecraft.rs:74` | mass_kg finite+positive; area/cd/cr finite+non-negative |
| `PhysicalProperties::mass_kg` | `native/core/src/mission/spacecraft.rs:98` | Getter |
| `PhysicalProperties::area_m2` | `native/core/src/mission/spacecraft.rs:102` | Getter |
| `PhysicalProperties::cd` | `native/core/src/mission/spacecraft.rs:106` | Getter |
| `PhysicalProperties::cr` | `native/core/src/mission/spacecraft.rs:110` | Getter |
| `ThrusterSpec::new` | `native/core/src/mission/spacecraft.rs:125` | Construct and validate thruster |
| `ThrusterSpec::validate` | `native/core/src/mission/spacecraft.rs:147` | Direction must be finite unit vector |
| `ThrusterSpec::force_b` | `native/core/src/mission/spacecraft.rs:180` | Body-frame thrust force at given throttle |
| `ThrusterSpec::torque_b` | `native/core/src/mission/spacecraft.rs:185` | Body-frame torque from thrust at given throttle |
| `ThrusterSpec::mass_flow_rate` | `native/core/src/mission/spacecraft.rs:189` | Propellant mass flow at given throttle |
| `ThrusterSpec::name` | `native/core/src/mission/spacecraft.rs:198` | Getter |
| `ThrusterSpec::position_b` | `native/core/src/mission/spacecraft.rs:202` | Getter |
| `ThrusterSpec::direction_b` | `native/core/src/mission/spacecraft.rs:206` | Getter |
| `ThrusterSpec::max_thrust_n` | `native/core/src/mission/spacecraft.rs:210` | Getter |
| `ThrusterSpec::isp_s` | `native/core/src/mission/spacecraft.rs:214` | Getter |
| `FuelTank::new` | `native/core/src/mission/spacecraft.rs:226` | Construct and validate tank |
| `FuelTank::validate` | `native/core/src/mission/spacecraft.rs:235` | Name non-empty; fuel_mass_kg finite+non-negative |
| `FuelTank::name` | `native/core/src/mission/spacecraft.rs:248` | Getter |
| `FuelTank::fuel_mass_kg` | `native/core/src/mission/spacecraft.rs:252` | Getter |
| `PropulsionSystem::new` | `native/core/src/mission/spacecraft.rs:265` | Construct and validate propulsion system |
| `PropulsionSystem::validate` | `native/core/src/mission/spacecraft.rs:288` | Requires 1+ thruster/tank; unique names; map bounds |
| `PropulsionSystem::total_force_b` | `native/core/src/mission/spacecraft.rs:332` | Aggregate body-frame force from all thrusters |
| `PropulsionSystem::total_torque_b` | `native/core/src/mission/spacecraft.rs:343` | Aggregate body-frame torque from all thrusters |
| `PropulsionSystem::total_mass_flow` | `native/core/src/mission/spacecraft.rs:354` | Sum of all thruster mass flow rates |
| `PropulsionSystem::total_fuel_mass` | `native/core/src/mission/spacecraft.rs:364` | Total fuel across all tanks |
| `PropulsionSystem::tanks` | `native/core/src/mission/spacecraft.rs:368` | Getter |
| `PropulsionSystem::thrusters` | `native/core/src/mission/spacecraft.rs:372` | Getter |
| `PropulsionSystem::thruster_tank_map` | `native/core/src/mission/spacecraft.rs:376` | Getter |
| `PayloadSpec::new` | `native/core/src/mission/spacecraft.rs:387` | Construct and validate payload |
| `PayloadSpec::validate` | `native/core/src/mission/spacecraft.rs:393` | Name must be non-empty |
| `PayloadSpec::name` | `native/core/src/mission/spacecraft.rs:400` | Getter |
| `Spacecraft::new` | `native/core/src/mission/spacecraft.rs:414` | Construct from PhysicalProperties (attitude starts `None`) |
| `Spacecraft::with_propulsion` | `native/core/src/mission/spacecraft.rs:425` | Builder: attach propulsion system |
| `Spacecraft::with_payloads` | `native/core/src/mission/spacecraft.rs:431` | Builder: attach payload specs |
| `Spacecraft::with_attitude` | `native/core/src/mission/spacecraft.rs:452` | Builder: attach `AttitudeSubsystem`; revalidates the spacecraft |
| `Spacecraft::with_comms` | `native/core/src/mission/spacecraft.rs:458` | Builder: attach `CommsSubsystem`; revalidates the spacecraft |
| `Spacecraft::validate` | `native/core/src/mission/spacecraft.rs:464` | Delegate validation to all sub-components (incl. attitude and comms when present) |
| `Spacecraft::physical` | `native/core/src/mission/spacecraft.rs:457` | Getter |
| `Spacecraft::propulsion` | `native/core/src/mission/spacecraft.rs:461` | Getter |
| `Spacecraft::payloads` | `native/core/src/mission/spacecraft.rs:465` | Getter |
| `Spacecraft::attitude` | `native/core/src/mission/spacecraft.rs:493` | Getter: `Option<&AttitudeSubsystem>`; `None` when no attitude subsystem is configured |
| `Spacecraft::comms` | `native/core/src/mission/spacecraft.rs:497` | Getter: `Option<&CommsSubsystem>`; `None` when no comms subsystem is configured |
| `FrameSpec::physical` | `native/core/src/mission/spacecraft.rs:511` | Construct PhysicalCartesian frame |
| `FrameSpec::rotating_nondimensional` | `native/core/src/mission/spacecraft.rs:518` | Construct RotatingNondimensional frame |
| `FrameSpec::hamiltonian` | `native/core/src/mission/spacecraft.rs:525` | Construct HamiltonianCanonical frame |
| `FrameSpec::name` | `native/core/src/mission/spacecraft.rs:541` | Getter |
| `FrameSpec::semantics` | `native/core/src/mission/spacecraft.rs:545` | Getter |
| `SpacecraftState::translational` | `native/core/src/mission/spacecraft.rs:564` | 6-DOF translational state constructor |
| `SpacecraftState::translational_mass` | `native/core/src/mission/spacecraft.rs:585` | 7-DOF translational + mass constructor |
| `SpacecraftState::hamiltonian` | `native/core/src/mission/spacecraft.rs:607` | Hamiltonian (q, p) state constructor |
| `SpacecraftState::from_state_vector` | `native/core/src/mission/spacecraft.rs:628` | Decode flat vector by layout; rejects Arbitrary |
| `SpacecraftState::to_state_vector` | `native/core/src/mission/spacecraft.rs:675` | Encode state back to flat vector |
| `SpacecraftState::validate` | `native/core/src/mission/spacecraft.rs:715` | Check time, frame, layout fields, dimension, finiteness |
| `SpacecraftState::expected_dim` | `native/core/src/mission/spacecraft.rs:740` | Delegates to StateLayout::expected_dim |
| `SpacecraftState::time` | `native/core/src/mission/spacecraft.rs:744` | Getter |
| `SpacecraftState::frame` | `native/core/src/mission/spacecraft.rs:748` | Getter |
| `SpacecraftState::state_layout` | `native/core/src/mission/spacecraft.rs:752` | Getter |
| `SpacecraftState::mass_kg` | `native/core/src/mission/spacecraft.rs:756` | Getter; Some only for TranslationalMass7 |
| `SpacecraftState::attitude` | `native/core/src/mission/spacecraft.rs:760` | Getter; stays `None` for all current layouts — config-level attitude lives on `Spacecraft::attitude`; a state-side attitude layout arrives with M1 |
| `SpacecraftState::angular_rate` | `native/core/src/mission/spacecraft.rs:764` | Getter; currently unused |
| `SpacecraftState::additional_state` | `native/core/src/mission/spacecraft.rs:768` | Getter; holds STM for Variational42 |
| `SpacecraftState::translational_components` | `native/core/src/mission/spacecraft.rs:772` | (pos, vel) for Trans6/Mass7/Var42; rejects Ham6 |
| `SpacecraftState::hamiltonian_coordinates` | `native/core/src/mission/spacecraft.rs:786` | (q, p) for Hamiltonian6 only |
| `StateLayout::expected_dim` | `native/core/src/runtime/state_layout.rs:11` | 6/7/42/6/None for each variant |

### Internal Types
| Type | Location | Description |
|------|----------|-------------|
| `HamiltonianState6` | `native/core/src/mission/spacecraft.rs:31` | Internal decode helper for 6-element q/p vectors |

## Bindings (PyO3)

### Source Files

- `native/bindings/src/types/mission/spacecraft.rs`

### Types
| Binding Type | Location | Maps To |
|--------------|----------|---------|
| `PyThrusterSpec` | `native/bindings/src/types/mission/spacecraft.rs:139` | `ThrusterSpec` |
| `PyFuelTankSpec` | `native/bindings/src/types/mission/spacecraft.rs:182` | `FuelTank` |
| `PyPropulsionSpec` | `native/bindings/src/types/mission/spacecraft.rs:204` | `PropulsionSystem` |
| `PySpacecraftSpec` | `native/bindings/src/types/mission/spacecraft.rs:252` | `Spacecraft` |
| `PySpacecraftState` | `native/bindings/src/types/mission/spacecraft.rs:352` | `SpacecraftState` |

### Exports
| Function | Location | Description |
|----------|----------|-------------|
| `PyThrusterSpec::new` | `native/bindings/src/types/mission/spacecraft.rs:150` | Python constructor for thruster spec |
| `PyFuelTankSpec::new` | `native/bindings/src/types/mission/spacecraft.rs:190` | Python constructor for fuel tank |
| `PyPropulsionSpec::new` | `native/bindings/src/types/mission/spacecraft.rs:213` | Python constructor for propulsion spec |
| `PySpacecraftSpec::new` | `native/bindings/src/types/mission/spacecraft.rs:266` | Python constructor; delegates to `from_parts` |
| `PySpacecraftSpec::to_core` | `native/bindings/src/types/mission/spacecraft.rs:321` | Build native Spacecraft from binding fields |
| `PySpacecraftState::new` | `native/bindings/src/types/mission/spacecraft.rs:368` | Requires explicit state_layout, frame_semantics, time_tag |
| `PySpacecraftState::from_core` | `native/bindings/src/types/mission/spacecraft.rs:515` | Wrap a native SpacecraftState directly |
| `parse_state_layout_name` | `native/bindings/src/types/mission/spacecraft.rs:28` | String to StateLayout; rejects "arbitrary" |
| `state_layout_name` | `native/bindings/src/types/mission/spacecraft.rs:44` | StateLayout to string (includes arbitrary) |
| `parse_frame_spec` | `native/bindings/src/types/mission/spacecraft.rs:74` | String pair to CoreFrameSpec |
| `parse_time_tag` | `native/bindings/src/types/mission/spacecraft.rs:97` | String + value to TimeTag |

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

- `PhysicalProperties.mass_kg`: finite and positive (`native/core/src/mission/spacecraft.rs:75`)
- `PhysicalProperties.area_m2`, `cd`, `cr`: finite and non-negative (`native/core/src/mission/spacecraft.rs:80`)
- Thruster directions: finite unit vectors within 1e-9 tolerance (`native/core/src/mission/spacecraft.rs:167`)
- Thruster/tank names: unique within propulsion system (`native/core/src/mission/spacecraft.rs:304`)
- PropulsionSystem: at least one thruster and one tank (`native/core/src/mission/spacecraft.rs:289`)
- `thruster_tank_map`: must match thruster count, indices in bounds (`native/core/src/mission/spacecraft.rs:299`)
- Payload names: non-empty (`native/core/src/mission/spacecraft.rs:394`)
- `Spacecraft::validate` delegates to `AttitudeSubsystem::validate` when an attitude subsystem is attached (`native/core/src/mission/spacecraft.rs:472`); see [attitude.md](attitude.md) for its rules
- `Spacecraft::validate` delegates to `CommsSubsystem::validate` when a comms subsystem is attached (`native/core/src/mission/spacecraft.rs:475`); see [comms.md](comms.md) for its rules
- `SpacecraftState::from_state_vector` rejects `Arbitrary` layout (`native/core/src/mission/spacecraft.rs:669`)
- Binding `parse_state_layout_name` rejects `"arbitrary"` (`native/bindings/src/types/mission/spacecraft.rs:34`)
- `Hamiltonian6` requires `HamiltonianCanonical` frame semantics (`native/core/src/mission/spacecraft.rs:607`)

## Cross-References

- Trajectory typed queries use SpacecraftState: `native/core/src/dynamics/trajectory/mod.rs:232` (`typed_state_at_index`), `:248` (`state_at`), `:254` (`initial_state`), `:259` (`final_state`)
- StateLayout enum: `native/core/src/runtime/state_layout.rs:2`
- Unit wrappers (MassKg, AreaM2, etc.): `native/core/src/runtime/units.rs:42`-`:90`
- `AttitudeSubsystem` and component specs: `native/core/src/mission/attitude.rs` — [attitude.md](attitude.md)
- `CommsSubsystem` and RF hardware specs: `native/core/src/mission/comms.rs` — [comms.md](comms.md)
- [propagation.md](propagation.md)
- [trajectory.md](../trajectory.md)
- [dynamics.md](../dynamics.md)
- [scenario.md](../scenario.md)
