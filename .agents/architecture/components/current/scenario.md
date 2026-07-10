# Scenario — Current State

## Overview

Declarative world model for propagation and planning. Core owns the validated types; bindings provide typed PyO3 transport; Python exposes an ergonomic builder facade.

## Native Core

### Source Files

- `native/core/src/mission/scenario.rs`

### Public Types
| Type | Location | Description |
|------|----------|-------------|
| `BodyRegistryKey` | `native/core/src/environment/bodies/mod.rs:43` | Canonical validated body identity reused across scenarios, registries, providers, frames, and adapters |
| `DynamicsSpec` | `native/core/src/mission/scenario.rs:35` | Enum: TwoBody, Cr3bp, NBody, Hamiltonian |
| `AtmosphereModelId` | `native/core/src/mission/scenario.rs:122` | Enum: Exponential, Nrlmsis21 |
| `GravityPerturbationDecl` | `native/core/src/mission/scenario.rs:149` | Zonal harmonics perturbation declaration |
| `SphericalHarmonicsPerturbationDecl` | `native/core/src/mission/scenario.rs` | EGM2008 declaration owning one validated `SphericalHarmonicTruncation` |
| `DragPerturbationDecl` | `native/core/src/mission/scenario.rs:178` | Atmospheric drag perturbation declaration |
| `SrpPerturbationDecl` | `native/core/src/mission/scenario.rs:192` | Solar radiation pressure perturbation declaration |
| `PerturbationSpec` | `native/core/src/mission/scenario.rs:206` | Enum over all perturbation declarations |
| `ScenarioSpec` | `native/core/src/mission/scenario.rs:285` | Validated declarative scenario value object |
| `ScenarioOrigin` | `native/core/src/mission/scenario.rs:308` | CentralBody or SystemBarycenter origin |

### Public API
| Function / Method | Location | Description |
|--------------------|----------|-------------|
| `BodyRegistryKey::new()` | `native/core/src/environment/bodies/mod.rs:46` | Validates and canonicalizes an external body identifier at the boundary |
| `BodyRegistryKey::as_str()` | `native/core/src/environment/bodies/mod.rs` | Returns the canonical identity string |
| `DynamicsSpec::expected_dim()` | `native/core/src/mission/scenario.rs:94` | Returns state dimension (always 6) |
| `AtmosphereModelId::parse()` | `native/core/src/mission/scenario.rs:128` | Parses string to atmosphere model variant |
| `AtmosphereModelId::as_str()` | `native/core/src/mission/scenario.rs:136` | Returns canonical string identifier |
| `AtmosphereModelId::supported_ids()` | `native/core/src/mission/scenario.rs:143` | Lists accepted atmosphere model strings |
| `PerturbationSpec::body_id()` | `native/core/src/mission/scenario.rs:228` | Returns the body targeted by this perturbation |
| `ScenarioSpec::new()` | `native/core/src/mission/scenario.rs:314` | Constructs and validates, returns `Validated<ScenarioSpec>` |
| `ScenarioSpec::validate()` | `native/core/src/mission/scenario.rs:333` | Enforces all invariants on the spec |
| `ScenarioSpec::dynamics()` | `native/core/src/mission/scenario.rs:404` | Accessor for dynamics spec |
| `ScenarioSpec::frame()` | `native/core/src/mission/scenario.rs:408` | Accessor for frame string |
| `ScenarioSpec::epoch_et()` | `native/core/src/mission/scenario.rs:412` | Accessor for optional epoch |
| `ScenarioSpec::central_body()` | `native/core/src/mission/scenario.rs:416` | Accessor for optional central body |
| `ScenarioSpec::body_ids()` | `native/core/src/mission/scenario.rs:420` | Accessor for body id list |
| `ScenarioSpec::perturbations()` | `native/core/src/mission/scenario.rs:424` | Accessor for perturbation list |
| `ScenarioSpec::origin()` | `native/core/src/mission/scenario.rs:432` | Derives origin from dynamics type |
| `ScenarioSpec::expected_dim()` | `native/core/src/mission/scenario.rs:446` | Delegates to `DynamicsSpec::expected_dim()` |

### Internal Types
| Type / Method | Location | Description |
|---------------|----------|-------------|
| `DynamicsSpec::to_model_spec()` | `native/core/src/mission/scenario.rs:73` | Lowers to internal `ModelSpec` for runtime |
| `ScenarioSpec::to_model_spec()` | `native/core/src/mission/scenario.rs:428` | Delegates to dynamics `to_model_spec()` |
| `Validatable for ScenarioSpec` | `native/core/src/mission/scenario.rs:451` | Trait impl enabling `Validated<ScenarioSpec>` |

## Bindings (PyO3)

### Source Files

- `native/bindings/src/types/mission/scenario_spec.rs`
- `native/bindings/src/types/mod.rs` (registration at lines 85-90)

### Types
| Binding Type | Location | Maps To |
|--------------|----------|---------|
| `PyScenarioZonalHarmonics` | `native/bindings/src/types/mission/scenario_spec.rs:21` | `GravityPerturbationDecl` |
| `PyScenarioSphericalHarmonics` | `native/bindings/src/types/mission/scenario_spec.rs` | `SphericalHarmonicsPerturbationDecl` through the shared native truncation |
| `PyScenarioAtmosphericDrag` | `native/bindings/src/types/mission/scenario_spec.rs:81` | `DragPerturbationDecl` |
| `PyScenarioSolarRadiationPressure` | `native/bindings/src/types/mission/scenario_spec.rs:121` | `SrpPerturbationDecl` |
| `PyScenarioPerturbationTransport` | `native/bindings/src/types/mission/scenario_spec.rs:155` | `PerturbationSpec` (enum) |
| `PyDynamicsPayload` | `native/bindings/src/types/mission/scenario_spec.rs:163` | Internal enum backing `PyDynamicsSpec` |
| `PyDynamicsSpec` | `native/bindings/src/types/mission/scenario_spec.rs:177` | `DynamicsSpec` |
| `PyScenarioSpec` | `native/bindings/src/types/mission/scenario_spec.rs:222` | `ScenarioSpec` |

### Exports
| Function | Location | Description |
|----------|----------|-------------|
| `PyScenarioZonalHarmonics::declarative()` | `native/bindings/src/types/mission/scenario_spec.rs:36` | Factory for zonal gravity DTO |
| `PyScenarioSphericalHarmonics::declarative()` | `native/bindings/src/types/mission/scenario_spec.rs` | Factory that validates EGM2008 degree/order through the native truncation authority |
| `PyScenarioAtmosphericDrag::declarative()` | `native/bindings/src/types/mission/scenario_spec.rs:96` | Factory for drag DTO with atmosphere model |
| `PyScenarioSolarRadiationPressure::declarative()` | `native/bindings/src/types/mission/scenario_spec.rs:136` | Factory for SRP DTO with eclipse model |
| `PyDynamicsSpec::two_body()` | `native/bindings/src/types/mission/scenario_spec.rs:184` | Static constructor for two-body dynamics |
| `PyDynamicsSpec::cr3bp()` | `native/bindings/src/types/mission/scenario_spec.rs:191` | Static constructor for CR3BP dynamics |
| `PyDynamicsSpec::n_body()` | `native/bindings/src/types/mission/scenario_spec.rs:199` | Static constructor for n-body dynamics |
| `PyDynamicsSpec::hamiltonian()` | `native/bindings/src/types/mission/scenario_spec.rs:205` | Static constructor for Hamiltonian dynamics |
| `PyDynamicsSpec::kind` | `native/bindings/src/types/mission/scenario_spec.rs:211` | Getter returning dynamics kind string |
| `PyScenarioSpec::new()` | `native/bindings/src/types/mission/scenario_spec.rs:233` | Python `__init__`, delegates to `from_parts()` |
| `PyScenarioSpec::from_parts()` | `native/bindings/src/types/mission/scenario_spec.rs:279` | Internal factory with frame validation |
| `PyScenarioSpec::to_core_scenario()` | `native/bindings/src/types/mission/scenario_spec.rs:312` | Converts DTO to `Validated<CoreScenarioSpec>` |
| `extract_scenario_perturbations()` | `native/bindings/src/types/mission/scenario_spec.rs:393` | Maps transport perturbations to core specs |

## Python API

### Source Files

- `python/src/leibniz/api/mission/scenario.py`
- `python/tests/api/mission/test_scenario.py`

### Classes & Methods
| Class.method | Location | Description |
|--------------|----------|-------------|
| `TwoBodyDynamics` | `python/src/leibniz/api/mission/scenario.py:13` | Dataclass for Keplerian dynamics |
| `CR3BPDynamics` | `python/src/leibniz/api/mission/scenario.py:20` | Dataclass for CR3BP dynamics |
| `NBodyDynamics` | `python/src/leibniz/api/mission/scenario.py:28` | Dataclass for full n-body dynamics |
| `HamiltonianDynamics` | `python/src/leibniz/api/mission/scenario.py:34` | Dataclass for polynomial Hamiltonian dynamics |
| `Dynamics` (type alias) | `python/src/leibniz/api/mission/scenario.py:43` | Union of all dynamics dataclasses |
| `Scenario.__init__()` | `python/src/leibniz/api/mission/scenario.py:49` | Accepts optional epoch and frame |
| `Scenario.epoch` | `python/src/leibniz/api/mission/scenario.py:63` | Read/write property for epoch_et |
| `Scenario.frame` | `python/src/leibniz/api/mission/scenario.py:70` | Read-only property for frame string |
| `Scenario.bodies` | `python/src/leibniz/api/mission/scenario.py:75` | Resolves body names through catalog registry |
| `Scenario.body_names` | `python/src/leibniz/api/mission/scenario.py:80` | Returns copy of body name list |
| `Scenario.dynamics` | `python/src/leibniz/api/mission/scenario.py:84` | Read-only property for dynamics dataclass |
| `Scenario.central_body` | `python/src/leibniz/api/mission/scenario.py:88` | Read-only property for central body name |
| `Scenario.perturbations` | `python/src/leibniz/api/mission/scenario.py:92` | Returns native perturbation payloads |
| `Scenario.to_native_spec()` | `python/src/leibniz/api/mission/scenario.py:95` | Converts facade to `_native.PyScenarioSpec` |
| `Scenario.add_body()` | `python/src/leibniz/api/mission/scenario.py:124` | Adds body from catalog; optionally marks central |
| `Scenario.add_bodies()` | `python/src/leibniz/api/mission/scenario.py:137` | Batch-adds bodies from catalog |
| `Scenario.get_body()` | `python/src/leibniz/api/mission/scenario.py:142` | Looks up a registered body in the catalog |
| `Scenario.set_central_body()` | `python/src/leibniz/api/mission/scenario.py:155` | Sets central body from existing body list |
| `Scenario.set_two_body()` | `python/src/leibniz/api/mission/scenario.py:164` | Configures two-body dynamics |
| `Scenario.set_nbody()` | `python/src/leibniz/api/mission/scenario.py:176` | Configures n-body dynamics; requires epoch |
| `Scenario.set_cr3bp()` | `python/src/leibniz/api/mission/scenario.py:184` | Configures CR3BP dynamics with system |
| `Scenario.set_hamiltonian()` | `python/src/leibniz/api/mission/scenario.py:188` | Configures Hamiltonian dynamics with jac_h, clmo |
| `Scenario.add_gravity()` | `python/src/leibniz/api/mission/scenario.py:196` | Adds zonal or EGM2008 gravity perturbation |
| `Scenario.add_drag()` | `python/src/leibniz/api/mission/scenario.py:215` | Adds atmospheric drag perturbation |
| `Scenario.add_srp()` | `python/src/leibniz/api/mission/scenario.py:231` | Adds solar radiation pressure perturbation |

## Validation Rules

Enforced in `ScenarioSpec::validate()` at `native/core/src/mission/scenario.rs:333`:

- Frame must be non-empty (line 334)
- Provided `epoch_et` must be finite (line 337)
- Perturbation bodies must appear in `body_ids` (line 344)
- NBody requires `epoch_et` (line 353)
- TwoBody and NBody require non-empty `body_ids` and `central_body` in that list (line 360)
- CR3BP validates its system and requires barycentric bodies in `body_ids` (line 377)
- Hamiltonian rejects scenario perturbations (line 392)
- Individual perturbation validation: zonal degree >= 2; EGM2008 degree is
  within 2..=360 and order is at most degree. Config and Python delegate to
  the same native `SphericalHarmonicTruncation` constructor.

## Hamiltonian Polynomial Boundary (N14/N15)

Hamiltonian scenarios lower through the single fallible `PolynomialSystem`
constructor. Its private layout requires six variables, exact outer/inner
cardinality, finite coefficients, unique valid packed exponents, and bounded
degree and term work before evaluation. Config and PyO3 do not construct a
parallel unchecked representation. Symplectic execution accepts only a
validated bounded order and checked aggregate stage budget.

## Cross-References

- `native/core/src/runtime/context.rs` -- `Context` bundles body registry and SPICE backend
- `native/core/src/dynamics/dynamics/providers/resolution.rs` -- resolves `ScenarioSpec + Context` into `ResolvedEnvironment`
- `native/core/src/dynamics/propagation/shared_context.rs` -- propagation uses same scenario-resolution path
- `native/bindings/src/modules/mission/objectives.rs` -- planning entry point converts `PyScenarioSpec` to core
- `python/src/leibniz/api/runtime/context.py` -- `_catalog_context()` provides shared cached context
