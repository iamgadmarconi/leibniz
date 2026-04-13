# Dynamics Architecture — Target State

## Industry Precedent

- **Orekit `ForceModel` interface**: `acceleration(SpacecraftState, double[])`.
  Force models are peer strategies in a flat list on the propagator. No
  inheritance hierarchy. Our `Perturbation` trait follows the same flat
  composition pattern.
- **Nyx three-tier dynamics**: `Dynamics` (top-level generic EOM),
  `AccelModel` (orbit-only accelerations), `ForceModel` (spacecraft-dependent
  forces). `OrbitalDynamics` holds `Vec<Arc<dyn AccelModel>>`;
  `SpacecraftDynamics` composes orbital dynamics + force models + guidance.
  Our `DynamicsModel` + `compose_dynamics()` pipeline is equivalent.
- **GMAT `ODEModel` Composite**: Aggregates `PhysicalModel` list, iterates
  `GetDerivatives()`. Simple but no self-description. Our `model_spec()`
  addition addresses this gap.
- **Basilisk `DynamicEffector` / `StateEffector`**: Stateless force
  providers vs. stateful ODE components. Maps to our perturbation vs.
  mass-augmented dynamics distinction.

Cross-doc refs:
- [../current/scenario.md](../current/scenario.md) defines `ScenarioSpec` and `DynamicsSpec`.
- [../current/propagation.md](../current/propagation.md) defines `PropagationRequest`,
  `PreparedPropagation`, and `PropagationService`.
- [../current/context.md](../current/context.md) defines the runtime `Context`.
- [../current/environment.md](../current/environment.md) defines `ResolvedEnvironment`.
- [../current/trajectory.md](../current/trajectory.md) covers the public trajectory surface.
- [../current/cr3bp.md](../current/cr3bp.md) covers CR3BP-specific services.
- [../current/hamiltonian.md](../current/hamiltonian.md) covers the polynomial Hamiltonian model.
- [trait-contracts.md](trait-contracts.md) defines DynamicsModel enhancement
  and TimeReversal<M>.
- [perturbations.md](perturbations.md) defines perturbation cleanup targets.

## Composition Rules

These constraints govern dynamics composition and must be preserved:

- Perturbations only compose on translational 6-state or translational-mass
  7-state models.
- CR3BP perturbations require explicit dimensional scaling.
- Hamiltonian and variational layouts are not perturbation-compatible.
- `ManeuverForceSpec::Thrust` becomes a `ThrustPerturbation` and uses the
  same perturbation wrapper as gravity/drag/SRP.
- Impulsive maneuvers stay in the propagation event pipeline, not the
  dynamics wrapper.

## Internal Vs Exposed

Keep these as internal core seams:

- `DynamicsRequest`
- `PreparedDynamics`
- `compose_dynamics(...)`
- `MassAugmentedDynamics`
- the concrete family modules under `native/core/src/dynamics/dynamics/`

Keep these as exposed boundaries:

- `ModelFactory::descriptors()`
- `PropagationService::prepare_with_context(...)`
- `propagate_typed(...)` and `propagate_batch_typed(...)`
- the Python `Propagator` and `CR3BP` wrappers

## New Targets

### DynamicsModel `model_spec()` Method

Add `model_spec()` to the `DynamicsModel` trait to eliminate the
`as_any().downcast_ref()` chain in `registered_model_spec()`.
See [trait-contracts.md section 1](trait-contracts.md).

### TimeReversal<M> Generic Wrapper

Replace `TimeReversedCr3bp` with `TimeReversal<M: DynamicsModel>`.
See [trait-contracts.md section 2](trait-contracts.md).

### Perturbation Cleanup

- Eliminate drag duplication (see [perturbations.md section 1](perturbations.md))
- Introduce `PerturbationProviders` context struct
  (see [perturbations.md section 2](perturbations.md))
- Eliminate `unreachable!()` in constructors
  (see [perturbations.md section 3](perturbations.md))
