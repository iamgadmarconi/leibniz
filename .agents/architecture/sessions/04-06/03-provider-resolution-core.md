# Session 03 - Core Provider Resolution

> **SUPERSEDED by Session 03R.** Session 03 partially landed (Context-backed
> resolution exists) but did not remove provider-bundle types or introduce
> `ResolvedEnvironment`. Session 03R completes this work.

## Goal
The provider-bundle vocabulary (`ProviderBundleSpec`, `ProviderKey`,
`ProviderRuntimeSet`) is removed from request and DTO surfaces. Force models
receive resolved `Arc<EphemerisProvider>` handles from a core-owned
`ResolvedEnvironment`, not from caller-assembled keyed bundles. Bindings stop
constructing provider bundles entirely.

## Preconditions
- Sessions 00 through 02 are complete.
- The typed request path already has `Spacecraft`, `SpacecraftState`,
  `ScenarioSpec`, and `PropagationOptions`.

## Scope

### Core environment resolution
- Modify `native/core/src/dynamics/providers/resolution.rs`; evolve
  `resolve_providers(scenario, t_eval, ctx)` into a `ResolvedEnvironment`
  that separates two concerns:
  1. **Dynamics data** (varies by `DynamicsSpec`): TwoBody gets `mu`, NBody
     gets `NBodyEphemerisData`, CR3BP gets mass ratio. Only n-body needs
     pre-sampled ephemeris for the EOM itself.
  2. **Perturbation environment** (uniform, does not dispatch on dynamics
     variant): resolves sun, central-body, and rotation handles based on
     `ScenarioSpec.perturbations`, not on which dynamics model is selected.
     SRP needs the sun whether the model is two-body or n-body.
- For n-body scenarios, perturbation handles may be extracted from the same
  `NBodyEphemerisData` used by the dynamics model — but this is a sharing
  optimization inside `ResolvedEnvironment`, not a reason to couple
  perturbation resolution to dynamics selection.
- Delete `resolve_twobody_providers` / `resolve_nbody_providers` as separate
  functions — perturbation resolution is one path.
- Delete `ProviderKey` enum — the resolver inspects `PerturbationConfig`
  variants to know what to resolve, not a declared `required_providers` list.
- Delete `ProviderBundleSpec` from `PropagationRequest` — requests carry
  symbolic scenario data, not pre-resolved provider bundles.
- Delete `ProviderRuntimeSet` — replace with `ResolvedEnvironment` that
  provides `Arc<EphemerisProvider>` handles directly to perturbation builders.
- Delete `PerturbationDescriptor::required_providers` field — no longer
  needed when the resolver controls wiring.

### Perturbation build signature
- Change perturbation `build(config, providers: &ProviderRuntimeSet)` to
  `build(config, env: &ResolvedEnvironment)` or to receive needed
  `Arc<EphemerisProvider>` handles as typed arguments.
- Update `srp.rs`, `drag.rs`, `gravity.rs` build functions accordingly.
- `EphemerisProvider` and `Arc<EphemerisProvider>` fields on force model
  structs are unchanged — only the wiring path changes.

### Propagation service
- Modify `native/core/src/propagation/service.rs`; route environment
  resolution through `PropagationService::prepare(..., ctx)`.
- `ResolvedEnvironment` is internal to core — not on `PropagationRequest`,
  not in DTOs, not visible to Python.

### Binding cleanup
- Modify `native/python/src/types/propagation_request.rs`; stop
  `PyPropagationRequest::to_core_request()` from calling any provider-bundle
  construction functions.
- Modify `native/python/src/bindings/propagation.rs`; stop
  `propagate_scenario_batch()` from pre-building provider bundles and shared
  n-body ephemeris.

### Tests
- Add native-core tests for environment resolution from
  `ScenarioSpec + Context` for:
  - two-body perturbation cases requiring Sun / central-body ephemeris
  - n-body scenarios requiring shared ephemeris sampling
- Add parity tests proving propagation works without any binding-layer
  provider construction.

## What survives
- `EphemerisProvider` — the runtime interpolating handle. This is the right
  abstraction at the force-model level.
- Pre-sampled position arrays as private data inside `ResolvedEnvironment`.
- `Arc<EphemerisProvider>` as fields on concrete force model structs.
- `nbody_builder.rs` (`build_nbody_ephemeris_from_registry`) — called
  internally by the resolver, not by bindings.

## Constraints
- Do not delete `native/python/src/bindings/provider_inputs.rs` in this
  session (dead code removal happens in Session 06).
- Do not switch Python off `propagate_scenario_batch` yet.
- Do not change batch grouping strategy yet.
- Do not delete any propagation binding in this session.

## Acceptance criteria
- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `pytest python/tests/api/test_propagator.py` passes.
- `git grep -n "ProviderBundleSpec" -- native/core/src/propagation/request.rs` returns no matches.
- `git grep -n "ProviderKey" -- native/core/src/dynamics/perturbations/` returns no matches.
- `git grep -n "ProviderRuntimeSet" -- native/core/src/dynamics/perturbations/` returns no matches.
- `git grep -n "required_providers" -- native/core/src/dynamics/perturbations/registry.rs` returns no matches.
- `git grep -n "build_provider_bundle(" -- native/python/src/types/ native/python/src/bindings/` returns no matches.
- `git grep -n "ResolvedEnvironment" -- native/core/src/` returns matches in the new core-owned path.

## Out of scope
- Deleting `provider_inputs.rs` (Session 06).
- Switching public Python call sites (Session 05).
- Shared-environment batch grouping.
- Custom dynamics migration.
