# Context Architecture — Target State

## Purpose

`Context` is the explicit native runtime dependency for code that needs SPICE
queries and body registry lookups.

## Cross-File Contract

- [../current/scenario.md](../current/scenario.md) covers declarative `ScenarioSpec` inputs
- [../current/environment.md](../current/environment.md) covers body registry, frames, and
  SPICE-backed environment utilities
- [../current/propagation.md](../current/propagation.md) covers
  `PropagationService::prepare_with_context(...)` and `PreparedPropagation`
- [../current/transfers.md](../current/transfers.md) covers
  `TransferService::prepare_with_context(...)`
- [environment.md](environment.md) covers `EnvironmentQuery` trait adoption
- [trait-contracts.md](trait-contracts.md) section 3 defines the trait

`ResolvedEnvironment` must remain internal to native core. It must not cross
the Python API.

## Architecture Rules

- Python constructs and passes `Context`.
- Native core resolves symbolic runtime state through `Context` when a
  service needs it.
- `ResolvedEnvironment` stays inside native core.
- Binding code stays transport-oriented and does not own runtime policy.

## EnvironmentQuery Decoupling

The canonical injection contract is defined in
[environment.md section 1](environment.md). This section summarizes it.

`Context::resolve_environment(...)` continues to return
`ResolvedEnvironment` by value (wraps `Arc<ResolvedEnvironmentData>`
internally). But all consumers downstream of resolution must accept
`&impl EnvironmentQuery`, not `&ResolvedEnvironment`.

This means `Context` is the resolution entry point. `EnvironmentQuery` is
the consumer contract. See [trait-contracts.md section 3](trait-contracts.md)
for the full trait definition and migration rules.

The resolution site (`resolution.rs`) and `Context` itself are exempt from
this rule — they construct the concrete struct.

## Industry Precedent

- **Orekit `DataContext`**: Interface providing `getTimeScales()`,
  `getFrames()`, `getCelestialBodies()`, `getGravityFields()`. Global
  default via `DataContext.getDefault()` exists but DI is preferred since
  v10.1. Our `Context` follows the same shape — lightweight entry point,
  no business logic.
- **Nyx `Arc<Almanac>`**: Single shared dependency passed to every `eom()`
  call. Cheap to clone. Our `Context<'_>` (borrowed, not Arc'd) is even
  lighter.

## Acceptance

- `Context` signature is unchanged: 2 borrowed fields (`&dyn SpiceBackend`,
  `&BodyRegistry`).
- `Context::resolve_environment(...)` still returns `ResolvedEnvironment`
  by value (not `Arc`). `ResolvedEnvironment` wraps
  `Arc<ResolvedEnvironmentData>` internally, so clone is cheap.
  Callers wrap into `Arc<dyn EnvironmentQuery>` at storage sites.
- All 22 downstream consumer files accept facet traits after resolution,
  not `&ResolvedEnvironment`. See the canonical contract in
  [environment.md section 1](environment.md).
- `ResolvedEnvironment` is not exposed in Python bindings.
- Binding code does not call `resolve_environment` directly.
