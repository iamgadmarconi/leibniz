# Session 00 - Environment Builder Contract

## Goal

Make `ResolvedEnvironment` the only architecture-facing runtime environment
contract consumed by perturbation, event, and related preparation builders.
`ProviderRuntimeSet` may survive only as a strictly private implementation
detail. This session implements
[definitions.md Definition 2A](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md).

## Preconditions

- [definitions.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md)
  is authoritative for 04-10 session authoring.
- `Context::resolve_environment(...)` and `ResolvedEnvironment` already exist as
  the canonical propagation environment path.

## Current-Branch State

- The refreshed docs say provider-bundle vocabulary is gone from the
  architecture.
- Some prepared-form descriptions and builder seams still mention
  `ProviderRuntimeSet`, which leaves room for a second internal contract to
  escape back into stable code paths.

## Scope

### 1. Freeze builder-facing runtime inputs

- Perturbation builders, event-preparation builders, and maneuver-environment
  builders must consume `ResolvedEnvironment` or values derived from it.
- No stable builder contract may require `ProviderRuntimeSet`.

### 2. Contain any surviving provider intermediary

- If `ProviderRuntimeSet` still exists in code, keep it:
  - private to the environment-resolution module
  - private to native-core preparation helpers
  - invisible to architecture-facing builder traits and session acceptance
    criteria

### 3. Update signatures and callers

- Normalize native-core builder signatures so they consume:
  - `&ResolvedEnvironment`
  - prepared runtime values derived from `ResolvedEnvironment`
- Remove or narrow any builder signatures that still expose
  `ProviderRuntimeSet` directly.

### 4. Add enforcement tests

- Add compile-level and unit-level checks that the stable builder seam uses
  `ResolvedEnvironment`.

## Constraints

- Do not change the public environment architecture itself.
- Do not collapse `EventContext` in this session; that is handled in a
  subsequent session.
- Do not reintroduce any provider-bundle vocabulary under a new name.

## Acceptance criteria

- `cargo test -p native-core` passes.
- `git grep -n "ProviderRuntimeSet" -- native/core/src` returns matches only in
  private resolution/preparation internals, not in stable builder contracts.
- `git grep -n "build(.*ProviderRuntimeSet" -- native/core/src` returns no
  matches in stable builder APIs.
- Stable event/perturbation builder signatures consume `ResolvedEnvironment` or
  runtime values derived from it.

## Out of scope

- Public request cleanup.
- `EventContext` collapse.
- Planning prepared context.
