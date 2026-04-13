# Session 00 - Declarative Scenario Boundary

## Goal

Keep `ScenarioSpec` strictly declarative, with runtime constants,
source-selection policy, and symbolic physical lookup moved below native
context-backed preparation. This session implements
[definitions.md Definition 4](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md)
and closes
[migration.md G4](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/migration.md).

## Preconditions

- [definitions.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md)
  is authoritative for 04-10 session authoring.
- `cargo test -p native-core` passes on the current branch.
- `cargo test -p native-python` passes on the current branch.
- `pytest python/tests/` passes on the current branch.

## Current-Branch State

- Architecture-facing scenario declarations still carry resolved constants and
  source-selection details.
- Runtime coefficient-file selection and default-value policy still sit below
  those public declarations, which makes the declarative boundary too rich.
- The binding DTO layer still resolves symbolic two-body `mu` before native
  preparation.

## Scope

### 1. Remove runtime-bearing constants and source policy from public
scenario-side declarations

- Narrow `native/core/src/scenario.rs` so architecture-facing scenario and
  perturbation declarations keep symbolic identities and model-family
  selection, not resolved constants or provider policy.
- Remove public carrier fields such as body gravitational constants, radii,
  angular-rate overrides, and coefficient-path or equivalent file-source
  selectors from declarative scenario types.
- Keep any mechanically unavoidable translation step private, one-way, and
  deletion-oriented.

### 2. Move symbolic lookup and provider selection below native preparation

- Keep physical constant lookup, coefficient discovery, and runtime source
  selection inside core preparation in `Context`, `ResolvedEnvironment`, or
  private provider configuration.
- Do not preserve any binding-side symbolic `mu` resolution, central-body
  inference, or scenario-backed body-state lookup as canonical behavior.
- Make scenario-backed work reuse the native scenario/context boundary instead
  of decomposing into raw body/epoch fragments.

### 3. Keep bindings and Python facades transport-only for scenario assembly

- Update `native/python/src/types/scenario_spec.rs` and any matching Python
  API helpers so they transport typed symbolic scenario choices only.
- Remove default-registry symbolic resolution and equivalent runtime shaping
  from binding DTO conversion.
- Keep Python ergonomics only where they remain declarative and do not prebind
  runtime facts.

### 4. Add regression coverage for the declarative boundary

- Add tests proving typed scenario DTOs can be built without any resolved
  runtime constants or provider handles.
- Add tests proving symbolic two-body or perturbation declarations are resolved
  only during native preparation.
- Add tests proving coefficient-file or similar provider policy is not exposed
  on public declarative scenario shapes.

## Constraints

- Do not redesign `ResolvedEnvironment` itself in this session.
- Do not move propagation request-shape cleanup into this session beyond what
  is required for scenario-side declarative ownership.
- Do not invent a second provider-configuration API beside native preparation.

## Acceptance criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `pytest python/tests/` passes.
- `git grep -n "body_mu\\|body_radius\\|body_radius_km\\|omega\\|occulting_body_radius_km\\|sun_radius_km" -- native/core/src/scenario.rs native/python/src/types/scenario_spec.rs python/leibniz/api`
  returns no public declarative carrier matches.
- `git grep -n "coeff_path" -- native/core/src/scenario.rs native/python/src/types/scenario_spec.rs python/leibniz/api`
  returns no matches.
- Native-core and native-python tests prove symbolic two-body resolution occurs
  during native preparation rather than during DTO conversion.

## Out of scope

- Planning prepared-context ownership.
- `TimeTag` and logical-state cleanup.
- Transfer and CR3BP service-boundary convergence.
