# Session 01 - Environment Unified Runtime World And No Unresolved Seams

## Goal

Close `environment` to green by making `ResolvedEnvironment` the only accepted
runtime world object for scenario-backed or symbolic workflows, with no
unresolved sentinel, no side world views, and no late completeness failures.

This session implements
[definitions.md Definition 3](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/definitions.md)
and addresses
[migration.md G2](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/migration.md)
plus the environment-specific findings from the component audit.

## Preconditions

- [00-scenario-declarative-boundary-and-typed-transport-closure.md](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/00-scenario-declarative-boundary-and-typed-transport-closure.md)
  is complete.

## Current-Branch State

- Planning, access, coverage, and transfers still materialize parallel world
  projections instead of consuming one resolved runtime world.
- `ResolvedEnvironment::unresolved()` still exists and is still used by live
  internal execution paths.
- Some runtime facts are still looked up after resolution through direct
  registry/context access instead of coming from the resolved environment.

## Scope

### 1. Make `ResolvedEnvironment` the universal runtime world

- Converge planning, access, coverage, transfers, and any scenario-backed
  propagation preparation on `ResolvedEnvironment` or private projections
  derived directly from it.
- Delete parallel body-ephemeris, frame-bundle, and reduced-world material
  paths as accepted architecture.

### 2. Delete unresolved and synthetic environment seams

- Remove `ResolvedEnvironment::unresolved()` and any equivalent partial or
  synthetic runtime-world carrier.
- If a workflow is scenario-backed or symbolic, it resolves through the real
  environment boundary.
- If a workflow is fully numeric and explicit, it stays outside the environment
  boundary entirely.
- Known in-scope migration targets for the `ResolvedEnvironment::unresolved()`
  deletion include `native/core/src/objectives/planner.rs`,
  `native/core/src/objectives/problems/transfer/mod.rs`,
  `native/core/src/propagation/service.rs`,
  `native/core/src/dynamics/service.rs`,
  `native/core/src/dynamics/providers/resolution.rs`, and
  `native/core/src/dynamics/perturbations/build.rs`. Migrate
  planning/objective callers alongside the core deletion so session
  `04-planning-objectives-resolved-runtime-and-command-fidelity-closure.md`
  does not inherit dangling `unresolved()` references, and co-ordinate
  with `01-dynamics-family-unification-and-alternate-seam-deletion.md`
  for the dynamics-side seams that drop away with `ModelSpec::Custom`.

### 3. Make completeness universal and early

- Require every body, provider, rotation, frame, and constant addressable by
  canonical consumers to be materialized before prepared execution begins.
- Move planning seed data, central-body constants, and similar runtime facts to
  resolved-environment access instead of direct post-resolution lookups.
- Remove late-failure and fabricated-default behavior from canonical consumers.

### 4. Add regression coverage

- Add tests proving planning, access, coverage, and transfers consume one
  resolved runtime-world boundary.
- Add tests proving incomplete runtime world data fails during resolution, not
  later in execution.
- Add tests proving the unresolved-environment seam is gone.

## Constraints

- Do not preserve reduced planning/access/coverage world projections as
  supported architecture.
- Do not keep `ResolvedEnvironment::unresolved()` or rename it under a new
  seam.
- Do not push completeness failures back into downstream consumers.

## Acceptance Criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `git grep -n "ResolvedEnvironment::unresolved" -- native/core/src`
  returns no matches.
- Native-core tests prove missing required runtime-world data fails in
  environment resolution for planning/access/coverage/transfers.
- Native-core tests prove canonical consumers no longer reconstruct parallel
  runtime-world projections after resolution.

## Out Of Scope

- Python facade/report/schema cleanup.
- Explicit numeric transfer utilities that never resolve symbolic world data.
