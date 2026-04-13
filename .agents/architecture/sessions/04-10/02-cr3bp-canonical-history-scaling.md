# Session 02 - CR3BP Canonical History and Scaling

## Goal

Converge bounded CR3BP propagated history on canonical `Trajectory` ownership
and delete the noncanonical sample and overlay carriers that still survive,
including the incorrect all-components distance scaling path. This session
implements the history and scaling rules in
[definitions.md Definition 7](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md)
and closes the remaining half of
[migration.md G8](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/migration.md).

## Preconditions

- Sessions 01:
  - [01-cr3bp-service-entry-orchestration.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/01-cr3bp-service-entry-orchestration.md)
  are complete.

## Current-Branch State

- CR3BP manifold and related bounded-history paths still use
  `GeneratedTrajectory`, `TrajectoryStateSamples`, or equivalent sample
  carriers as peers of canonical `Trajectory`.
- `Cr3bpTrajectoryOverlay` still exists as a binding-owned history/presentation
  path.
- The overlay path still scales velocity with `distance_scale_km` instead of
  the system velocity scale.

## Scope

### 1. Make canonical `Trajectory` the only bounded-history owner

- Update `native/core/src/cr3bp/manifolds.rs` and
  `native/core/src/transfers/manifold/types.rs` so bounded propagated history is
  carried by canonical `Trajectory` or by private internal sample containers
  below the service boundary.
- Remove `GeneratedTrajectory`, `TrajectoryStateSamples`, and equivalent
  public/history-peer carriers from supported CR3BP architecture.
- Keep specialized CR3BP result types only for non-history domain products.

### 2. Delete or rewrite the overlay path on top of canonical history

- Remove `Cr3bpTrajectoryOverlay` as a public peer of canonical `Trajectory`,
  or rebuild any surviving presentation helper strictly on top of canonical
  `Trajectory` data.
- Keep presentation helpers separate from history ownership.
- Do not preserve binding-owned sample arrays as a second supported history
  contract.

### 3. Fix CR3BP scaling semantics everywhere they survive

- Enforce the frozen scaling rule: position uses distance scale, velocity uses
  velocity scale.
- Remove any path that multiplies all six state components by
  `distance_scale_km`.
- Add explicit regression coverage for scaling conversions so the dimensional
  bug cannot re-enter.

### 4. Add regression coverage for canonical CR3BP history

- Add native-core tests proving supported CR3BP bounded-history outputs are
  canonical `Trajectory` objects.
- Add native-python tests proving any surviving CR3BP presentation helper
  derives from canonical history and applies distinct position/velocity scales.
- Add tests proving specialized CR3BP result types no longer act as peer
  history carriers.

## Constraints

- Do not move supported CR3BP service-entry work back into bindings.
- Do not invent a CR3BP-specific history wrapper family to replace the deleted
  carriers.
- Do not redesign transfer numeric solver utilities here.

## Acceptance criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `git grep -n "GeneratedTrajectory\\|TrajectoryStateSamples\\|Cr3bpTrajectoryOverlay" -- native/core/src native/python/src`
  returns no matches.
- Native-core tests prove supported CR3BP bounded-history products use
  canonical `Trajectory`.
- Native-python tests prove any remaining CR3BP presentation helper applies
  distance scale to position and velocity scale to velocity.

## Out of scope

- CR3BP service-entry/orchestration migration.
- Hamiltonian opaque-history behavior.
- General Python result-wrapper cleanup outside CR3BP-specific carriers.
