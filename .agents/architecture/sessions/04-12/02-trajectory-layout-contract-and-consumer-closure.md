# Session 02 - Trajectory Layout Contract And Consumer Closure

## Goal

Make `Trajectory` a fully validated, layout-governed history object and remove
the remaining raw-vector and raw-row consumption paths from canonical callers.

This session implements
[definitions.md Definition 6](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/definitions.md)
and addresses
[migration.md G4](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/migration.md)
plus the trajectory-specific findings from the component audit.

## Preconditions

- [00-spacecraft-and-shared-state-contract-closure.md](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/00-spacecraft-and-shared-state-contract-closure.md)
  is complete.
- `cargo test -p native-core` passes on the current branch.
- `cargo test -p native-python` passes on the current branch.

## Current-Branch State

- `Trajectory::new(...)` still under-validates semantic invariants beyond flat
  buffer length.
- Public raw-vector interpolation still survives beside typed point-query
  surfaces.
- Multiple downstream consumers still read `states_flat` or raw knot prefixes
  directly instead of using layout-aware trajectory APIs.

## Scope

### 1. Enforce full trajectory invariants

- Make `Trajectory` construction and mutation reject empty histories,
  non-monotonic knots, fixed-layout `dim` mismatches, and derivative-shape
  inconsistencies.
- Keep invalid trajectory semantics impossible once a canonical trajectory is
  constructed.

### 2. Delete raw-vector compatibility as canonical API

- Remove public `interpolate_at(...)`.
- Stop treating `states_flat`, raw knot slices, or translational prefix slicing
  as accepted cross-component behavior outside trajectory-owning code.
- Add any narrow native projection helpers required so canonical consumers can
  remain typed and layout-aware without raw-row access.

### 3. Migrate in-scope consumers to layout-aware trajectory APIs

- Update coverage, ground-track, primer, element-objective, frame-helper, and
  Python trajectory-wrapper callers to use canonical typed or explicit
  projection APIs.
- Ensure layout-sensitive consumers branch on canonical state family semantics,
  not raw `dim` or hard-coded prefix assumptions.
- Add explicit handling rules for the dedicated Hamiltonian state family so
  typed point queries preserve `q1,q2,q3,p1,p2,p3` semantics while
  translational helpers continue to reject it.

### 4. Add regression coverage

- Add native-core tests for constructor invariants and public query failure
  modes.
- Add tests covering every public shared layout on typed point-query and
  projection paths.
- Add caller-level tests proving the migrated consumers no longer depend on raw
  row access.

## Constraints

- Do not redesign the underlying flat trajectory storage model.
- Do not redesign propagation result-envelope ownership beyond what raw seam
  deletion requires.
- Do not preserve `interpolate_at(...)` under a new public name.

## Acceptance Criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `git grep -n "interpolate_at\\(" -- native/core/src/trajectory native/python/src/types/trajectory.rs python/leibniz/api`
  returns no matches.
- `git grep -n "states_flat\\(|state_at_index\\(" -- native/core/src/coverage native/core/src/maneuvers/primer.rs native/core/src/objectives/problems/element.rs python/leibniz/api/frames.py`
  returns no matches.
- Native-core tests prove `Trajectory::new(...)` enforces the canonical layout
  invariants.
- Native-core and native-python tests cover the dedicated Hamiltonian state
  family on typed history/materialization paths and prove translational helpers
  still reject it.

## Out Of Scope

- Propagation batch/request transport redesign.
- Transfer-specific trajectory consumers.
- Planner/report cleanup outside trajectory-consumer migration.
