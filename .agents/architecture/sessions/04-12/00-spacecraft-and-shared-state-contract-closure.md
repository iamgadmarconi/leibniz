# Session 00 - Spacecraft And Shared State Contract Closure

## Goal

Make `Spacecraft` and `SpacecraftState` fully closed native value objects and
replace the remaining inferred or placeholder state transport with an explicit
canonical shared-state contract.

This session implements
[definitions.md Definition 1](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/definitions.md),
[definitions.md Definition 12](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/definitions.md),
and addresses
[migration.md G1](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/migration.md)
plus the spacecraft-specific findings from the component audit.

## Preconditions

- [definitions.md](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/definitions.md)
  is authoritative for 04-12 session authoring.
- `cargo test -p native-core` passes on the current branch.
- `cargo test -p native-python` passes on the current branch.

## Current-Branch State

- `Spacecraft` and `SpacecraftState` still expose public writable fields in
  native core.
- Post-construction helpers still mutate spacecraft config without re-closing
  invariants.
- Python/PyO3 state transport still infers missing layout/time/frame semantics
  and still tunnels non-translational families through compatibility-era state
  shapes.

## Scope

### 1. Close native spacecraft and state construction

- Remove public writable fields and public mutation paths that bypass validated
  construction for `Spacecraft`, `SpacecraftState`, and subordinate shared-state
  payload objects.
- Keep construction explicit and invariant-preserving after creation.

### 2. Make shared state semantics explicit and truthful

- Introduce the dedicated Hamiltonian shared-state family with ordered
  coordinates `q1`, `q2`, `q3`, `p1`, `p2`, `p3`.
- Stop tunneling Hamiltonian or other non-translational payloads through
  translational placeholder semantics.
- Keep `StateLayout`, point-state semantics, and transport aligned end to end.
- Remove public inferred/opaque state transport from the canonical path.

### 3. Remove binding- and facade-owned state inference

- Make Python/PyO3 state transport require explicit family/time/frame semantics
  for canonical requests.
- Remove default inference of missing `state_layout`, `time_tag`, or
  `frame_semantics` from the canonical path.
- Keep Python convenience constructors only as thin builders over the explicit
  native-owned shared-state contract.

### 4. Add regression coverage

- Add native-core tests proving the spacecraft/state value-object boundary
  cannot be bypassed through public field mutation.
- Add native-python tests proving supported state families round-trip through
  typed transport without semantic invention.
- Add end-to-end tests proving Hamiltonian-facing state entry no longer uses
  fake translational semantics.

## Constraints

- Do not redesign `Trajectory` storage in this session.
- Do not redesign propagation service boundaries in this session.
- Do not preserve public inferred state construction as a compatibility shim.

## Acceptance Criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `git grep -n "pub .*: " -- native/core/src/spacecraft.rs`
  returns no matches for canonical spacecraft/shared-state value objects.
- `git grep -n "SpacecraftState::arbitrary" -- native/core/src native/python/src python/leibniz/api`
  returns no matches.
- Native-core and native-python tests prove Hamiltonian uses the dedicated
  `q1,q2,q3,p1,p2,p3` shared-state family on the public path.
- Native-core and native-python tests prove canonical state transport no longer
  infers missing semantics on the public path.

## Out Of Scope

- Trajectory consumer migration.
- Dynamics registry/service unification.
- Propagation response-envelope cleanup.
