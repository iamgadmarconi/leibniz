# Session 01 - State Layout Family Contract

## Goal

Make `StateLayout` the explicit semantic contract for native state families, so
fixed layouts are declared rather than inferred and typed state behavior no
longer depends on arbitrary relabeling or raw slot conventions. This session
implements
[definitions.md Definition 5](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md)
and closes the core typed-state drift in
[migration.md G5](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/migration.md).

## Preconditions

- Session 00:
  - [00-declarative-scenario-request-shapes.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/00-declarative-scenario-request-shapes.md)
  is complete.

## Current-Branch State

- Canonical preparation still relabels some `Arbitrary` models into fixed
layouts from vector length alone.
- Built-in dynamics such as Hamiltonian still advertise `Arbitrary` even when
they participate in fixed-family behavior.
- Maneuver-aware mass semantics and variational semantics still rely on wrapper
conventions or parallel typed-state machinery.

## Scope

### 1. Make fixed-family declarations explicit

- Ensure built-in translational, mass-augmented, and variational models declare
their fixed layout families up front.
- Keep truly arbitrary models opaque unless there is an explicit adapter that
promotes them into a fixed family.
- Remove any model declaration that relies on a later relabeling pass to become
a fixed layout.

### 2. Remove dimension-driven relabeling on canonical paths

- No request or preparation path may infer `Translational6`,
`TranslationalMass7`, or `Variational42` from vector length alone.
- Validate fixed-family compatibility through explicit model or adapter
contracts, not by inspecting buffer length.
- Keep unsupported arbitrary layouts failing explicitly rather than silently
promoting them.

### 3. Unify maneuver-aware and variational semantics under `StateLayout`

- Make mass-aware finite-thrust semantics consume explicit
`TranslationalMass7` ownership rather than wrapper-only slot conventions.
- Remove any second architecture-level typed-state system beside
`StateLayout`, including separate variational-only semantic carriers.
- Preserve `Trajectory.state_at(...)` and typed index queries as the canonical
typed point-query surfaces for supported fixed layouts.

### 4. Add regression coverage for layout semantics

- Add tests that reject arbitrary-to-fixed relabeling when no explicit adapter
exists.
- Add tests that preserve typed `Trajectory.state_at(...)` behavior for each
frozen fixed family.
- Add tests that validate maneuver-aware mass semantics through explicit layout
checks rather than raw index assumptions.

## Constraints

- Do not redesign Python wrapper/state shapes in this session.
- Do not introduce new fixed layout families beyond those frozen in
[definitions.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md)
without an explicit adapter contract.
- Do not change out-of-bounds trajectory query policy here.

## Acceptance criteria

- `cargo test -p native-core` passes.
- `git grep -n "arbitrary()" -- native/core/src/dynamics/hamiltonian.rs`
returns no matches.
- `git grep -n "trait VariationalDynamics" -- native/core/src`
returns no matches.
- No canonical request/preparation path infers a fixed `StateLayout` from
vector length alone.
- Native-core tests cover explicit rejection of arbitrary-to-fixed relabeling.
- Native-core tests preserve typed `Trajectory.state_at(...)` behavior for the
supported fixed layouts.

## Out of scope

- Python `SpacecraftState` wrapper alignment.
- History/result compatibility deletion in public APIs.
- Maneuver runtime unification inside `PropagationService::run(...)`.

