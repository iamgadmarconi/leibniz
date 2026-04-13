# Session 01 - Hamiltonian Opaque Runtime Boundary

## Goal

Keep Hamiltonian on the shared propagation service boundary while making its
history and typed-state semantics opaque until Leibniz defines a dedicated
Hamiltonian state family. This session implements the Hamiltonian parts of
[definitions.md Definition 1](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md),
[Definition 5](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md),
and
[Definition 7](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md),
and closes the Hamiltonian-specific drift in
[migration.md G1](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/migration.md)
and
[migration.md G5](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/migration.md).

## Preconditions

- Sessions 00:
  - [00-context-required-propagation-boundary.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/00-context-required-propagation-boundary.md)
  - [00-timetag-logical-state-contract.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/00-timetag-logical-state-contract.md)
  are complete.

## Current-Branch State

- Hamiltonian already exists as a first-class dynamics family, but still
  behaves like a helper-bucket runtime at the service edge.
- Built-in Hamiltonian dynamics still advertise translational layout semantics.
- Shared history/state helpers still try to materialize Hamiltonian data as if
  it were translational Cartesian state.

## Scope

### 1. Keep Hamiltonian on the shared propagation entry path

- Route supported Hamiltonian execution through the same public
  `PropagationRequest + Context -> prepare_with_context(...) ->
  PreparedPropagation -> run(prepared)` discipline as other runtime families.
- Do not preserve a public Hamiltonian helper execution seam beside the shared
  propagation service boundary.
- Keep any migration-only explicit numeric helper private and noncanonical if
  it cannot be deleted immediately.

### 2. Make Hamiltonian state layout opaque

- Update `native/core/src/dynamics/hamiltonian.rs` so Hamiltonian does not
  advertise `Translational6` or other translational fixed-family semantics.
- Treat Hamiltonian history as `Arbitrary` / opaque until a dedicated
  Hamiltonian state family exists.
- Remove typed-state assumptions in shared helpers that depend on Hamiltonian
  pretending to be translational Cartesian state.

### 3. Keep canonical response/history ownership without fake translational
semantics

- Preserve `PropagationResponse` and `Trajectory` as the canonical run and
  history owners for Hamiltonian execution.
- Update `native/core/src/trajectory/mod.rs` and any Hamiltonian-specific
  history materialization in `native/core/src/propagation/service.rs` so
  translational point-query helpers fail explicitly for opaque Hamiltonian
  history rather than returning misleading translational state.
- Keep future dedicated Hamiltonian state-family work possible without adding a
  second public history carrier now.

### 4. Add regression coverage for the opaque runtime boundary

- Add tests proving Hamiltonian propagation uses the shared service boundary.
- Add tests proving Hamiltonian trajectories remain canonical `Trajectory`
  objects but reject translational typed-state materialization.
- Add tests proving no fixed-family relabeling path silently reclassifies
  Hamiltonian history as translational.

## Constraints

- Do not define a new public Hamiltonian state family in this session.
- Do not redesign result-envelope wrappers in Python here.
- Do not preserve a second public Hamiltonian execution stack for compatibility.

## Acceptance criteria

- `cargo test -p native-core` passes.
- `git grep -n "StateLayout::Translational6" -- native/core/src/dynamics/hamiltonian.rs`
  returns no matches.
- Native-core tests prove Hamiltonian propagation enters through the shared
  propagation boundary.
- Native-core tests prove `Trajectory.state_at(...)` or equivalent typed-state
  helpers reject translational materialization for Hamiltonian history.
- No public Hamiltonian helper execution path survives beside the shared
  propagation service boundary.

## Out of scope

- General `TimeTag` and logical-state constructor cleanup.
- CR3BP history convergence.
- Transfer service-boundary migration.
