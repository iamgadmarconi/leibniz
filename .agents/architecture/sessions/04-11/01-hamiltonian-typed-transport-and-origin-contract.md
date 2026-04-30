# Session 01 - Hamiltonian Typed Transport And Origin Contract

## Goal

Expose Hamiltonian as a first-class typed transport family and remove the
remaining body-centric assumptions that conflict with opaque Hamiltonian state.
This session implements
[definitions.md Definition 3](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-11/definitions.md)
and addresses
[migration.md G3](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-11/migration.md).

## Preconditions

- Sessions 00:
  - [00-validated-scenario-and-propagation-request-hardening.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-11/00-validated-scenario-and-propagation-request-hardening.md)
  - [00-environment-completeness-and-planning-resolution.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-11/00-environment-completeness-and-planning-resolution.md)
  are complete.

## Current-Branch State

- Native core already owns first-class Hamiltonian domain and runtime layers.
- Python/PyO3 still cannot express Hamiltonian on the typed transport path.
- Request/origin assumptions still lean on body-centric semantics that do not
  fit canonical `[q,p]` state.

## Scope

### 1. Add typed Hamiltonian transport

- Extend the typed Python/PyO3 dynamics transport to represent Hamiltonian.
- Lower that transport to the native Hamiltonian dynamics family without helper
  detours.
- Keep Hamiltonian on the shared propagation boundary rather than on a public
  helper execution path.

### 2. Remove body-centric request assumptions for opaque Hamiltonian state

- Stop forcing Hamiltonian requests through origin semantics that only make
  sense for body-centered translational state.
- Keep Hamiltonian metadata opaque and truthful at the shared layout boundary.

### 3. Add end-to-end regression coverage

- Add native-python and native-core tests for typed scenario-backed Hamiltonian
  propagation.
- Prove the resulting history remains `Arbitrary` and rejects translational
  typed point-query/materialization paths.

## Constraints

- Do not invent a dedicated Hamiltonian state family in this session.
- Do not reintroduce public helper execution seams.

## Acceptance Criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `git grep -n "PyDynamicsPayload::Hamiltonian\\|hamiltonian(" -- native/python/src`
  returns matches.
- End-to-end tests prove typed Hamiltonian propagation goes through the shared
  propagation path and preserves opaque history semantics.

## Out Of Scope

- A final Hamiltonian typed state family.
- Generic trajectory compatibility cleanup outside Hamiltonian-specific cases.
