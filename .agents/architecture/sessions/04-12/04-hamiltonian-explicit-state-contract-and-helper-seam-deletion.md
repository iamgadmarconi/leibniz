# Session 04 - Hamiltonian Explicit State Contract And Helper-Seam Deletion

## Goal

Close the remaining Hamiltonian delta to green by making Hamiltonian authoring,
request construction, propagation, and batch execution use one explicit
non-translational state contract on the shared native service boundary.

This session implements
[definitions.md Definition 7](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/definitions.md)
and addresses
[migration.md G3](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/migration.md)
plus the Hamiltonian-specific findings from the component audit.

## Preconditions

- [00-spacecraft-and-shared-state-contract-closure.md](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/00-spacecraft-and-shared-state-contract-closure.md)
  is complete.
- [02-trajectory-layout-contract-and-consumer-closure.md](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/02-trajectory-layout-contract-and-consumer-closure.md)
  is complete.
- [01-dynamics-family-unification-and-alternate-seam-deletion.md](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/01-dynamics-family-unification-and-alternate-seam-deletion.md)
  is complete.
- [03-propagation-single-pipeline-and-response-closure.md](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/03-propagation-single-pipeline-and-response-closure.md)
  is complete.

## Current-Branch State

- Hamiltonian is a first-class typed dynamics family on the public
  scenario-backed propagation path.
- Hamiltonian history is correctly opaque at the shared layout boundary.
- Hamiltonian input authoring still piggybacks on translational
  `SpacecraftState` transport semantics.
- Hamiltonian requests with no `central_body` still fabricate physical-origin
  metadata.
- Supported Hamiltonian scenario-backed requests still depend on
  `StateLayout::Arbitrary` and request/result fallback sites that predate the
  dedicated Hamiltonian family.

## Scope

### 1. Introduce the final explicit Hamiltonian point-state contract

- Introduce the dedicated shared Hamiltonian state family with ordered
  coordinates `q1`, `q2`, `q3`, `p1`, `p2`, `p3`.
- Converge Python, PyO3, native request building, shared point-state transport,
  and trajectory layout metadata on that one Hamiltonian contract.
- Delete the current `[q,p] -> position/velocity` alias path.
- Delete the remaining public Hamiltonian dependence on
  `StateLayout::Arbitrary` once the dedicated Hamiltonian state family is
  landed end to end.
- Make typed point-state materialization preserve Hamiltonian coordinates as
  Hamiltonian coordinates.
- Keep translational helpers rejecting Hamiltonian unless they are explicitly
  Hamiltonian-aware.

### 2. Remove fabricated physical metadata from Hamiltonian requests and results

- Stop assigning physical-body origin fallbacks such as `Sun` or `"unknown"` to
  Hamiltonian requests, trajectories, or point states.
- Keep Hamiltonian frame/origin metadata truthful and opaque wherever Leibniz
  does not have real semantics.

### 3. Delete Hamiltonian helper execution and batch exceptions

- Remove any Hamiltonian dependence on deleted helper-only execution paths.
- Make Hamiltonian participate in the same context-backed preparation and batch
  grouping rules as other first-class families.
- Do not leave a Hamiltonian-only public or private alternate execution seam
  behind.

### 4. Add regression coverage

- Add native-core, native-python, and Python tests for explicit Hamiltonian
  state transport, scenario-backed propagation, and batch execution.
- Prove translational point-query, frame-conversion, and materialization
  helpers still reject Hamiltonian history by default.

## Constraints

- Do not preserve translational compatibility constructors or aliases for
  Hamiltonian authoring.
- Do not introduce a second public Hamiltonian propagation or batch API.

## Acceptance Criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `pytest python/tests/api/test_scenario.py python/tests/api/test_propagator.py python/tests/api/test_results.py -q`
  passes.
- End-to-end tests prove Hamiltonian input is no longer authored through
  translational `position/velocity` semantics.
- End-to-end tests prove Hamiltonian uses the dedicated `q1,q2,q3,p1,p2,p3`
  state family and trajectory layout.
- No Hamiltonian request or result path fabricates a physical body origin when
  the semantics are opaque.
- `git grep -n "hamiltonian scenario-backed propagation requires an arbitrary initial_state layout" -- native/core/src/propagation/request.rs`
  returns no matches.
- `git grep -n "unwrap_or(FrameOrigin::Sun)" -- native/core/src/propagation/request.rs`
  returns no matches on Hamiltonian request construction.
- `git grep -n "CentralBody(\\\"unknown\\\"" -- native/core/src/propagation/service.rs native/python/src/types/trajectory.rs`
  returns no matches on Hamiltonian-facing request/result transport.

## Out Of Scope

- Generic trajectory/query cleanup for non-Hamiltonian layouts.
- New Hamiltonian-domain analysis algorithms unrelated to the shared runtime
  boundary.
