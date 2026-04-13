# Session 07 - CR3BP Dynamic System And Heteroclinic Boundary Closure

## Goal

Close the remaining CR3BP delta to green by making every supported public CR3BP
workflow use one typed native boundary with first-class named and dynamic
system transport, faithful heteroclinic/manifold request shapes, and canonical
history/result ownership.

This session implements
[definitions.md Definition 8](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/definitions.md)
and addresses
[migration.md G5](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/migration.md)
plus the CR3BP-specific findings from the component audit.

## Preconditions

- [00-scenario-declarative-boundary-and-typed-transport-closure.md](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/00-scenario-declarative-boundary-and-typed-transport-closure.md)
  is complete.
- [01-dynamics-family-unification-and-alternate-seam-deletion.md](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/01-dynamics-family-unification-and-alternate-seam-deletion.md)
  is complete.
- [03-propagation-single-pipeline-and-response-closure.md](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/03-propagation-single-pipeline-and-response-closure.md)
  is complete.
- [06-transfers-canonical-service-boundary-closure.md](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/06-transfers-canonical-service-boundary-closure.md)
  is complete.

## Current-Branch State

- Corrected initial-condition, family, and manifold entrypoints largely route
  through `Cr3bpService`.
- Dynamic CR3BP systems are scaffolded but not executable end to end through
  scenario resolution and service transport.
- Public heteroclinic entry still loses semantics by collapsing distinct source
  and target manifold requests.
- The Python CR3BP facade still manufactures `Context()` on supported
  runtime-resolving workflow paths instead of requiring caller-owned runtime
  dependencies explicitly.
- The CR3BP component still spans auxiliary workflow modules
  (`continuation`, `correctors`, `center_manifold`, and
  `transfers/manifold`), but the session text does not yet treat that full
  surface as the closure set.
- CR3BP-facing connection results still expose raw state/sample bags.

## Scope

### 1. Make named and dynamic CR3BP systems first-class end to end

- Converge scenario transport, service requests, and runtime resolution on one
  explicit CR3BP system family that covers both named systems and
  `Cr3bpDynamicSystem`.
- Delete public `mu` fragments, body-name fragments, or adapter inference paths
  that survive only because dynamic systems are not wired through.

### 2. Close public CR3BP workflow boundaries

- Route corrected initial conditions, family generation, manifold generation,
  and heteroclinic connection entry through typed native request/result
  boundaries only.
- Treat `native/core/src/cr3bp`, `native/core/src/continuation`,
  `native/core/src/correctors`, `native/core/src/center_manifold`, and
  `native/core/src/transfers/manifold` plus the CR3BP binding/Python facades as
  the closure surface for supported public CR3BP workflows.
- Require caller-owned `Context` on any supported CR3BP public workflow that
  resolves runtime data or executes context-backed native services; do not
  preserve hidden `Context()` creation in Python facades for those paths.
- Keep bindings and Python as adapters/facades only; no deep helper
  orchestration, no binding-owned workflow composition, and no collapsing
  distinct source/target manifold inputs into one config.

### 3. Converge CR3BP product ownership

- Move propagated arcs and state outputs onto canonical `Trajectory`,
  `SpacecraftState`, or typed CR3BP-native pre-transfer result objects.
- Make CR3BP manifold and system products the canonical typed inputs to
  `TransferService` for heteroclinic connection execution.
- Delete raw `state_u`, `state_s`, `points_src`, `points_tgt`, overlay-only
  history bags, and any binding-owned scaling/reconstruction contract.
- Delete direct CR3BP-family and CR3BP-manifold consumption of
  `Trajectory.states_flat()`, raw knot-prefix slicing, and equivalent
  trajectory-unpacking helpers so CR3BP history ownership is canonical end to
  end.

### 4. Delete alternate propagation seams inside CR3BP workflows

- Remove deleted helper execution seams from CR3BP public workflows and
  manifold branch propagation.
- Keep propagation and transfer execution on canonical `PropagationService` and
  `TransferService` boundaries.

### 5. Add regression coverage

- Add native-core, native-python, and Python tests for named-system and
  dynamic-system entry, distinct heteroclinic source/target manifold configs,
  and canonical result/history ownership.
- Add native-core tests proving CR3BP family/manifold production code consumes
  propagated history through canonical `Trajectory`/typed surfaces rather than
  `states_flat()` unpacking helpers.
- Prove no supported public CR3BP path depends on binding-owned scaling or
  helper orchestration.

## Constraints

- Do not create a CR3BP-only propagation stack or a second public transfer API.
- Do not preserve raw numeric sample bags as public compatibility fields.

## Acceptance Criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `pytest python/tests/api/test_cr3bp.py python/tests/api/test_transfers.py -q`
  passes.
- `git grep -n "prepare_custom_model" -- native/core/src/cr3bp native/python/src/bindings/cr3bp.rs`
  returns no matches.
- `git grep -n "prepare_custom_model" -- native/core/src/cr3bp native/core/src/continuation native/core/src/correctors native/core/src/center_manifold native/core/src/transfers/manifold native/python/src/bindings/cr3bp.rs`
  returns no matches on supported public workflow paths.
- `git grep -n "states_flat\\(|state_at_index\\(" -- native/core/src/cr3bp`
  returns no matches in production CR3BP history-consumer code.
- The CR3BP closure evidence and final audit explicitly cover
  `native/core/src/cr3bp`, `native/core/src/continuation`,
  `native/core/src/correctors`, `native/core/src/center_manifold`,
  `native/core/src/transfers/manifold`, `native/python/src/bindings/cr3bp.rs`,
  `native/python/src/types/cr3bp_results.rs`, and
  `python/leibniz/api/cr3bp.py` rather than treating
  `native/core/src/cr3bp` alone as the full component surface.
- `git grep -n "ctx or Context\\(" -- python/leibniz/api/cr3bp.py`
  returns no matches on supported runtime-resolving public workflow paths.
- `git grep -n "state_u\\|state_s\\|points_src\\|points_tgt\\|trajectory_overlay" -- native/python/src/bindings/cr3bp.rs native/python/src/types/cr3bp_results.rs python/leibniz/api/cr3bp.py`
  returns no matches on supported public result paths.

## Out Of Scope

- New CR3BP algorithms that do not affect the supported public boundary.
- Transfer workflows unrelated to CR3BP-produced products.
