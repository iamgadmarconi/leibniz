# Session 02 - Propagation Output Ownership

## Goal

Move the two remaining output-semantics responsibilities out of the bindings
layer and into native core, closing the "output ownership" gap identified in
[propagation.md section B.6](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/propagation.md):

1. CR3BP frame-origin tagging (system barycenter body names)
2. Post-maneuver trajectory resampling to the requested output grid

After this session the bindings function `propagate_batch_typed()` is a pure
pass-through: extract DTOs, call core, wrap response. It performs no
post-propagation mutation of trajectories.

## Background

The audit of propagation architecture against
[propagation.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/propagation.md)
found that the binding layer in `native/python/src/bindings/propagation.rs`
still owns two policy decisions that the spec assigns to core:

**CR3BP frame-origin tagging** (lines 119-172):
The bindings look up CR3BP system names via `cr3bp::systems::named_system()`,
extract primary/secondary body names, and call
`traj.inner.clone().with_origin(FrameOrigin::SystemBarycenter { ... })` after
core returns the response. Core's own `frame_origin()` on `PropagationRequest`
(request.rs line 151) already detects CR3BP but emits
`secondary: "unknown"` because it lacks the resolved system information.

**Post-maneuver resampling** (lines 174-191):
When burns are present, the bindings check whether the trajectory point count
differs from the requested `t_eval` length, build a uniform time grid, and
call `traj.inner.sample_at(&target_times)`. This is a data manipulation
decision and resampling policy that belongs in core per
[propagation.md section B.6](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/propagation.md):
"If maneuver execution changes the internal sample count and the user
requested a fixed output grid, core should own the resampling policy."

## Preconditions

- Session 01 (04-09 batch, naming-structural-alignment) is complete.
- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `pytest python/tests/` passes.

## Scope

### 1. Resolve CR3BP body names during preparation

Core already resolves the CR3BP system during scenario-backed preparation in
`PreparedPropagation::from_request_inner()` (service.rs). The CR3BP system
name is available on `ScenarioSpec.cr3bp_system`. The fix is to resolve body
names at preparation time and store them on `PreparedPropagation` so that
`build_trajectory_owned()` emits the correct `FrameOrigin` directly.

- Modify `native/core/src/propagation/service.rs`, `PreparedPropagation`;
  replace the `origin: FrameOrigin` field with a richer resolution that
  carries CR3BP body names when available.
- Modify `PreparedPropagation::from_request_inner()`; when the model is
  `PropagationModel::Scenario` and the dynamics is `DynamicsSpec::Cr3bp`,
  look up the system via `cr3bp::systems::named_system()` using
  `scenario.cr3bp_system` and build `FrameOrigin::SystemBarycenter` with the
  correct `primary` and `secondary` body names.
- For `PropagationModel::Spec(ModelSpec::Cr3bp { .. })` without a scenario,
  the current `"unknown"` fallback remains acceptable.
- Update `build_trajectory_owned()` if needed to consume the resolved origin.
- Add a test in `service.rs` that propagates a scenario-backed CR3BP request
  and asserts the returned trajectory has
  `FrameOrigin::SystemBarycenter { primary: "earth", secondary: "moon" }`
  (or the appropriate system).

### 2. Move post-maneuver resampling into core

When `run_with_maneuvers()` produces a trajectory whose point count differs
from the caller's requested `t_eval` grid, core should resample before
returning `PropagationResponse`.

- Modify `native/core/src/propagation/service.rs`, `run_with_maneuvers()`;
  after `build_trajectory_owned()`, compare the trajectory point count with
  the requested `t_eval.len()`. If they differ and `t_eval.len() >= 2`,
  resample the trajectory to match the originally requested output grid
  using `trajectory.sample_at(&self.t_eval)`.
- The requested `t_eval` is already available on `PreparedPropagation`.
- Add a test in `service.rs` that propagates with at least one impulsive burn
  and verifies the returned trajectory has exactly `t_eval.len()` points on
  the expected uniform grid.

### 3. Remove output mutations from bindings

With both responsibilities moved to core, the binding-layer post-processing
becomes dead code.

- Modify `native/python/src/bindings/propagation.rs`; remove the
  `request_metadata` collection (the `(has_burns, requested_points,
  cr3bp_bodies)` tuple), the CR3BP body name lookup, the
  `with_origin(...)` call, and the `needs_resample` / `sample_at` block.
- The result loop should reduce to: match on `BatchItemResult::Ok(resp)`,
  call `PropagationResult::from_response(resp)`, push to results.
- Remove the `cr3bp::systems::named_system` import if no longer used
  elsewhere in the file.

### 4. Tests

- Existing `pytest python/tests/` tests that exercise CR3BP propagation must
  still produce trajectories with correct system-barycenter frame origins.
- Existing tests that exercise maneuver propagation must still produce
  trajectories with the expected number of output points.
- The binding-level test `register_exports_all_expected_functions()` should
  continue to pass unchanged.

## Constraints

- Do not change `PropagationResponse` fields or public Python result shape.
- Do not change `Trajectory::sample_at()` semantics.
- Do not introduce new `PropagationOptions` fields; the resampling decision
  is implicit (requested `t_eval` vs produced point count after maneuvers).
- Do not change `PropagationModel` enum structure or add new variants.
- Do not touch batch grouping, environment sharing, or dynamics preparation.
- Scope 3 is a pure deletion in the bindings layer, conditioned on Scopes 1
  and 2 landing correctly.

## Acceptance criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `pytest python/tests/` passes.
- `git grep -n "cr3bp_bodies" -- native/python/src/bindings/propagation.rs`
  returns no matches.
- `git grep -n "needs_resample" -- native/python/src/bindings/propagation.rs`
  returns no matches.
- `git grep -n "with_origin" -- native/python/src/bindings/propagation.rs`
  returns no matches.
- `git grep -n "sample_at" -- native/python/src/bindings/propagation.rs`
  returns no matches.
- `git grep -n "named_system" -- native/python/src/bindings/propagation.rs`
  returns no matches.
- A test in `native/core/src/propagation/service.rs` asserts that a
  scenario-backed CR3BP propagation returns a trajectory with
  `FrameOrigin::SystemBarycenter` containing resolved body names (not
  `"unknown"`).
- A test in `native/core/src/propagation/service.rs` asserts that maneuver
  propagation resamples to the requested `t_eval` grid.
- The bindings result loop in `propagate_batch_typed` contains no trajectory
  mutation logic.

## Out of scope

- Explicit `ResamplingPolicy` on `PropagationOptions`
  (future enhancement if users need non-uniform or no-resample options).
- `PropagationModel::Spec` CR3BP body-name resolution without a scenario
  (requires a different resolution path; the `"unknown"` fallback remains).
- Request model cleanup (flat-to-structured field migration).
- Maneuver lowering into dynamics/events
  (covered by the dynamics alignment track, Session 06).
- Batch shared-environment reuse
  (covered by Session 01, batch-environment-sharing).
