# Session 06 - Maneuver Force Seam

## Goal
`DynamicsRequest` carries a `maneuver_forces` field so that continuous
(finite-thrust) maneuver commands can be composed into the runtime dynamics
model through the same force path as drag and SRP. No actual finite-thrust
model is implemented in this session. This establishes the preparation seam
specified in
[dynamics.md section B.3](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/dynamics.md)
and the responsibility split in
[dynamics.md section B.5](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/dynamics.md):
"finite-thrust maneuver composition belongs to `DynamicsBuilder`; thrust
acceleration belongs on the same runtime force path as drag and SRP."

## Preconditions
- Sessions 00 through 05 are complete.
- `DynamicsBuilder::prepare()` is the canonical dynamics preparation entry
  point.

## Scope

### 1. Define `ManeuverForceSpec`

- Add to `native/core/src/dynamics/request.rs` (or a new file under
  `dynamics/`):
  ```rust
  pub enum ManeuverForceSpec {
      // Placeholder variant. Concrete finite-thrust specs will be added
      // when the thrust model is implemented.
  }
  ```
  The enum is intentionally empty or has a single placeholder variant.
  The purpose is to reserve the architectural seam, not to implement thrust.

### 2. Add `maneuver_forces` to `DynamicsRequest`

- Modify `native/core/src/dynamics/request.rs`; add field:
  ```rust
  pub maneuver_forces: Vec<ManeuverForceSpec>,
  ```
- Update `DynamicsRequest::new()` to accept the field (default to empty vec).
- Update `Validatable` impl if needed.

### 3. Thread through `DynamicsBuilder::prepare()`

- Modify `native/core/src/dynamics/service.rs`; `DynamicsBuilder::prepare()`
  should accept the maneuver forces from the request. When the vec is empty
  (current case), behavior is identical. When non-empty in the future,
  the builder will compose them into the runtime model alongside
  perturbations.
- Add a comment or doc string in `DynamicsBuilder::prepare()` marking the
  future composition point.

### 4. Thread through `PropagationService`

- Modify `native/core/src/propagation/service.rs`; when constructing
  `DynamicsRequest` in `from_request_inner()`, pass through
  `maneuver_forces` (empty vec for now, will be populated from
  `ManeuverPlan` when finite-thrust is implemented).
- The split described in
  [dynamics.md section B.4](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/dynamics.md)
  is:
  ```text
  ManeuverPlan
    -> impulsive commands -> propagation event pipeline (existing)
    -> finite-thrust commands -> DynamicsRequest.maneuver_forces (new seam)
  ```

### 5. Tests

- Add a unit test in `native/core/src/dynamics/request.rs` that constructs
  a `DynamicsRequest` with empty `maneuver_forces` and verifies preparation
  succeeds.
- Verify all existing propagation tests pass unchanged.

## Constraints
- No actual finite-thrust model implementation.
- No changes to `ManeuverPlan` parsing or impulsive burn handling.
- No changes to public Python API or binding signatures.
- The `ManeuverForceSpec` type may be empty or have a placeholder variant.
  It exists to reserve the architectural seam.

## Acceptance criteria
- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `git grep -n "maneuver_forces" -- native/core/src/dynamics/request.rs` returns at least one match.
- `git grep -n "ManeuverForceSpec" -- native/core/src/dynamics/` returns at least one match.
- All existing propagation and maneuver tests pass unchanged.

## Out of scope
- Finite-thrust model implementation.
- `ManeuverPlan` decomposition into impulsive vs continuous commands.
- Perturbation trait generalization for non-acceleration contributions.
- Mass-state dynamics (`TranslationalMassState7`).
