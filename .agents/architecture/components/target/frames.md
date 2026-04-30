# Target: Frame Engine Overhaul

Addresses the monolithic frame dispatch and coupled `FrameContext`.

## Industry Precedent

- **Orekit `TransformProvider`**: Each `Frame` node holds a Strategy
  (`TransformProvider`) that computes `Transform getTransform(date)`. Frame
  graph is walked via parent links; transforms compose automatically. No
  central match/switch. This is the target pattern — per-engine trait
  dispatch.
- **GMAT `AxisSystem` hierarchy**: Each axis type implements
  `CalculateRotationMatrix(epoch)`. Conversion routes through MJ2000Eq hub.
  Strength: any-to-any conversion. Weakness: hardcoded hub, double rotation
  cost. Our `FrameEngineRegistry` avoids the hub by dispatching directly to
  the correct engine.
- **Nyx**: Delegates entirely to ANISE `Almanac` for frame transformations.
  No Nyx-side frame registry. Clean but not replicable — we own our frame
  logic.
- **Basilisk**: Utility library with explicit DCM functions, no frame graph.
  Simpler but requires manual bookkeeping. Not our target.

Cross-references:
- [../current/environment.md](../current/environment.md) — current environment surface
- [trait-contracts.md](trait-contracts.md) — FrameEngine trait + registry

---

## 1. FrameEngine Trait + Registry

See [trait-contracts.md section 4](trait-contracts.md) for the full trait
definition, registry implementation, and per-engine migration pattern.

Summary: each of the 6 private engine modules in
`native/core/src/environment/frames/engines/` gains a unit struct implementing
`FrameEngine`. The monolithic `transform_frame_data()` match is replaced by
`FrameEngineRegistry::new().transform(...)`.

---

## 2. FrameContext Decomposition

### Current

`FrameContext` is defined in
`native/core/src/environment/frames/types.rs:79` (not in engines/mod.rs):

```rust
pub(crate) struct FrameContext<'a> {
    pub body_ephemeris: &'a FrameBundle,
    pub trajectory_states: Option<&'a [Vec<f64>]>,
    pub sample_times: Option<&'a [f64]>,
    pub trajectory_times: Option<&'a [f64]>,
    pub reference_states: Option<&'a [Vec<f64>]>,
    pub reference_times: Option<&'a [f64]>,
}
```

The engines/ directory has 9 modules: 6 engines (`sun_inertial`,
`body_inertial`, `body_orbital_rotating`, `cr3bp_rotating`,
`body_fixed_rotating`, `local_orbital`) and 3 basis helpers (`lvlh`,
`rtn`, `vnb`) used by `local_orbital`. The `FrameEngineRegistry` only
registers the 6 engine modules; the 3 helpers stay as-is.

### Target

Split `FrameContext` in `native/core/src/environment/frames/types.rs`
into 2 sub-structs reflecting the actual field semantics:

```rust
/// Trajectory state data to be transformed.
pub(crate) struct TrajectoryData<'a> {
    pub trajectory_states: Option<&'a [Vec<f64>]>,
    pub sample_times: Option<&'a [f64]>,
    pub trajectory_times: Option<&'a [f64]>,
}

/// Reference data for the frame origin.
pub(crate) struct ReferenceData<'a> {
    pub reference_states: Option<&'a [Vec<f64>]>,
    pub reference_times: Option<&'a [f64]>,
}

/// Combined context. FrameBundle stays at top level (used by all engines).
pub(crate) struct FrameContext<'a> {
    pub body_ephemeris: &'a FrameBundle,
    pub trajectory: TrajectoryData<'a>,
    pub reference: ReferenceData<'a>,
}
```

The `FrameEngine::transform()` signature keeps taking `&FrameContext<'_>`.

**Breaking change to all 6 engine impls**: Field access paths change.

| Old path | New path |
|----------|----------|
| `frame_ctx.trajectory_states` | `frame_ctx.trajectory.trajectory_states` |
| `frame_ctx.sample_times` | `frame_ctx.trajectory.sample_times` |
| `frame_ctx.trajectory_times` | `frame_ctx.trajectory.trajectory_times` |
| `frame_ctx.reference_states` | `frame_ctx.reference.reference_states` |
| `frame_ctx.reference_times` | `frame_ctx.reference.reference_times` |
| `frame_ctx.body_ephemeris` | `frame_ctx.body_ephemeris` (unchanged) |

Mechanical find-and-replace per engine file. No logic changes.

### Migration

1. Define `TrajectoryData` and `ReferenceData` in `types.rs`.
2. Refactor `FrameContext` to compose them.
3. Update construction sites (3 production files):
   - `native/core/src/environment/frames/request.rs` (single-frame transform, line 119)
   - `native/core/src/environment/frames/batch.rs` (batch frame transform, lines 150, 176)
   - `native/core/src/environment/frames/vectors.rs` (vector transform, line 290)
   Test files (`engines/lvlh.rs`, `engines/rtn.rs`, `engines/service.rs`)
   also construct `FrameContext` but only in `#[cfg(test)]` blocks —
   test-only sites do not need migration.
4. Update field access in all 6 engine files per the table above:
   `sun_inertial.rs`, `body_inertial.rs`, `cr3bp_rotating.rs`,
   `body_orbital_rotating.rs`, `body_fixed_rotating.rs`, `local_orbital.rs`.
5. The 3 helper modules (`lvlh.rs`, `rtn.rs`, `vnb.rs`) do not access
   `FrameContext` directly — no changes needed.

### Acceptance

- `TrajectoryData` and `ReferenceData` are each independently
  constructible (no circular dependency).
- A test constructs a `FrameContext` with a minimal `ReferenceData`
  (all `None` fields) and passes it to an inertial engine.
- All frame transformation tests pass.

---

## 3. Interpolation Extraction

### Current

Bracket precomputation (`precompute_brackets`) and linear interpolation
(`lerp_*`) logic is duplicated across `body_fixed_rotating.rs` and
`local_orbital.rs`.

### Target

Extract into a shared helper in
`native/core/src/environment/frames/engines/interpolation.rs`:

```rust
pub(super) struct BracketIndex {
    pub lo: usize,
    pub hi: usize,
    pub frac: f64,
}

pub(super) fn precompute_brackets(
    query_times: &[f64],
    knot_times: &[f64],
) -> Vec<BracketIndex>;

pub(super) fn lerp_state(
    bracket: &BracketIndex,
    states_flat: &[f64],
    dim: usize,
    out: &mut [f64],
);

pub(super) fn lerp_rotation(
    bracket: &BracketIndex,
    rotations: &[[[f64; 3]; 3]],
    out: &mut [[f64; 3]; 3],
);
```

### Migration

1. Create `native/core/src/environment/frames/engines/interpolation.rs`.
2. Move shared bracket/lerp logic from `body_fixed_rotating.rs` and
   `local_orbital.rs` into the shared module.
3. Both engine modules import from `super::interpolation`.

### Acceptance

- `body_fixed_rotating.rs` and `local_orbital.rs` contain zero
  bracket-precomputation or lerp logic.
- `interpolation.rs` has unit tests for bracket edge cases (exact knot,
  between knots, boundary).
- All frame transformation tests pass.
