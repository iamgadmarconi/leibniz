# Trajectory Architecture — Target State

Prescriptive design rules and ownership boundaries for the trajectory/result
contract.

Cross-doc refs:
- [../current/trajectory.md](../current/trajectory.md) — current surface
- [../current/propagation.md](../current/propagation.md) — PropagationResponse ownership
- [cleanup.md](cleanup.md) — anemic model enrichment

## Ownership

- This document owns `Trajectory` and `TrajectoryMetadata`.
- [propagation.md](propagation.md) owns `PropagationResponse` and
  `BatchPropagationResponse`.

## Design Boundaries

- Propagation results own the envelope.
- `Trajectory` owns the history.
- `SpacecraftState` owns typed point queries.
- Translational projections are secondary conveniences, not the canonical
  state model.

## New Targets

### TrajectoryMetadata Enrichment

`TrajectoryMetadata` is currently a data bag. The `StateLayout` match that
repeats 4 times across `dimensionalize()` (line 427), `transform_frame()`
(line 512), `transform_to_local_orbital()` (line 605), and
`decode_spacecraft_state()` (line 933) must be extracted into metadata
methods:

```rust
impl TrajectoryMetadata {
    /// Whether this layout is the variational 42-state.
    pub fn is_variational(&self) -> bool {
        matches!(self.state_layout, StateLayout::Variational42)
    }

    /// Whether this layout supports frame conversion.
    /// Only Translational6 and TranslationalMass7 support frame transforms.
    pub fn supports_frame_conversion(&self) -> bool {
        matches!(
            self.state_layout,
            StateLayout::Translational6 | StateLayout::TranslationalMass7
        )
    }

    /// Total expected dimension of the state vector for this layout.
    /// Returns `None` for `Arbitrary` (no defined dimension).
    ///
    /// This returns the **full** state vector size, not the translational
    /// subset. For Variational42 that is 42 (6 base + 36 STM), not 6.
    /// Callers needing only the translational prefix should use
    /// `supports_frame_conversion()` to gate frame operations.
    pub fn state_vector_dim(&self) -> Option<usize> {
        match self.state_layout {
            StateLayout::Translational6 | StateLayout::Hamiltonian6 => Some(6),
            StateLayout::TranslationalMass7 => Some(7),
            StateLayout::Variational42 => Some(42),
            StateLayout::Arbitrary => None,
        }
    }
}
```

The 3 conversion methods (`dimensionalize`, `transform_frame`,
`transform_to_local_orbital`) share the same pattern: check
`supports_frame_conversion()`, then extract 6-element position/velocity
states. The 4th match in `decode_spacecraft_state()` uses per-variant
decoding logic and `state_vector_dim()` for dimension validation.

```rust
// Blocks 1-3 (conversion methods):
if !self.metadata.supports_frame_conversion() {
    return Err(...);
}

// Block 4 (state decoding):
let expected = self.metadata.state_vector_dim()
    .ok_or_else(|| ...)?;
```

### StateLayout Adapter Trait

Do NOT create a `StateLayoutAdapter` trait. Current production
call-site count (2 sites outside Trajectory) is below the extraction
threshold of 3. The `TrajectoryMetadata` enrichment above is sufficient.

The 2 production external sites are:
- `transfers/manifold/types.rs` — validates `!= Translational6`
- `transfers/request.rs` — rejects `== Arbitrary`

Test assertions that read `metadata().state_layout` for verification
do NOT count toward the extraction threshold — they verify the field
value, not dispatch on it. If future work adds a 3rd+ production
dispatch site, revisit then — not now.

## Industry Precedent

- **Orekit `OrbitType` enum**: Enum with abstract methods dispatching
  `convertType(Orbit)`. Each variant (`CARTESIAN`, `KEPLERIAN`,
  `EQUINOCTIAL`) handles its own conversion. This avoids scattered match
  blocks. Our `TrajectoryMetadata` methods follow the same pattern —
  push layout-specific logic onto the type, not the callers.
- **Nyx `State` trait**: `to_vector()`, `set()`, `epoch()`, `orbit()`.
  Both `Orbit` and `Spacecraft` implement it, providing typed point queries
  without external match blocks.

### Acceptance

- `TrajectoryMetadata` has the 3 methods listed above (`is_variational`,
  `supports_frame_conversion`, `state_vector_dim`).
- All 4 `match self.metadata.state_layout` blocks in `Trajectory` use
  metadata methods instead of inline matching.
- All trajectory tests pass.
