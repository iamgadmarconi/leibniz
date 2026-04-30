# Session 03 - Transport Helper and Naming Cleanup

## Goal

Delete the remaining transport-adjacent helper bypasses and naming drift after
the major service-boundary migrations land, so bindings stay transport-only and
core naming follows the frozen architecture rules. This session addresses
[migration.md G9](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/migration.md)
and the naming/layering rules in
[rules.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/rules.md).

## Preconditions

- Sessions 00:
  - [00-context-required-propagation-boundary.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/00-context-required-propagation-boundary.md)
  are complete.
- Sessions 01:
  - [01-transfer-prepared-service-boundary.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/01-transfer-prepared-service-boundary.md)
  - [01-cr3bp-service-entry-orchestration.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/01-cr3bp-service-entry-orchestration.md)
  are complete.
- Sessions 02:
  - [02-result-envelope-history-wrapper-deletion.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/02-result-envelope-history-wrapper-deletion.md)
  are complete.

## Current-Branch State

- `native/python/src/bindings/accel_reframe.rs` still parses frames, builds
frame bundles, and calls deep helper APIs directly instead of entering a
canonical application boundary.
- `native/core/src/dynamics/service.rs` still exposes `DynamicsBuilder`, which
violates the reserved `*Builder` naming rule.
- Residual transport-oriented naming and ownership drift can still mislead
later session authors toward adapter-layer orchestration.

## Scope

### 1. Route acceleration reframe work through a canonical native boundary

- Introduce or finish a native application boundary for acceleration-diagnostic
reframing, then update `native/python/src/bindings/accel_reframe.rs` to call
that boundary instead of parsing frames and building frame bundles directly.
- Keep bindings responsible only for input extraction, error translation, and
result transport.
- Do not preserve binding-owned frame helper orchestration as accepted
long-term architecture.

### 2. Remove `DynamicsBuilder` naming drift

- Rename or internalize `DynamicsBuilder` in
`native/core/src/dynamics/service.rs` so public naming follows the frozen
`*Builder` rule.
- Update call sites, tests, and any architecture-adjacent docs or comments that
still present it as a canonical builder.
- Avoid adding pass-through aliases that keep the old name alive as de facto
architecture.

### 3. Clean up remaining transport-specific ownership language

- Remove residual core/user-facing error or API text that implies bindings own
application logic.
- Keep module names and result names transport-neutral at native application
boundaries.
- Use this session only for the residual drift left after the earlier boundary
migrations, not as a grab bag for unrelated cleanup.

### 4. Add regression coverage for the residual cleanup

- Add native-python tests proving the acceleration reframe binding uses a
canonical native boundary rather than deep helper calls.
- Add tests or compile-time checks proving the `DynamicsBuilder` name no longer
survives on canonical code paths.
- Add regression coverage for any user-facing error text changed by the cleanup.

## Constraints

- Do not reopen transfer or CR3BP boundary design.
- Do not invent a new adapter-layer service namespace to replace the deleted
helper bypasses.
- Do not bundle unrelated core cleanup into this residual session.

## Acceptance criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `git grep -n "DynamicsBuilder" -- native/core/src native/python/src`
returns no matches.
- `git grep -n "Frame::parse\\|build_frame_bundle\\|batch_reframe_accel_diagnostics\\|reframe_accel_constant" -- native/python/src/bindings/accel_reframe.rs`
returns no matches.
- Native-python tests prove acceleration reframe calls a canonical native
boundary from the binding layer.
- No user-facing core error text still frames Python bindings as an owning
service layer.

## Out of scope

- New visualization or analysis features.
- Revisiting result-envelope deletion decisions.
- Any additional architectural redesign beyond the residual drift called out in
[migration.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/migration.md).

