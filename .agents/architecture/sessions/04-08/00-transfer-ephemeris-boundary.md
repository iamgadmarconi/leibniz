# Session 00 - Transfer Ephemeris Boundary

## Goal

Make body ephemeris metadata explicit and single-sourced at the Python/Rust
boundary for MGA and transfer tooling. `soi_radius_km` becomes required domain
data for real body ephemeris tables, the Python importer/exporter becomes
schema-symmetric, and `custom_target` stops being represented as a fake
`BodyEphemerisTable`.

This session closes the current transfer-boundary drift where a core domain
type changed shape but the Python boundary continued constructing and exporting
the old schema.

## Preconditions

- [definitions.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-10/definitions.md)
  is authoritative for 04-10 session authoring.
- `cargo test -p native-core` passes on the current branch.
- `cargo test -p native-python` passes on the current branch.

## Current-Branch State

- Core `BodyEphemerisTable` now requires `soi_radius_km` in
  [native/core/src/transfers/mga/ephemeris.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/transfers/mga/ephemeris.rs).
- Core SOI logic now consumes that field in
  [native/core/src/objectives/coast.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/objectives/coast.rs).
- The Python transfer parser still constructs the old shape in
  [native/python/src/bindings/transfers.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/bindings/transfers.rs).
- The Python body exporter still emits the old dict schema in
  [native/python/src/bindings/bodies.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/bindings/bodies.rs).
- `custom_target` is still fabricated as a fake `BodyEphemerisTable` in
  [native/python/src/bindings/transfers.rs](C:/Users/Gad/Documents/Code/Personal/leibniz/native/python/src/bindings/transfers.rs),
  even though core already has
  [MgaCustomTargetSpec](C:/Users/Gad/Documents/Code/Personal/leibniz/native/core/src/transfers/mga/problem.rs).

## Scope

### 1. Require `soi_radius_km` symmetrically at the Python boundary

- Update the transfer-side parser so real body ephemeris tables require
  `soi_radius_km` alongside:
  - `body_id`
  - `mu`
  - `radius_km`
  - `min_flyby_altitude_km`
  - optional tabulated `times` / `positions` / `velocities`
- Update the body-registry exporter so it emits `soi_radius_km` for every
  exported body ephemeris table.
- Treat missing `soi_radius_km` for real bodies as a schema error, not as a
  compatibility default.

### 2. Centralize `BodyEphemerisTable` boundary conversion

- Introduce one conversion helper for Python dict/object -> `BodyEphemerisTable`
  and one helper for `BodyEphemerisTable` -> Python dict/object.
- Remove hand-written `BodyEphemerisTable { ... }` construction from multiple
  binding call sites.
- Keep the domain type from acting as an ad hoc DTO shape scattered across
  bindings.

### 3. Stop using fake body tables for `custom_target`

- Replace the binding-side `custom_target` fabrication path with conversion into
  the dedicated core type `MgaCustomTargetSpec`.
- Keep `custom_target` schema distinct from real body ephemeris-table schema.
- Route any exact-state provider logic through explicit custom-target handling
  rather than by pretending the custom target is a real body table.

### 4. Add boundary regression tests

- Add tests covering:
  - transfer-side parsing fails when `soi_radius_km` is missing from a real body
    table
  - body-registry ephemeris export includes `soi_radius_km`
  - `BodyEphemerisTable` boundary conversion is centralized and consistent
  - `custom_target` converts to `MgaCustomTargetSpec` without fabricating a fake
    body table

## Constraints

- Do not default `soi_radius_km` to `0.0` for real bodies.
- Do not keep `custom_target` represented as `BodyEphemerisTable` under a new
  helper name.
- Do not broaden this into a general transfers refactor outside the ephemeris
  metadata and custom-target boundary.
- Preserve existing public Python transfer ergonomics unless a schema field must
  be added for correctness.

## Acceptance criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- `pytest python/tests/` passes.
- `git grep -n "soi_radius_km" -- native/python/src/bindings/transfers.rs`
  returns parser support for required real-body ephemeris metadata.
- `git grep -n "soi_radius_km" -- native/python/src/bindings/bodies.rs`
  returns export support for body ephemeris tables.
- `git grep -n "BodyEphemerisTable \\{" -- native/python/src/bindings/transfers.rs`
  returns no hand-written boundary construction for real body-table parsing.
- `parse_custom_target` no longer returns or fabricates `BodyEphemerisTable`.
- The canonical Python/Rust boundary for transfer ephemeris metadata is
  schema-symmetric.

## Out of scope

- Planner prepared context work.
- Canonical maneuver lowering.
- General MGA algorithm changes unrelated to ephemeris/custom-target boundary
  modeling.
