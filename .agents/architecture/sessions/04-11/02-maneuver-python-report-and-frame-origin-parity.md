# Session 02 - Maneuver Python Report And Frame-Origin Parity

## Goal

Remove the remaining Python-side maneuver semantic losses: missing
`CentralBody` frame-origin transport, lossy finite-command reporting, and fake
vector semantics in step-level reports. This session implements
[definitions.md Definition 6](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-11/definitions.md)
for maneuver/report parity and addresses
[migration.md G7](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-11/migration.md).

## Preconditions

- [01-finite-thrust-single-preparation-path.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-11/01-finite-thrust-single-preparation-path.md)
  is complete if it changes the native maneuver/report surface.

## Current-Branch State

- Python cannot express `FrameOriginRef::CentralBody`.
- Python planning reports still derive `burns` from impulsive-only views.
- Python step reporting still invents vector semantics from scalar `delta_v`.

## Scope

### 1. Add full frame-origin parity

- Expose the missing canonical frame-origin variant in Python/PyO3 maneuver
  transport.
- Keep the transport shape aligned with native frame/reference value objects.

### 2. Make planning reports faithful to canonical native plans

- Stop dropping finite commands from Python planning report views.
- Preserve native plan/report semantics rather than rebuilding a smaller
  impulsive-only summary as the main report surface.

### 3. Remove invented report semantics

- Stop synthesizing fake `dvx/dvy/dvz` shapes where native core exposes scalar
  values only.
- Keep any vector view explicitly derived and secondary if it must survive.

### 4. Add regression coverage

- Add tests for `CentralBody` frame-origin round-tripping through Python/PyO3.
- Add tests for finite-command report parity.
- Add tests proving step-level report values are no longer fabricated.

## Constraints

- Do not redesign the canonical native maneuver model here.
- Do not preserve Python-only report shaping as an accepted secondary contract.

## Acceptance Criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- Native-python tests prove `CentralBody` frame origin is representable.
- Native-python tests prove finite commands are visible in planning report
  views.
- No Python report path fabricates vector semantics from scalar native values.

## Out Of Scope

- Custom-dynamics maneuver helper removal beyond what parity requires.
