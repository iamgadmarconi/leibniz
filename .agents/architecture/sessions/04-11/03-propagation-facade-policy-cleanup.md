# Session 03 - Propagation Facade Policy Cleanup

## Goal

Remove the last meaningful execution/error/diagnostic policy still owned by the
Python propagation facade and keep batch semantics fully aligned with native
core. This session implements the adapter-policy part of
[definitions.md Definition 6](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-11/definitions.md)
and addresses
[migration.md G7](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-11/migration.md)
plus the propagation-specific findings from the component audit.

## Preconditions

- Sessions 00 are complete.
- [02-trajectory-schema-and-compatibility-cleanup.md](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-11/02-trajectory-schema-and-compatibility-cleanup.md)
  is complete if facade/result names change.

## Current-Branch State

- Python still reclassifies failed batch-of-one propagation as
  `ValidationError`.
- Python still clamps diagnostics-related integration policy before requests
  reach core.
- Python does not surface the full canonical batch contract (for example
  `max_threads`) even though the native boundary already does.

## Scope

### 1. Move execution and error policy into core

- Stop blanket `ValidationError` reclassification for batch-of-one failure.
- Preserve native prepare-vs-run error semantics at the public facade.

### 2. Remove facade-owned runtime policy

- Move diagnostics-related execution policy such as integrator-step clamping
  into native core if it is truly canonical.
- Do not keep Python convenience policy as hidden runtime behavior.

### 3. Surface the full canonical batch contract

- Expose `max_threads` and other already-canonical batch semantics consistently
  at the Python boundary.
- Keep Python as a thin facade over the native batch model, not a narrower
  second batch contract.

### 4. Add regression coverage

- Add tests proving single-item propagation preserves native error semantics.
- Add tests proving diagnostics behavior is core-owned.
- Add tests for Python exposure of the canonical batch contract.

## Constraints

- Do not redesign the native batch grouping algorithm here.
- Do not bundle transfer or CR3BP cleanup into this session.

## Acceptance Criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- Native-python tests prove single-item failure is not blanket-reclassified as
  `ValidationError`.
- Native-python tests prove diagnostics-related execution policy is not owned by
  `python/leibniz/api/propagator.py`.
- Python exposes the canonical `max_threads` batch control.

## Out Of Scope

- Spacecraft payload transport.
- Transfer result redesign.
