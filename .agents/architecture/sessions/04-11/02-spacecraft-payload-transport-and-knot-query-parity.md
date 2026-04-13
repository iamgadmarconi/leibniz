# Session 02 - Spacecraft Payload Transport And Knot-Query Parity

## Goal

Carry payload/instrument ownership through native transport and finish the
missing binding parity for typed trajectory knot queries. This session
implements
[definitions.md Definition 6](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-11/definitions.md)
for spacecraft transport and addresses
[migration.md G6](C:/Users/Gad/Documents/Code/Personal/leibniz/.agents/architecture/sessions/04-11/migration.md).

## Preconditions

- Sessions 00 are complete.

## Current-Branch State

- Native `Spacecraft` already owns payload specs, but Python keeps instruments
  separately and does not transport them into core.
- Core `Trajectory` supports `typed_state_at_index()`, but the Python binding
  surface still appears incomplete there.

## Scope

### 1. Transport payload/instrument specs end to end

- Extend Python and PyO3 spacecraft transport so payload/instrument ownership is
  no longer Python-only.
- Keep native `Spacecraft` as the canonical owner once data crosses the
  transport boundary.

### 2. Surface typed knot-query parity

- Expose the full canonical typed trajectory knot-query surface consistently at
  the binding layer.
- Do not preserve “core has it but Python cannot ask for it” as accepted
  steady state.

### 3. Add regression coverage

- Add tests proving payload/instrument specs survive Python -> binding -> core
  transport.
- Add tests proving typed knot-query parity at the Python boundary.

## Constraints

- Do not redesign `FrameSpec` beyond what is needed for payload transport or
  knot-query parity.
- Do not bundle propagation facade policy cleanup into this session.

## Acceptance Criteria

- `cargo test -p native-core` passes.
- `cargo test -p native-python` passes.
- Native-python tests prove payload/instrument data survives transport into
  native `Spacecraft`.
- Native-python tests prove typed knot-query parity with core
  `typed_state_at_index()`.

## Out Of Scope

- Non-payload spacecraft identity redesign.
- General wrapper/schema cleanup outside the knot-query gap.
