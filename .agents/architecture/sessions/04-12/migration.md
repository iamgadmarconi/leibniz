# 04-12 Architecture Migration Findings

This document converts the latest component-audit round into the final
green-closure pack for the target architecture.

It is not a redesign brief. The target architecture already exists in the
branch. 04-12 is the pack that removes the remaining gaps, side seams, and
adapter-owned semantics so every component can become `green`.

## Scope

- Derived from the current branch plus the latest component audits.
- `04-12/` and
  [definitions.md](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/definitions.md)
  are authoritative for implementation.
- 04-12 is deletion-biased and green-only:
  if a legacy path, helper seam, wrapper-owned schema, or alternate runtime
  path is in scope, it must be migrated and deleted in the same session.

## Executive Summary

- All 11 components are still `yellow`.
- The canonical native architecture is present, but at least one of these is
  still true in every yellow component:
  open value-object/request boundaries, incomplete resolved-runtime ownership,
  alternate execution/preparation paths, layout-blind/raw consumers, or
  adapter-owned semantics.
- 04-12 therefore focuses on final convergence, not expansion.
- The pack goal is simple:
  one canonical native contract, one canonical runtime-preparation path, one
  canonical history/plan/result story, and thin adapters only.

## Confirmed Alignment

The following points are already strong enough that 04-12 should preserve them
rather than redesign them:

- native core already owns `Context`, `ResolvedEnvironment`,
  `PreparedPropagation`, `Trajectory`, `ManeuverPlan`, and the scenario-backed
  propagation centerline
- native core already owns first-class Hamiltonian, CR3BP, and transfer
  service/domain packages
- typed state and typed trajectory materialization already exist for supported
  fixed layouts
- `TransferService` already exists and does more orchestration than the stale
  component prose implies

## Green-Blocking Themes

### G1. Closed Native Contract Gap

Canonical native contracts are still too porous.

`ScenarioSpec`, `Spacecraft`, `SpacecraftState`, `PropagationRequest`,
canonical transfer requests, and `Trajectory` are not yet uniformly closed over
validated construction, truthful metadata, and typed transport.

### G2. Single Runtime-World Boundary Gap

`Context + ResolvedEnvironment` is not yet the only source of runtime world
facts.

Planning, access, coverage, transfers, and some family-specific paths still
re-resolve, partially resolve, or bypass the canonical runtime-world boundary.

### G3. Alternate Execution Path Gap

Dynamics and propagation still keep side seams alive.

`prepare_custom_model`, unresolved-environment execution, helper-only STM
flows, family-specific propagation helpers, and partial maneuver runtime seams
still prevent full single-pipeline ownership.

### G4. Canonical History And Plan Fidelity Gap

`Trajectory` and `ManeuverPlan` are canonical in core, but downstream
consumers still flatten rows, read raw prefixes, or reduce command-centric
results back to compatibility-era burn/result views.

### G5. Service-Boundary Convergence Gap

Transfers and CR3BP are still not fully on pure native service boundaries over
canonical shared inputs and typed outputs.

### G6. Adapter Neutrality Gap

Python and PyO3 still infer semantics, reshape canonical schema, clamp policy,
or assemble runtime inputs instead of acting as transport/presentation layers
over native ownership.

### G7. Documentation Reconciliation Gap

Several component docs still describe deleted or already-migrated seams as if
they were live current architecture.

### G8. Repo-Level Closure Set Gap

The pack still lacks an explicit rule that every architecture-owned auxiliary
module, facade, binding wrapper, and regression surface outside the 11
component filenames must roll up to one component owner.

Without that attribution, repo-visible seams can survive in files such as
public Python facades, binding result wrappers, or helper modules even while
the named component appears closed.

## Pack Order

Sessions with the same numeric prefix may run in parallel only when their
preconditions permit it.

### Stage 00: Close the foundational native contracts

- `00-scenario-declarative-boundary-and-typed-transport-closure.md`
- `00-spacecraft-and-shared-state-contract-closure.md`

### Stage 01: Make the runtime world and family model strict

- `01-environment-unified-runtime-world-and-no-unresolved-seams.md`
- `01-dynamics-family-unification-and-alternate-seam-deletion.md`

### Stage 02: Close the remaining shared infrastructure contracts

- `02-context-mandatory-runtime-entry-and-no-context-surface-deletion.md`
- `02-trajectory-layout-contract-and-consumer-closure.md`

### Stage 03: Collapse propagation fully onto the canonical path

- `03-propagation-single-pipeline-and-response-closure.md`

### Stage 04: Finish family-specific and command-specific closure

- `04-hamiltonian-explicit-state-contract-and-helper-seam-deletion.md`
- `04-planning-objectives-resolved-runtime-and-command-fidelity-closure.md`

### Stage 05: Finish maneuver closure on top of the finalized planning/runtime stack

- `05-maneuver-command-centric-runtime-and-report-closure.md`

### Stage 06: Finish transfer service-boundary closure

- `06-transfers-canonical-service-boundary-closure.md`

### Stage 07: Finish CR3BP on top of the finalized propagation/transfer stack

- `07-cr3bp-dynamic-system-and-heteroclinic-boundary-closure.md`

### Stage 08: Reconcile component docs and verify repo-level closure evidence

- `08-component-doc-reconciliation.md`

## Session Mapping By Component

- `scenario` -> `00-scenario-declarative-boundary-and-typed-transport-closure.md`
- `spacecraft` -> `00-spacecraft-and-shared-state-contract-closure.md`
- `environment` -> `01-environment-unified-runtime-world-and-no-unresolved-seams.md`
- `dynamics` -> `01-dynamics-family-unification-and-alternate-seam-deletion.md`
- `context` -> `02-context-mandatory-runtime-entry-and-no-context-surface-deletion.md`
- `trajectory` -> `02-trajectory-layout-contract-and-consumer-closure.md`
- `propagation` -> `03-propagation-single-pipeline-and-response-closure.md`
- `hamiltonian` -> `04-hamiltonian-explicit-state-contract-and-helper-seam-deletion.md`
- `planning/objectives` -> `04-planning-objectives-resolved-runtime-and-command-fidelity-closure.md`
- `maneuver` -> `05-maneuver-command-centric-runtime-and-report-closure.md`
- `transfers` -> `06-transfers-canonical-service-boundary-closure.md`
- `cr3bp` -> `07-cr3bp-dynamic-system-and-heteroclinic-boundary-closure.md`
- `component docs` -> `08-component-doc-reconciliation.md`

Auxiliary public modules, bindings, wrappers, and tests must roll up to one of
the component owners above. Session 08 verifies the final matrix, but the
owning code-bearing sessions must already treat those files as part of their
closure surface when they carry live architecture semantics.

## Net

04-12 is complete only when there is:

- no public legacy path
- no alternate runtime pipeline
- no unresolved or synthetic runtime-world seam
- no wrapper-owned canonical schema
- no adapter-owned runtime policy
- no remaining `yellow` component
- no architecture-owned auxiliary surface left outside the closure matrix
- no stale component-doc prose describing deleted seams as live architecture
