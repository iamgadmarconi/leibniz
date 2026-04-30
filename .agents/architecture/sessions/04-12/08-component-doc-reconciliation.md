# Session 08 - Component Doc Reconciliation

## Goal

Reconcile the component docs under `.agents/architecture/components/` to the
final 04-12 code so the written architecture matches the code exactly after all
closure work lands, and produce repo-level closure evidence showing how every
architecture-owned module rolls up to the final green pack.

This session implements
[definitions.md Definition 13](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/definitions.md)
and closes [migration.md G7](C:/Users/Gad/documents/code/personal/leibniz/.agents/architecture/sessions/04-12/migration.md).

## Preconditions

- All code-bearing 04-12 sessions are complete.
- The final code state is the source of truth for architecture docs.
- The code-bearing sessions have already identified any auxiliary modules,
  facades, wrappers, and tests they treat as part of their component closure
  surface; Session 08 verifies completeness rather than discovering ownership
  for the first time.

## Current-Branch State

- Several component docs still describe deleted or already-migrated seams as
  live current architecture.
- Some current-state sections lag the actual branch by a full migration wave.
- Cross-file contract prose still preserves compatibility-era terminology in a
  few places.
- The pack still lacks one explicit artifact that maps auxiliary source modules
  outside the 11 component filenames onto component ownership and closure
  evidence.

## Scope

### 1. Reconcile current-state prose to final code

- Update every component doc so its current architecture section reflects the
  post-04-12 code truthfully.
- Remove prose that still describes deleted seams, legacy paths, or wrapper-
  owned canonical contracts as live architecture.
- Known stale passages that must be rewritten or deleted (non-exhaustive;
  every section touching a deleted seam must be reconciled, not only the ones
  below):
  - `environment.md` §A.2 / §B.4 / §D.2 / §E Non-Goals: drop claims that
    `ResolvedEnvironment::unresolved()` survives, that `body_order` is a
    best-effort subset without completeness, and that access, coverage, and
    transfers stay `Context`-driven without consuming resolved runtime world
    data. Replace §D.2 "Non-Consumers" with the post-04-12 reality where
    planning, access, coverage, and transfers all consume
    `ResolvedEnvironment` or a private projection derived directly from it.
  - `context.md` §A.3 / §A.6 / §B.1 / §B.2 / §C.2 / §D: delete the dual-path
    framing that preserves no-context transfer/access/coverage workflows;
    remove references to `PropagationService::prepare_custom_model(...)` and
    `PropagationService::prepare_from_resolved(...)` as surviving internal
    seams; remove the "some transfer workflows still prepare directly from
    `Context`" framing.
  - `dynamics.md` §A.1 / §A.2 / §A.3 / §B.1 / §B.2 / §B.3 / §B.5: remove
    references to `Cr3bpVariational` STM helpers as a parallel path,
    `HamiltonianModel` as a direct `DynamicsModel` implementation,
    `ModelSpec::Custom` as an internal seam, and `DynamicsContext::arbitrary()`
    as a first-class-family escape hatch; remove the "typed maneuver-aware
    state contracts are still not first-class" and "arbitrary-to-concrete
    relabeling is not currently landed" migration framing.
  - `trajectory.md` §A.1 / §A.2 / §A.3 / §A.4 / §B.2 / §B.4 / §D.3: remove
    the raw-vector `interpolate_at(...)` compatibility framing; remove the
    "wrapper entrypoints still pretend they are alternate canonical history
    models" drift framing; describe the fully-enforced `Trajectory::new(...)`
    invariants as current behavior.
  - `propagation.md` §A.2 / §A.4 / §A.5 / §A.6 / §B.6 / §B.7 / §B.8 / §C.3 /
    §D.2: delete references to `PreparedPropagation::from_custom_model(...)`,
    `PreparedPropagation::from_resolved(...)`, `prepare_custom_model(...)`,
    and `core_request_from_transport(...)` as parts of the service surface or
    binding transport; delete the "`resolved_maneuver_epochs` sits beside the
    canonical maneuver report" framing; delete the anonymous tuple transport
    framing; converge the Python facade error-handling discussion on
    thin-facade semantics only.
  - `hamiltonian.md` §A.2 / §A.3 / §B.2 / §B.4 / §B.5: remove
    `prepare_custom_model(...)` internal-seam references; rewrite the
    "Hamiltonian history must be `Arbitrary` until native core defines an
    explicit state family" passage to describe the landed dedicated
    Hamiltonian state family.
  - `spacecraft.md` §A.3 / §A.5 / §A.6 / §B.2 / §D.3: drop references to
    `Trajectory.interpolate_at(...)` as live point-query API; reframe
    `StateLayout::Arbitrary` as an internal-only escape hatch rather than a
    public first-class tail layout; update the state-layout coverage list to
    include the dedicated Hamiltonian layout landed in 04-12.
  - `maneuver.md` Propagation Integration / Scenario-Backed And Custom-Model
    Paths / Migration Notes: delete `resolved_maneuver_epochs` from the
    described response shape; remove the custom-model asymmetry framing that
    accepts only epoch-triggered impulsive commands with integration-origin
    frame semantics; describe unsupported family+plan combinations as
    request-boundary rejections rather than narrower alternate runtimes.
  - `transfers.md` §A.1 / §A.2 / §A.3 / §B.1 / §B.2 / §C.1: remove the
    "Python façade still resolves the central body in Python" framing; remove
    the "central-body inference and result caching for convenience transfer
    helpers" Python responsibility; remove the dual explicit/symbolic façade
    framing and the LambertTransferResult / LambertPorkchopResult
    cached-derived-view language; fold every service-backed helper entry
    point into the single canonical `TransferService::prepare_with_context` /
    `run` boundary.
  - `scenario.md` §A.3 / §A.4 / §A.6 / §D.3 / §D.5: remove `Py<PyAny>` and
    `nbody_epoch` compatibility framing; remove the "Python `Scenario` still
    injects runtime-bearing defaults" drift framing; describe declarative
    perturbation transport as landed.
  - `cr3bp.md` §A.3 / §B.4: remove
    `PropagationService::prepare_custom_model(...)` as an internal CR3BP
    manifold propagation seam; describe dynamic CR3BP systems as first-class
    end to end through scenario resolution and service transport; describe
    collapsed source/target manifold configs as no longer present on the
    public boundary.

### 2. Reconcile target-state and cross-file contract prose

- Ensure each component doc’s target architecture and cross-file contract match
  the final ownership boundaries landed in 04-12.
- Align terminology across components so the same canonical boundary names are
  used consistently.
- Converge Hamiltonian coordinate naming on the canonical `q1,q2,q3,p1,p2,p3`
  ordering across every component doc, session brief, native source file,
  binding DTO, and Python facade. Any doc or acceptance grep that still
  references `q0,q1,q2,p0,p1,p2` (for example `hamiltonian.md` §B.4) must be
  rewritten to match the `q1..q3,p1..p3` ordering implemented in
  `00-spacecraft-and-shared-state-contract-closure.md` and
  `04-hamiltonian-explicit-state-contract-and-helper-seam-deletion.md`.

### 3. Delete stale historical architecture references

- Remove stale references to deleted seams such as no-context service
  boundaries, `prepare_custom_model`, `ResolvedEnvironment::unresolved()`,
  `nbody_epoch`, `resolved_maneuver_epochs`, public `interpolate_at(...)`, raw
  sample-bag result contracts, and other compatibility-era architecture that no
  longer exists after 04-12.
- Explicitly declare the `StateLayout::Arbitrary` disposition across every
  component doc that currently describes it as a public first-class layout
  (`spacecraft.md`, `trajectory.md`, `dynamics.md`, `hamiltonian.md`). After
  04-12, `Arbitrary` is either deleted entirely or restricted to an
  internal-only escape hatch for test fixtures and non-first-class
  experimentation. Component docs must not describe `Arbitrary` as a
  supported public state-layout contract, and no canonical consumer may rely
  on it as part of the public state-layout taxonomy.

### 4. Add regression review coverage

- Perform a doc/code consistency pass across all component docs against the
  final code state.
- Perform a repo-level deleted-seam sweep across `native/core/src`,
  `native/python/src`, `python/leibniz/api`, and
  `.agents/architecture/components/` so auxiliary modules cannot escape the
  final audit just because they sit outside the component doc filenames.
- Explicitly account for architecture-facing auxiliary modules and facades such
  as `python/leibniz/api/coverage.py`, `python/leibniz/api/frames.py`,
  `python/leibniz/api/cr3bp.py`, `python/leibniz/api/simulation.py`,
  `python/leibniz/api/results.py`, `python/leibniz/api/constellation.py`,
  `native/python/src/types/result.rs`,
  `native/python/src/bindings/vectors.rs`, and
  `native/python/src/bindings/groundtrack.rs`, or record why a file is an
  explicit numeric utility outside the service-backed closure set.
- Ensure no component doc remains stale enough to mis-specify the final
  architecture to the next session pack.

### 5. Run the final 04-12 green audit gate

- Re-run the full component audit against the final code and the reconciled
  component docs after every code-bearing 04-12 session is complete.
- Write the final audit results to
  `.agents/architecture/sessions/04-12/final-audit.md` so the pack has one
  explicit end-state artifact.
- Include an explicit module-to-component closure matrix or equivalent appendix
  in `final-audit.md` that maps architecture-owned auxiliary modules and
  facades to one of the 11 components plus the session(s) that closed them.
- Record any explicit numeric utility that remains outside the service-backed
  closure set and justify that exemption in the same matrix, rather than
  leaving the file unowned.
- Record an explicit verdict for every component:
  `context`, `cr3bp`, `dynamics`, `environment`, `hamiltonian`, `maneuver`,
  `propagation`, `scenario`, `spacecraft`, `trajectory`, and `transfers`.
- Do not declare 04-12 complete while any component remains `yellow`, any
  closure finding remains open, any auxiliary module lacks component ownership
  in the final audit, or any deleted seam still appears in supported public
  architecture.

## Constraints

- Do not reopen architecture design decisions already frozen by 04-12 code.
- Do not preserve stale prose for historical context inside the live component
  docs.
- Do not leave “current architecture” sections describing deleted seams as if
  they still exist.

## Acceptance Criteria

- Every file under `.agents/architecture/components/` is updated as needed to
  match the final code.
- `git grep -n "prepare_custom_model\\|ResolvedEnvironment::unresolved\\|nbody_epoch\\|resolved_maneuver_epochs\\|interpolate_at\\|trajectory_overlay" -- .agents/architecture/components`
  returns no matches unless the term appears only in a clearly deleted or
  historical context removed from current-state/target-state prose.
- Cross-file contract sections name the final canonical boundaries
  consistently.
- A full final component audit is rerun against the final code and component
  docs.
- `.agents/architecture/sessions/04-12/final-audit.md` exists and records
  explicit `green` verdicts for all 11 components with no remaining open
  closure findings.
- `final-audit.md` also records a repo-level seam sweep and a
  module-to-component closure matrix or equivalent appendix covering auxiliary
  architecture-owned modules and facades.
- The closure matrix explicitly accounts for architecture-facing auxiliary
  files under `python/leibniz/api/` and `native/python/src/` rather than only
  the 11 component-named source packages.

## Out Of Scope

- New architecture design beyond what the final 04-12 code already implements.
- User-facing documentation outside `.agents/architecture/components/`.
