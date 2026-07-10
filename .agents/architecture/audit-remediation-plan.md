# Leibniz Audit Remediation Master Plan

Status: authoritative implementation plan

Created: 2026-07-09

Base branch: main

Base commit: 884026d8c4213f5bdb3ea1203598d28d4120775e

Planning branch: codex/audit-remediation-plan

Worktree: /Users/gad/Documents/Code/Work/leibniz-audit-remediation

Source audit: /Users/gad/Documents/Code/Work/leibniz/leibniz-production-code-audit.json

Source audit SHA-256: b2f517b38e72cc56fc64f16fc9a3970ade99ddbf858f03871bd4e044bb65494f

Scope: all 61 source-audit issues plus 177 issues found by repeated closure and convergence-gate audits: 238 total, 126 high, 82 medium, 30 low

## 1. Objective

Close every issue in the production-code audit without creating another public simulation authority, compatibility layer, or parallel domain model.

The desired result is:

- one public execution service: Simulation::run(...) -> SimulationRun
- one executable preparation/validation path used by run and validate
- one lane truth declaration and one authoritative object-state writer
- scheduler-owned time, lifecycle, command cessation, and finalization
- typed, validated domain values for identity, coordinates, time, intervals, and sampled series
- explicit runtime capabilities and fail-closed scientific error semantics
- one canonical algorithm for each access, coverage, atmosphere, and output operation
- thin, versioned config, CLI, binding, and Python adapters over native-owned contracts
- no surviving issue IDs, alternate public paths, silent fallbacks, or ignored options

This is a deletion-biased plan. When a package touches an obsolete public type, fallback, duplicate runner, compatibility field, or alternate algorithm, it migrates all in-scope callers and deletes that seam in the same package.

## 2. Frozen decisions

These decisions are prerequisites, not questions for implementation agents.

1. Simulation.run / SimulationRun is the sole public truth-execution and result contract.
2. LaneDynamicsSpec is the only declaration of lane truth. Trajectory is not a user component.
3. Every lane has one authoritative object-state writer. Components consume truth and publish commands or derived telemetry.
4. SimulationRun.time_grid_s is the run schedule. A lane may terminate early and must expose its validity interval; it must never fabricate later samples.
5. Unified simulations use requested-grid output. Adaptive accepted-step histories remain internal integrator diagnostics.
6. The public component family is a closed built-in sum for this release. Runtime traits may remain internal; no external plugin SPI is promised.
7. Context is an explicit capability-bearing runtime dependency. Analytic contexts fail unsupported frame, ephemeris, or atmosphere operations.
8. Empty coverage means a successful calculation with no coverage. Infrastructure or provider failure is an error.
9. BodyRegistryKey is the only normalized body identity.
10. A coordinate system includes origin, exact axes, spatial units, and time units. Inertial alone is insufficient.
11. EphemerisInterval contains only ordered time bounds. AccessPass adds valid characterization; interval algebra never preserves stale TCA metadata.
12. Public sampled aggregates are valid by construction: exact lengths, finite values, monotonic time, and checked resource limits.
13. No public compatibility aliases or empty-field ABI fallbacks will preserve removed behavior.
14. Numerical baselines change only for a cited scientific defect, with an oracle/regression test and explicit attribution.

The existing frozen conventions in .agents/architecture/kernel-unification.md remain authoritative unless this plan is stricter. This plan must not reintroduce any K0-K8-deleted authority or result seam.

## 3. Completion rules

An issue is closed only when all of the following are true:

- the production behavior or architecture is corrected
- a regression, compile-fail, property, or deletion test proves the cited failure cannot recur
- all public callers and transport adapters use the canonical replacement
- the old seam is deleted or made private
- component and validation documentation is reconciled
- validation/VALIDATION_MATRIX.md is updated for scientific or public-contract coverage
- targeted package gates pass
- the package's audit IDs are marked closed in the coverage ledger

A package is not complete merely because code compiles or a new path exists.

## 4. Dependency graph

~~~mermaid
flowchart TD
  K00["K00 Contract freeze"]
  D00["D00 Domain glossary freeze"]

  K01["K01 Simulation facade"]
  K02["K02 Closed components and truth"]
  K03["K03 Typed ports and atomic state"]
  K04["K04 Lifecycle and command cessation"]
  K05["K05 Shared FSW inputs and physical time"]
  K06["K06 Live RPO target truth"]
  K07["K07 Terminal and grid semantics"]
  K08["K08 Run-first truth cutover"]
  K09["K09 Lossless SimulationRun"]
  K10["K10 Shared run storage"]
  K11["K11 Executable validation"]

  D01["D01 Body identity and custom bodies"]
  D02["D02 Physical quantities and constructors"]
  D03["D03 Exact frame semantics"]
  D04["D04 Validated sample series"]
  D05["D05 SPICE batch correctness"]
  D06["D06 Zonal gravity axes"]
  D07["D07 Atmospheric flow and failure policy"]

  A01["A01 Interval and access language"]
  A02["A02 Bounded analysis inputs"]
  A03["A03 Shared switching-window finder"]
  A04["A04 Coverage failure semantics"]
  A05["A05 Conservative spatial culling"]
  A06["A06 Sensor, local basis, footprint integrity"]
  A07["A07 Multi-satellite union"]

  S01["S01 Runtime Context ownership"]
  S02["S02 Python preflight and constructor safety"]
  S03["S03 Run transport and ABI parity"]
  S04["S04 Catalog, schema, and diagnostics"]
  S05A["S05A Mechanical comms split"]
  S05B["S05B Comms canonicalization"]
  S06A["S06A Build watcher repair"]
  S06B["S06B Lint-policy closure"]

  N01["N01 Norm naming"]
  N02["N02 Gramian inverse"]
  N03["N03 Lie-transform strategy"]
  G00["G00 Full convergence gate"]

  K00 --> K01 --> K02 --> K03 --> K04
  K04 --> K05 --> K06
  K04 --> K07
  K02 --> K08
  K07 --> K08
  K03 --> K09
  K07 --> K09
  K08 --> K09 --> K10
  K01 --> K11
  K08 --> K11

  D00 --> D01 --> D02 --> D03 --> D04 --> D05
  D03 --> D06
  D03 --> D07

  D03 --> A01
  D04 --> A01 --> A02 --> A03 --> A04 --> A05 --> A06 --> A07

  D01 --> S01
  S01 --> D07
  S01 --> A04
  S01 --> K11
  K00 --> S02
  K00 --> S05A
  S05A --> K08
  A04 --> K08
  K09 --> S03
  S02 --> S03
  K11 --> S04
  S01 --> S04
  K08 --> S05B
  S04 --> S05B

  D00 --> N01
  D00 --> N02
  D00 --> N03
  K00 --> S06A

  D02 --> K05
  D03 --> K05
  D04 --> K07
  D03 --> A06
  D04 --> A06

  K10 --> S06B
  D05 --> S06B
  D06 --> S06B
  D07 --> S06B
  A07 --> S06B
  S03 --> S06B
  S05B --> S06B
  N01 --> S06B
  N02 --> S06B
  N03 --> S06B
  S06A --> S06B
  S06B --> G00
~~~

## 5. Parallel execution and merge waves

Ready packages may execute concurrently only when they do not share a conflict lock in section 6.

| Wave | Parallel-ready packages | Required serialization |
| --- | --- | --- |
| 0 | none | K00 and D00 freeze contracts and test/baseline policy |
| 1 | K01, D01, S02, S05A, S06A, N01, N02, N03 | One owner at a time for mission/scenario and config comms |
| 2 | K02, D02, S01 | D02 follows D01 because both edit scenario/body construction |
| 3 | K03, D03 | These are parallel-safe with strict ownership; D03 is a domain merge barrier |
| 4 | K04, D04, D06 | Kernel, sampled-series, and zonal-gravity lanes are disjoint |
| 5 | K05, K07, D07, A01 | K05 and K07 may run concurrently after K04; analysis starts after D04 |
| 6 | K06, D05, A02 | RPO, SPICE, and bounded-analysis lanes are disjoint |
| 7 | A03 | analysis/access hotspot is serialized |
| 8 | A04 | error-semantics hotspot is serialized |
| 9 | K08, A05 | run-first adapter work can run beside core culling work |
| 10 | K09, K11, A06 | use separate owners for run DTO, validation/catalog, and coverage geometry |
| 11 | K10, S03, S04, A07 | core storage and outer adapters are parallel-safe after K09 |
| 12 | S05B | config comms canonicalization owns the config hotspot exclusively |
| 13 | S06B | lint-policy closure waits for every production package |
| 14 | G00 | full integration, validation, deletion, determinism, and baseline gates |
| 15 | N05, P09, P11, P12, O03, P13, plus the serialized K12 -> K13 kernel lane | These production-deletion/result-domain packages are disjoint across lanes; K13 follows K12 because both edit kernel vocabulary |
| 16 | D16 beside the serialized F01 -> A11 -> A12 frame/coverage lane | D16 follows K12 because both touch run/diagnostic transport; F01, A11, and A12 share FrameBundle/terminator files and never run concurrently |
| 17 | N06 and N07 beside the serialized D17 -> P10 lane | CR3BP equilibrium/transport and continuation-result work are mutually independent; D17 precedes P10 because finite burns rely on the fallible ephemeris boundary |
| 18 | P14, N08, D18 | P14 follows D17/P10; N08 follows N05; D18 follows D14-D17. Their locks and files are disjoint. |
| 19 | S06C | final native-core warning/dead-code hygiene waits for P14, N08, and D18 so it audits the converged production graph |
| 20 | S06D | final workspace check removes the one callerless native-binding parser exposed outside the native-core warning boundary |
| 21 | N09, N10, P15, S06E, S07 | Final static-wave packages are file-disjoint; P15 follows P14 and S07 follows the P14 Python boundary. |
| 22 | N11 | convergence-gate repair of the shared analysis time-grid endpoint normalization |
| 23 | K14 | convergence-gate repair of tick-zero prepared-runtime state authority |
| 24 | T05, N12, N13, P16, O04, S08, S10 | first final-static implementation wave; file-disjoint transfer, CR3BP, event, optimization, constellation, and comms locks |
| 25 | T06, N14, N15, O05, P17, K15, S11 | second final-static wave; T06 follows T05 and N14/N15 share the polynomial/integrator lock |
| 26 | S09, S12, S13, S14 | adapter closure; S09/S13 follow the transfer authority and S12 precedes any transported parallel option |
| 27 | A01/A07 oracle recovery | restore canonical interval properties and multi-asset coverage proofs without restoring deleted APIs |
| 28 | G00 repeat | rerun the full gate after every repeated-wave package is closed |
| 29 | K16 beside K17 | establish the run-scoped environment/provider union while the resource/output contract is closed; K17 consumes K16's final environment and lane-demand shapes |
| 30 | P18 beside the independent D19 cleanup lane | converge maneuver execution/config/event authority; fail-closed provider and vocabulary cleanup is file-disjoint except H125 |
| 31 | K17 projection/output follow-through beside D19 | schema-v3 projection, lazy rows, diagnostics provenance, and adapter deletion follow the typed resource contract; H125 follows the K16 provider contract |
| 32 | G00 post-closure | reconcile the 232-ID post-closure snapshot and record focused H125 test completion separately from its already-passing strict compile |
| 33 | D20, S15, C13, O06, R02, S16 | final residual wave; all six packages are file-disjoint, D20 follows D19 magnetic fallibility, and S16 follows K17 projection/output truth |
| 34 | G00 final | reconcile all 238 IDs and rerun the strict static, package, deletion, documentation, and regression gates without Clippy |

The wave numbers describe merge readiness, not calendar duration. With three implementation agents, keep one dependency lane occupied continuously and fill the other slots only from packages that do not share a section-6 lock.

### Repeated closure-audit delta

The plan remains open to credible issues found by later static waves; the source audit is not a numerical ceiling. The latest closure wave established this additional work:

| Issue | State | Required follow-through | Dependency/serialization |
| --- | --- | --- | --- |
| LNZ-H006 | reopened/completed | route CLI environment registration through capability-bearing Context, propagate coverage failures, share adapter behavior with Python | S01 owner; serialized with D01 body-registry follow-through |
| LNZ-H009 | reopened/completed | retain authoritative aligned N-body velocity samples through environment resolution | D07 owner |
| LNZ-H012 | reopened/completed | replace min-length parallel arrays with validated exact-cardinality CoverageSampleSeries and pre-copy aggregate charging | A02 primary, A06 implementation follow-through under LOCK-ANALYSIS |
| LNZ-H021 | reopened/completed | atomically validate the prospective ephemeris dependency graph before registry mutation | D01 owner; preceded the S01 CLI adapter follow-through |
| LNZ-H022 | completed | bound per-footprint boundary points and aggregate vertices before allocation/copy | A02 owner; regression gates recorded in the manifest |
| LNZ-H023 | completed | reject non-finite provider/constraint children before max/min composition | A04 owner; regression gates recorded in the manifest |
| LNZ-H005 | reopened/completed | preserve logical point-sample epochs in provenance independently of the scheduler tick that commits command-free lookahead | K09 follow-through; full 61-sample alignment regression |
| LNZ-H024 | reopened/completed | make selected N-body objective physics fail loud and require target-centered state, mu, environment, ephemeris origin, and model identity to agree | P01 mission-planning owner; atomic center-identity follow-through complete |
| LNZ-H025 | completed | replace the public LVLH raw parallel arrays and fabricated time/reference fallbacks with one validated frame-vector series | D04 follow-through; regression gates recorded in the manifest |
| LNZ-H026 | completed | bound body-by-epoch ephemeris batches with checked shared shape before allocation/provider work | S01 runtime-resource follow-through |
| LNZ-M028 | completed | reject malformed present batch-coverage options instead of silently applying defaults or disabling the grid | A06 binding follow-through |
| LNZ-M029 | completed | enforce catalog output policy identically in structural/executable validation and run; CLI validate must forward envelope output | S04 follow-through |
| LNZ-M030 | completed | reject deterministic relay endpoint, transponder, wiring, and carrier failures in shared structural lowering before simulation | S05B follow-through |
| LNZ-M031 | completed | replace transport DTOs retained by lowered comms requests with invariant-bearing domain values | S05B follow-through |
| LNZ-M032 | completed | use one executable-policy preflight and failure order for executable validation and dispatch | S04 follow-through |
| LNZ-M033 | completed | make executable-validation support and its handler catalog-owned rather than a hardcoded operation-name switch | S04 follow-through |
| LNZ-H027, LNZ-H028, LNZ-H031 | completed | exact provider frames, validity-interval intersection, and explicit occlusion origin | A08 serialized access-contract owner |
| LNZ-H029, LNZ-H030 | completed | valid-by-construction surface/station geometry and access constraints across core/Python | A09 after A08 |
| LNZ-H032, LNZ-H033, LNZ-H034, LNZ-M034 | completed | validated multi-body aggregate, strict supplied-SPICE TLE conversion, fallible zonal physics, strictly monotonic SampleGrid | parallel independent owners |
| LNZ-H035 | completed | converge the two public coverage engines onto one authoritative kernel and metric reducer | A10 after A08/A09 |
| LNZ-H036, LNZ-H037, LNZ-H038 | completed | reject undefined maneuver bases/asymptotes and propagate authoritative B-plane arrival metadata | P02 after completed P01 |
| LNZ-H041, LNZ-M035, LNZ-M036, LNZ-M037 | completed | terminal-valid finalization, logical event provenance, shared component payloads, and bounded event retention | K09S kernel-spine lock |
| LNZ-H039, LNZ-H040, LNZ-M038, LNZ-M039 | completed | complete stable canonical component/trajectory transport with one state vector and stable wire tags | K09T after K09S schema freeze |
| LNZ-H042, LNZ-H043, LNZ-M040 | completed | valid-by-construction objective inputs, shared time normalization, and solver-capability enforcement | P03 prerequisite for all new mission packages |
| LNZ-H044, LNZ-H045, LNZ-H046, LNZ-H047 | completed | one constraint/postcondition/result authority with fallible primer and element replay | P04 after P03; precedes T02 |
| LNZ-H048, LNZ-H049, LNZ-M041, LNZ-M042 | completed | preserve element intent, enforce burn locations, reject invalid GVE seeds, and align MGA discovery with execution | P05 after P03 |
| LNZ-H050, LNZ-H051 | completed | replace approximate mission scan authority and sentinel best-cell selection | T01 after P03 |
| LNZ-H052, LNZ-H053, LNZ-H054 | completed | preserve selected encounters and make plan replay authoritative for Lambert/flyby/capture | T02 after P03 and P04 |
| LNZ-H055 | completed | validated fallible Keplerian elements and anomaly propagation | D09 independent after P03 contract review |
| LNZ-H056 | completed | validated fallible finite-guidance and propulsion evaluation | P06 independent after P03 contract review |
| LNZ-H057 | completed | make QP/KKT/active-set failure authoritative through SQP | O01 after P04 solver-result integration |
| LNZ-H058 | completed | require explicit aligned frame epochs and fallible in-range reference sampling | D10 after A10 |
| LNZ-H059 | completed | replace sampled-matrix interpolation and axis recovery with fallible SO(3) sampling | D11 independent frame/dynamics provider lane |
| LNZ-H060 | completed | enforce complete finite event metadata and fallible root refinement | P07 after P04 |
| LNZ-H061 | completed | make space-weather storage/query valid by construction | D12 independent atmosphere lane |
| LNZ-H062 | completed | require one fallible elliptic-period contract for element and phasing planning | P04 repeated-wave follow-through |
| LNZ-H105 through LNZ-H109, LNZ-M077, LNZ-L025, LNZ-L026 | completed | one run-scoped environment/provider union, detached force/provider separation, side-effect-free ordering, exact model compatibility, and once-per-run provider work | K16; precedes K17/P18 where resource and maneuver planning consume environment demand |
| LNZ-H110 through LNZ-H112, LNZ-M061, LNZ-M062, LNZ-M067 through LNZ-M070, LNZ-M073, LNZ-M074, LNZ-L027 | completed | complete retained/transport accounting, incremental dense output, schema-v3 projection, truthful diagnostics, and lazy row streaming | K17 after the K16 demand shape is frozen |
| LNZ-H113, LNZ-H118 through LNZ-H124, LNZ-M075, LNZ-L028 | completed | one maneuver engine, causal event order, correct event/reset semantics, bounded burn/trajectory work, physical delta-v, complete config DTO, and one event-condition branch | P18 after K16; resource assertions consume K17 contracts |
| LNZ-H114 through LNZ-H117, LNZ-H125, LNZ-M063 through LNZ-M066, LNZ-M071, LNZ-M072, LNZ-M076, LNZ-M078, LNZ-M079 | completed | fail-closed atmosphere/spin/mu/MEKF/magnetic/eclipse truth plus canonical aliases, solver/ABI metadata, parser deletion, and sampling authority | D19 can run beside P18; H125 follows K16 provider-world finalization |
| LNZ-H126, LNZ-M080 through LNZ-M082, LNZ-L029, LNZ-L030 | completed | scripted magnetic dependency closure, exact CR3BP NumPy cardinality, fallible/private RF authority, fallible optimization adapters, dead glideslope-state deletion, and fail-closed porkchop metrics | D20 follows D19; S16 follows K17; all six residual packages are otherwise file-disjoint |
| LNZ-H063 | completed | preserve registered model identity through every typed dynamics adapter | P04 canonical-replay follow-through |
| LNZ-H064 | completed | normalize every internal planning propagation onto scenario-relative model time | P04 nonzero-epoch replay follow-through |
| LNZ-H065 | completed | derive ephemeris CR3BP mass ratio from registered body physics or fail | D13 after D10 frame lock |
| LNZ-H066, LNZ-H067 | completed | make gravity-field ingestion strict, invariant-bearing, and allocation-bounded | G01 independent gravity-data lane |
| LNZ-H068 | completed | make configured perturbation evaluation fallible and atomic | D14 after D10 file release |
| LNZ-H069 | completed | make acceleration/torque diagnostics complete, fallible, and atomic | D15 after D14 and P04 |
| LNZ-H070, LNZ-H071, LNZ-H072 | completed | validate global optimizers and make solver failure authoritative through MGA | O02 independent after O01 and T02 |
| LNZ-H073 | completed | make every RPO safety margin finite, fallible, fail-closed, and atomic | R01 after P07 event contract |
| LNZ-H074, LNZ-M044 | completed | content-identify external coefficient sources and share source snapshots across truncations | E01 after G01 |
| LNZ-H075 | completed | make comms solar generation finite and fallible while preserving physical zero cases | C11 independent after frame/provider locks |
| LNZ-H080 | completed | make link pointing, samples, gain/loss arithmetic, breakdowns, and switching values fallible and finite | C12 independent of C11 power files |
| LNZ-H076 | completed | reject undefined GTOP flyby frames without generic-plane substitution | T04 after O02 MGA contract |
| LNZ-H077, LNZ-H078, LNZ-H079 | completed | make CR3BP eigensystems, stability indices, and manifold directions residual-checked and fallible | N04 independent numerical lane |
| LNZ-M045 | completed | delete the unused duplicate maneuver optimizer and its unsafe solver-result path | P08 after O02 |
| LNZ-M043 | completed | replace five split porkchop best-cell option fields with one atomic result value | T03 after T01 |
| LNZ-H081 | completed | bound every finite burn by the requested propagation end and represent unresolved event/depletion as incomplete, never a fabricated one-year completion | P10 after D17 under the event/finite-burn lock |
| LNZ-H082 | completed | make all production ephemeris reads fallible and in-range; reject event geometry built from endpoint clamps or synthesized velocity | D17 before P10; same event/finite-burn lane |
| LNZ-H083 | completed | represent unavailable CR3BP libration-point modes as typed absence/error instead of successful NaNs | N06 under the CR3BP equilibrium/output lock |
| LNZ-H084 | completed | validate every surface event, projection, direction, and correction offset before indexed evaluation | P14 after D17 and P10 under the section-event lock |
| LNZ-H085 | completed | preserve the corrector's authoritative convergence result instead of recomputing an unrelated heuristic | N07 independent continuation-result lane |
| LNZ-M046 | completed | delete the obsolete provider-bundle frame execution facade while retaining live basis/vector math and FrameTransformService | F01 before A11 under the frame lock |
| LNZ-M047 | completed | delete callerless canonical-plane impulsive planners beside the authoritative objective solvers | P09 independent |
| LNZ-M048 | completed | remove the impossible generic ComponentState port/payload/query schema from the closed simulation family | K12 before K13 and D16 |
| LNZ-M049 | completed | connect fallible rigid-body torque diagnostics to an executable production request/response path | D16 after K12; before D17/P10 propagation edits |
| LNZ-M050 | completed | stop computing the unconsumed Hamiltonian R recurrence and delete the orphan Lindstedt-Poincare branch | N05 independent |
| LNZ-M051 | completed | delete duplicate FrameBundle/ECLIP ground-track and terminator execution routes | A11 after F01 |
| LNZ-M052 | completed | make canonical terminator geometry reject zero/non-finite body-to-Sun direction | A12 after A11 because both edit terminator.rs |
| LNZ-M053 | completed | model absent named-MGA optimum as None instead of public positive infinity | O03 independent after O02 |
| LNZ-M054 | completed | delete the orphan N-body regridding factory beside PlanningContext environment authority | P12 independent |
| LNZ-M055 | completed | replace Debug-derived CR3BP state JSON with explicit stable time/frame/layout wire fields | N06 with H083 under the CR3BP equilibrium/output lock |
| LNZ-L014 | completed | delete trace/finalize kernel vocabulary with no executable built-in component/lifecycle | K13 after K12 under the kernel-spine lock |
| LNZ-L015 | completed | remove unread recipe constraints and unconstructible/successful-no-op recipe variants | P11 independent |
| LNZ-L016 | completed | remove the environmentless SharedPropagationContext variant and constructor | P13 independent |
| LNZ-L017 | completed | remove the ignored heap-allocated Hamiltonian runtime label and collapse its misleading configurable-label construction seam | N08 after N05 under the Hamiltonian-runtime lock |
| LNZ-L018 | completed | stop cloning an unread central-body rotation into every perturbation provider bundle | D18 after D14-D17 under the environment-provider lock |
| LNZ-L019 | completed | delete or test-gate the final proven callerless production helpers and raw variational bypass, then require a warning-clean native-core library check | S06C after P14, N08, and D18 under the lint lock |
| LNZ-L020 | completed | delete the callerless native-binding row parser duplicated by the canonical flat matrix parser and require a warning-clean native-python library build | S06D after S06C under the lint lock |
| LNZ-H086 | completed | delete the unsafe callerless public interpolation/orthonormalization authority that clamps, fabricates zero/axes, panics on ragged input, and component-interpolates rotations | N09 independent numerics deletion lane |
| LNZ-M056 | completed | reject an incompatible explicit center-manifold seeding axis instead of substituting the first plane axis | N10 under the center-manifold request lock |
| LNZ-M057 | completed | bound synodic subdivision/Newton work and enforce hit limits during candidate collection | P15 after P14 under the section-event lock |
| LNZ-L021 | completed | delete dead-code-suppressed speculative frame/conversion helpers | S06E after S06D under the lint lock |
| LNZ-L022 | completed | make Python defaults depend on absence rather than truthiness | S07 after P14 under the Python-presence lock |
| LNZ-M058 | completed | normalize a near-integral duration/step quotient so a valid analysis grid does not invent and then reject a duplicate endpoint | N11 under the analysis-time-grid lock |
| LNZ-H087 | completed | seed tick-zero object truth from the exact prepared runtime state even when canonicalization changes bits without changing dimension | K14 under the kernel truth-seed lock |
| LNZ-H088 | completed | impose one checked transfer work budget across grids, samples, solvers, and recursive enumeration | T05 owns the complete transfer-work lock |
| LNZ-H089 | completed | bound CR3BP family/manifold grids and reject floating nonprogress before allocation | N12 under the CR3BP-work lock |
| LNZ-H090 | completed | stop silently substituting manifold integration algorithms | N12 with H089 |
| LNZ-H091 | completed | validate normal-form degree and combinatorial monomial work before table allocation | N13 before N14 under the polynomial lock |
| LNZ-H092 | completed | eliminate raw malformed PolynomialSystem construction across core/config/bindings | N14 after N13 |
| LNZ-H093 | completed | bind orbital event body, frame, provider, and GM atomically for one search | P16 event-domain lock |
| LNZ-H094 | completed | make undefined orbital event geometry fallible rather than a zero root | P16 with H093 |
| LNZ-H095 | completed | require finite invariant-bearing Lambert success results | T06 after T05 under the transfer lock |
| LNZ-H096 | completed | validate SQP callback shape and finiteness on every evaluation | O04 optimization-callback lock |
| LNZ-H097 | completed | bound symplectic order and recursive stage work before evaluation | N15 after N14 under polynomial/integrator lock |
| LNZ-H098 | completed | add an absolute MBH hop/evaluation budget | O05 independent optimization lock |
| LNZ-H099 | completed | make constellation sizing fallible and resource-bounded | S08 constellation lock |
| LNZ-H100 | completed | bound element-targeting burn decision/work dimensions | P17 planning lock |
| LNZ-H101 | completed | prevent Lambert cache reuse across Context mutation | S09 after transfer behavior is canonical |
| LNZ-H102 | completed | enforce aggregate simulation lane/component/tick/output work | K15 kernel compile/preflight lock |
| LNZ-H103 | completed | preflight PyO3 comms Cartesian batch before materialization | S10 comms-batch lock |
| LNZ-H104 | completed | bound trajectory resampling target and scalar work before allocation | S11 trajectory-resample lock |
| LNZ-M059 | completed | use one bounded ParallelismLimit across simulation, coverage, and comms | S12 shared parallelism lock |
| LNZ-M060 | completed | preserve explicit transfer adapter inputs and canonical metadata | S13 after T05/T06 |
| LNZ-L023 | completed | delete or transport phantom CR3BPSearchConfig.n_workers | S14 after S12 |
| LNZ-L024 | completed | make compare_reports distinguish absence from malformed falsy values | S14 independent Python cleanup |

D01 and S01 execute serially because they share registry/runtime mutation paths. D07 is independent of those paths. A06 owns the active analysis lock and closes H012's remaining adapter exploit alongside H015/H016/M024.

## 6. Conflict locks

These paths must never be edited concurrently across packages.

| Lock | Packages | Files/modules |
| --- | --- | --- |
| LOCK-KERNEL-SPINE | K01 through K10 | native/core/src/simulation/mod.rs and kernel/* |
| LOCK-COMPONENT-ADAPTER | K02, K05, K06, S03 | simulation/adcs.rs, simulation/rpo.rs, binding simulation types |
| LOCK-PROPAGATION | K07, D04, D05 | propagation service/options, trajectory, SPICE sample conversion |
| LOCK-SCENARIO-BODY | D01, D02, S01 | mission/scenario.rs, environment/bodies, Context body paths |
| LOCK-FRAME | D03, D06, A06 | dynamics context, frame math, response axes |
| LOCK-ANALYSIS | A01 through A07 | analysis/access/*, analysis/coverage/* |
| LOCK-CONFIG-TRANSLATE | K02, K08, S03, S04 | native/config/src/translate.rs and simulation DTO/output |
| LOCK-CONFIG-COMMS | S05A, K08 comms lane, S05B | native/config/src/operations/comms* |
| LOCK-PY-SIMULATION | S02, S03 | python mission simulation/spacecraft and binding constants |
| LOCK-OBJECTIVE-DOMAIN | P03 | objective types, planning DTO/lowering, Python objective bindings |
| LOCK-PLANNING-RESULT | P04, then T02 | objective service/planner/coast, primer integration, Lambert/capture planner integration |
| LOCK-ELEMENT-RECIPES | P05 | element/transfer recipes, objective seeds/element problem, GVE seeds |
| LOCK-TRANSFER-SCAN | T01 | transfer scan/porkchop and body scan recipes |
| LOCK-KEPLER | D09 | Kepler elements/anomaly propagation and body element ephemeris validation |
| LOCK-FINITE-GUIDANCE | P06 | maneuver guidance/spec validation, thrust perturbation, maneuver bindings |
| LOCK-OPTIMIZATION | O01, then O02 | math/optimization QP/SQP plus DE/MBH/MGA numerical-failure authority |
| LOCK-FRAME-SERIES | D10 | frame math/engines and ground-track time/reference alignment |
| LOCK-ROTATION-PROVIDER | D11 | sampled perturbation rotation and its force/torque callers |
| LOCK-EVENT-METADATA | P07 | maneuver event search and propagation event dispatch/recording |
| LOCK-SPACE-WEATHER | D12 | NRLMSIS configuration, weather samples, and backend lowering |
| LOCK-RPO-SAFETY | R01 | RPO safety margins, prepared monitor, event closure, and simulation routing |
| LOCK-ENVIRONMENT-SOURCE | E01 | gravity and IGRF coefficient source identity/cache policy |
| LOCK-COMMS-POWER | C11 | comms solar generation, power-series construction, and battery-march input |
| LOCK-COMMS-LINK-EVALUATION | C12 | comms link pointing, gain patterns, LinkSample/breakdown evaluation, and all consumers |
| LOCK-MGA-FLYBY | T04 | GTOP flyby frame and MGA leg failure propagation |
| LOCK-CR3BP-EIGENSYSTEM | N04 | math/linalg eigensystem and CR3BP continuation/manifold consumers |
| LOCK-DEAD-MANEUVER-OPTIMIZER | P08 | maneuvers/optimizer.rs and module exposure test |
| LOCK-TRANSFER-RESULT | T03 | porkchop result value plus config/native/Python read-only projections |
| LOCK-KERNEL-CLOSED-SCHEMA | K12, then K13 | simulation public query, kernel component/state ports, payloads, trace vocabulary, cadence, and adapters |
| LOCK-FRAME-EXECUTION | F01, then A11, then A12 | frame service/engines/bundle routes, ground-track, terminator, and frame-related tests |
| LOCK-PROPAGATION-DIAGNOSTICS | D16 | propagation diagnostic options/response/transport and rigid-body torque provider routing |
| LOCK-EVENT-EPHEMERIS | D17, then P10 | ephemeris accessors, event conditions/search, finite-burn executor, command queue, and propagation tests |
| LOCK-CR3BP-EQUILIBRIUM-OUTPUT | N06 | CR3BP equilibrium result domain plus config state/result transport |
| LOCK-CONTINUATION-RESULT | N07 | continuation point/result convergence state and config JSON/NDJSON transport |
| LOCK-SECTION-EVENT-DOMAIN | P14 after D17 and P10 | surface-event construction/evaluation, Poincare projections, corrector request validation, and config lowering |
| LOCK-POINCARE-WORK | P15 after P14 | synodic detection budgets and candidate accumulation |
| LOCK-HAMILTONIAN-ASSEMBLY | N05 | Hamiltonian recurrences/assembly and CR3BP normal-form coefficient tests |
| LOCK-HAMILTONIAN-RUNTIME | N08 | Hamiltonian runtime model state, construction, and model-name/RHS tests |
| LOCK-ENVIRONMENT-PROVIDERS | D18 | perturbation provider bundle construction and force/torque constructor diagnostics |
| LOCK-LEGACY-IMPULSIVE | P09 | maneuvers/impulsive.rs and objective-authority deletion tests |
| LOCK-RECIPE-VOCABULARY | P11 | recipe step fields/variants and planner dispatch arms |
| LOCK-OBJECTIVE-NBODY-FACTORY | P12 | objective transfer N-body factory and canonical planning-context tests |
| LOCK-SHARED-PROPAGATION-CONTEXT | P13 | shared propagation context and primer/planner callers |
| LOCK-NAMED-MGA-RESULT | O03 | MGA result domain, transfer service, config/native/Python projections |
| LOCK-LINT | S06B, then S06C, then S06D, then S06E | crate/module lint attributes and final production warning/dead-code hygiene after all other edits |
| LOCK-NUMERICS-INTERPOLATION | N09 | callerless generic interpolation and matrix orthonormalization authorities |
| LOCK-CENTER-MANIFOLD-REQUEST | N10 | center-manifold seeding intent and request validation |
| LOCK-PY-PRESENCE | S07 | Python simulation, coverage, and CR3BP optional-argument default semantics |
| LOCK-ANALYSIS-TIME-GRID | N11 | shared SampleGrid count derivation, endpoint uniqueness, and analysis-budget regressions |
| LOCK-KERNEL-TRUTH-SEED | K14 | prepared lane runtime, tick-zero ObjectState seed, and trajectory projection identity |
| LOCK-TRANSFER-WORK | T05, then T06, then S09/S13 | transfer requests/services/solvers, config/bindings, and Python facade |
| LOCK-CR3BP-WORK | N12 | CR3BP family/manifold grid derivation and integration selection |
| LOCK-POLYNOMIAL-RUNTIME | N13, then N14, then N15 | normal-form degree, polynomial layouts, and symplectic integration |
| LOCK-ORBITAL-EVENT-DOMAIN | P16 | event preparation, body/frame/GM resolution, and fallible scalar geometry |
| LOCK-OPTIMIZATION-CALLBACKS | O04 | SQP callback evaluation and finite differences |
| LOCK-OPTIMIZATION-MBH | O05 | MBH termination and solver evaluation budget |
| LOCK-CONSTELLATION-SIZING | S08 | CGT/RGT sizing core and Python/native binding boundaries |
| LOCK-PLANNING-BURN-BUDGET | P17 | objective constraints and element-targeting decision vectors |
| LOCK-SIMULATION-WORK | K15 | SimulationSpec aggregate work and adapter preflight |
| LOCK-COMMS-BATCH-SHAPE | S10 | config/PyO3 contact-batch Cartesian work validation |
| LOCK-TRAJECTORY-RESAMPLE | S11 | core and binding trajectory sampling work |
| LOCK-PARALLELISM | S12 | simulation/coverage/comms Rayon pool construction and adapters |

If a ready package needs a locked file, it waits; it does not create a temporary duplicate helper.

## 7. Kernel packages

### K00 — Contract freeze and regression manifest

Issues: none; prerequisite for the kernel spine.

Deliverables:

- pin the decisions in section 2 with API/compile-contract tests
- create a regression manifest assigning each high issue to a failing or characterization test before its production fix
- freeze no-regeneration baseline policy
- define package ownership and deletion grep gates

Acceptance:

- every LNZ-H issue has a named future regression test
- no production changes
- base commit and source-audit checksum are recorded

### K01 — Public Simulation facade and shared preparation

Primary issues: LNZ-M006.

Implementation:

- add public Simulation::prepare, Simulation::validate, and Simulation::run
- make validate and run call the same compiler/preparation pipeline
- migrate config and bindings away from SimulationKernel
- make scheduler, compiler, lane, snapshot, clock, store, contracts, and unit of work crate-private
- add an external-crate public API compile test

Acceptance:

- no config/binding import of SimulationKernel
- compile-time rejection proves kernel internals are not public
- prepare/validate perform no integration

### K02 — Closed component family and one truth declaration

Primary issues: LNZ-M005.

Implementation:

- replace public erased blueprints/generic constructors with an exhaustive built-in component config sum
- make LaneDynamicsSpec mandatory and remove explicit trajectory-component authoring
- replace Any-based component outputs with an exhaustive result sum
- migrate config/Python construction and output matching
- delete public extension vocabulary and unknown-output skipping

Acceptance:

- an added variant creates exhaustive-match failures across core and adapters
- no production component Any/downcast path remains
- no explicit trajectory component DTO remains

### K03 — Exact state ports, provenance stages, and atomic commits

Primary issues: LNZ-M004, LNZ-M008, LNZ-L001.

Implementation:

- declare exact producer, quantity, payload, and read mode for every port
- give each component a reader scoped to its own contract
- convert local and cross-object dependency checks to exact ports
- validate every staged write before mutating state
- add WriteStage values for kernel seed, component seed, tick, and finalize

Acceptance:

- undeclared reads fail even when a sibling declares the port
- wrong payload/producer fails compilation or pre-commit validation
- an invalid later write leaves the store byte-identical
- every state record has truthful stage/time provenance

### K04 — Scheduler-owned lifecycle and explicit command cessation

Primary issues: LNZ-H001, LNZ-M007.

Implementation:

- replace the discarded tick boolean with explicit Continue, Complete, and LaneTerminated outcomes
- make the scheduler own active state, cadence, tick index, and exactly-once finalization
- model command ports as Active(payload) or Ceased
- stage Ceased before Integrate on capture, abort, safety stop, exhaustion, or completion
- remove command_source_may_stop and component shadow clocks

Acceptance:

- finite burn followed by any terminal outcome yields zero later force, torque, and mass flow
- completed components are not ticked again
- sequential and parallel lifecycle traces are bit-identical
- telemetry tick metadata equals scheduler tick metadata

### K05 — Shared FSW inputs and physical time

Primary issues: LNZ-M002, LNZ-M009, LNZ-L004.

Implementation:

- extract one validated FswSpacecraftInputs lowering for ADCS and RPO
- accept only physical simulation time for physical FSW
- reject nondimensional TimeTag on ADCS/RPO lanes
- share one clock-input resolver and conflict rule across Rust and Python

Acceptance:

- the same spacecraft lowers to the same common hardware/state input
- nondimensional FSW time fails during preparation
- ADCS and RPO reject conflicting time_span/tick_count identically

### K06 — Live RPO target truth

Primary issues: LNZ-H003, LNZ-L002.

Implementation:

- make target identity mandatory
- read target attitude/rate from the target lane's authoritative state/interval
- make scripted attitude an explicit override with provenance
- delete targetless and implicit permanent-inertial-hold branches

Acceptance:

- a rotating target changes port pose and capture behavior
- explicit scripted override remains deterministic
- a missing target is a compile error

### K07 — Terminal validity and shared-grid semantics

Primary issues: LNZ-H002, LNZ-M001.

Implementation:

- record exact event state, event epoch, and lane valid-until
- stop publishing/materializing samples after lane termination
- permit other lanes to continue on the run schedule
- reject RuntimeAcceptedSteps at the Simulation boundary
- require consumers to honor sample time and lane validity

Acceptance:

- the final sample time equals the terminal event time
- no frozen post-event samples exist
- a multi-lane run can contain one terminated and one continuing lane
- config rejects accepted-step unified simulation

### K08 — Run-first truth cutover and stale scalar deletion

Primary issues: LNZ-H004, LNZ-L012.

Implementation:

1. Add one canonical lowerer from external analysis propagation payloads to one-object SimulationSpec.
2. Add one SimulationRun trajectory/state-provider adapter.
3. In parallel after the scaffold:
   - migrate access, coverage, and ground-track config operations
   - migrate comms and relay-user propagation
   - delete stale scalar binding request/response registrations and types
4. Make PropagationService internal after all callers migrate.

Acceptance:

- no native/config production call to PropagationService::propagate
- no public scalar propagation request/response vocabulary
- analysis/comms consume SimulationRun and honor lane validity
- migrated outputs preserve approved nominal results

### K09 — Lossless, versioned SimulationRun contract

Primary issues: LNZ-H005.

Implementation:

- define one complete transport-neutral run record
- include run grid, lane validity, authoritative typed object-state samples, layout, state records/provenance, trajectory, event, maneuver, deterministic diagnostics, and exhaustive component results; provider caches remain runtime-only observability and are excluded from simulation truth
- project the complete record into config JSON and binding types
- version serialized output

Acceptance:

- CLI JSON and native/Python serialization contain the same canonical fields and values
- component-only and coupled lanes always expose authoritative state
- state sample and record metadata remain aligned

### K10 — Shared immutable run storage

Primary issues: LNZ-M010.

Implementation:

- share one Arc-backed validated grid across options, clock, lanes, and run
- share immutable trajectory buffers
- store each object-state sample once
- make trace retention explicit and remove redundant transient histories

Acceptance:

- pointer-identity tests prove sharing
- COW isolation and deterministic output remain intact
- a maximum-grid multi-lane memory benchmark has an explicit peak ceiling

### K11 — Honest executable validation

Primary issues: LNZ-M003.

Implementation:

- validate through K01 preparation/compilation with the same Context and capabilities as run
- make named-body transfer validation call real preparation
- introduce strict schema-version handling and validation levels
- ensure valid means executable preparation succeeded, not deserialization only

Acceptance:

- every deterministic preparation-time run rejection also fails validate
- validation performs no integration or optimization
- unknown schema versions fail explicitly

## 8. Domain and science packages

### D00 — Ubiquitous-language freeze

Issues: none.

Deliverables:

- maintain CONTEXT.md as glossary-only
- freeze exact meanings for coordinates, body identity, intervals, access characterization, sampled series, context capability, and coverage failure
- use existing kernel-unification.md rather than adding a duplicate ADR for the unified-kernel decision

### D01 — Body identity and custom-body invariants

Primary issues: LNZ-H021, LNZ-M020.

Implementation:

- create canonical BodyRegistryKey and migrate frames, stations, providers, registries, config, and Python
- create validated CustomBody construction
- validate finite/nonnegative physics and NAIF/key collisions
- use explicit RejectExisting/ReplaceExplicit registration policy; reject by default
- remove duplicate Python/CLI normalization

Acceptance:

- equivalent names resolve to one key
- empty/invalid names fail
- catalog replacement requires explicit policy
- custom-body round trips agree across CLI and Python

### D02 — Physical quantities, normalization, and constructors

Primary issues: LNZ-M021, LNZ-M022, LNZ-M023.

Implementation:

- split GravitationalParameterKm3S2 from Cr3bpMassRatio
- introduce canonical UnitVector3/UnitQuaternion normalization
- store normalized results rather than the original tolerant input
- make public dynamics constructors fallible; keep unchecked constructors private

Acceptance:

- invalid quantities cannot construct a model
- every construction path stores identical normalized values
- no public unchecked constructor remains

### D03 — Exact coordinate/frame semantics

Primary issues: LNZ-H007.

Implementation:

- replace generic inertial Cartesian context with exact axes and units
- carry axes through preparation and response construction
- stop relabeling arbitrary inertial results as J2000
- initially reject non-J2000/ICRF rigid-body scenarios

Acceptance:

- ECLIPJ2000 translational output retains ECLIP axes
- ECLIP rigid-body input fails explicitly
- J2000 nominal output is unchanged

### D04 — Validated sampled series and one trajectory-span rule

Primary issues: LNZ-M025, LNZ-L009.

Implementation:

- create private-storage fallible sampled-series types with exact-length, finite, monotonic-time checks
- reject CR3BP truncation and SPICE/MGA mismatches
- make MGA lookup fallible
- move absolute-span logic to Trajectory

Acceptance:

- malformed sample series cannot be represented
- no panic, zero fabrication, or zip truncation remains
- all adapters use Trajectory::absolute_time_span

### D05 — SPICE batch transform and kernel-key correctness

Primary issues: LNZ-H017, LNZ-L013.

Implementation:

- apply a transform per epoch unless exact typed axes prove it constant
- validate cardinality at entry
- canonicalize kernel paths before lookup/insertion

Acceptance:

- rotating-frame multi-epoch oracle passes
- inertial constant-transform parity remains
- relative/absolute/symlink paths cannot double-load a kernel

### D06 — Zonal gravity in scenario axes

Primary issues: LNZ-H008.

Implementation:

- use the resolved scenario-to-body-fixed rotation
- remove the unqualified J2000 pole override
- retain pole construction only when source axes are explicit

Acceptance:

- J2000 and ECLIPJ2000 representations produce transform-equivalent physical acceleration

### D07 — Fallible atmosphere and shared relative flow

Primary issues: LNZ-H009, LNZ-H010.

Implementation:

- return a DensitySample with source/fallback provenance
- make fallback policy explicit
- propagate atmosphere failure through force/torque dynamics
- centralize (v_sc - v_body) - omega cross (r_sc - r_body)
- share body-state sampling between drag and aerodynamic torque

Acceptance:

- moving-atmosphere-body oracle passes
- force/torque use the same relative flow
- forbidden fallback errors; allowed fallback is reported
- legitimate near-vacuum samples remain distinguishable from failure

## 9. Access and coverage packages

These packages are intentionally serialized because they repeatedly touch analysis/access/grid.rs and analysis/coverage/grid.rs.

### A01 — Interval and access language

Primary issues: LNZ-M019.

Implementation:

- introduce EphemerisInterval, AccessPass, and AccessCharacterization
- derive duration from private bounds
- move interval algebra to a neutral module
- remove legacy coverage AccessWindow and ambiguous SurfacePoint names
- clear/recompute characterization after interval algebra

Acceptance:

- characterization is always within its interval
- algebraic property tests pass
- no stale TCA or duplicate interval loop remains

### A02 — Bounded validated analysis inputs

Primary issues: LNZ-H012, LNZ-M026, LNZ-M027.

Implementation:

- add SampleGrid, CoverageGridDimensions, AnalysisBudget, ValidatedAccessConfig, and validated SensorSpec
- use checked sample, cell, and total-work arithmetic
- enforce validation at every core/config/binding/Python entry
- reject invalid Python sensor construction before native work

Acceptance:

- exact limit and limit+1 tests
- overflow, NaN, zero, and unbounded-iteration tests
- no allocation occurs before validation

### A03 — One switching-window finder

Primary issues: LNZ-H011, LNZ-M018.

Implementation:

- centralize coarse scan, sign refinement, narrow-window probing, and characterization
- accept a fallible evaluator
- migrate access, access-grid, and relay callers
- never fabricate provider states

Acceptance:

- all callers find the same sub-sample windows
- provider failure returns an error
- TCA characterization is valid and fallible

### A04 — Coverage failures remain failures

Primary issues: LNZ-H013.

Implementation:

- remove NaN sentinels, error-to-empty conversion, and infrastructure unwrap fallbacks
- reserve empty result for completed no-coverage evaluation
- expose explicit partial-result diagnostics only if genuinely required

Acceptance:

- missing kernel/provider failure is distinct from zero coverage across core, config, and Python

### A05 — Proven conservative spatial culling

Primary issues: LNZ-H014.

Implementation:

- retain only proof-backed fast bounds
- center bounds on actual boresight intercept
- enclose rectangular corners
- return wrapped longitude ranges
- fall back to no cull when conservatism cannot be proven

Acceptance:

- culled and no-cull oracles agree for off-nadir, rectangular, polar, and antimeridian cases

### A06 — Sensor transforms, local bases, and footprint integrity

Primary issues: LNZ-H015, LNZ-H016, LNZ-M024.

Implementation:

- introduce fallible LocalOrbitalBasis
- use direction-named SensorToLvlh/LvlhToSensor transforms
- centralize exact FOV evaluation
- make FootprintSeriesRequest fallible and cardinality-safe
- append one optional value per output row

Acceptance:

- off-nadir footprint and grid agree
- transform round trip passes
- degenerate bases fail explicitly
- optional footprint columns are all-or-none and aligned

### A07 — Correct multi-satellite coverage union

Primary issues: LNZ-M017.

Implementation:

- accept validated series
- group equal epochs
- OR visibility across every satellite before advancing cell state
- delegate geometry to the corrected evaluator
- remove direct panic-prone indexing

Acceptance:

- simultaneous, overlapping, and disjoint union cases pass
- mismatched input fails without panic
- no zero-duration artifact pass remains

## 10. Public surface and maintenance packages

### S01 — Capability-bearing owned Context

Primary issues: LNZ-H006, LNZ-M011, LNZ-M012.

Depends on D01.

Implementation:

- replace leaked static registry snapshots with owned Arc-backed runtime context state
- expose explicit capability set
- make analytic backends reject unsupported operations
- expose explicit Context.analytic and Context.spice/from_environment construction
- remove cached independent catalog context
- resolve occluders through the supplied context
- make config catalog policy consume the same capabilities

Acceptance:

- no Box::leak
- custom bodies are visible consistently to scenario, simulation, and occlusion
- unsupported analytic frame/ephemeris operations fail before execution

### S02 — Python preflight and constructor consistency

Primary issues: LNZ-H018, LNZ-H019, LNZ-H020, LNZ-L003.

Implementation:

- export/enforce MAX_T_EVAL_POINTS before NumPy/list allocation
- validate every spacecraft-indexed map against one ID set
- reject simultaneous explicit propulsion and attitude RCS
- remove or derive stale IntegrationMethod vocabulary

Acceptance:

- invalid input fails before allocation/native invocation
- no map entry is silently ignored
- ambiguous propulsion fails explicitly
- public integration names match executable methods

### S03 — Run transport, ABI, and model parity

Primary issues: LNZ-M013, LNZ-M015.

Depends on K08, K09, and S02.

Implementation:

- use the complete K09 run record for CLI and Python serialization
- add explicit native ABI/capability version
- remove getattr empty/None compatibility fallbacks
- unify error translation
- align config/Python propagation and spacecraft capability profiles
- keep unified output requested-grid-only

Acceptance:

- CLI and Python serialize the same run facts
- stale extension fails import/version check
- typed state/frame metadata survives to_dict
- equivalent invalid calls raise the same public error class

### S04 — Executable catalog, strict schema, and nested diagnostics

Primary issues: LNZ-M014, LNZ-M029, LNZ-M032, LNZ-M033, LNZ-L005.

Depends on K11 and S01.

Implementation:

- model availability and backend requirements as executable policy
- enforce capability before handler dispatch
- implement output shaping or reject nondefault options
- deny unknown envelope/output fields
- preserve nested serde paths

Acceptance:

- catalog metadata predicts dispatch behavior
- ignored output options no longer exist
- unknown fields/version and nested errors carry exact paths

### S05A — Mechanical config comms split

Issues: none; prerequisite for safe behavioral migration.

Implementation:

- split operations/comms.rs into lowering, link budget, contacts, schedule, output, examples, and validation modules
- make no behavior or result changes
- freeze the comms hotspot against concurrent edits

Acceptance:

- config unit/golden/parity tests remain bit-identical
- public module surface is unchanged

### S05B — Canonical comms orchestration

Primary issues: LNZ-M016, LNZ-M030, LNZ-M031.

Depends on K08 and S04.

Implementation:

- make run and validate share Lowered request constructors
- keep comms as analysis over completed SimulationRun traces
- delete mirrored lowering/validation and direct propagation remnants
- keep transport, domain, execution, and output mapping in separate modules

Acceptance:

- one lowering path serves run and validate
- no direct propagation remains
- comms golden and CLI/Python parity pass unchanged except cited fixes

### S06A — Build watcher repair

Primary issues: LNZ-L011.

Implementation and acceptance:

- correct or remove the stale NRLMSIS rerun path
- verify the watched path exists
- keep this independent change in Wave 1

### S06B — Lint-policy closure

Primary issues: LNZ-L010.

Depends on every production package.

Implementation:

- remove module-wide inherited suppression lists
- apply narrowly scoped item-level exceptions only where a frozen numerical contract requires one
- document each remaining exception with its invariant
- do not regenerate scientific baselines to satisfy style lints

Acceptance:

- no broad module-level suppression remains
- a source-level gate proves every remaining allow is attached to one named item and carries an invariant/reason
- ordinary workspace compilation and package tests pass; Clippy remains excluded by the audit constraint

### N01 — Remove ambiguous norm2

Primary issues: LNZ-L006.

- migrate production callers to norm3
- delete the alias
- search gate proves no production norm2 reference

### N02 — Shared symmetric Gramian inversion

Primary issues: LNZ-L007.

- extract shared mechanics
- preserve caller-specific conditioning thresholds and arithmetic order
- compare wheel, MTQ/RCS, and CMG outputs against golden vectors

### N03 — Strategy-driven Lie-transform driver

Primary issues: LNZ-L008.

- extract one degree-by-degree driver
- pass center/full elimination policy as a strategy
- compare every coefficient, termination condition, and cleanup output

## 10A. Closure-wave mission packages

These packages were derived from the independent post-P02 static audit. P03,
P04, P05, P06, D09, D11, T01, T03, and A10 are complete. T02 is active on the
planning lock, with D10 and G01 running independently.

### P03 — Objective domain and time authority

Primary issues: LNZ-H042, LNZ-H043, LNZ-M040.

- replace raw objective scalar combinations with fallible invariant-bearing values
- make core, config, and Python call the same constructors
- share scenario/relative/ephemeris time normalization with propagation
- make recipe steps declare supported solver capabilities before dispatch

Acceptance: malformed values fail identically at every boundary; relative zero
maps to the scenario epoch; nondimensional physical planning fails explicitly;
`Analytical` never invokes SQP.

### P04 — Canonical planning result and postcondition authority

Primary issues: LNZ-H044 through LNZ-H047 and repeated-wave LNZ-H062 through
LNZ-H064.

- validate and enforce constraints during solve/result acceptance, never by truncation
- model objective satisfaction explicitly and stop sequences on unmet waits
- make primer refinement fallible and rebuild every result projection atomically
- gate element success on solver termination, finite/cardinal output, residuals, and replay
- reject non-elliptic/non-finite period geometry and nonpositive derived phasing periods before solver or command construction
- preserve the wrapped registered `model_spec` through typed dynamics adapters so factory-built models enter the same shared propagation context
- route solve, refinement, and replay propagation through one scenario time-axis normalizer so absolute planning epochs cannot enter scenario-relative models

Acceptance: canonical plan replay exactly reproduces steps and final state;
violating/unsatisfied/failed results are not executable successes; factory-built
typed adapters retain the catalog identity required by canonical replay; a
nonzero scenario epoch produces the exact same relative model-time history.

### P05 — Element intent and event-located recipe semantics

Primary issues: LNZ-H048, LNZ-H049, LNZ-M041, LNZ-M042.

- preserve or explicitly reject singular element targets and honor `ElementRepr`
- encode required apsis/node locations as executable preconditions
- make GVE seed construction fallible with one shared orbital-basis value
- share MGA availability with executable dispatch

Acceptance: no target is silently dropped, no literal-axis/zero-time recovery
enters an optimizer, and replay verifies every requested element/plane.

### T01 — Canonical mission scan authority

Primary issues: LNZ-H050, LNZ-H051.

- generate departure states with canonical propagation and arrivals with exact body queries
- delete rigid-rotation/index-clamping scan authority
- represent a missing feasible porkchop cell explicitly

Acceptance: eccentric and degenerate-state oracles distinguish canonical
propagation from the deleted approximation; no infeasible scan indexes cell zero.

### T02 — Encounter and plan-replay integration

Primary issues: LNZ-H052 through LNZ-H054. Depends on P04.

- retain exact selected departure/arrival epochs and target state
- derive final state by replaying every Lambert command including arrival matching
- introduce one encounter target for flyby, insertion, and capture semantics

Acceptance: selected epochs survive planning; plan replay equals final state;
periapsis/B-plane/capture inputs materially govern the solved encounter.

### T03 — Atomic porkchop selection result

Primary issue: LNZ-M043. Depends on T01's `BestCell` value.

- store one private `Option<BestCell>` in `LambertPorkchopSolution`
- derive index, C3, arrival-v-infinity, TOF, and epoch properties from that value
- keep config, native binding, and Python output as read-only projections

Acceptance: mixed-present best-cell fields are unrepresentable and no adapter
reconstructs or independently synchronizes selection state.

### D09 — Fallible Keplerian ephemeris

Primary issue: LNZ-H055.

- validate conic elements and sign/parabolic regimes at construction
- propagate anomaly/root failures and enforce residual tolerance
- reject non-finite propagated states before registry or planning use

### P06 — Fallible finite guidance and thrust

Primary issue: LNZ-H056.

- validate built-in direction/throttle values at construction
- make extensible guidance evaluation fallible
- propagate propulsion force and mass-flow failures without clamping/zero substitution

Acceptance: invalid throttle, zero direction, and provider failures produce typed
errors and never a successful altered-thrust trajectory.

### O01 — Fallible QP and SQP subproblem authority

Primary issue: LNZ-H057. Runs after P04 so the element-result gate is stable.

- validate QP dimensions and every finite numeric input before matrix assembly
- make KKT, multiplier, and active-set convergence residual-checked and fallible
- terminate SQP with numerical failure when its QP subproblem fails

Acceptance: singular, infeasible, malformed, non-finite, or unconverged QPs
cannot return a fabricated zero step or unconditional success.

### O02 — Global optimizer and MGA failure authority

Primary issues: LNZ-H070, LNZ-H071, and LNZ-H072. Runs after O01 and T02 so
the local-solver and transfer-result contracts are stable.

- validate DE bounds, options, population dimensions, allocation arithmetic,
  and every objective evaluation without clamping or silently growing invalid
  caller input
- validate MBH options/problem shape and accept only converged, exact-dimension,
  finite inner results with the declared constraint cardinality
- prevent MGA from reconstructing candidates from failed DE/SQP/MBH output and
  represent optimizer convergence separately from physical trajectory feasibility

Acceptance: no global optimizer or MGA path exposes a candidate from malformed,
non-finite, or unconverged solver output, and no feasibility flag is relabeled as
solver convergence.

### R01 — Fail-closed RPO safety margins

Primary issue: LNZ-H073. Runs after P07 stabilizes the shared event-result
contract.

- make raw and prepared condition margins return finite fallible values
- reject malformed conditions plus non-finite time, relative state, and computed
  margins before crossing detection or policy routing
- make boundary evaluation atomic so failure cannot mutate latches, prior margins,
  telemetry, or Abort/Terminate state

Acceptance: invalid safety evaluation aborts with provenance and can never become
an infinite/NaN always-safe margin or a partially committed monitor step.

### E01 — Content-identified environment coefficient sources

Primary issues: LNZ-H074 and LNZ-M044. Runs after G01's coefficient-table
invariants are stable.

- bind gravity and IGRF cache entries to immutable content-aware source identity,
  not a mutable canonical path alone
- share one validated source snapshot across gravity truncation projections instead
  of reopening and reparsing the complete source for each degree/order pair
- centralize successful-only bounded cache policy while preserving numerical values
  and explicit cache diagnostics

Acceptance: replacing a coefficient file at the same path cannot return stale
physics, concurrent loads agree on one snapshot, and multiple truncations do not
repeat full-file I/O/parsing.

### C11 — Fallible comms solar-generation authority

Primary issue: LNZ-H075. Runs after frame/provider contracts are stable and
must preserve the frozen P0-P10 power plan.

- validate solar geometry through a fallible service-boundary operation before
  invoking the existing C7 EnergyBalance helper
- reject non-finite geometry, degenerate Sun range, and undefined LVLH basis
  before constructing the power series or entering the battery march
- preserve successful zero generation only for explicit eclipse and non-illuminated
  array incidence
- preserve the existing `solar_input_w` signature, formula, valid-input bits, and
  C7 goldens exactly; C11 must not preempt the separate serial power-domain plan

Acceptance: invalid geometry produces no battery/telemetry output and can never be
indistinguishable from a physically dark or back-facing solar array, while the
frozen EnergyBalance tier remains bit-identical.

### C12 — Fallible finite comms-link evaluation authority

Primary issue: LNZ-H080. Runs in parallel with C11 because it excludes the
comms power files and preserves the frozen C1/C3/C9/C10 valid-input chain.

- replace raw executable `LinkSample` construction with one invariant-bearing,
  fallible value requiring positive finite range, finite in-domain pointing
  angles, and finite nonnegative atmospheric loss
- make pointing reject invalid/non-unit attitude and degenerate/non-finite line
  of sight instead of substituting PI, which can select a plausible tabulated
  side lobe
- make gain, FSPL, full budget breakdown, margin, and switching evaluation
  fallible and finite on success, including overflow from extreme finite pattern
  specifications
- propagate failure through link analysis, contacts, crosslinks, link closure,
  modem, relay, bindings, and transport before partial output is published
- preserve every valid C1/C3/C9/C10 operation and output bit exactly

Acceptance: malformed link geometry or arithmetic cannot become NaN/infinite
telemetry, a false-closing margin, a plausible PI pointing sample, or an access
window; all successful link outputs are finite and valid-input goldens remain
bit-identical.

### T04 — Exact GTOP flyby-frame authority

Primary issue: LNZ-H076. Runs after O02's MGA result contract is stable.

- require finite non-collinear incoming v-infinity and body-velocity directions
- propagate undefined transverse geometry as typed failure/infeasibility
- delete the generic inertial B-plane fallback from the body-velocity-tied GTOP path

Acceptance: collinear encounter geometry cannot silently select a different
reference plane or produce an executable flyby candidate.

### N04 — Residual-checked CR3BP eigensystem authority

Primary issues: LNZ-H077, LNZ-H078, and LNZ-H079.

- preserve one eigenpair permutation through sorting and validate every finite
  normalized pair against a scale-aware residual
- make incomplete/non-finite Floquet reciprocal-pair analysis a typed failure
  instead of padding successful diagnostics with NaNs
- require the exact requested stable/unstable manifold eigenvector and reject
  zero, non-finite, unavailable, or degenerate transported directions

Acceptance: continuation and manifold APIs cannot return mismatched eigenpairs,
NaN stability payloads, an alternate eigenvector, or an unperturbed branch as
successful science output.

### P08 — Delete the speculative duplicate maneuver optimizer

Primary issue: LNZ-M045. Runs after O02.

- delete the callerless future-only `dynamics/maneuvers/optimizer.rs` module
- remove the test that preserves its crate-private exposure
- keep executable maneuver optimization solely behind the validated mission
  objective/planning authority until a concrete caller and contract are added

Acceptance: no unused alternate optimizer can construct a maneuver plan from an
unchecked solver result, and production source has one executable planning path.

### D10 — Exact frame-series epoch authority

Primary issue: LNZ-H058. Runs after A10 because ground-track code overlaps.

- require explicit finite strictly increasing epochs for every trajectory and reference series
- interpolate only inside the closed source interval with exact cardinality checks
- make finite-difference geometry fallible for missing, mismatched, or duplicate epochs

Acceptance: relative, local-orbital, body-fixed, and ground-track transforms
never index-resample positions or fabricate references, time grids, velocities,
or rotation rates.

### D11 — Continuous sampled-rotation authority

Primary issue: LNZ-H059.

- represent validated sampled rotations in an SO(3)-appropriate form
- interpolate continuously on SO(3), preserving inverse consistency
- reject non-finite and out-of-coverage queries through every force/torque caller

Acceptance: component-wise matrix interpolation, endpoint clamping, and
Gram-Schmidt identity-axis recovery are absent from executable rotation paths.

### P07 — Complete event metadata and refinement

Primary issue: LNZ-H060. Runs after P04's wait-event result contract.

- require every event hit to carry one finite refined epoch and exact finite state
- propagate bracketing and root-refinement failure with locator provenance
- build coast arrival and event records only from the validated event value

Acceptance: no event path substitutes NaN, empty/final state, requested target
time, or a bracket endpoint for missing/refinement-failed metadata.

### D12 — Validated space-weather series

Primary issue: LNZ-H061.

- make constant and time-series weather invariant-bearing private values
- validate cardinality, monotonic finite epochs, finite physical samples, and query interval
- route NRLMSIS configuration/backend construction through the same value
- keep raw calculation, state, table, and utility modules private behind the
  validated `MsisModel` facade

Acceptance: malformed or out-of-coverage weather is a typed error; generic
F10.7/AP values and endpoint samples are never silent recovery policies, and
the raw evaluator is not publicly addressable.

### D13 — Authoritative ephemeris CR3BP mass ratio

Primary issue: LNZ-H065. Runs after D10 because both touch the CR3BP frame
engine.

- resolve both declared bodies through the body registry
- derive the finite physical mass ratio from their validated gravitational parameters
- reject missing bodies or invalid ratios before any ephemeris frame transform

Acceptance: no ephemeris transform silently assumes an equal-mass system;
registered unequal-mass pairs use their exact ratio and unregistered pairs fail.

### G01 — Strict bounded spherical-harmonic data

Primary issues: LNZ-H066 and LNZ-H067. Independent of active planning/frame
locks.

- parse every data-like coefficient row strictly with file and line provenance
- construct one private finite unique complete coefficient table before caching
- validate degree/order and checked allocation work in one shared truncation value
- route scenario, config, native/Python, loader, builder, and evaluator through it

Acceptance: malformed, duplicate, missing, non-finite, or out-of-range gravity
data never becomes a zero coefficient; hostile dimensions fail before allocation
and order is never silently clamped.

### D14 — Atomic fallible perturbation evaluation

Primary issue: LNZ-H068. Runs after D10 releases overlapping environment files.

- encode each configured component's required state layout at construction
- return one fallible finite acceleration/mass-derivative/provenance sample
- reject missing mass, short/non-finite state, singular geometry, and failed providers
- distinguish explicit physical zero force from evaluation failure

Acceptance: configured gravity, drag, or SRP cannot disappear while base or
sibling acceleration continues; composition commits one complete finite sample.

### D15 — Complete fallible force/torque diagnostics

Primary issue: LNZ-H069. Runs after D14 and P04 because diagnostic traits and
adapter delegation overlap those packages.

- make acceleration and torque diagnostic providers/collectors fallible
- require exact finite time/state rows and exact declared/emitted term identity
- reject unknown, duplicate, missing, ragged, or non-finite diagnostic values
- abort requested diagnostics atomically with term/time provenance

Acceptance: a failed configured force/torque cannot be reported as a zero term
or omitted while partial sibling diagnostics are returned.

## 10.1 Repeated-wave architecture packages

### K12 — Remove impossible generic component state

Primary issue: LNZ-M048. First package in the new kernel lane.

- delete the generic `ComponentState` tag, payload, port, readers, writers, and
  public `SimulationRun` query
- retain the closed `ComponentOutput` family, authoritative object state, and
  provenance-bearing state records
- migrate/delete test-only generic writers rather than adding a production
  component solely to keep the schema alive

Acceptance: `canonical_simulation_schema_has_no_unreachable_numeric_component_state_variant`
proves the public schema contains only values a built-in component can emit.

### K13 — Delete non-executable kernel vocabulary

Primary issue: LNZ-L014. Runs after K12 under `LOCK-KERNEL-CLOSED-SCHEMA`.

- delete `TraceSample`/`TraceSink` and the Trace component/phase/channel variants
- delete `ComponentCadence::Finalize`; consuming component finalization remains
  the one executable lifecycle authority
- migrate test scaffolding to executable built-in vocabulary

Acceptance: `kernel_vocabulary_contains_only_executable_component_kinds_phases_channels_and_cadences`.

### F01 — Delete the legacy frame execution facade

Primary issue: LNZ-M046. First package in the new frame lane.

- delete the dead batch/provider-bundle execution service, `FrameService::execute`,
  `FrameResult`, and the transform half of the engine trait/registry
- delete duplicate request-vector and single-acceleration wrappers
- retain live basis/local-orbital math, batch acceleration reframing, and
  `FrameTransformService`

Acceptance: `legacy_frame_execution_facade_is_deleted_while_frame_basis_and_canonical_transform_remain_executable`
plus the frame-vector, LVLH, and canonical transform regressions.

### A11 — One resolved ground-track/terminator route

Primary issue: LNZ-M051. Runs after F01 in the same frame lane.

- delete dead `FrameBundle`/ECLIP ground-track and terminator entry points,
  helpers, imports, and tests
- retain `GroundTrackService::from_body_fixed` and context-resolved terminator
  execution as the sole authorities
- delete `rotation_between_batch` if it becomes callerless

Acceptance: `groundtrack_and_terminator_have_one_resolved_environment_execution_path`.

### A12 — Fallible terminator geometry

Primary issue: LNZ-M052. Runs after A11 because both edit `terminator.rs`.

- make the body-to-Sun geometry helper fallible
- reject non-finite or near-zero direction, including a self-Sun reference
- propagate failure before any plausible coordinate or empty curve is returned

Acceptance: `terminator_rejects_zero_or_nonfinite_body_to_sun_direction`.

### D16 — Executable torque-diagnostics transport

Primary issue: LNZ-M049. Runs after K12 and before D17/P10.

- add an explicit production request option for rigid-body torque diagnostics
- route the request through the prepared rigid-body provider and existing
  fallible atomic collector
- expose a finite exact-cardinality response through native/config/Python
  transport without changing acceleration-diagnostic semantics

Acceptance: `requested_rigid_body_torque_diagnostics_reach_production_response_and_provider_failure_aborts_atomically`.

### D17 — Fallible in-range ephemeris authority

Primary issue: LNZ-H082. First package in the event/finite-burn lane.

- make prepared event body position, velocity, and state reads fallible and use
  the provider's checked `try_*` accessors
- propagate failure through dominant-body selection, closest approach, SOI,
  eclipse, and event root search
- migrate every remaining interval-bounded production consumer, then
  delete/privatize the legacy clamping accessors

Acceptance: `event_ephemeris_outside_prepared_coverage_is_error_not_endpoint_clamp`
and `single_position_sample_cannot_supply_event_velocity`.

### P10 — Request-bounded finite-burn execution

Primary issue: LNZ-H081. Runs after D17 under `LOCK-EVENT-EPHEMERIS`.

- pass the requested propagation deadline into `FiniteBurnExecutor`
- bound fixed, event, and depletion duration resolution by that deadline
- distinguish completed event/depletion from deadline-truncated/unresolved burns
  and never substitute an internal search horizon as a physical end
- prevent command outcomes, trajectory samples, or fuel accounting after the
  requested end

Acceptance: `finite_burn_never_advances_past_requested_propagation_end` and
`until_depletion_without_crossing_is_not_a_successful_one_year_burn`.

### N05 — Only live Hamiltonian recurrences

Primary issue: LNZ-M050. Independent.

- make the live recurrence builder return only T
- delete R and the callerless Lindstedt-Poincare RHS branch
- preserve all normal-form coefficient bits and public CR3BP behavior

Acceptance: `cr3bp_hamiltonian_assembly_builds_only_recurrences_consumed_by_normal_form`
plus coefficient bit-goldens.

### N06 — Finite CR3BP equilibrium and stable state transport

Primary issues: LNZ-H083 and LNZ-M055. Independent of active frame,
propagation-diagnostics, and continuation files.

- retain valid tiny-mass-ratio equilibrium positions while representing failed
  local-mode construction as typed absence or propagate a typed error
- guarantee every successful public mode value is finite
- replace Rust `Debug` time/frame strings in all CR3BP state outputs with the
  repository's explicit stable time, frame, and state-layout wire vocabulary

Acceptance: `libration_point_mode_failure_is_typed_absence_or_error_never_nan_success`
and `cr3bp_state_outputs_use_explicit_stable_time_frame_and_layout_wire_tags`.

### N07 — Authoritative continuation convergence result

Primary issue: LNZ-H085. Independent.

- carry the accepted corrector outcome into each continuation point/result
- delete the predictor-distance versus residual-norm convergence heuristic
- expose an explicit result termination/convergence contract through JSON and
  NDJSON without relabeling accepted corrected members

Acceptance: `accepted_continuation_points_preserve_corrector_convergence_without_delta_vs_residual_heuristic`.

### P14 — Valid section-event and correction domains

Primary issue: LNZ-H084. Runs after D17 and P10.

- validate surface dimensions, component indices, finite targets/radii,
  direction vocabulary, correction projections, and finite offsets at
  construction/lowering boundaries
- make indexed event/projection evaluation unreachable for malformed input
- retain fallible event-search behavior and prove invalid public requests can
  never panic after a crossing

Acceptance: `malformed_surface_or_projection_is_rejected_before_event_evaluation_and_cannot_panic`.

### N08 — Minimal Hamiltonian runtime identity

Primary issue: LNZ-L017. Runs after N05 and is parallel-safe with P14/D18.

- delete the ignored heap-allocated Hamiltonian label and configurable-label seam
- retain one construction path from validated polynomial runtime data
- preserve the exact static model identity and canonical RHS/coefficient bits

Acceptance: `hamiltonian_runtime_has_one_static_identity_and_preserves_rhs_bits`.

### D18 — Consumed perturbation providers only

Primary issue: LNZ-L018. Runs after D14-D17 and is parallel-safe with P14/N08.

- remove the unread central-body-rotation field from `PerturbationProviders`
- stop the unconditional `Arc` clone/refcount churn during perturbation construction
- preserve force/torque construction, dependency diagnostics, and evaluation behavior

Acceptance: `perturbation_provider_bundle_contains_only_consumed_dependencies`.

### S06C — Final warning/dead-code hygiene

Primary issue: LNZ-L019. Runs after P14, N08, and D18.

- delete or test-gate only symbols proven to have no production callers
- delete the raw panic-capable CR3BP variational RHS bypass in favor of typed `Cr3bpVariational`
- retain the live typed/facet provider, kernel state, and simulation query authorities
- require a warning-clean native-core library check without invoking Clippy

Acceptance: `cargo check -p native-core --lib` emits no warnings, the frozen
callerless-symbol scan is empty, and affected focused tests remain unchanged.

### S06D — Native-binding warning closure

Primary issue: LNZ-L020. Runs after the native-core warning pass.

- delete the callerless `parse_matrix_rows_2d` helper and its self-only test
- retain `parse_matrix_2d_flat` and its dimension-constrained variants as the
  single NumPy matrix-validation authority
- require a warning-clean native-python production library build

Acceptance: the deleted symbol has no source match and
`cargo rustc -p native-python --lib -- -D warnings` passes without Clippy.

### N09 — Delete unsafe callerless interpolation authority

Primary issue: LNZ-H086. Independent.

- delete callerless scalar/vector/matrix point and batch interpolation helpers
  that clamp, fabricate zeros, or assume parallel-array cardinality
- delete callerless matrix orthonormalization that substitutes canonical axes
- retain live validated trajectory/frame interpolation and rotation sampling

Acceptance: `unsafe_callerless_interpolation_authority_is_absent` plus native
core library/test checks and source deletion scans.

### N10 — Preserve center-manifold seeding intent

Primary issue: LNZ-M056. Independent of P15.

- validate an explicit `SingleAxis` against the selected section plane
- return a typed error for an incompatible axis before map preparation
- delete the first-axis substitution rule

Acceptance: `incompatible_center_manifold_single_axis_is_rejected_not_rewritten`.

### P15 — Bounded synodic section detection

Primary issue: LNZ-M057. Runs after P14.

- define and enforce explicit subdivision and Newton-iteration maxima
- reject oversized budgets before evaluating trajectory events
- apply `max_hits_per_trajectory` while scanning/refining so candidate storage
  cannot grow past the caller's bound

Acceptance: `synodic_detection_rejects_unbounded_work_before_trajectory_scan` and
`segment_refinement_obeys_hit_limit_during_candidate_collection`.

### S06E — Delete speculative dead-code seams

Primary issue: LNZ-L021. Runs after S06D.

- delete callerless `BurnFrame::to_core`
- delete callerless `reduced_state_from_full`
- remove their dead-code suppressions while retaining live authorities

Acceptance: both symbols and suppressions are absent and focused binding and
center-manifold tests pass.

### S07 — Presence-based Python defaults

Primary issue: LNZ-L022. Runs after P14.

- default optional simulation maps/sequences/config only when the value is None
- apply the same rule to coverage-grid and CR3BP optional config objects
- prove explicit falsy wrong-typed values are rejected rather than ignored

Acceptance: `test_optional_defaults_apply_only_to_none` across simulation,
coverage, and CR3BP facade regressions.

### N11 — Representable analysis-grid endpoint normalization

Primary issue: LNZ-M058. Discovered by the final workspace integration gate.

- normalize the one excess interval caused when an integral duration/step
  quotient rounds just above its integer
- perform that normalization before the sample-count resource ceiling
- preserve strict rejection of genuinely duplicate, sub-ULP epochs

Acceptance: `sample_grid_snaps_near_integral_ratio_without_duplicate_endpoint`
and the assess-payload coupled-truth access integration regression.

### K14 — Prepared runtime owns tick-zero truth

Primary issue: LNZ-H087. Discovered by the final workspace integration gate.

- seed tick-zero `ObjectState` from the exact prepared lane runtime state
- do not preserve a caller row merely because its flat dimension is unchanged
- require tick-zero object truth and trajectory projection to remain bit-exact

Acceptance:
`runtime_canonical_initial_state_is_single_tick_zero_object_and_projection_authority`
and the ADCS M5 closed-loop integration suite.

### T05/T06/S09/S13 — Bounded, finite, intent-preserving transfers

Primary issues: LNZ-H088, LNZ-H095, LNZ-H101, LNZ-M060. Serialized in that
order under the transfer-work lock.

- enforce one checked budget across every transfer grid, sample set, solver
  product, enumeration depth, and materialized result count
- validate every successful Lambert result before downstream use
- prevent Python caches from surviving Context mutation
- default only on absence and preserve explicit empty candidates/bounds and
  canonical native metadata

Acceptance: exact limit/max+1/overflow/pre-call budget tests, finite Lambert
result tests, context-mutation cache invalidation, and transfer presence/parity
regressions across core, config, bindings, and Python.

### N12 — Bounded CR3BP grids and exact integrator semantics

Primary issues: LNZ-H089 and LNZ-H090.

- derive checked family, seed, branch, and aggregate sample work before grids
- reject floating steps that cannot advance
- make `propagation_steps` bound real work or delete it
- execute only the exact supported integrator/order requested

Acceptance: `cr3bp_work_budget_rejects_unbounded_or_nonprogressing_grids_before_allocation`
and `manifold_integrator_selection_never_substitutes_algorithms`.

### N13/N14/N15 — Bounded polynomial and symplectic runtime

Primary issues: LNZ-H091, LNZ-H092, and LNZ-H097. Serialized in that order.

- validate normal-form degree and checked monomial work before index tables
- route every polynomial constructor through one six-variable, finite,
  exact-cardinality, valid-exponent layout boundary
- bound symplectic order and recursively derived stage work before allocation
  or Hamiltonian evaluation

Acceptance: the three issue-specific planned high-severity oracles in the
regression manifest plus focused normal-form/polynomial/integrator suites.

### P16 — Atomic, fallible orbital-event geometry

Primary issues: LNZ-H093 and LNZ-H094.

- prepare one body/frame/provider/GM aggregate for the whole event search
- reject undefined radius, angular momentum/anomaly, and coincident geometry
- never fabricate zero event functions for undefined geometry

Acceptance: `orbital_event_frame_binds_body_state_and_gm_for_entire_search`
and `undefined_orbital_event_geometry_is_error_and_never_a_root`.

### O04/O05 — Bounded optimization callbacks and hopping

Primary issues: LNZ-H096 and LNZ-H098. File-disjoint.

- validate objective and every equality/inequality callback result for exact
  cardinality and finiteness on every evaluation
- add absolute MBH hop/evaluation limits that do not reset on improvement

Acceptance: malformed SQP callbacks return typed failure without panic; an
always-improving MBH stub terminates exactly at its budget with the best result.

### S08/P17 — Bounded constellation and planning dimensions

Primary issues: LNZ-H099 and LNZ-H100. File-disjoint.

- make CGT/RGT sizing fallible for invalid physics/counts and cap derived rows
- use checked constellation scaling products
- cap element-targeting burn and derived optimizer dimensions before allocation

Acceptance: exact limit/max+1/overflow tests at core and public adapters.

### K15/S10/S11/S12 — Shared execution-resource contracts

Primary issues: LNZ-H102, LNZ-H103, LNZ-H104, and LNZ-M059.

- bound aggregate simulation lanes/components/ticks/output scalars
- share comms batch-shape validation before PyO3 Cartesian materialization
- bound trajectory target samples and sample-by-dimension output work
- use one zero-rejecting, explicitly bounded `ParallelismLimit` across
  simulation, coverage, and comms and cap effective threads by work items

Acceptance: exact limit/max+1/overflow tests prove rejection before downstream
adapters, allocation, interpolation, cloning, or thread-pool construction.

### S14 — Remove phantom/falsy Python semantics

Primary issues: LNZ-L023 and LNZ-L024. Runs after S12.

- delete `CR3BPSearchConfig.n_workers` unless it is transported through the
  shared parallelism contract
- make `compare_reports` default only missing/None values and type-check every
  present field

Acceptance: the phantom option is absent or observable at native construction;
missing/None/empty and falsy-wrong report cases are distinguished.

### P09 — Delete canonical-plane impulsive planners

Primary issue: LNZ-M047. Independent.

- delete the callerless Hohmann, bi-elliptic, plane-change, and two-impulse
  Lambert helper module
- migrate/delete its tests against the context-aware objective transfer solvers
- retain canonical plan replay as execution authority

Acceptance: `legacy_canonical_plane_impulsive_planners_are_absent_and_objective_solvers_remain_authoritative`.

### P11 — Executable recipe vocabulary only

Primary issue: LNZ-L015. Independent.

- delete unread per-step constraints
- delete unconstructible `AnalyticalPlaneChange` and `Scan` variants and their
  planner arms, including the successful empty Scan no-op
- retain only recipe steps with a construction and execution path

Acceptance: `recipe_steps_are_constructible_executable_and_never_successful_noops`.

### P12 — One objective N-body model factory

Primary issue: LNZ-M054. Independent.

- delete the callerless table-intersection/regridding factory and its divergent
  clamping/capping policy
- use `PlanningContext::build_nbody_model` as the sole prepared-environment
  authority and move any valuable test to that path

Acceptance: `objective_nbody_models_are_built_only_from_prepared_environment_authority`.

### P13 — Resolved shared propagation context

Primary issue: LNZ-L016. Independent.

- delete `SharedPropagationContext::ModelOnly` and `from_registered_model`
- make the environment invariant explicit and simplify optional branches
- retain the scenario-resolved primer/planner path

Acceptance: `production_shared_propagation_context_always_carries_resolved_environment`.

### O03 — Optional named-MGA optimum

Primary issue: LNZ-M053. Independent after O02.

- change public `best_dv` to `Option<f64>` across core, config, native bindings,
  Python dictionaries/getters, and serialization
- require `None` exactly when there is no feasible solution and validate
  consistency with solutions/convergence
- keep internal infinity sentinels private to objective evaluation

Acceptance: `nonconverged_named_mga_has_absent_best_dv_and_no_nonfinite_public_fields`.

## 10.2 Post-closure architecture waves

The final 44 findings are architectural closure work, not isolated cleanup. They
are grouped by authority boundary so parallel owners do not recreate a second
kernel, environment, maneuver, or output truth.

| Wave | Primary contracts | Audit IDs | Dependency |
| --- | --- | --- | --- |
| A — run-scoped environment | exact demand union, force/provider separation, validation-before-resolution, one shared provider charge, narrow `ProviderWorldQuery` | LNZ-H105 through LNZ-H109, LNZ-M077, LNZ-L025, LNZ-L026 | first; freezes the environment-demand and provider-world contracts consumed by B and C |
| B — resource and output truth | complete retained/transport peaks, incremental dense rows, typed descriptors, schema v3, projection-aware config/CLI output, truthful diagnostics, lazy NDJSON | LNZ-H110 through LNZ-H112, LNZ-M061, LNZ-M062, LNZ-M067 through LNZ-M070, LNZ-M073, LNZ-M074, LNZ-L027 | follows A for lane/environment resource shapes; projection work follows typed accounting |
| C — one maneuver authority | one incremental execution engine, causal events, correct reset semantics, burn/event/trajectory work bounds, physical delta-v, preflight authority conflict, complete DTO | LNZ-H113, LNZ-H118 through LNZ-H124, LNZ-M075, LNZ-L028 | follows A; may run beside B, but final budget assertions consume B's resource vocabulary |
| D — fail-closed runtime surfaces | fallible atmosphere/spin/mu/MEKF/magnetic/eclipse truth, canonical names/errors/FSW/SOI, solver and ABI metadata, parser and sampling-authority deletion | LNZ-H114 through LNZ-H117, LNZ-H125, LNZ-M063 through LNZ-M066, LNZ-M071, LNZ-M072, LNZ-M076, LNZ-M078, LNZ-M079 | file-disjoint from C; H125 follows A's provider contract while the rest can run in parallel |

Merge barrier: A closes before any competing environment representation may
land. B and C then converge on the same typed resource descriptors. D may merge
in parallel except for H125, whose consumer propagation is reviewed against
the final `ProviderWorldQuery` boundary. G00 final runs only after all four
waves are reconciled in both JSON ledgers and this validation matrix.

## 10.3 Final residual wave

The last static pass found six narrow but credible boundary violations. Their
files and responsibilities are disjoint, so they may run in parallel without
reopening the unified-kernel ownership decisions.

| Package | Issue | Acceptance contract | Dependency |
| --- | --- | --- | --- |
| D20 | LNZ-H126 | inspect scripted expressions for reads of `y[16]..y[18]`; require magnetic environment truth exactly when read and fail runtime evaluation if the required input is absent | follows D19 magnetic/eclipsing fallibility |
| S15 | LNZ-M080 | accept CR3BP NumPy state geometry only at exact cardinality 3 or 6 and center-manifold lift points only at exact cardinality 2 | independent native-binding cardinality lock |
| C13 | LNZ-M081 | keep raw RF formulas private behind fallible `RfPropagationModel` evaluation and propagate consumer errors before windows or telemetry | independent comms/RF lock |
| O06 | LNZ-M082 | make optimization adapters fallible and preserve initial-shape, option-validation, and work-budget failures unchanged | independent optimization lock |
| R02 | LNZ-L029 | delete dead glideslope activation/rate storage while retaining the derived immutable guidance geometry | independent RPO lock |
| S16 | LNZ-L030 | preserve legitimate absent porkchop best metrics while raising on every non-finite native value | follows K17 schema-v3 projection and output truth |

All six packages may be implemented concurrently. The only ordering edges are
D19 to D20 and K17 to S16. Ledger closure records implementation evidence and
keeps any still-running targeted root rerun explicit; G00 final owns the
combined test result.

## 11. Issue ownership ledger

Every audit ID has exactly one primary owner.

| Package | Count | Audit IDs |
| --- | ---: | --- |
| K01 | 1 | LNZ-M006 |
| K02 | 1 | LNZ-M005 |
| K03 | 3 | LNZ-M004, LNZ-M008, LNZ-L001 |
| K04 | 2 | LNZ-H001, LNZ-M007 |
| K05 | 3 | LNZ-M002, LNZ-M009, LNZ-L004 |
| K06 | 2 | LNZ-H003, LNZ-L002 |
| K07 | 2 | LNZ-H002, LNZ-M001 |
| K08 | 2 | LNZ-H004, LNZ-L012 |
| K09 | 1 | LNZ-H005 |
| K10 | 1 | LNZ-M010 |
| K11 | 1 | LNZ-M003 |
| D01 | 2 | LNZ-H021, LNZ-M020 |
| D02 | 3 | LNZ-M021, LNZ-M022, LNZ-M023 |
| D03 | 1 | LNZ-H007 |
| D04 | 3 | LNZ-H025, LNZ-M025, LNZ-L009 |
| D05 | 3 | LNZ-H017, LNZ-H033, LNZ-L013 |
| D06 | 1 | LNZ-H008 |
| D07 | 2 | LNZ-H009, LNZ-H010 |
| A01 | 1 | LNZ-M019 |
| A02 | 4 | LNZ-H012, LNZ-H022, LNZ-M026, LNZ-M027 |
| A03 | 2 | LNZ-H011, LNZ-M018 |
| A04 | 2 | LNZ-H013, LNZ-H023 |
| A05 | 1 | LNZ-H014 |
| A06 | 5 | LNZ-H015, LNZ-H016, LNZ-M024, LNZ-M028, LNZ-M034 |
| A07 | 1 | LNZ-M017 |
| S01 | 5 | LNZ-H006, LNZ-H026, LNZ-H032, LNZ-M011, LNZ-M012 |
| S02 | 4 | LNZ-H018, LNZ-H019, LNZ-H020, LNZ-L003 |
| S03 | 2 | LNZ-M013, LNZ-M015 |
| S04 | 5 | LNZ-M014, LNZ-M029, LNZ-M032, LNZ-M033, LNZ-L005 |
| S05B | 3 | LNZ-M016, LNZ-M030, LNZ-M031 |
| S06A | 1 | LNZ-L011 |
| S06B | 1 | LNZ-L010 |
| N01 | 1 | LNZ-L006 |
| N02 | 1 | LNZ-L007 |
| N03 | 1 | LNZ-L008 |
| P01 | 1 | LNZ-H024 |
| A08 | 3 | LNZ-H027, LNZ-H028, LNZ-H031 |
| A09 | 2 | LNZ-H029, LNZ-H030 |
| A10 | 1 | LNZ-H035 |
| D08 | 1 | LNZ-H034 |
| P02 | 3 | LNZ-H036, LNZ-H037, LNZ-H038 |
| K09S | 4 | LNZ-H041, LNZ-M035, LNZ-M036, LNZ-M037 |
| K09T | 4 | LNZ-H039, LNZ-H040, LNZ-M038, LNZ-M039 |
| P03 | 3 | LNZ-H042, LNZ-H043, LNZ-M040 |
| P04 | 7 | LNZ-H044, LNZ-H045, LNZ-H046, LNZ-H047, LNZ-H062, LNZ-H063, LNZ-H064 |
| P05 | 4 | LNZ-H048, LNZ-H049, LNZ-M041, LNZ-M042 |
| T01 | 2 | LNZ-H050, LNZ-H051 |
| T02 | 3 | LNZ-H052, LNZ-H053, LNZ-H054 |
| D09 | 1 | LNZ-H055 |
| P06 | 1 | LNZ-H056 |
| T03 | 1 | LNZ-M043 |
| O01 | 1 | LNZ-H057 |
| D10 | 1 | LNZ-H058 |
| D11 | 1 | LNZ-H059 |
| P07 | 1 | LNZ-H060 |
| D12 | 1 | LNZ-H061 |
| D13 | 1 | LNZ-H065 |
| G01 | 2 | LNZ-H066, LNZ-H067 |
| D14 | 1 | LNZ-H068 |
| D15 | 1 | LNZ-H069 |
| O02 | 3 | LNZ-H070, LNZ-H071, LNZ-H072 |
| R01 | 1 | LNZ-H073 |
| E01 | 2 | LNZ-H074, LNZ-M044 |
| C11 | 1 | LNZ-H075 |
| C12 | 1 | LNZ-H080 |
| T04 | 1 | LNZ-H076 |
| N04 | 3 | LNZ-H077, LNZ-H078, LNZ-H079 |
| P08 | 1 | LNZ-M045 |
| K12 | 1 | LNZ-M048 |
| K13 | 1 | LNZ-L014 |
| F01 | 1 | LNZ-M046 |
| A11 | 1 | LNZ-M051 |
| A12 | 1 | LNZ-M052 |
| D16 | 1 | LNZ-M049 |
| D17 | 1 | LNZ-H082 |
| P09 | 1 | LNZ-M047 |
| P10 | 1 | LNZ-H081 |
| P11 | 1 | LNZ-L015 |
| P12 | 1 | LNZ-M054 |
| P13 | 1 | LNZ-L016 |
| N05 | 1 | LNZ-M050 |
| O03 | 1 | LNZ-M053 |
| N06 | 2 | LNZ-H083, LNZ-M055 |
| N07 | 1 | LNZ-H085 |
| P14 | 1 | LNZ-H084 |
| N08 | 1 | LNZ-L017 |
| D18 | 1 | LNZ-L018 |
| S06C | 1 | LNZ-L019 |
| S06D | 1 | LNZ-L020 |
| N09 | 1 | LNZ-H086 |
| N10 | 1 | LNZ-M056 |
| P15 | 1 | LNZ-M057 |
| S06E | 1 | LNZ-L021 |
| S07 | 1 | LNZ-L022 |
| N11 | 1 | LNZ-M058 |
| K14 | 1 | LNZ-H087 |
| T05 | 1 | LNZ-H088 |
| N12 | 2 | LNZ-H089, LNZ-H090 |
| N13 | 1 | LNZ-H091 |
| N14 | 1 | LNZ-H092 |
| P16 | 2 | LNZ-H093, LNZ-H094 |
| T06 | 1 | LNZ-H095 |
| O04 | 1 | LNZ-H096 |
| N15 | 1 | LNZ-H097 |
| O05 | 1 | LNZ-H098 |
| S08 | 1 | LNZ-H099 |
| P17 | 1 | LNZ-H100 |
| S09 | 1 | LNZ-H101 |
| K15 | 1 | LNZ-H102 |
| S10 | 1 | LNZ-H103 |
| S11 | 1 | LNZ-H104 |
| S12 | 1 | LNZ-M059 |
| S13 | 1 | LNZ-M060 |
| S14 | 2 | LNZ-L023, LNZ-L024 |
| K16 | 8 | LNZ-H105 through LNZ-H109, LNZ-M077, LNZ-L025, LNZ-L026 |
| K17 | 12 | LNZ-H110 through LNZ-H112, LNZ-M061, LNZ-M062, LNZ-M067 through LNZ-M070, LNZ-M073, LNZ-M074, LNZ-L027 |
| P18 | 10 | LNZ-H113, LNZ-H118 through LNZ-H124, LNZ-M075, LNZ-L028 |
| D19 | 14 | LNZ-H114 through LNZ-H117, LNZ-H125, LNZ-M063 through LNZ-M066, LNZ-M071, LNZ-M072, LNZ-M076, LNZ-M078, LNZ-M079 |
| D20 | 1 | LNZ-H126 |
| S15 | 1 | LNZ-M080 |
| C13 | 1 | LNZ-M081 |
| O06 | 1 | LNZ-M082 |
| R02 | 1 | LNZ-L029 |
| S16 | 1 | LNZ-L030 |
| Total | 238 | 126 high, 82 medium, 30 low |

Secondary follow-through does not change primary ownership. For example, K08 owns the run-first truth cutover while S05B performs the comms modularization needed to keep the migrated path maintainable.

## 12. Verification strategy

### Package-level rule

Each package runs:

1. formatting check for touched Rust/Python
2. the smallest native-core/config/binding/Python suites that exercise its contract
3. deletion/search gates for removed paths
4. scientific oracle or property tests when numerical behavior changes
5. sequential-versus-parallel determinism tests for kernel behavior
6. validation matrix update when a public/scientific contract changes

### Required targeted suites

Kernel packages:

- native/core/tests/unified_engine_refactor.rs
- native/core/tests/simulation_component_harness.rs
- native/core/tests/kernel_snapshot_perf_k7.rs where storage changes
- native RPO, ADCS, propagation-event, and determinism suites
- config simulate and binding simulation unit tests
- Python mission simulation, ADCS, RPO, determinism, and visualization-contract suites

Domain/science packages:

- frame, rigid-body, gravity, atmosphere, SPICE, CR3BP, MGA, and maneuver tests
- access, coverage, relay, footprint, ground-track, and comms tests
- no-cull comparison oracles and J2000/ECLIP transform-equivalence oracles
- malformed-series and resource-bound property tests

Surface packages:

- config roundtrip/schema/example tests
- CLI JSON snapshots
- Python public-validation, simulation, spacecraft, context, access, coverage, comms, ADCS, and RPO tests
- CLI/Python SimulationRun serialization parity

### Full convergence gate G00

Run from the dedicated integrated remediation worktree after every package has
been applied together. This gate validates the combined working tree; it does
not imply that the changes have been committed or merged:

1. cargo fmt --all -- --check
2. cargo check --workspace
3. cargo test --workspace --exclude native-python
4. PYO3_PYTHON=$PWD/.venv/bin/python .venv/bin/maturin develop
5. .venv/bin/python -m pytest python/tests -q
6. .venv/bin/python -m pytest python/tests/validation -q
7. compile/check all shipped Rust and Python examples
8. run deletion searches for SimulationKernel public imports, public scalar propagation types, direct config PropagationService calls, explicit trajectory-component authoring, component Any/downcasts, silent coverage fallbacks, duplicate AccessWindow types, and broad lint suppressions
9. run sequential/parallel bit-identity and replay determinism gates
10. run package-specific scientific baselines; any intentional scientific
    baseline recalibration must follow the documented workflow and be disclosed
11. run the source-level lint-policy gate; do not run Clippy
12. compare the closed 238-ID live ledger against all 61 source-audit IDs plus 177 repeated/convergence-wave IDs; missing, duplicated, or reopened IDs fail the gate

Historical machine-data gaps must be reported as environment gaps, not silently deselected or treated as code failures. A baseline may be regenerated only under the repository's documented regeneration workflow and only for an intentionally corrected scientific result.

Observed final G00 result (2026-07-10) from the dedicated integrated remediation
worktree, without claiming a commit or merge:

| Step | Recorded command or gate | Observed result |
| ---: | --- | --- |
| 1 | `cargo fmt --all -- --check`; `ruff check python/src python/tests`; `ruff format --check python/src python/tests`; `.venv/bin/python -m compileall -q python/src python/tests`; `git diff --check` | Passed. |
| 2 | `CARGO_INCREMENTAL=0 RUSTFLAGS='-D warnings' cargo check --workspace --all-targets --all-features` | Passed, including every Rust workspace target and example. |
| 3 | `CARGO_INCREMENTAL=0 cargo test --workspace --exclude native-python --all-features --quiet` | Passed after rebasing onto `f12748b`: 95 suites, 3,844 passed, 0 failed, and 2 explicitly ignored benchmark/reference cases; doctests also passed. |
| 4 | `CARGO_INCREMENTAL=0 PYO3_PYTHON=$PWD/.venv/bin/python .venv/bin/maturin develop --manifest-path native/bindings/Cargo.toml` | Passed; the Python suite used the freshly built extension. |
| 5 | `.venv/bin/python -m pytest python/tests -q -rs` | `563 passed, 4 skipped, 0 failed`. Every skip names an unavailable external executable, shared library, kernel manifest, or coefficient file; none is counted as a scientific success. |
| 6 | `.venv/bin/python -m pytest python/tests/validation -q` | `34 passed, 1 skipped`. The sole skip requires the absent external EGM2008 coefficient file. |
| 7 | Rust examples through the strict all-target workspace check in step 2; in-memory Python `compile(...)` over `examples/python/*.py` | Passed; all 24 shipped Python example files compiled without writing bytecode. |
| 8 | Recorded source/deletion scans for alternate simulation, propagation, trajectory-component, downcast, coverage-fallback, access-window, compatibility-adapter, and broad-lint seams | Passed; the final static scan found no production-reachable alternate authority or stale public seam. |
| 9 | Sequential/parallel terminal-record, kernel barrier, at-scale bit-identity, replay, and scripted-target determinism regressions | Passed within the workspace test gate; the validation matrix records the exact bit-identity oracles. |
| 10 | Package scientific regression and stored-baseline suites, with every recalibration disclosed | Available native/package baselines passed. `validation/baselines/comms_c10_golden.json` contains an intentional 37-numeric-leaf recalibration; restoring the `origin/main` values fails the existing Doppler tolerance (`1.8335413187742233e-9 > 1e-9`). The exact-manifest Python comms golden and EGM2008 validation remain explicit prerequisite skips. |
| 11 | `cargo test -p native-core --test production_lint_policy` | Passed `2/2`; the final reviewed inventory is 39 `allow`, 66 `expect`, and 93 `too_many_arguments` items. Clippy was not run, per the audit constraint. |
| 12 | JSON parse/count/set reconciliation of the live ledger, high-severity manifest, ownership table, and 61-ID source audit | Passed: 238 unique completed IDs, comprising 126 high, 82 medium, and 30 low; all 61 source-audit IDs are present and the 177 additional IDs are uniquely owned. |

The full-suite environment-only inventory is exact:

- `test_golden_reproduces_committed_baseline` requires the frozen six-kernel
  SPICE manifest; `gm_de440.tpc` and both Earth BPC files are not provisioned.
- The Python/config CLI parity test requires both `LEIBNIZ_CLI` and
  `LEIBNIZ_CSPICE`.
- The mission cross-surface parity test requires a built `leibniz-cli` or
  `LEIBNIZ_CLI`.
- `orekit_egm2008_8x8_leo_short_arc` requires the absent external EGM2008
  coefficient source.

The config comms golden's 37 numeric leaves were intentionally recalibrated and
are disclosed above. No unavailable-capability result was counted as a passing
scientific comparison.

## 13. Integration and branch policy

- One implementation branch/PR per package, except K08's explicitly parallel sublanes.
- Every branch starts from the merge commit containing all prerequisites.
- The coordinator assigns one owner per conflict lock.
- No package rebases over another package's unmerged changes and then resolves architecture conflicts ad hoc.
- Merge in topological order.
- After each merge wave, rerun the affected integration suites before releasing dependent packages.
- Do not combine unrelated low-severity cleanup with scientific or kernel packages.
- K00/D00 decisions and this master ledger are immutable during implementation unless the user explicitly revises them.
- If a package discovers that an audit issue was misdiagnosed, stop and amend the plan/evidence; do not silently mark it fixed.

## 14. Final deliverables

The remediation program is complete only when it produces:

- integrated production fixes for every package in the dedicated remediation
  worktree; commit and merge are explicit follow-on actions and are not claimed
  by this plan
- updated CONTEXT.md and architecture/component documentation
- updated validation matrix and regression coverage
- a closed 238-ID live issue ledger containing all 61 source-audit IDs and every repeated/convergence-wave finding, with evidence links to tests
- a final static/deletion audit showing no alternate authority or stale public seam
- full G00 command results
- explicit disclosure of any environment-only gaps

## 15. Post-PR scientific-correctness follow-up

An independent review of the integrated PR reopened the acceptance evidence
for `LNZ-H001`, `LNZ-H009`, `LNZ-H053`, `LNZ-H054`, `LNZ-H055`, `LNZ-H059`,
`LNZ-H072`, `LNZ-H093`, and `LNZ-M053`. This is follow-through on existing
ledger identities, not a compatibility request or a change to the 238-ID
audit inventory. Correct physical semantics take precedence over numerical
parity with legacy behavior.

The additional closure criteria are:

- orbital apsis, node, plane, anomaly, and radius events retain the declared
  central-body default but may name one explicit non-central body; the prepared
  body/provider/GM aggregate is immutable for the complete root search
- component command telemetry is right-continuous with authoritative terminal
  `Ceased` state
- J2 and higher gravity continue to use the resolved SPICE orientation; drag
  obtains orientation and angular velocity from the same SPICE state-transform
  authority, with phase-bounded long-span sampling
- Kepler anomaly acceptance requires both a scale-aware residual and a
  machine-precision enclosing bracket
- ordinary flyby is ballistic and owns no arrival impulse; orbit insertion
  consumes the same resolved periapsis handoff and capture owns every physical
  insertion and target-refinement burn required by the requested orbit
- MGA preserves structurally valid feasible incumbents independently from
  solver termination, reports outer and retained-incumbent termination
  explicitly, and permits a better finite nonconverged basin hop to replace
  the incumbent without claiming convergence

Every result-changing item requires an executable regression and explicit PR
disclosure. Clippy remains excluded by the audit constraint.
