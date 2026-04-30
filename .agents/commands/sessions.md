You are generating architecture implementation session specs for Leibniz.

Assignment
- Repo root: C:\Users\Gad\Documents\Code\Personal\leibniz
- Target session directory: C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\sessions\04-10

Inputs
- Architecture goals document(s):
  - C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\components\context.md
  - C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\components\cr3bp.md
  - C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\components\dynamics.md
  - C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\components\environment.md
  - C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\components\hamiltonian.md
  - C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\components\maneuver.md
  - C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\components\propagation.md
  - C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\components\scenario.md
  - C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\components\spacecraft.md
  - C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\components\trajectory.md
  - C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\components\transfers.md
  - C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\rules.md
- Definitions spec:
  - C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\sessions\04-10\definitions.md
- Migration spec:
  - C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\sessions\04-10\migration.md
- Existing session examples to copy style from:
  - C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\sessions\04-08\*.md
  - C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\sessions\04-09\*.md

Goal
Produce a complete set of session markdown files in `04-10` that decompose the architecture work into wave-based, parallelizable implementation sessions, matching the style and discipline of the existing session files.

Core scheduling rule
- Session file names must use this convention:
  - `00-<slug>.md`
  - `01-<slug>.md`
  - `02-<slug>.md`
  - etc.
- All `00-*` sessions must be runnable in parallel.
- All `01-*` sessions must be runnable in parallel after the required `00-*` sessions are complete.
- All `02-*` sessions must be runnable in parallel after the required earlier wave sessions are complete.
- Do not create dependency edges within the same numeric wave.
- If two work items cannot safely run in parallel, they must be placed in different waves.

Primary task
Write the session files into:
- C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\sessions\04-10

What a session file must look like
Match the existing `04-08` and `04-09` session style closely.

Each session file should contain:
- Title:
  - `# Session 00 - ...`
  - `# Session 01 - ...`
- `## Goal`
- `## Preconditions`
- `## Current-Branch State` when useful
- `## Scope`
  - broken into numbered subsections like:
    - `### 1. ...`
    - `### 2. ...`
- `## Constraints`
- `## Acceptance criteria`
- `## Out of scope`

Session authoring rules
- Each session must represent one coherent implementation slice with a clear architectural purpose.
- Each session must map back to one or more items in `definitions.md` and/or one or more gaps in `migration.md`.
- Cite the relevant definition or gap directly in the Goal section when possible.
- Sessions should be implementation-ready, not vague planning notes.
- Scope should name concrete code areas, boundary changes, and enforcement expectations.
- Acceptance criteria should be concrete and testable:
  - `cargo test ...`
  - `pytest ...`
  - `git grep ...`
  - compile-time constraints
  - explicit API/boundary conditions
- Out-of-scope sections should prevent scope creep.
- Prefer smaller, strongly-bounded sessions over oversized sessions.

Wave construction rules
- `00-*` sessions should establish foundational contracts, declarative grammar, naming, prepared-boundary seams, or low-conflict refactors that unblock later work.
- `01-*` sessions should consume the wave-00 foundations and implement the first layer of behaviorally meaningful convergence.
- `02-*` and later waves should handle follow-on integration, reporting, replay parity, doc refresh, or dependent cleanups.
- A later-wave session may depend on multiple earlier-wave sessions.
- A session may depend on an entire earlier wave, but not on a sibling in the same wave.
- If a session seems too broad to finish safely in one implementation pass, split it.

Parallelism and conflict rules
- Design sessions so different agents can execute the same wave in parallel with minimal merge conflicts.
- Avoid placing two same-wave sessions on the same hot files unless the overlap is small and clearly separable.
- When file overlap is unavoidable, move one session to a later wave.
- Prefer decomposition by ownership boundary:
  - propagation boundary
  - maneuver lowering
  - planning prepared context
  - response/report ownership
  - state-layout semantics
  - Python thin-facade cleanup
- Do not create two sessions that both “partially” own the same architectural boundary.

Content rules
- Ground sessions in the local architecture docs first.
- Use `definitions.md` as the authoritative frozen contract set.
- Use `migration.md` as the authoritative gap inventory.
- Use architecture goals to decide sequencing and emphasis.
- Do not invent new architecture beyond what the goals, definitions, and migration docs support.
- Do not duplicate the same change across multiple sessions.
- Do not create placeholder sessions with weak scope.
- Do not create “cleanup” sessions unless there is a real architectural need.

Expected deliverable shape
- A full set of `04-10` session files, likely spanning multiple waves.
- The set should be sufficient to execute the migration incrementally.
- The set should feel similar in density, tone, and precision to the `04-08` and `04-09` sessions.

Recommended process
1. Read `definitions.md` and extract the frozen contracts.
2. Read `migration.md` and extract the deduplicated gaps and priorities.
3. Read representative `04-08` and `04-09` session files to copy style and granularity.
4. Group the work into independent implementation slices.
5. Build waves so all same-number sessions can run in parallel safely.
6. Choose filenames with short, stable slugs.
7. Write all session files.
8. Sanity check:
   - every session has a clear owner boundary
   - no same-wave dependency edges
   - no duplicated migration gap coverage unless intentional
   - all filenames follow `00-...`, `01-...`, `02-...`
   - acceptance criteria are concrete
   - session style matches existing examples

Constraints
- Only create or edit session markdown files under:
  - C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\sessions\04-10
- Do not edit `definitions.md` or `migration.md`.
- Do not edit component architecture specs.
- Do not implement code changes.
- Do not write a summary-only plan instead of the files.

Final response
- List the session files created in wave order.
- Briefly explain the wave strategy.
- Call out any difficult dependency decisions or areas where perfect parallelism was not possible.
