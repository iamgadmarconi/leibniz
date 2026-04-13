You are synthesizing 9 architecture audit outputs into two canonical session documents for 04-10.

Assignment
- Repo root: C:\Users\Gad\Documents\Code\Personal\leibniz
- Output files:
  - C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\sessions\04-10\definitions.md
  - C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\sessions\04-10\migration.md

Goal
Take the 9 audit assessments, deduplicate them, verify any important conflicts against the code/specs, and produce `definitions.md` and `migration.md` for `04-10` in the same role and style as the existing session documents.

Inputs
- 9 audit reports:
  - context
  - dynamics
  - environment
  - maneuver
  - propagation
  - scenario
  - spacecraft
  - trajectory
  - rules
- Architecture source docs:
  - C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\components\context.md
  - C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\components\dynamics.md
  - C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\components\environment.md
  - C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\components\maneuver.md
  - C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\components\propagation.md
  - C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\components\scenario.md
  - C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\components\spacecraft.md
  - C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\components\trajectory.md
  - C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\rules.md
- Style/reference docs:
  - C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\sessions\04-09\definitions.md
  - C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\sessions\04-09\migration.md
- Current placeholders to overwrite:
  - C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\sessions\04-10\definitions.md
  - C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\sessions\04-10\migration.md

Required SOTA grounding for `definitions.md`
Before writing `definitions.md`, dispatch one subagent per library in parallel.

Required subagents
- Orekit subagent
- GMAT subagent
- Nyx/ANISE subagent
- Basilisk subagent

Subagent mission
Each subagent must study only its assigned library and return architecture-level decisions relevant to the 04-10 gaps. Use official documentation, API docs, manuals, or project design docs as primary sources.

Each subagent should focus on:
- declarative spec vs runtime/prepared state boundaries
- impulsive vs finite maneuver architecture
- event detector / trigger materialization and ownership
- environment/context/almanac ownership
- planning/preparation boundaries
- trajectory/ephemeris/history ownership
- separation of execution results vs reporting/presentation
- typed/augmented/extended state handling where relevant

Each subagent must return:
- 5-10 concise architecture findings
- 3-8 official source links
- which local 04-10 gaps those findings inform
- where the library is not a good precedent or is irrelevant

Rules for using SOTA findings
- External libraries ground the definitions; they do not replace the local source of truth.
- Local architecture specs, `rules.md`, and verified code always win if there is a conflict.
- Do not cargo-cult another library’s API shape.
- Use SOTA findings to justify ownership decisions, boundaries, naming discipline, and allowed/disallowed shapes.
- If libraries disagree, note the disagreement briefly and choose the precedent that best matches Leibniz’s target architecture and existing constraints.
- `migration.md` should stay primarily code-and-audit grounded. Do not turn it into a literature review.
- `definitions.md` should include a `Research Baseline` section and each major definition should include a short `SOTA Basis` paragraph or bullets when useful.

Primary task
Write both output files.

What each file must do

`definitions.md`
- Freeze the missing architecture definitions that are still too underspecified to hand off implementation safely.
- Do not restate the whole architecture.
- Define only the unresolved contracts, names, ownership boundaries, allowed/disallowed shapes, and session-authoring constraints that are still needed after the 9 audits.
- Ground those definitions in the subagent research on Orekit, GMAT, Nyx/ANISE, and Basilisk where relevant.
- Match the role and style of `04-09/definitions.md`:
  - title + scope
  - research baseline
  - local gap inventory
  - naming decisions
  - numbered definitions
  - allowed/disallowed shapes
  - explicit non-goals
  - session authoring implications
  - short net summary
- Only freeze definitions that are actually supported by the audit synthesis and code/spec evidence.

`migration.md`
- Produce the deduplicated 04-10 architecture gap inventory.
- Match the role and style of `04-09/migration.md`:
  - title + scope
  - executive summary
  - confirmed alignment
  - consolidated findings with grouped IDs like `G1`, `G2`, etc.
  - severity
  - key evidence
  - impact
  - migration priorities
  - relation to prior session notes if useful
  - short net summary
- This is a current-branch delta document, not a speculative roadmap.
- Prefer concrete current-state findings over abstract concerns.

Synthesis rules
- Deduplicate aggressively across the 9 audits.
- Merge overlapping findings into a single stronger finding when they point to the same architectural gap.
- If audits disagree, inspect the cited code/specs and resolve the disagreement yourself.
- Prefer code-backed findings over audit wording.
- Prefer target architecture sections, design goals, cross-file contracts, ownership statements, and `rules.md` conventions over stale “current architecture” prose.
- Call out doc drift when the code is ahead of the spec.
- Do not blindly copy audit language if it is weak, duplicated, or not well supported.

Boundary rules
- `definitions.md` is for frozen missing contracts.
- `migration.md` is for deduplicated current-state findings and migration priorities.
- Do not turn `definitions.md` into a bug list.
- Do not turn `migration.md` into a speculative redesign doc.
- Do not invent new architecture-level objects unless the synthesis clearly requires freezing one and it is consistent with the existing architecture language.
- Preserve the existing vocabulary where possible.

Quality bar
- Be precise about canonical owners, prepared boundaries, declarative vs runtime separation, naming, layering, and report ownership.
- Keep the documents dense and useful.
- Prefer fewer, stronger sections over exhaustive weak coverage.
- Every major finding in `migration.md` should map to a meaningful contract or priority.
- Every major definition in `definitions.md` should correspond to a real underspecified area exposed by the audits.
- Use absolute file links when referencing repo files in markdown, consistent with the existing session docs.
- Do not include decorative external references. Every cited library source should support a real local definition.

Process
1. Read the 9 audits.
2. Read the 04-09 reference docs to copy the document role, sectioning, and tone.
3. Dispatch the 4 SOTA research subagents in parallel.
4. While subagents run, read the current architecture specs and `rules.md`, verify major contradictions in code, and draft `migration.md`.
5. Wait for the subagent results.
6. Synthesize a `Research Baseline` for `definitions.md` from the subagent outputs.
7. Draft `definitions.md`, grounding each major frozen definition in the relevant SOTA architectural decisions.
8. Overwrite the empty 04-10 files with the finished documents.
9. Sanity check:
   - no duplicated findings
   - no definitions without a motivating gap
   - no migration findings that depend on unstated invented contracts
   - links resolve
   - tone matches the existing session docs
   - SOTA citations are relevant and not decorative

Constraints
- This is not a code change task outside the two markdown files.
- Do not edit component specs or `rules.md`.
- Do not create extra session files unless absolutely necessary.
- Do not add filler sections.
- Do not include a changelog inside the docs.

Final response
- Briefly summarize the main themes you synthesized.
- List the two files written.
- List the SOTA libraries researched and the main architectural takeaways from each.
- Mention any major conflicts you had to resolve manually between audits, code, specs, or external precedents.
