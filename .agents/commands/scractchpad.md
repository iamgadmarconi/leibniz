Review the current architecture docs in
`C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\components\`,
the migration inventory in
`C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\sessions\04-12\migration.md`,
the frozen definitions in
`C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\sessions\04-12\definitions.md`,
the architecture conventions in
`C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\rules.md`,
and the session spec in
`C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\sessions\04-12\08-component-doc-reconciliation.md`.

Your goal is to implement exactly:
`C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\sessions\04-12\08-component-doc-reconciliation.md`

04-12 execution posture
- 04-12 is deletion-biased.
- If this session touches a legacy, compatibility, parallel, flattened, raw-vector, request-side-runtime, or alternate execution path, the default goal is to migrate in-scope callers to the canonical path and delete the legacy path in the same change.
- Do not preserve old seams under new names.
- Do not leave deprecation-only public stubs unless the session spec explicitly requires a short-lived private bridge and there is no safe way to complete the session without it.

Authority and interpretation
- `C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\sessions\04-12\08-component-doc-reconciliation.md` and `definitions.md` are authoritative for implementation.
- `migration.md` defines the motivating gap and intended cleanup direction.
- Prefer target architecture, design goals, cross-file contracts, and `rules.md` over stale “current architecture” prose in component docs.
- If the session text appears more permissive than `definitions.md`, prefer the stricter reading unless the session explicitly and narrowly requires otherwise.
- If the docs are still insufficient for a safe implementation, stop and report the ambiguity instead of improvising.

Shared-worktree rules
- You are working in a shared worktree with other agents.
- You are not alone in the codebase.
- Do not revert, overwrite, or reformat others’ work outside your session scope.
- Adapt to concurrent edits.
- If another agent has changed a file you need, work with the current file state instead of resetting it.

Session boundaries
- Treat the session scope, constraints, acceptance criteria, and out-of-scope sections as hard boundaries.
- Keep changes focused on this session only.
- If a required precondition is missing, stop and report it clearly.
- Do not opportunistically implement later-session work.

Deletion rules
- If this session covers a legacy public API, helper seam, alternate runtime path, duplicate result shape, or compatibility field, remove it rather than documenting or preserving it.
- Migrate all in-scope callers and tests to the canonical replacement.
- Do not keep compatibility wrappers just to avoid touching callers.
- Do not weaken the canonical path to emulate legacy behavior.
- If you must keep a helper temporarily, it must be:
  - private
  - one-way
  - local to the migration step
  - non-canonical
  - clearly on the path to deletion
- If you keep such a helper, explain exactly why it was mechanically necessary, why it does not violate `definitions.md`, and what later session deletes it.

Before editing
1. Identify the files you expect to own for this session.
2. Identify the legacy seams, fields, entrypoints, or helper paths this session is expected to delete or narrow.
3. Identify the smallest verification commands that will prove the session is complete.
4. If the intended implementation would cross into another session’s scope, stop and report that boundary.

Implementation rules
- Prefer the canonical native-owned path already defined by the architecture docs.
- Do not introduce new architecture-level types unless `C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\sessions\04-12\08-component-doc-reconciliation.md` or `definitions.md` explicitly defines them.
- Do not move runtime state back onto requests, DTOs, bindings, or Python wrappers.
- Do not create a second canonical result model.
- Do not add public compatibility shims.
- Do not add pass-through wrappers that preserve the old design under a new name.
- When removing legacy seams, also remove or update the corresponding tests, wrappers, and caller code within session scope.

Verification rules
- After editing, run the smallest relevant verification commands plus all session-required tests.
- Also run grep-style verification for deletions when relevant.
- Prefer evidence that proves the old seam is gone, not just that the new code compiles.
- If verification fails because of unrelated concurrent changes, report that precisely.

Deliverables
1. Implement the session.
2. Summarize what changed.
3. List every file you modified.
4. List every legacy field, helper, entrypoint, API, or path you deleted, narrowed, or migrated.
5. Report verification commands and results.
6. Report any blockers, ambiguities, or follow-up work for later sessions.

Do not
- introduce new architecture-level types unless the session or `definitions.md` explicitly defines them
- add public compatibility shims that preserve the old design under a new name
- move runtime state back onto requests, DTOs, or Python wrappers
- create a second canonical result model
- preserve touched legacy paths as “temporary” without proving why deletion was impossible in this session
- leave TODO-based architecture placeholders in place of implementation
