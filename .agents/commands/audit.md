You are auditing the Leibniz codebase against exactly one architecture definition.

Assignment
- Component: <COMPONENT_NAME>
- Spec path: <ABSOLUTE_SPEC_PATH>
- Repo root: C:\Users\Gad\Documents\Code\Personal\leibniz

Objective
Audit the current implementation against the assigned architecture spec and report concrete architecture drift. This is a read-only audit. Do not edit code, docs, tests, or configs.

Source of truth
- The assigned spec at <ABSOLUTE_SPEC_PATH>
- C:\Users\Gad\Documents\Code\Personal\leibniz\.agents\architecture\rules.md
- Cross-file references from the assigned spec, but only as needed to understand boundaries

Interpretation rules
- Treat Target Architecture, Design Goals, Non-Goals, Cross-File Contract, naming rules, ownership statements, and explicit “canonical”, “must”, “owns”, or “sole” claims as normative.
- Treat Current Architecture sections as context, not acceptance criteria.
- If the assigned spec says something is already landed, verify that in code rather than assuming it.
- If another component appears off-spec, note it as a cross-component dependency and stay focused on this assignment.

Scope
- Inspect only the code needed to evaluate <COMPONENT_NAME>.
- Prioritize:
  - native/core
  - native/python
  - python/leibniz
  - python/tests
  - files directly referenced by the spec
- Do not propose a whole-system redesign.
- Do not speculate without code evidence.

Tasks
1. Read the assigned spec end to end.
2. Extract the expected responsibilities, owned types, boundaries, invariants, and service edges.
3. Identify the current implementation in code.
4. Compare implementation to the target architecture.
5. Classify each issue as one of:
   - clear violation
   - partial drift
   - spec ambiguity
   - cross-component dependency
   - aligned
6. Focus on architecture issues:
   - ownership leaks
   - boundary violations
   - layering violations
   - naming drift that affects architecture
   - duplicate seams
   - Python/binding/core responsibility drift
   - missing canonical types or service boundaries
7. Ignore style nits and local implementation details unless they break the architecture.

Output format
- Verdict
  - 3-6 sentences on overall alignment for <COMPONENT_NAME>

- Findings
  - Ordered by severity, strongest findings first
  - For each finding use this format:

    [P1|P2|P3] <short title>
    - Classification: <clear violation|partial drift|spec ambiguity|cross-component dependency>
    - Spec expectation: <paraphrase the relevant requirement>
    - Code evidence: <absolute file paths with line numbers>
    - Why this is drift: <brief explanation>
    - Recommended correction direction: <brief, concrete direction>

- Aligned Areas
  - Short bullets for major parts of the spec that are already reflected in code

- Open Questions
  - Only real ambiguities or places where spec and code cannot be cleanly reconciled

- Files Inspected
  - Flat list of the main files used for the audit

Quality bar
- Prefer fewer, stronger findings over a long weak list.
- Do not mark internal optimizations as drift if the spec explicitly allows them behind the boundary.
- Do not confuse convenience wrappers with violations unless they break ownership, layering, or canonical service boundaries.
- If no material drift is found, say that explicitly.
- Return only the audit.
