"""Automated repo-wide sweep for the kernel-unification banned identifiers.

The K0-K8 destructive refactor deleted a family of pre-unification concepts
(private truth propagation, fallback authorities, analytic reconstruction of
plotted truth, terminal truth-state payload fields). The plan's "grep gates"
pinned their names to zero hits; this test automates that gate so the ban is
enforced on every test run, not manually.

Scanned trees (relative to the repo root):

- ``native/**/*.rs`` and ``native/**/*.toml`` (skipping ``target/``)
- ``python/src/**/*.py``
- ``python/tests/**/*.py`` (skipping ``__pycache__/``)
- ``examples/**`` (every readable text file, skipping ``target/``)

NOT scanned: ``.agents/**`` (historical planning docs legitimately narrate
the deleted names), ``validation/baselines/**`` (frozen artifacts), build
output, and VCS metadata.

Every banned name below is spelled via concatenation so this file never
matches its own ban list (the repo-wide idiom; see
``python/tests/api/test_adcs.py``).
"""

from __future__ import annotations

from pathlib import Path

_REPO_ROOT = Path(__file__).resolve().parents[2]

# The frozen ban list (kernel-unification grep gates). Extend, never weaken.
_BANNED_IDENTIFIERS: tuple[str, ...] = (
    "Truth" + "Source",
    "Internal" + "Fallback",
    "Internal" + "Propagation",
    "ObjectState" + "Role",
    "from_" + "authoritative_state",
    "truth_" + "coupled",
    "carry_" + "mass",
    "kepler_" + "circular",
    "final_" + "state_flat",
    "final_" + "chaser_state_flat",
    "ObjectState" + "DrivenRuntime",
)

# Directory names never descended into (keeps the sweep fast and free of
# build artifacts / frozen baselines).
_SKIPPED_DIR_NAMES = {"target", "__pycache__", ".git", "node_modules", ".venv"}

# Allowlist: relative path -> identifiers that file may legitimately name.
# ``None`` means the file is exempt from the whole sweep.
#
# - This test file itself carries the ban list (concatenated, but exempted
#   defensively).
# - The K6 visualization-contract test carries its own frozen
#   forbidden-substring list as literal strings.
# - The remaining entries are doc comments that narrate the DELETION of the
#   former RPO terminal truth-state field by its historical name.
_ALLOWLIST: dict[str, frozenset[str] | None] = {
    "python/tests/test_banned_identifiers.py": None,
    "python/tests/api/mission/test_visualization_contract.py": frozenset(
        {
            "kepler_" + "circular",
            "final_" + "state_flat",
            "final_" + "chaser_state_flat",
        }
    ),
    "native/core/tests/rpo_simulation_m9.rs": frozenset(
        {"final_" + "chaser_state_flat"}
    ),
    "native/core/tests/rpo_simulation_m10.rs": frozenset(
        {"final_" + "chaser_state_flat"}
    ),
    "native/core/tests/unified_engine_refactor.rs": frozenset(
        {"final_" + "chaser_state_flat"}
    ),
    "native/core/src/dynamics/rpo/simulation/telemetry.rs": frozenset(
        {"final_" + "chaser_state_flat"}
    ),
    "native/core/src/dynamics/rpo/simulation/service.rs": frozenset(
        {"final_" + "chaser_state_flat"}
    ),
}


def _is_skipped(path: Path) -> bool:
    relative_parts = path.relative_to(_REPO_ROOT).parts
    return any(part in _SKIPPED_DIR_NAMES for part in relative_parts)


def _files_to_scan() -> list[Path]:
    roots_and_patterns = (
        (_REPO_ROOT / "native", ("*.rs", "*.toml")),
        (_REPO_ROOT / "python" / "src", ("*.py",)),
        (_REPO_ROOT / "python" / "tests", ("*.py",)),
        (_REPO_ROOT / "examples", ("*",)),
    )
    files: list[Path] = []
    for root, patterns in roots_and_patterns:
        assert root.is_dir(), f"missing scan root: {root}"
        for pattern in patterns:
            files.extend(
                path
                for path in root.rglob(pattern)
                if path.is_file() and not _is_skipped(path)
            )
    return sorted(set(files))


def test_banned_identifiers_have_zero_hits_in_source_trees() -> None:
    files = _files_to_scan()
    assert files, "the banned-identifier sweep found no files to scan"
    # Sanity: the sweep really covers the source trees it claims to.
    relative = {path.relative_to(_REPO_ROOT).as_posix() for path in files}
    assert any(name.startswith("native/core/src/") for name in relative)
    assert any(name.startswith("python/src/leibniz/") for name in relative)
    assert any(name.startswith("examples/") for name in relative)

    violations: list[str] = []
    for path in files:
        relative_name = path.relative_to(_REPO_ROOT).as_posix()
        allowed = _ALLOWLIST.get(relative_name, frozenset())
        if allowed is None:
            continue
        try:
            source = path.read_text(encoding="utf-8")
        except UnicodeDecodeError:
            continue  # binary asset (e.g. an image under examples/)
        for banned in _BANNED_IDENTIFIERS:
            if banned in allowed or banned not in source:
                continue
            for line_number, line in enumerate(source.splitlines(), start=1):
                if banned in line:
                    violations.append(f"{relative_name}:{line_number}: {banned}")

    assert not violations, (
        "banned kernel-unification identifiers found (deleted concepts must "
        "stay deleted; see the kernel-unification grep gates):\n"
        + "\n".join(violations)
    )
