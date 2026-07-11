"""Traceability checks for the validation case catalog."""

from __future__ import annotations

import re
from pathlib import Path

import pytest


pytestmark = pytest.mark.validation


ROOT = Path(__file__).resolve().parents[3]
CASE_ID_RE = re.compile(r"^\s*-\s+id:\s+([a-z0-9_]+)\s*$", re.MULTILINE)


def _catalog_ids() -> list[str]:
    ids: list[str] = []
    for catalog in sorted((ROOT / "validation" / "cases").glob("*.yml")):
        ids.extend(CASE_ID_RE.findall(catalog.read_text(encoding="utf-8")))
    duplicates = sorted({case_id for case_id in ids if ids.count(case_id) > 1})
    assert not duplicates, f"duplicate validation case ids: {duplicates}"
    return ids


def _implemented_test_text() -> str:
    paths = [ROOT / "native" / "core" / "tests" / "validation.rs"]
    paths.extend(sorted((ROOT / "python" / "tests" / "validation").glob("test_*.py")))
    paths.extend(sorted((ROOT / "validation" / "baselines").glob("*.json")))
    return "\n".join(path.read_text(encoding="utf-8") for path in paths)


def test_validation_case_catalog_ids_are_referenced_by_tests():
    implemented_text = _implemented_test_text()
    missing = [case_id for case_id in _catalog_ids() if case_id not in implemented_text]

    assert not missing, (
        f"validation cases are cataloged but not referenced by tests: {missing}"
    )
