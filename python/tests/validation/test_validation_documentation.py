"""Validation documentation completeness checks."""

from __future__ import annotations

import json
import re
from pathlib import Path

import pytest


pytestmark = pytest.mark.validation


ROOT = Path(__file__).resolve().parents[3]
VALIDATION = ROOT / "validation"
MATRIX = VALIDATION / "VALIDATION_MATRIX.md"


def _case_ids_from_yaml(path: Path) -> set[str]:
    content = path.read_text(encoding="utf-8")
    return set(
        re.findall(r"^\s*-\s*id:\s*([A-Za-z0-9_:-]+)\s*$", content, re.MULTILINE)
    )


def _case_ids_from_manifest(path: Path) -> set[str]:
    manifest = json.loads(path.read_text(encoding="utf-8"))
    return {case["id"] for case in manifest.get("cases", [])}


def _registered_validation_case_ids() -> set[str]:
    case_ids: set[str] = set()
    for path in sorted((VALIDATION / "cases").glob("*.yml")):
        case_ids.update(_case_ids_from_yaml(path))
    case_ids.update(
        _case_ids_from_manifest(VALIDATION / "baselines" / "trajectory_cases.json")
    )
    case_ids.update(
        _case_ids_from_manifest(VALIDATION / "baselines" / "event_cases.json")
    )
    return case_ids


def _manifest_validation_case_ids() -> set[str]:
    return _case_ids_from_manifest(
        VALIDATION / "baselines" / "trajectory_cases.json"
    ) | _case_ids_from_manifest(VALIDATION / "baselines" / "event_cases.json")


def _section(content: str, heading: str, next_heading: str) -> str:
    start = content.index(heading)
    end = content.index(next_heading, start)
    return content[start:end]


def test_validation_documentation_lists_every_registered_case():
    documented = MATRIX.read_text(encoding="utf-8")
    missing = sorted(
        case_id
        for case_id in _registered_validation_case_ids()
        if case_id not in documented
    )

    assert not missing, (
        "validation/VALIDATION_MATRIX.md must list every registered validation case id; "
        f"missing: {missing}"
    )


def test_validation_documentation_lists_latest_manifest_results():
    documented = MATRIX.read_text(encoding="utf-8")
    latest_results = _section(
        documented,
        "## Latest Measured Results",
        "## External Orekit Baselines",
    )
    missing = sorted(
        case_id
        for case_id in _manifest_validation_case_ids()
        if case_id not in latest_results
    )

    assert not missing, (
        "validation/VALIDATION_MATRIX.md must include latest measured result rows for every "
        f"manifest-driven validation case; missing: {missing}"
    )
