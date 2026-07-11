"""Component-documentation completeness guards (M12).

Mirrors the style of ``test_validation_documentation.py``: pure text scans
over the repository, no native imports. Three guards:

1. every implemented operation in the ``leibniz-config`` registry catalog is
   mentioned somewhere in the component pages,
2. the five ADCS/RPO program pages carry the required section skeleton,
3. every new ADCS/RPO program module (M0-M12) is mentioned in the
   component pages.

If a guard exposes a genuine gap, fix it by editing the docs (add the
missing mention to the owning component page) — never by weakening the
lists below.
"""

from __future__ import annotations

import re
from pathlib import Path

import pytest


pytestmark = pytest.mark.validation


ROOT = Path(__file__).resolve().parents[3]
COMPONENT_DOCS_DIR = ROOT / ".agents" / "architecture" / "components" / "current"
REGISTRY_RS = ROOT / "native" / "config" / "src" / "registry.rs"

M12_COMPONENT_PAGES = (
    "environment.md",
    "attitude.md",
    "adcs.md",
    "rpo.md",
    "adcs-analysis.md",
)

REQUIRED_SECTIONS = (
    "Overview",
    "Native Core",
    "Validation Rules",
    "Cross-References",
)

# New ADCS/RPO program modules (M0-M12) that must be documented in the
# component pages. Do not remove entries to make the test pass; add the
# missing mention to the owning component page instead.
NEW_MODULE_SUBSTRINGS = (
    "environment/magnetics/igrf.rs",
    "environment/magnetics/dipole.rs",
    "environment/eclipse",
    "dynamics/attitude/state.rs",
    "dynamics/attitude/rigid_body.rs",
    "dynamics/attitude/composition.rs",
    "dynamics/attitude/reference_orbit.rs",
    "dynamics/attitude/commands.rs",
    "dynamics/attitude/torques",
    "dynamics/attitude/actuators",
    "adcs/pipeline.rs",
    "adcs/sensors",
    "adcs/estimation",
    "adcs/guidance",
    "adcs/control",
    "adcs/allocation",
    "adcs/simulation",
    "dynamics/rpo/relative.rs",
    "dynamics/rpo/cw.rs",
    "dynamics/rpo/target_ephemeris.rs",
    "dynamics/rpo/guidance.rs",
    "dynamics/rpo/safety.rs",
    "dynamics/rpo/docking.rs",
    "dynamics/rpo/sequencer.rs",
    "dynamics/rpo/navigation.rs",
    "dynamics/rpo/rcs_burns.rs",
    "analysis/adcs/telemetry.rs",
    "analysis/adcs/pointing.rs",
    "analysis/adcs/agility.rs",
    "analysis/adcs/budgets.rs",
    "analysis/adcs/achieved_access.rs",
    "analysis/adcs/requirements.rs",
    "math/numerics/quaternion.rs",
    "math/rng.rs",
    "mission/attitude.rs",
    "validation/baselines/leibniz_adcs",
    "validation/baselines/leibniz_rpo",
    "validation/baselines/leibniz_fov",
)


def _component_docs_text() -> str:
    return "\n".join(
        path.read_text(encoding="utf-8")
        for path in sorted(COMPONENT_DOCS_DIR.glob("*.md"))
    )


def _implemented_operation_names() -> list[str]:
    """Operation string literals of available registry catalog entries.

    Splits the registry source on the ``OperationInfo`` token, captures the
    string literal after the ``operation:`` token in each chunk, and skips
    chunks flagged ``availability: OperationAvailability::Unavailable``.
    """
    content = REGISTRY_RS.read_text(encoding="utf-8")
    names: list[str] = []
    for chunk in content.split("OperationInfo"):
        if "availability: OperationAvailability::Unavailable" in chunk:
            continue
        match = re.search(r'operation:\s*"([^"]+)"', chunk)
        if match:
            names.append(match.group(1))
    return names


def test_every_implemented_operation_is_documented():
    names = _implemented_operation_names()
    assert names, f"no implemented operations captured from {REGISTRY_RS}"

    docs = _component_docs_text()
    missing = sorted(name for name in names if name not in docs)
    assert not missing, (
        "every implemented operation in native/config/src/registry.rs must be "
        "mentioned in a component page under "
        ".agents/architecture/components/current/; "
        f"missing: {missing}"
    )


def test_m12_component_pages_have_required_sections():
    problems: list[str] = []
    for page in M12_COMPONENT_PAGES:
        path = COMPONENT_DOCS_DIR / page
        if not path.exists():
            problems.append(f"{page}: file missing")
            continue
        content = path.read_text(encoding="utf-8")
        for section in REQUIRED_SECTIONS:
            if section not in content:
                problems.append(f"{page}: missing section {section!r}")

    assert not problems, (
        "the M12 component pages must exist and carry the required section "
        f"skeleton; problems: {problems}"
    )


def test_new_modules_are_documented():
    docs = _component_docs_text()
    missing = sorted(
        substring for substring in NEW_MODULE_SUBSTRINGS if substring not in docs
    )
    assert not missing, (
        "every new ADCS/RPO program module must be mentioned in a component "
        "page under .agents/architecture/components/current/; "
        f"missing: {missing}"
    )
