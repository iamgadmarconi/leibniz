from __future__ import annotations

import json
from pathlib import Path

import pytest

from leibniz.api.runtime.context import Context


_PARITY_CASES = (
    Path(__file__).resolve().parents[3]
    / "validation"
    / "cases"
    / "custom_body_registration.json"
)


def _registration_cases() -> list[dict[str, object]]:
    return json.loads(_PARITY_CASES.read_text(encoding="utf-8"))["cases"]


@pytest.mark.parametrize(
    "case", _registration_cases(), ids=lambda case: str(case["id"])
)
def test_custom_body_registration_matches_shared_cli_cases(
    case: dict[str, object],
) -> None:
    context = Context.from_environment()
    arguments = {
        "naif_id": int(case["naif_id"]),
        "mu_km3_s2": float(case["mu_km3_s2"]),
        "radius_km": float(case["radius_km"]),
        "registration_policy": str(case["registration_policy"]),
    }

    if case["outcome"] == "success":
        assert context.add_body(str(case["name"]), **arguments) == case["canonical_key"]
    else:
        with pytest.raises(ValueError, match=str(case["message_contains"])):
            context.add_body(str(case["name"]), **arguments)
