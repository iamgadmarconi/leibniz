"""Source-level contracts for the shipped SPICE-backed examples."""

from __future__ import annotations

import ast
from pathlib import Path

import pytest


EXAMPLES_ROOT = Path(__file__).resolve().parents[2] / "examples" / "python"
SPICE_EXAMPLES = tuple(
    path
    for path in sorted(EXAMPLES_ROOT.glob("*.py"))
    if "from _init_spice import init_spice" in path.read_text(encoding="utf-8")
)


def test_spice_initializer_loads_kernels_through_a_spice_context():
    source = (EXAMPLES_ROOT / "_init_spice.py").read_text(encoding="utf-8")

    assert "ctx = _native.Context.spice()" in source


@pytest.mark.parametrize("example_path", SPICE_EXAMPLES, ids=lambda path: path.stem)
def test_spice_example_constructs_an_explicit_spice_context(example_path: Path):
    tree = ast.parse(
        example_path.read_text(encoding="utf-8"), filename=str(example_path)
    )
    calls = [node.func for node in ast.walk(tree) if isinstance(node, ast.Call)]
    direct_context_calls = [
        call for call in calls if isinstance(call, ast.Name) and call.id == "Context"
    ]
    spice_context_calls = [
        call
        for call in calls
        if isinstance(call, ast.Attribute)
        and call.attr == "spice"
        and isinstance(call.value, ast.Name)
        and call.value.id == "Context"
    ]

    assert not direct_context_calls
    assert spice_context_calls
