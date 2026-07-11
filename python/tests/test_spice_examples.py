"""Source and runtime contracts for the shipped Python examples."""

from __future__ import annotations

import ast
import os
import subprocess
import sys
from pathlib import Path

import pytest


EXAMPLES_ROOT = Path(__file__).resolve().parents[2] / "examples" / "python"
SPICE_EXAMPLES = tuple(
    path
    for path in sorted(EXAMPLES_ROOT.glob("*.py"))
    if "from _init_spice import init_spice" in path.read_text(encoding="utf-8")
)

NUMBERED_EXAMPLES = tuple(sorted(EXAMPLES_ROOT.glob("[0-9][0-9]_*.py")))
RUNTIME_OUTPUT_EXPECTATIONS = {
    "02_orbital_maneuvers.py": "apoapsis alt  = 800.0 km",
    "04_cr3bp_analysis.py": "First tube:",
    "18_comms_relay_visibility.py": "All visibility checks passed",
    "19_comms_constrained_links.py": "All constrained comms link invariants hold",
}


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


@pytest.mark.parametrize("example_path", NUMBERED_EXAMPLES, ids=lambda path: path.stem)
def test_numbered_example_executes_successfully(example_path: Path):
    env = os.environ.copy()
    env["MPLBACKEND"] = "Agg"
    completed = subprocess.run(
        [sys.executable, example_path.name],
        cwd=EXAMPLES_ROOT,
        env=env,
        capture_output=True,
        text=True,
        timeout=180,
    )

    output = f"{completed.stdout}\n{completed.stderr}"
    assert completed.returncode == 0, output
    if expected_output := RUNTIME_OUTPUT_EXPECTATIONS.get(example_path.name):
        assert expected_output in completed.stdout, output
