"""Shared test fixtures — SPICE initialization and kernel loading."""

from pathlib import Path

import pytest

import leibniz._native as _native

_SPICE_INITIALIZED = False


def _init_spice():
    """Initialize the SPICE backend and load standard kernels once per session."""
    global _SPICE_INITIALIZED
    if _SPICE_INITIALIZED:
        return

    root = Path(__file__).resolve().parents[2]

    # Find cspice DLL/shared library
    candidates = list(root.glob(".venv/**/cspice.dll")) + list(
        root.glob(".venv/**/libcspice.*")
    )
    if not candidates:
        pytest.skip("cspice library not found in .venv — skipping integration tests")
    _native.init_spice_backend(str(candidates[0]))

    # Load standard kernels
    kernel_dir = root / "data" / "kernels"
    if kernel_dir.is_dir():
        ctx = _native.Context.spice()
        for pattern in ["*.tls", "*.tpc", "de440s.bsp", "*.bpc"]:
            for kf in sorted(kernel_dir.glob(pattern)):
                ctx.load_kernel(str(kf))

    _SPICE_INITIALIZED = True


def pytest_configure(config):
    """Called early during pytest startup — init SPICE before collection."""
    _init_spice()
