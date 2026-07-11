"""Shared SPICE initialization for examples.

Call init_spice() at the top of any example that needs ephemeris data
(N-body dynamics, interplanetary transfers, frame transforms, etc.).
"""

from pathlib import Path

_INITIALIZED = False


def init_spice():
    """Initialize the SPICE backend and load standard kernels."""
    global _INITIALIZED
    if _INITIALIZED:
        return

    import leibniz._native as _native

    root = Path(__file__).resolve().parents[2]

    # Locate the CSPICE shared library in the virtual environment
    candidates = (
        list(root.glob(".venv/**/cspice.dll"))
        + list(root.glob(".venv/**/libcspice.*"))
    )
    if not candidates:
        raise RuntimeError(
            "Could not find cspice library. "
            "Ensure CSPICE is installed in the .venv."
        )

    _native.init_spice_backend(str(candidates[0]))

    # Load standard kernels (leap seconds, planetary constants, ephemeris)
    ctx = _native.Context.spice()
    kernel_dir = root / "data" / "kernels"
    if kernel_dir.is_dir():
        for pattern in ["*.tls", "*.tpc", "de440s.bsp", "*.bpc"]:
            for kf in sorted(kernel_dir.glob(pattern)):
                ctx.load_kernel(str(kf))

    _INITIALIZED = True
