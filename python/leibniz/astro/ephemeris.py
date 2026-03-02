"""SPICE ephemeris backend for Leibniz n-body simulations."""

from __future__ import annotations

from pathlib import Path

import spiceypy

from .catalog import BODY_CATALOG, BodyEntry

KERNELS_DIR = Path(__file__).resolve().parents[3] / "data" / "kernels"

KERNEL_FILES = [
    "de440s.bsp",
    "naif0012.tls",
    "pck00011.tpc",
]

_kernels_loaded = False


def load_kernels() -> None:
    """Load SPICE kernel files. No-op if already loaded."""
    global _kernels_loaded
    if _kernels_loaded:
        return

    missing = [f for f in KERNEL_FILES if not (KERNELS_DIR / f).exists()]
    if missing:
        raise FileNotFoundError(
            f"Missing SPICE kernels in {KERNELS_DIR}: {missing}. "
            "Run `python scripts/download_kernels.py` first."
        )

    for f in KERNEL_FILES:
        spiceypy.furnsh(str(KERNELS_DIR / f))

    _kernels_loaded = True


def epoch_to_et(iso_str: str) -> float:
    """Convert an ISO 8601 UTC string to SPICE ephemeris time (ET)."""
    return spiceypy.utc2et(iso_str)


def get_body_state(body_name: str, epoch_et: float) -> list[float]:
    """Return [x, y, z, vx, vy, vz] (km, km/s) in ECLIPJ2000 relative to Sun."""
    entry = BODY_CATALOG[body_name.lower()]
    if entry.spice_id == 10:
        return [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    state, _ = spiceypy.spkezr(str(entry.spice_id), epoch_et, "ECLIPJ2000", "NONE", "10")
    return [float(v) for v in state]


def body_fixed_frame_name(body_name: str) -> str:
    """Return canonical SPICE body-fixed frame name (e.g. IAU_EARTH)."""
    return f"IAU_{body_name.upper()}"


def validate_body_fixed_frame(body_name: str) -> str:
    """Return body-fixed frame name if known to loaded kernels, else raise."""
    frame_name = body_fixed_frame_name(body_name)
    if spiceypy.namfrm(frame_name) == 0:
        raise ValueError(f"body-fixed frame '{frame_name}' is unavailable in loaded kernels")
    return frame_name


def get_body_positions(
    body_names: list[str],
    epoch_et: float,
    t0_offset: float,
    tf_offset: float,
    n_samples: int,
) -> dict:
    """Compute body positions over a time span relative to epoch_et.

    Returns {"sample_times": [...], "bodies": {name: {"positions": [[x,y,z], ...]}}}
    """
    dt = (tf_offset - t0_offset) / max(n_samples - 1, 1)
    sample_times = [epoch_et + t0_offset + i * dt for i in range(n_samples)]

    bodies: dict[str, dict] = {}
    for name in body_names:
        entry = BODY_CATALOG[name.lower()]
        if entry.spice_id == 10:
            bodies[name] = {"positions": [[0.0, 0.0, 0.0]] * n_samples}
            continue
        positions = []
        for et in sample_times:
            pos, _ = spiceypy.spkpos(
                str(entry.spice_id), et, "ECLIPJ2000", "NONE", "10"
            )
            positions.append([pos[0], pos[1], pos[2]])
        bodies[name] = {"positions": positions}

    return {"sample_times": sample_times, "bodies": bodies}


__all__ = [
    "BodyEntry",
    "BODY_CATALOG",
    "KERNELS_DIR",
    "KERNEL_FILES",
    "load_kernels",
    "epoch_to_et",
    "get_body_state",
    "body_fixed_frame_name",
    "validate_body_fixed_frame",
    "get_body_positions",
]
