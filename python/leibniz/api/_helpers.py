from typing import Any, Optional

import numpy as np

from ..catalog.bodies import BODY_CATALOG, LeibnizBody
from ..core.errors import ValidationError


def resolve_body(name: str) -> tuple[str, LeibnizBody]:
    """Resolve a body name to its catalog key and entry. Fails fast if unknown."""
    key = name.strip().lower()
    entry = BODY_CATALOG.get(key)
    if entry is None:
        raise ValidationError(f"Unknown body '{name}'.")
    return key, entry


def nullable_grid(grid: Any) -> list[list[Optional[float]]]:
    """Convert a numpy grid to a nested list, replacing non-finite values with None."""
    arr = np.asarray(grid, dtype=np.float64)
    return [
        [None if not np.isfinite(v) else float(v) for v in row]
        for row in arr
    ]


def safe_float(value: Any) -> Optional[float]:
    """Convert to float, returning None if the value is None or non-finite."""
    if value is None:
        return None
    f = float(value)
    return None if not np.isfinite(f) else f


def build_body_ephemeris_dict(
    body_names: list[str],
    epoch: float,
    time_offsets: list[float],
) -> dict:
    """Fetch body states at time offsets and return as ``{name: _native.Trajectory}`` dict.

    Uses the batch SPICE path for efficiency. Returns full 6-element state
    vectors so downstream frame transforms have access to velocities.
    """
    import leibniz._native as _native

    from ..core.ephemeris import EphemerisService

    ephemeris = EphemerisService.get()
    raw = ephemeris.get_body_positions_at_times(body_names, epoch, time_offsets)
    sample_times = raw["sample_times"]
    times_arr = np.asarray(sample_times, dtype=np.float64)
    return {
        name: _native.Trajectory(
            times_arr,
            np.asarray(data["positions"], dtype=np.float64),
            epoch_et=epoch,
        )
        for name, data in raw["bodies"].items()
    }
