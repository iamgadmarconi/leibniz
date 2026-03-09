"""SPICE ephemeris backend for Leibniz n-body simulations."""

from __future__ import annotations

from pathlib import Path
from threading import RLock
from typing import Any, Callable, Iterable, TypeVar

import spiceypy

from .catalog import BODY_CATALOG, BodyEntry

T = TypeVar("T")


class EphemerisUnavailableError(Exception):
    """Raised when SPICE has no ephemeris data for a body at the requested time."""

    def __init__(self, body_name: str, detail: str) -> None:
        self.body_name = body_name
        self.detail = detail
        super().__init__(f"Ephemeris unavailable for {body_name}: {detail}")


KERNELS_DIR = Path(__file__).resolve().parents[3] / "data" / "kernels"

KERNEL_FILES = [
    "naif0012.tls",
    "pck00011.tpc",
    "gm_de440.tpc",
    "de440s.bsp",
    "mar099.bsp",
    "jup365.bsp",   # Regular satellites (Io, Europa, Ganymede, Callisto)
    "jup347.bsp",   # Irregular satellites (Himalia, Leda, ...)
    "sat441.bsp",   # Mimas, Enceladus, Tethys, Dione, Rhea, Titan, Hyperion, Iapetus, Phoebe, Helene
    "ura182.bsp",   # Uranus, Ariel, Umbriel, Titania, Oberon, Miranda, Puck
    "nep095.bsp",
    "plu060.bsp",   # Pluto
    "codes_300ast_20100725.bsp",
]
SPK_KERNEL_FILES = tuple(name for name in KERNEL_FILES if name.lower().endswith(".bsp"))

_kernels_loaded = False
_spk_coverage_cache: dict[int, tuple[tuple[float, float], ...]] = {}
_spice_lock = RLock()


def _with_spice_lock(fn: Callable[..., T], /, *args: Any, **kwargs: Any) -> T:
    with _spice_lock:
        return fn(*args, **kwargs)


def _get_spk_coverage_intervals(spice_id: int) -> tuple[tuple[float, float], ...]:
    with _spice_lock:
        cached = _spk_coverage_cache.get(spice_id)
        if cached is not None:
            return cached

        cover = spiceypy.cell_double(200000)
        for kernel_name in SPK_KERNEL_FILES:
            kernel_path = KERNELS_DIR / kernel_name
            try:
                _with_spice_lock(spiceypy.spkcov, str(kernel_path), spice_id, cover)
            except spiceypy.utils.exceptions.SpiceSPKINSUFFDATA:
                continue

        intervals = tuple(
            tuple(float(value) for value in _with_spice_lock(spiceypy.wnfetd, cover, idx))
            for idx in range(_with_spice_lock(spiceypy.wncard, cover))
        )
        _spk_coverage_cache[spice_id] = intervals
        return intervals


def _sample_coverage_bounds(intervals: Iterable[tuple[float, float]]) -> str:
    interval_list = list(intervals)
    if not interval_list:
        return "no SPK coverage intervals found"
    first_left, first_right = interval_list[0]
    last_left, last_right = interval_list[-1]
    return (
        f"coverage starts at ET {first_left:.6f} and ends at ET {last_right:.6f} "
        f"across {len(interval_list)} interval(s)"
    )


def _coverage_summary(spice_id: int) -> str:
    return _sample_coverage_bounds(_get_spk_coverage_intervals(spice_id))


def _has_spk_coverage(spice_id: int, epoch_et: float) -> bool:
    sample_et = float(epoch_et)
    for left, right in _get_spk_coverage_intervals(spice_id):
        if left <= sample_et <= right:
            return True
    return False


def _assert_has_spk_coverage(body_name: str, entry: BodyEntry, epoch_et: float) -> None:
    if _has_spk_coverage(entry.spice_id, epoch_et):
        return
    raise EphemerisUnavailableError(
        body_name,
        (
            f"no SPK coverage for SPICE ID {entry.spice_id} at ET {float(epoch_et):.6f}; "
            f"{_coverage_summary(entry.spice_id)}"
        ),
    )


def _raise_spice_lookup_error(body_name: str, entry: BodyEntry, epoch_et: float, exc: Exception) -> None:
    message = str(exc).strip() or exc.__class__.__name__
    raise EphemerisUnavailableError(
        body_name,
        (
            f"SPICE lookup failed for SPICE ID {entry.spice_id} at ET {float(epoch_et):.6f}: "
            f"{message}. {_coverage_summary(entry.spice_id)}"
        ),
    ) from exc


def load_kernels() -> None:
    """Load SPICE kernel files. No-op if already loaded."""
    global _kernels_loaded
    with _spice_lock:
        if _kernels_loaded:
            return

        missing = [f for f in KERNEL_FILES if not (KERNELS_DIR / f).exists()]
        if missing:
            raise FileNotFoundError(
                f"Missing SPICE kernels in {KERNELS_DIR}: {missing}. "
                "Run `python _scripts/download_kernels.py` first."
            )

        for f in KERNEL_FILES:
            spiceypy.furnsh(str(KERNELS_DIR / f))

        _spk_coverage_cache.clear()
        _kernels_loaded = True


def epoch_to_et(iso_str: str) -> float:
    """Convert an ISO 8601 UTC string to SPICE ephemeris time (ET)."""
    return _with_spice_lock(spiceypy.utc2et, iso_str)


def get_body_state(body_name: str, epoch_et: float) -> list[float]:
    """Return [x, y, z, vx, vy, vz] (km, km/s) in ECLIPJ2000 relative to Sun."""
    entry = BODY_CATALOG[body_name.lower()]
    if entry.spice_id == 10:
        return [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    _assert_has_spk_coverage(body_name, entry, epoch_et)
    try:
        state, _ = _with_spice_lock(
            spiceypy.spkezr, str(entry.spice_id), epoch_et, "ECLIPJ2000", "NONE", "10"
        )
    except Exception as exc:
        _raise_spice_lookup_error(body_name, entry, epoch_et, exc)
    return [float(v) for v in state]


def body_fixed_frame_name(body_name: str) -> str:
    """Return canonical SPICE body-fixed frame name (e.g. IAU_EARTH)."""
    return f"IAU_{body_name.upper()}"


def validate_body_fixed_frame(body_name: str) -> str:
    """Return body-fixed frame name if known to loaded kernels, else raise."""
    frame_name = body_fixed_frame_name(body_name)
    if _with_spice_lock(spiceypy.namfrm, frame_name) == 0:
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
            _assert_has_spk_coverage(name, entry, et)
            try:
                pos, _ = _with_spice_lock(
                    spiceypy.spkpos, str(entry.spice_id), et, "ECLIPJ2000", "NONE", "10"
                )
                positions.append([pos[0], pos[1], pos[2]])
            except Exception as exc:
                _raise_spice_lookup_error(name, entry, et, exc)
        bodies[name] = {"positions": positions}

    return {"sample_times": sample_times, "bodies": bodies}


def sample_body_fixed_rotations(
    body_name: str,
    epoch_et: float,
    t0_offset: float,
    tf_offset: float,
    n_samples: int,
    from_frame: str = "ECLIPJ2000",
) -> dict:
    """Sample inertial->body-fixed rotation matrices over a time span.

    Returns {
      "sample_times": [ET...],
      "rotations_flat": [r00,r01,...,r22, r00,r01,...] row-major
    }.
    """
    load_kernels()
    fixed_frame = validate_body_fixed_frame(body_name)
    dt = (tf_offset - t0_offset) / max(n_samples - 1, 1)
    sample_times = [epoch_et + t0_offset + i * dt for i in range(n_samples)]
    rotations_flat: list[float] = []
    for et in sample_times:
        rot = _with_spice_lock(spiceypy.pxform, from_frame, fixed_frame, et)
        rotations_flat.extend(
            [
                float(rot[0][0]),
                float(rot[0][1]),
                float(rot[0][2]),
                float(rot[1][0]),
                float(rot[1][1]),
                float(rot[1][2]),
                float(rot[2][0]),
                float(rot[2][1]),
                float(rot[2][2]),
            ]
        )
    return {"sample_times": sample_times, "rotations_flat": rotations_flat}


__all__ = [
    "BodyEntry",
    "BODY_CATALOG",
    "EphemerisUnavailableError",
    "KERNELS_DIR",
    "KERNEL_FILES",
    "load_kernels",
    "epoch_to_et",
    "get_body_state",
    "body_fixed_frame_name",
    "validate_body_fixed_frame",
    "get_body_positions",
    "sample_body_fixed_rotations",
]
