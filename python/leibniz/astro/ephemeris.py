"""SPICE ephemeris backend for Leibniz n-body simulations.

This module delegates to :class:`~leibniz.ephemeris.EphemerisService` for all
SPICE operations. The public function signatures are preserved for backward
compatibility.
"""

from __future__ import annotations

import os
from pathlib import Path
from threading import RLock
from typing import Any, Callable, Iterable, TypeVar

from .asteroids import ASTEROID_BODY_CATALOG, is_asteroid_body_name
from .catalog import BODY_CATALOG, BodyEntry
from .comets import COMET_BODY_CATALOG, is_comet_body_name

T = TypeVar("T")


def _get_service():
    """Return the EphemerisService singleton."""
    from leibniz.ephemeris import EphemerisService
    return EphemerisService.get()


class EphemerisUnavailableError(Exception):
    """Raised when SPICE has no ephemeris data for a body at the requested time."""

    def __init__(self, body_name: str, detail: str) -> None:
        self.body_name = body_name
        self.detail = detail
        super().__init__(f"Ephemeris unavailable for {body_name}: {detail}")


def _resolve_kernels_dir() -> Path:
    """Resolve data/kernels path. Works when package is in repo or installed via pip."""
    if path := os.environ.get("LEIBNIZ_KERNELS"):
        return Path(path)
    if path := os.environ.get("LEIBNIZ_DATA"):
        return Path(path) / "kernels"
    # Walk up from __file__ until we find a directory containing data/kernels
    for p in Path(__file__).resolve().parents:
        candidate = p / "data" / "kernels"
        if candidate.is_dir():
            return candidate
    # Fallback for repo layout: python/leibniz/astro/ephemeris.py -> parents[3] = repo root
    return Path(__file__).resolve().parents[3] / "data" / "kernels"


KERNELS_DIR = _resolve_kernels_dir()

CORE_KERNEL_FILES = [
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
]
ASTEROID_KERNEL_FILES = [
    "codes_300ast_20100725.tf",
    "codes_300ast_20100725.bsp",
]
COMET_KERNEL_FILES = [
    "halley_1p.bsp",
    "encke_2p.bsp",
    "c-g_67p.bsp",
    "tempel1_9p.bsp",
    "wild2_81p.bsp",
    "borrelly_19p.bsp",
]
STATION_KERNEL_FILES = [
    "earth_latest_high_prec.bpc",          # Earth orientation (ITRF93 ↔ J2000 rotation)
    "earth_2025_250826_2125_predict.bpc",  # Long-range predict fallback (~2025-2125)
    "earthstns_itrf93_201023.bsp",
]
KERNEL_FILES = [*CORE_KERNEL_FILES, *ASTEROID_KERNEL_FILES, *COMET_KERNEL_FILES, *STATION_KERNEL_FILES]

# Legacy global state — kept for backward compatibility with code that
# accesses these directly (e.g., ground_stations.py).
_loaded_kernel_files: set[str] = set()
_spk_coverage_cache: dict[int, tuple[tuple[float, float], ...]] = {}
_spice_lock = RLock()


def _loaded_spk_kernel_files() -> tuple[str, ...]:
    svc = _get_service()
    return svc.loaded_spk_files()


def _resolve_body_entry(body_name: str) -> BodyEntry:
    key = str(body_name).strip().lower()
    entry = BODY_CATALOG.get(key)
    if entry is not None:
        return entry
    entry = ASTEROID_BODY_CATALOG.get(key)
    if entry is not None:
        return entry
    entry = COMET_BODY_CATALOG.get(key)
    if entry is not None:
        return entry
    raise KeyError(key)


def _requires_asteroid_kernels(body_names: Iterable[str]) -> bool:
    return any(is_asteroid_body_name(name) for name in body_names)


def _requires_comet_kernels(body_names: Iterable[str]) -> bool:
    return any(is_comet_body_name(name) for name in body_names)


def _with_spice_lock(fn: Callable[..., T], /, *args: Any, **kwargs: Any) -> T:
    with _spice_lock:
        return fn(*args, **kwargs)


def _get_spk_coverage_intervals(spice_id: int) -> tuple[tuple[float, float], ...]:
    svc = _get_service()
    return svc.get_spk_coverage(spice_id)


def _sample_coverage_bounds(intervals: Iterable[tuple[float, float]]) -> str:
    return EphemerisService._coverage_bounds_str(intervals)


def _coverage_summary(spice_id: int) -> str:
    return _sample_coverage_bounds(_get_spk_coverage_intervals(spice_id))


def _has_spk_coverage(spice_id: int, epoch_et: float) -> bool:
    svc = _get_service()
    return svc.has_coverage(spice_id, float(epoch_et))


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


# ---------------------------------------------------------------------------
# Public API — delegates to EphemerisService
# ---------------------------------------------------------------------------

# Import EphemerisService lazily to avoid circular imports
from leibniz.ephemeris import EphemerisService as _EphemerisService


def load_kernels(*, include_asteroids: bool = False, include_comets: bool = False) -> None:
    """Load SPICE kernel files needed for the current request."""
    svc = _get_service()
    svc.load_kernels(include_asteroids=include_asteroids, include_comets=include_comets)
    # Sync legacy global state
    _loaded_kernel_files.update(svc._loaded_kernels)


def epoch_to_et(iso_str: str) -> float:
    """Convert an ISO 8601 UTC string to SPICE ephemeris time (ET)."""
    return _get_service().epoch_to_et(iso_str)


def et_to_utc(epoch_et: float, fmt: str = "ISOC", prec: int = 3) -> str:
    """Convert SPICE ephemeris time (ET) to a UTC string."""
    return _get_service().et_to_utc(epoch_et, fmt, prec)


def get_body_state(body_name: str, epoch_et: float, observer: str = "sun") -> list[float]:
    """Return [x, y, z, vx, vy, vz] (km, km/s) in ECLIPJ2000 relative to *observer*."""
    try:
        return _get_service().get_body_state(body_name, epoch_et, observer)
    except Exception as exc:
        # Preserve EphemerisUnavailableError for backward compatibility
        if not isinstance(exc, EphemerisUnavailableError):
            entry = _resolve_body_entry(body_name)
            _raise_spice_lookup_error(body_name, entry, epoch_et, exc)
        raise


def body_fixed_frame_name(body_name: str) -> str:
    """Return canonical SPICE body-fixed frame name (e.g. IAU_EARTH)."""
    return f"IAU_{body_name.upper()}"


def validate_body_fixed_frame(body_name: str) -> str:
    """Return body-fixed frame name if known to loaded kernels, else raise."""
    return _get_service().validate_body_fixed_frame(body_name)


def get_body_positions(
    body_names: list[str],
    epoch_et: float,
    t0_offset: float,
    tf_offset: float,
    n_samples: int,
    observer: str = "sun",
) -> dict:
    """Compute body positions over a time span relative to epoch_et.

    Returns {"sample_times": [...], "bodies": {name: {"positions": [[x,y,z], ...]}}}
    """
    try:
        return _get_service().get_body_positions(
            body_names, epoch_et, t0_offset, tf_offset, n_samples, observer,
        )
    except Exception as exc:
        if not isinstance(exc, (EphemerisUnavailableError, FileNotFoundError)):
            raise
        raise


def get_body_positions_at_times(
    body_names: list[str],
    epoch_et: float,
    time_offsets: list[float],
) -> dict:
    """Compute body positions at specific time offsets from epoch_et.

    Returns {"sample_times": [...], "bodies": {name: {"positions": [[x,y,z], ...]}}}
    """
    return _get_service().get_body_positions_at_times(body_names, epoch_et, time_offsets)


def sample_body_fixed_rotations(
    body_name: str,
    epoch_et: float,
    t0_offset: float,
    tf_offset: float,
    n_samples: int,
    from_frame: str = "ECLIPJ2000",
) -> dict:
    """Sample inertial->body-fixed rotation matrices over a time span."""
    return _get_service().sample_body_fixed_rotations(
        body_name, epoch_et, t0_offset, tf_offset, n_samples, from_frame,
    )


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
    "get_body_positions_at_times",
    "sample_body_fixed_rotations",
]
