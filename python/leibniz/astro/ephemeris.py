"""SPICE ephemeris backend for Leibniz n-body simulations."""

from __future__ import annotations

import os
from pathlib import Path
from threading import RLock
from typing import Any, Callable, Iterable, TypeVar

from .asteroids import ASTEROID_BODY_CATALOG, is_asteroid_body_name
from .catalog import BODY_CATALOG, BodyEntry
from .comets import COMET_BODY_CATALOG, is_comet_body_name

T = TypeVar("T")


def _get_native():
    """Lazily import the native module to avoid circular imports."""
    from leibniz.dynamics.native_gateway import _native
    if _native is None:
        raise ImportError(
            "Native module not available. Build with maturin first."
        )
    return _native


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

_loaded_kernel_files: set[str] = set()
_spk_coverage_cache: dict[int, tuple[tuple[float, float], ...]] = {}
_spice_lock = RLock()


def _loaded_spk_kernel_files() -> tuple[str, ...]:
    return tuple(name for name in KERNEL_FILES if name in _loaded_kernel_files and name.lower().endswith(".bsp"))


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
    with _spice_lock:
        cached = _spk_coverage_cache.get(spice_id)
        if cached is not None:
            return cached

        native = _get_native()
        kernel_paths = [str(KERNELS_DIR / name) for name in _loaded_spk_kernel_files()]
        intervals = tuple(
            tuple(iv) for iv in native.spice_spkcov(kernel_paths, spice_id)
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


def load_kernels(*, include_asteroids: bool = False, include_comets: bool = False) -> None:
    """Load SPICE kernel files needed for the current request."""
    with _spice_lock:
        native = _get_native()
        required_files = [*CORE_KERNEL_FILES, *STATION_KERNEL_FILES]
        if include_asteroids:
            required_files.extend(ASTEROID_KERNEL_FILES)
        if include_comets:
            required_files.extend(COMET_KERNEL_FILES)

        missing = [f for f in required_files if not (KERNELS_DIR / f).exists()]
        if missing:
            raise FileNotFoundError(
                f"Missing SPICE kernels in {KERNELS_DIR}: {missing}. "
                "Run `python _scripts/download_kernels.py` first."
            )

        loaded_new_file = False
        for f in required_files:
            if f in _loaded_kernel_files:
                continue
            native.spice_furnsh(str(KERNELS_DIR / f))
            _loaded_kernel_files.add(f)
            loaded_new_file = True

        if loaded_new_file:
            _spk_coverage_cache.clear()


def epoch_to_et(iso_str: str) -> float:
    """Convert an ISO 8601 UTC string to SPICE ephemeris time (ET)."""
    native = _get_native()
    return _with_spice_lock(native.spice_utc2et, iso_str)


def et_to_utc(epoch_et: float, fmt: str = "ISOC", prec: int = 3) -> str:
    """Convert SPICE ephemeris time (ET) to a UTC string."""
    native = _get_native()
    return _with_spice_lock(native.spice_et2utc, epoch_et, fmt, prec)


def get_body_state(body_name: str, epoch_et: float, observer: str = "sun") -> list[float]:
    """Return [x, y, z, vx, vy, vz] (km, km/s) in ECLIPJ2000 relative to *observer*."""
    load_kernels(
        include_asteroids=is_asteroid_body_name(body_name),
        include_comets=is_comet_body_name(body_name),
    )
    entry = _resolve_body_entry(body_name)
    observer_entry = _resolve_body_entry(observer)
    if entry.spice_id == observer_entry.spice_id:
        return [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    _assert_has_spk_coverage(body_name, entry, epoch_et)
    native = _get_native()
    try:
        state, _ = _with_spice_lock(
            native.spice_spkezr, str(entry.spice_id), epoch_et, "ECLIPJ2000", "NONE", str(observer_entry.spice_id)
        )
    except Exception as exc:
        _raise_spice_lookup_error(body_name, entry, epoch_et, exc)
    return [float(v) for v in state]


def body_fixed_frame_name(body_name: str) -> str:
    """Return canonical SPICE body-fixed frame name (e.g. IAU_EARTH)."""
    return f"IAU_{body_name.upper()}"


def validate_body_fixed_frame(body_name: str) -> str:
    """Return body-fixed frame name if known to loaded kernels, else raise."""
    native = _get_native()
    frame_name = body_fixed_frame_name(body_name)
    if _with_spice_lock(native.spice_namfrm, frame_name) == 0:
        raise ValueError(f"body-fixed frame '{frame_name}' is unavailable in loaded kernels")
    return frame_name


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
    load_kernels(
        include_asteroids=_requires_asteroid_kernels(body_names),
        include_comets=_requires_comet_kernels(body_names),
    )
    native = _get_native()
    observer_entry = _resolve_body_entry(observer)
    observer_id = str(observer_entry.spice_id)
    dt = (tf_offset - t0_offset) / max(n_samples - 1, 1)
    sample_times = [epoch_et + t0_offset + i * dt for i in range(n_samples)]

    bodies: dict[str, dict] = {}
    for name in body_names:
        entry = _resolve_body_entry(name)
        if entry.spice_id == observer_entry.spice_id:
            bodies[name] = {"positions": [[0.0, 0.0, 0.0]] * n_samples}
            continue
        positions = []
        for et in sample_times:
            _assert_has_spk_coverage(name, entry, et)
            try:
                pos, _ = _with_spice_lock(
                    native.spice_spkpos, str(entry.spice_id), et, "ECLIPJ2000", "NONE", observer_id
                )
                positions.append([pos[0], pos[1], pos[2]])
            except Exception as exc:
                _raise_spice_lookup_error(name, entry, et, exc)
        bodies[name] = {"positions": positions}

    return {"sample_times": sample_times, "bodies": bodies}


def get_body_positions_at_times(
    body_names: list[str],
    epoch_et: float,
    time_offsets: list[float],
) -> dict:
    """Compute body positions at specific time offsets from epoch_et.

    Use this when trajectory times are non-uniform (e.g. maneuver propagation).
    Returns {"sample_times": [...], "bodies": {name: {"positions": [[x,y,z], ...]}}}
    """
    load_kernels(
        include_asteroids=_requires_asteroid_kernels(body_names),
        include_comets=_requires_comet_kernels(body_names),
    )
    native = _get_native()
    sample_times = [epoch_et + t for t in time_offsets]

    bodies: dict[str, dict] = {}
    for name in body_names:
        entry = _resolve_body_entry(name)
        if entry.spice_id == 10:
            bodies[name] = {"positions": [[0.0, 0.0, 0.0]] * len(time_offsets)}
            continue
        positions = []
        for et in sample_times:
            _assert_has_spk_coverage(name, entry, et)
            try:
                pos, _ = _with_spice_lock(
                    native.spice_spkpos, str(entry.spice_id), et, "ECLIPJ2000", "NONE", "10"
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
    native = _get_native()
    fixed_frame = validate_body_fixed_frame(body_name)
    dt = (tf_offset - t0_offset) / max(n_samples - 1, 1)
    sample_times = [epoch_et + t0_offset + i * dt for i in range(n_samples)]
    rotations_flat: list[float] = []
    for et in sample_times:
        rot = _with_spice_lock(native.spice_pxform, from_frame, fixed_frame, et)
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
    "get_body_positions_at_times",
    "sample_body_fixed_rotations",
]
