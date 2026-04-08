"""Centralized SPICE ephemeris service.

.. deprecated::
    This module is deprecated. All SPICE operations are moving to
    ``Context`` methods on the native ``_native.Context`` object.
    leibniz-server should migrate to ``Context.body_states_batch()``,
    ``Context.body_spin_angles()``, etc. Once the server is migrated,
    this module will be deleted.

Consolidates all SPICE kernel management and body state queries into a
single thread-safe singleton, replacing the scattered global state in
``astro/ephemeris.py``.
"""

from __future__ import annotations

import os
from pathlib import Path
from threading import Lock, RLock
from typing import ClassVar, Iterable

import leibniz._native as _native

from .errors import EphemerisError
from ..catalog.base import LeibnizObject
from ..catalog.bodies import BODY_CATALOG
from ..catalog.groundstations import GROUND_STATION_CATALOG
from ..catalog.asteroids import is_asteroid_body_name, ASTEROID_CATALOG
from ..catalog.comets import is_comet_body_name, COMET_CATALOG
from ..types.models.frames import ReferenceFrame


def _init_spice() -> None:
    """Load CSPICE shared library for the native module."""
    import sys
    try:
        import spiceypy
        utils_dir = Path(spiceypy.__file__).parent / "utils"
        if sys.platform == "win32":
            lib_path = utils_dir / "cspice.dll"
        elif sys.platform == "darwin":
            lib_path = utils_dir / "libcspice.dylib"
        else:
            lib_path = utils_dir / "libcspice.so"
        if lib_path.exists():
            _native.init_spice_backend(str(lib_path))
    except (ImportError, Exception):
        pass

CORE_KERNEL_FILES = [
    "naif0012.tls",
    "pck00011.tpc",
    "gm_de440.tpc",
    "de440.bsp",
    "mar099.bsp",
    "jup365.bsp",
    "jup347.bsp",
    "sat441.bsp",
    "ura182.bsp",
    "nep095.bsp",
    "nep097.bsp",
    "plu060.bsp",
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
    "earth_latest_high_prec.bpc",
    "earth_2025_250826_2125_predict.bpc",
    "earthstns_itrf93_201023.bsp",
]

# ---------------------------------------------------------------------------
# Kernel file lists
# ---------------------------------------------------------------------------


def _resolve_kernels_dir() -> Path:
    """Resolve ``data/kernels`` path from environment or repo layout."""
    if path := os.environ.get("LEIBNIZ_KERNELS"):
        return Path(path)
    if path := os.environ.get("LEIBNIZ_DATA"):
        return Path(path) / "kernels"
    for p in Path(__file__).resolve().parents:
        candidate = p / "data" / "kernels"
        if candidate.is_dir():
            return candidate
    return Path(__file__).resolve().parents[2] / "data" / "kernels"


class EphemerisService:
    """Thread-safe singleton for SPICE kernel management and body state queries."""

    _instance: ClassVar[EphemerisService | None] = None
    _init_lock: ClassVar[Lock] = Lock()

    def __init__(self, *, kernels_dir: Path | None = None) -> None:
        self._lock = RLock()
        self._loaded_kernels: set[str] = set()
        self._coverage_cache: dict[int, tuple[tuple[float, float], ...]] = {}
        self._kernels_dir = kernels_dir or _resolve_kernels_dir()

        self.load_kernels(
            include_asteroids=True,
            include_comets=True,
        )

    @classmethod
    def get(cls) -> EphemerisService:
        """Return the singleton EphemerisService."""
        if cls._instance is not None:
            return cls._instance
        with cls._init_lock:
            if cls._instance is not None:
                return cls._instance
            _init_spice()
            cls._instance = cls()
            return cls._instance

    # ------------------------------------------------------------------
    # Kernel management
    # ------------------------------------------------------------------

    @property
    def kernels_dir(self) -> Path:
        return self._kernels_dir

    def load_kernels(
        self,
        *,
        include_asteroids: bool = False,
        include_comets: bool = False,
    ) -> None:
        """Load SPICE kernel files needed for the current request."""
        with self._lock:
            required = [*CORE_KERNEL_FILES, *STATION_KERNEL_FILES]
            if include_asteroids:
                required.extend(ASTEROID_KERNEL_FILES)
            if include_comets:
                required.extend(COMET_KERNEL_FILES)

            missing = [f for f in required if not (self._kernels_dir / f).exists()]
            if missing:
                raise FileNotFoundError(
                    f"Missing SPICE kernels in {self._kernels_dir}: {missing}. "
                    "Run `python scripts/download_kernels.py` first."
                )

            loaded_new = False
            for f in required:
                if f in self._loaded_kernels:
                    continue
                _native.spice_furnsh(str(self._kernels_dir / f))
                self._loaded_kernels.add(f)
                loaded_new = True

            if loaded_new:
                self._coverage_cache.clear()

    def loaded_spk_files(self) -> tuple[str, ...]:
        return tuple(
            name for name in self._loaded_kernels
            if name.lower().endswith(".bsp")
        )

    # ------------------------------------------------------------------
    # Time conversion
    # ------------------------------------------------------------------

    def epoch_to_et(self, iso_str: str) -> float:
        """Convert ISO 8601 UTC → SPICE ephemeris time (ET)."""
        with self._lock:
            return _native.spice_utc2et(iso_str)

    def et_to_utc(self, epoch: float, fmt: str = "ISOC", prec: int = 3) -> str:
        """Convert SPICE ET → UTC string."""
        with self._lock:
            return _native.spice_et2utc(epoch, fmt, prec)

    # ------------------------------------------------------------------
    # Body resolution
    # ------------------------------------------------------------------

    def resolve_body(self, name: str) -> LeibnizObject:
        """Resolve a body name to its catalog entry.

        Searches BODY_CATALOG, ASTEROID_BODY_CATALOG, and COMET_BODY_CATALOG.
        """
        key = str(name).strip().lower()
        entry = BODY_CATALOG.get(key)
        if entry is not None:
            return entry
        entry = ASTEROID_CATALOG.get(key)
        if entry is not None:
            return entry
        entry = COMET_CATALOG.get(key)
        if entry is not None:
            return entry
        raise KeyError(f"Unknown body: {name}")

    # ------------------------------------------------------------------
    # SPK coverage
    # ------------------------------------------------------------------

    def get_spk_coverage(self, spice_id: int) -> tuple[tuple[float, float], ...]:
        """Return SPK coverage intervals for a SPICE ID."""
        with self._lock:
            cached = self._coverage_cache.get(spice_id)
            if cached is not None:
                return cached
            kernel_paths = [
                str(self._kernels_dir / name) for name in self.loaded_spk_files()
            ]
            intervals = tuple(
                tuple(iv) for iv in _native.spice_spkcov(kernel_paths, spice_id)
            )
            self._coverage_cache[spice_id] = intervals
            return intervals

    def has_coverage(self, spice_id: int, et: float) -> bool:
        """Check if a SPICE ID has SPK coverage at a given epoch."""
        for left, right in self.get_spk_coverage(spice_id):
            if left <= float(et) <= right:
                return True
        return False

    def _assert_coverage(self, body_name: str, spice_id: int, et: float) -> None:
        if self.has_coverage(spice_id, et):
            return
        intervals = self.get_spk_coverage(spice_id)
        detail = self._coverage_bounds_str(intervals)
        raise EphemerisError(
            f"No SPK coverage for {body_name} (SPICE ID {spice_id}) "
            f"at ET {float(et):.6f}; {detail}"
        )

    @staticmethod
    def _coverage_bounds_str(intervals: Iterable[tuple[float, float]]) -> str:
        interval_list = list(intervals)
        if not interval_list:
            return "no SPK coverage intervals found"
        first_left, _ = interval_list[0]
        _, last_right = interval_list[-1]
        return (
            f"coverage starts at ET {first_left:.6f} and ends at ET {last_right:.6f} "
            f"across {len(interval_list)} interval(s)"
        )

    # ------------------------------------------------------------------
    # State queries
    # ------------------------------------------------------------------

    def get_body_state(
        self,
        body: str,
        et: float,
        observer: str = "sun",
        frame: ReferenceFrame = ReferenceFrame.ECLIPJ2000,
    ) -> list[float]:
        """Return [x,y,z,vx,vy,vz] (km, km/s) in *frame* relative to *observer*."""
        entry = self.resolve_body(body)
        observer_entry = self.resolve_body(observer)
        if entry.spice_id == observer_entry.spice_id:
            return [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

        self._assert_coverage(body, entry.spice_id, et)
        with self._lock:
            try:
                state, _ = _native.spice_spkezr(
                    str(entry.spice_id), et, frame.value, "NONE",
                    str(observer_entry.spice_id),
                )
            except Exception as exc:
                raise EphemerisError(
                    f"SPICE lookup failed for {body} (ID {entry.spice_id}) "
                    f"at ET {float(et):.6f}: {exc}"
                ) from exc
        return [float(v) for v in state]

    def get_body_positions(
        self,
        body_names: list[str],
        epoch: float,
        t0_offset: float,
        tf_offset: float,
        n_samples: int,
        observer: str = "sun",
    ) -> dict:
        """Compute body positions over a time span.

        Returns ``{"sample_times": [...], "bodies": {name: {"positions": [[x,y,z], ...]}}}``.
        """
        observer_entry = self.resolve_body(observer)
        observer_id = str(observer_entry.spice_id)
        dt = (tf_offset - t0_offset) / max(n_samples - 1, 1)
        sample_times = [epoch + t0_offset + i * dt for i in range(n_samples)]

        # Build targets for batch call, separating observer==target bodies
        targets = []
        zero_bodies = []
        for name in body_names:
            entry = self.resolve_body(name)
            if entry.spice_id == observer_entry.spice_id:
                zero_bodies.append(name)
            else:
                self._assert_coverage(name, entry.spice_id, sample_times[0])
                self._assert_coverage(name, entry.spice_id, sample_times[-1])
                targets.append((name, str(entry.spice_id)))

        bodies: dict[str, dict] = {}
        for name in zero_bodies:
            bodies[name] = {"positions": [[0.0, 0.0, 0.0]] * n_samples}

        if targets:
            raw = _native.spice_body_states(
                targets, sample_times,
                ReferenceFrame.ECLIPJ2000.value, "NONE", observer_id,
            )
            for name, _ in targets:
                arr = raw[name]
                bodies[name] = {"positions": arr[:, :3].tolist()}

        return {"sample_times": sample_times, "bodies": bodies}

    def get_body_positions_at_times(
        self,
        body_names: list[str],
        epoch: float,
        time_offsets: list[float],
    ) -> dict:
        """Compute body states at specific time offsets from epoch.

        Returns ``{"sample_times": [...], "bodies": {name: {"positions": [[x,y,z,vx,vy,vz], ...]}}}``.

        Each position entry is a full 6-element state vector so that
        downstream frame transforms (LVLH, body-fixed rotating, etc.)
        have access to velocities.  Uses a single native batch call per
        body for efficiency.
        """
        self.load_kernels(
            include_asteroids=any(is_asteroid_body_name(n) for n in body_names),
            include_comets=any(is_comet_body_name(n) for n in body_names),
        )
        sample_times = [epoch + t for t in time_offsets]

        # Build (name, spice_id_str) pairs for the batch call
        targets = []
        for name in body_names:
            entry = self.resolve_body(name)
            targets.append((name, str(entry.spice_id)))

        raw = _native.spice_body_states(
            targets, sample_times,
            ReferenceFrame.ECLIPJ2000.value, "NONE", "10",
        )

        bodies: dict[str, dict] = {}
        for name in body_names:
            arr = raw[name]
            # arr is ndarray(n_times, 6) — convert to list of lists
            positions = arr.tolist() if hasattr(arr, "tolist") else arr
            bodies[name] = {"positions": positions}

        return {"sample_times": sample_times, "bodies": bodies}

    def get_ground_station_positions(
        self,
        station_names: list[str],
        epoch: float,
        t0_offset: float,
        tf_offset: float,
        n_samples: int,
        *,
        sample_times: list[float] | None = None,
    ) -> dict:
        """Compute ground station positions in ECLIPJ2000 over a time span.

        Uses SPICE station SPK kernels directly. Stations without a SPICE ID
        (``spice_id == 0``) are silently skipped.

        Returns the same format as ``get_body_positions()``::

            {"sample_times": [...], "bodies": {name: {"positions": [[x,y,z], ...]}}}
        """

        if sample_times is not None:
            sample_times = list(sample_times)
        else:
            dt = (tf_offset - t0_offset) / max(n_samples - 1, 1)
            sample_times = [epoch + t0_offset + i * dt for i in range(n_samples)]

        # Resolve stations and build targets for batch call
        targets = []
        for name in station_names:
            key = str(name).strip().lower()
            station = GROUND_STATION_CATALOG.get(key)
            if station is None:
                raise EphemerisError(f"Unknown ground station: {name}")
            if station.spice_id == 0:
                continue  # no SPICE kernel; station is positioned via lat/lon only
            targets.append((name, str(station.spice_id)))

        bodies: dict[str, dict] = {}
        if targets:
            raw = _native.spice_body_states(
                targets, sample_times,
                ReferenceFrame.ECLIPJ2000.value, "NONE", "10",
            )
            for name, _ in targets:
                arr = raw[name]
                bodies[name] = {"positions": arr[:, :3].tolist()}

        return {"sample_times": sample_times, "bodies": bodies}

    def sample_body_fixed_rotations(
        self,
        body_name: str,
        epoch: float,
        t0_offset: float,
        tf_offset: float,
        n_samples: int,
        from_frame: ReferenceFrame = ReferenceFrame.ECLIPJ2000,
    ) -> dict:
        """Sample inertial→body-fixed rotation matrices over a time span.

        Returns ``{"sample_times": [ET...], "rotations_flat": [r00,r01,...,r22, ...]}``.
        """
        fixed_frame = self.validate_body_fixed_frame(body_name)
        dt = (tf_offset - t0_offset) / max(n_samples - 1, 1)
        sample_times = [epoch + t0_offset + i * dt for i in range(n_samples)]
        rotations = _native.spice_pxform_batch(from_frame.value, fixed_frame, sample_times)
        rotations_flat: list[float] = []
        for rot in rotations:
            for r in range(3):
                for c in range(3):
                    rotations_flat.append(float(rot[r][c]))
        return {"sample_times": sample_times, "rotations_flat": rotations_flat}

    # ------------------------------------------------------------------
    # Bulk ephemeris table builder
    # ------------------------------------------------------------------

    def compute_sample_times(
        self,
        start: float,
        end: float,
        *,
        min_samples: int = 256,
        max_samples: int = 8192,
        samples_per_day: float = 1.0,
    ) -> list[float]:
        """Compute linearly spaced sample times in ET between *start* and *end*."""
        import numpy as _np
        duration_s = max(float(end) - float(start), 0.0)
        n = int(_np.ceil(duration_s / 86400.0 * samples_per_day)) + 1
        n = max(min_samples, min(n, max_samples))
        return _np.linspace(float(start), float(end), n, dtype=_np.float64).tolist()

    def build_ephemeris_tables(
        self,
        body_names: list[str],
        sample_times: list[float],
        *,
        observer: str = "sun",
        frame: ReferenceFrame = ReferenceFrame.ECLIPJ2000,
        include_velocities: bool = True,
    ) -> list[dict]:
        """Build tabulated ephemeris for *body_names* at *sample_times*.

        Returns a list of dicts, one per body::

            {"body_id", "mu", "radius_km", "min_flyby_altitude_km",
             "times", "positions" (flat), "velocities" (flat)}
        """


        # Resolve bodies and build metadata
        resolved = []
        for body_id in body_names:
            try:
                entry = self.resolve_body(body_id)
            except KeyError:
                continue
            resolved.append((body_id, entry))

        if not resolved:
            return []

        # Batch SPICE query for all bodies at once
        observer_entry = self.resolve_body(observer)
        observer_id = str(observer_entry.spice_id)
        targets = [
            (body_id, str(entry.spice_id))
            for body_id, entry in resolved
            if entry.spice_id != observer_entry.spice_id
        ]
        raw = {}
        if targets:
            raw = _native.spice_body_states(
                targets, sample_times, frame.value, "NONE", observer_id,
            )

        tables: list[dict] = []
        for body_id, entry in resolved:
            table = {
                "body_id": body_id,
                "mu": float(entry.mu),
                "radius_km": float(entry.radius_km),
                "min_flyby_altitude_km": float(getattr(entry, "min_flyby_altitude_km", 200.0)),
                "times": list(sample_times),
            }
            if body_id in raw:
                arr = raw[body_id]
                table["positions"] = arr[:, :3].ravel().tolist()
                if include_velocities:
                    table["velocities"] = arr[:, 3:].ravel().tolist()
            else:
                # Observer == target: zero states
                n = len(sample_times)
                table["positions"] = [0.0] * (n * 3)
                if include_velocities:
                    table["velocities"] = [0.0] * (n * 3)
            tables.append(table)
        return tables

    # ------------------------------------------------------------------
    # Frame helpers
    # ------------------------------------------------------------------

    def compute_body_spin_angles(
        self,
        body_names: list[str],
        epoch_et: float,
    ) -> dict[str, float]:
        """Compute the visual spin angle (radians) for each body at *epoch_et*.

        Delegates to the native Rust layer which uses SPICE ``pxform`` to get
        the exact ECLIPJ2000→IAU body-fixed rotation, then extracts the angle
        that the frontend's ``orientBodyQuaternion`` should use as ``theta``
        so the rendered prime-meridian matches the authoritative SPICE
        orientation.

        Bodies whose IAU frame is unavailable are silently skipped.
        """
        return dict(_native.spice_body_spin_angles(body_names, epoch_et))

    @staticmethod
    def body_fixed_frame_name(body_name: str) -> str:
        """Return canonical SPICE body-fixed frame name (e.g. IAU_EARTH)."""
        return f"IAU_{body_name.upper()}"

    def validate_body_fixed_frame(self, body_name: str) -> str:
        """Return body-fixed frame name if known to loaded kernels, else raise."""
        frame_name = self.body_fixed_frame_name(body_name)
        with self._lock:
            if _native.spice_namfrm(frame_name) == 0:
                raise EphemerisError(
                    f"body-fixed frame '{frame_name}' is unavailable in loaded kernels"
                )
        return frame_name


# ---------------------------------------------------------------------------
# Module-level convenience functions (delegate to singleton)
# ---------------------------------------------------------------------------

def load_kernels(*, include_asteroids: bool = False, include_comets: bool = False) -> None:
    """Load SPICE kernel files."""
    EphemerisService.get().load_kernels(include_asteroids=include_asteroids, include_comets=include_comets)


def epoch_to_et(iso_str: str) -> float:
    """Convert ISO 8601 UTC → SPICE ET."""
    return EphemerisService.get().epoch_to_et(iso_str)


def et_to_utc(epoch: float, fmt: str = "ISOC", prec: int = 3) -> str:
    """Convert SPICE ET → UTC string."""
    return EphemerisService.get().et_to_utc(epoch, fmt, prec)


def resolve_body(name: str):
    """Resolve a body name to its catalog entry."""
    return EphemerisService.get().resolve_body(name)


def get_body_state(body: str, et: float, observer: str = "sun") -> list[float]:
    """Return [x,y,z,vx,vy,vz] (km, km/s) in ECLIPJ2000."""
    return EphemerisService.get().get_body_state(body, et, observer)


def get_body_positions(
    body_names: list[str], epoch: float,
    t0_offset: float, tf_offset: float, n_samples: int,
    observer: str = "sun",
) -> dict:
    """Compute body positions over a time span."""
    return EphemerisService.get().get_body_positions(
        body_names, epoch, t0_offset, tf_offset, n_samples, observer,
    )


def get_body_positions_at_times(
    body_names: list[str], epoch: float, time_offsets: list[float],
) -> dict:
    """Compute body positions at specific time offsets."""
    return EphemerisService.get().get_body_positions_at_times(body_names, epoch, time_offsets)


def get_ground_station_positions(
    station_names: list[str], epoch: float,
    t0_offset: float, tf_offset: float, n_samples: int,
    *, sample_times: list[float] | None = None,
) -> dict:
    """Compute ground station positions in ECLIPJ2000 over a time span."""
    return EphemerisService.get().get_ground_station_positions(
        station_names, epoch, t0_offset, tf_offset, n_samples,
        sample_times=sample_times,
    )


def sample_body_fixed_rotations(
    body_name: str, epoch: float,
    t0_offset: float, tf_offset: float, n_samples: int,
    from_frame: ReferenceFrame = ReferenceFrame.ECLIPJ2000,
) -> dict:
    """Sample inertial→body-fixed rotation matrices over a time span."""
    return EphemerisService.get().sample_body_fixed_rotations(
        body_name, epoch, t0_offset, tf_offset, n_samples, from_frame,
    )


def compute_body_spin_angles(body_names: list[str], epoch_et: float) -> dict[str, float]:
    """Compute SPICE-exact visual spin angles (rad) for bodies at *epoch_et*."""
    return EphemerisService.get().compute_body_spin_angles(body_names, epoch_et)
