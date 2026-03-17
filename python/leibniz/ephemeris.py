"""Centralized SPICE ephemeris service.

Consolidates all SPICE kernel management and body state queries into a
single thread-safe singleton, replacing the scattered global state in
``astro/ephemeris.py``.
"""

from __future__ import annotations

import os
from pathlib import Path
from threading import RLock
from typing import Any, ClassVar, Iterable

from .errors import EphemerisError
from .native import NativeBackend

# ---------------------------------------------------------------------------
# Kernel file lists
# ---------------------------------------------------------------------------

CORE_KERNEL_FILES = [
    "naif0012.tls",
    "pck00011.tpc",
    "gm_de440.tpc",
    "de440s.bsp",
    "mar099.bsp",
    "jup365.bsp",
    "jup347.bsp",
    "sat441.bsp",
    "ura182.bsp",
    "nep095.bsp",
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

    def __init__(self, native: NativeBackend) -> None:
        self._native = native
        self._lock = RLock()
        self._loaded_kernels: set[str] = set()
        self._coverage_cache: dict[int, tuple[tuple[float, float], ...]] = {}
        self._kernels_dir = _resolve_kernels_dir()

    @classmethod
    def get(cls) -> EphemerisService:
        """Return the singleton EphemerisService."""
        if cls._instance is not None:
            return cls._instance
        native = NativeBackend.get()
        cls._instance = cls(native)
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
                self._native.spice_furnsh(str(self._kernels_dir / f))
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
            return self._native.spice_utc2et(iso_str)

    def et_to_utc(self, epoch_et: float, fmt: str = "ISOC", prec: int = 3) -> str:
        """Convert SPICE ET → UTC string."""
        with self._lock:
            return self._native.spice_et2utc(epoch_et, fmt, prec)

    # ------------------------------------------------------------------
    # Body resolution
    # ------------------------------------------------------------------

    def resolve_body(self, name: str) -> Any:
        """Resolve a body name to its catalog entry.

        Searches BODY_CATALOG, ASTEROID_BODY_CATALOG, and COMET_BODY_CATALOG.
        """
        from .astro.catalog import BODY_CATALOG
        from .astro.asteroids import ASTEROID_BODY_CATALOG
        from .astro.comets import COMET_BODY_CATALOG

        key = str(name).strip().lower()
        entry = BODY_CATALOG.get(key)
        if entry is not None:
            return entry
        entry = ASTEROID_BODY_CATALOG.get(key)
        if entry is not None:
            return entry
        entry = COMET_BODY_CATALOG.get(key)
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
                tuple(iv) for iv in self._native.spice_spkcov(kernel_paths, spice_id)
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
    ) -> list[float]:
        """Return [x,y,z,vx,vy,vz] (km, km/s) in ECLIPJ2000 relative to *observer*."""
        from .astro.asteroids import is_asteroid_body_name
        from .astro.comets import is_comet_body_name

        self.load_kernels(
            include_asteroids=is_asteroid_body_name(body),
            include_comets=is_comet_body_name(body),
        )
        entry = self.resolve_body(body)
        observer_entry = self.resolve_body(observer)
        if entry.spice_id == observer_entry.spice_id:
            return [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

        self._assert_coverage(body, entry.spice_id, et)
        with self._lock:
            try:
                state, _ = self._native.spice_spkezr(
                    str(entry.spice_id), et, "ECLIPJ2000", "NONE",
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
        epoch_et: float,
        t0_offset: float,
        tf_offset: float,
        n_samples: int,
        observer: str = "sun",
    ) -> dict:
        """Compute body positions over a time span.

        Returns ``{"sample_times": [...], "bodies": {name: {"positions": [[x,y,z], ...]}}}``.
        """
        from .astro.asteroids import is_asteroid_body_name
        from .astro.comets import is_comet_body_name

        self.load_kernels(
            include_asteroids=any(is_asteroid_body_name(n) for n in body_names),
            include_comets=any(is_comet_body_name(n) for n in body_names),
        )
        observer_entry = self.resolve_body(observer)
        observer_id = str(observer_entry.spice_id)
        dt = (tf_offset - t0_offset) / max(n_samples - 1, 1)
        sample_times = [epoch_et + t0_offset + i * dt for i in range(n_samples)]

        bodies: dict[str, dict] = {}
        for name in body_names:
            entry = self.resolve_body(name)
            if entry.spice_id == observer_entry.spice_id:
                bodies[name] = {"positions": [[0.0, 0.0, 0.0]] * n_samples}
                continue
            positions = []
            for et in sample_times:
                self._assert_coverage(name, entry.spice_id, et)
                with self._lock:
                    try:
                        pos, _ = self._native.spice_spkpos(
                            str(entry.spice_id), et, "ECLIPJ2000", "NONE", observer_id,
                        )
                        positions.append([pos[0], pos[1], pos[2]])
                    except Exception as exc:
                        raise EphemerisError(
                            f"SPICE lookup failed for {name} at ET {float(et):.6f}: {exc}"
                        ) from exc
            bodies[name] = {"positions": positions}

        return {"sample_times": sample_times, "bodies": bodies}

    def get_body_positions_at_times(
        self,
        body_names: list[str],
        epoch_et: float,
        time_offsets: list[float],
    ) -> dict:
        """Compute body positions at specific time offsets from epoch_et.

        Returns ``{"sample_times": [...], "bodies": {name: {"positions": [[x,y,z], ...]}}}``.
        """
        from .astro.asteroids import is_asteroid_body_name
        from .astro.comets import is_comet_body_name

        self.load_kernels(
            include_asteroids=any(is_asteroid_body_name(n) for n in body_names),
            include_comets=any(is_comet_body_name(n) for n in body_names),
        )
        sample_times = [epoch_et + t for t in time_offsets]

        bodies: dict[str, dict] = {}
        for name in body_names:
            entry = self.resolve_body(name)
            if entry.spice_id == 10:  # Sun barycenter
                bodies[name] = {"positions": [[0.0, 0.0, 0.0]] * len(time_offsets)}
                continue
            positions = []
            for et in sample_times:
                self._assert_coverage(name, entry.spice_id, et)
                with self._lock:
                    try:
                        pos, _ = self._native.spice_spkpos(
                            str(entry.spice_id), et, "ECLIPJ2000", "NONE", "10",
                        )
                        positions.append([pos[0], pos[1], pos[2]])
                    except Exception as exc:
                        raise EphemerisError(
                            f"SPICE lookup failed for {name} at ET {float(et):.6f}: {exc}"
                        ) from exc
            bodies[name] = {"positions": positions}

        return {"sample_times": sample_times, "bodies": bodies}

    def sample_body_fixed_rotations(
        self,
        body_name: str,
        epoch_et: float,
        t0_offset: float,
        tf_offset: float,
        n_samples: int,
        from_frame: str = "ECLIPJ2000",
    ) -> dict:
        """Sample inertial→body-fixed rotation matrices over a time span.

        Returns ``{"sample_times": [ET...], "rotations_flat": [r00,r01,...,r22, ...]}``.
        """
        self.load_kernels()
        fixed_frame = self.validate_body_fixed_frame(body_name)
        dt = (tf_offset - t0_offset) / max(n_samples - 1, 1)
        sample_times = [epoch_et + t0_offset + i * dt for i in range(n_samples)]
        rotations_flat: list[float] = []
        for et in sample_times:
            with self._lock:
                rot = self._native.spice_pxform(from_frame, fixed_frame, et)
            rotations_flat.extend(
                float(rot[r][c]) for r in range(3) for c in range(3)
            )
        return {"sample_times": sample_times, "rotations_flat": rotations_flat}

    # ------------------------------------------------------------------
    # Frame helpers
    # ------------------------------------------------------------------

    @staticmethod
    def body_fixed_frame_name(body_name: str) -> str:
        """Return canonical SPICE body-fixed frame name (e.g. IAU_EARTH)."""
        return f"IAU_{body_name.upper()}"

    def validate_body_fixed_frame(self, body_name: str) -> str:
        """Return body-fixed frame name if known to loaded kernels, else raise."""
        frame_name = self.body_fixed_frame_name(body_name)
        with self._lock:
            if self._native.spice_namfrm(frame_name) == 0:
                raise ValueError(
                    f"body-fixed frame '{frame_name}' is unavailable in loaded kernels"
                )
        return frame_name
