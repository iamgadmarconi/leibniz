"""Consolidated native backend facade.

Provides a single entry point for all Rust extension (``leibniz._native``)
functionality, replacing the 5 separate import patterns scattered across the
package.
"""

from __future__ import annotations

from importlib import import_module
from pathlib import Path
from threading import Lock, RLock
from typing import Any, ClassVar

from .errors import NativeError

_MODULE_NAMES = (
    "leibniz._native_dev",
    "leibniz._native",
    "_native_dev",
    "_native",
)


class NativeBackend:
    """Singleton facade for the native Rust extension module.

    Usage::

        native = NativeBackend.get()
        native.integrate_native(model_id, params, y0, t_eval, ...)
    """

    _instance: ClassVar[NativeBackend | None] = None
    _discovery_error: ClassVar[Exception | None] = None
    _lock: ClassVar[Lock] = Lock()

    def __init__(self, mod: Any) -> None:
        self._mod = mod
        self._call_lock = RLock()

    # ------------------------------------------------------------------
    # Lifecycle
    # ------------------------------------------------------------------

    @classmethod
    def get(cls) -> NativeBackend:
        """Return the singleton NativeBackend, creating it on first call."""
        if cls._instance is not None:
            return cls._instance
        with cls._lock:
            if cls._instance is not None:
                return cls._instance
            mod = cls._discover_module()
            instance = cls(mod)
            instance._init_spice_backend()
            cls._instance = instance
            return instance

    @classmethod
    def try_get(cls) -> NativeBackend | None:
        """Return the singleton or ``None`` if the native module is unavailable."""
        try:
            return cls.get()
        except NativeError:
            return None

    @classmethod
    def available(cls) -> bool:
        """Return ``True`` if the native module can be loaded."""
        return cls.try_get() is not None

    @classmethod
    def _discover_module(cls) -> Any:
        last_exc: Exception | None = None
        for name in _MODULE_NAMES:
            try:
                return import_module(name)
            except Exception as exc:
                last_exc = exc
        cls._discovery_error = last_exc
        raise NativeError(
            "Failed to import native module (`leibniz._native`). "
            "Build/install the extension with `maturin develop --release` first."
        ) from last_exc

    def _init_spice_backend(self) -> None:
        """Discover and load the CSPICE shared library via spiceypy."""
        try:
            import spiceypy
            dll_path = Path(spiceypy.__file__).parent / "utils" / "cspice.dll"
            if dll_path.exists():
                self._mod.init_spice_backend(str(dll_path))
        except (ImportError, Exception):
            pass

    # ------------------------------------------------------------------
    # Raw module access (escape hatch for unusual callsites)
    # ------------------------------------------------------------------

    @property
    def mod(self) -> Any:
        """Direct access to the native module object."""
        return self._mod

    def has_feature(self, name: str) -> bool:
        """Check if the native module exposes a given attribute."""
        return hasattr(self._mod, name)

    # ------------------------------------------------------------------
    # Error-wrapping call helper
    # ------------------------------------------------------------------

    def _call(self, name: str, *args: Any, **kwargs: Any) -> Any:
        fn = getattr(self._mod, name, None)
        if fn is None:
            raise NativeError(
                f"Native module is missing `{name}`. "
                "Rebuild the extension with `maturin develop --release`."
            )
        with self._call_lock:
            try:
                return fn(*args, **kwargs)
            except Exception as exc:
                if type(exc).__name__ == "PanicException":
                    raise NativeError(str(exc)) from exc
                raise

    # ------------------------------------------------------------------
    # Integration
    # ------------------------------------------------------------------

    def integrate_native(
        self,
        model_id: str,
        params: dict[str, float],
        y0: Any,
        t_eval: Any,
        **kwargs: Any,
    ) -> Any:
        return self._call("integrate_native", model_id, params, y0, t_eval, **kwargs)

    def integrate_jit(
        self,
        equations: list[str],
        constants: dict[str, float],
        y0: Any,
        t_eval: Any,
        **kwargs: Any,
    ) -> Any:
        return self._call("integrate_jit", equations, constants, y0, t_eval, **kwargs)

    def integrate_nbody(
        self,
        body_mus: Any,
        body_positions_flat: Any,
        sample_times: Any,
        n_bodies: int,
        y0: Any,
        t_eval: Any,
        **kwargs: Any,
    ) -> Any:
        return self._call(
            "integrate_nbody",
            body_mus, body_positions_flat, sample_times, n_bodies, y0, t_eval,
            **kwargs,
        )

    def integrate_native_with_maneuvers(self, *args: Any, **kwargs: Any) -> Any:
        return self._call("integrate_native_with_maneuvers", *args, **kwargs)

    def integrate_nbody_with_maneuvers(self, *args: Any, **kwargs: Any) -> Any:
        return self._call("integrate_nbody_with_maneuvers", *args, **kwargs)

    def integrate_fixed(self, **kwargs: Any) -> Any:
        return self._call("integrate_fixed", **kwargs)

    def integrate_rk45(self, **kwargs: Any) -> Any:
        return self._call("integrate_rk45", **kwargs)

    def integrate_dop853(self, **kwargs: Any) -> Any:
        return self._call("integrate_dop853", **kwargs)

    def integrate_symplectic(self, **kwargs: Any) -> Any:
        return self._call("integrate_symplectic", **kwargs)

    # ------------------------------------------------------------------
    # Models
    # ------------------------------------------------------------------

    def list_models(self) -> list[dict[str, Any]]:
        return self._call("list_models")

    def validate_equations(
        self,
        equations: list[str],
        constants: dict[str, float] | None = None,
    ) -> None:
        self._call("validate_equations", list(equations), dict(constants or {}))

    # ------------------------------------------------------------------
    # SPICE / Ephemeris
    # ------------------------------------------------------------------

    def spice_furnsh(self, path: str) -> None:
        self._call("spice_furnsh", path)

    def spice_utc2et(self, iso_str: str) -> float:
        return self._call("spice_utc2et", iso_str)

    def spice_et2utc(self, epoch_et: float, fmt: str = "ISOC", prec: int = 3) -> str:
        return self._call("spice_et2utc", epoch_et, fmt, prec)

    def spice_spkezr(
        self,
        target: str,
        et: float,
        ref_frame: str,
        abcorr: str,
        observer: str,
    ) -> tuple[list[float], float]:
        return self._call("spice_spkezr", target, et, ref_frame, abcorr, observer)

    def spice_spkpos(
        self,
        target: str,
        et: float,
        ref_frame: str,
        abcorr: str,
        observer: str,
    ) -> tuple[list[float], float]:
        return self._call("spice_spkpos", target, et, ref_frame, abcorr, observer)

    def spice_pxform(
        self,
        from_frame: str,
        to_frame: str,
        et: float,
    ) -> list[list[float]]:
        return self._call("spice_pxform", from_frame, to_frame, et)

    def spice_namfrm(self, frame_name: str) -> int:
        return self._call("spice_namfrm", frame_name)

    def spice_spkcov(
        self,
        kernel_paths: list[str],
        spice_id: int,
    ) -> list[tuple[float, float]]:
        return self._call("spice_spkcov", kernel_paths, spice_id)

    # ------------------------------------------------------------------
    # CR3BP
    # ------------------------------------------------------------------

    def cr3bp_mu_for_system(self, system_id: str) -> float:
        return self._call("cr3bp_mu_for_system", system_id)

    def cr3bp_system_info(self, system_id: str) -> dict[str, Any]:
        return self._call("cr3bp_system_info", system_id)

    def cr3bp_state_geometry(self, *args: Any, **kwargs: Any) -> Any:
        return self._call("cr3bp_state_geometry", *args, **kwargs)

    def convert_cr3bp_output(self, *args: Any, **kwargs: Any) -> Any:
        return self._call("convert_cr3bp_output", *args, **kwargs)

    def generate_cr3bp_libration_points(self, *args: Any, **kwargs: Any) -> Any:
        return self._call("generate_cr3bp_libration_points", *args, **kwargs)

    def generate_cr3bp_initial_condition(self, *args: Any, **kwargs: Any) -> Any:
        return self._call("generate_cr3bp_initial_condition", *args, **kwargs)

    def generate_cr3bp_orbit_family(self, *args: Any, **kwargs: Any) -> Any:
        return self._call("generate_cr3bp_orbit_family", *args, **kwargs)

    def generate_cr3bp_manifold(self, *args: Any, **kwargs: Any) -> Any:
        return self._call("generate_cr3bp_manifold", *args, **kwargs)

    def generate_cr3bp_center_manifold(self, *args: Any, **kwargs: Any) -> Any:
        return self._call("generate_cr3bp_center_manifold", *args, **kwargs)

    def generate_cr3bp_center_manifold_map(self, *args: Any, **kwargs: Any) -> Any:
        return self._call("generate_cr3bp_center_manifold_map", *args, **kwargs)

    def lift_cr3bp_center_manifold_map_point(self, *args: Any, **kwargs: Any) -> Any:
        return self._call("lift_cr3bp_center_manifold_map_point", *args, **kwargs)

    def generate_cr3bp_heteroclinic_connections(self, *args: Any, **kwargs: Any) -> Any:
        return self._call("generate_cr3bp_heteroclinic_connections", *args, **kwargs)

    # ------------------------------------------------------------------
    # Lambert / Transfers
    # ------------------------------------------------------------------

    def solve_lambert(self, *args: Any, **kwargs: Any) -> Any:
        return self._call("solve_lambert", *args, **kwargs)

    def solve_lambert_porkchop(self, *args: Any, **kwargs: Any) -> Any:
        return self._call("solve_lambert_porkchop", *args, **kwargs)

    def solve_mga_global(self, *args: Any, **kwargs: Any) -> Any:
        return self._call("solve_mga_global", *args, **kwargs)

    def enumerate_mga_sequences_native(self, *args: Any, **kwargs: Any) -> Any:
        return self._call("enumerate_mga_sequences_native", *args, **kwargs)

    def solve_mga(self, *args: Any, **kwargs: Any) -> Any:
        return self._call("solve_mga", *args, **kwargs)

    def propagate_mga(self, *args: Any, **kwargs: Any) -> Any:
        return self._call("propagate_mga", *args, **kwargs)

    def compute_flyby(self, *args: Any, **kwargs: Any) -> Any:
        return self._call("compute_flyby", *args, **kwargs)

    def compute_departure_delta_v(self, *args: Any, **kwargs: Any) -> Any:
        return self._call("compute_departure_delta_v", *args, **kwargs)

    def compute_arrival_delta_v(self, *args: Any, **kwargs: Any) -> Any:
        return self._call("compute_arrival_delta_v", *args, **kwargs)

    def compute_tisserand_grids(self, *args: Any, **kwargs: Any) -> Any:
        return self._call("compute_tisserand_grids", *args, **kwargs)

    def coe_to_cartesian_ta_deg(self, *args: Any, **kwargs: Any) -> Any:
        return self._call("coe_to_cartesian_ta_deg", *args, **kwargs)

    def cartesian_to_coe(self, *args: Any, **kwargs: Any) -> Any:
        return self._call("cartesian_to_coe", *args, **kwargs)

    def resample_trajectory(self, *args: Any, **kwargs: Any) -> Any:
        return self._call("resample_trajectory", *args, **kwargs)

    # ------------------------------------------------------------------
    # Frames
    # ------------------------------------------------------------------

    def transform_frame_bundle(self, *args: Any, **kwargs: Any) -> Any:
        return self._call("transform_frame_bundle", *args, **kwargs)

    def transform_frame_bundle_arrays(self, *args: Any, **kwargs: Any) -> Any:
        return self._call("transform_frame_bundle_arrays", *args, **kwargs)

    @property
    def NativeFrameBundle(self) -> Any:
        """The ``NativeFrameBundle`` class from the native module, or ``None``."""
        return getattr(self._mod, "NativeFrameBundle", None)

    def compute_ground_track_terminator(self, *args: Any, **kwargs: Any) -> Any:
        fn_name = (
            "compute_ground_track_terminator"
            if hasattr(self._mod, "compute_ground_track_terminator")
            else "compute_ground_track_terminator_native"
        )
        return self._call(fn_name, *args, **kwargs)

    def compute_frame_xyz_basis(self, *args: Any, **kwargs: Any) -> Any:
        return self._call("compute_frame_xyz_basis", *args, **kwargs)

    def compute_lvlh_basis(self, *args: Any, **kwargs: Any) -> Any:
        return self._call("compute_lvlh_basis", *args, **kwargs)

    def compute_frame_vectors(self, *args: Any, **kwargs: Any) -> Any:
        return self._call("compute_frame_vectors", *args, **kwargs)

    # ------------------------------------------------------------------
    # Objectives
    # ------------------------------------------------------------------

    def plan_objective(
        self,
        objective: dict[str, Any],
        context: dict[str, Any],
        constraints: dict[str, Any],
        strategy: str,
    ) -> dict[str, Any]:
        return self._call("plan_objective", objective, context, constraints, strategy)

    def list_available_recipes(
        self,
        objective: dict[str, Any],
        context: dict[str, Any],
    ) -> list[dict[str, Any]]:
        return self._call("list_available_recipes", objective, context)
