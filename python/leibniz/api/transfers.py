"""Transfer — unified interface for interplanetary transfer analysis."""

from __future__ import annotations

from typing import Optional, Union

import numpy as np

import leibniz._native as _native

from ..catalog.bodies import BODY_CATALOG, infer_central_body
from ..core.ephemeris import EphemerisService
from ..types.configs.mga import (
    MGADSMAlgorithmConfig,
    MGADSMConstraintConfig,
    MGADSMCustomTargetConfig,
    MGADSMDecisionBoundsConfig,
)
from ..types.models.epoch import Epoch
from ..types.models.flyby import TisserandBodyGrid, TisserandContourData
from ..types.models.lambert import (
    LambertBranch,
    LambertDirection,
    LambertPath,
)
from ..types.models.mga import (
    MGADSMSolution,
    MGAMissionMode,
    MGAPropagation,
    MGASequenceEnumeration,
    MGATrajectoryModel,
)
from ..types.models.trajectory import Trajectory
from ._helpers import resolve_body, build_body_ephemeris_dict
from ._mga_config import MgaOptimizeConfig
from .results import (
    FlybyResultWrapper,
    LambertPorkchopResult,
    LambertTransferResult,
    MgaSolutionResult,
)

_EPOCH_KEYS = ("departure_epoch", "arrival_epoch", "dsm_epoch")


def _flatten_epoch_fields(d: dict) -> dict:
    """Convert Epoch dicts to raw float values for the native backend."""
    for key in _EPOCH_KEYS:
        val = d.get(key)
        if val is None:
            continue
        if isinstance(val, dict):
            d[key] = val["value"]
        elif isinstance(val, (int, float)):
            d[key] = float(val)
    return d


class Transfer:
    """Unified transfer analysis: Lambert, porkchop, flyby, Tisserand.

    A Transfer owns the problem setup (bodies, epochs, central body) and
    exposes methods for each analysis type. Shared configuration is set
    once; individual methods accept analysis-specific parameters.

    Usage::

        t = (
            Transfer("earth", "mars")
            .depart_at(Epoch(value=0.0))
            .arrive_at(Epoch(value=2.5e7))
        )

        result = t.lambert()
        result.c3_departure
        result.trajectory

        pc = t.porkchop(departure_window_days=120, departure_grid_size=41, arrival_grid_size=41)
        pc.best_c3_departure

        fb = t.flyby("earth", v_inf_in=[5.0, 0.0, 0.0])
        fb.turning_angle_deg

        grids = t.tisserand(["venus", "earth", "mars", "jupiter"])
    """

    def __init__(
        self,
        from_body: str,
        to_body: str,
        *,
        central_body: Optional[str] = None,
    ) -> None:
        dep_key, dep_entry = resolve_body(from_body)
        arr_key, arr_entry = resolve_body(to_body)
        cb_raw = (
            str(central_body).strip().lower()
            if central_body is not None and str(central_body).strip()
            else infer_central_body(dep_key, arr_key)
        )
        cb_key, cb_entry = resolve_body(cb_raw)

        self._dep_key = dep_key
        self._arr_key = arr_key
        self._cb_key = cb_key
        self._cb_entry = cb_entry
        self._departure_epoch: Optional[Epoch] = None
        self._arrival_epoch: Optional[Epoch] = None
        self._direction = LambertDirection.PROGRADE
        self._path = LambertPath.SHORT
        self._branch = LambertBranch.RIGHT
        self._revolutions = 0
        self._cached_lambert: Optional[LambertTransferResult] = None

    def _invalidate_cache(self) -> None:
        self._cached_lambert = None

    # -- Configuration -------------------------------------------------------

    def depart_at(self, epoch: Epoch) -> Transfer:
        self._departure_epoch = epoch
        self._invalidate_cache()
        return self

    def arrive_at(self, epoch: Epoch) -> Transfer:
        self._arrival_epoch = epoch
        self._invalidate_cache()
        return self

    def set_direction(self, direction: LambertDirection) -> Transfer:
        self._direction = direction
        self._invalidate_cache()
        return self

    def set_path(self, path: LambertPath) -> Transfer:
        self._path = path
        self._invalidate_cache()
        return self

    def set_branch(self, branch: LambertBranch) -> Transfer:
        self._branch = branch
        self._invalidate_cache()
        return self

    def set_revolutions(self, revolutions: int) -> Transfer:
        self._revolutions = revolutions
        self._invalidate_cache()
        return self

    # -- Lambert -------------------------------------------------------------

    def lambert(self, *, n_samples: int = 400) -> LambertTransferResult:
        """Solve a single Lambert transfer with the current configuration.

        Returns a ``LambertTransferResult`` whose derived fields
        (trajectory, body_ephemeris, v_inf, c3) are computed lazily on
        first access.
        """
        if self._cached_lambert is not None:
            return self._cached_lambert
        dep = self._departure_epoch.value
        arr = self._arrival_epoch.value
        tof = arr - dep
        ephemeris = EphemerisService.get()
        mu = float(self._cb_entry.mu)

        dep_state = np.array(
            ephemeris.get_body_state(self._dep_key, dep, observer=self._cb_key),
            dtype=np.float64,
        )
        arr_state = np.array(
            ephemeris.get_body_state(self._arr_key, arr, observer=self._cb_key),
            dtype=np.float64,
        )

        raw = _native.solve_lambert(
            dep_state[:3], arr_state[:3], tof, mu,
            revolutions=self._revolutions,
            prograde=(self._direction == LambertDirection.PROGRADE),
            path=self._path.value,
            branch=self._branch.value,
        )

        result = LambertTransferResult(
            raw,
            dep_key=self._dep_key,
            arr_key=self._arr_key,
            cb_key=self._cb_key,
            dep_epoch=self._departure_epoch,
            arr_epoch=self._arrival_epoch,
            direction=self._direction,
            path=self._path,
            branch=self._branch,
            revolutions=self._revolutions,
            mu=mu,
            dep_state=dep_state,
            arr_state=arr_state,
            n_samples=n_samples,
        )
        self._cached_lambert = result
        return result

    # -- Porkchop ------------------------------------------------------------

    def porkchop(
        self,
        *,
        departure_window_days: float = 120.0,
        arrival_window_days: float = 120.0,
        departure_grid_size: int = 31,
        arrival_grid_size: int = 31,
    ) -> LambertPorkchopResult:
        """Compute a porkchop plot over departure/arrival windows.

        Returns a ``LambertPorkchopResult`` whose grids are kept as
        numpy arrays.  Epoch lists and NaN-to-None grid conversion
        only happen when ``model_dump()`` is called.
        """
        dep = self._departure_epoch.value
        arr = self._arrival_epoch.value
        mu = float(self._cb_entry.mu)

        dep_offsets = (
            np.linspace(-departure_window_days, departure_window_days, departure_grid_size)
            * 86400.0
        )
        arr_offsets = (
            np.linspace(-arrival_window_days, arrival_window_days, arrival_grid_size) * 86400.0
        )
        deps = dep + dep_offsets
        arrs = arr + arr_offsets

        cb_id = str(self._cb_entry.spice_id)
        dep_entry = BODY_CATALOG[self._dep_key]
        arr_entry = BODY_CATALOG[self._arr_key]
        dep_raw = _native.spice_body_states(
            [(self._dep_key, str(dep_entry.spice_id))],
            deps.tolist(), "ECLIPJ2000", "NONE", cb_id,
        )
        arr_raw = _native.spice_body_states(
            [(self._arr_key, str(arr_entry.spice_id))],
            arrs.tolist(), "ECLIPJ2000", "NONE", cb_id,
        )
        dep_states = np.asarray(dep_raw[self._dep_key], dtype=np.float64)
        arr_states = np.asarray(arr_raw[self._arr_key], dtype=np.float64)

        raw = _native.solve_lambert_porkchop(
            dep_states, arr_states, deps, arrs, mu,
            self._revolutions,
            (self._direction == LambertDirection.PROGRADE),
            self._path.value,
            self._branch.value,
        )

        return LambertPorkchopResult(
            raw,
            dep_key=self._dep_key,
            arr_key=self._arr_key,
            cb_key=self._cb_key,
            dep_epoch=self._departure_epoch,
            arr_epoch=self._arrival_epoch,
            direction=self._direction,
            path=self._path,
            branch=self._branch,
            revolutions=self._revolutions,
            departure_window_days=departure_window_days,
            arrival_window_days=arrival_window_days,
            departure_grid_size=departure_grid_size,
            arrival_grid_size=arrival_grid_size,
            dep_epochs_et=deps,
            arr_epochs_et=arrs,
        )

    # -- Flyby ---------------------------------------------------------------

    def flyby(
        self,
        body: str,
        v_inf_in: list[float],
        *,
        periapsis_radius_km: Optional[float] = None,
        beta: float = 0.0,
    ) -> FlybyResultWrapper:
        """Compute a gravity-assist flyby around a body."""
        body_key, body_entry = resolve_body(body)
        r_p = periapsis_radius_km or (body_entry.radius_km + body_entry.min_flyby_altitude_km)

        raw = _native.compute_flyby(
            np.array(v_inf_in, dtype=np.float64), r_p, beta, body_entry.mu,
        )

        return FlybyResultWrapper(
            raw,
            body=body_key,
            v_inf_in=v_inf_in,
            beta_rad=beta,
            periapsis_altitude_km=r_p - body_entry.radius_km,
        )

    # -- Tisserand -----------------------------------------------------------

    def tisserand(
        self,
        bodies: list[str],
        *,
        v_inf_min: float = 1.0,
        v_inf_max: float = 15.0,
        n_contours: int = 10,
        n_points: int = 100,
    ) -> list[TisserandBodyGrid]:
        """Compute Tisserand contour grids for one or more bodies."""
        body_data = []
        for name in bodies:
            key, entry = resolve_body(name)
            if entry.semi_major_axis_km <= 0:
                continue
            body_data.append({
                "body_id": key,
                "semi_major_axis_km": entry.semi_major_axis_km,
                "mu_body": entry.mu,
                "radius_km": entry.radius_km,
                "color": entry.color,
            })

        raw_grids = _native.compute_tisserand_grids(
            body_data, [v_inf_min, v_inf_max], n_contours, n_points,
        )

        return [
            TisserandBodyGrid(
                body=g.body_id,
                color=g.color,
                contours=[
                    TisserandContourData(v_inf=c.v_inf, r_p_au=c.r_p_au, r_a_au=c.r_a_au)
                    for c in g.contours
                ],
            )
            for g in raw_grids
        ]

    # -- MGA: Enumerate sequences --------------------------------------------

    def enumerate_sequences(
        self,
        *,
        flyby_candidates: Optional[list[str]] = None,
        max_flybys: int = 2,
        allow_resonant: bool = False,
    ) -> MGASequenceEnumeration:
        """Enumerate valid MGA flyby sequences between departure and arrival bodies."""
        candidates = flyby_candidates or ["venus", "earth", "mars", "jupiter"]
        for c in candidates:
            resolve_body(c)

        raw = _native.enumerate_mga_sequences_native(
            departure_body=self._dep_key,
            arrival_body=self._arr_key,
            flyby_candidates=[c.strip().lower() for c in candidates],
            max_flybys=max_flybys,
            allow_resonant=allow_resonant,
        )

        return MGASequenceEnumeration(
            departure_body=self._dep_key,
            arrival_body=self._arr_key,
            flyby_candidates=candidates,
            max_flybys=max_flybys,
            allow_resonant=allow_resonant,
            sequences=raw.sequences,
            count=raw.count,
        )

    # -- MGA: Optimize -------------------------------------------------------

    def optimize_mga(
        self,
        sequence: list[str],
        *,
        config: Optional[MgaOptimizeConfig] = None,
        launch_window: Optional[tuple[Epoch, Epoch]] = None,
        trajectory_model: MGATrajectoryModel = MGATrajectoryModel.MGADSM,
        mission_mode: MGAMissionMode = MGAMissionMode.TOTAL_DV_ORBIT_INSERTION,
        departure_altitude_km: float = 200.0,
        arrival_altitude_km: float = 300.0,
        arrival_eccentricity: float = 0.0,
        max_revolutions: int = 0,
        allow_short_way: bool = True,
        allow_long_way: bool = False,
        allow_right_branch: bool = True,
        allow_left_branch: bool = True,
        max_family_combinations: int = 256,
        decision_bounds: Optional[MGADSMDecisionBoundsConfig] = None,
        constraints: Optional[MGADSMConstraintConfig] = None,
        algorithm: Optional[MGADSMAlgorithmConfig] = None,
        custom_target: Optional[MGADSMCustomTargetConfig] = None,
    ) -> list[MgaSolutionResult]:
        """Optimize an MGA/MGA-DSM trajectory for a given flyby sequence.

        Returns a list of ``MgaSolutionResult`` wrappers sorted by total
        delta-V.  Pass a ``MgaOptimizeConfig`` via *config* to
        consolidate bounds, constraints, and algorithm settings into a
        single object; otherwise the legacy *decision_bounds*,
        *constraints*, and *algorithm* kwargs are used.
        """
        ephemeris = EphemerisService.get()

        normalized = [s.strip().lower() for s in sequence]
        for body in normalized:
            if body != "custom_target":
                resolve_body(body)

        # Launch window
        if launch_window is not None:
            t0_lo, t0_hi = launch_window[0].value, launch_window[1].value
        else:
            t0_lo = self._departure_epoch.value
            t0_hi = self._departure_epoch.value

        mu_central = float(self._cb_entry.mu)

        # Build or adopt config
        if config is None:
            config = MgaOptimizeConfig.from_legacy(
                decision_bounds, constraints, algorithm,
            )

        # Build ephemeris tables
        tof_upper = config.tof_upper_seconds(len(normalized))
        unique_bodies = list(dict.fromkeys(b for b in normalized if b != "custom_target"))
        sample_times = ephemeris.compute_sample_times(t0_lo, max(t0_hi, t0_lo) + tof_upper)
        tables = ephemeris.build_ephemeris_tables(unique_bodies, sample_times)

        if custom_target is not None:
            tables.append({
                "body_id": "custom_target",
                "mu": custom_target.mu,
                "radius_km": custom_target.radius_km,
                "min_flyby_altitude_km": custom_target.min_flyby_altitude_km,
            })

        native_kwargs = config.to_native_kwargs(len(normalized))

        raw = _native.solve_mga(
            sequence=normalized,
            ephemeris_tables=tables,
            t0_bounds=[t0_lo, t0_hi],
            trajectory_model=trajectory_model.value,
            mission_mode=mission_mode.value,
            departure_altitude_km=departure_altitude_km,
            arrival_altitude_km=arrival_altitude_km,
            arrival_eccentricity=arrival_eccentricity,
            max_revolutions=max_revolutions,
            allow_short_way=allow_short_way,
            allow_long_way=allow_long_way,
            allow_right_branch=allow_right_branch,
            allow_left_branch=allow_left_branch,
            max_family_combinations=max_family_combinations,
            custom_target=custom_target.model_dump() if custom_target else None,
            mu_central=mu_central,
            **native_kwargs,
        )

        return [MgaSolutionResult(s) for s in raw.solutions]

    # -- MGA: Propagate ------------------------------------------------------

    def propagate_mga(
        self,
        solution: Union[MgaSolutionResult, MGADSMSolution],
        *,
        samples_per_leg: int = 300,
    ) -> MGAPropagation:
        """Propagate an optimized MGA solution as heliocentric two-body arcs.

        Accepts either a ``MgaSolutionResult`` (from ``optimize_mga``)
        or a Pydantic ``MGADSMSolution`` (from web API deserialization).
        """
        sequence = [self._dep_key] + [
            leg.arrival_body for leg in solution.legs
        ]
        mu_central = float(self._cb_entry.mu)

        if isinstance(solution, MgaSolutionResult):
            launch = solution.launch_epoch_et
            legs_raw = [leg.to_native_dict() for leg in solution.legs]
            launch_epoch_obj = solution.launch_epoch
        else:
            launch = solution.launch_epoch.value
            legs_raw = [_flatten_epoch_fields(leg.model_dump()) for leg in solution.legs]
            launch_epoch_obj = solution.launch_epoch

        raw = _native.propagate_mga(
            sequence=sequence,
            launch_epoch=launch,
            departure_state=solution.departure_state,
            legs=legs_raw,
            samples_per_leg=max(samples_per_leg, 20),
            mu_central=mu_central,
        )

        raw_times = [float(t) for t in raw.times]
        raw_states = raw.states
        if hasattr(raw_states, "tolist"):
            raw_states = raw_states.tolist()

        render_bodies = list(dict.fromkeys(
            ["sun"] + [b for b in sequence if b != "custom_target"]
        ))
        body_ephemeris_native = build_body_ephemeris_dict(render_bodies, launch, raw_times)
        body_ephemeris = {
            name: Trajectory.from_native(t) for name, t in body_ephemeris_native.items()
        }

        return MGAPropagation(
            trajectory=Trajectory(times=raw_times, states=raw_states),
            body_ephemeris=body_ephemeris,
            sequence=sequence,
            launch_epoch=launch_epoch_obj,
            total_tof_days=solution.total_tof_days,
        )

    # -- Delta-V helpers -----------------------------------------------------

    def departure_dv(self, altitude_km: float = 200.0) -> dict[str, float]:
        """Departure delta-V from a circular parking orbit at the departure body."""
        _, dep_entry = resolve_body(self._dep_key)
        transfer = self.lambert()
        orbit_radius = dep_entry.radius_km + altitude_km
        return _native.compute_departure_delta_v(
            transfer.v_inf_departure_mag, orbit_radius, dep_entry.mu,
        )

    def arrival_dv(self, altitude_km: float = 300.0) -> dict[str, float]:
        """Arrival delta-V for capture into a circular orbit at the arrival body."""
        _, arr_entry = resolve_body(self._arr_key)
        transfer = self.lambert()
        orbit_radius = arr_entry.radius_km + altitude_km
        return _native.compute_arrival_delta_v(
            transfer.v_inf_arrival_mag, orbit_radius, arr_entry.mu,
        )

    # -- Introspection -------------------------------------------------------

    def __repr__(self) -> str:
        return f"Transfer({self._dep_key} -> {self._arr_key}, central={self._cb_key})"
