"""Transfer — unified interface for interplanetary transfer analysis."""

from __future__ import annotations

import logging
from typing import Optional

import numpy as np

import leibniz._native as _native

from ..catalog.bodies import BODY_CATALOG
from ..core.ephemeris import EphemerisService
from ..types.configs.mga import (
    MGADSMAlgorithmConfig,
    MGADSMConstraintConfig,
    MGADSMCustomTargetConfig,
    MGADSMDecisionBoundsConfig,
)
from ..types.models.epoch import Epoch, EpochUnit
from ..types.models.flyby import Flyby, TisserandBodyGrid, TisserandContourData
from ..types.models.lambert import (
    LambertBranch,
    LambertDirection,
    LambertPath,
    LambertPorkchop,
    LambertTransfer,
)
from ..types.models.mga import (
    MGADSMSolution,
    MGAMissionMode,
    MGAPropagation,
    MGASequenceEnumeration,
    MGATrajectoryModel,
)
from ..types.models.trajectory import Trajectory
from ._helpers import resolve_body, nullable_grid, safe_float

_log = logging.getLogger(__name__)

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

        pc = t.porkchop(departure_window_days=120, grid_size=41)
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
        central_body: str = "sun",
    ) -> None:
        dep_key, dep_entry = resolve_body(from_body)
        arr_key, arr_entry = resolve_body(to_body)
        cb_key, cb_entry = resolve_body(central_body)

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

    # -- Configuration -------------------------------------------------------

    def depart_at(self, epoch: Epoch) -> Transfer:
        self._departure_epoch = epoch
        return self

    def arrive_at(self, epoch: Epoch) -> Transfer:
        self._arrival_epoch = epoch
        return self

    def set_direction(self, direction: LambertDirection) -> Transfer:
        self._direction = direction
        return self

    def set_path(self, path: LambertPath) -> Transfer:
        self._path = path
        return self

    def set_branch(self, branch: LambertBranch) -> Transfer:
        self._branch = branch
        return self

    def set_revolutions(self, revolutions: int) -> Transfer:
        self._revolutions = revolutions
        return self

    # -- Lambert -------------------------------------------------------------

    def lambert(self, *, n_samples: int = 400) -> LambertTransfer:
        """Solve a single Lambert transfer with the current configuration."""
        dep = self._departure_epoch.value
        arr = self._arrival_epoch.value
        tof = arr - dep
        ephemeris = EphemerisService.get()
        mu = float(self._cb_entry.mu)
        _log.info(
            "Transfer.lambert: positions/velocities from ephemeris relative to observer=%r; "
            "solver mu from central %r (mu=%.6g km^3/s^2); arc refit uses native two_body with same mu only",
            self._cb_key,
            self._cb_key,
            mu,
        )

        dep_state = np.array(
            ephemeris.get_body_state(self._dep_key, dep, observer=self._cb_key),
            dtype=np.float64,
        )
        arr_state = np.array(
            ephemeris.get_body_state(self._arr_key, arr, observer=self._cb_key),
            dtype=np.float64,
        )
        _log.info(
            "Lambert geometry: |r_dep|=%.6g km |r_arr|=%.6g km tof=%.6g s (same frame as observer)",
            float(np.linalg.norm(dep_state[:3])),
            float(np.linalg.norm(arr_state[:3])),
            float(tof),
        )

        raw = _native.solve_lambert(
            dep_state[:3], arr_state[:3], tof, mu,
            revolutions=self._revolutions,
            prograde=(self._direction == LambertDirection.PROGRADE),
            path=self._path.value,
            branch=self._branch.value,
        )

        v1 = np.array(raw.v1, dtype=np.float64)
        v2 = np.array(raw.v2, dtype=np.float64)
        transfer_y0 = np.concatenate((dep_state[:3], v1))
        t_eval = np.linspace(0.0, tof, max(n_samples, 2))

        _integrator = _native.Integrator(
            method="dop853", rtol=1e-10, atol=1e-10,
            max_step=1e300, min_step=1e-12, max_steps=1_000_000, order=8,
        )
        prop = _native.integrate_native(
            "two_body", {"mu": mu}, transfer_y0, t_eval,
            integrator=_integrator,
        )

        # integrate_native returns a PropagationResult object
        times = prop.times
        states = prop.states
        if hasattr(times, "tolist"):
            times = times.tolist()
        if hasattr(states, "tolist"):
            states = states.tolist()

        render_bodies = list(dict.fromkeys([self._cb_key, self._dep_key, self._arr_key]))
        ephem = ephemeris.get_body_positions(
            render_bodies, dep, 0.0, tof, len(times), observer=self._cb_key,
        )
        body_ephemeris = {
            name: Trajectory(
                times=ephem["sample_times"],
                states=[[*pos, 0, 0, 0] for pos in data["positions"]],
            )
            for name, data in ephem["bodies"].items()
        }

        v_inf_dep = (v1 - dep_state[3:]).tolist()
        v_inf_arr = (v2 - arr_state[3:]).tolist()
        c3 = float(np.dot(v_inf_dep, v_inf_dep))

        return LambertTransfer(
            departure_body=self._dep_key,
            arrival_body=self._arr_key,
            central_body=self._cb_key,
            departure_epoch=self._departure_epoch,
            arrival_epoch=self._arrival_epoch,
            path=self._path,
            branch=self._branch,
            direction=self._direction,
            revolutions=self._revolutions,
            tof_seconds=tof,
            trajectory=Trajectory(times=times, states=states),
            body_ephemeris=body_ephemeris,
            departure_body_state=dep_state.tolist(),
            arrival_body_state=arr_state.tolist(),
            v1_transfer=v1.tolist(),
            v2_transfer=v2.tolist(),
            v_inf_departure=v_inf_dep,
            v_inf_arrival=v_inf_arr,
            v_inf_departure_mag=float(np.linalg.norm(v_inf_dep)),
            v_inf_arrival_mag=float(np.linalg.norm(v_inf_arr)),
            c3_departure=c3,
            extremal_distances=list(raw.extremal_distances),
        )

    # -- Porkchop ------------------------------------------------------------

    def porkchop(
        self,
        *,
        departure_window_days: float = 120.0,
        arrival_window_days: float = 120.0,
        grid_size: int = 31,
    ) -> LambertPorkchop:
        """Compute a porkchop plot over departure/arrival windows."""
        dep = self._departure_epoch.value
        arr = self._arrival_epoch.value
        ephemeris = EphemerisService.get()
        mu = float(self._cb_entry.mu)

        dep_offsets = np.linspace(-departure_window_days, departure_window_days, grid_size) * 86400.0
        arr_offsets = np.linspace(-arrival_window_days, arrival_window_days, grid_size) * 86400.0
        deps = dep + dep_offsets
        arrs = arr + arr_offsets

        dep_states = np.array([
            ephemeris.get_body_state(self._dep_key, float(et), observer=self._cb_key)
            for et in deps
        ], dtype=np.float64)
        arr_states = np.array([
            ephemeris.get_body_state(self._arr_key, float(et), observer=self._cb_key)
            for et in arrs
        ], dtype=np.float64)

        raw = _native.solve_lambert_porkchop(
            dep_states, arr_states, deps, arrs, mu,
            self._revolutions,
            (self._direction == LambertDirection.PROGRADE),
            self._path.value,
            self._branch.value,
        )

        dep_epochs = [Epoch(value=float(et), unit=EpochUnit.ET_SECONDS) for et in deps]
        arr_epochs = [Epoch(value=float(et), unit=EpochUnit.ET_SECONDS) for et in arrs]
        best_dep_idx = raw.get("best_departure_index")
        best_arr_idx = raw.get("best_arrival_index")

        return LambertPorkchop(
            departure_body=self._dep_key,
            arrival_body=self._arr_key,
            central_body=self._cb_key,
            departure_epoch=self._departure_epoch,
            arrival_epoch=self._arrival_epoch,
            path=self._path,
            branch=self._branch,
            direction=self._direction,
            revolutions=self._revolutions,
            departure_window_days=departure_window_days,
            arrival_window_days=arrival_window_days,
            grid_size=grid_size,
            departure_epochs=dep_epochs,
            arrival_epochs=arr_epochs,
            c3_departure_grid=nullable_grid(raw["c3_departure_grid"]),
            v_inf_arrival_grid=nullable_grid(raw["v_inf_arrival_grid"]),
            tof_days_grid=nullable_grid(raw["tof_days_grid"]),
            feasible_count=int(raw.get("feasible_count", 0)),
            best_departure_epoch=dep_epochs[int(best_dep_idx)] if best_dep_idx is not None else None,
            best_arrival_epoch=arr_epochs[int(best_arr_idx)] if best_arr_idx is not None else None,
            best_c3_departure=safe_float(raw.get("best_c3_departure")),
            best_v_inf_arrival=safe_float(raw.get("best_v_inf_arrival")),
            best_tof_days=safe_float(raw.get("best_tof_days")),
        )

    # -- Flyby ---------------------------------------------------------------

    def flyby(
        self,
        body: str,
        v_inf_in: list[float],
        *,
        periapsis_radius_km: Optional[float] = None,
        beta: float = 0.0,
    ) -> Flyby:
        """Compute a gravity-assist flyby around a body."""
        body_key, body_entry = resolve_body(body)
        r_p = periapsis_radius_km or (body_entry.radius_km + body_entry.min_flyby_altitude_km)

        raw = _native.compute_flyby(
            np.array(v_inf_in, dtype=np.float64), r_p, beta, body_entry.mu,
        )

        return Flyby(
            body=body_key,
            v_inf_in=v_inf_in,
            v_inf_out=raw.v_inf_out,
            v_inf_mag=raw.v_inf_mag,
            turning_angle_deg=raw.turning_angle_deg,
            turning_angle_rad=raw.turning_angle_rad,
            eccentricity=raw.eccentricity,
            semi_major_axis_km=raw.semi_major_axis_km,
            periapsis_radius_km=raw.periapsis_radius_km,
            periapsis_altitude_km=r_p - body_entry.radius_km,
            impact_parameter_km=raw.impact_parameter_km,
            beta_rad=beta,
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
                body=g["body_id"],
                color=g.get("color", "#888888"),
                contours=[
                    TisserandContourData(v_inf=c["v_inf"], r_p_au=c["r_p_au"], r_a_au=c["r_a_au"])
                    for c in g.get("contours", [])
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
            sequences=raw.get("sequences", []),
            count=raw.get("count", 0),
        )

    # -- MGA: Optimize -------------------------------------------------------

    def optimize_mga(
        self,
        sequence: list[str],
        *,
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
    ) -> list[MGADSMSolution]:
        """Optimize an MGA/MGA-DSM trajectory for a given flyby sequence.

        Returns a list of solutions sorted by total delta-V.
        """
        ephemeris = EphemerisService.get()

        normalized = [s.strip().lower() for s in sequence]
        for body in normalized:
            if body != "custom_target":
                resolve_body(body)

        # Launch window from epochs or Transfer config
        if launch_window is not None:
            t0_lo, t0_hi = launch_window[0].value, launch_window[1].value
        else:
            t0_lo = self._departure_epoch.value
            t0_hi = self._departure_epoch.value

        mu_central = float(self._cb_entry.mu)

        # Build ephemeris tables
        db = decision_bounds
        tof_upper = 365.25 * 86400.0 * (len(normalized) - 1)
        if db and db.tof_bounds_days_per_leg:
            tof_upper = sum(b[1] for b in db.tof_bounds_days_per_leg) * 86400.0
        c = constraints
        if c and c.total_tof_days:
            tof_upper = c.total_tof_days[1] * 86400.0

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

        # Build bounds kwargs
        bounds_kwargs = {}
        if db:
            if db.launch_vinf_bounds_kms:
                bounds_kwargs["launch_vinf_bounds"] = db.launch_vinf_bounds_kms
            bounds_kwargs["launch_dir_u_bounds"] = list(db.launch_dir_u_bounds)
            bounds_kwargs["launch_dir_v_bounds"] = list(db.launch_dir_v_bounds)
            if db.tof_bounds_days_per_leg:
                bounds_kwargs["tof_bounds_per_leg_days"] = db.tof_bounds_days_per_leg
                bounds_kwargs["tof_bounds_days"] = [
                    min(b[0] for b in db.tof_bounds_days_per_leg),
                    max(b[1] for b in db.tof_bounds_days_per_leg),
                ]
            if db.alpha_bounds_per_leg:
                bounds_kwargs["alpha_bounds_per_leg"] = db.alpha_bounds_per_leg
            if db.periapsis_radius_bounds_km_per_flyby:
                bounds_kwargs["rp_bounds_per_flyby"] = db.periapsis_radius_bounds_km_per_flyby
            if db.gamma_bounds_rad_per_flyby:
                bounds_kwargs["gamma_bounds_per_flyby"] = db.gamma_bounds_rad_per_flyby

        if "launch_vinf_bounds" not in bounds_kwargs:
            bounds_kwargs["launch_vinf_bounds"] = [0.0, 20.0]
        if "tof_bounds_days" not in bounds_kwargs:
            bounds_kwargs["tof_bounds_days"] = [30.0, 365.25 * (len(normalized) - 1)]

        # Constraints kwargs
        constraint_kwargs = {}
        if c:
            if c.max_c3 is not None:
                constraint_kwargs["max_c3"] = c.max_c3
            if c.max_arrival_vinf is not None:
                constraint_kwargs["max_arrival_vinf"] = c.max_arrival_vinf
            if c.total_tof_days:
                constraint_kwargs["total_tof_bounds_days"] = list(c.total_tof_days)

        # Algorithm kwargs
        algo = algorithm or MGADSMAlgorithmConfig()
        algo_kwargs = {
            "algorithm": algo.name.value,
            "population_size": algo.population_size,
            "generations": algo.generations,
            "enable_sqp_refinement": algo.enable_sqp_refinement,
            "sqp_refinement_count": algo.sqp_refinement_count,
            "sqp_max_iterations": algo.sqp_max_iterations,
            "sqp_finite_diff_step": algo.sqp_finite_diff_step,
            "mbh_stop": algo.mbh_stop,
            "mbh_perturb": algo.mbh_perturb,
            "seed": algo.seed,
        }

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
            **bounds_kwargs,
            **constraint_kwargs,
            **algo_kwargs,
        )

        return [MGADSMSolution(**s) for s in raw.get("solutions", [])]

    # -- MGA: Propagate ------------------------------------------------------

    def propagate_mga(
        self,
        solution: MGADSMSolution,
        *,
        samples_per_leg: int = 300,
    ) -> MGAPropagation:
        """Propagate an optimized MGA solution as heliocentric two-body arcs."""
        ephemeris = EphemerisService.get()

        sequence = [self._dep_key] + [
            leg.arrival_body for leg in solution.legs
        ]
        launch = solution.launch_epoch.value
        legs_raw = [_flatten_epoch_fields(leg.model_dump()) for leg in solution.legs]
        mu_central = float(self._cb_entry.mu)

        raw = _native.propagate_mga(
            sequence=sequence,
            launch_epoch=launch,
            departure_state=solution.departure_state,
            legs=legs_raw,
            samples_per_leg=max(samples_per_leg, 20),
            mu_central=mu_central,
        )

        raw_times = [float(t) for t in raw["times"]]
        raw_states = raw["states"]
        if hasattr(raw_states, "tolist"):
            raw_states = raw_states.tolist()

        render_bodies = list(dict.fromkeys(
            ["sun"] + [b for b in sequence if b != "custom_target"]
        ))
        ephem = ephemeris.get_body_positions_at_times(render_bodies, launch, raw_times)
        body_ephemeris = {
            name: Trajectory(
                times=raw_times,
                states=[[*pos, 0, 0, 0] for pos in data["positions"]],
            )
            for name, data in ephem["bodies"].items()
        }

        return MGAPropagation(
            trajectory=Trajectory(times=raw_times, states=raw_states),
            body_ephemeris=body_ephemeris,
            sequence=sequence,
            launch_epoch=solution.launch_epoch,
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
