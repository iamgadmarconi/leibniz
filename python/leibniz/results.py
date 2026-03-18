"""Rich domain result types for the Leibniz public API.

These are user-facing dataclasses with numpy arrays and convenience properties.
NOT Pydantic models — they are returned by ``Leibniz.*`` methods.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any

import numpy as np


@dataclass
class Trajectory:
    """Result of a propagation (two-body, n-body, CR3BP, or custom)."""

    times: np.ndarray          # (n,) seconds
    states: np.ndarray         # (n, 6) km, km/s
    derivatives: np.ndarray    # (n, 6)
    accepted_steps: int
    rejected_steps: int
    body_ephemeris: dict[str, np.ndarray] | None = None
    acceleration_diagnostics: dict | None = None
    resolved_maneuver_epochs: list[float] | None = None

    @property
    def positions(self) -> np.ndarray:
        """(n, 3) position vectors in km."""
        return self.states[:, :3]

    @property
    def velocities(self) -> np.ndarray:
        """(n, 3) velocity vectors in km/s."""
        return self.states[:, 3:6]

    @property
    def duration(self) -> float:
        """Total propagation duration in seconds."""
        return float(self.times[-1] - self.times[0])

    def state_at(self, t: float) -> np.ndarray:
        """Linearly interpolate the state vector at time *t*."""
        return np.array([
            float(np.interp(t, self.times, self.states[:, i]))
            for i in range(self.states.shape[1])
        ])

    def to_dict(self) -> dict[str, Any]:
        """Serialize to a JSON-compatible dict."""
        d: dict[str, Any] = {
            "times": self.times.tolist(),
            "states": self.states.tolist(),
            "derivatives": self.derivatives.tolist(),
            "accepted_steps": self.accepted_steps,
            "rejected_steps": self.rejected_steps,
        }
        if self.body_ephemeris is not None:
            d["body_ephemeris"] = {
                k: (v.tolist() if isinstance(v, np.ndarray) else v)
                for k, v in self.body_ephemeris.items()
            }
        if self.acceleration_diagnostics is not None:
            d["acceleration_diagnostics"] = self.acceleration_diagnostics
        if self.resolved_maneuver_epochs is not None:
            d["resolved_maneuver_epochs"] = self.resolved_maneuver_epochs
        return d

    @classmethod
    def _from_sim_result(cls, sim: Any) -> Trajectory:
        """Build from internal ``dynamics.types.SimulationResult``."""
        body_eph = None
        if sim.body_ephemeris is not None:
            body_eph = {
                k: np.asarray(v) for k, v in sim.body_ephemeris.items()
            }
        return cls(
            times=np.asarray(sim.times, dtype=np.float64),
            states=np.asarray(sim.states, dtype=np.float64),
            derivatives=np.asarray(sim.derivatives, dtype=np.float64),
            accepted_steps=sim.accepted_steps,
            rejected_steps=sim.rejected_steps,
            body_ephemeris=body_eph,
            acceleration_diagnostics=sim.acceleration_diagnostics,
            resolved_maneuver_epochs=getattr(sim, "resolved_maneuver_epochs", None),
        )


@dataclass
class LambertResult:
    """Result of a Lambert transfer computation."""

    trajectory: Trajectory
    departure_body: str
    arrival_body: str
    central_body: str
    departure_epoch: str
    arrival_epoch: str
    tof_seconds: float
    v_inf_departure: np.ndarray
    v_inf_arrival: np.ndarray
    c3_departure: float
    departure_body_state: np.ndarray
    arrival_body_state: np.ndarray
    revolutions: int = 0
    prograde: bool = True
    path: str = "short"
    branch: str = "right"
    solver: str = "unknown"
    extremal_distances: np.ndarray | None = None

    def to_dict(self) -> dict[str, Any]:
        d = self.trajectory.to_dict()
        d.update({
            "departure_body": self.departure_body,
            "arrival_body": self.arrival_body,
            "central_body": self.central_body,
            "departure_epoch": self.departure_epoch,
            "arrival_epoch": self.arrival_epoch,
            "tof_seconds": self.tof_seconds,
            "v_inf_departure": self.v_inf_departure.tolist(),
            "v_inf_arrival": self.v_inf_arrival.tolist(),
            "v_inf_departure_mag": float(np.linalg.norm(self.v_inf_departure)),
            "v_inf_arrival_mag": float(np.linalg.norm(self.v_inf_arrival)),
            "c3_departure": self.c3_departure,
            "departure_body_state": self.departure_body_state.tolist(),
            "arrival_body_state": self.arrival_body_state.tolist(),
            "revolutions": self.revolutions,
            "prograde": self.prograde,
            "path": self.path,
            "branch": self.branch,
            "solver": self.solver,
        })
        if self.extremal_distances is not None:
            d["extremal_distances"] = self.extremal_distances.tolist()
        return d

    @classmethod
    def _from_raw(cls, data: dict[str, Any]) -> LambertResult:
        times = np.asarray(data["times"], dtype=np.float64)
        states = np.asarray(data["states"], dtype=np.float64)
        derivs = np.zeros_like(states)
        body_eph = None
        if data.get("body_ephemeris"):
            body_eph = {
                k: np.asarray(v) for k, v in data["body_ephemeris"].items()
            }
        traj = Trajectory(
            times=times,
            states=states,
            derivatives=derivs,
            accepted_steps=data.get("accepted_steps", 0),
            rejected_steps=data.get("rejected_steps", 0),
            body_ephemeris=body_eph,
        )
        return cls(
            trajectory=traj,
            departure_body=data["departure_body"],
            arrival_body=data["arrival_body"],
            central_body=data["central_body"],
            departure_epoch=data["departure_epoch"],
            arrival_epoch=data["arrival_epoch"],
            tof_seconds=data["tof_seconds"],
            v_inf_departure=np.asarray(data["v_inf_departure"]),
            v_inf_arrival=np.asarray(data["v_inf_arrival"]),
            c3_departure=data["c3_departure"],
            departure_body_state=np.asarray(data["departure_body_state"]),
            arrival_body_state=np.asarray(data["arrival_body_state"]),
            revolutions=data.get("revolutions", 0),
            prograde=data.get("prograde", True),
            path=data.get("path", "short"),
            branch=data.get("branch", "right"),
            solver=data.get("solver", "unknown"),
            extremal_distances=np.asarray(data["extremal_distances"]) if data.get("extremal_distances") else None,
        )


@dataclass
class PorkchopResult:
    """Result of a Lambert porkchop scan."""

    departure_body: str
    arrival_body: str
    central_body: str
    departure_epoch: str
    arrival_epoch: str
    departure_epochs: list[str]
    arrival_epochs: list[str]
    c3_departure_grid: list[list[float | None]]
    v_inf_arrival_grid: list[list[float | None]]
    tof_days_grid: list[list[float | None]]
    feasible_count: int
    best_departure_epoch: str | None = None
    best_arrival_epoch: str | None = None
    best_c3_departure: float | None = None
    best_v_inf_arrival: float | None = None
    best_tof_days: float | None = None

    def to_dict(self) -> dict[str, Any]:
        return {
            "departure_body": self.departure_body,
            "arrival_body": self.arrival_body,
            "central_body": self.central_body,
            "departure_epoch": self.departure_epoch,
            "arrival_epoch": self.arrival_epoch,
            "departure_epochs": self.departure_epochs,
            "arrival_epochs": self.arrival_epochs,
            "c3_departure_grid": self.c3_departure_grid,
            "v_inf_arrival_grid": self.v_inf_arrival_grid,
            "tof_days_grid": self.tof_days_grid,
            "feasible_count": self.feasible_count,
            "best_departure_epoch": self.best_departure_epoch,
            "best_arrival_epoch": self.best_arrival_epoch,
            "best_c3_departure": self.best_c3_departure,
            "best_v_inf_arrival": self.best_v_inf_arrival,
            "best_tof_days": self.best_tof_days,
        }

    @classmethod
    def _from_raw(cls, data: dict[str, Any]) -> PorkchopResult:
        return cls(**{k: data[k] for k in cls.__dataclass_fields__ if k in data})


@dataclass
class FlybyResult:
    """Result of a single gravity-assist flyby computation."""

    body: str
    v_inf_in: list[float]
    v_inf_out: list[float]
    v_inf_mag: float
    turning_angle_deg: float
    turning_angle_rad: float
    eccentricity: float
    semi_major_axis_km: float
    periapsis_radius_km: float
    periapsis_altitude_km: float
    impact_parameter_km: float
    beta_rad: float

    def to_dict(self) -> dict[str, Any]:
        return {f: getattr(self, f) for f in self.__dataclass_fields__}

    @classmethod
    def _from_raw(cls, data: dict[str, Any]) -> FlybyResult:
        return cls(**{k: data[k] for k in cls.__dataclass_fields__ if k in data})


@dataclass
class TisserandContour:
    """Single contour on a Tisserand plot."""

    v_inf: float
    r_p_au: list[float]
    r_a_au: list[float]


@dataclass
class TisserandBodyGrid:
    """Tisserand contours for one flyby body."""

    body_id: str
    color: str
    contours: list[TisserandContour]


@dataclass
class TisserandResult:
    """Result of a Tisserand diagram computation."""

    grids: list[TisserandBodyGrid]

    def to_dict(self) -> dict[str, Any]:
        return {
            "grids": [
                {
                    "body_id": g.body_id,
                    "color": g.color,
                    "contours": [
                        {"v_inf": c.v_inf, "r_p_au": c.r_p_au, "r_a_au": c.r_a_au}
                        for c in g.contours
                    ],
                }
                for g in self.grids
            ]
        }

    @classmethod
    def _from_raw(cls, data: dict[str, Any]) -> TisserandResult:
        grids = []
        for g in data.get("grids", []):
            contours = [
                TisserandContour(v_inf=c["v_inf"], r_p_au=c["r_p_au"], r_a_au=c["r_a_au"])
                for c in g.get("contours", [])
            ]
            grids.append(TisserandBodyGrid(body_id=g["body_id"], color=g["color"], contours=contours))
        return cls(grids=grids)


@dataclass
class MGAEnumerateResult:
    """Result of MGA sequence enumeration."""

    sequences: list[list[str]] = field(default_factory=list)
    count: int = 0

    def to_dict(self) -> dict[str, Any]:
        return {"sequences": self.sequences, "count": self.count}

    @classmethod
    def _from_raw(cls, data: dict[str, Any]) -> MGAEnumerateResult:
        return cls(
            sequences=data.get("sequences", []),
            count=data.get("count", len(data.get("sequences", []))),
        )


@dataclass
class MGAOptimizeResult:
    """Result of MGA/MGADSM optimization."""

    solutions: list[dict[str, Any]] = field(default_factory=list)
    best_cost: float | None = None

    def to_dict(self) -> dict[str, Any]:
        d: dict[str, Any] = {"solutions": self.solutions}
        if self.best_cost is not None:
            d["best_cost"] = self.best_cost
        return d

    @classmethod
    def _from_raw(cls, data: dict[str, Any]) -> MGAOptimizeResult:
        solutions = data.get("solutions", [])
        best_cost = None
        if solutions:
            costs = [s.get("cost") or s.get("total_dv", float("inf")) for s in solutions]
            best_cost = min(costs) if costs else None
        return cls(solutions=solutions, best_cost=best_cost)


@dataclass
class ManeuverPlan:
    """Result of objective-based maneuver planning."""

    burns: list[dict[str, Any]]
    total_delta_v: float
    converged: bool
    recipe_used: str = ""
    steps: list[dict[str, Any]] = field(default_factory=list)

    def to_dict(self) -> dict[str, Any]:
        return {
            "burns": self.burns,
            "total_delta_v": self.total_delta_v,
            "converged": self.converged,
            "recipe_used": self.recipe_used,
            "steps": self.steps,
        }

    @classmethod
    def _from_raw(cls, data: dict[str, Any]) -> ManeuverPlan:
        return cls(
            burns=data.get("burns", []),
            total_delta_v=data.get("total_delta_v", 0.0),
            converged=data.get("converged", False),
            recipe_used=data.get("recipe_used", ""),
            steps=data.get("steps", []),
        )


@dataclass
class Cr3bpOrbit:
    """A single orbit in the CR3BP."""

    system: str
    family: str
    libration_point: int
    mu: float
    initial_state: np.ndarray  # (6,) non-dimensional
    period: float | None = None
    jacobi: float | None = None
    trajectories_km: list[np.ndarray] | None = None

    @classmethod
    def _from_raw(cls, data: dict[str, Any]) -> Cr3bpOrbit:
        return cls(
            system=data.get("system", ""),
            family=data.get("family", ""),
            libration_point=data.get("libration_point", 0),
            mu=data.get("mu", 0.0),
            initial_state=np.asarray(data.get("initial_state", data.get("state", [])), dtype=np.float64),
            period=data.get("period"),
            jacobi=data.get("jacobi"),
        )


@dataclass
class LibrationPointSet:
    """L1-L5 positions for a CR3BP system."""

    system: str
    mu: float
    points: dict[str, np.ndarray]

    @classmethod
    def _from_raw(cls, data: dict[str, Any]) -> LibrationPointSet:
        pts = {}
        for key in ("L1", "L2", "L3", "L4", "L5"):
            val = data.get(key) or data.get(key.lower())
            if val is not None:
                pts[key] = np.asarray(val, dtype=np.float64)
        return cls(
            system=data.get("system", ""),
            mu=data.get("mu", 0.0),
            points=pts,
        )


@dataclass
class OrbitFamily:
    """Family of CR3BP orbits from continuation."""

    system: str
    orbits: list[dict[str, Any]] = field(default_factory=list)
    trajectories_km: list[np.ndarray] = field(default_factory=list)

    @classmethod
    def _from_raw(cls, data: dict[str, Any]) -> OrbitFamily:
        trajs = []
        for t in data.get("trajectories_km", []):
            trajs.append(np.asarray(t, dtype=np.float64))
        return cls(
            system=data.get("system", ""),
            orbits=data.get("orbits", data.get("members", [])),
            trajectories_km=trajs,
        )


@dataclass
class ManifoldSet:
    """Stable/unstable manifold trajectories."""

    stable: bool
    direction: str
    trajectories_km: list[np.ndarray] = field(default_factory=list)
    success_rate: float = 0.0

    @classmethod
    def _from_raw(cls, data: dict[str, Any]) -> ManifoldSet:
        trajs = []
        for t in data.get("trajectories_km", []):
            trajs.append(np.asarray(t, dtype=np.float64))
        return cls(
            stable=data.get("stable", True),
            direction=data.get("direction", "positive"),
            trajectories_km=trajs,
            success_rate=data.get("success_rate", 0.0),
        )


@dataclass
class CenterManifold:
    """Center manifold normal form coefficients."""

    system: str
    libration_point: int
    degree: int
    energy: float
    coefficients: list[dict[str, Any]] = field(default_factory=list)
    trajectories_km: list[np.ndarray] = field(default_factory=list)

    @classmethod
    def _from_raw(cls, data: dict[str, Any]) -> CenterManifold:
        trajs = []
        for t in data.get("trajectories_km", []):
            trajs.append(np.asarray(t, dtype=np.float64))
        return cls(
            system=data.get("system", ""),
            libration_point=data.get("libration_point", 1),
            degree=data.get("degree", 6),
            energy=data.get("energy", 0.0),
            coefficients=data.get("coefficients", []),
            trajectories_km=trajs,
        )


@dataclass
class PoincareMap:
    """Poincare section map from center manifold."""

    points: list[dict[str, Any]] = field(default_factory=list)
    axis_x: str = ""
    axis_y: str = ""

    @classmethod
    def _from_raw(cls, data: dict[str, Any]) -> PoincareMap:
        return cls(
            points=data.get("points", []),
            axis_x=data.get("axis_x", ""),
            axis_y=data.get("axis_y", ""),
        )


@dataclass
class HeteroclinicResult:
    """Heteroclinic connections between manifolds."""

    connections: list[dict[str, Any]] = field(default_factory=list)
    source_manifold: dict[str, Any] = field(default_factory=dict)
    target_manifold: dict[str, Any] = field(default_factory=dict)

    @classmethod
    def _from_raw(cls, data: dict[str, Any]) -> HeteroclinicResult:
        return cls(
            connections=data.get("connections", []),
            source_manifold=data.get("source_manifold", {}),
            target_manifold=data.get("target_manifold", {}),
        )
