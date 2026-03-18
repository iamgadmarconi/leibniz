"""Pydantic domain models for Leibniz.

This module is the single source of truth for all request, result, and
response types used by both the ``leibniz`` Python package and the
``server`` application.
"""

from __future__ import annotations

from typing import Any, Literal

from pydantic import BaseModel, Field, field_validator, model_validator


# ---------------------------------------------------------------------------
# Dynamics
# ---------------------------------------------------------------------------

class BuiltinDynamics(BaseModel):
    type: Literal["builtin"] = "builtin"
    model_id: str
    params: dict[str, float]
    system: str | None = None


class CustomDynamics(BaseModel):
    type: Literal["custom"] = "custom"
    equations: list[str]
    constants: dict[str, float] = Field(default_factory=dict)


class NBodyDynamics(BaseModel):
    type: Literal["nbody"] = "nbody"
    bodies: list[str]
    epoch: str  # ISO 8601 UTC
    frame: str = "ECLIPJ2000"


# ---------------------------------------------------------------------------
# Integrator
# ---------------------------------------------------------------------------

class IntegratorConfig(BaseModel):
    method: Literal["rk4", "rk6", "rk8", "rk45", "dop853"] = "dop853"
    rtol: float = 1e-12
    atol: float = 1e-12
    max_step: float = 1e300
    min_step: float = 1e-15
    max_steps: int = 10_000_000
    order: int = 4

    @field_validator("rtol", "atol")
    @classmethod
    def _positive_tolerance(cls, v: float, info: Any) -> float:
        if v <= 0:
            raise ValueError(f"{info.field_name} must be positive, got {v}")
        return v

    @field_validator("max_step")
    @classmethod
    def _positive_max_step(cls, v: float) -> float:
        if v <= 0:
            raise ValueError(f"max_step must be positive, got {v}")
        return v

    @field_validator("max_steps")
    @classmethod
    def _bounded_max_steps(cls, v: int) -> int:
        if v < 1 or v > 100_000_000:
            raise ValueError(f"max_steps must be between 1 and 100_000_000, got {v}")
        return v


# ---------------------------------------------------------------------------
# Perturbations
# ---------------------------------------------------------------------------

class GravityConfig(BaseModel):
    enabled: bool = False
    model: Literal["zonal", "egm2008"] = "zonal"
    degree: int = 2
    order: int | None = None
    coeff_file: str | None = None


class DragConfig(BaseModel):
    enabled: bool = False
    cd: float = 2.2
    area_m2: float = 10.0
    mass_kg: float = 1000.0
    atmosphere: Literal["exponential", "nrlmsis21"] = "exponential"
    f107: float | None = None
    f107a: float | None = None
    ap: float | None = None
    ap_history: list[float] | None = None
    weather_sample_times: list[float] | None = None
    f107_series: list[float] | None = None
    f107a_series: list[float] | None = None
    ap_series_flat: list[float] | None = None
    allow_fallback: bool = False


class SRPConfig(BaseModel):
    enabled: bool = False
    cr: float = 1.2
    area_m2: float = 10.0
    mass_kg: float = 1000.0
    eclipse_model: Literal["cylindrical", "conical"] = "conical"
    sun_radius_km: float | None = None
    occulting_body_radius_km: float | None = None


class PerturbationConfig(BaseModel):
    gravity: GravityConfig = Field(default_factory=GravityConfig)
    drag: DragConfig = Field(default_factory=DragConfig)
    srp: SRPConfig = Field(default_factory=SRPConfig)


class AccelerationDiagnosticsRequest(BaseModel):
    enabled: bool = False
    max_points: int = 4000


# ---------------------------------------------------------------------------
# Maneuvers
# ---------------------------------------------------------------------------

class EventTriggerSpec(BaseModel):
    """Event-based trigger for a burn."""

    condition: Literal[
        "periapsis", "apoapsis", "ascending_node", "descending_node",
        "true_anomaly", "radius",
        "closest_approach", "soi_entry", "soi_exit", "eclipse_entry", "eclipse_exit",
    ]
    occurrence: int = 1
    window: list[float] | None = Field(default=None, min_length=2, max_length=2)
    offset: float = 0.0
    threshold: float | None = None  # angle (deg) for true_anomaly, radius (km) for radius
    direction: Literal["ascending", "descending", "either"] = "either"
    body: str | None = None  # for multi-body events (closest_approach, soi_*, eclipse_*)
    soi_radius_km: float | None = None


class ImpulsiveBurnSpec(BaseModel):
    """Single impulsive burn: epoch or event trigger, delta-V [vx, vy, vz] km/s."""

    epoch: float | None = None
    trigger: EventTriggerSpec | None = None
    delta_v: list[float] = Field(min_length=3, max_length=3)
    frame: Literal["inertial", "lvlh", "vnb"] = "inertial"
    frame_origin: list[float] = Field(default=[0.0, 0.0, 0.0, 0.0, 0.0, 0.0], min_length=6, max_length=6)


# ---------------------------------------------------------------------------
# Simulation
# ---------------------------------------------------------------------------

class SimulationRequest(BaseModel):
    dynamics: BuiltinDynamics | CustomDynamics | NBodyDynamics
    initial_state: list[float] | None = None  # Optional for n-body (solar-system-only mode)
    time_span: tuple[float, float]
    num_points: int = 1000
    integrator: IntegratorConfig = Field(default_factory=IntegratorConfig)
    central_body: str = "sun"
    state_type: Literal["cartesian", "keplerian"] = "cartesian"
    epoch: str | None = None
    render_asteroids: bool = False
    render_comets: bool = False
    include_asteroid_physics: bool = False
    include_comet_physics: bool = False
    render_bodies: list[str] | None = None
    perturbations: PerturbationConfig | None = None
    acceleration_diagnostics: AccelerationDiagnosticsRequest | None = None
    maneuvers: list[ImpulsiveBurnSpec] | None = None


class Diagnostics(BaseModel):
    accepted_steps: int
    rejected_steps: int
    wall_time_ms: float


class AccelerationDiagnosticsResponse(BaseModel):
    frame: str
    units: str
    sample_source: str
    sample_times: list[float]
    term_ids: list[str]
    values_by_term: dict[str, list[list[float]]]


class SimulationResponse(BaseModel):
    times: list[float]
    states: list[list[float]]
    derivatives: list[list[float]]
    diagnostics: Diagnostics
    body_ephemeris: dict[str, list[list[float]]] | None = None
    ground_track_terminator: dict[str, list[list[float]] | list[float]] | None = None
    acceleration_diagnostics: AccelerationDiagnosticsResponse | None = None
    resolved_maneuver_epochs: list[float] | None = None

    @classmethod
    def from_trajectory(cls, traj: Any, wall_ms: float = 0.0) -> "SimulationResponse":
        """Build from a :class:`~leibniz.results.Trajectory`."""
        body_eph = None
        if traj.body_ephemeris is not None:
            body_eph = {
                k: (v.tolist() if hasattr(v, "tolist") else v)
                for k, v in traj.body_ephemeris.items()
            }
        return cls(
            times=traj.times.tolist() if hasattr(traj.times, "tolist") else list(traj.times),
            states=traj.states.tolist() if hasattr(traj.states, "tolist") else list(traj.states),
            derivatives=traj.derivatives.tolist() if hasattr(traj.derivatives, "tolist") else list(traj.derivatives),
            diagnostics=Diagnostics(
                accepted_steps=traj.accepted_steps,
                rejected_steps=traj.rejected_steps,
                wall_time_ms=round(wall_ms, 3),
            ),
            body_ephemeris=body_eph,
            acceleration_diagnostics=traj.acceleration_diagnostics,
            resolved_maneuver_epochs=traj.resolved_maneuver_epochs,
        )


# ---------------------------------------------------------------------------
# Models / Bodies
# ---------------------------------------------------------------------------

class ModelSchema(BaseModel):
    id: str
    name: str
    dim: int
    params: list[str]
    states: list[str]
    description: str


class BodyInfo(BaseModel):
    id: str
    spice_id: int
    mu: float
    radius_km: float
    color: str
    name: str | None = None


# ---------------------------------------------------------------------------
# Lambert Transfers
# ---------------------------------------------------------------------------

class LambertTransferRequest(BaseModel):
    departure_body: str
    arrival_body: str
    departure_epoch: str
    arrival_epoch: str
    central_body: str = "sun"
    prograde: bool = True
    path: Literal["short", "long"] = "short"
    branch: Literal["right", "left"] = "right"
    revolutions: int = 0
    n_samples: int = 400

    @field_validator("departure_body", "arrival_body", "central_body")
    @classmethod
    def _normalize_body(cls, v: str) -> str:
        return v.strip().lower()

    @field_validator("revolutions")
    @classmethod
    def _non_negative_revs(cls, v: int) -> int:
        if v < 0:
            raise ValueError("revolutions must be non-negative")
        return v

    @field_validator("n_samples")
    @classmethod
    def _min_samples(cls, v: int) -> int:
        if v < 2:
            raise ValueError("n_samples must be at least 2")
        return v

    @model_validator(mode="after")
    def _bodies_differ(self) -> LambertTransferRequest:
        if self.departure_body == self.arrival_body:
            raise ValueError("departure_body and arrival_body must be different")
        return self


class LambertTransferResponse(BaseModel):
    departure_body: str
    arrival_body: str
    central_body: str
    departure_epoch: str
    arrival_epoch: str
    tof_seconds: float
    revolutions: int
    prograde: bool = True
    path: str
    branch: str
    solver: str
    accepted_steps: int
    rejected_steps: int
    times: list[float]
    states: list[list[float]]
    body_ephemeris: dict[str, list[list[float]]]
    departure_body_state: list[float]
    arrival_body_state: list[float]
    v1_transfer: list[float]
    v2_transfer: list[float]
    v_inf_departure: list[float]
    v_inf_arrival: list[float]
    v_inf_departure_mag: float
    v_inf_arrival_mag: float
    c3_departure: float | None = None
    extremal_distances: list[float]


class LambertPorkchopRequest(BaseModel):
    departure_body: str
    arrival_body: str
    departure_epoch: str
    arrival_epoch: str
    central_body: str = "sun"
    prograde: bool = True
    path: Literal["short", "long"] = "short"
    branch: Literal["right", "left"] = "right"
    revolutions: int = 0
    departure_window_days: float = 120.0
    arrival_window_days: float = 120.0
    grid_size: int = 31

    @field_validator("departure_body", "arrival_body", "central_body")
    @classmethod
    def _normalize_body(cls, v: str) -> str:
        return v.strip().lower()

    @field_validator("departure_window_days", "arrival_window_days")
    @classmethod
    def _positive_window(cls, v: float, info: Any) -> float:
        if v <= 0:
            raise ValueError(f"{info.field_name} must be positive")
        return v

    @field_validator("grid_size")
    @classmethod
    def _bounded_grid(cls, v: int) -> int:
        if v < 5 or v > 81:
            raise ValueError("grid_size must be between 5 and 81")
        return v


class LambertPorkchopResponse(BaseModel):
    departure_body: str
    arrival_body: str
    central_body: str
    departure_epoch: str
    arrival_epoch: str
    prograde: bool = True
    path: str
    branch: str
    revolutions: int
    departure_window_days: float
    arrival_window_days: float
    grid_size: int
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


# ---------------------------------------------------------------------------
# Tisserand / Flyby
# ---------------------------------------------------------------------------

class TisserandRequest(BaseModel):
    bodies: list[str] = Field(default_factory=lambda: ["venus", "earth", "mars", "jupiter"])
    v_inf_min: float = 1.0
    v_inf_max: float = 15.0
    n_contours: int = 10
    n_points: int = 100


class TisserandContourData(BaseModel):
    v_inf: float
    r_p_au: list[float]
    r_a_au: list[float]


class TisserandBodyGrid(BaseModel):
    body_id: str
    color: str
    contours: list[TisserandContourData]


class TisserandResponse(BaseModel):
    grids: list[TisserandBodyGrid]


class FlybyRequest(BaseModel):
    body: str = "earth"
    v_inf_in: list[float] = Field(default_factory=lambda: [5.0, 0.0, 0.0])
    periapsis_radius: float | None = None
    beta: float = 0.0


class FlybyResponse(BaseModel):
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


# ---------------------------------------------------------------------------
# MGA / MGADSM
# ---------------------------------------------------------------------------

class MGADSMLegResult(BaseModel):
    departure_body: str
    arrival_body: str
    departure_epoch_et: float
    departure_epoch_utc: str
    arrival_epoch_et: float
    arrival_epoch_utc: str
    dsm_epoch_et: float | None = None
    dsm_epoch_utc: str | None = None
    tof_days: float
    alpha: float | None = None
    revolutions: int
    path: str
    branch: str
    departure_state: list[float]
    dsm_state_pre: list[float] | None = None
    dsm_state_post: list[float] | None = None
    arrival_state: list[float]
    v_inf_dep: list[float]
    v_inf_arr: list[float]
    v_inf_dep_mag: float
    v_inf_arr_mag: float
    dsm_delta_v: list[float] | None = None
    dsm_dv: float


class MGADSMFlybyResult(BaseModel):
    body: str
    epoch_et: float
    epoch_utc: str
    body_state: list[float]
    v_inf_in: list[float]
    v_inf_out: list[float]
    v_inf_in_mag: float
    v_inf_out_mag: float
    periapsis_radius_km: float
    periapsis_altitude_km: float
    gamma_rad: float | None = None
    delta_v: float = 0.0
    turning_angle_rad: float
    turning_angle_deg: float
    eccentricity: float
    semi_major_axis_km: float
    impact_parameter_km: float


class MGADSMDecisionVector(BaseModel):
    launch_vinf: float | None = None
    launch_dir_u: float | None = None
    launch_dir_v: float | None = None
    tof_days: list[float]
    alpha: list[float] | None = None
    periapsis_radius_km: list[float] | None = None
    gamma_rad: list[float] | None = None


class MGAEnumerateRequest(BaseModel):
    departure_body: str = "earth"
    arrival_body: str = "jupiter"
    flyby_candidates: list[str] = Field(default_factory=lambda: ["venus", "earth", "mars"])
    max_flybys: int = 2
    allow_resonant: bool = False


class MGAEnumerateResponse(BaseModel):
    departure_body: str
    arrival_body: str
    flyby_candidates: list[str]
    max_flybys: int
    allow_resonant: bool
    sequences: list[list[str]]
    count: int


class MGADSMDecisionBoundsRequest(BaseModel):
    launch_vinf_bounds_kms: list[float] | None = Field(default=None, min_length=2, max_length=2)
    launch_dir_u_bounds: list[float] = Field(default_factory=lambda: [0.0, 1.0], min_length=2, max_length=2)
    launch_dir_v_bounds: list[float] = Field(default_factory=lambda: [0.0, 1.0], min_length=2, max_length=2)
    tof_bounds_days_per_leg: list[list[float]] | None = None
    alpha_bounds_per_leg: list[list[float]] | None = None
    periapsis_radius_bounds_km_per_flyby: list[list[float]] | None = None
    gamma_bounds_rad_per_flyby: list[list[float]] | None = None


class MGADSMConstraintRequest(BaseModel):
    total_tof_days: list[float] | None = Field(default=None, min_length=2, max_length=2)
    max_c3: float | None = None
    max_arrival_vinf: float | None = None


class MGADSMAlgorithmRequest(BaseModel):
    name: Literal["jde_sqp", "mbh_sqp", "sqp"] = "jde_sqp"
    population_size: int = 0
    generations: int = 500
    enable_sqp_refinement: bool = False
    sqp_refinement_count: int = 5
    sqp_max_iterations: int = 150
    sqp_finite_diff_step: float = 1.0e-5
    mbh_stop: int = 5
    mbh_perturb: float = 0.01
    seed: int = 42


class MGADSMCustomTargetRequest(BaseModel):
    body_id: str = "custom_target"
    epoch_et: float
    keplerian: list[float] = Field(min_length=6, max_length=6)
    mu: float = 0.0
    radius_km: float = 0.0
    min_flyby_altitude_km: float = 0.0


class MGADSMOptimizeRequest(BaseModel):
    sequence: list[str]
    launch_window: list[str] = Field(min_length=2, max_length=2)
    trajectory_model: Literal["mgadsm", "mga"] = "mgadsm"
    launch_vinf_bounds_kms: list[float] | None = Field(default=None, min_length=2, max_length=2)
    tof_bounds_days: list[float] | None = Field(default=None, min_length=2, max_length=2)
    max_total_tof_days: float | None = None
    mission_mode: Literal[
        "orbit_insertion",
        "total_dv_orbit_insertion",
        "rendezvous",
        "total_dv_rendezvous",
        "asteroid_target",
        "time2aus",
    ] = "total_dv_orbit_insertion"
    departure_altitude_km: float = 200.0
    arrival_altitude_km: float = 300.0
    arrival_eccentricity: float = 0.0
    max_c3: float | None = None
    max_arrival_vinf: float | None = None
    max_revolutions: int = 0
    allow_short_way: bool = True
    allow_long_way: bool = False
    allow_right_branch: bool = True
    allow_left_branch: bool = True
    max_family_combinations: int = 256
    decision_bounds: MGADSMDecisionBoundsRequest | None = None
    constraints: MGADSMConstraintRequest | None = None
    algorithm: MGADSMAlgorithmRequest | None = None
    custom_target: MGADSMCustomTargetRequest | None = None
    population_size: int = 0
    generations: int = 500

    @field_validator("sequence")
    @classmethod
    def _min_sequence(cls, v: list[str]) -> list[str]:
        normalized = [s.strip().lower() for s in v]
        if len(normalized) < 2:
            raise ValueError("sequence must have at least 2 bodies")
        return normalized


class MGADSMSolution(BaseModel):
    trajectory_model: str
    mission_mode: str
    total_dv: float
    onboard_dv: float
    departure_dv: float
    arrival_dv: float
    total_dsm_dv: float
    launch_vinf: float
    c3_departure: float
    v_inf_arrival: float
    launch_epoch_et: float
    launch_epoch_utc: str
    tof_days: list[float]
    total_tof_days: float
    decision: MGADSMDecisionVector
    legs: list[MGADSMLegResult]
    flybys: list[MGADSMFlybyResult]
    departure_state: list[float]
    arrival_state: list[float]


class MGADSMOptimizeResponse(BaseModel):
    sequence: list[str]
    trajectory_model: str
    mission_mode: str
    algorithm_used: str
    solutions: list[MGADSMSolution]
    best_dv: float
    f_evals: int
    family_assignments_considered: int
    converged: bool


class MGAPropagateRequest(BaseModel):
    sequence: list[str]
    launch_epoch_et: float
    launch_epoch_utc: str | None = None
    total_tof_days: float
    departure_state: list[float]
    legs: list[MGADSMLegResult]
    samples_per_leg: int = 300


class MGAPropagateResponse(BaseModel):
    times: list[float]
    states: list[list[float]]
    body_ephemeris: dict[str, list[list[float]]]
    sequence: list[str]
    launch_epoch_utc: str
    total_tof_days: float


# ---------------------------------------------------------------------------
# Ground Stations / Ephemeris
# ---------------------------------------------------------------------------

class GroundStationInfo(BaseModel):
    id: str
    name: str
    code: str
    spice_id: int
    complex: str
    network: str
    lat_deg: float
    lon_deg: float


class EphemerisRequest(BaseModel):
    bodies: list[str]
    epoch: str
    t0_offset: float = 0.0
    tf_offset: float = 86400.0
    n_samples: int = 1000
    render_asteroids: bool = False
    render_comets: bool = False
    ground_stations: list[str] | None = None


# ---------------------------------------------------------------------------
# Reframe / Validate
# ---------------------------------------------------------------------------

class ReframeRequest(BaseModel):
    frame_type: Literal[
        "sun_inertial",
        "body_inertial",
        "body_orbital_rotating",
        "body_fixed_rotating",
        "cr3bp_rotating",
        "lvlh",
    ] = "sun_inertial"
    reference_body: str = "sun"
    frame_params: dict[str, Any] = Field(default_factory=dict)


class ValidateRequest(BaseModel):
    equations: list[str]
    constants: dict[str, float] = Field(default_factory=dict)


class ValidateResponse(BaseModel):
    valid: bool
    error: str | None = None


# ---------------------------------------------------------------------------
# CR3BP
# ---------------------------------------------------------------------------

class Cr3bpInitialConditionRequest(BaseModel):
    session_id: str | None = None
    system: str = "earth_moon"
    family: Literal["halo", "lyapunov", "vertical", "lissajous"] = "halo"
    libration_point: Literal[1, 2] = 1
    amplitude_x: float | None = None
    amplitude_y: float | None = None
    amplitude_z: float | None = None
    zenith: Literal["northern", "southern"] = "northern"
    target_jacobi: float | None = None
    phi: float = 0.0
    psi: float = 0.0


class Cr3bpInitialConditionResponse(BaseModel):
    system: str
    family: str
    libration_point: int
    mu: float
    initial_state: list[float]
    period_nd: float | None = None
    jacobi: float | None = None


class Cr3bpLibrationPoint(BaseModel):
    id: Literal["L1", "L2", "L3", "L4", "L5"]
    index: int
    position_rot_nd: list[float]
    position_rot_km: list[float]
    jacobi: float | None = None


class Cr3bpLibrationPointsRequest(BaseModel):
    session_id: str | None = None
    system: str = "earth_moon"


class Cr3bpLibrationPointsResponse(BaseModel):
    system: str
    primary: str
    secondary: str
    mu: float
    points: list[Cr3bpLibrationPoint]


class Cr3bpTrajectoryOverlay(BaseModel):
    id: str
    states_rot_km: list[list[float]]
    period_nd: float | None = None
    jacobi: float | None = None


class Cr3bpCoefficientTerm(BaseModel):
    term: str
    value: str


class Cr3bpOrbitFamilyRequest(BaseModel):
    session_id: str | None = None
    system: str = "earth_moon"
    family: Literal["halo", "lyapunov", "vertical"] = "halo"
    libration_point: Literal[1, 2] = 1
    amplitude_x: float | None = None
    amplitude_z: float | None = None
    zenith: Literal["northern", "southern"] = "northern"
    target_jacobi: float | None = None
    target_axis: Literal["auto", "x", "y", "z", "jacobi"] = "auto"
    target_parameter: float | None = None
    step_size: float = 0.01
    max_members: int = 30
    propagation_steps: int = 1000


class Cr3bpOrbitFamilyResponse(BaseModel):
    system: str
    family: str
    libration_point: int
    accepted_count: int
    rejected_count: int
    success_rate: float
    iterations: int
    trajectories: list[Cr3bpTrajectoryOverlay]
    logs: list[str] = Field(default_factory=list)


class Cr3bpManifoldRequest(BaseModel):
    session_id: str | None = None
    system: str = "earth_moon"
    family: Literal["halo", "lyapunov", "vertical"] = "halo"
    libration_point: Literal[1, 2] = 1
    amplitude_x: float | None = None
    amplitude_z: float | None = None
    zenith: Literal["northern", "southern"] = "northern"
    target_jacobi: float | None = None
    stable: bool = True
    direction: Literal["positive", "negative"] = "positive"
    step: float = 0.02
    integration_fraction: float = 0.75
    eigenvector_index: int = 1
    displacement: float = 1e-6
    dt: float = 1e-3
    method: Literal["fixed", "adaptive", "symplectic"] = "adaptive"
    order: int = 8
    propagation_steps: int = 1000


class Cr3bpManifoldResponse(BaseModel):
    system: str
    family: str
    libration_point: int
    stable: bool
    direction: str
    success_rate: float
    trajectories: list[Cr3bpTrajectoryOverlay]
    logs: list[str] = Field(default_factory=list)


class Cr3bpCenterManifoldRequest(BaseModel):
    session_id: str | None = None
    system: str = "earth_moon"
    libration_point: Literal[1, 2] = 1
    degree: int = 6
    energy: float = 0.7
    section_coord: str = "q3"


class Cr3bpCenterManifoldResponse(BaseModel):
    system: str
    libration_point: int
    degree: int
    energy: float
    section_coord: str
    seed_state: list[float]
    coefficients: list[Cr3bpCoefficientTerm] = Field(default_factory=list)
    logs: list[str] = Field(default_factory=list)


class Cr3bpCenterManifoldMapRequest(BaseModel):
    session_id: str | None = None
    system: str = "earth_moon"
    libration_point: Literal[1, 2] = 1
    degree: int = 6
    energy: float = 0.7
    section_coord: str = "q3"
    axis_x: str = "p2"
    axis_y: str = "q3"
    seeding_strategy: str = "axis_aligned"
    n_seeds: int | None = None
    iterations: int | None = None


class Cr3bpCenterManifoldMapResponse(BaseModel):
    system: str
    libration_point: int
    degree: int
    energy: float
    section_coord: str
    axis_x: str
    axis_y: str
    valid_axes: list[str] = Field(default_factory=list)
    points: list[list[float]]
    coefficients: list[Cr3bpCoefficientTerm] = Field(default_factory=list)
    logs: list[str] = Field(default_factory=list)


class Cr3bpCenterManifoldMapLiftPointRequest(BaseModel):
    session_id: str | None = None
    system: str = "earth_moon"
    libration_point: Literal[1, 2] = 1
    degree: int = 6
    energy: float = 0.7
    section_coord: str = "q3"
    point: list[float]


class Cr3bpCenterManifoldMapLiftPointResponse(BaseModel):
    system: str
    libration_point: int
    degree: int
    energy: float
    section_coord: str
    point: list[float]
    seed_state: list[float]
    logs: list[str] = Field(default_factory=list)


class Cr3bpConnectionSeed(BaseModel):
    family: Literal["halo", "lyapunov", "vertical"] = "halo"
    libration_point: Literal[1, 2] = 1
    amplitude_x: float | None = None
    amplitude_z: float | None = None
    zenith: Literal["northern", "southern"] = "northern"
    target_jacobi: float | None = None


class Cr3bpConnectionManifoldParams(BaseModel):
    stable: bool = True
    direction: Literal["positive", "negative"] = "positive"
    step: float = 0.02
    integration_fraction: float = 0.75
    eigenvector_index: int = 1
    displacement: float = 1e-6
    dt: float = 1e-3
    method: Literal["fixed", "adaptive", "symplectic"] = "adaptive"
    order: int = 8
    propagation_steps: int = 1000


class Cr3bpConnectionSectionParams(BaseModel):
    section_axis: Literal["x", "y", "z"] = "x"
    section_offset: float | None = None
    plane_coords: tuple[Literal["x", "y", "z"], Literal["x", "y", "z"]] = ("y", "z")
    direction: Literal[1, -1] | None = None


class Cr3bpConnectionSearchParams(BaseModel):
    delta_v_tol: float = 1.0
    ballistic_tol: float = 1e-8
    eps2d: float = 0.1
    n_workers: int | None = 1


class Cr3bpHeteroclinicConnectionsRequest(BaseModel):
    session_id: str | None = None
    system: str = "earth_moon"
    source_seed: Cr3bpConnectionSeed = Field(default_factory=Cr3bpConnectionSeed)
    target_seed: Cr3bpConnectionSeed = Field(default_factory=Cr3bpConnectionSeed)
    source_manifold: Cr3bpConnectionManifoldParams = Field(
        default_factory=lambda: Cr3bpConnectionManifoldParams(stable=False, direction="negative")
    )
    target_manifold: Cr3bpConnectionManifoldParams = Field(
        default_factory=lambda: Cr3bpConnectionManifoldParams(stable=True, direction="positive")
    )
    section: Cr3bpConnectionSectionParams = Field(default_factory=Cr3bpConnectionSectionParams)
    search: Cr3bpConnectionSearchParams = Field(default_factory=Cr3bpConnectionSearchParams)


class Cr3bpHeteroclinicConnectionResult(BaseModel):
    id: str
    kind: Literal["impulsive", "ballistic"]
    delta_v: float
    point2d: list[float]
    state_u: list[float]
    state_s: list[float]
    index_u: int
    index_s: int
    trajectory_index_u: int
    trajectory_index_s: int


class Cr3bpHeteroclinicConnectionsResponse(BaseModel):
    system: str
    section_axis: str
    section_offset: float
    plane_coords: list[str]
    direction: int | None = None
    points_src: list[list[float]] = Field(default_factory=list)
    points_tgt: list[list[float]] = Field(default_factory=list)
    labels: list[str] = Field(default_factory=list)
    connections: list[Cr3bpHeteroclinicConnectionResult] = Field(default_factory=list)
    connection_count: int = 0
    ballistic_count: int = 0
    impulsive_count: int = 0
    best_delta_v: float | None = None
    logs: list[str] = Field(default_factory=list)


# ---------------------------------------------------------------------------
# Objective-based maneuver planning
# ---------------------------------------------------------------------------

class ElementTargetSchema(BaseModel):
    element: str
    value: float


class TimeWindowSchema(BaseModel):
    earliest: float
    latest: float


class ObjectiveConstraintsSchema(BaseModel):
    max_burns: int | None = None
    max_total_dv_km_s: float | None = None
    time_window: TimeWindowSchema | None = None


class ManeuverObjectiveSchema(BaseModel):
    """Discriminated union for maneuver objectives. The ``type`` field selects
    the variant."""

    type: str
    # Element targeting
    target_km: float | None = None
    is_altitude: bool = True
    target: float | None = None
    target_deg: float | None = None
    target_seconds: float | None = None
    at: str | None = None
    # Target orbit / general transfer
    targets: list[ElementTargetSchema] | None = None
    target_orbit: list[ElementTargetSchema] | None = None
    repr: str | None = None
    # Bi-elliptic
    intermediate_km: float | None = None
    intermediate_is_altitude: bool = True
    # Phasing
    target_phase_deg: float | None = None
    n_revs: int | None = None
    # Body-relative
    body: str | None = None
    element_name: str | None = None
    epoch_ref: str | None = None
    window: TimeWindowSchema | None = None
    periapsis_km: float | None = None
    # Escape
    energy_type: str | None = None
    energy_value: float | None = None
    declination_deg: float | None = None
    raan_deg: float | None = None
    # WaitFor condition
    condition: str | None = None
    seconds: float | None = None
    occurrence: int | None = None
    threshold: float | None = None
    direction: str | None = None
    body_index: int | None = None
    sun_index: int | None = None
    soi_radius_km: float | None = None
    # Sequence
    objectives: list["ManeuverObjectiveSchema"] | None = None


class PriorBurnSchema(BaseModel):
    epoch: float = 0.0
    delta_v: list[float] = Field(default_factory=lambda: [0.0, 0.0, 0.0])


class ObjectivePlanRequest(BaseModel):
    objective: ManeuverObjectiveSchema
    # Body names for SOI resolution (order matches body_index in conditions)
    body_names: list[str] | None = None
    # Context
    initial_state: list[float] = Field(default_factory=lambda: [0.0] * 6)
    state_type: str = "cartesian"
    epoch: float = 0.0
    epoch_iso: str | None = None
    mu: float = 398600.4418
    dynamics_mode: str = "two_body"
    mu_star: float | None = None
    central_body: str | None = None
    central_body_radius: float | None = None
    # Prior maneuvers (planner propagates through these before planning)
    prior_burns: list[PriorBurnSchema] | None = None
    # Constraints & strategy
    constraints: ObjectiveConstraintsSchema | None = None
    strategy: str = "auto"

    @field_validator("mu")
    @classmethod
    def _positive_mu(cls, v: float) -> float:
        if v <= 0:
            raise ValueError(f"mu must be positive, got {v}")
        return v


class PlannedBurnSchema(BaseModel):
    epoch: float
    delta_v: list[float]
    magnitude: float


class StepResultSchema(BaseModel):
    label: str
    delta_v: float
    n_burns: int


class ObjectivePlanResponse(BaseModel):
    burns: list[PlannedBurnSchema]
    total_delta_v: float
    converged: bool
    recipe_used: str
    steps: list[StepResultSchema] = Field(default_factory=list)


class RecipeInfoSchema(BaseModel):
    name: str
    description: str
    score: float


class ListRecipesRequest(BaseModel):
    objective: ManeuverObjectiveSchema
    # Context (same as ObjectivePlanRequest)
    initial_state: list[float] = Field(default_factory=lambda: [0.0] * 6)
    epoch: float = 0.0
    mu: float = 398600.4418
    dynamics_mode: str = "two_body"
    central_body_radius: float | None = None


class ListRecipesResponse(BaseModel):
    recipes: list[RecipeInfoSchema]
