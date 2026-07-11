from __future__ import annotations

from collections.abc import Iterable, Sequence
from typing import TYPE_CHECKING

import leibniz._native as _native

if TYPE_CHECKING:
    from .planner import EventTrigger


def _collect_bounded_native_items(
    values: Iterable[object],
    *,
    limit: int,
    label: str,
    unwrap,
) -> list[object]:
    """Lower at most ``limit`` iterable entries without consuming an excess tail."""
    lowered: list[object] = []
    for index, value in enumerate(values):
        if index >= limit:
            raise ValueError(f"{label} exceeds the supported limit of {limit}")
        lowered.append(unwrap(value))
    return lowered


def _unwrap_event_trigger(trigger: "EventTrigger") -> _native.PyEventTrigger:
    # Deferred import to break the planner.py <-> objectives.py cycle.
    from .planner import EventTrigger as _EventTrigger

    if isinstance(trigger, _EventTrigger):
        return trigger.native
    raise TypeError("trigger must be an EventTrigger")


# ---------------------------------------------------------------------------
# TourLeg
# ---------------------------------------------------------------------------


class TourLeg:
    """One body in a multi-body tour, paired with an arrival type and window."""

    def __init__(self) -> None:
        raise TypeError(
            "Use TourLeg.flyby / TourLeg.rendezvous / TourLeg.orbit_insertion"
        )

    @classmethod
    def _from_native(cls, native_leg: object) -> TourLeg:
        if not isinstance(native_leg, _native.PyTourLeg):
            raise TypeError("native_leg must be a PyTourLeg")
        instance = cls.__new__(cls)
        instance._native_leg = native_leg
        return instance

    @property
    def native(self) -> _native.PyTourLeg:
        return self._native_leg

    @classmethod
    def flyby(
        cls,
        body: str,
        periapsis_km: float,
        window: tuple[float, float],
    ) -> TourLeg:
        return cls._from_native(_native.PyTourLeg.flyby(body, periapsis_km, window))

    @classmethod
    def rendezvous(cls, body: str, window: tuple[float, float]) -> TourLeg:
        return cls._from_native(_native.PyTourLeg.rendezvous(body, window))

    @classmethod
    def orbit_insertion(
        cls,
        body: str,
        target_orbit: Sequence[tuple[str, float] | dict[str, object]],
        window: tuple[float, float],
    ) -> TourLeg:
        return cls._from_native(
            _native.PyTourLeg.orbit_insertion(body, target_orbit, window)
        )

    def __repr__(self) -> str:
        return repr(self._native_leg)


# ---------------------------------------------------------------------------
# ManeuverObjective
# ---------------------------------------------------------------------------


class ManeuverObjective:
    """Public objective wrapper around the native planning DTO."""

    def __init__(self) -> None:
        raise TypeError("Use ManeuverObjective helper constructors")

    @classmethod
    def _from_native(cls, native_objective: object) -> ManeuverObjective:
        if not isinstance(native_objective, _native.PyManeuverObjective):
            raise TypeError("native_objective must be a PyManeuverObjective")
        instance = cls.__new__(cls)
        instance._native_objective = native_objective
        return instance

    @property
    def native(self) -> _native.PyManeuverObjective:
        return self._native_objective

    # -- Tier 1: Element targeting --------------------------------------------

    @classmethod
    def set_apoapsis(
        cls,
        target_km: float,
        *,
        is_altitude: bool = False,
    ) -> ManeuverObjective:
        return cls._from_native(
            _native.PyManeuverObjective.set_apoapsis(target_km, is_altitude=is_altitude)
        )

    @classmethod
    def set_periapsis(
        cls,
        target_km: float,
        *,
        is_altitude: bool = False,
    ) -> ManeuverObjective:
        return cls._from_native(
            _native.PyManeuverObjective.set_periapsis(
                target_km, is_altitude=is_altitude
            )
        )

    @classmethod
    def set_semi_major_axis(cls, target_km: float) -> ManeuverObjective:
        return cls._from_native(
            _native.PyManeuverObjective.set_semi_major_axis(target_km)
        )

    @classmethod
    def set_eccentricity(cls, target: float) -> ManeuverObjective:
        return cls._from_native(_native.PyManeuverObjective.set_eccentricity(target))

    @classmethod
    def set_inclination(cls, target_deg: float) -> ManeuverObjective:
        return cls._from_native(_native.PyManeuverObjective.set_inclination(target_deg))

    @classmethod
    def set_raan(cls, target_deg: float) -> ManeuverObjective:
        return cls._from_native(_native.PyManeuverObjective.set_raan(target_deg))

    @classmethod
    def set_arg_periapsis(cls, target_deg: float) -> ManeuverObjective:
        return cls._from_native(
            _native.PyManeuverObjective.set_arg_periapsis(target_deg)
        )

    @classmethod
    def set_period(cls, target_seconds: float) -> ManeuverObjective:
        return cls._from_native(_native.PyManeuverObjective.set_period(target_seconds))

    @classmethod
    def circularize(cls, *, at: str | None = None) -> ManeuverObjective:
        return cls._from_native(_native.PyManeuverObjective.circularize(at))

    @classmethod
    def target_orbit(
        cls,
        targets: Sequence[tuple[str, float] | dict[str, object]],
        *,
        repr: str | None = None,
    ) -> ManeuverObjective:
        return cls._from_native(
            _native.PyManeuverObjective.target_orbit(
                targets,
                repr=repr,
            )
        )

    # -- Tier 2: Standard transfers -------------------------------------------

    @classmethod
    def hohmann_transfer(
        cls,
        target_km: float,
        *,
        is_altitude: bool = False,
    ) -> ManeuverObjective:
        return cls._from_native(
            _native.PyManeuverObjective.hohmann_transfer(
                target_km, is_altitude=is_altitude
            )
        )

    @classmethod
    def bielliptic_transfer(
        cls,
        target_km: float,
        intermediate_km: float,
        *,
        is_altitude: bool = False,
        intermediate_is_altitude: bool = False,
    ) -> ManeuverObjective:
        return cls._from_native(
            _native.PyManeuverObjective.bielliptic_transfer(
                target_km,
                intermediate_km,
                is_altitude=is_altitude,
                intermediate_is_altitude=intermediate_is_altitude,
            )
        )

    @classmethod
    def phasing_maneuver(
        cls,
        target_phase_deg: float,
        *,
        n_revs: int | None = None,
    ) -> ManeuverObjective:
        return cls._from_native(
            _native.PyManeuverObjective.phasing_maneuver(
                target_phase_deg, n_revs=n_revs
            )
        )

    @classmethod
    def general_transfer(
        cls,
        target_orbit: Sequence[tuple[str, float] | dict[str, object]],
    ) -> ManeuverObjective:
        return cls._from_native(
            _native.PyManeuverObjective.general_transfer(target_orbit)
        )

    # -- Tier 3: Body-relative ------------------------------------------------

    @classmethod
    def match_element(
        cls,
        body: str,
        element: str,
        *,
        epoch_ref: str | None = None,
        epoch: float | None = None,
    ) -> ManeuverObjective:
        return cls._from_native(
            _native.PyManeuverObjective.match_element(
                body, element, epoch_ref=epoch_ref, epoch=epoch
            )
        )

    @classmethod
    def match_plane(
        cls,
        body: str,
        *,
        epoch_ref: str | None = None,
        epoch: float | None = None,
    ) -> ManeuverObjective:
        return cls._from_native(
            _native.PyManeuverObjective.match_plane(
                body, epoch_ref=epoch_ref, epoch=epoch
            )
        )

    @classmethod
    def coplanar_transfer(
        cls,
        body: str,
        *,
        epoch_ref: str | None = None,
        epoch: float | None = None,
    ) -> ManeuverObjective:
        return cls._from_native(
            _native.PyManeuverObjective.coplanar_transfer(
                body, epoch_ref=epoch_ref, epoch=epoch
            )
        )

    @classmethod
    def rendezvous(cls, body: str, window: tuple[float, float]) -> ManeuverObjective:
        return cls._from_native(_native.PyManeuverObjective.rendezvous(body, window))

    @classmethod
    def flyby(
        cls,
        body: str,
        periapsis_km: float,
        window: tuple[float, float],
    ) -> ManeuverObjective:
        return cls._from_native(
            _native.PyManeuverObjective.flyby(body, periapsis_km, window)
        )

    @classmethod
    def orbit_insertion(
        cls,
        body: str,
        target_orbit: Sequence[tuple[str, float] | dict[str, object]],
        window: tuple[float, float],
    ) -> ManeuverObjective:
        return cls._from_native(
            _native.PyManeuverObjective.orbit_insertion(
                body,
                target_orbit,
                window,
            )
        )

    # -- Tier 4: Escape / Capture ---------------------------------------------

    @classmethod
    def escape(
        cls,
        *,
        c3: float | None = None,
        vinf: float | None = None,
        declination_deg: float | None = None,
        raan_deg: float | None = None,
    ) -> ManeuverObjective:
        return cls._from_native(
            _native.PyManeuverObjective.escape(
                c3=c3,
                vinf=vinf,
                declination_deg=declination_deg,
                raan_deg=raan_deg,
            )
        )

    @classmethod
    def capture(
        cls,
        body: str,
        target_orbit: Sequence[tuple[str, float] | dict[str, object]],
    ) -> ManeuverObjective:
        return cls._from_native(
            _native.PyManeuverObjective.capture(
                body,
                target_orbit,
            )
        )

    # -- Conditions -----------------------------------------------------------

    @classmethod
    def wait_for_event(
        cls,
        trigger: EventTrigger,
        *,
        occurrence: int = 1,
    ) -> ManeuverObjective:
        return cls._from_native(
            _native.PyManeuverObjective.wait_for_event(
                _unwrap_event_trigger(trigger),
                occurrence=occurrence,
            )
        )

    @classmethod
    def wait_for_duration(cls, seconds: float) -> ManeuverObjective:
        return cls._from_native(_native.PyManeuverObjective.wait_for_duration(seconds))

    @classmethod
    def wait_for_epoch(cls, epoch_seconds: float) -> ManeuverObjective:
        return cls._from_native(
            _native.PyManeuverObjective.wait_for_epoch(epoch_seconds)
        )

    # -- Composite ------------------------------------------------------------

    @classmethod
    def sequence(
        cls,
        objectives: Iterable[ManeuverObjective],
    ) -> ManeuverObjective:
        return cls._from_native(
            _native.PyManeuverObjective.sequence(
                _collect_bounded_native_items(
                    objectives,
                    limit=int(_native.MAX_OBJECTIVE_TREE_NODES),
                    label="objective sequence size",
                    unwrap=_unwrap_objective,
                )
            )
        )

    @classmethod
    def multi_body_tour(cls, legs: Iterable[TourLeg]) -> ManeuverObjective:
        return cls._from_native(
            _native.PyManeuverObjective.multi_body_tour(
                _collect_bounded_native_items(
                    legs,
                    limit=int(_native.MAX_OBJECTIVE_TREE_LEAVES),
                    label="multi-body tour size",
                    unwrap=_unwrap_tour_leg,
                )
            )
        )

    def __repr__(self) -> str:
        return repr(self._native_objective)


class ObjectiveConstraints:
    """Public constraints wrapper around the native planning DTO."""

    def __init__(self) -> None:
        raise TypeError("Use constraints() to construct ObjectiveConstraints")

    @classmethod
    def _from_native(cls, native_constraints: object) -> ObjectiveConstraints:
        if not isinstance(native_constraints, _native.PyObjectiveConstraints):
            raise TypeError("native_constraints must be a PyObjectiveConstraints")
        instance = cls.__new__(cls)
        instance._native_constraints = native_constraints
        return instance

    @property
    def native(self) -> _native.PyObjectiveConstraints:
        return self._native_constraints

    def __repr__(self) -> str:
        return repr(self._native_constraints)


def _unwrap_objective(
    objective: ManeuverObjective,
) -> _native.PyManeuverObjective:
    if isinstance(objective, ManeuverObjective):
        return objective.native
    raise TypeError("objective must be a ManeuverObjective")


def _unwrap_constraints(
    value: ObjectiveConstraints | None,
) -> _native.PyObjectiveConstraints | None:
    if value is None:
        return None
    if isinstance(value, ObjectiveConstraints):
        return value.native
    raise TypeError("constraints must be an ObjectiveConstraints or None")


def _unwrap_tour_leg(leg: TourLeg) -> _native.PyTourLeg:
    if isinstance(leg, TourLeg):
        return leg.native
    raise TypeError("leg must be a TourLeg")


# Top-level convenience constructors -----------------------------------------


def circularize(*, at: str | None = None) -> ManeuverObjective:
    return ManeuverObjective.circularize(at=at)


def set_apoapsis(
    target_km: float,
    *,
    is_altitude: bool = False,
) -> ManeuverObjective:
    return ManeuverObjective.set_apoapsis(target_km, is_altitude=is_altitude)


def set_periapsis(
    target_km: float,
    *,
    is_altitude: bool = False,
) -> ManeuverObjective:
    return ManeuverObjective.set_periapsis(target_km, is_altitude=is_altitude)


def constraints(
    *,
    max_burns: int | None = None,
    max_total_dv_km_s: float | None = None,
    primer_refine: bool = False,
    time_window: tuple[float, float] | None = None,
    burn_timing: str | None = None,
    burn_timing_event: EventTrigger | None = None,
    burn_timing_near_epoch: float | None = None,
    burn_timing_near_epoch_tolerance_s: float | None = None,
    burn_timing_window: tuple[float, float] | None = None,
) -> ObjectiveConstraints:
    """Build constraints for the complete returned maneuver plan.

    ``max_burns`` and ``max_total_dv_km_s`` include commands already supplied
    to the planner as well as commands generated for its objectives. Timing
    constraints and primer refinement apply to the objective-generated suffix;
    supplied commands retain their explicit triggers and remain fixed.
    """
    return ObjectiveConstraints._from_native(
        _native.PyObjectiveConstraints(
            max_burns=max_burns,
            max_total_dv_km_s=max_total_dv_km_s,
            primer_refine=primer_refine,
            time_window=time_window,
            burn_timing=burn_timing,
            burn_timing_event=(
                _unwrap_event_trigger(burn_timing_event) if burn_timing_event else None
            ),
            burn_timing_near_epoch=burn_timing_near_epoch,
            burn_timing_near_epoch_tolerance_s=burn_timing_near_epoch_tolerance_s,
            burn_timing_window=burn_timing_window,
        )
    )


__all__ = [
    "ManeuverObjective",
    "ObjectiveConstraints",
    "TourLeg",
    "circularize",
    "constraints",
    "set_apoapsis",
    "set_periapsis",
]
