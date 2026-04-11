from __future__ import annotations

from collections.abc import Iterable

import leibniz._native as _native


class ManeuverObjective:
    """Public objective wrapper around the native planning DTO."""

    def __init__(self, native_objective: _native.PyManeuverObjective) -> None:
        self._native_objective = native_objective

    @property
    def native(self) -> _native.PyManeuverObjective:
        return self._native_objective

    @classmethod
    def circularize(cls, *, at: str | None = None) -> ManeuverObjective:
        return cls(_native.PyManeuverObjective.circularize(at))

    @classmethod
    def set_apoapsis(
        cls,
        target_km: float,
        *,
        is_altitude: bool = False,
    ) -> ManeuverObjective:
        return cls(_native.PyManeuverObjective.set_apoapsis(target_km, is_altitude))

    @classmethod
    def set_periapsis(
        cls,
        target_km: float,
        *,
        is_altitude: bool = False,
    ) -> ManeuverObjective:
        return cls(_native.PyManeuverObjective.set_periapsis(target_km, is_altitude))

    @classmethod
    def sequence(
        cls,
        objectives: Iterable[ManeuverObjective | _native.PyManeuverObjective],
    ) -> ManeuverObjective:
        return cls(
            _native.PyManeuverObjective.sequence(
                [_unwrap_objective(objective) for objective in objectives]
            )
        )

    def __repr__(self) -> str:
        return repr(self._native_objective)


class ObjectiveConstraints:
    """Public constraints wrapper around the native planning DTO."""

    def __init__(self, native_constraints: _native.PyObjectiveConstraints) -> None:
        self._native_constraints = native_constraints

    @property
    def native(self) -> _native.PyObjectiveConstraints:
        return self._native_constraints

    def __repr__(self) -> str:
        return repr(self._native_constraints)


def _unwrap_objective(
    objective: ManeuverObjective | _native.PyManeuverObjective,
) -> _native.PyManeuverObjective:
    if isinstance(objective, ManeuverObjective):
        return objective.native
    if isinstance(objective, _native.PyManeuverObjective):
        return objective
    raise TypeError("objective must be a ManeuverObjective")


def _unwrap_constraints(
    value: ObjectiveConstraints | _native.PyObjectiveConstraints | None,
) -> _native.PyObjectiveConstraints | None:
    if value is None:
        return None
    if isinstance(value, ObjectiveConstraints):
        return value.native
    if isinstance(value, _native.PyObjectiveConstraints):
        return value
    raise TypeError("constraints must be an ObjectiveConstraints or None")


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
) -> ObjectiveConstraints:
    return ObjectiveConstraints(
        _native.PyObjectiveConstraints(
            max_burns=max_burns,
            max_total_dv_km_s=max_total_dv_km_s,
            primer_refine=primer_refine,
        )
    )


__all__ = [
    "ManeuverObjective",
    "ObjectiveConstraints",
    "circularize",
    "constraints",
    "set_apoapsis",
    "set_periapsis",
]
