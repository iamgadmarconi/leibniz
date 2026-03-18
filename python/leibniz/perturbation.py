"""Typed perturbation specifications.

Provides a composable API for building perturbation configurations::

    from leibniz import j2, egm2008, drag, srp

    sim = leibniz.simulation("earth")
    sim.add_perturbation(j2())
    sim.add_perturbation(drag(cd=2.5, area_m2=20.0))
"""

from __future__ import annotations

from typing import Any, Literal


class Perturbation:
    """Base for all perturbation specs."""

    def _to_config(self) -> Any:
        """Convert to a ``PerturbationConfig`` Pydantic model."""
        from .types import PerturbationConfig
        return PerturbationConfig(**self._to_config_dict())

    def _to_config_dict(self) -> dict[str, Any]:
        raise NotImplementedError


class J2Perturbation(Perturbation):
    """Zonal harmonic gravity perturbation (J2, J3, J4)."""

    def __init__(self, *, degree: int = 2) -> None:
        self.degree = max(2, degree)

    def _to_config_dict(self) -> dict[str, Any]:
        return {
            "gravity": {"enabled": True, "model": "zonal", "degree": self.degree},
        }


class EGM2008Perturbation(Perturbation):
    """EGM2008 spherical harmonic gravity model."""

    def __init__(
        self,
        *,
        degree: int = 20,
        order: int | None = None,
        coeff_file: str | None = None,
    ) -> None:
        self.degree = max(2, degree)
        self.order = order
        self.coeff_file = coeff_file

    def _to_config_dict(self) -> dict[str, Any]:
        g: dict[str, Any] = {
            "enabled": True,
            "model": "egm2008",
            "degree": self.degree,
        }
        if self.order is not None:
            g["order"] = self.order
        if self.coeff_file is not None:
            g["coeff_file"] = self.coeff_file
        return {"gravity": g}


class DragPerturbation(Perturbation):
    """Atmospheric drag perturbation."""

    def __init__(
        self,
        *,
        cd: float = 2.2,
        area_m2: float = 10.0,
        mass_kg: float = 1000.0,
        atmosphere: Literal["exponential", "nrlmsis21"] = "exponential",
        f107: float | None = None,
        f107a: float | None = None,
        ap: float | None = None,
    ) -> None:
        self.cd = cd
        self.area_m2 = area_m2
        self.mass_kg = mass_kg
        self.atmosphere = atmosphere
        self.f107 = f107
        self.f107a = f107a
        self.ap = ap

    def _to_config_dict(self) -> dict[str, Any]:
        d: dict[str, Any] = {
            "enabled": True,
            "cd": self.cd,
            "area_m2": self.area_m2,
            "mass_kg": self.mass_kg,
            "atmosphere": self.atmosphere,
        }
        if self.f107 is not None:
            d["f107"] = self.f107
        if self.f107a is not None:
            d["f107a"] = self.f107a
        if self.ap is not None:
            d["ap"] = self.ap
        return {"drag": d}


class SRPPerturbation(Perturbation):
    """Solar radiation pressure perturbation."""

    def __init__(
        self,
        *,
        cr: float = 1.2,
        area_m2: float = 10.0,
        mass_kg: float = 1000.0,
        eclipse_model: Literal["cylindrical", "conical"] = "conical",
    ) -> None:
        self.cr = cr
        self.area_m2 = area_m2
        self.mass_kg = mass_kg
        self.eclipse_model = eclipse_model

    def _to_config_dict(self) -> dict[str, Any]:
        return {
            "srp": {
                "enabled": True,
                "cr": self.cr,
                "area_m2": self.area_m2,
                "mass_kg": self.mass_kg,
                "eclipse_model": self.eclipse_model,
            }
        }


def _merge_perturbation_configs(perts: list[Perturbation]) -> Any:
    """Merge a list of Perturbation objects into a single PerturbationConfig."""
    from .types import PerturbationConfig
    if not perts:
        return None
    merged: dict[str, Any] = {}
    for p in perts:
        d = p._to_config_dict()
        for key, val in d.items():
            if key in merged:
                merged[key].update(val)
            else:
                merged[key] = dict(val)
    return PerturbationConfig(**merged)


# ---------------------------------------------------------------------------
# Factory functions
# ---------------------------------------------------------------------------

def j2(*, degree: int = 2) -> J2Perturbation:
    """Create a J2 (zonal harmonic) gravity perturbation."""
    return J2Perturbation(degree=degree)


def egm2008(*, degree: int = 20, order: int | None = None, coeff_file: str | None = None) -> EGM2008Perturbation:
    """Create an EGM2008 spherical harmonic gravity perturbation."""
    return EGM2008Perturbation(degree=degree, order=order, coeff_file=coeff_file)


def drag(
    *,
    cd: float = 2.2,
    area_m2: float = 10.0,
    mass_kg: float = 1000.0,
    atmosphere: Literal["exponential", "nrlmsis21"] = "exponential",
    **kwargs: Any,
) -> DragPerturbation:
    """Create an atmospheric drag perturbation."""
    return DragPerturbation(cd=cd, area_m2=area_m2, mass_kg=mass_kg, atmosphere=atmosphere, **kwargs)


def srp(
    *,
    cr: float = 1.2,
    area_m2: float = 10.0,
    mass_kg: float = 1000.0,
    eclipse_model: Literal["cylindrical", "conical"] = "conical",
) -> SRPPerturbation:
    """Create a solar radiation pressure perturbation."""
    return SRPPerturbation(cr=cr, area_m2=area_m2, mass_kg=mass_kg, eclipse_model=eclipse_model)
