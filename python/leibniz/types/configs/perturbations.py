from typing import Optional

from pydantic import Field

from ..base import LeibnizBaseModel
from ..models.perturbations import GravityModel, AtmosphericModel, EclipseModel


class BasePerturbationConfig(LeibnizBaseModel):
    enabled: bool = False
    allow_fallback: bool = False
    coeff_file: Optional[str] = None

class GravityGradientConfig(BasePerturbationConfig):
    model: GravityModel = GravityModel.ZONAL
    degree: int = 2
    order: Optional[int] = None

class AtmosphericDragConfig(BasePerturbationConfig):
    atmosphere: AtmosphericModel = AtmosphericModel.EXPONENTIAL
    f107: Optional[float] = None
    f107a: Optional[float] = None
    ap: Optional[float] = None
    ap_history: Optional[list[float]] = None
    weather_sample_times: Optional[list[float]] = None
    f107_series: Optional[list[float]] = None
    f107a_series: Optional[list[float]] = None
    ap_series_flat: Optional[list[float]] = None

class SolarRadiationPressureConfig(BasePerturbationConfig):
    eclipse: EclipseModel = EclipseModel.CYLINDRICAL
    sun_radius_km: Optional[float] = None
    occulting_body_radius_km: Optional[float] = None

class PerturbationConfig(LeibnizBaseModel):
    gravity: GravityGradientConfig = Field(default_factory=GravityGradientConfig)
    drag: AtmosphericDragConfig = Field(default_factory=AtmosphericDragConfig)
    srp: SolarRadiationPressureConfig = Field(default_factory=SolarRadiationPressureConfig)
