from ..base import LeibnizBaseModel


class TisserandContourData(LeibnizBaseModel):
    v_inf: float
    r_p_au: list[float]
    r_a_au: list[float]

class TisserandBodyGrid(LeibnizBaseModel):
    body: str
    color: str
    contours: list[TisserandContourData]


class Flyby(LeibnizBaseModel):
    """Result of a gravity-assist flyby around a body."""
    body: str
    v_inf_in: list[float]   # 3-element
    v_inf_out: list[float]  # 3-element
    v_inf_mag: float
    turning_angle_deg: float
    turning_angle_rad: float
    eccentricity: float
    semi_major_axis_km: float
    periapsis_radius_km: float
    periapsis_altitude_km: float
    impact_parameter_km: float
    beta_rad: float
