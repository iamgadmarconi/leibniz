from ..base import LeibnizBaseModel
from ..models.flyby import Flyby, TisserandBodyGrid


class TisserandResponse(LeibnizBaseModel):
    grids: list[TisserandBodyGrid]


class FlybyResponse(LeibnizBaseModel):
    flyby: Flyby
