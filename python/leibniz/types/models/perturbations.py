from enum import Enum

class GravityModel(str, Enum):
    ZONAL = "zonal"
    EGM2008 = "egm2008"


class AtmosphericModel(str, Enum):
    EXPONENTIAL = "exponential"
    NRLMSIS21 = "nrlmsis21"


class EclipseModel(str, Enum):
    CYLINDRICAL = "cylindrical"
    CONICAL = "conical"