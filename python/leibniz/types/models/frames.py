from enum import Enum


class ReferenceFrame(str, Enum):
    """SPICE-compatible inertial reference frames."""
    ECLIPJ2000 = "ECLIPJ2000"   # Ecliptic J2000
    J2000 = "J2000"             # Mean equator J2000
    GCRF = "GCRF"               # Geocentric Celestial Reference Frame
    LVLH = "LVLH"               # Local Vertical Local Horizontal
    VNB = "VNB"                 # Velocity-Normal-Binormal
    RTN = "RTN"                 # Radial-Transverse-Normal

    @property
    def origin(self) -> tuple[float, float, float, float, float, float]:
        """Origin state in frame coordinates [x, y, z, vx, vy, vz] (km, km/s)."""
        return (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)


class ReframeType(str, Enum):
    """High-level frame transformation type."""
    SUN_INERTIAL = "sun_inertial"
    BODY_INERTIAL = "body_inertial"
    BODY_ORBITAL_ROTATING = "body_orbital_rotating"
    BODY_FIXED_ROTATING = "body_fixed_rotating"
    CR3BP_ROTATING = "cr3bp_rotating"
    LVLH = "lvlh"
    VNB = "vnb"
    RTN = "rtn"