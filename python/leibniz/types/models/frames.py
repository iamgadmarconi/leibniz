from enum import Enum


class FrameKind(str, Enum):
    """Category of reference frame."""
    INERTIAL = "inertial"
    BODY_FIXED = "body_fixed"
    ROTATING = "rotating"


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


FRAME_KINDS: dict[ReferenceFrame, FrameKind] = {f: FrameKind.INERTIAL for f in ReferenceFrame}


class StateType(str, Enum):
    """Coordinate representation of a state vector."""
    CARTESIAN = "cartesian"
    KEPLERIAN = "keplerian"
    NONDIMENSIONAL = "nondimensional"  # CR3BP normalized coordinates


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

INERTIAL_FRAMES = frozenset({ReferenceFrame.J2000, ReferenceFrame.ECLIPJ2000, ReferenceFrame.GCRF})
ROTATING_FRAMES = frozenset({ReferenceFrame.VNB, ReferenceFrame.RTN, ReferenceFrame.LVLH})