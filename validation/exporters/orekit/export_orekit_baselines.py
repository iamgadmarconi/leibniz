"""Export Orekit two-body reference trajectories for Leibniz validation."""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
from dataclasses import dataclass
from pathlib import Path


EARTH_MU_KM3_S2 = 398_600.435_507
EARTH_MU_M3_S2 = EARTH_MU_KM3_S2 * 1.0e9
EARTH_RADIUS_KM = 6_378.137
EARTH_J2 = 1.08262668e-3
EARTH_J3 = -2.53265648e-6
EARTH_J4 = -1.61962159e-6
EARTH_POLE_RA_DEG = 0.0
# IAU/WGCCRE J2000 EQUATORIAL pole declination. The previous value (66.56,
# the pole's ECLIPTIC latitude) deliberately rotated genuine Orekit output
# into the old, wrong leibniz catalog convention so the baselines would
# "pass" against a J2 axis tilted 23.44 deg off the true pole. With +90 the
# pole rotation is the identity and baselines are raw EME2000 Orekit truth.
EARTH_POLE_DEC_DEG = 90.0
EARTH_ROTATION_RATE_RAD_S = 7.2921159e-5
MOON_MU_KM3_S2 = 4_902.800_066
SUN_RADIUS_KM = 695_700.0
AU_KM = 149_597_870.7
SOLAR_PRESSURE_N_M2 = 4.56e-6

REPO_ROOT = Path(os.environ.get("LEIBNIZ_REPO_ROOT", Path(__file__).resolve().parents[3]))
KERNEL_DIR = Path(os.environ.get("LEIBNIZ_KERNELS", REPO_ROOT / "data" / "kernels"))
EGM2008_COEFF_PATH = Path(
    os.environ.get(
        "LEIBNIZ_EGM2008_COEFFS",
        REPO_ROOT
        / "data"
        / "gravity"
        / "EGM2008_Spherical_Harmonics"
        / "EGM2008_to2190_TideFree",
    )
)


@dataclass(frozen=True)
class KeplerCase:
    case_id: str
    description: str
    a_km: float
    e: float
    i_deg: float
    raan_deg: float
    aop_deg: float
    ta_deg: float
    samples: int
    tolerance_position_rss_km: float = 1.0e-3
    tolerance_velocity_rss_km_s: float = 1.0e-6

    @property
    def period_s(self) -> float:
        return 2.0 * math.pi * math.sqrt(self.a_km**3 / EARTH_MU_KM3_S2)

    @property
    def filename(self) -> str:
        return f"{self.case_id}.csv"


@dataclass(frozen=True)
class EventCase:
    case_id: str
    description: str
    a_km: float
    e: float
    i_deg: float
    raan_deg: float
    aop_deg: float
    ta_deg: float
    target_ta_deg: float
    event_type: str
    event_component: int
    event_value: float
    direction: int
    expected_edge: str
    tolerance_time_abs_s: float = 1.0e-3
    tolerance_position_rss_km: float = 5.0e-3
    tolerance_velocity_rss_km_s: float = 5.0e-6

    @property
    def period_s(self) -> float:
        return 2.0 * math.pi * math.sqrt(self.a_km**3 / EARTH_MU_KM3_S2)

    @property
    def filename(self) -> str:
        return f"{self.case_id}.json"


@dataclass(frozen=True)
class ZonalNumericalCase:
    case_id: str
    description: str
    degree: int
    a_km: float
    e: float
    i_deg: float
    raan_deg: float
    aop_deg: float
    ta_deg: float
    duration_s: float
    samples: int
    tolerance_position_rss_km: float
    tolerance_velocity_rss_km_s: float

    @property
    def filename(self) -> str:
        return f"{self.case_id}.csv"


@dataclass(frozen=True)
class DragNumericalCase:
    case_id: str
    description: str
    a_km: float
    e: float
    i_deg: float
    raan_deg: float
    aop_deg: float
    ta_deg: float
    duration_s: float
    samples: int
    mass_kg: float
    area_m2: float
    cd: float
    tolerance_position_rss_km: float
    tolerance_velocity_rss_km_s: float

    @property
    def filename(self) -> str:
        return f"{self.case_id}.csv"


@dataclass(frozen=True)
class SphericalHarmonicsNumericalCase:
    case_id: str
    description: str
    degree: int
    order: int
    a_km: float
    e: float
    i_deg: float
    raan_deg: float
    aop_deg: float
    ta_deg: float
    duration_s: float
    samples: int
    tolerance_position_rss_km: float
    tolerance_velocity_rss_km_s: float

    @property
    def filename(self) -> str:
        return f"{self.case_id}.csv"


@dataclass(frozen=True)
class ThirdBodyNumericalCase:
    case_id: str
    description: str
    third_body: str
    third_body_mu_km3_s2: float
    a_km: float
    e: float
    i_deg: float
    raan_deg: float
    aop_deg: float
    ta_deg: float
    duration_s: float
    samples: int
    tolerance_position_rss_km: float
    tolerance_velocity_rss_km_s: float

    @property
    def filename(self) -> str:
        return f"{self.case_id}.csv"


@dataclass(frozen=True)
class SrpNumericalCase:
    case_id: str
    description: str
    initial_state_km: list[float]
    duration_s: float
    samples: int
    mass_kg: float
    area_m2: float
    cr: float
    eclipse_model: str
    tolerance_position_rss_km: float
    tolerance_velocity_rss_km_s: float

    @property
    def filename(self) -> str:
        return f"{self.case_id}.csv"


def _radius_crossing_true_anomaly_deg(a_km: float, e: float, radius_km: float, *, outbound: bool) -> float:
    p = a_km * (1.0 - e * e)
    cos_ta = (p / radius_km - 1.0) / e
    cos_ta = max(-1.0, min(1.0, cos_ta))
    ta = math.acos(cos_ta)
    if not outbound:
        ta = 2.0 * math.pi - ta
    return math.degrees(ta)


CASES = [
    KeplerCase(
        case_id="orekit_two_body_leo_circular_one_period",
        description="Orekit Keplerian propagator: circular LEO over one period.",
        a_km=7_000.0,
        e=0.0,
        i_deg=28.5,
        raan_deg=40.0,
        aop_deg=0.0,
        ta_deg=0.0,
        samples=241,
    ),
    KeplerCase(
        case_id="orekit_two_body_eccentric_one_period",
        description="Orekit Keplerian propagator: eccentric Earth orbit over one period.",
        a_km=10_000.0,
        e=0.25,
        i_deg=35.0,
        raan_deg=20.0,
        aop_deg=60.0,
        ta_deg=0.0,
        samples=361,
    ),
    KeplerCase(
        case_id="orekit_two_body_geo_circular_one_period",
        description="Orekit Keplerian propagator: near-equatorial GEO-radius circular orbit over one period.",
        a_km=42_164.0,
        e=0.0,
        i_deg=0.1,
        raan_deg=15.0,
        aop_deg=0.0,
        ta_deg=0.0,
        samples=289,
    ),
    KeplerCase(
        case_id="orekit_two_body_molniya_one_period",
        description="Orekit Keplerian propagator: Molniya-like high-eccentricity inclined orbit over one period.",
        a_km=26_600.0,
        e=0.74,
        i_deg=63.4,
        raan_deg=270.0,
        aop_deg=270.0,
        ta_deg=0.0,
        samples=361,
    ),
]


EVENT_CASES = [
    EventCase(
        case_id="orekit_event_ascending_node_eccentric",
        description="Orekit Keplerian reference event: eccentric inclined orbit ascending node.",
        a_km=10_000.0,
        e=0.25,
        i_deg=42.0,
        raan_deg=25.0,
        aop_deg=50.0,
        ta_deg=20.0,
        target_ta_deg=310.0,
        event_type="plane_crossing",
        event_component=2,
        event_value=0.0,
        direction=1,
        expected_edge="rising",
    ),
    EventCase(
        case_id="orekit_event_descending_node_eccentric",
        description="Orekit Keplerian reference event: eccentric inclined orbit descending node.",
        a_km=10_000.0,
        e=0.25,
        i_deg=42.0,
        raan_deg=25.0,
        aop_deg=50.0,
        ta_deg=20.0,
        target_ta_deg=130.0,
        event_type="plane_crossing",
        event_component=2,
        event_value=0.0,
        direction=-1,
        expected_edge="falling",
    ),
    EventCase(
        case_id="orekit_event_radius_outbound_eccentric",
        description="Orekit Keplerian reference event: eccentric orbit outbound radius crossing.",
        a_km=12_000.0,
        e=0.35,
        i_deg=30.0,
        raan_deg=15.0,
        aop_deg=40.0,
        ta_deg=20.0,
        target_ta_deg=_radius_crossing_true_anomaly_deg(12_000.0, 0.35, 11_000.0, outbound=True),
        event_type="sphere_crossing",
        event_component=0,
        event_value=11_000.0,
        direction=1,
        expected_edge="rising",
    ),
    EventCase(
        case_id="orekit_event_radius_inbound_eccentric",
        description="Orekit Keplerian reference event: eccentric orbit inbound radius crossing.",
        a_km=12_000.0,
        e=0.35,
        i_deg=30.0,
        raan_deg=15.0,
        aop_deg=40.0,
        ta_deg=20.0,
        target_ta_deg=_radius_crossing_true_anomaly_deg(12_000.0, 0.35, 11_000.0, outbound=False),
        event_type="sphere_crossing",
        event_component=0,
        event_value=11_000.0,
        direction=-1,
        expected_edge="falling",
    ),
]


ZONAL_NUMERICAL_CASES = [
    ZonalNumericalCase(
        case_id="orekit_zonal_j2_leo_one_day",
        description=(
            "Orekit numerical propagator with Holmes-Featherstone J2 gravity: "
            "inclined LEO over one day."
        ),
        degree=2,
        a_km=7_000.0,
        e=0.001,
        i_deg=63.4,
        raan_deg=40.0,
        aop_deg=20.0,
        ta_deg=10.0,
        duration_s=86_400.0,
        samples=145,
        tolerance_position_rss_km=1.0e-3,
        tolerance_velocity_rss_km_s=1.0e-6,
    ),
    ZonalNumericalCase(
        case_id="orekit_zonal_j2_j3_j4_short_arc",
        description=(
            "Orekit numerical propagator with Holmes-Featherstone J2/J3/J4 "
            "gravity over a short LEO arc."
        ),
        degree=4,
        a_km=7_000.0,
        e=0.01,
        i_deg=50.0,
        raan_deg=20.0,
        aop_deg=30.0,
        ta_deg=40.0,
        duration_s=3_600.0,
        samples=61,
        tolerance_position_rss_km=1.0e-3,
        tolerance_velocity_rss_km_s=1.0e-6,
    ),
]


DRAG_NUMERICAL_CASES = [
    DragNumericalCase(
        case_id="orekit_drag_exponential_leo_short_arc",
        description=(
            "Orekit numerical propagator with DragForce, an exponential atmosphere, "
            "and a co-rotating Earth atmosphere over a low-altitude LEO arc."
        ),
        a_km=EARTH_RADIUS_KM + 200.0,
        e=0.0,
        i_deg=45.0,
        raan_deg=35.0,
        aop_deg=0.0,
        ta_deg=15.0,
        duration_s=600.0,
        samples=31,
        mass_kg=100.0,
        area_m2=100.0,
        cd=2.5,
        tolerance_position_rss_km=1.0e-3,
        tolerance_velocity_rss_km_s=1.0e-6,
    ),
]


SPHERICAL_HARMONICS_NUMERICAL_CASES = [
    SphericalHarmonicsNumericalCase(
        case_id="orekit_egm2008_8x8_leo_short_arc",
        description=(
            "Orekit numerical propagator with Holmes-Featherstone EGM2008 "
            "8x8 gravity and SPICE IAU_EARTH body-fixed rotation over a LEO arc."
        ),
        degree=8,
        order=8,
        a_km=7_000.0,
        e=0.01,
        i_deg=51.6,
        raan_deg=12.0,
        aop_deg=75.0,
        ta_deg=25.0,
        duration_s=1_800.0,
        samples=61,
        tolerance_position_rss_km=2.0e-3,
        tolerance_velocity_rss_km_s=2.0e-6,
    ),
]


THIRD_BODY_NUMERICAL_CASES = [
    ThirdBodyNumericalCase(
        case_id="orekit_third_body_moon_leo_six_hours",
        description=(
            "Orekit numerical propagator with lunar ThirdBodyAttraction using "
            "SPICE Moon ephemerides over a six-hour LEO arc."
        ),
        third_body="moon",
        third_body_mu_km3_s2=MOON_MU_KM3_S2,
        a_km=8_000.0,
        e=0.05,
        i_deg=57.0,
        raan_deg=33.0,
        aop_deg=15.0,
        ta_deg=5.0,
        duration_s=21_600.0,
        samples=73,
        tolerance_position_rss_km=2.0e-3,
        tolerance_velocity_rss_km_s=2.0e-6,
    ),
]


SRP_NUMERICAL_CASES = [
    SrpNumericalCase(
        case_id="orekit_srp_cannonball_geo_short_arc",
        description=(
            "Orekit numerical propagator with SolarRadiationPressure and an "
            "isotropic cannonball spacecraft over a sunlit GEO-radius arc."
        ),
        initial_state_km=[
            7_600.0,
            -41_473.0,
            0.0,
            3.0240,
            0.5542,
            0.0,
        ],
        duration_s=7_200.0,
        samples=49,
        mass_kg=100.0,
        area_m2=50.0,
        cr=1.4,
        eclipse_model="conical",
        tolerance_position_rss_km=2.0e-3,
        tolerance_velocity_rss_km_s=2.0e-6,
    ),
]


def _init_orekit():
    import orekit_jpype as orekit

    jvm_path = None
    try:
        import jdk4py

        java_home = Path(jdk4py.JAVA_HOME)
        os.environ.setdefault("JAVA_HOME", str(java_home))
        os.environ["PATH"] = str(java_home / "bin") + os.pathsep + os.environ.get("PATH", "")
        candidate = Path(jdk4py.JAVA_HOME) / "bin" / "server" / "jvm.dll"
        if candidate.exists():
            jvm_path = str(candidate)
    except ImportError:
        pass

    jvm_args = ["--enable-native-access=ALL-UNNAMED"]
    if jvm_path is None:
        orekit.initVM(*jvm_args)
    else:
        orekit.initVM(*jvm_args, jvmpath=jvm_path)


def _linspace(start: float, stop: float, count: int) -> list[float]:
    if count < 2:
        return [start]
    step = (stop - start) / (count - 1)
    return [start + idx * step for idx in range(count)]


def _make_propagator(case: KeplerCase | EventCase):
    from org.hipparchus.util import FastMath
    from org.orekit.frames import FramesFactory
    from org.orekit.orbits import KeplerianOrbit, PositionAngleType
    from org.orekit.propagation.analytical import KeplerianPropagator
    from org.orekit.time import AbsoluteDate

    frame = FramesFactory.getEME2000()
    date = AbsoluteDate.J2000_EPOCH
    orbit = KeplerianOrbit(
        case.a_km * 1000.0,
        case.e,
        FastMath.toRadians(case.i_deg),
        FastMath.toRadians(case.aop_deg),
        FastMath.toRadians(case.raan_deg),
        FastMath.toRadians(case.ta_deg),
        PositionAngleType.TRUE,
        frame,
        date,
        EARTH_MU_M3_S2,
    )
    return frame, date, KeplerianPropagator(orbit)


def _cross(a: list[float], b: list[float]) -> list[float]:
    return [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]


def _norm(v: list[float]) -> float:
    return math.sqrt(sum(value * value for value in v))


def _normalize(v: list[float]) -> list[float]:
    n = _norm(v)
    if n == 0.0:
        raise ValueError("cannot normalize zero vector")
    return [value / n for value in v]


def _mat_transpose(matrix: list[list[float]]) -> list[list[float]]:
    return [[matrix[row][col] for row in range(3)] for col in range(3)]


def _mat_vec(matrix: list[list[float]], vector: list[float]) -> list[float]:
    return [sum(matrix[row][col] * vector[col] for col in range(3)) for row in range(3)]


def _pole_inertial_to_fixed_matrix(ra_deg: float, dec_deg: float) -> list[list[float]]:
    ra = math.radians(ra_deg)
    dec = math.radians(dec_deg)
    k = [math.cos(dec) * math.cos(ra), math.cos(dec) * math.sin(ra), math.sin(dec)]
    ref_axis = [0.0, 1.0, 0.0] if abs(k[2]) > 0.9 else [0.0, 0.0, 1.0]
    i = _normalize(_cross(ref_axis, k))
    j = _normalize(_cross(k, i))
    return [i, j, _normalize(k)]


def _rotate_state(matrix: list[list[float]], row: list[float]) -> list[float]:
    position = _mat_vec(matrix, row[1:4])
    velocity = _mat_vec(matrix, row[4:7])
    return [row[0], *position, *velocity]


def _zonal_coefficients(degree: int) -> dict[tuple[int, int], float]:
    j_coeffs = {
        2: EARTH_J2,
        3: EARTH_J3,
        4: EARTH_J4,
    }
    return {(n, 0): -j_coeffs[n] for n in range(2, degree + 1)}


class _NormalizedHarmonics:
    def __init__(self, date, coefficients: dict[tuple[int, int], float]) -> None:
        self._date = date
        self._coefficients = coefficients

    def getDate(self):
        return self._date

    def getNormalizedCnm(self, n: int, m: int) -> float:
        return self._coefficients.get((n, m), 0.0)

    def getNormalizedSnm(self, _n: int, _m: int) -> float:
        return 0.0


class _NormalizedProvider:
    def __init__(self, degree: int) -> None:
        from org.orekit.forces.gravity.potential import GravityFieldFactory
        from org.orekit.time import AbsoluteDate

        self._degree = degree
        self._date = AbsoluteDate.J2000_EPOCH
        unnormalization = GravityFieldFactory.getUnnormalizationFactors(degree, 0)
        self._coefficients = {
            (0, 0): 1.0,
            **{
                key: value / unnormalization[key[0]][key[1]]
                for key, value in _zonal_coefficients(degree).items()
            },
        }

    def getMaxDegree(self) -> int:
        return self._degree

    def getMaxOrder(self) -> int:
        return 0

    def getMu(self) -> float:
        return EARTH_MU_M3_S2

    def getAe(self) -> float:
        return EARTH_RADIUS_KM * 1000.0

    def getReferenceDate(self):
        return self._date

    def getTideSystem(self):
        from org.orekit.forces.gravity.potential import TideSystem

        return TideSystem.UNKNOWN

    def onDate(self, date):
        import jpype
        from org.orekit.forces.gravity.potential import NormalizedSphericalHarmonicsProvider

        return jpype.JProxy(
            NormalizedSphericalHarmonicsProvider.NormalizedSphericalHarmonics,
            inst=_NormalizedHarmonics(date, self._coefficients),
        )

    def getNormalizedC20(self, _date) -> float:
        return self._coefficients.get((2, 0), 0.0)


def _parse_fortran_float(value: str) -> float:
    return float(value.replace("D", "E").replace("d", "E"))


def _load_egm2008_coefficients(degree: int, order: int) -> dict[tuple[int, int], tuple[float, float]]:
    if not EGM2008_COEFF_PATH.is_file():
        raise FileNotFoundError(
            f"EGM2008 coefficient file not found: {EGM2008_COEFF_PATH}. "
            "Set LEIBNIZ_EGM2008_COEFFS or LEIBNIZ_REPO_ROOT."
        )
    coefficients: dict[tuple[int, int], tuple[float, float]] = {(0, 0): (1.0, 0.0)}
    with EGM2008_COEFF_PATH.open("r", encoding="utf-8", errors="ignore") as f:
        for line in f:
            parts = line.split()
            if len(parts) < 4:
                continue
            try:
                n = int(parts[0])
                m = int(parts[1])
            except ValueError:
                continue
            if n > degree:
                break
            if m > order:
                continue
            coefficients[(n, m)] = (_parse_fortran_float(parts[2]), _parse_fortran_float(parts[3]))
    return coefficients


class _EgmNormalizedHarmonics:
    def __init__(
        self,
        date,
        coefficients: dict[tuple[int, int], tuple[float, float]],
    ) -> None:
        self._date = date
        self._coefficients = coefficients

    def getDate(self):
        return self._date

    def getNormalizedCnm(self, n: int, m: int) -> float:
        return self._coefficients.get((n, m), (0.0, 0.0))[0]

    def getNormalizedSnm(self, n: int, m: int) -> float:
        return self._coefficients.get((n, m), (0.0, 0.0))[1]


class _EgmNormalizedProvider:
    def __init__(self, degree: int, order: int) -> None:
        from org.orekit.time import AbsoluteDate

        self._degree = degree
        self._order = order
        self._date = AbsoluteDate.J2000_EPOCH
        self._coefficients = _load_egm2008_coefficients(degree, order)

    def getMaxDegree(self) -> int:
        return self._degree

    def getMaxOrder(self) -> int:
        return self._order

    def getMu(self) -> float:
        return EARTH_MU_M3_S2

    def getAe(self) -> float:
        return EARTH_RADIUS_KM * 1000.0

    def getReferenceDate(self):
        return self._date

    def getTideSystem(self):
        from org.orekit.forces.gravity.potential import TideSystem

        return TideSystem.TIDE_FREE

    def onDate(self, date):
        import jpype
        from org.orekit.forces.gravity.potential import NormalizedSphericalHarmonicsProvider

        return jpype.JProxy(
            NormalizedSphericalHarmonicsProvider.NormalizedSphericalHarmonics,
            inst=_EgmNormalizedHarmonics(date, self._coefficients),
        )

    def getNormalizedC20(self, _date) -> float:
        return self._coefficients.get((2, 0), (0.0, 0.0))[0]


_SPICE_INITIALIZED = False


def _init_spice_kernels() -> None:
    global _SPICE_INITIALIZED
    if _SPICE_INITIALIZED:
        return
    if not KERNEL_DIR.is_dir():
        raise FileNotFoundError(
            f"SPICE kernel directory not found: {KERNEL_DIR}. "
            "Set LEIBNIZ_KERNELS or LEIBNIZ_REPO_ROOT."
        )
    import spiceypy as spice

    for pattern in ("*.tls", "*.tpc", "de440s.bsp", "*.bpc"):
        for kernel in sorted(KERNEL_DIR.glob(pattern)):
            spice.furnsh(str(kernel))
    _SPICE_INITIALIZED = True


def _duration_from_j2000(date) -> float:
    from org.orekit.time import AbsoluteDate

    return float(date.durationFrom(AbsoluteDate.J2000_EPOCH))


class _SpiceBodyFixedTransformProvider:
    def __init__(self, epoch_et: float, from_frame: str, to_frame: str) -> None:
        self._epoch_et = epoch_et
        self._from_frame = from_frame
        self._to_frame = to_frame

    def _rotation(self, date):
        import spiceypy as spice
        from org.hipparchus.geometry.euclidean.threed import Rotation

        et = self._epoch_et + _duration_from_j2000(date)
        matrix = spice.pxform(self._from_frame, self._to_frame, et).tolist()
        return Rotation(matrix, 1.0e-12)

    def getTransform(self, date):
        from org.orekit.frames import Transform

        return Transform(date, self._rotation(date))

    def getStaticTransform(self, date):
        from org.orekit.frames import StaticTransform

        return StaticTransform.of(date, self._rotation(date))

    def getKinematicTransform(self, date):
        from org.hipparchus.geometry.euclidean.threed import Vector3D
        from org.orekit.frames import KinematicTransform

        return KinematicTransform.of(date, self._rotation(date), Vector3D.ZERO)


class _SpicePositionProvider:
    def __init__(self, target: str, observer: str, epoch_et: float = 0.0) -> None:
        self._target = target
        self._observer = observer
        self._epoch_et = epoch_et

    def _state(self, date):
        import spiceypy as spice

        et = self._epoch_et + _duration_from_j2000(date)
        # This provider feeds positions (third-body, SRP sun) into Orekit
        # force models whose frame is EME2000 (equatorial), so the SPICE
        # query must be J2000 — the old "ECLIPJ2000" tilted third-body and
        # sun directions by the 23.44 deg obliquity.
        state, _ = spice.spkezr(self._target, et, "J2000", "NONE", self._observer)
        return state

    def getPosition(self, date, _frame):
        from org.hipparchus.geometry.euclidean.threed import Vector3D

        state = self._state(date)
        return Vector3D(state[0] * 1000.0, state[1] * 1000.0, state[2] * 1000.0)

    def getPVCoordinates(self, date, _frame):
        from org.hipparchus.geometry.euclidean.threed import Vector3D
        from org.orekit.utils import TimeStampedPVCoordinates

        state = self._state(date)
        return TimeStampedPVCoordinates(
            date,
            Vector3D(state[0] * 1000.0, state[1] * 1000.0, state[2] * 1000.0),
            Vector3D(state[3] * 1000.0, state[4] * 1000.0, state[5] * 1000.0),
        )


def _spice_body_fixed_frame(parent_frame, epoch_et: float, body: str):
    import jpype
    from org.orekit.frames import Frame, TransformProvider

    provider = jpype.JProxy(
        TransformProvider,
        # The parent Orekit frame is EME2000 (equatorial), so the SPICE
        # transform must start from J2000, not ECLIPJ2000 — the old value
        # tilted the body-fixed frame 23.44 deg, matching (and masking) the
        # old wrong catalog pole on the leibniz side.
        inst=_SpiceBodyFixedTransformProvider(epoch_et, "J2000", f"IAU_{body.upper()}"),
    )
    return Frame(parent_frame, provider, f"SPICE_IAU_{body.upper()}", False)


def _spice_position_provider(target: str, observer: str, epoch_et: float = 0.0):
    import jpype
    from org.orekit.utils import ExtendedPositionProvider

    return jpype.JProxy(
        ExtendedPositionProvider,
        inst=_SpicePositionProvider(target.upper(), observer.upper(), epoch_et),
    )


def _make_zonal_numerical_propagator(case: ZonalNumericalCase):
    import jpype
    from org.hipparchus.ode.nonstiff import DormandPrince853Integrator
    from org.hipparchus.util import FastMath
    from org.orekit.forces.gravity import HolmesFeatherstoneAttractionModel
    from org.orekit.forces.gravity.potential import NormalizedSphericalHarmonicsProvider
    from org.orekit.frames import FramesFactory
    from org.orekit.orbits import KeplerianOrbit, OrbitType, PositionAngleType
    from org.orekit.propagation import SpacecraftState
    from org.orekit.propagation.numerical import NumericalPropagator
    from org.orekit.time import AbsoluteDate

    frame = FramesFactory.getEME2000()
    date = AbsoluteDate.J2000_EPOCH
    orbit = KeplerianOrbit(
        case.a_km * 1000.0,
        case.e,
        FastMath.toRadians(case.i_deg),
        FastMath.toRadians(case.aop_deg),
        FastMath.toRadians(case.raan_deg),
        FastMath.toRadians(case.ta_deg),
        PositionAngleType.TRUE,
        frame,
        date,
        EARTH_MU_M3_S2,
    )
    integrator = DormandPrince853Integrator(1.0e-3, 120.0, 1.0e-12, 1.0e-12)
    propagator = NumericalPropagator(integrator)
    propagator.setOrbitType(OrbitType.CARTESIAN)
    propagator.setInitialState(SpacecraftState(orbit, 500.0))
    provider = jpype.JProxy(
        NormalizedSphericalHarmonicsProvider,
        inst=_NormalizedProvider(case.degree),
    )
    propagator.addForceModel(HolmesFeatherstoneAttractionModel(frame, provider))
    return frame, date, propagator


class _OrekitExponentialAtmosphere:
    def __init__(
        self,
        frame,
        *,
        rho0_kg_m3: float,
        h0_km: float,
        scale_height_km: float,
        body_radius_km: float,
        rotation_rate_rad_s: float,
    ) -> None:
        self._frame = frame
        self._rho0 = rho0_kg_m3
        self._h0_km = h0_km
        self._scale_height_km = scale_height_km
        self._body_radius_m = body_radius_km * 1000.0
        self._rotation_rate_rad_s = rotation_rate_rad_s

    def getFrame(self):
        return self._frame

    def getDensity(self, _date, position, _frame) -> float:
        altitude_km = (position.getNorm() - self._body_radius_m) / 1000.0
        if self._scale_height_km <= 0.0 or altitude_km < 0.0:
            return 0.0
        return self._rho0 * math.exp(-(altitude_km - self._h0_km) / self._scale_height_km)

    def getVelocity(self, _date, position, _frame):
        from org.hipparchus.geometry.euclidean.threed import Vector3D

        omega = self._rotation_rate_rad_s
        return Vector3D(-omega * position.getY(), omega * position.getX(), 0.0)


def _make_drag_numerical_propagator(case: DragNumericalCase):
    import jpype
    from org.hipparchus.ode.nonstiff import DormandPrince853Integrator
    from org.hipparchus.util import FastMath
    from org.orekit.forces.drag import DragForce, IsotropicDrag
    from org.orekit.frames import FramesFactory
    from org.orekit.models.earth.atmosphere import Atmosphere
    from org.orekit.orbits import KeplerianOrbit, OrbitType, PositionAngleType
    from org.orekit.propagation import SpacecraftState
    from org.orekit.propagation.numerical import NumericalPropagator
    from org.orekit.time import AbsoluteDate

    frame = FramesFactory.getEME2000()
    date = AbsoluteDate.J2000_EPOCH
    orbit = KeplerianOrbit(
        case.a_km * 1000.0,
        case.e,
        FastMath.toRadians(case.i_deg),
        FastMath.toRadians(case.aop_deg),
        FastMath.toRadians(case.raan_deg),
        FastMath.toRadians(case.ta_deg),
        PositionAngleType.TRUE,
        frame,
        date,
        EARTH_MU_M3_S2,
    )
    integrator = DormandPrince853Integrator(1.0e-3, 30.0, 1.0e-12, 1.0e-12)
    propagator = NumericalPropagator(integrator)
    propagator.setOrbitType(OrbitType.CARTESIAN)
    propagator.setInitialState(SpacecraftState(orbit, case.mass_kg))
    atmosphere = jpype.JProxy(
        Atmosphere,
        inst=_OrekitExponentialAtmosphere(
            frame,
            rho0_kg_m3=1.225,
            h0_km=0.0,
            scale_height_km=8.5,
            body_radius_km=EARTH_RADIUS_KM,
            rotation_rate_rad_s=EARTH_ROTATION_RATE_RAD_S,
        ),
    )
    propagator.addForceModel(DragForce(atmosphere, IsotropicDrag(case.area_m2, case.cd)))
    return frame, date, propagator


def _make_spherical_harmonics_numerical_propagator(case: SphericalHarmonicsNumericalCase):
    import jpype
    from org.hipparchus.ode.nonstiff import DormandPrince853Integrator
    from org.hipparchus.util import FastMath
    from org.orekit.forces.gravity import HolmesFeatherstoneAttractionModel
    from org.orekit.forces.gravity.potential import NormalizedSphericalHarmonicsProvider
    from org.orekit.frames import FramesFactory
    from org.orekit.orbits import KeplerianOrbit, OrbitType, PositionAngleType
    from org.orekit.propagation import SpacecraftState
    from org.orekit.propagation.numerical import NumericalPropagator
    from org.orekit.time import AbsoluteDate

    _init_spice_kernels()
    frame = FramesFactory.getEME2000()
    date = AbsoluteDate.J2000_EPOCH
    orbit = KeplerianOrbit(
        case.a_km * 1000.0,
        case.e,
        FastMath.toRadians(case.i_deg),
        FastMath.toRadians(case.aop_deg),
        FastMath.toRadians(case.raan_deg),
        FastMath.toRadians(case.ta_deg),
        PositionAngleType.TRUE,
        frame,
        date,
        EARTH_MU_M3_S2,
    )
    integrator = DormandPrince853Integrator(1.0e-3, 60.0, 1.0e-12, 1.0e-12)
    propagator = NumericalPropagator(integrator)
    propagator.setOrbitType(OrbitType.CARTESIAN)
    propagator.setInitialState(SpacecraftState(orbit, 500.0))
    provider = jpype.JProxy(
        NormalizedSphericalHarmonicsProvider,
        inst=_EgmNormalizedProvider(case.degree, case.order),
    )
    body_frame = _spice_body_fixed_frame(frame, 0.0, "earth")
    propagator.addForceModel(HolmesFeatherstoneAttractionModel(body_frame, provider))
    return frame, date, propagator


def _make_third_body_numerical_propagator(case: ThirdBodyNumericalCase):
    from org.hipparchus.ode.nonstiff import DormandPrince853Integrator
    from org.hipparchus.util import FastMath
    from org.orekit.forces.gravity import ThirdBodyAttraction
    from org.orekit.frames import FramesFactory
    from org.orekit.orbits import KeplerianOrbit, OrbitType, PositionAngleType
    from org.orekit.propagation import SpacecraftState
    from org.orekit.propagation.numerical import NumericalPropagator
    from org.orekit.time import AbsoluteDate

    _init_spice_kernels()
    frame = FramesFactory.getEME2000()
    date = AbsoluteDate.J2000_EPOCH
    orbit = KeplerianOrbit(
        case.a_km * 1000.0,
        case.e,
        FastMath.toRadians(case.i_deg),
        FastMath.toRadians(case.aop_deg),
        FastMath.toRadians(case.raan_deg),
        FastMath.toRadians(case.ta_deg),
        PositionAngleType.TRUE,
        frame,
        date,
        EARTH_MU_M3_S2,
    )
    integrator = DormandPrince853Integrator(1.0e-3, 120.0, 1.0e-12, 1.0e-12)
    propagator = NumericalPropagator(integrator)
    propagator.setOrbitType(OrbitType.CARTESIAN)
    propagator.setInitialState(SpacecraftState(orbit, 500.0))
    provider = _spice_position_provider(case.third_body, "earth")
    propagator.addForceModel(
        ThirdBodyAttraction(provider, case.third_body, case.third_body_mu_km3_s2 * 1.0e9)
    )
    return frame, date, propagator


def _make_srp_numerical_propagator(case: SrpNumericalCase):
    from org.hipparchus.geometry.euclidean.threed import Vector3D
    from org.hipparchus.ode.nonstiff import DormandPrince853Integrator
    from org.orekit.bodies import OneAxisEllipsoid
    from org.orekit.forces.radiation import (
        IsotropicRadiationSingleCoefficient,
        SolarRadiationPressure,
    )
    from org.orekit.frames import FramesFactory
    from org.orekit.orbits import CartesianOrbit, OrbitType
    from org.orekit.propagation import SpacecraftState
    from org.orekit.propagation.numerical import NumericalPropagator
    from org.orekit.time import AbsoluteDate
    from org.orekit.utils import PVCoordinates

    _init_spice_kernels()
    frame = FramesFactory.getEME2000()
    date = AbsoluteDate.J2000_EPOCH
    state = case.initial_state_km
    orbit = CartesianOrbit(
        PVCoordinates(
            Vector3D(state[0] * 1000.0, state[1] * 1000.0, state[2] * 1000.0),
            Vector3D(state[3] * 1000.0, state[4] * 1000.0, state[5] * 1000.0),
        ),
        frame,
        date,
        EARTH_MU_M3_S2,
    )
    integrator = DormandPrince853Integrator(1.0e-3, 120.0, 1.0e-12, 1.0e-12)
    propagator = NumericalPropagator(integrator)
    propagator.setOrbitType(OrbitType.CARTESIAN)
    propagator.setInitialState(SpacecraftState(orbit, case.mass_kg))
    occulting_body = OneAxisEllipsoid(EARTH_RADIUS_KM * 1000.0, 0.0, frame)
    sun_provider = _spice_position_provider("sun", "earth")
    spacecraft = IsotropicRadiationSingleCoefficient(case.area_m2, case.cr)
    propagator.addForceModel(
        SolarRadiationPressure(
            AU_KM * 1000.0,
            SOLAR_PRESSURE_N_M2,
            sun_provider,
            occulting_body,
            spacecraft,
        )
    )
    return frame, date, propagator


def _state_row(propagator, frame, date, t: float) -> list[float]:
    state = propagator.propagate(date.shiftedBy(t))
    pv = state.getPVCoordinates(frame)
    p = pv.getPosition()
    v = pv.getVelocity()
    return [
        t,
        p.getX() / 1000.0,
        p.getY() / 1000.0,
        p.getZ() / 1000.0,
        v.getX() / 1000.0,
        v.getY() / 1000.0,
        v.getZ() / 1000.0,
    ]


def _propagate_case(case: KeplerCase) -> list[list[float]]:
    frame, date, propagator = _make_propagator(case)
    rows: list[list[float]] = []
    for t in _linspace(0.0, case.period_s, case.samples):
        rows.append(_state_row(propagator, frame, date, t))
    return rows


def _normalize_angle_rad(angle: float) -> float:
    return angle % (2.0 * math.pi)


def _mean_anomaly_from_true_anomaly(ta_rad: float, e: float) -> float:
    if e == 0.0:
        return _normalize_angle_rad(ta_rad)
    eccentric_anomaly = math.atan2(
        math.sqrt(1.0 - e * e) * math.sin(ta_rad),
        e + math.cos(ta_rad),
    )
    eccentric_anomaly = _normalize_angle_rad(eccentric_anomaly)
    return _normalize_angle_rad(eccentric_anomaly - e * math.sin(eccentric_anomaly))


def _time_since_periapsis(case: EventCase, ta_deg: float) -> float:
    mean_motion = math.sqrt(EARTH_MU_KM3_S2 / case.a_km**3)
    mean_anomaly = _mean_anomaly_from_true_anomaly(math.radians(ta_deg), case.e)
    return mean_anomaly / mean_motion


def _event_time(case: EventCase) -> float:
    initial_time = _time_since_periapsis(case, case.ta_deg)
    target_time = _time_since_periapsis(case, case.target_ta_deg)
    delta = (target_time - initial_time) % case.period_s
    if delta <= 1.0e-9:
        delta += case.period_s
    return delta


def _propagate_event_case(case: EventCase) -> dict:
    frame, date, propagator = _make_propagator(case)
    initial = _state_row(propagator, frame, date, 0.0)
    event_time = _event_time(case)
    event = _state_row(propagator, frame, date, event_time)
    return {
        "id": case.case_id,
        "source": "orekit_validation",
        "time_s": event[0],
        "state": event[1:7],
        "edge": case.expected_edge,
        "event_value": case.event_value,
        "initial_state": initial[1:7],
    }


def _propagate_zonal_case(case: ZonalNumericalCase) -> list[list[float]]:
    frame, date, propagator = _make_zonal_numerical_propagator(case)
    fixed_to_inertial = _mat_transpose(
        _pole_inertial_to_fixed_matrix(EARTH_POLE_RA_DEG, EARTH_POLE_DEC_DEG)
    )
    rows: list[list[float]] = []
    for t in _linspace(0.0, case.duration_s, case.samples):
        rows.append(_rotate_state(fixed_to_inertial, _state_row(propagator, frame, date, t)))
    return rows


def _propagate_drag_case(case: DragNumericalCase) -> list[list[float]]:
    frame, date, propagator = _make_drag_numerical_propagator(case)
    fixed_to_inertial = _mat_transpose(
        _pole_inertial_to_fixed_matrix(EARTH_POLE_RA_DEG, EARTH_POLE_DEC_DEG)
    )
    rows: list[list[float]] = []
    for t in _linspace(0.0, case.duration_s, case.samples):
        rows.append(_rotate_state(fixed_to_inertial, _state_row(propagator, frame, date, t)))
    return rows


def _propagate_spherical_harmonics_case(case: SphericalHarmonicsNumericalCase) -> list[list[float]]:
    frame, date, propagator = _make_spherical_harmonics_numerical_propagator(case)
    return [_state_row(propagator, frame, date, t) for t in _linspace(0.0, case.duration_s, case.samples)]


def _propagate_third_body_case(case: ThirdBodyNumericalCase) -> list[list[float]]:
    frame, date, propagator = _make_third_body_numerical_propagator(case)
    return [_state_row(propagator, frame, date, t) for t in _linspace(0.0, case.duration_s, case.samples)]


def _propagate_srp_case(case: SrpNumericalCase) -> list[list[float]]:
    frame, date, propagator = _make_srp_numerical_propagator(case)
    return [_state_row(propagator, frame, date, t) for t in _linspace(0.0, case.duration_s, case.samples)]


def _write_csv(
    path: Path,
    case: (
        KeplerCase
        | ZonalNumericalCase
        | DragNumericalCase
        | SphericalHarmonicsNumericalCase
        | ThirdBodyNumericalCase
        | SrpNumericalCase
    ),
    rows: list[list[float]],
) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as f:
        f.write(f"# {case.case_id}\n")
        f.write("# time_s,x_km,y_km,z_km,vx_km_s,vy_km_s,vz_km_s\n")
        writer = csv.writer(f, lineterminator="\n")
        for row in rows:
            writer.writerow([f"{value:.16e}" for value in row])


def _write_event_json(path: Path, baseline: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    serializable = {key: value for key, value in baseline.items() if key != "initial_state"}
    path.write_text(json.dumps(serializable, indent=2) + "\n", encoding="utf-8")


def _manifest_case(case: KeplerCase, rows: list[list[float]]) -> dict:
    first = rows[0]
    return {
        "id": case.case_id,
        "class": "external",
        "source": "orekit_validation",
        "description": case.description,
        "expected": f"orekit/{case.filename}",
        "units": {
            "time": "s",
            "position": "km",
            "velocity": "km/s",
            "frame": "EME2000/J2000",
        },
        "tolerances": {
            "time_abs_s": 1.0e-9,
            "position_rss_km": case.tolerance_position_rss_km,
            "velocity_rss_km_s": case.tolerance_velocity_rss_km_s,
        },
        "generator": {
            "kind": "leibniz_two_body",
            "central_body": "earth",
            "frame": "J2000",
            "spacecraft": {
                "name": case.case_id,
                "mass_kg": 500.0,
            },
            "integrator": {
                "method": "dop853",
                "rtol": 1.0e-12,
                "atol": 1.0e-12,
                "max_step": 120.0,
            },
            "initial_state": first[1:7],
            "time_grid": {
                "start_s": 0.0,
                "end_s": case.period_s,
                "count": case.samples,
            },
        },
    }


def _event_manifest_case(case: EventCase, baseline: dict) -> dict:
    return {
        "id": case.case_id,
        "class": "external",
        "source": "orekit_validation",
        "description": case.description,
        "expected": f"orekit_events/{case.filename}",
        "units": {
            "time": "s",
            "position": "km",
            "velocity": "km/s",
            "frame": "EME2000/J2000",
        },
        "tolerances": {
            "time_abs_s": case.tolerance_time_abs_s,
            "position_rss_km": case.tolerance_position_rss_km,
            "velocity_rss_km_s": case.tolerance_velocity_rss_km_s,
            "surface_abs_km": 1.0e-6,
        },
        "generator": {
            "kind": "leibniz_two_body_event",
            "central_body": "earth",
            "frame": "J2000",
            "spacecraft": {
                "name": case.case_id,
                "mass_kg": 500.0,
            },
            "integrator": {
                "method": "dop853",
                "rtol": 1.0e-12,
                "atol": 1.0e-12,
                "max_step": 60.0,
            },
            "initial_state": baseline["initial_state"],
            "time_span": {
                "start_s": 0.0,
                "end_s": case.period_s,
                "num_points": 800,
            },
            "event": {
                "event_type": case.event_type,
                "event_component": case.event_component,
                "event_value": case.event_value,
                "direction": case.direction,
                "terminal": True,
                "xtol": 1.0e-11,
                "gtol": 1.0e-11,
            },
        },
    }


def _zonal_manifest_case(case: ZonalNumericalCase, rows: list[list[float]]) -> dict:
    first = rows[0]
    return {
        "id": case.case_id,
        "class": "external",
        "source": "orekit_validation",
        "description": case.description,
        "expected": f"orekit/{case.filename}",
        "units": {
            "time": "s",
            "position": "km",
            "velocity": "km/s",
            "frame": "Leibniz J2000, generated from Orekit EME2000 pole-aligned axes",
        },
        "tolerances": {
            "time_abs_s": 1.0e-9,
            "position_rss_km": case.tolerance_position_rss_km,
            "velocity_rss_km_s": case.tolerance_velocity_rss_km_s,
        },
        "generator": {
            "kind": "leibniz_propagation",
            "central_body": "earth",
            "frame": "J2000",
            "spacecraft": {
                "name": case.case_id,
                "mass_kg": 500.0,
            },
            "integrator": {
                "method": "dop853",
                "rtol": 1.0e-12,
                "atol": 1.0e-12,
                "max_step": 120.0,
            },
            "initial_state": first[1:7],
            "time_grid": {
                "start_s": 0.0,
                "end_s": case.duration_s,
                "count": case.samples,
            },
            "dynamics": {
                "kind": "two_body",
            },
            "perturbations": [
                {
                    "kind": "gravity",
                    "body": "earth",
                    "degree": case.degree,
                    "model": "zonal",
                }
            ],
        },
    }


def _drag_manifest_case(case: DragNumericalCase, rows: list[list[float]]) -> dict:
    first = rows[0]
    return {
        "id": case.case_id,
        "class": "external",
        "source": "orekit_validation",
        "description": case.description,
        "expected": f"orekit/{case.filename}",
        "units": {
            "time": "s",
            "position": "km",
            "velocity": "km/s",
            "frame": "Leibniz J2000, generated from Orekit EME2000 pole-aligned axes",
        },
        "tolerances": {
            "time_abs_s": 1.0e-9,
            "position_rss_km": case.tolerance_position_rss_km,
            "velocity_rss_km_s": case.tolerance_velocity_rss_km_s,
        },
        "generator": {
            "kind": "leibniz_propagation",
            "central_body": "earth",
            "frame": "J2000",
            "state_layout": "translational_mass7",
            "spacecraft": {
                "name": case.case_id,
                "mass_kg": case.mass_kg,
                "area_m2": case.area_m2,
                "cd": case.cd,
            },
            "integrator": {
                "method": "dop853",
                "rtol": 1.0e-12,
                "atol": 1.0e-12,
                "max_step": 30.0,
            },
            "initial_state": [*first[1:7], case.mass_kg],
            "time_grid": {
                "start_s": 0.0,
                "end_s": case.duration_s,
                "count": case.samples,
            },
            "dynamics": {
                "kind": "two_body",
            },
            "perturbations": [
                {
                    "kind": "drag",
                    "body": "earth",
                    "atmosphere": "exponential",
                }
            ],
        },
    }


def _spherical_harmonics_manifest_case(
    case: SphericalHarmonicsNumericalCase,
    rows: list[list[float]],
) -> dict:
    first = rows[0]
    return {
        "id": case.case_id,
        "class": "external",
        "source": "orekit_validation",
        "description": case.description,
        "expected": f"orekit/{case.filename}",
        "units": {
            "time": "s",
            "position": "km",
            "velocity": "km/s",
            "frame": "Leibniz J2000/ECLIPJ2000 numeric axes with SPICE IAU_EARTH rotation",
        },
        "tolerances": {
            "time_abs_s": 1.0e-9,
            "position_rss_km": case.tolerance_position_rss_km,
            "velocity_rss_km_s": case.tolerance_velocity_rss_km_s,
        },
        "generator": {
            "kind": "leibniz_propagation",
            "central_body": "earth",
            "frame": "J2000",
            "spacecraft": {
                "name": case.case_id,
                "mass_kg": 500.0,
            },
            "integrator": {
                "method": "dop853",
                "rtol": 1.0e-12,
                "atol": 1.0e-12,
                "max_step": 60.0,
            },
            "initial_state": first[1:7],
            "time_grid": {
                "start_s": 0.0,
                "end_s": case.duration_s,
                "count": case.samples,
            },
            "dynamics": {
                "kind": "two_body",
            },
            "perturbations": [
                {
                    "kind": "gravity",
                    "body": "earth",
                    "degree": case.degree,
                    "order": case.order,
                    "model": "egm2008",
                }
            ],
        },
    }


def _third_body_manifest_case(case: ThirdBodyNumericalCase, rows: list[list[float]]) -> dict:
    first = rows[0]
    return {
        "id": case.case_id,
        "class": "external",
        "source": "orekit_validation",
        "description": case.description,
        "expected": f"orekit/{case.filename}",
        "units": {
            "time": "s",
            "position": "km",
            "velocity": "km/s",
            "frame": "Leibniz J2000/ECLIPJ2000 numeric axes",
        },
        "tolerances": {
            "time_abs_s": 1.0e-9,
            "position_rss_km": case.tolerance_position_rss_km,
            "velocity_rss_km_s": case.tolerance_velocity_rss_km_s,
        },
        "generator": {
            "kind": "leibniz_propagation",
            "central_body": "earth",
            "frame": "J2000",
            "bodies": [case.third_body],
            "spacecraft": {
                "name": case.case_id,
                "mass_kg": 500.0,
            },
            "integrator": {
                "method": "dop853",
                "rtol": 1.0e-12,
                "atol": 1.0e-12,
                "max_step": 120.0,
            },
            "initial_state": first[1:7],
            "time_grid": {
                "start_s": 0.0,
                "end_s": case.duration_s,
                "count": case.samples,
            },
            "dynamics": {
                "kind": "n_body",
            },
        },
    }


def _srp_manifest_case(case: SrpNumericalCase, rows: list[list[float]]) -> dict:
    first = rows[0]
    return {
        "id": case.case_id,
        "class": "external",
        "source": "orekit_validation",
        "description": case.description,
        "expected": f"orekit/{case.filename}",
        "units": {
            "time": "s",
            "position": "km",
            "velocity": "km/s",
            "frame": "Leibniz J2000/ECLIPJ2000 numeric axes",
        },
        "tolerances": {
            "time_abs_s": 1.0e-9,
            "position_rss_km": case.tolerance_position_rss_km,
            "velocity_rss_km_s": case.tolerance_velocity_rss_km_s,
        },
        "generator": {
            "kind": "leibniz_propagation",
            "central_body": "earth",
            "frame": "J2000",
            "state_layout": "translational_mass7",
            "spacecraft": {
                "name": case.case_id,
                "mass_kg": case.mass_kg,
                "area_m2": case.area_m2,
                "cr": case.cr,
            },
            "integrator": {
                "method": "dop853",
                "rtol": 1.0e-12,
                "atol": 1.0e-12,
                "max_step": 120.0,
            },
            "initial_state": [*first[1:7], case.mass_kg],
            "time_grid": {
                "start_s": 0.0,
                "end_s": case.duration_s,
                "count": case.samples,
            },
            "dynamics": {
                "kind": "two_body",
            },
            "perturbations": [
                {
                    "kind": "srp",
                    "body": "earth",
                    "eclipse": case.eclipse_model,
                }
            ],
        },
    }


def export(output_dir: Path) -> None:
    _init_orekit()
    orekit_dir = output_dir / "orekit"
    manifest_cases = []
    for case in CASES:
        rows = _propagate_case(case)
        _write_csv(orekit_dir / case.filename, case, rows)
        manifest_cases.append(_manifest_case(case, rows))
    for case in ZONAL_NUMERICAL_CASES:
        rows = _propagate_zonal_case(case)
        _write_csv(orekit_dir / case.filename, case, rows)
        manifest_cases.append(_zonal_manifest_case(case, rows))
    for case in DRAG_NUMERICAL_CASES:
        rows = _propagate_drag_case(case)
        _write_csv(orekit_dir / case.filename, case, rows)
        manifest_cases.append(_drag_manifest_case(case, rows))
    for case in SPHERICAL_HARMONICS_NUMERICAL_CASES:
        # External data: skip (loudly) instead of aborting the whole export
        # when the EGM2008 coefficient file is not provisioned, mirroring the
        # validation suite's "external" marker behavior.
        if not EGM2008_COEFF_PATH.exists():
            print(
                f"WARNING: skipping {case.case_id}: EGM2008 coefficients not found at "
                f"{EGM2008_COEFF_PATH} (set LEIBNIZ_EGM2008_COEFFS)."
            )
            continue
        rows = _propagate_spherical_harmonics_case(case)
        _write_csv(orekit_dir / case.filename, case, rows)
        manifest_cases.append(_spherical_harmonics_manifest_case(case, rows))
    for case in THIRD_BODY_NUMERICAL_CASES:
        rows = _propagate_third_body_case(case)
        _write_csv(orekit_dir / case.filename, case, rows)
        manifest_cases.append(_third_body_manifest_case(case, rows))
    for case in SRP_NUMERICAL_CASES:
        rows = _propagate_srp_case(case)
        _write_csv(orekit_dir / case.filename, case, rows)
        manifest_cases.append(_srp_manifest_case(case, rows))

    manifest = {
        "schema_version": 1,
        "cases": manifest_cases,
    }
    output_dir.mkdir(parents=True, exist_ok=True)
    (output_dir / "trajectory_cases.orekit.generated.json").write_text(
        json.dumps(manifest, indent=2) + "\n",
        encoding="utf-8",
    )

    event_dir = output_dir / "orekit_events"
    event_manifest_cases = []
    for case in EVENT_CASES:
        baseline = _propagate_event_case(case)
        _write_event_json(event_dir / case.filename, baseline)
        event_manifest_cases.append(_event_manifest_case(case, baseline))

    event_manifest = {
        "schema_version": 1,
        "cases": event_manifest_cases,
    }
    (output_dir / "event_cases.orekit.generated.json").write_text(
        json.dumps(event_manifest, indent=2) + "\n",
        encoding="utf-8",
    )


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--output-dir", type=Path, default=Path("exports"))
    args = parser.parse_args()
    export(args.output_dir)
    print(f"Exported Orekit validation baselines to {args.output_dir}")


if __name__ == "__main__":
    main()
