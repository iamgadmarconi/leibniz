"""Body catalog metadata for SPICE-backed ephemerides."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class BodyEntry:
    """Metadata for a supported body in the built-in ephemeris catalog."""

    spice_id: int
    mu: float  # km^3/s^2
    radius_km: float
    color: str
    j2: float = 0.0
    j3: float = 0.0
    j4: float = 0.0
    pole_ra: float = 0.0   # deg, ECLIPJ2000
    pole_dec: float = 0.0  # deg, ECLIPJ2000
    rotation_rate: float = 0.0  # rad/s
    atmo_rho0: float = 0.0     # kg/m^3 at h0
    atmo_h0: float = 0.0       # km (reference altitude)
    atmo_scale_h: float = 0.0  # km
    semi_major_axis_km: float = 0.0  # heliocentric semi-major axis (km)
    soi_km: float = 0.0  # sphere of influence radius (km)
    min_flyby_altitude_km: float = 200.0  # safe minimum flyby altitude (km)


BODY_CATALOG: dict[str, BodyEntry] = {
    # --- Sun ---
    "sun": BodyEntry(spice_id=10, mu=132712440041.94, radius_km=695700.0, color="#FDB813"),
    # --- Inner planets ---
    "mercury": BodyEntry(spice_id=1, mu=22031.868551, radius_km=2439.7, color="#8C7E6C",
                         semi_major_axis_km=57909050.0, soi_km=112000.0, min_flyby_altitude_km=200.0),
    "venus": BodyEntry(spice_id=2, mu=324858.592, radius_km=6051.8, color="#E8CDA0",
                       semi_major_axis_km=108208000.0, soi_km=616000.0, min_flyby_altitude_km=300.0),
    "earth": BodyEntry(
        spice_id=399,
        mu=398600.435507,
        radius_km=6378.137,
        color="#2B65EC",
        j2=1.08262668e-3,
        j3=-2.53265648e-6,
        j4=-1.61962159e-6,
        pole_ra=0.0,
        pole_dec=66.56,
        rotation_rate=7.2921159e-5,
        atmo_rho0=1.225,
        atmo_h0=0.0,
        atmo_scale_h=8.5,
        semi_major_axis_km=149597870.7,
        soi_km=925000.0,
        min_flyby_altitude_km=200.0,
    ),
    "moon": BodyEntry(
        spice_id=301,
        mu=4902.800066,
        radius_km=1737.4,
        color="#C0C0C0",
        j2=2.0323e-4,
        pole_ra=270.0,
        pole_dec=66.54,
        rotation_rate=2.6617e-6,
    ),
    "mars": BodyEntry(
        spice_id=4,
        mu=42828.375816,
        radius_km=3396.19,
        color="#C1440E",
        j2=1.95545e-3,
        j3=3.145e-5,
        pole_ra=317.68,
        pole_dec=52.89,
        rotation_rate=7.0882e-5,
        atmo_rho0=0.020,
        atmo_h0=0.0,
        atmo_scale_h=11.1,
        semi_major_axis_km=227939200.0,
        soi_km=577000.0,
        min_flyby_altitude_km=200.0,
    ),
    # --- Mars moons ---
    "phobos": BodyEntry(spice_id=401, mu=7.087546066894452e-4, radius_km=11.2, color="#B87333"),
    "deimos": BodyEntry(spice_id=402, mu=9.615569648120313e-5, radius_km=6.3, color="#8B7355"),
    # --- Jupiter ---
    "jupiter": BodyEntry(spice_id=599, mu=126686531.9003704, radius_km=69911, color="#C88B3A",
                         semi_major_axis_km=778479000.0, soi_km=48200000.0, min_flyby_altitude_km=100000.0),
    "io": BodyEntry(spice_id=501, mu=5959.915466180539, radius_km=1821.5, color="#F4D03F"),
    "europa": BodyEntry(spice_id=502, mu=3202.712099607295, radius_km=1560.8, color="#F5F5DC"),
    "ganymede": BodyEntry(spice_id=503, mu=9887.832752719638, radius_km=2631.2, color="#C0C0C0"),
    "callisto": BodyEntry(spice_id=504, mu=7179.283402579837, radius_km=2410.3, color="#4A4A4A"),
    "amalthea": BodyEntry(spice_id=505, mu=0.1645634534798259, radius_km=87.3, color="#CD853F"),
    "himalia": BodyEntry(spice_id=506, mu=0.1515524299611265, radius_km=85, color="#8B7355"),
    "thebe": BodyEntry(spice_id=514, mu=0.030148, radius_km=49.7, color="#A0522D"),
    "adrastea": BodyEntry(spice_id=515, mu=0.000139, radius_km=8.3, color="#8B4513"),
    "metis": BodyEntry(spice_id=516, mu=0.002501, radius_km=22.3, color="#D2691E"),
    # --- Saturn ---
    "saturn": BodyEntry(spice_id=699, mu=37931206.23436167, radius_km=58232, color="#F4D03F",
                        semi_major_axis_km=1432090000.0, soi_km=54800000.0, min_flyby_altitude_km=60000.0),
    "mimas": BodyEntry(spice_id=601, mu=2.503488768152587, radius_km=198.2, color="#D3D3D3"),
    "enceladus": BodyEntry(spice_id=602, mu=7.210366688598896, radius_km=252.1, color="#FFFAF0"),
    "tethys": BodyEntry(spice_id=603, mu=41.21352885489587, radius_km=531.0, color="#F5F5F5"),
    "dione": BodyEntry(spice_id=604, mu=73.11607172482067, radius_km=561.4, color="#E8E8E8"),
    "rhea": BodyEntry(spice_id=605, mu=153.9417519146563, radius_km=763.5, color="#C0C0C0"),
    "titan": BodyEntry(spice_id=606, mu=8978.137095521046, radius_km=2574.8, color="#FFA500"),
    "hyperion": BodyEntry(spice_id=607, mu=0.3704913747932265, radius_km=138.6, color="#8B7355"),
    "iapetus": BodyEntry(spice_id=608, mu=120.5151060137642, radius_km=734.5, color="#2F4F4F"),
    "phoebe": BodyEntry(spice_id=609, mu=0.5547860052791678, radius_km=106.6, color="#4A4A4A"),
    "helene": BodyEntry(spice_id=612, mu=0.0004757419551776972, radius_km=18.5, color="#D3D3D3"),
    # --- Uranus ---
    "uranus": BodyEntry(spice_id=799, mu=5793951.256527211, radius_km=25362, color="#4FD0E6"),
    "ariel": BodyEntry(spice_id=701, mu=83.46344431770477, radius_km=578.9, color="#B0E0E6"),
    "umbriel": BodyEntry(spice_id=702, mu=85.09338094489388, radius_km=584.7, color="#4A4A4A"),
    "titania": BodyEntry(spice_id=703, mu=226.9437003741248, radius_km=788.9, color="#C0C0C0"),
    "oberon": BodyEntry(spice_id=704, mu=205.3234302535623, radius_km=761.4, color="#808080"),
    "miranda": BodyEntry(spice_id=705, mu=4.319516899232100, radius_km=235.8, color="#D3D3D3"),
    "puck": BodyEntry(spice_id=715, mu=0.001, radius_km=77, color="#A9A9A9"),
    # --- Neptune ---
    "neptune": BodyEntry(spice_id=899, mu=6835103.145462294, radius_km=24622, color="#4169E1"),
    "triton": BodyEntry(spice_id=801, mu=1428.495462910464, radius_km=1352.6, color="#E0FFFF"),
    "nereid": BodyEntry(spice_id=802, mu=0.001, radius_km=170, color="#B0C4DE"),
    "naiad": BodyEntry(spice_id=803, mu=0.008530281246540886, radius_km=29, color="#778899"),
    "thalassa": BodyEntry(spice_id=804, mu=0.02358873197992170, radius_km=40, color="#708090"),
    "despina": BodyEntry(spice_id=805, mu=0.1167318403814998, radius_km=74, color="#C0C0C0"),
    "galatea": BodyEntry(spice_id=806, mu=0.1898985039060690, radius_km=79, color="#A9A9A9"),
    "larissa": BodyEntry(spice_id=807, mu=0.2548437405693583, radius_km=96, color="#808080"),
    "proteus": BodyEntry(spice_id=808, mu=2.583422379120727, radius_km=209, color="#696969"),
    # --- Pluto ---
    "pluto": BodyEntry(spice_id=999, mu=869.6138177608748, radius_km=1188.3, color="#DEB887"),
}


_CR3BP_SYSTEMS: dict[str, tuple[str, str]] = {
    "earth_moon": ("earth", "moon"),
    "sun_earth": ("sun", "earth"),
    "sun_mars": ("sun", "mars"),
    "sun_venus": ("sun", "venus"),
    "sun_mercury": ("sun", "mercury"),
    "sun_jupiter": ("sun", "jupiter"),
    "sun_saturn": ("sun", "saturn"),
    "jupiter_io": ("jupiter", "io"),
    "jupiter_europa": ("jupiter", "europa"),
    "jupiter_ganymede": ("jupiter", "ganymede"),
    "jupiter_callisto": ("jupiter", "callisto"),
    "saturn_titan": ("saturn", "titan"),
    "saturn_enceladus": ("saturn", "enceladus"),
    "sun_pluto": ("sun", "pluto"),
}

_CR3BP_DISTANCE_SCALE_KM: dict[str, float] = {
    "earth_moon": 384400.0,
    "sun_earth": 149597870.7,
    "sun_mars": 227939200.0,
    "sun_venus": 108208000.0,
    "sun_mercury": 57909050.0,
    "sun_jupiter": 778479000.0,
    "sun_saturn": 1432090000.0,
    "jupiter_io": 421700.0,
    "jupiter_europa": 671100.0,
    "jupiter_ganymede": 1070400.0,
    "jupiter_callisto": 1882700.0,
    "saturn_titan": 1221870.0,
    "saturn_enceladus": 237948.0,
    "sun_pluto": 5906380000.0,
}


# Parent body and orbital semi-major axis (km) for Hill sphere computation.
# Planets orbit the Sun; moons orbit their parent planet.
_ORBITAL_PARENTS: dict[str, tuple[str, float]] = {
    # Planets: (parent, sma_km)
    "mercury": ("sun", 57_909_050),
    "venus": ("sun", 108_208_000),
    "earth": ("sun", 149_597_871),
    "mars": ("sun", 227_939_200),
    "jupiter": ("sun", 778_479_000),
    "saturn": ("sun", 1_432_090_000),
    "uranus": ("sun", 2_867_043_000),
    "neptune": ("sun", 4_514_953_000),
    "pluto": ("sun", 5_906_376_272),
    # Earth moons
    "moon": ("earth", 384_400),
    # Mars moons
    "phobos": ("mars", 9_376),
    "deimos": ("mars", 23_463),
    # Jupiter moons
    "io": ("jupiter", 421_700),
    "europa": ("jupiter", 671_100),
    "ganymede": ("jupiter", 1_070_400),
    "callisto": ("jupiter", 1_882_700),
    "amalthea": ("jupiter", 181_366),
    # Saturn moons
    "mimas": ("saturn", 185_539),
    "enceladus": ("saturn", 238_042),
    "tethys": ("saturn", 294_672),
    "dione": ("saturn", 377_415),
    "rhea": ("saturn", 527_068),
    "titan": ("saturn", 1_221_870),
    "iapetus": ("saturn", 3_560_820),
    # Uranus moons
    "miranda": ("uranus", 129_390),
    "ariel": ("uranus", 190_900),
    "umbriel": ("uranus", 266_000),
    "titania": ("uranus", 436_300),
    "oberon": ("uranus", 583_500),
    # Neptune moons
    "triton": ("neptune", 354_759),
}


def resolve_soi_km(body_name: str) -> float:
    """Compute SOI radius (km) via Hill sphere: R = a * (mu_body / (3 * mu_parent))^(1/3).

    Returns the catalog ``soi_km`` when available, otherwise falls back to the
    Hill sphere approximation using ``_ORBITAL_PARENTS``.  Returns ``0.0`` for
    unknown or unsupported bodies.
    """
    if not body_name:
        return 0.0
    key = body_name.strip().lower()
    entry = BODY_CATALOG.get(key)
    if entry and entry.soi_km > 0:
        return entry.soi_km
    if key in _ORBITAL_PARENTS and entry and entry.mu > 0:
        parent_name, sma = _ORBITAL_PARENTS[key]
        parent = BODY_CATALOG.get(parent_name)
        if parent and parent.mu > 0:
            return sma * (entry.mu / (3.0 * parent.mu)) ** (1.0 / 3.0)
    return 0.0


def dedupe_body_names(body_names: list[str]) -> list[str]:
    """Deduplicate and lowercase a list of body names, preserving order."""
    return list(dict.fromkeys(str(name).strip().lower() for name in body_names if str(name).strip()))


__all__ = [
    "BodyEntry",
    "BODY_CATALOG",
    "_CR3BP_SYSTEMS",
    "_CR3BP_DISTANCE_SCALE_KM",
    "_ORBITAL_PARENTS",
    "resolve_soi_km",
    "dedupe_body_names",
]
