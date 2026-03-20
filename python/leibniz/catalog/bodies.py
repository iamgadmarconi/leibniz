from dataclasses import dataclass
from typing import Any, Optional
from .base import LeibnizObject


@dataclass
class LeibnizBody(LeibnizObject):
    spice_id: Optional[int | str] = None
    mu: Optional[float] = None
    radius_km: Optional[float] = None

    j2: float = 0.0
    j3: float = 0.0
    j4: float = 0.0
    pole_ra: float = 0.0   # deg, ECLIPJ2000
    pole_dec: float = 0.0  # deg, ECLIPJ2000
    rotation_rate: float = 0.0  # rad/s
    atmo_rho0: float = 0.0     # kg/m^3 at h0
    atmo_h0: float = 0.0       # km (reference altitude)
    atmo_scale_h: float = 0.0  # km
    semi_major_axis_km: float = 0.0  # orbital semi-major axis (km) around parent
    orbital_parent_key: Optional[str] = None  # BODY_CATALOG key of parent body
    min_flyby_altitude_km: float = 200.0  # safe minimum flyby altitude (km)

    @property
    def soi_km(self) -> float:
        """SOI radius (km) via Hill sphere: R = a * (mu_body / (3 * mu_parent))^(1/3)."""
        if (
            not self.orbital_parent_key
            or not self.mu
            or self.mu <= 0
            or not self.semi_major_axis_km
            or self.semi_major_axis_km <= 0
        ):
            return 0.0
        parent = BODY_CATALOG.get(self.orbital_parent_key)
        if not parent or not parent.mu or parent.mu <= 0:
            return 0.0
        return self.semi_major_axis_km * (
            self.mu / (3.0 * parent.mu)
        ) ** (1.0 / 3.0)

    def __str__(self) -> str:
        return f"{self.name} (Spice ID: {self.spice_id})"


# ---------------------------------------------------------------------------
# Raw data: key -> kwargs for LeibnizBody
# ---------------------------------------------------------------------------
_RAW_BODIES: dict[str, dict[str, Any]] = {
    "sun": {"name": "Sun", "spice_id": 10, "mu": 132712440041.94, "radius_km": 695700.0, "color": "#FDB813"},
    "mercury": {"name": "Mercury", "spice_id": 1, "mu": 22031.868551, "radius_km": 2439.7, "color": "#8C7E6C", "semi_major_axis_km": 57909050.0, "orbital_parent_key": "sun", "min_flyby_altitude_km": 200.0},
    "venus": {"name": "Venus", "spice_id": 2, "mu": 324858.592, "radius_km": 6051.8, "color": "#E8CDA0", "semi_major_axis_km": 108208000.0, "orbital_parent_key": "sun", "min_flyby_altitude_km": 300.0},
    "earth": {"name": "Earth", "spice_id": 399, "mu": 398600.435507, "radius_km": 6378.137, "color": "#2B65EC", "j2": 1.08262668e-3, "j3": -2.53265648e-6, "j4": -1.61962159e-6, "pole_ra": 0.0, "pole_dec": 66.56, "rotation_rate": 7.2921159e-5, "atmo_rho0": 1.225, "atmo_h0": 0.0, "atmo_scale_h": 8.5, "semi_major_axis_km": 149597870.7, "orbital_parent_key": "sun", "min_flyby_altitude_km": 200.0},
    "moon": {"name": "Moon", "spice_id": 301, "mu": 4902.800066, "radius_km": 1737.4, "color": "#C0C0C0", "j2": 2.0323e-4, "pole_ra": 270.0, "pole_dec": 66.54, "rotation_rate": 2.6617e-6, "semi_major_axis_km": 384400.0, "orbital_parent_key": "earth"},
    "mars": {"name": "Mars", "spice_id": 4, "mu": 42828.375816, "radius_km": 3396.19, "color": "#C1440E", "j2": 1.95545e-3, "j3": 3.145e-5, "pole_ra": 317.68, "pole_dec": 52.89, "rotation_rate": 7.0882e-5, "atmo_rho0": 0.020, "atmo_h0": 0.0, "atmo_scale_h": 11.1, "semi_major_axis_km": 227939200.0, "orbital_parent_key": "sun", "min_flyby_altitude_km": 200.0},
    "phobos": {"name": "Phobos", "spice_id": 401, "mu": 7.087546066894452e-4, "radius_km": 11.2, "color": "#B87333", "j2": 1.476e-5, "j3": 1.092e-6, "j4": 1.075e-6, "pole_ra": 256.22, "pole_dec": 64.47, "rotation_rate": 1.014e-5, "semi_major_axis_km": 9376.0, "orbital_parent_key": "mars", "min_flyby_altitude_km": 200.0},
    "deimos": {"name": "Deimos", "spice_id": 402, "mu": 9.615569648120313e-5, "radius_km": 6.3, "color": "#8B7355", "j2": 1.476e-5, "j3": 1.092e-6, "j4": 1.075e-6, "pole_ra": 256.22, "pole_dec": 64.47, "rotation_rate": 1.014e-5, "semi_major_axis_km": 23463.0, "orbital_parent_key": "mars", "min_flyby_altitude_km": 200.0},
    "jupiter": {"name": "Jupiter", "spice_id": 599, "mu": 126686531.9003704, "radius_km": 69911, "color": "#C88B3A", "semi_major_axis_km": 778479000.0, "orbital_parent_key": "sun", "min_flyby_altitude_km": 100000.0},
    "io": {"name": "Io", "spice_id": 501, "mu": 5959.915466180539, "radius_km": 1821.5, "color": "#F4D03F", "semi_major_axis_km": 421700.0, "orbital_parent_key": "jupiter", "min_flyby_altitude_km": 100000.0},
    "europa": {"name": "Europa", "spice_id": 502, "mu": 3202.712099607295, "radius_km": 1560.8, "color": "#F5F5DC", "j2": 1.476e-5, "j3": 1.092e-6, "j4": 1.075e-6, "pole_ra": 256.22, "pole_dec": 64.47, "semi_major_axis_km": 671100.0, "orbital_parent_key": "jupiter", "min_flyby_altitude_km": 100000.0},
    "ganymede": {"name": "Ganymede", "spice_id": 503, "mu": 9887.832752719638, "radius_km": 2631.2, "color": "#C0C0C0", "j2": 1.476e-5, "j3": 1.092e-6, "j4": 1.075e-6, "pole_ra": 256.22, "pole_dec": 64.47, "rotation_rate": 1.014e-5, "semi_major_axis_km": 1070400.0, "orbital_parent_key": "jupiter", "min_flyby_altitude_km": 100000.0},
    "callisto": {"name": "Callisto", "spice_id": 504, "mu": 7179.283402579837, "radius_km": 2410.3, "color": "#4A4A4A", "j2": 1.476e-5, "j3": 1.092e-6, "j4": 1.075e-6, "pole_ra": 256.22, "pole_dec": 64.47, "rotation_rate": 1.014e-5, "semi_major_axis_km": 1882700.0, "orbital_parent_key": "jupiter", "min_flyby_altitude_km": 100000.0},
    "amalthea": {"name": "Amalthea", "spice_id": 505, "mu": 0.1645634534798259, "radius_km": 87.3, "color": "#CD853F", "semi_major_axis_km": 181366.0, "orbital_parent_key": "jupiter", "min_flyby_altitude_km": 100000.0},
    "himalia": {"name": "Himalia", "spice_id": 506, "mu": 0.1515524299611265, "radius_km": 85, "color": "#8B7355", "semi_major_axis_km": 129000000.0, "orbital_parent_key": "jupiter", "min_flyby_altitude_km": 100000.0},
    "thebe": {"name": "Thebe", "spice_id": 514, "mu": 0.030148, "radius_km": 49.7, "color": "#A0522D", "semi_major_axis_km": 129000000.0, "orbital_parent_key": "jupiter", "min_flyby_altitude_km": 100000.0},
    "adrastea": {"name": "Adrastea", "spice_id": 515, "mu": 0.000139, "radius_km": 8.3, "color": "#8B4513", "semi_major_axis_km": 129000000.0, "orbital_parent_key": "jupiter", "min_flyby_altitude_km": 100000.0},
    "metis": {"name": "Metis", "spice_id": 516, "mu": 0.002501, "radius_km": 22.3, "color": "#D2691E", "semi_major_axis_km": 128000000.0, "orbital_parent_key": "jupiter", "min_flyby_altitude_km": 100000.0},
    "saturn": {"name": "Saturn", "spice_id": 699, "mu": 37931206.23436167, "radius_km": 58232, "color": "#F4D03F", "semi_major_axis_km": 1432090000.0, "orbital_parent_key": "sun", "min_flyby_altitude_km": 60000.0},
    "mimas": {"name": "Mimas", "spice_id": 601, "mu": 2.503488768152587, "radius_km": 198.2, "color": "#D3D3D3", "semi_major_axis_km": 185539.0, "orbital_parent_key": "saturn", "min_flyby_altitude_km": 100000.0},
    "enceladus": {"name": "Enceladus", "spice_id": 602, "mu": 7.210366688598896, "radius_km": 252.1, "color": "#FFFAF0", "semi_major_axis_km": 238042.0, "orbital_parent_key": "saturn", "min_flyby_altitude_km": 100000.0},
    "tethys": {"name": "Tethys", "spice_id": 603, "mu": 41.21352885489587, "radius_km": 531.0, "color": "#F5F5F5", "semi_major_axis_km": 294672.0, "orbital_parent_key": "saturn", "min_flyby_altitude_km": 100000.0},
    "dione": {"name": "Dione", "spice_id": 604, "mu": 73.11607172482067, "radius_km": 561.4, "color": "#E8E8E8", "semi_major_axis_km": 377415.0, "orbital_parent_key": "saturn", "min_flyby_altitude_km": 100000.0},
    "rhea": {"name": "Rhea", "spice_id": 605, "mu": 153.9417519146563, "radius_km": 763.5, "color": "#C0C0C0", "semi_major_axis_km": 527068.0, "orbital_parent_key": "saturn", "min_flyby_altitude_km": 100000.0},
    "titan": {"name": "Titan", "spice_id": 606, "mu": 8978.137095521046, "radius_km": 2574.8, "color": "#FFA500", "semi_major_axis_km": 1221870.0, "orbital_parent_key": "saturn", "min_flyby_altitude_km": 100000.0},
    "hyperion": {"name": "Hyperion", "spice_id": 607, "mu": 0.3704913747932265, "radius_km": 138.6, "color": "#8B7355", "semi_major_axis_km": 1353570000.0, "orbital_parent_key": "saturn", "min_flyby_altitude_km": 100000.0},
    "iapetus": {"name": "Iapetus", "spice_id": 608, "mu": 120.5151060137642, "radius_km": 734.5, "color": "#2F4F4F", "semi_major_axis_km": 3560820.0, "orbital_parent_key": "saturn", "min_flyby_altitude_km": 100000.0},
    "phoebe": {"name": "Phoebe", "spice_id": 609, "mu": 0.5547860052791678, "radius_km": 106.6, "color": "#4A4A4A", "semi_major_axis_km": 1221870000.0, "orbital_parent_key": "saturn", "min_flyby_altitude_km": 100000.0},
    "helene": {"name": "Helene", "spice_id": 612, "mu": 0.0004757419551776972, "radius_km": 18.5, "color": "#D3D3D3", "semi_major_axis_km": 1221870000.0, "orbital_parent_key": "saturn", "min_flyby_altitude_km": 100000.0},
    "uranus": {"name": "Uranus", "spice_id": 799, "mu": 5793951.256527211, "radius_km": 25362, "color": "#4FD0E6", "semi_major_axis_km": 2870972200.0, "orbital_parent_key": "sun", "min_flyby_altitude_km": 100000.0},
    "ariel": {"name": "Ariel", "spice_id": 701, "mu": 83.46344431770477, "radius_km": 578.9, "color": "#B0E0E6", "semi_major_axis_km": 190900.0, "orbital_parent_key": "uranus", "min_flyby_altitude_km": 100000.0},
    "umbriel": {"name": "Umbriel", "spice_id": 702, "mu": 85.09338094489388, "radius_km": 584.7, "color": "#4A4A4A", "semi_major_axis_km": 266000.0, "orbital_parent_key": "uranus", "min_flyby_altitude_km": 100000.0},
    "titania": {"name": "Titania", "spice_id": 703, "mu": 226.9437003741248, "radius_km": 788.9, "color": "#C0C0C0", "semi_major_axis_km": 436300.0, "orbital_parent_key": "uranus", "min_flyby_altitude_km": 100000.0},
    "oberon": {"name": "Oberon", "spice_id": 704, "mu": 205.3234302535623, "radius_km": 761.4, "color": "#808080", "semi_major_axis_km": 583500.0, "orbital_parent_key": "uranus", "min_flyby_altitude_km": 100000.0},
    "miranda": {"name": "Miranda", "spice_id": 705, "mu": 4.319516899232100, "radius_km": 235.8, "color": "#D3D3D3", "semi_major_axis_km": 129390.0, "orbital_parent_key": "uranus", "min_flyby_altitude_km": 100000.0},
    "puck": {"name": "Puck", "spice_id": 715, "mu": 0.001, "radius_km": 77, "color": "#A9A9A9", "orbital_parent_key": "uranus"},
    "neptune": {"name": "Neptune", "spice_id": 899, "mu": 6835103.145462294, "radius_km": 24622, "color": "#4169E1", "orbital_parent_key": "sun"},
    "triton": {"name": "Triton", "spice_id": 801, "mu": 1428.495462910464, "radius_km": 1352.6, "color": "#E0FFFF", "semi_major_axis_km": 354759.0, "orbital_parent_key": "neptune"},
    "nereid": {"name": "Nereid", "spice_id": 802, "mu": 0.001, "radius_km": 170, "color": "#B0C4DE", "orbital_parent_key": "neptune"},
    "naiad": {"name": "Naiad", "spice_id": 803, "mu": 0.008530281246540886, "radius_km": 29, "color": "#778899", "orbital_parent_key": "neptune"},
    "thalassa": {"name": "Thalassa", "spice_id": 804, "mu": 0.02358873197992170, "radius_km": 40, "color": "#708090", "orbital_parent_key": "neptune"},
    "despina": {"name": "Despina", "spice_id": 805, "mu": 0.1167318403814998, "radius_km": 74, "color": "#C0C0C0", "orbital_parent_key": "neptune"},
    "galatea": {"name": "Galatea", "spice_id": 806, "mu": 0.1898985039060690, "radius_km": 79, "color": "#A9A9A9", "orbital_parent_key": "neptune"},
    "larissa": {"name": "Larissa", "spice_id": 807, "mu": 0.2548437405693583, "radius_km": 96, "color": "#808080", "orbital_parent_key": "neptune"},
    "proteus": {"name": "Proteus", "spice_id": 808, "mu": 2.583422379120727, "radius_km": 209, "color": "#696969", "orbital_parent_key": "neptune"},
    "pluto": {"name": "Pluto", "spice_id": 999, "mu": 869.6138177608748, "radius_km": 1188.3, "color": "#DEB887", "orbital_parent_key": "sun"},
}


def _build_body_entry(_key: str, data: dict[str, Any]) -> LeibnizBody:
    return LeibnizBody(**data)


def _build_body_catalog() -> dict[str, LeibnizBody]:
    return {key: _build_body_entry(key, data) for key, data in _RAW_BODIES.items()}


BODY_CATALOG: dict[str, LeibnizBody] = _build_body_catalog()


def infer_central_body(departure_key: str, arrival_key: str) -> str:
    """Central body for a single conic Lambert arc (patched-conics style).

    - Planets orbiting the Sun use heliocentric ``sun``.
    - A planet and its natural satellite use the planet (e.g. Earth-Moon → ``earth``).
    - Co-orbiting satellites share the same parent (e.g. Io-Europa → ``jupiter``).
    - If either endpoint is the Sun, the arc is heliocentric about ``sun``.
    - Unknown catalog keys fall back to ``sun``.
    """
    dep = departure_key.strip().lower()
    arr = arrival_key.strip().lower()
    if dep == arr:
        return "sun"
    if dep == "sun" or arr == "sun":
        return "sun"

    d = BODY_CATALOG.get(dep)
    a = BODY_CATALOG.get(arr)
    if not d or not a:
        return "sun"

    if a.orbital_parent_key == dep:
        return dep
    if d.orbital_parent_key == arr:
        return arr

    p_d = d.orbital_parent_key
    p_a = a.orbital_parent_key
    if p_d and p_a and p_d == p_a and p_d != "sun":
        return p_d
    if p_d == "sun" and p_a == "sun":
        return "sun"
    return "sun"


def resolve_soi_km(body_name: str) -> float:
    """SOI radius (km) for a body by catalog key. Returns 0.0 for unknown bodies."""
    key = (body_name or "").strip().lower()
    entry = BODY_CATALOG.get(key)
    return entry.soi_km if entry else 0.0


def resolve_radius_km(body_name: str) -> float:
    """Mean radius (km) for a body by catalog key. Returns 0.0 for unknown bodies."""
    key = (body_name or "").strip().lower()
    entry = BODY_CATALOG.get(key)
    return entry.radius_km if entry and entry.radius_km else 0.0
