"""Built-in asteroid group metadata for the 300-body SPK kernel."""

from __future__ import annotations

from .catalog import BodyEntry

ASTEROID_DEFAULT_COLOR = "#8A8A8A"
ASTEROID_DEFAULT_RADIUS_KM = 50.0

ASTEROID_NUMBERS = (
    1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24,
    25, 26, 27, 28, 29, 30, 31, 32, 34, 35, 36, 37, 38, 39, 40, 41, 42, 43, 44, 45, 46, 47,
    48, 49, 50, 51, 52, 53, 54, 56, 57, 58, 59, 62, 63, 65, 68, 69, 70, 71, 72, 74, 75, 76,
    77, 78, 80, 81, 83, 84, 85, 86, 87, 88, 89, 90, 91, 92, 93, 94, 95, 96, 97, 98, 99, 102,
    103, 104, 105, 106, 107, 109, 110, 111, 112, 114, 115, 117, 120, 121, 124, 127, 128, 129,
    130, 134, 135, 137, 139, 140, 141, 143, 144, 145, 146, 147, 148, 150, 154, 156, 159, 160,
    162, 163, 164, 165, 168, 171, 173, 175, 176, 181, 185, 187, 191, 192, 194, 195, 196, 200,
    201, 203, 205, 206, 209, 210, 211, 212, 213, 216, 221, 224, 225, 230, 233, 236, 238, 240,
    241, 247, 250, 259, 266, 268, 275, 276, 283, 287, 303, 304, 308, 313, 322, 324, 326, 328,
    329, 334, 335, 336, 337, 338, 344, 345, 346, 347, 349, 350, 354, 356, 357, 358, 360, 362,
    363, 365, 366, 369, 372, 373, 375, 377, 381, 385, 386, 387, 388, 389, 393, 404, 405, 407,
    409, 410, 412, 416, 419, 420, 423, 424, 426, 431, 433, 442, 444, 449, 451, 454, 455, 466,
    469, 471, 476, 481, 488, 489, 490, 491, 498, 505, 506, 508, 511, 514, 521, 532, 535, 536,
    545, 554, 566, 568, 595, 596, 602, 618, 626, 635, 654, 663, 674, 683, 690, 691, 694, 702,
    704, 705, 709, 712, 713, 739, 740, 747, 751, 762, 769, 772, 773, 776, 780, 788, 790, 791,
    804, 814, 849, 895, 909, 914, 980, 1015, 1021, 1036, 1093, 1467,
)

ASTEROID_DISPLAY_NAMES = {
    1: "Ceres",
    2: "Pallas",
    4: "Vesta",
    16: "Psyche",
    21: "Lutetia",
    52: "52 Europa",
    216: "Kleopatra",
    433: "Eros",
    511: "Davida",
}

ASTEROID_MU = {
    1: 62.628888644409926,
    2: 13.66587814596742,
    3: 1.920570700202588,
    4: 17.28823287917151,
    7: 1.13987232321841,
    10: 5.625147645385228,
    15: 2.023020987109828,
    16: 1.5896582441709421,
    31: 1.079371457703356,
    52: 2.683035924282179,
    65: 0.9381057563915132,
    87: 2.168232073699691,
    88: 1.18980770881219,
    107: 1.4437384031866,
    433: 0.0004463,
    511: 3.894483148170564,
    704: 2.830409639329984,
}

ASTEROID_RADIUS_KM = {
    1: 473.5333333333333,
    4: 266.0,
    16: 116.66666666666667,
    21: 53.0,
    52: 159.66666666666666,
    433: 9.333333333333334,
    511: 151.33333333333334,
}


def asteroid_body_id(number: int) -> str:
    """Return the internal body id used for asteroid ephemerides."""
    return f"ast_{int(number)}"


def asteroid_spice_id(number: int) -> int:
    """Return the SPICE integer id for a numbered asteroid."""
    return 2_000_000 + int(number)


def asteroid_display_name(number: int) -> str:
    """Return a display-friendly label for an asteroid."""
    return ASTEROID_DISPLAY_NAMES.get(int(number), f"Asteroid {int(number)}")


def asteroid_body_entry(number: int) -> BodyEntry:
    """Build a `BodyEntry` for the asteroid catalog."""
    key = int(number)
    return BodyEntry(
        spice_id=asteroid_spice_id(key),
        mu=float(ASTEROID_MU.get(key, 0.0)),
        radius_km=float(ASTEROID_RADIUS_KM.get(key, ASTEROID_DEFAULT_RADIUS_KM)),
        color=ASTEROID_DEFAULT_COLOR,
    )


ASTEROID_BODY_CATALOG: dict[str, BodyEntry] = {
    asteroid_body_id(number): asteroid_body_entry(number)
    for number in ASTEROID_NUMBERS
}

ASTEROID_RENDER_BODIES = tuple(ASTEROID_BODY_CATALOG.keys())
ASTEROID_PHYSICS_BODIES = tuple(
    asteroid_body_id(number)
    for number in ASTEROID_NUMBERS
    if ASTEROID_MU.get(number, 0.0) > 0.0
)


def is_asteroid_body_name(body_name: str) -> bool:
    """Return whether a body name belongs to the built-in asteroid group."""
    return str(body_name).strip().lower() in ASTEROID_BODY_CATALOG


__all__ = [
    "ASTEROID_BODY_CATALOG",
    "ASTEROID_DEFAULT_COLOR",
    "ASTEROID_DEFAULT_RADIUS_KM",
    "ASTEROID_DISPLAY_NAMES",
    "ASTEROID_MU",
    "ASTEROID_NUMBERS",
    "ASTEROID_PHYSICS_BODIES",
    "ASTEROID_RADIUS_KM",
    "ASTEROID_RENDER_BODIES",
    "asteroid_body_entry",
    "asteroid_body_id",
    "asteroid_display_name",
    "asteroid_spice_id",
    "is_asteroid_body_name",
]
