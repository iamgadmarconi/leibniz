"""Built-in comet group metadata for SPICE-backed ephemerides."""

from __future__ import annotations

from .catalog import BodyEntry

COMET_DEFAULT_COLOR = "#88DDFF"
COMET_DEFAULT_RADIUS_KM = 5.0

# Mapping: internal key -> NAIF SPICE ID
# NAIF comet IDs are not arithmetic; each comes from the specific SPK kernel.
COMET_NAIF_IDS: dict[str, int] = {
    "halley": 1000036,
    "encke": 1000025,
    "67p": 1000012,
    "tempel1": 1000093,
    "wild2": 1000107,
    "borrelly": 1000005,
}

COMET_DISPLAY_NAMES: dict[str, str] = {
    "halley": "1P/Halley",
    "encke": "2P/Encke",
    "67p": "67P/Churyumov-Gerasimenko",
    "tempel1": "9P/Tempel 1",
    "wild2": "81P/Wild 2",
    "borrelly": "19P/Borrelly",
}

# GM values (km^3/s^2) for comets with known measurements.
COMET_MU: dict[str, float] = {
    "67p": 6.65e-4,
    "halley": 0.0,
    "tempel1": 0.0,
}

# Known nucleus radii (km).
COMET_RADIUS_KM: dict[str, float] = {
    "halley": 5.5,
    "67p": 2.0,
    "tempel1": 3.0,
    "wild2": 2.7,
    "borrelly": 4.0,
    "encke": 2.4,
}


def comet_body_id(key: str) -> str:
    """Return the internal body id used for comet ephemerides."""
    return f"comet_{str(key).strip().lower()}"


def comet_spice_id(key: str) -> int:
    """Return the SPICE integer id for a comet."""
    return COMET_NAIF_IDS[str(key).strip().lower()]


def comet_display_name(key: str) -> str:
    """Return a display-friendly label for a comet."""
    return COMET_DISPLAY_NAMES.get(str(key).strip().lower(), f"Comet {key}")


def comet_body_entry(key: str) -> BodyEntry:
    """Build a `BodyEntry` for the comet catalog."""
    k = str(key).strip().lower()
    return BodyEntry(
        spice_id=COMET_NAIF_IDS[k],
        mu=float(COMET_MU.get(k, 0.0)),
        radius_km=float(COMET_RADIUS_KM.get(k, COMET_DEFAULT_RADIUS_KM)),
        color=COMET_DEFAULT_COLOR,
    )


COMET_BODY_CATALOG: dict[str, BodyEntry] = {
    comet_body_id(key): comet_body_entry(key)
    for key in COMET_NAIF_IDS
}

COMET_RENDER_BODIES = tuple(COMET_BODY_CATALOG.keys())
COMET_PHYSICS_BODIES = tuple(
    comet_body_id(key)
    for key, mu in COMET_MU.items()
    if mu > 0.0
)


def is_comet_body_name(body_name: str) -> bool:
    """Return whether a body name belongs to the built-in comet group."""
    return str(body_name).strip().lower() in COMET_BODY_CATALOG


__all__ = [
    "COMET_BODY_CATALOG",
    "COMET_DEFAULT_COLOR",
    "COMET_DEFAULT_RADIUS_KM",
    "COMET_DISPLAY_NAMES",
    "COMET_MU",
    "COMET_NAIF_IDS",
    "COMET_PHYSICS_BODIES",
    "COMET_RADIUS_KM",
    "COMET_RENDER_BODIES",
    "comet_body_entry",
    "comet_body_id",
    "comet_display_name",
    "comet_spice_id",
    "is_comet_body_name",
]
