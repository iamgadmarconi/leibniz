"""Comet catalog for SPICE-backed ephemerides."""

from .bodies import LeibnizBody

COMET_DEFAULT_COLOR = "#88DDFF"
COMET_DEFAULT_RADIUS_KM = 5.0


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

COMET_MU: dict[str, float] = {
    "67p": 6.65e-4,
    "halley": 0.0,
    "tempel1": 0.0,
}

COMET_RADIUS_KM: dict[str, float] = {
    "halley": 5.5,
    "67p": 2.0,
    "tempel1": 3.0,
    "wild2": 2.7,
    "borrelly": 4.0,
    "encke": 2.4,
}

# ---------------------------------------------------------------------------
# Raw data: key -> {name, spice_id, mu, radius_km} for catalog build
# ---------------------------------------------------------------------------
_RAW_COMETS: dict[str, dict] = {
    k: {
        "name": COMET_DISPLAY_NAMES.get(k, f"Comet {k}"),
        "spice_id": COMET_NAIF_IDS[k],
        "mu": COMET_MU.get(k, 0.0),
        "radius_km": COMET_RADIUS_KM.get(k, COMET_DEFAULT_RADIUS_KM),
    }
    for k in COMET_NAIF_IDS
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


def _build_comet_entry(key: str, data: dict) -> LeibnizBody:
    """Build a LeibnizBody for the comet catalog."""
    return LeibnizBody(
        name=data["name"],
        spice_id=data["spice_id"],
        mu=float(data["mu"]),
        radius_km=float(data["radius_km"]),
        color=COMET_DEFAULT_COLOR,
    )


def _build_comet_catalog() -> dict[str, LeibnizBody]:
    return {
        comet_body_id(k): _build_comet_entry(k, data)
        for k, data in _RAW_COMETS.items()
    }


COMET_CATALOG: dict[str, LeibnizBody] = _build_comet_catalog()

COMET_RENDER_BODIES = tuple(
    COMET_CATALOG.keys()
)

COMET_PHYSICS_BODIES = tuple(
    comet_body_id(k)
    for k, data in _RAW_COMETS.items()
    if data["mu"] > 0.0
)


def is_comet_body_name(body_name: str) -> bool:
    """Return whether a body name belongs to the built-in comet group."""
    return str(body_name).strip().lower() in COMET_CATALOG
