from dataclasses import dataclass, field
from typing import List
from .bodies import BODY_CATALOG, LeibnizBody
from .base import LeibnizObject


@dataclass
class LeibnizSystem(LeibnizObject):
    central_body: LeibnizBody
    satellites: List[LeibnizBody | LeibnizSystem] = field(default_factory=list)

    @property
    def bodies(self) -> List[LeibnizBody | LeibnizSystem]:
        return [self.central_body] + self.satellites

    def __str__(self) -> str:
        return f"{self.name} (Central Body: {self.central_body})"


# ---------------------------------------------------------------------------
# Raw data: key -> (name, central_key, [satellite_keys])
# Satellite keys reference BODY_CATALOG or other systems (for sun's planets)
# ---------------------------------------------------------------------------
_RAW_SYSTEMS: dict[str, tuple[str, str, list[str]]] = {
    "mercury": ("Mercury System", "mercury", []),
    "venus": ("Venus System", "venus", []),
    "earth": ("Earth System", "earth", ["moon"]),
    "mars": ("Mars System", "mars", ["phobos", "deimos"]),
    "jupiter": ("Jupiter System", "jupiter", ["io", "europa", "ganymede", "callisto", "amalthea", "himalia", "thebe", "adrastea", "metis"]),
    "saturn": ("Saturn System", "saturn", ["mimas", "enceladus", "tethys", "dione", "rhea", "titan", "hyperion", "iapetus", "phoebe", "helene"]),
    "uranus": ("Uranus System", "uranus", ["ariel", "umbriel", "titania", "oberon", "miranda", "puck"]),
    "neptune": ("Neptune System", "neptune", ["triton", "nereid", "naiad", "thalassa", "despina", "galatea", "larissa", "proteus"]),
    "pluto": ("Pluto System", "pluto", []),
    "sun": ("Solar System", "sun", ["mercury", "venus", "earth", "mars", "jupiter", "saturn", "uranus", "neptune", "pluto"]),
}


def _build_system_entry(
    key: str,
    name: str,
    central_key: str,
    sat_keys: list[str],
    catalog: dict[str, LeibnizSystem],
) -> LeibnizSystem:
    central = BODY_CATALOG[central_key]
    satellites: List[LeibnizBody | LeibnizSystem] = []
    for sk in sat_keys:
        if sk in catalog:
            satellites.append(catalog[sk])
        else:
            satellites.append(BODY_CATALOG[sk])
    return LeibnizSystem(name=name, central_body=central, satellites=satellites)


def _build_system_catalog() -> dict[str, LeibnizSystem]:
    catalog: dict[str, LeibnizSystem] = {}
    for key, (name, central_key, sat_keys) in _RAW_SYSTEMS.items():
        if key == "sun":
            continue
        catalog[key] = _build_system_entry(key, name, central_key, sat_keys, catalog)
    catalog["sun"] = _build_system_entry("sun", *_RAW_SYSTEMS["sun"], catalog)
    return catalog


SYSTEM_CATALOG: dict[str, LeibnizSystem] = _build_system_catalog()
