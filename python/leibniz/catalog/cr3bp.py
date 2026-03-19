from dataclasses import dataclass
from .bodies import BODY_CATALOG, LeibnizBody
from .systems import LeibnizSystem


# ---------------------------------------------------------------------------
# Raw data: key -> (primary_key, secondary_key, distance_scale_km)
# ---------------------------------------------------------------------------
_RAW_CR3BP: dict[str, tuple[str, str, float]] = {
    "earth_moon": ("earth", "moon", 384400.0),
    "sun_earth": ("sun", "earth", 149597870.7),
    "sun_mars": ("sun", "mars", 227939200.0),
    "sun_venus": ("sun", "venus", 108208000.0),
    "sun_mercury": ("sun", "mercury", 57909050.0),
    "sun_jupiter": ("sun", "jupiter", 778479000.0),
    "sun_saturn": ("sun", "saturn", 1432090000.0),
    "jupiter_io": ("jupiter", "io", 421700.0),
    "jupiter_europa": ("jupiter", "europa", 671100.0),
    "jupiter_ganymede": ("jupiter", "ganymede", 1070400.0),
    "jupiter_callisto": ("jupiter", "callisto", 1882700.0),
    "saturn_titan": ("saturn", "titan", 1221870.0),
    "saturn_enceladus": ("saturn", "enceladus", 237948.0),
    "sun_pluto": ("sun", "pluto", 5906380000.0),
}


@dataclass
class CR3BPSystem(LeibnizSystem):
    """A CR3BP system: primary (central) and secondary bodies, plus distance scale."""

    distance_scale_km: float = 0.0

    @property
    def primary_body(self) -> LeibnizBody:
        return self.central_body

    @property
    def secondary_body(self) -> LeibnizBody:
        return self.satellites[0] if self.satellites else self.central_body

    def __str__(self) -> str:
        return f"{self.name} ({self.primary_body.name}-{self.secondary_body.name})"


def _build_cr3bp_entry(key: str, primary_key: str, secondary_key: str, distance_scale_km: float) -> CR3BPSystem:
    """Build a CR3BPSystem from raw data."""
    p = BODY_CATALOG[primary_key]
    s = BODY_CATALOG[secondary_key]
    return CR3BPSystem(
        name=f"{p.name}-{s.name}",
        central_body=p,
        satellites=[s],
        distance_scale_km=distance_scale_km,
    )


def _build_cr3bp_catalog() -> dict[str, CR3BPSystem]:
    return {
        key: _build_cr3bp_entry(key, p, s, d)
        for key, (p, s, d) in _RAW_CR3BP.items()
    }


CR3BP_SYSTEMS: dict[str, CR3BPSystem] = _build_cr3bp_catalog()


def get_cr3bp_system(key: str) -> CR3BPSystem:
    """Look up a CR3BP system by key (e.g. 'earth_moon', 'sun_jupiter')."""
    k = str(key).strip().lower()
    if k not in CR3BP_SYSTEMS:
        raise KeyError(f"Unknown CR3BP system: {key}")
    return CR3BP_SYSTEMS[k]


def dedupe_body_names(body_names: list[str]) -> list[str]:
    """Deduplicate and lowercase a list of body names, preserving order."""
    return list(dict.fromkeys(str(n).strip().lower() for n in body_names if str(n).strip()))
