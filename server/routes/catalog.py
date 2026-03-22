"""Body and ground station catalog routes."""

from fastapi import APIRouter

from leibniz.catalog.bodies import BODY_CATALOG
from leibniz.catalog.asteroids import ASTEROID_CATALOG
from leibniz.catalog.comets import COMET_CATALOG
from leibniz.catalog.groundstations import GROUND_STATION_CATALOG

from ..errors import handle_error

router = APIRouter(prefix="/api", tags=["catalog"])


@router.get("/bodies")
@handle_error
def get_bodies():
    result = []
    for name, entry in BODY_CATALOG.items():
        result.append({
            "id": name, "name": entry.name, "spice_id": entry.spice_id,
            "mu": entry.mu, "radius_km": entry.radius_km, "color": entry.color,
            "orbital_parent_key": entry.orbital_parent_key,
            "atmo_rho0": entry.atmo_rho0,
            "atmo_h0": entry.atmo_h0,
            "atmo_scale_h": entry.atmo_scale_h,
        })
    for name, entry in ASTEROID_CATALOG.items():
        result.append({
            "id": name, "name": entry.name, "spice_id": entry.spice_id,
            "mu": entry.mu, "radius_km": entry.radius_km, "color": entry.color,
            "atmo_rho0": entry.atmo_rho0,
            "atmo_h0": entry.atmo_h0,
            "atmo_scale_h": entry.atmo_scale_h,
        })
    for name, entry in COMET_CATALOG.items():
        result.append({
            "id": name, "name": entry.name, "spice_id": entry.spice_id,
            "mu": entry.mu, "radius_km": entry.radius_km, "color": entry.color,
            "atmo_rho0": entry.atmo_rho0,
            "atmo_h0": entry.atmo_h0,
            "atmo_scale_h": entry.atmo_scale_h,
        })
    return result


@router.get("/ground-stations")
@handle_error
def get_ground_stations():
    return [
        {
            "id": gs_id, "name": gs.name, "code": gs.code,
            "spice_id": gs.spice_id, "station_complex": gs.station_complex,
            "network": gs.network, "lat_deg": gs.lat_deg, "lon_deg": gs.lon_deg,
            "alt_km": gs.alt_km, "min_elevation_deg": gs.min_elevation_deg,
        }
        for gs_id, gs in GROUND_STATION_CATALOG.items()
    ]
