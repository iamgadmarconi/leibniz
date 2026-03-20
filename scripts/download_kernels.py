#!/usr/bin/env python3
"""
Download SPICE kernels from NAIF into data/kernels.

Run from the repo root or any directory; kernels are written to data/kernels/
relative to the repository root. Requires: requests.

    python scripts/download_kernels.py              # core kernels only
    python scripts/download_kernels.py --all        # core + asteroid + comet kernels
    python scripts/download_kernels.py --comets     # core + comet kernels

Comet SPK files are generated via JPL Horizons API (1900-2100 coverage).
"""

from __future__ import annotations

import argparse
import base64
import json
import sys
import time
import urllib.request
from pathlib import Path

try:
    import requests
except ImportError:
    print("error: requests is required. Install with: pip install requests", file=sys.stderr)
    sys.exit(1)

MAX_RETRIES = 4
RETRY_BACKOFF = 5.0  # seconds; doubled each retry
REQUEST_TIMEOUT = 120
STREAM_CHUNK = 1 << 20  # 1 MiB

NAIF_BASE = "https://naif.jpl.nasa.gov/pub/naif/generic_kernels"
HORIZONS_API = "https://ssd.jpl.nasa.gov/api/horizons.api"
HORIZONS_API = "https://ssd.jpl.nasa.gov/api/horizons.api"

# (filename, path relative to NAIF generic_kernels)
CORE_KERNELS = [
    ("naif0012.tls", "lsk/naif0012.tls"),
    ("pck00011.tpc", "pck/pck00011.tpc"),
    ("gm_de440.tpc", "pck/gm_de440.tpc"),
    ("de440.bsp", "spk/planets/de440.bsp"),
    ("mar099.bsp", "spk/satellites/mar099.bsp"),
    ("jup365.bsp", "spk/satellites/jup365.bsp"),
    ("jup347.bsp", "spk/satellites/jup347.bsp"),
    ("sat441.bsp", "spk/satellites/sat441.bsp"),
    ("ura182.bsp", "spk/satellites/a_old_versions/ura182.bsp"),
    ("nep095.bsp", "spk/satellites/nep095.bsp"),
    ("nep097.bsp", "spk/satellites/nep097.bsp"),
    ("plu060.bsp", "spk/satellites/plu060.bsp"),
]
ASTEROID_KERNELS = [
    ("codes_300ast_20100725.tf", "spk/asteroids/codes_300ast_20100725.tf"),
    ("codes_300ast_20100725.bsp", "spk/asteroids/codes_300ast_20100725.bsp"),
]
STATION_KERNELS = [
    ("earth_latest_high_prec.bpc", "pck/earth_latest_high_prec.bpc"),
    ("earth_2025_250826_2125_predict.bpc", "pck/earth_2025_250826_2125_predict.bpc"),
    ("earthstns_itrf93_201023.bsp", "spk/stations/earthstns_itrf93_201023.bsp"),
]

# Comets generated via Horizons API: (filename, horizons_record, start, stop)
# Using Horizons record numbers for the most recent apparition of each comet.
COMET_HORIZONS = [
    ("halley_1p.bsp", "90000030", "1950-01-01", "2050-01-01"),     # 1P/Halley, NAIF 1000036
    ("encke_2p.bsp", "90000091", "1950-01-01", "2050-01-01"),      # 2P/Encke, NAIF 1000025
    ("c-g_67p.bsp", "90000702", "1950-01-01", "2050-01-01"),       # 67P/Churyumov-Gerasimenko, NAIF 1000012
    ("tempel1_9p.bsp", "90000192", "1950-01-01", "2050-01-01"),    # 9P/Tempel 1, NAIF 1000093
    ("wild2_81p.bsp", "90000861", "1950-01-01", "2050-01-01"),     # 81P/Wild 2, NAIF 1000107
    ("borrelly_19p.bsp", "90000305", "1950-01-01", "2050-01-01"),  # 19P/Borrelly, NAIF 1000005
]


def repo_root() -> Path:
    """Resolve repo root (directory containing data/ and _scripts/)."""
    script = Path(__file__).resolve()
    # scripts/download_kernels.py -> repo root
    root = script.parent.parent
    if not (root / "data").is_dir():
        raise SystemExit("error: repo root not found (no data/ next to scripts/)")
    return root


def download_file(url: str, dest: Path, skip_existing: bool) -> bool:
    """Return True if file was downloaded or already present and complete."""
    if skip_existing and dest.is_file():
        return True

    dest.parent.mkdir(parents=True, exist_ok=True)

    for attempt in range(MAX_RETRIES):
        try:
            r = requests.get(url, stream=True, timeout=REQUEST_TIMEOUT)
            r.raise_for_status()
            with open(dest, "wb") as f:
                for chunk in r.iter_content(chunk_size=STREAM_CHUNK):
                    if chunk:
                        f.write(chunk)
            return True
        except (requests.RequestException, OSError) as e:
            if dest.is_file():
                dest.unlink(missing_ok=True)
            if attempt < MAX_RETRIES - 1:
                delay = RETRY_BACKOFF * (2**attempt)
                print(f"  retry {dest.name} in {delay:.0f}s: {e}")
                time.sleep(delay)
            else:
                print(f"  {e}")
                return False

    return False


def download_comet_spk(
    command: str,
    start_time: str,
    stop_time: str,
    dest: Path,
    skip_existing: bool,
) -> bool:
    """Generate and download a comet SPK file via JPL Horizons API."""
    if skip_existing and dest.is_file():
        return True

    dest.parent.mkdir(parents=True, exist_ok=True)

    params = {
        "format": "json",
        "COMMAND": f"'{command}'",
        "OBJ_DATA": "'NO'",
        "MAKE_EPHEM": "'YES'",
        "EPHEM_TYPE": "'SPK'",
        "START_TIME": f"'{start_time}'",
        "STOP_TIME": f"'{stop_time}'",
        "CENTER": "'500@0'",
    }
    query = "&".join(f"{k}={v}" for k, v in params.items())
    url = f"{HORIZONS_API}?{query}"

    try:
        resp = requests.get(url, timeout=REQUEST_TIMEOUT)
        resp.raise_for_status()
        data = resp.json()

        # Horizons returns SPK as base64 in the "spk" field.
        spk_b64 = data.get("spk")
        if spk_b64:
            dest.write_bytes(base64.b64decode(spk_b64))
            return True

        # Fallback: some responses may include a download URL.
        spk_url = data.get("spk_file_url")
        if spk_url:
            r = requests.get(spk_url, stream=True, timeout=REQUEST_TIMEOUT)
            r.raise_for_status()
            with open(dest, "wb") as f:
                for chunk in r.iter_content(chunk_size=STREAM_CHUNK):
                    if chunk:
                        f.write(chunk)
            return True

        print(f"  Horizons did not return SPK for {command}")
        if data.get("result"):
            print(f"  Response: {str(data['result'])[:200]}")
        return False
    except Exception as e:
        if dest.is_file():
            dest.unlink(missing_ok=True)
        print(f"  {e}")
        return False


def main() -> None:
    ap = argparse.ArgumentParser(
        description="Download SPICE kernels from NAIF into data/kernels.",
    )
    ap.add_argument(
        "--all",
        action="store_true",
        help="Also download asteroid and comet kernels.",
    )
    ap.add_argument(
        "--comets",
        action="store_true",
        help="Also download comet kernels (via Horizons API).",
    )
    ap.add_argument(
        "--force",
        action="store_true",
        help="Re-download even if the file already exists.",
    )
    args = ap.parse_args()

    root = repo_root()
    out_dir = root / "data" / "kernels"
    out_dir.mkdir(parents=True, exist_ok=True)

    kernels = list(CORE_KERNELS) + list(STATION_KERNELS)
    if args.all:
        kernels = kernels + list(ASTEROID_KERNELS)

    print(f"Downloading {len(kernels)} required kernel(s) to {out_dir}")
    ok = 0
    for name, rel in kernels:
        url = f"{NAIF_BASE}/{rel}"
        dest = out_dir / name
        if download_file(url, dest, skip_existing=not args.force):
            ok += 1
            print(f"  ok  {name}")
        else:
            print(f"  fail {name}")

    if ok < len(kernels):
        sys.exit(1)

    # Comet kernels via Horizons API.
    if args.all or args.comets:
        seen = set()
        print(f"Generating {len(COMET_HORIZONS)} comet SPK(s) via Horizons API")
        comet_ok = 0
        comet_total = 0
        for filename, command, start, stop in COMET_HORIZONS:
            if filename in seen:
                continue
            seen.add(filename)
            comet_total += 1
            dest = out_dir / filename
            print(f"  {filename} ({command}, {start} to {stop})")
            if download_comet_spk(command, start, stop, dest, skip_existing=not args.force):
                comet_ok += 1
                print(f"  ok  {filename}")
            else:
                print(f"  fail {filename}")
            time.sleep(1)  # rate-limit Horizons requests
        if comet_ok < comet_total:
            sys.exit(1)

    print("Done.")


if __name__ == "__main__":
    main()
