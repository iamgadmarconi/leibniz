#!/usr/bin/env python3
"""
Download SPICE kernels from NAIF into data/kernels.

Run from the repo root or any directory; kernels are written to data/kernels/
relative to the repository root. Requires: requests.

    python _scripts/download_kernels.py           # core kernels only
    python _scripts/download_kernels.py --all     # core + asteroid kernels
"""

from __future__ import annotations

import argparse
import sys
import time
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

# (filename, path relative to NAIF generic_kernels)
CORE_KERNELS = [
    ("naif0012.tls", "lsk/naif0012.tls"),
    ("pck00011.tpc", "pck/pck00011.tpc"),
    ("gm_de440.tpc", "pck/gm_de440.tpc"),
    ("de440s.bsp", "spk/planets/de440s.bsp"),
    ("mar099.bsp", "spk/satellites/mar099.bsp"),
    ("jup365.bsp", "spk/satellites/jup365.bsp"),
    ("jup347.bsp", "spk/satellites/jup347.bsp"),
    ("sat441.bsp", "spk/satellites/sat441.bsp"),
    ("ura182.bsp", "spk/satellites/a_old_versions/ura182.bsp"),
    ("nep095.bsp", "spk/satellites/nep095.bsp"),
    ("plu060.bsp", "spk/satellites/plu060.bsp"),
]
ASTEROID_KERNELS = [
    ("codes_300ast_20100725.tf", "spk/asteroids/codes_300ast_20100725.tf"),
    ("codes_300ast_20100725.bsp", "spk/asteroids/codes_300ast_20100725.bsp"),
]


def repo_root() -> Path:
    """Resolve repo root (directory containing data/ and _scripts/)."""
    script = Path(__file__).resolve()
    # _scripts/download_kernels.py -> repo root
    root = script.parent.parent
    if not (root / "data").is_dir():
        raise SystemExit("error: repo root not found (no data/ next to _scripts/)")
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


def main() -> None:
    ap = argparse.ArgumentParser(
        description="Download SPICE kernels from NAIF into data/kernels.",
    )
    ap.add_argument(
        "--all",
        action="store_true",
        help="Also download asteroid kernels (codes_300ast_*).",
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

    kernels = list(CORE_KERNELS)
    if args.all:
        kernels = kernels + list(ASTEROID_KERNELS)

    print(f"Downloading {len(kernels)} kernel(s) to {out_dir}")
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
    print("Done.")


if __name__ == "__main__":
    main()
