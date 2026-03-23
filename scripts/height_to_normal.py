#!/usr/bin/env python3
"""
Build a tangent-space normal map PNG from a GeoTIFF elevation grid (e.g. ETOPO).

Uses spherical equirectangular spacing (meters per pixel varies with latitude for east–west).

Example:
  python scripts/height_to_normal.py C:/path/etopo_resized.tif -o web/assets/earth/earth_normal.png
  python scripts/height_to_normal.py dem.tif -o out.png --strength 2.5
  python scripts/height_to_normal.py web/assets/earth/satellites/ldem_16.tif \\
    -o web/assets/earth/satellites/moon_normal.png --radius-m 1737400 --height-units km

Requires: pip install rasterio numpy Pillow
"""

from __future__ import annotations

import argparse
import os
import sys

import numpy as np

EARTH_RADIUS_M = 6_371_000.0


def main() -> int:
    try:
        import rasterio
    except ImportError:
        print("Missing dependency: pip install rasterio", file=sys.stderr)
        return 1
    try:
        from PIL import Image
    except ImportError:
        print("Missing dependency: pip install Pillow", file=sys.stderr)
        return 1

    parser = argparse.ArgumentParser(description="GeoTIFF elevation → tangent-space normal map PNG.")
    parser.add_argument("input", help="Path to input GeoTIFF (elevation in meters)")
    parser.add_argument("-o", "--output", required=True, help="Output PNG path")
    parser.add_argument(
        "--strength",
        type=float,
        default=1.0,
        help="Multiply surface slopes before normalization (default 1). Increase if relief is too subtle.",
    )
    parser.add_argument(
        "--radius-m",
        type=float,
        default=EARTH_RADIUS_M,
        help=f"Planet radius in meters for pixel scale (default {EARTH_RADIUS_M}).",
    )
    parser.add_argument(
        "--height-units",
        choices=("m", "km"),
        default="m",
        help="Vertical units in the GeoTIFF: m (e.g. ETOPO) or km (e.g. NASA CGI Moon Kit LDEM).",
    )
    args = parser.parse_args()

    in_path = os.path.abspath(args.input)
    if not os.path.isfile(in_path):
        print(f"Input not found: {in_path}", file=sys.stderr)
        return 1

    with rasterio.open(in_path) as src:
        h = src.read(1).astype(np.float64)
        nodata = src.nodata
        if nodata is not None:
            h = np.where(h == nodata, np.nan, h)

    if np.all(np.isnan(h)):
        print("No valid elevation samples (all nodata).", file=sys.stderr)
        return 1

    med = np.nanmedian(h)
    h = np.nan_to_num(h, nan=med)

    if args.height_units == "km":
        h = h * 1000.0

    H, W = h.shape
    R = float(args.radius_m)

    # Row 0 = north: latitude from +90° at top to -90° at bottom (equirectangular).
    lat_rad = np.pi / 2 - (np.arange(H, dtype=np.float64) + 0.5) * np.pi / H
    meters_ew = R * np.cos(lat_rad) * (2 * np.pi / W)
    meters_ns = R * (np.pi / H)

    # East (columns): periodic wrap.
    d_east = (np.roll(h, -1, axis=1) - np.roll(h, 1, axis=1)) / (2.0 * meters_ew[:, np.newaxis])
    # South (rows increase southward).
    d_south = (np.roll(h, -1, axis=0) - np.roll(h, 1, axis=0)) / (2.0 * meters_ns)

    nx = -d_east * args.strength
    ny = d_south * args.strength
    nz = np.ones_like(nx)

    norm = np.sqrt(nx * nx + ny * ny + nz * nz)
    norm = np.maximum(norm, 1e-9)
    nx /= norm
    ny /= norm
    nz /= norm

    rgb = np.stack([(nx * 0.5 + 0.5), (ny * 0.5 + 0.5), (nz * 0.5 + 0.5)], axis=-1)
    rgb_u8 = np.clip(rgb * 255.0, 0, 255).astype(np.uint8)

    out_path = os.path.abspath(args.output)
    os.makedirs(os.path.dirname(out_path) or ".", exist_ok=True)
    Image.fromarray(rgb_u8, mode="RGB").save(out_path)

    print(f"Wrote {out_path}  ({W} x {H})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
