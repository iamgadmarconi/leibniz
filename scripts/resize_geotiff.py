#!/usr/bin/env python3
"""
Resize a GeoTIFF (e.g. ETOPO elevation) to smaller pixel dimensions for web assets.

Uses rasterio so CRS, bounds, and nodata are preserved on output.

Examples:
  python scripts/resize_geotiff.py etopo_ice.tif -o etopo_8k.tif --width 8192
  python scripts/resize_geotiff.py etopo_ice.tif --width 4096 --height 2048
  python scripts/resize_geotiff.py etopo_ice.tif --scale 0.25 -o etopo_quarter.tif

Requires: pip install rasterio
"""

from __future__ import annotations

import argparse
import os
import sys


def main() -> int:
    try:
        import rasterio
        from rasterio.enums import Resampling
        from rasterio.transform import from_bounds
    except ImportError:
        print("Missing dependency: install with  pip install rasterio", file=sys.stderr)
        return 1

    parser = argparse.ArgumentParser(
        description="Resize a GeoTIFF while preserving georeferencing.",
    )
    parser.add_argument("input", help="Path to input .tif/.tiff")
    parser.add_argument(
        "-o",
        "--output",
        help="Output path (default: <input_stem>_resized.tif next to input)",
    )
    parser.add_argument(
        "--width",
        type=int,
        default=None,
        help="Output width in pixels (use with --height, or alone with --aspect)",
    )
    parser.add_argument(
        "--height",
        type=int,
        default=None,
        help="Output height in pixels (default: width/2 if --aspect equirect)",
    )
    parser.add_argument(
        "--aspect",
        choices=("equirect", "none"),
        default="equirect",
        help="If equirect and only --width is set, height = width/2 (2:1 globe texture).",
    )
    parser.add_argument(
        "--scale",
        type=float,
        default=None,
        help="Scale factor vs input size (e.g. 0.25 for quarter resolution). Mutually exclusive with --width.",
    )
    parser.add_argument(
        "--resampling",
        choices=("nearest", "bilinear", "cubic", "lanczos"),
        default="lanczos",
        help="Resampling kernel (default: lanczos, good for downsampling).",
    )
    args = parser.parse_args()

    resampling_map = {
        "nearest": Resampling.nearest,
        "bilinear": Resampling.bilinear,
        "cubic": Resampling.cubic,
        "lanczos": Resampling.lanczos,
    }
    resampling = resampling_map[args.resampling]

    in_path = os.path.abspath(args.input)
    if not os.path.isfile(in_path):
        print(f"Input not found: {in_path}", file=sys.stderr)
        return 1

    with rasterio.open(in_path) as src:
        w0, h0 = src.width, src.height

        if args.scale is not None:
            if args.width is not None or args.height is not None:
                print("Use either --scale or --width/--height, not both.", file=sys.stderr)
                return 1
            width = max(1, int(round(w0 * args.scale)))
            height = max(1, int(round(h0 * args.scale)))
        elif args.width is not None:
            width = args.width
            if args.height is not None:
                height = args.height
            elif args.aspect == "equirect":
                height = max(1, width // 2)
            else:
                print("Set --height or use --aspect equirect with --width.", file=sys.stderr)
                return 1
        elif args.height is not None:
            print("Set --width as well, or use --scale.", file=sys.stderr)
            return 1
        else:
            print("Provide --width (and optional --height), or --scale.", file=sys.stderr)
            return 1

        if width < 1 or height < 1:
            print("Width and height must be positive.", file=sys.stderr)
            return 1

        data = src.read(
            out_shape=(src.count, height, width),
            resampling=resampling,
        )

        bounds = src.bounds
        transform = from_bounds(
            bounds.left,
            bounds.bottom,
            bounds.right,
            bounds.top,
            width,
            height,
        )

        profile = src.profile.copy()
        profile.update(
            width=width,
            height=height,
            transform=transform,
        )

        out_path = args.output
        if not out_path:
            stem, ext = os.path.splitext(in_path)
            out_path = f"{stem}_resized{ext or '.tif'}"

        out_path = os.path.abspath(out_path)
        os.makedirs(os.path.dirname(out_path) or ".", exist_ok=True)

        with rasterio.open(out_path, "w", **profile) as dst:
            dst.write(data)

    print(f"Wrote {out_path}  ({width} x {height})  (was {w0} x {h0})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
