"""
Generate cube-face tile pyramid from a high-resolution equirectangular Earth texture.

Usage:
    python generate_earth_tiles.py <source_image> [--output-dir assets/earth/tiles] [--max-level 4]
    python generate_earth_tiles.py <source_image> --normal-source earth_normal.png

Requires: Pillow (pip install Pillow)

Tile naming: {face}_{level}_{col}_{row}.jpg          (color)
             n_{face}_{level}_{col}_{row}.png         (normal, when --normal-source given)
Face indices: 0=+X, 1=-X, 2=+Y, 3=-Y, 4=+Z, 5=-Z
"""

import argparse
import math
import os
import sys

import numpy as np
from PIL import Image


# Must match FACE_AXES in earth-tiles.js exactly
FACE_AXES = [
    # (tangent, bitangent, normal) — must match earth-tiles.js exactly
    # Standard OpenGL cubemap convention: direction = n + t*u + b*v
    {"t": (0, 0, -1), "b": (0, 1, 0), "n": (1, 0, 0)},    # +X: (1, v, -u)
    {"t": (0, 0, 1),  "b": (0, 1, 0), "n": (-1, 0, 0)},    # -X: (-1, v, u)
    {"t": (1, 0, 0),  "b": (0, 0, -1), "n": (0, 1, 0)},    # +Y: (u, 1, -v)
    {"t": (1, 0, 0),  "b": (0, 0, 1), "n": (0, -1, 0)},    # -Y: (u, -1, v)
    {"t": (1, 0, 0),  "b": (0, 1, 0), "n": (0, 0, 1)},     # +Z: (u, v, 1)
    {"t": (-1, 0, 0), "b": (0, 1, 0), "n": (0, 0, -1)},    # -Z: (-u, v, -1)
]


def cube_face_to_sphere(face: int, u: np.ndarray, v: np.ndarray):
    """Map cube face UV (each in [-1, 1]) to unit sphere xyz. Vectorized."""
    ax = FACE_AXES[face]
    t, b, n = np.array(ax["t"]), np.array(ax["b"]), np.array(ax["n"])
    # x, y, z each shaped like u
    x = n[0] + t[0] * u + b[0] * v
    y = n[1] + t[1] * u + b[1] * v
    z = n[2] + t[2] * u + b[2] * v
    length = np.sqrt(x * x + y * y + z * z)
    return x / length, y / length, z / length


def sphere_to_equirect(x, y, z):
    """Convert unit sphere xyz to equirectangular UV in [0,1] range.

    Matches Three.js SphereGeometry convention:
    - Y axis is polar (north pole at +Y)
    - Longitude: atan2(z, -x) to match Three.js phi convention
    - Image top (v=0) = north pole, image bottom (v=1) = south pole
    """
    phi = np.arctan2(z, -x)  # [-pi, pi], azimuthal around Y axis
    theta = np.arccos(np.clip(y, -1, 1))  # [0, pi], polar from +Y
    u = np.mod(phi / (2 * math.pi), 1.0)  # [0, 1], wraps correctly
    v = theta / math.pi  # [0, 1], 0=north, 1=south
    return u, v


def generate_tile(source: np.ndarray, face: int, level: int, col: int, row: int, tile_size: int):
    """Generate one tile image as a numpy array."""
    src_h, src_w = source.shape[:2]
    tiles_per_side = 1 << level

    # UV range for this tile on the cube face
    u0 = (col / tiles_per_side) * 2 - 1
    u1 = ((col + 1) / tiles_per_side) * 2 - 1
    v0 = (row / tiles_per_side) * 2 - 1
    v1 = ((row + 1) / tiles_per_side) * 2 - 1

    # Create pixel grid
    tu = np.linspace(0, 1, tile_size, endpoint=True)
    tv = np.linspace(0, 1, tile_size, endpoint=True)
    tu_grid, tv_grid = np.meshgrid(tu, tv)

    u_grid = u0 + (u1 - u0) * tu_grid
    v_grid = v0 + (v1 - v0) * tv_grid

    # Map to sphere then to equirectangular
    sx, sy, sz = cube_face_to_sphere(face, u_grid, v_grid)
    eq_u, eq_v = sphere_to_equirect(sx, sy, sz)

    # Sample the source image with bilinear interpolation
    px = (eq_u * (src_w - 1)).astype(np.float64)
    py = (eq_v * (src_h - 1)).astype(np.float64)

    # Clamp
    px = np.clip(px, 0, src_w - 1)
    py = np.clip(py, 0, src_h - 1)

    # Bilinear interpolation
    x0 = np.floor(px).astype(np.int32)
    y0 = np.floor(py).astype(np.int32)
    x1 = np.minimum(x0 + 1, src_w - 1)
    y1 = np.minimum(y0 + 1, src_h - 1)
    xf = (px - x0).astype(np.float32)
    yf = (py - y0).astype(np.float32)

    # Handle wrapping for longitude
    x0 = x0 % src_w
    x1 = x1 % src_w

    c00 = source[y0, x0].astype(np.float32)
    c10 = source[y0, x1].astype(np.float32)
    c01 = source[y1, x0].astype(np.float32)
    c11 = source[y1, x1].astype(np.float32)

    xf = xf[..., np.newaxis]
    yf = yf[..., np.newaxis]

    result = c00 * (1 - xf) * (1 - yf) + c10 * xf * (1 - yf) + c01 * (1 - xf) * yf + c11 * xf * yf
    return np.clip(result, 0, 255).astype(np.uint8)


def main():
    parser = argparse.ArgumentParser(description="Generate Earth tile pyramid from equirectangular source.")
    parser.add_argument("source", nargs="?", default=None, help="Path to equirectangular source image (required unless --normal-only)")
    parser.add_argument("--output-dir", default="assets/earth/tiles", help="Output directory for tiles")
    parser.add_argument("--max-level", type=int, default=4, help="Maximum tile subdivision level (0-6)")
    parser.add_argument("--tile-size-l0", type=int, default=512, help="Tile size at level 0")
    parser.add_argument("--tile-size", type=int, default=1024, help="Tile size at levels 1+")
    parser.add_argument("--quality", type=int, default=85, help="JPEG quality (1-100)")
    parser.add_argument("--normal-source", default=None, help="Path to equirectangular normal map PNG (generates n_* tiles)")
    parser.add_argument("--normal-only", action="store_true", help="Only generate normal tiles (skip color tiles, requires --normal-source)")
    args = parser.parse_args()

    if args.normal_only and not args.normal_source:
        parser.error("--normal-only requires --normal-source")
    if not args.normal_only and not args.source:
        parser.error("source image is required unless --normal-only is used")

    source = None
    if not args.normal_only:
        print(f"Loading source image: {args.source}")
        source_img = Image.open(args.source).convert("RGB")
        source = np.array(source_img)
        print(f"Source dimensions: {source.shape[1]}x{source.shape[0]}")

    normal_source = None
    if args.normal_source:
        print(f"Loading normal map: {args.normal_source}")
        normal_img = Image.open(args.normal_source).convert("RGB")
        normal_source = np.array(normal_img)
        print(f"Normal map dimensions: {normal_source.shape[1]}x{normal_source.shape[0]}")

    os.makedirs(args.output_dir, exist_ok=True)

    total_tiles = sum(6 * (4 ** level) for level in range(args.max_level + 1))
    generated = 0

    for level in range(args.max_level + 1):
        tiles_per_side = 1 << level
        tile_size = args.tile_size_l0 if level == 0 else args.tile_size

        for face in range(6):
            for row in range(tiles_per_side):
                for col in range(tiles_per_side):
                    filename = f"{face}_{level}_{col}_{row}.jpg"
                    if not args.normal_only:
                        tile_data = generate_tile(source, face, level, col, row, tile_size)
                        tile_img = Image.fromarray(tile_data, "RGB")
                        filepath = os.path.join(args.output_dir, filename)
                        tile_img.save(filepath, "JPEG", quality=args.quality)

                    if normal_source is not None:
                        n_data = generate_tile(normal_source, face, level, col, row, tile_size)
                        n_img = Image.fromarray(n_data, "RGB")
                        n_filename = f"n_{face}_{level}_{col}_{row}.png"
                        n_filepath = os.path.join(args.output_dir, n_filename)
                        n_img.save(n_filepath, "PNG")

                    generated += 1
                    if generated % 50 == 0 or generated == total_tiles:
                        print(f"  [{generated}/{total_tiles}] Generated {filename}")

    print(f"Done. {generated} tiles written to {args.output_dir}/")
    if normal_source is not None:
        print(f"  (includes n_* normal map tiles)")


if __name__ == "__main__":
    main()
