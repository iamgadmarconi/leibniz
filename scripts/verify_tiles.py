"""Quick verification of cube face mapping and equirect sampling."""
import math
import numpy as np

def cube_dir_standard(face, u, v):
    """Standard OpenGL cubemap convention."""
    dirs = [
        (1, v, -u),    # +X
        (-1, v, u),    # -X
        (u, 1, -v),    # +Y
        (u, -1, v),    # -Y
        (u, v, 1),     # +Z
        (-u, v, -1),   # -Z
    ]
    x, y, z = dirs[face]
    r = math.sqrt(x*x + y*y + z*z)
    return x/r, y/r, z/r

FACE_AXES = [
    {"t": (0,0,-1), "b": (0,1,0), "n": (1,0,0)},
    {"t": (0,0,1),  "b": (0,1,0), "n": (-1,0,0)},
    {"t": (1,0,0),  "b": (0,0,-1),"n": (0,1,0)},
    {"t": (1,0,0),  "b": (0,0,1), "n": (0,-1,0)},
    {"t": (1,0,0),  "b": (0,1,0), "n": (0,0,1)},
    {"t": (-1,0,0), "b": (0,1,0), "n": (0,0,-1)},
]

def cube_dir_axes(face, u, v):
    """Using FACE_AXES dict (same as generate-earth-tiles.py)."""
    ax = FACE_AXES[face]
    t, b, n = ax["t"], ax["b"], ax["n"]
    x = n[0] + t[0]*u + b[0]*v
    y = n[1] + t[1]*u + b[1]*v
    z = n[2] + t[2]*u + b[2]*v
    r = math.sqrt(x*x + y*y + z*z)
    return x/r, y/r, z/r

def to_equirect(x, y, z):
    phi = math.atan2(z, -x)
    theta = math.acos(max(-1, min(1, y)))
    u = (phi / (2*math.pi)) % 1.0
    v = theta / math.pi
    return u, v

# 1. Verify FACE_AXES matches standard OpenGL
print("=== Comparing OpenGL standard vs FACE_AXES ===")
mismatches = 0
for face in range(6):
    for u, v in [(0,0), (1,0), (0,1), (-1,0), (0,-1), (0.5,0.5), (-0.5,-0.5)]:
        d1 = cube_dir_standard(face, u, v)
        d2 = cube_dir_axes(face, u, v)
        if not all(abs(a-b) < 1e-10 for a,b in zip(d1, d2)):
            print(f"  MISMATCH face={face} u={u} v={v}: std={d1} axes={d2}")
            mismatches += 1
if mismatches == 0:
    print("  All match!")

# 2. Verify equirect mapping
print("\n=== Equirect mapping ===")
tests = [
    ((1,0,0),  "+X", 0.5, 0.5),
    ((-1,0,0), "-X", 0.0, 0.5),
    ((0,0,1),  "+Z", 0.25, 0.5),
    ((0,0,-1), "-Z", 0.75, 0.5),
]
for (x,y,z), name, exp_u, exp_v in tests:
    u, v = to_equirect(x, y, z)
    print(f"  {name} ({x},{y},{z}) -> u={u:.4f} v={v:.4f} (expected u={exp_u} v={exp_v})")

# 3. Verify face adjacency - shared edges should produce same 3D directions
print("\n=== Face edge adjacency ===")
# +X (face 0) right edge (u=1) should match +Z (face 4) left edge (u=-1)... no
# +X: dir = (1, v, -u). At u=-1: (1, v, 1)
# +Z: dir = (u, v, 1). At u=1: (1, v, 1) <- same!
edges = [
    (0, -1, None, 4, 1, None, "+X left = +Z right"),    # +X at u=-1 vs +Z at u=1
    (0, 1, None, 5, -1, None, "+X right = -Z left"),     # +X at u=1 vs -Z at u=-1
    (0, None, 1, 2, 1, None, "+X top = +Y right"),       # +X at v=1 vs +Y at...
]
for v_test in [-1, -0.5, 0, 0.5, 1]:
    d_0 = cube_dir_standard(0, -1, v_test)   # +X face, left edge
    d_4 = cube_dir_standard(4, 1, v_test)    # +Z face, right edge (u=1 means right in tangent dir)
    match = all(abs(a-b) < 1e-10 for a,b in zip(d_0, d_4))
    if not match:
        print(f"  Edge mismatch +X(u=-1,v={v_test})={d_0} vs +Z(u=1,v={v_test})={d_4}")

# 4. Test what Three.js SphereGeometry produces at specific u,v
print("\n=== Three.js SphereGeometry verification ===")
# Three.js: x = -r*cos(phi)*sin(theta), y = r*cos(theta), z = r*sin(phi)*sin(theta)
# phi = u_tex * 2*pi, theta = v_tex * pi
for u_tex, v_tex, expected_name in [(0, 0.5, "-X equator"), (0.5, 0.5, "+X equator"),
                                      (0.25, 0.5, "+Z equator"), (0.75, 0.5, "-Z equator"),
                                      (0, 0, "north pole"), (0.5, 1, "south pole")]:
    phi = u_tex * 2 * math.pi
    theta = v_tex * math.pi
    x = -math.cos(phi) * math.sin(theta)
    y = math.cos(theta)
    z = math.sin(phi) * math.sin(theta)
    # Now reverse-map back to equirect
    eu, ev = to_equirect(x, y, z)
    print(f"  tex({u_tex:.2f},{v_tex:.2f}) -> xyz=({x:.3f},{y:.3f},{z:.3f}) -> equirect({eu:.4f},{ev:.4f}) [{expected_name}]")

# 5. Trace through tile generation for face 4 (+Z) level 0
print("\n=== Tile generation trace: face 4 (+Z), level 0 ===")
from PIL import Image
source = np.array(Image.open("assets/earth/earth_daymap.jpg").convert("RGB"))
src_h, src_w = source.shape[:2]
print(f"Source: {src_w}x{src_h}")

# Center pixel of the tile
u, v = 0.0, 0.0
sx, sy, sz = cube_dir_axes(4, u, v)
eu, ev = to_equirect(sx, sy, sz)
px, py = eu * (src_w-1), ev * (src_h-1)
print(f"  Center: cube(0,0) -> sphere({sx:.3f},{sy:.3f},{sz:.3f}) -> equirect({eu:.4f},{ev:.4f}) -> pixel({px:.0f},{py:.0f})")
print(f"  Source pixel color at ({int(px)},{int(py)}): {source[int(py), int(px)]}")

# Corner pixels
for cu, cv, label in [(-1,-1,"BL"), (1,-1,"BR"), (-1,1,"TL"), (1,1,"TR")]:
    sx, sy, sz = cube_dir_axes(4, cu, cv)
    eu, ev = to_equirect(sx, sy, sz)
    px, py = eu * (src_w-1), ev * (src_h-1)
    print(f"  {label}: cube({cu},{cv}) -> sphere({sx:.3f},{sy:.3f},{sz:.3f}) -> equirect({eu:.4f},{ev:.4f}) -> pixel({px:.0f},{py:.0f})")
