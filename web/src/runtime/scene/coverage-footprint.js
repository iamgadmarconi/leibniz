/**
 * coverage-footprint.js
 *
 * Renders a translucent sensor footprint polygon on a celestial body's surface
 * in the 3D scene.  Pre-computes geometries from a footprint series and swaps
 * between them as animation time changes.
 *
 * Footprint boundaries arrive as body-centred ecliptic coordinates from the
 * backend (inertial orientation, origin at body centre).  The group tracks the
 * body mesh position each frame so it stays aligned in any reference frame,
 * while preserving inertial orientation (no rotation drift).
 */

import {
  BufferAttribute,
  BufferGeometry,
  DoubleSide,
  Group,
  Line,
  LineBasicMaterial,
  Mesh,
  MeshBasicMaterial,
  Vector3,
} from "three";
import { eclipticToScene, SCENE_SCALE } from "../scene-context.js";

/**
 * Build a triangle-fan BufferGeometry from a closed boundary polygon.
 * Points are pre-computed [x, y, z] arrays.
 */
function buildFanGeometryFromPoints(center, boundary) {
  const n = boundary.length;
  if (n < 3) return null;

  const positions = new Float32Array(n * 3 * 3);

  for (let i = 0; i < n; i++) {
    const j = (i + 1) % n;
    const a = boundary[i];
    const b = boundary[j];
    const base = i * 9;
    positions[base] = center[0];
    positions[base + 1] = center[1];
    positions[base + 2] = center[2];
    positions[base + 3] = a[0];
    positions[base + 4] = a[1];
    positions[base + 5] = a[2];
    positions[base + 6] = b[0];
    positions[base + 7] = b[1];
    positions[base + 8] = b[2];
  }

  const geom = new BufferGeometry();
  geom.setAttribute("position", new BufferAttribute(positions, 3));
  geom.computeVertexNormals();
  return geom;
}

/**
 * Build a line-loop geometry from pre-computed points.
 */
function buildLineGeometryFromPoints(boundary) {
  const n = boundary.length;
  if (n < 3) return null;

  const positions = new Float32Array((n + 1) * 3);
  for (let i = 0; i <= n; i++) {
    const p = boundary[i % n];
    positions[i * 3] = p[0];
    positions[i * 3 + 1] = p[1];
    positions[i * 3 + 2] = p[2];
  }

  const geom = new BufferGeometry();
  geom.setAttribute("position", new BufferAttribute(positions, 3));
  return geom;
}

/**
 * Build geometries from body-centred ecliptic coordinates.
 *
 * Coordinates are in ecliptic (inertial) orientation centred on the body.
 * The caller positions the group at the body mesh each frame.
 */
function buildFromEcliptic(series) {
  const ecl = series.boundaries_ecl_km;
  const n = ecl.length;
  const fans = new Array(n);
  const lines = new Array(n);

  for (let i = 0; i < n; i++) {
    const boundary = ecl[i].map((pt) => {
      const [sx, sy, sz] = eclipticToScene(pt[0], pt[1], pt[2], SCENE_SCALE);
      return [sx, sy, sz];
    });

    // Compute center as centroid of boundary points
    let cx = 0, cy = 0, cz = 0;
    for (const p of boundary) { cx += p[0]; cy += p[1]; cz += p[2]; }
    const center = [cx / boundary.length, cy / boundary.length, cz / boundary.length];

    fans[i] = buildFanGeometryFromPoints(center, boundary);
    lines[i] = buildLineGeometryFromPoints(boundary);
  }

  return { fans, lines };
}

/**
 * Create a footprint overlay.
 *
 * The overlay lives in scene space (not parented to the body mesh) so it keeps
 * its inertial orientation, but it tracks the body mesh position each frame so
 * it stays centred on the body in any reference frame.
 *
 * @param {THREE.Scene} scene - Scene root
 * @param {THREE.Object3D} bodyMesh - The target body mesh to follow
 * @returns {{ setData, setTime, setVisible, dispose }}
 */
export function createFootprintOverlay(scene, bodyMesh) {
  const group = new Group();
  group.name = "coverage-footprint";
  const _worldPos = new Vector3();

  const fillMaterial = new MeshBasicMaterial({
    color: 0x00ccff,
    transparent: true,
    opacity: 0.25,
    depthWrite: false,
    depthTest: false,
    side: DoubleSide,
  });

  const lineMaterial = new LineBasicMaterial({
    color: 0x00eeff,
    transparent: true,
    opacity: 0.8,
    depthWrite: false,
    depthTest: false,
  });

  let fillMesh = null;
  let lineObj = null;
  let fanGeometries = [];
  let lineGeometries = [];
  let epochs = [];
  let currentIndex = -1;
  let visible = true;

  function clearGeometries() {
    if (fillMesh) fillMesh.visible = false;
    if (lineObj) lineObj.visible = false;
    for (const g of fanGeometries) if (g) g.dispose();
    for (const g of lineGeometries) if (g) g.dispose();
    fanGeometries = [];
    lineGeometries = [];
    epochs = [];
    currentIndex = -1;
  }

  function showIndex(idx) {
    if (idx === currentIndex) return;
    currentIndex = idx;

    if (idx < 0 || idx >= fanGeometries.length) {
      if (fillMesh) fillMesh.visible = false;
      if (lineObj) lineObj.visible = false;
      return;
    }

    const fanGeom = fanGeometries[idx];
    const lineGeom = lineGeometries[idx];

    if (fanGeom) {
      if (!fillMesh) {
        fillMesh = new Mesh(fanGeom, fillMaterial);
        fillMesh.renderOrder = 1;
        group.add(fillMesh);
      } else {
        fillMesh.geometry = fanGeom;
      }
      fillMesh.visible = true;
    } else if (fillMesh) {
      fillMesh.visible = false;
    }

    if (lineGeom) {
      if (!lineObj) {
        lineObj = new Line(lineGeom, lineMaterial);
        lineObj.renderOrder = 2;
        group.add(lineObj);
      } else {
        lineObj.geometry = lineGeom;
      }
      lineObj.visible = true;
    } else if (lineObj) {
      lineObj.visible = false;
    }
  }

  function syncGroupPosition() {
    if (bodyMesh) {
      bodyMesh.getWorldPosition(_worldPos);
      group.position.copy(_worldPos);
    }
  }

  function setData(series) {
    clearGeometries();
    if (!series || !series.epochs || series.epochs.length === 0) return;

    // Detach from previous parent
    if (group.parent) group.parent.remove(group);

    const n = series.epochs.length;
    if (!series.boundaries_ecl_km || series.boundaries_ecl_km.length !== n) return;

    epochs = series.epochs;
    const built = buildFromEcliptic(series);
    fanGeometries = built.fans;
    lineGeometries = built.lines;
    scene.add(group);
    syncGroupPosition();

    if (visible) showIndex(0);
  }

  function setTime(t) {
    // Track body mesh position so the footprint follows the body in any frame
    syncGroupPosition();

    if (!visible || epochs.length === 0) return;

    let lo = 0;
    let hi = epochs.length - 1;
    if (t <= epochs[lo]) { showIndex(0); return; }
    if (t >= epochs[hi]) { showIndex(hi); return; }

    while (hi - lo > 1) {
      const mid = (lo + hi) >> 1;
      if (epochs[mid] <= t) lo = mid;
      else hi = mid;
    }

    const idx = (t - epochs[lo]) <= (epochs[hi] - t) ? lo : hi;
    showIndex(idx);
  }

  function setVisible(v) {
    visible = v;
    group.visible = v;
    if (!v) {
      if (fillMesh) fillMesh.visible = false;
      if (lineObj) lineObj.visible = false;
      currentIndex = -1;
    } else if (currentIndex < 0 && epochs.length > 0) {
      showIndex(0);
    }
  }

  function dispose() {
    if (group.parent) group.parent.remove(group);
    clearGeometries();
    fillMaterial.dispose();
    lineMaterial.dispose();
    fillMesh = null;
    lineObj = null;
  }

  return { setData, setTime, setVisible, dispose };
}
