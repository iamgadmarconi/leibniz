/**
 * coverage-footprint.js
 *
 * Renders a translucent sensor footprint polygon on a celestial body's surface
 * in the 3D scene.  Pre-computes geometries from a footprint series and swaps
 * between them as animation time changes.
 *
 * Footprint boundaries arrive as body-centred ecliptic coordinates from the
 * backend (inertial orientation, origin at body centre).  The group tracks the
 * body mesh position each frame, and its quaternion is set from the current
 * display-frame basis so the ecliptic geometry appears correctly oriented in
 * any reference frame (inertial, body-fixed, LVLH, orbital-rotating, etc.).
 */

import {
  BufferAttribute,
  BufferGeometry,
  DoubleSide,
  Group,
  Line,
  LineBasicMaterial,
  Matrix4,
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
 * The overlay lives in scene space (not parented to the body mesh) so it can
 * receive an independent quaternion derived from the display-frame basis.
 * Each frame it tracks the body mesh position and rotates its ecliptic-space
 * geometry into the current reference frame.
 *
 * @param {THREE.Scene} scene - Scene root
 * @param {THREE.Object3D} bodyMesh - The target body mesh to follow
 * @param {object} sctx - Scene context (provides frameVectorsData, animTimes)
 * @returns {{ setData, setTime, setVisible, dispose }}
 */
export function createFootprintOverlay(scene, bodyMesh, sctx) {
  const group = new Group();
  group.name = "coverage-footprint";
  const _worldPos = new Vector3();
  const _frameMat = new Matrix4();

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

  /**
   * Rotate the footprint group from ecliptic orientation into the current
   * display frame.  The geometry vertices are baked in ecliptic-scene coords;
   * this quaternion applies the ecliptic→frame rotation in scene space.
   *
   * Scene axis swap S: [x, y, z]_ecl → [x, z, -y]_scene.
   * Frame basis R (rows = frame axes in ecliptic): R·v_ecl = v_frame.
   * Scene-space rotation Q = S·R·S^T.
   */
  function applyFrameRotation(t) {
    const frameXyz = sctx?.frameVectorsData?.frame_xyz;
    const animTimes = sctx?.animTimes;

    if (!frameXyz || frameXyz.length < 1 || !animTimes || animTimes.length < 1) {
      group.quaternion.identity();
      return;
    }

    // Interpolate frame basis at time t (same logic as body-manager)
    let basis;
    if (frameXyz.length < 2 || animTimes.length < 2) {
      basis = frameXyz[0];
    } else {
      let lo = 0;
      let hi = animTimes.length - 1;
      while (hi - lo > 1) {
        const mid = (lo + hi) >> 1;
        if (animTimes[mid] <= t) lo = mid;
        else hi = mid;
      }
      const loC = Math.min(lo, frameXyz.length - 1);
      const hiC = Math.min(lo + 1, frameXyz.length - 1);
      const loT = Math.min(lo, animTimes.length - 1);
      const hiT = Math.min(lo + 1, animTimes.length - 1);
      const dt = animTimes[hiT] - animTimes[loT];
      const f = dt > 0 ? Math.max(0, Math.min(1, (t - animTimes[loT]) / dt)) : 0;
      const bLo = frameXyz[loC];
      const bHi = frameXyz[hiC];
      if (!bLo || !bHi || bLo.length < 3 || bHi.length < 3) {
        group.quaternion.identity();
        return;
      }
      basis = [
        [bLo[0][0] * (1 - f) + bHi[0][0] * f, bLo[0][1] * (1 - f) + bHi[0][1] * f, bLo[0][2] * (1 - f) + bHi[0][2] * f],
        [bLo[1][0] * (1 - f) + bHi[1][0] * f, bLo[1][1] * (1 - f) + bHi[1][1] * f, bLo[1][2] * (1 - f) + bHi[1][2] * f],
        [bLo[2][0] * (1 - f) + bHi[2][0] * f, bLo[2][1] * (1 - f) + bHi[2][1] * f, bLo[2][2] * (1 - f) + bHi[2][2] * f],
      ];
    }

    if (!basis || basis.length < 3) {
      group.quaternion.identity();
      return;
    }

    // Q_scene = S · R · S^T  where R[i][j] = basis[i][j]
    const r = basis;
    _frameMat.set(
       r[0][0],  r[0][2], -r[0][1], 0,
       r[2][0],  r[2][2], -r[2][1], 0,
      -r[1][0], -r[1][2],  r[1][1], 0,
       0,        0,         0,       1,
    );
    group.quaternion.setFromRotationMatrix(_frameMat);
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
    applyFrameRotation(sctx?.animTime ?? 0);

    if (visible) showIndex(0);
  }

  function setTime(t) {
    syncGroupPosition();
    applyFrameRotation(t);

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
