/**
 * coverage-footprint.js
 *
 * Renders a translucent sensor footprint polygon on a celestial body's surface
 * in the 3D scene.  Stores per-timestep boundary vertices and interpolates
 * between them every frame for smooth animation at any playback speed.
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

/** Expand footprint slightly past the body sphere so depth-tested pixels win vs z-fighting (see coverage-heatmap ~1.005). */
const SURFACE_DEPTH_BIAS = 1.005;

/**
 * Create a footprint overlay.
 *
 * The overlay lives in scene space (not parented to the body mesh) so it can
 * receive an independent quaternion derived from the display-frame basis.
 * Each frame it tracks the body mesh position and rotates its ecliptic-space
 * geometry into the current reference frame.
 *
 * Boundary vertices are stored as flat Float32Arrays in scene coordinates.
 * On each call to setTime the two bracketing timesteps are linearly
 * interpolated and written into a single reusable BufferGeometry, giving
 * smooth motion regardless of the backend stride.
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
    depthTest: true,
    side: DoubleSide,
  });

  const lineMaterial = new LineBasicMaterial({
    color: 0x00eeff,
    transparent: true,
    opacity: 0.8,
    depthWrite: false,
    depthTest: true,
  });

  let fillMesh = null;
  let lineObj = null;
  let fanGeom = null;
  let lineGeom = null;
  let fanPositions = null;   // Float32Array — mutable vertex buffer for fan
  let linePositions = null;  // Float32Array — mutable vertex buffer for outline

  let epochs = [];
  let boundaries = [];  // Array<Float32Array> — scene-space boundary points per timestep
  let nBoundary = 0;    // number of boundary points per footprint
  let visible = true;

  // ── Geometry lifecycle ──────────────────────────────────────────────

  function clear() {
    if (fillMesh) { group.remove(fillMesh); fillMesh = null; }
    if (lineObj) { group.remove(lineObj); lineObj = null; }
    if (fanGeom) { fanGeom.dispose(); fanGeom = null; }
    if (lineGeom) { lineGeom.dispose(); lineGeom = null; }
    fanPositions = null;
    linePositions = null;
    boundaries = [];
    epochs = [];
    nBoundary = 0;
  }

  /** Allocate the single reusable pair of geometries for nBoundary points. */
  function allocateGeometries() {
    fanPositions = new Float32Array(nBoundary * 9);   // nBoundary tris × 3 verts × 3 coords
    linePositions = new Float32Array((nBoundary + 1) * 3);

    fanGeom = new BufferGeometry();
    fanGeom.setAttribute("position", new BufferAttribute(fanPositions, 3));

    lineGeom = new BufferGeometry();
    lineGeom.setAttribute("position", new BufferAttribute(linePositions, 3));

    fillMesh = new Mesh(fanGeom, fillMaterial);
    fillMesh.renderOrder = 1;
    fillMesh.frustumCulled = false;
    group.add(fillMesh);

    lineObj = new Line(lineGeom, lineMaterial);
    lineObj.renderOrder = 2;
    lineObj.frustumCulled = false;
    group.add(lineObj);
  }

  // ── Per-frame vertex update ─────────────────────────────────────────

  /** Write a single boundary snapshot into the vertex buffers. */
  function writeBoundary(flat) {
    let cx = 0, cy = 0, cz = 0;
    const b = SURFACE_DEPTH_BIAS;
    for (let j = 0; j < nBoundary; j++) {
      cx += flat[j * 3] * b;
      cy += flat[j * 3 + 1] * b;
      cz += flat[j * 3 + 2] * b;
    }
    cx /= nBoundary;
    cy /= nBoundary;
    cz /= nBoundary;

    for (let i = 0; i < nBoundary; i++) {
      const ni = (i + 1) % nBoundary;
      const base = i * 9;
      fanPositions[base]     = cx;
      fanPositions[base + 1] = cy;
      fanPositions[base + 2] = cz;
      fanPositions[base + 3] = flat[i * 3] * b;
      fanPositions[base + 4] = flat[i * 3 + 1] * b;
      fanPositions[base + 5] = flat[i * 3 + 2] * b;
      fanPositions[base + 6] = flat[ni * 3] * b;
      fanPositions[base + 7] = flat[ni * 3 + 1] * b;
      fanPositions[base + 8] = flat[ni * 3 + 2] * b;

      linePositions[i * 3]     = flat[i * 3] * b;
      linePositions[i * 3 + 1] = flat[i * 3 + 1] * b;
      linePositions[i * 3 + 2] = flat[i * 3 + 2] * b;
    }
    // Close the line loop
    linePositions[nBoundary * 3]     = linePositions[0];
    linePositions[nBoundary * 3 + 1] = linePositions[1];
    linePositions[nBoundary * 3 + 2] = linePositions[2];

    fanGeom.attributes.position.needsUpdate = true;
    lineGeom.attributes.position.needsUpdate = true;
  }

  /** Lerp two boundary snapshots and write the result into the vertex buffers. */
  function writeLerped(a, b, f) {
    const g = 1 - f;
    const bias = SURFACE_DEPTH_BIAS;
    let cx = 0, cy = 0, cz = 0;

    for (let i = 0; i < nBoundary; i++) {
      const i3 = i * 3;
      const x = (a[i3] * g + b[i3] * f) * bias;
      const y = (a[i3 + 1] * g + b[i3 + 1] * f) * bias;
      const z = (a[i3 + 2] * g + b[i3 + 2] * f) * bias;
      cx += x; cy += y; cz += z;

      linePositions[i3]     = x;
      linePositions[i3 + 1] = y;
      linePositions[i3 + 2] = z;
    }
    cx /= nBoundary;
    cy /= nBoundary;
    cz /= nBoundary;

    // Close the line loop
    linePositions[nBoundary * 3]     = linePositions[0];
    linePositions[nBoundary * 3 + 1] = linePositions[1];
    linePositions[nBoundary * 3 + 2] = linePositions[2];

    // Build triangle fan from linePositions (boundary already written there)
    for (let i = 0; i < nBoundary; i++) {
      const ni = (i + 1) % nBoundary;
      const base = i * 9;
      fanPositions[base]     = cx;
      fanPositions[base + 1] = cy;
      fanPositions[base + 2] = cz;
      fanPositions[base + 3] = linePositions[i * 3];
      fanPositions[base + 4] = linePositions[i * 3 + 1];
      fanPositions[base + 5] = linePositions[i * 3 + 2];
      fanPositions[base + 6] = linePositions[ni * 3];
      fanPositions[base + 7] = linePositions[ni * 3 + 1];
      fanPositions[base + 8] = linePositions[ni * 3 + 2];
    }

    fanGeom.attributes.position.needsUpdate = true;
    lineGeom.attributes.position.needsUpdate = true;
  }

  // ── Position & frame rotation ───────────────────────────────────────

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

  // ── Public API ──────────────────────────────────────────────────────

  function setData(series) {
    clear();
    if (!series?.epochs?.length) return;

    const n = series.epochs.length;
    if (!series.boundaries_ecl_km || series.boundaries_ecl_km.length !== n) return;

    if (group.parent) group.parent.remove(group);

    nBoundary = series.boundaries_ecl_km[0]?.length || 0;
    if (nBoundary < 3) return;

    epochs = series.epochs;

    // Convert ecliptic boundaries to flat scene-space arrays for fast lerp
    boundaries = new Array(n);
    for (let i = 0; i < n; i++) {
      const pts = series.boundaries_ecl_km[i];
      const flat = new Float32Array(nBoundary * 3);
      for (let j = 0; j < nBoundary; j++) {
        const [sx, sy, sz] = eclipticToScene(pts[j][0], pts[j][1], pts[j][2], SCENE_SCALE);
        flat[j * 3]     = sx;
        flat[j * 3 + 1] = sy;
        flat[j * 3 + 2] = sz;
      }
      boundaries[i] = flat;
    }

    allocateGeometries();
    scene.add(group);
    syncGroupPosition();
    applyFrameRotation(sctx?.animTime ?? 0);

    if (visible) {
      writeBoundary(boundaries[0]);
      fillMesh.visible = true;
      lineObj.visible = true;
    }
  }

  function setTime(t) {
    syncGroupPosition();
    applyFrameRotation(t);

    if (!visible || epochs.length === 0 || !fanGeom) return;

    if (fillMesh) fillMesh.visible = true;
    if (lineObj) lineObj.visible = true;

    const last = epochs.length - 1;
    if (t <= epochs[0])    { writeBoundary(boundaries[0]);    return; }
    if (t >= epochs[last]) { writeBoundary(boundaries[last]); return; }

    // Binary search for bracketing interval
    let lo = 0;
    let hi = last;
    while (hi - lo > 1) {
      const mid = (lo + hi) >> 1;
      if (epochs[mid] <= t) lo = mid;
      else hi = mid;
    }

    const dt = epochs[hi] - epochs[lo];
    if (dt <= 0) { writeBoundary(boundaries[lo]); return; }

    const f = (t - epochs[lo]) / dt;
    if (f < 1e-4) { writeBoundary(boundaries[lo]); return; }
    if (f > 1 - 1e-4) { writeBoundary(boundaries[hi]); return; }

    writeLerped(boundaries[lo], boundaries[hi], f);
  }

  function setVisible(v) {
    visible = v;
    group.visible = v;
    if (!v) {
      if (fillMesh) fillMesh.visible = false;
      if (lineObj) lineObj.visible = false;
    } else if (fanGeom && epochs.length > 0) {
      writeBoundary(boundaries[0]);
      if (fillMesh) fillMesh.visible = true;
      if (lineObj) lineObj.visible = true;
    }
  }

  function dispose() {
    if (group.parent) group.parent.remove(group);
    clear();
    fillMaterial.dispose();
    lineMaterial.dispose();
  }

  return { setData, setTime, setVisible, dispose };
}
