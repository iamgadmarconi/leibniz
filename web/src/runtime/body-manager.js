/**
 * body-manager.js
 *
 * Manages body meshes, orbit lines, body catalog, interpolation,
 * rotation updates, ground stations, and focus logic.
 */

import { MathUtils, Matrix4, Quaternion, Vector3 } from "three";
import { createBodyMesh, MIN_PIXEL_SIZE } from "./scene/bodies.js";
import { createOrbitLine, clearOrbitLines, updateOrbitTrails } from "./scene/orbits.js";
import { sceneBodyColors } from "./scene/colors.js";
import { eclipticToScene, eclipticToSceneInto, SCENE_SCALE } from "./scene-context.js";
import {
  getBodyDisplayName as getSharedBodyDisplayName,
  isAsteroidBodyId,
  isCometBodyId,
  isGroundStationId,
} from "../features/simulation-form/body-systems.js";

// ── Constants ───────────────────────────────────────────────────────────────

const TWO_PI = Math.PI * 2;
const IDLE_ROTATION_PERIOD = 120;
const CLOUD_SPEED_FACTOR = 1.1;

// ── Reusable THREE objects (avoid per-frame allocation) ─────────────────────

const _upVec = new Vector3(0, 1, 0);
const _dirVec = new Vector3();
const _quatAlign = new Quaternion();
const _stationLocal = new Vector3();
const _interpPos = [0, 0, 0];
const _interpBasis = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];

// ── Public API factory ──────────────────────────────────────────────────────

export function initBodyManager(sctx, { cr3bpSystems = [] } = {}) {
  // ── Display name helpers ──────────────────────────────────────────

  function getBodyDisplayName(bodyId) {
    if (!bodyId) return "";
    const catalog = sctx.bodyCatalog[bodyId];
    return getSharedBodyDisplayName(catalog || bodyId, Object.values(sctx.bodyCatalog));
  }

  function upsertFocusOption(bodyId) {
    const focusSelect = document.getElementById("focusSelect");
    if (!focusSelect || !bodyId) return;
    if (focusSelect.querySelector(`option[value="${bodyId}"]`)) return;
    const option = document.createElement("option");
    option.value = bodyId;
    option.textContent = getBodyDisplayName(bodyId);
    focusSelect.appendChild(option);
  }

  function removeFocusOption(bodyId) {
    const focusSelect = document.getElementById("focusSelect");
    if (!focusSelect || !bodyId) return;
    const option = focusSelect.querySelector(`option[value="${bodyId}"]`);
    if (option?.dataset?.cr3bpFocusFixed === "1") return;
    if (option) option.remove();
  }

  // ── Catalog ───────────────────────────────────────────────────────

  function setSceneBodyCatalog(bodies) {
    const nextCatalog = {};

    if (Array.isArray(bodies)) {
      for (const body of bodies) {
        if (!body || typeof body !== "object") continue;
        const key = body.id || body.name;
        if (!key) continue;
        nextCatalog[key] = body;
      }
    } else if (bodies && typeof bodies === "object") {
      for (const [key, value] of Object.entries(bodies)) {
        if (!key) continue;
        nextCatalog[key] = value;
      }
    }

    if (Object.keys(nextCatalog).length > 0) {
      sctx.bodyCatalog = nextCatalog;
    }
  }

  // ── Radius / color ───────────────────────────────────────────────

  function estimateRadius(bodyId) {
    if (isAsteroidBodyId(bodyId)) return 50;
    if (isCometBodyId(bodyId)) return 5;
    if (isGroundStationId(bodyId)) return 6378 * 0.06;
    const radii = {
      sun: 696340,
      mercury: 2439.7,
      venus: 6051.8,
      earth: 6371,
      moon: 1737.4,
      mars: 3389.5,
      phobos: 11.2,
      deimos: 6.3,
      jupiter: 69911,
      io: 1821.5,
      europa: 1560.8,
      ganymede: 2631.2,
      callisto: 2410.3,
      saturn: 58232,
      mimas: 198.2,
      enceladus: 252.1,
      tethys: 531,
      dione: 561.4,
      rhea: 763.5,
      titan: 2574.8,
      iapetus: 734.5,
      uranus: 25362,
      ariel: 578.9,
      umbriel: 584.7,
      titania: 788.9,
      oberon: 761.4,
      miranda: 235.8,
      neptune: 24622,
      triton: 1352.6,
      pluto: 1188.3,
    };
    return radii[bodyId] || 1000;
  }

  function getBodyRadiusKm(bodyId) {
    const catalog = sctx.bodyCatalog[bodyId] || {};
    return catalog.radius_km || estimateRadius(bodyId);
  }

  function getBodyColor(bodyId) {
    if (sceneBodyColors[bodyId]) return sceneBodyColors[bodyId];
    if (isAsteroidBodyId(bodyId)) return 0x9a9a9a;
    if (isCometBodyId(bodyId)) return 0x88ddff;
    if (isGroundStationId(bodyId)) return 0xffc832;
    return 0x888888;
  }

  // ── Mesh lifecycle ────────────────────────────────────────────────

  function disposeMesh(mesh) {
    if (mesh.geometry && !mesh.geometry.userData?.shared) mesh.geometry.dispose();
    if (mesh.material) {
      if (Array.isArray(mesh.material)) mesh.material.forEach((mat) => mat.dispose());
      else mesh.material.dispose();
    }
    mesh.children.slice().forEach(disposeMesh);
  }

  function setMeshPositionFromPositions(mesh, positions, sampleIndex = 0) {
    if (!mesh || !Array.isArray(positions) || positions.length === 0) return;
    const index = Math.max(0, Math.min(sampleIndex, positions.length - 1));
    const p = positions[index];
    if (!Array.isArray(p) || p.length < 3) return;
    const [sx, sy, sz] = eclipticToScene(p[0], p[1], p[2], SCENE_SCALE);
    mesh.position.set(sx, sy, sz);
  }

  function syncBodyMesh(bodyId, positions) {
    const radiusKm = getBodyRadiusKm(bodyId);
    const color = getBodyColor(bodyId);
    let mesh = sctx.bodyMeshes[bodyId];

    if (mesh && mesh.userData.radiusKm !== radiusKm) {
      sctx.scene.remove(mesh);
      disposeMesh(mesh);
      delete sctx.bodyMeshes[bodyId];
      mesh = null;
    }

    if (!mesh) {
      mesh = createBodyMesh(bodyId, radiusKm, color, SCENE_SCALE);
      setMeshPositionFromPositions(mesh, positions, 0);
      sctx.scene.add(mesh);
      sctx.bodyMeshes[bodyId] = mesh;
    }

    return mesh;
  }

  // ── Interpolation ─────────────────────────────────────────────────

  function getTimeFraction(t) {
    if (!sctx.animTimes || sctx.animTimes.length === 0) return 0;
    if (t <= sctx.animTimes[0]) return 0;
    if (t >= sctx.animTimes[sctx.animTimes.length - 1]) return sctx.animTimes.length - 1;
    let lo = 0;
    let hi = sctx.animTimes.length - 1;
    while (hi - lo > 1) {
      const mid = (lo + hi) >> 1;
      if (sctx.animTimes[mid] <= t) lo = mid;
      else hi = mid;
    }
    return lo + (t - sctx.animTimes[lo]) / (sctx.animTimes[hi] - sctx.animTimes[lo]);
  }

  function interpolateBodyPosition(bodyId, t) {
    if (!sctx.bodyEphemerisData || !sctx.bodyEphemerisData[bodyId] || !sctx.animTimes) return null;
    const positions = sctx.bodyEphemerisData[bodyId];
    const times = sctx.animTimes;
    if (times.length === 0) return null;

    if (t <= times[0]) {
      const p = positions[0];
      return eclipticToSceneInto(p[0], p[1], p[2], SCENE_SCALE, _interpPos);
    }
    if (t >= times[times.length - 1]) {
      const p = positions[positions.length - 1];
      return eclipticToSceneInto(p[0], p[1], p[2], SCENE_SCALE, _interpPos);
    }

    let lo = 0;
    let hi = times.length - 1;
    while (hi - lo > 1) {
      const mid = (lo + hi) >> 1;
      if (times[mid] <= t) lo = mid;
      else hi = mid;
    }

    const frac = (t - times[lo]) / (times[hi] - times[lo]);
    const a = positions[lo];
    const b = positions[hi];
    const x = a[0] + (b[0] - a[0]) * frac;
    const y = a[1] + (b[1] - a[1]) * frac;
    const z = a[2] + (b[2] - a[2]) * frac;
    return eclipticToSceneInto(x, y, z, SCENE_SCALE, _interpPos);
  }

  function interpolateBodyEclipticState(bodyId, t) {
    if (!sctx.bodyEphemerisData || !sctx.bodyEphemerisData[bodyId] || !sctx.animTimes) return null;
    const positions = sctx.bodyEphemerisData[bodyId];
    const times = sctx.animTimes;
    if (times.length === 0) return null;

    let lo;
    let hi;
    let frac;
    if (t <= times[0]) {
      lo = 0;
      hi = Math.min(1, times.length - 1);
      frac = 0;
    } else if (t >= times[times.length - 1]) {
      lo = Math.max(0, times.length - 2);
      hi = times.length - 1;
      frac = 1;
    } else {
      lo = 0;
      hi = times.length - 1;
      while (hi - lo > 1) {
        const mid = (lo + hi) >> 1;
        if (times[mid] <= t) lo = mid;
        else hi = mid;
      }
      frac = (t - times[lo]) / (times[hi] - times[lo]);
    }

    const a = positions[lo];
    const b = positions[hi];
    const pos = [
      a[0] + (b[0] - a[0]) * frac,
      a[1] + (b[1] - a[1]) * frac,
      a[2] + (b[2] - a[2]) * frac,
    ];

    const dt = times[hi] - times[lo];
    const vel = dt > 0
      ? [(b[0] - a[0]) / dt, (b[1] - a[1]) / dt, (b[2] - a[2]) / dt]
      : [0, 0, 0];

    return { pos, vel };
  }

  function interpolateSpacecraftState(t) {
    if (!sctx.scStates || !sctx.animTimes || sctx.animTimes.length === 0) return null;
    if (!Array.isArray(sctx.scStates) || sctx.scStates.length === 0) return null;
    if (sctx.scStates.length !== sctx.animTimes.length) return null;
    if (t <= sctx.animTimes[0]) return sctx.scStates[0];
    if (t >= sctx.animTimes[sctx.animTimes.length - 1]) return sctx.scStates[sctx.scStates.length - 1];
    let lo = 0;
    let hi = sctx.animTimes.length - 1;
    while (hi - lo > 1) {
      const mid = (lo + hi) >> 1;
      if (sctx.animTimes[mid] <= t) lo = mid;
      else hi = mid;
    }
    const frac = (t - sctx.animTimes[lo]) / (sctx.animTimes[hi] - sctx.animTimes[lo]);
    const a = sctx.scStates[lo];
    const b = sctx.scStates[hi];
    return a.map((v, i) => v + (b[i] - v) * frac);
  }

  // ── Ground stations ───────────────────────────────────────────────

  function positionStationsOnSurface() {
    let lastUpdatedParent = null;
    for (const id in sctx.bodyMeshes) {
      const mesh = sctx.bodyMeshes[id];
      if (!mesh.userData.isStation) continue;
      const parentMesh = sctx.bodyMeshes[mesh.userData.parentBody];
      if (!parentMesh) continue;
      const lat = mesh.userData.latRad;
      const lon = mesh.userData.lonRad;
      if (lat == null || lon == null) continue;

      const u = (lon + Math.PI) / (2 * Math.PI);
      const v = (Math.PI / 2 - lat) / Math.PI;
      const sinV = Math.sin(v * Math.PI);
      _stationLocal.set(
        -Math.cos(u * 2 * Math.PI) * sinV,
        Math.cos(v * Math.PI),
        Math.sin(u * 2 * Math.PI) * sinV,
      );

      const R = parentMesh.userData.radiusKm * SCENE_SCALE;
      _stationLocal.multiplyScalar(R);
      if (lastUpdatedParent !== parentMesh) {
        parentMesh.updateMatrixWorld(true);
        lastUpdatedParent = parentMesh;
      }
      _stationLocal.applyMatrix4(parentMesh.matrixWorld);
      mesh.position.copy(_stationLocal);

      _dirVec.copy(mesh.position).sub(parentMesh.position).normalize();
      _quatAlign.setFromUnitVectors(_upVec, _dirVec);
      mesh.quaternion.copy(_quatAlign);
    }
  }

  function syncGroundStationMeshes(stationIds) {
    const nextIds = new Set(stationIds);
    const removedStationIds = [];

    // Remove deselected stations
    for (const bodyId in sctx.bodyMeshes) {
      if (!isGroundStationId(bodyId)) continue;
      if (nextIds.has(bodyId)) continue;
      const mesh = sctx.bodyMeshes[bodyId];
      removedStationIds.push(bodyId);
      sctx.scene.remove(mesh);
      disposeMesh(mesh);
      delete sctx.bodyMeshes[bodyId];
    }
    if (removedStationIds.length > 0) {
      sctx.hud.removeLabels(removedStationIds);
    }

    // Create newly-selected stations (initial position is irrelevant;
    // positionStationsOnSurface() places them on Earth each frame).
    for (const id of stationIds) {
      if (sctx.bodyMeshes[id]) continue;
      syncBodyMesh(id, [[0, 0, 0]]);
    }

    positionStationsOnSurface();
  }

  // ── Body positions ────────────────────────────────────────────────

  function applyBodyPositionsAtTime(t) {
    if (!sctx.bodyEphemerisData) return;

    if (!sctx.animTimes || sctx.animTimes.length === 0) {
      for (const bodyId in sctx.bodyMeshes) {
        const mesh = sctx.bodyMeshes[bodyId];
        if (mesh.userData.isStation) continue;
        setMeshPositionFromPositions(mesh, sctx.bodyEphemerisData[bodyId], 0);
      }
      positionStationsOnSurface();
      return;
    }

    for (const bodyId in sctx.bodyMeshes) {
      const mesh = sctx.bodyMeshes[bodyId];
      if (mesh.userData.isStation) continue;
      const pos = interpolateBodyPosition(bodyId, t);
      if (pos) mesh.position.set(pos[0], pos[1], pos[2]);
    }
    positionStationsOnSurface();
  }

  function refreshSunLightPosition(t) {
    const sunPos = interpolateBodyPosition("sun", t);
    if (sunPos && sctx.sunLight) {
      sctx.sunLight.position.set(sunPos[0], sunPos[1], sunPos[2]);
    }
  }

  function refreshSceneForCurrentTime() {
    applyBodyPositionsAtTime(sctx.animTime);
    if (sctx.animTimes && sctx.animTimes.length > 0) {
      updateOrbitTrails(sctx.orbitLines, getTimeFraction(sctx.animTime));
    }
    for (const tr of sctx.trajectoryRenderers) tr.setTime(sctx.animTime);
    refreshSunLightPosition(sctx.animTime);
  }

  // ── Body ephemeris application ────────────────────────────────────

  function nextFrame() {
    return new Promise((resolve) => {
      requestAnimationFrame(resolve);
    });
  }

  async function applyBodyEphemeris(bodyEphemeris, { immediate = false } = {}) {
    if (!bodyEphemeris) return;
    sctx.bodyEphemerisData = bodyEphemeris;
    const nextBodyIds = new Set(Object.keys(bodyEphemeris));
    const removedBodyIds = [];
    for (const bodyId in sctx.bodyMeshes) {
      if (nextBodyIds.has(bodyId)) continue;
      if (isGroundStationId(bodyId)) continue;
      const mesh = sctx.bodyMeshes[bodyId];
      sctx.scene.remove(mesh);
      disposeMesh(mesh);
      delete sctx.bodyMeshes[bodyId];
      removedBodyIds.push(bodyId);
    }
    if (removedBodyIds.length > 0) sctx.hud.removeLabels(removedBodyIds);

    const entries = Object.entries(bodyEphemeris);
    for (const [bodyId, positions] of entries) {
      syncBodyMesh(bodyId, positions);
    }
    if (!immediate) await nextFrame();

    clearOrbitLines(sctx.scene, sctx.orbitLines);
    sctx.orbitLines = {};
    for (const [bodyId, positions] of entries) {
      const line = createOrbitLine(sctx.scene, bodyId, positions, SCENE_SCALE, eclipticToScene);
      if (line) sctx.orbitLines[bodyId] = line;
    }
    if (!immediate) await nextFrame();
  }

  // ── Rotation ──────────────────────────────────────────────────────

  /**
   * Compute the frame's rotation angle in the ecliptic plane from frame_xyz
   * basis vectors.
   */
  function getFrameRotationOffset() {
    if (!sctx.frameVectorsData?.frame_xyz || !sctx.animTimes || sctx.animTimes.length < 2) return 0;
    const xyz = sctx.frameVectorsData.frame_xyz;
    if (!xyz || xyz.length < 2) return 0;
    let lo = 0;
    let hi = sctx.animTimes.length - 1;
    while (hi - lo > 1) {
      const mid = (lo + hi) >> 1;
      if (sctx.animTimes[mid] <= sctx.animTime) lo = mid;
      else hi = mid;
    }
    const loC = Math.min(lo, xyz.length - 1);
    const hiC = Math.min(lo + 1, xyz.length - 1);
    const loT = Math.min(lo, sctx.animTimes.length - 1);
    const hiT = Math.min(lo + 1, sctx.animTimes.length - 1);
    const dt = sctx.animTimes[hiT] - sctx.animTimes[loT];
    const f = dt > 0 ? Math.max(0, Math.min(1, (sctx.animTime - sctx.animTimes[loT]) / dt)) : 0;
    const xLo = xyz[loC]?.[0];
    const xHi = xyz[hiC]?.[0];
    if (!xLo || !xHi) return 0;
    const xX = xLo[0] * (1 - f) + xHi[0] * f;
    const xY = xLo[1] * (1 - f) + xHi[1] * f;
    return Math.atan2(xY, xX);
  }

  // Re-usable temporaries for quaternion body orientation.
  const _poleEcl = new Vector3();
  const _poleDisp = new Vector3();
  const _poleScene = new Vector3();
  const _refScene = new Vector3();
  const _bodyX = new Vector3();
  const _bodyZ = new Vector3();
  const _tmpV = new Vector3();
  const _orientMat = new Matrix4();

  /**
   * Compute the body mesh quaternion from its pole direction in the
   * current display frame and the spin angle.
   *
   * This replaces the old Euler approach (`rotation.x = -obliquity`,
   * `rotation.y = spin`) which assumed the scene X axis was always the
   * vernal equinox — incorrect for rotating frames (orbital-rotating, LVLH).
   */
  function orientBodyQuaternion(mesh, obliquity, poleRARad, theta, basis) {
    const sinObl = Math.sin(obliquity);
    const cosObl = Math.cos(obliquity);
    const sinRA = Math.sin(poleRARad);
    const cosRA = Math.cos(poleRARad);

    // Pole direction in ecliptic: at ecliptic lon (poleRA + 90°), lat (90° - obl)
    _poleEcl.set(-sinObl * sinRA, sinObl * cosRA, cosObl);

    // Transform pole and vernal equinox to display frame via basis vectors.
    // basis[j] = frame's j-th axis expressed in ECLIPJ2000.
    // v_display[j] = dot(basis[j], v_ecl).
    if (basis) {
      const bx = basis[0], by = basis[1], bz = basis[2];
      _poleDisp.set(
        bx[0] * _poleEcl.x + bx[1] * _poleEcl.y + bx[2] * _poleEcl.z,
        by[0] * _poleEcl.x + by[1] * _poleEcl.y + by[2] * _poleEcl.z,
        bz[0] * _poleEcl.x + bz[1] * _poleEcl.y + bz[2] * _poleEcl.z,
      );
      // Vernal equinox (1,0,0) in display frame = column 0 of basis^T
      _refScene.set(bx[0], by[0], bz[0]);
    } else {
      _poleDisp.copy(_poleEcl);
      _refScene.set(1, 0, 0);
    }

    // Convert display-frame directions to scene coords (eclipticToScene: x, z, -y)
    _poleScene.set(_poleDisp.x, _poleDisp.z, -_poleDisp.y).normalize();
    const rx = _refScene.x, ry = _refScene.y, rz = _refScene.z;
    _refScene.set(rx, rz, -ry);

    // Project vernal ref onto equatorial plane (perpendicular to pole)
    _tmpV.copy(_poleScene).multiplyScalar(_refScene.dot(_poleScene));
    _refScene.sub(_tmpV).normalize();

    // Rotate ref by theta around pole → body X (prime meridian direction)
    _bodyX.copy(_refScene).applyAxisAngle(_poleScene, theta);

    // Body Z = X × Y (where Y = pole)
    _bodyZ.crossVectors(_bodyX, _poleScene);

    // Set mesh orientation from basis columns (X, Y=pole, Z)
    _orientMat.makeBasis(_bodyX, _poleScene, _bodyZ);
    mesh.quaternion.setFromRotationMatrix(_orientMat);
  }

  function updateBodyRotations() {
    const isBodyFixed = sctx.frameVectorsData?.frame_type === "body_fixed_rotating";
    const frameXyz = sctx.frameVectorsData?.frame_xyz;
    for (const bodyId in sctx.bodyMeshes) {
      const mesh = sctx.bodyMeshes[bodyId];
      if (mesh.userData.isStation) continue;
      const period = mesh.userData.rotationPeriodSec;
      if (!period) continue;

      if (isBodyFixed && bodyId === sctx.frameReferenceBody) {
        // In body-fixed frame, the reference body doesn't rotate — reset fully.
        // Must clear both quaternion AND all Euler components to avoid stale state
        // from previous frames that used quaternion-based orientation.
        mesh.quaternion.identity();
        mesh.rotation.set(0, 0, 0);
        for (const child of mesh.children) {
          if (child.userData?.isCloudLayer) {
            child.rotation.y = 0;
          }
        }
        continue;
      }

      const obliquity = mesh.userData.obliquityRad || 0;
      const poleRA = mesh.userData.poleRARad || 0;

      let theta;
      if (sctx.animTimes && sctx.animTimes.length > 0) {
        const spiceTheta0 = mesh.userData.spiceTheta0;
        if (spiceTheta0 !== undefined) {
          // SPICE-anchored: exact angle at epoch, approximate spin from there.
          theta = spiceTheta0 + (sctx.animTime / period) * TWO_PI;
        } else {
          // Fallback: approximate formula (accumulates drift from J2000).
          const w0 = mesh.userData.primeMeridianRad || 0;
          const nodeOffset = mesh.userData.nodeOffsetRad || 0;
          const currentET = sctx.animEpochET + sctx.animTime;
          theta = w0 + nodeOffset + (currentET / period) * TWO_PI;
        }
      } else {
        theta = (performance.now() / 1000 / IDLE_ROTATION_PERIOD) * TWO_PI;
      }

      // Interpolate frame basis at current time (if available)
      let basis = null;
      if (frameXyz && frameXyz.length >= 2 && sctx.animTimes && sctx.animTimes.length >= 2) {
        let lo = 0;
        let hi = sctx.animTimes.length - 1;
        while (hi - lo > 1) {
          const mid = (lo + hi) >> 1;
          if (sctx.animTimes[mid] <= sctx.animTime) lo = mid;
          else hi = mid;
        }
        const loC = Math.min(lo, frameXyz.length - 1);
        const hiC = Math.min(lo + 1, frameXyz.length - 1);
        const loT = Math.min(lo, sctx.animTimes.length - 1);
        const hiT = Math.min(lo + 1, sctx.animTimes.length - 1);
        const dt = sctx.animTimes[hiT] - sctx.animTimes[loT];
        const f = dt > 0 ? Math.max(0, Math.min(1, (sctx.animTime - sctx.animTimes[loT]) / dt)) : 0;
        const bLo = frameXyz[loC];
        const bHi = frameXyz[hiC];
        if (bLo && bHi && bLo.length >= 3 && bHi.length >= 3) {
          for (let j = 0; j < 3; j++) {
            for (let k = 0; k < 3; k++) {
              _interpBasis[j][k] = bLo[j][k] * (1 - f) + bHi[j][k] * f;
            }
          }
          basis = _interpBasis;
        }
      }

      orientBodyQuaternion(mesh, obliquity, poleRA, theta, basis);

      for (const child of mesh.children) {
        if (child.userData?.isCloudLayer) {
          child.rotation.y = theta * (CLOUD_SPEED_FACTOR - 1);
        }
      }
    }
  }

  // ── Min-pixel-size enforcement ────────────────────────────────────

  function enforceMinPixelSize() {
    const halfHeight = Math.tan(MathUtils.degToRad(sctx.camera.fov / 2));
    const canvasHeight = sctx.renderer.domElement.height;

    for (const bodyId in sctx.bodyMeshes) {
      const mesh = sctx.bodyMeshes[bodyId];
      const dist = sctx.camera.position.distanceTo(mesh.position);
      const worldRadius = mesh.userData.radiusKm * SCENE_SCALE;
      const screenPixels = (worldRadius / (dist * halfHeight)) * canvasHeight;
      const minPx = isGroundStationId(bodyId) ? 3 : MIN_PIXEL_SIZE;

      if (screenPixels < minPx && screenPixels > 0) {
        const neededScale = minPx / screenPixels;
        mesh.scale.setScalar(neededScale);
      } else {
        mesh.scale.setScalar(1);
      }
    }

    for (const tr of sctx.trajectoryRenderers) tr.scaleToCamera(sctx.camera, sctx.renderer.domElement.height);
  }

  // ── Focus ─────────────────────────────────────────────────────────

  function resolveCr3bpSystemSpecFromUi() {
    const centralBody = document.getElementById("centralBody");
    const systemId = String(centralBody?.value || "").toLowerCase();
    return cr3bpSystems.find((spec) => spec.id === systemId) || null;
  }

  function focusReferenceBody(referenceBody) {
    const refMesh = sctx.bodyMeshes[referenceBody];
    if (refMesh) {
      sctx.cameraController.focusBody(referenceBody, refMesh.position, refMesh.userData.radiusKm * SCENE_SCALE);
    }
  }

  function syncFrameFocus(referenceBody) {
    const currentFocus = sctx.cameraController.currentFocus;
    if (!currentFocus) {
      focusReferenceBody(referenceBody);
      return;
    }
    if (currentFocus === "spacecraft") {
      if (!sctx.trajectoryRenderers.some((tr) => tr.marker)) {
        focusReferenceBody(referenceBody);
      }
      return;
    }
    if (!sctx.bodyMeshes[currentFocus]) {
      focusReferenceBody(referenceBody);
    }
  }

  function focusOnBody(bodyName, overlays) {
    const id = String(bodyName || "");
    if (id === "spacecraft") {
      const marker = sctx.trajectoryRenderers[0]?.marker;
      if (!marker) return;
      sctx.cameraController.focusBody("spacecraft", marker.position, 100 * SCENE_SCALE);
      return;
    }

    if (id === "barycenter") {
      sctx.cameraController.focusBody("barycenter", new Vector3(0, 0, 0), 200 * SCENE_SCALE);
      return;
    }

    if (id === "primary" || id === "secondary") {
      const spec = resolveCr3bpSystemSpecFromUi();
      const mappedId = spec ? spec[id] : null;
      if (mappedId && sctx.bodyMeshes[mappedId]) {
        const mesh = sctx.bodyMeshes[mappedId];
        sctx.cameraController.focusBody(mappedId, mesh.position, mesh.userData.radiusKm * SCENE_SCALE);
      }
      return;
    }

    const lPointMarker = overlays.getLibrationMarker(id);
    if (lPointMarker) {
      sctx.cameraController.focusBody(
        String(lPointMarker.userData.bodyId || id),
        lPointMarker.position,
        (lPointMarker.userData.radiusKm || 5000) * SCENE_SCALE,
      );
      return;
    }

    const mesh = sctx.bodyMeshes[id];
    if (!mesh) return;
    sctx.cameraController.focusBody(id, mesh.position, mesh.userData.radiusKm * SCENE_SCALE);
  }

  /**
   * Store SPICE-computed spin angles so updateBodyRotations uses the
   * authoritative value instead of the approximate w0+nodeOffset formula.
   * @param {Record<string, number>} rotations  body_id → theta (radians)
   */
  function applyBodyRotations(rotations) {
    if (!rotations || typeof rotations !== "object") return;
    for (const [bodyId, theta] of Object.entries(rotations)) {
      const mesh = sctx.bodyMeshes[bodyId];
      if (mesh && typeof theta === "number" && Number.isFinite(theta)) {
        mesh.userData.spiceTheta0 = theta;
      }
    }
  }

  return {
    // Catalog
    setSceneBodyCatalog,
    getBodyDisplayName,
    getBodyRadiusKm,
    // Focus helpers
    upsertFocusOption,
    removeFocusOption,
    focusOnBody,
    focusReferenceBody,
    syncFrameFocus,
    resolveCr3bpSystemSpecFromUi,
    // Interpolation
    getTimeFraction,
    interpolateBodyPosition,
    interpolateBodyEclipticState,
    interpolateSpacecraftState,
    // Mesh lifecycle
    applyBodyRotations,
    applyBodyEphemeris,
    syncGroundStationMeshes,
    refreshSceneForCurrentTime,
    // Rotation & sizing
    updateBodyRotations,
    enforceMinPixelSize,
    positionStationsOnSurface,
    applyBodyPositionsAtTime,
  };
}
