import * as THREE from "three";

import { fetchBodies, fetchEphemeris, fetchReframe } from "./api.js";
import { createBodyMesh, MIN_PIXEL_SIZE, setGroundStationGeodata } from "./scene/bodies.js";
import { createScene, resizeRenderer } from "./scene/scene.js";
import { CameraController } from "./scene/camera.js";
import { sceneBodyColors } from "./scene/colors.js";
import { createOrbitLine, clearOrbitLines, updateOrbitTrails } from "./scene/orbits.js";
import { TrajectoryRenderer } from "./scene/trajectory.js";
import { HUD } from "./scene/hud.js";
import { createFrameVectorsOverlay } from "./scene/vectors.js";
import { getManeuvers, subscribe as subscribeManeuvers } from "../app/maneuver-state.js";
import { CR3BP_SYSTEMS } from "../app/constants.js";
import { getBodyDisplayName as getSharedBodyDisplayName } from "../features/simulation-form/body-systems.js";

const SCENE_SCALE = 1e-6;

export function eclipticToScene(x, y, z, scale) {
  return [x * scale, z * scale, -y * scale];
}

let renderer;
let scene;
let camera;
let sunLight;
let cameraController;
let hud;
let trajectoryRenderer;
let bodyMeshes = {};
let orbitLines = {};
let bodyCatalog = {};
let animTime = 0;
let animTimes = null;
let animPlaying = false;
let animSpeed = 1;
let lastFrameTimestampMs = null;
let bodyEphemerisData = null;
let scStates = null;
let epochStr = "";
// Approximate ET (seconds past J2000) that corresponds to animTime = 0.
// When animTimes are absolute ET values (preview mode) this is 0;
// when they are offsets from the simulation epoch this is the epoch's ET.
let animEpochET = 0;

const J2000_UNIX_MS = Date.UTC(2000, 0, 1, 12, 0, 0);
function approxEpochToET(epoch) {
  if (!epoch) return 0;
  const ms = new Date(epoch).getTime();
  if (Number.isNaN(ms)) return 0;
  return (ms - J2000_UNIX_MS) / 1000;
}
let onScrubberUpdate = null;
let sceneInitialized = false;
let sceneInitPromise = null;
let librationPointGroup = null;
let librationPointIds = [];
const manifoldGroups = new Map();
const orbitFamilyGroups = new Map();
const orbitGroups = new Map();
const transferArcGroups = new Map();
let frameVectorsData = null;
let frameReferenceBody = null;
let vectorsOverlay = null;

function isAsteroidBodyId(bodyId) {
  return /^ast_\d+$/i.test(String(bodyId || ""));
}

function isCometBodyId(bodyId) {
  return String(bodyId || "").startsWith("comet_");
}

function isGroundStationId(bodyId) {
  return String(bodyId || "").startsWith("gs_");
}

function getBodyDisplayName(bodyId) {
  if (!bodyId) return "";
  const catalog = bodyCatalog[bodyId];
  return getSharedBodyDisplayName(catalog || bodyId, Object.values(bodyCatalog));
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

function resolveCr3bpSystemSpecFromUi() {
  const centralBody = document.getElementById("centralBody");
  const systemId = String(centralBody?.value || "").toLowerCase();
  return CR3BP_SYSTEMS.find((spec) => spec.id === systemId) || null;
}

function getLibrationMarker(bodyId) {
  if (!librationPointGroup || !bodyId) return null;
  const normalized = String(bodyId).toUpperCase();
  for (const child of librationPointGroup.children) {
    if (String(child?.userData?.bodyId || "").toUpperCase() === normalized) {
      return child;
    }
  }
  return null;
}

export { setGroundStationGeodata };

export function setSceneBodyCatalog(bodies) {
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
    bodyCatalog = nextCatalog;
  }
}

async function initializeScene(root = document) {
  if (sceneInitialized) return true;

  const canvas = root.getElementById("solarCanvas");
  if (!canvas) return false;

  const sceneData = createScene(canvas);
  renderer = sceneData.renderer;
  scene = sceneData.scene;
  camera = sceneData.camera;
  sunLight = sceneData.sunLight;

  cameraController = new CameraController(camera, renderer.domElement, scene);

  const container = canvas.parentElement;
  container.style.position = "relative";
  hud = new HUD(container);

  trajectoryRenderer = new TrajectoryRenderer();

  vectorsOverlay = createFrameVectorsOverlay(eclipticToScene, SCENE_SCALE);
  scene.add(vectorsOverlay.group);

  const raycaster = new THREE.Raycaster();
  const mouse = new THREE.Vector2();

  renderer.domElement.addEventListener("dblclick", (event) => {
    const rect = renderer.domElement.getBoundingClientRect();
    mouse.x = ((event.clientX - rect.left) / rect.width) * 2 - 1;
    mouse.y = -((event.clientY - rect.top) / rect.height) * 2 + 1;
    raycaster.setFromCamera(mouse, camera);

    const targets = Object.values(bodyMeshes);
    if (trajectoryRenderer.marker) targets.push(trajectoryRenderer.marker);
    const hits = raycaster.intersectObjects(targets, true);
    if (hits.length > 0) {
      let obj = hits[0].object;
      while (obj && !obj.userData.bodyId && obj.parent) obj = obj.parent;
      const bodyId = obj?.userData?.bodyId || "spacecraft";
      const radius = (obj?.userData?.radiusKm || 100) * SCENE_SCALE;
      const pos = obj === trajectoryRenderer.marker
        ? trajectoryRenderer.marker.position
        : obj.position;
      cameraController.focusBody(bodyId, pos, radius);
      const focusSelect = document.getElementById("focusSelect");
      if (focusSelect && focusSelect.querySelector(`option[value="${bodyId}"]`)) {
        focusSelect.value = bodyId;
      }
    }
  });

  try {
    const bodies = await fetchBodies();
    setSceneBodyCatalog(bodies);
  } catch {
    // bodies endpoint may not be available yet
  }

  subscribeManeuvers(syncBurnMarkers);

  sceneInitialized = true;
  requestAnimationFrame(renderLoop);
  return true;
}

export function initScene(root = document) {
  if (sceneInitialized) {
    return Promise.resolve(true);
  }

  if (!sceneInitPromise) {
    sceneInitPromise = initializeScene(root).catch((error) => {
      sceneInitPromise = null;
      throw error;
    });
  }

  return sceneInitPromise.then((initialized) => {
    if (!initialized) {
      sceneInitPromise = null;
    }
    return initialized;
  });
}

function getTimeFraction(t) {
  if (!animTimes || animTimes.length === 0) return 0;
  if (t <= animTimes[0]) return 0;
  if (t >= animTimes[animTimes.length - 1]) return animTimes.length - 1;
  let lo = 0;
  let hi = animTimes.length - 1;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (animTimes[mid] <= t) lo = mid;
    else hi = mid;
  }
  return lo + (t - animTimes[lo]) / (animTimes[hi] - animTimes[lo]);
}

function interpolateBodyPosition(bodyId, t) {
  if (!bodyEphemerisData || !bodyEphemerisData[bodyId] || !animTimes) return null;
  const positions = bodyEphemerisData[bodyId];
  const times = animTimes;
  if (times.length === 0) return null;

  if (t <= times[0]) {
    const p = positions[0];
    return eclipticToScene(p[0], p[1], p[2], SCENE_SCALE);
  }
  if (t >= times[times.length - 1]) {
    const p = positions[positions.length - 1];
    return eclipticToScene(p[0], p[1], p[2], SCENE_SCALE);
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
  return eclipticToScene(x, y, z, SCENE_SCALE);
}

function interpolateBodyEclipticState(bodyId, t) {
  if (!bodyEphemerisData || !bodyEphemerisData[bodyId] || !animTimes) return null;
  const positions = bodyEphemerisData[bodyId];
  const times = animTimes;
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
  if (!scStates || !animTimes || animTimes.length === 0) return null;
  if (!Array.isArray(scStates) || scStates.length === 0) return null;
  if (scStates.length !== animTimes.length) return null;
  if (t <= animTimes[0]) return scStates[0];
  if (t >= animTimes[animTimes.length - 1]) return scStates[scStates.length - 1];
  let lo = 0;
  let hi = animTimes.length - 1;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (animTimes[mid] <= t) lo = mid;
    else hi = mid;
  }
  const frac = (t - animTimes[lo]) / (animTimes[hi] - animTimes[lo]);
  const a = scStates[lo];
  const b = scStates[hi];
  return a.map((v, i) => v + (b[i] - v) * frac);
}

function renderLoop(frameTimestampMs = 0) {
  requestAnimationFrame(renderLoop);

  const container = renderer.domElement.parentElement;
  resizeRenderer(renderer, camera, container);

  const frameDeltaSec = lastFrameTimestampMs == null
    ? 0
    : Math.min(Math.max((frameTimestampMs - lastFrameTimestampMs) / 1000, 0), MAX_FRAME_DELTA_SEC);
  lastFrameTimestampMs = frameTimestampMs;

  if (animPlaying && animTimes && animTimes.length > 1) {
    const startTime = animTimes[0];
    const endTime = animTimes[animTimes.length - 1];
    const span = endTime - startTime;
    if (span > 0 && frameDeltaSec > 0) {
      animTime += frameDeltaSec * animSpeed;
      if (animTime > endTime) {
        animTime = startTime + ((animTime - startTime) % span);
      }
    }

    trajectoryRenderer.setTime(animTime);

    for (const [id, mesh] of Object.entries(bodyMeshes)) {
      if (mesh.userData.isStation) continue; // positioned by positionStationsOnSurface
      const pos = interpolateBodyPosition(id, animTime);
      if (pos) mesh.position.set(pos[0], pos[1], pos[2]);
    }
    positionStationsOnSurface();

    updateOrbitTrails(orbitLines, getTimeFraction(animTime));

    if (onScrubberUpdate) onScrubberUpdate(animTime);
  }

  if (cameraController.currentFocus) {
    if (cameraController.currentFocus === "spacecraft" && trajectoryRenderer.marker) {
      cameraController.trackBody(trajectoryRenderer.marker.position);
    } else {
      const focusMesh = bodyMeshes[cameraController.currentFocus];
      if (focusMesh) {
        cameraController.trackBody(focusMesh.position);
      }
    }
  }

  cameraController.update();

  updateBodyRotations();

  const earthMesh = bodyMeshes["earth"];
  if (earthMesh?.userData.earthLOD) {
    earthMesh.userData.earthLOD.update(camera, earthMesh.matrixWorld);
  }

  enforceMinPixelSize();

  const bodyPositions = {};
  for (const [id, mesh] of Object.entries(bodyMeshes)) {
    bodyPositions[id] = mesh.position;
  }
  hud.updateLabels(bodyPositions, camera, renderer, { getDisplayName: getBodyDisplayName });

  const hudData = {
    epoch: epochStr,
    elapsed: animTimes ? animTime - animTimes[0] : 0,
    focusedBody: getBodyDisplayName(cameraController.currentFocus) || "—",
    bodyDistances: {},
  };

  if (cameraController.currentFocus) {
    const focusMesh = bodyMeshes[cameraController.currentFocus];
    if (focusMesh) {
      hudData.bodyDistances.sun = focusMesh.position.length() / SCENE_SCALE;
      if (trajectoryRenderer.marker) {
        hudData.bodyDistances._spacecraft =
          focusMesh.position.distanceTo(trajectoryRenderer.marker.position) / SCENE_SCALE;
      }
    }
  }

  const scState = interpolateSpacecraftState(animTime);
  if (scState && scState.length >= 6) {
    let relPos = [scState[0], scState[1], scState[2]];
    let relVel = [scState[3], scState[4], scState[5]];

    const focusedId = cameraController.currentFocus;
    if (focusedId && focusedId !== "spacecraft") {
      const bodyState = interpolateBodyEclipticState(focusedId, animTime);
      if (bodyState) {
        relPos = [relPos[0] - bodyState.pos[0], relPos[1] - bodyState.pos[1], relPos[2] - bodyState.pos[2]];
        relVel = [relVel[0] - bodyState.vel[0], relVel[1] - bodyState.vel[1], relVel[2] - bodyState.vel[2]];
      }
    }

    hudData.scPosition = relPos;
    hudData.scVelocity = relVel;
  }

  hud.update(hudData);

  if (vectorsOverlay) {
    const axesVisible = document.getElementById("frameAxesToggle")?.checked ?? false;
    vectorsOverlay.update(
      animTime,
      axesVisible ? frameVectorsData : null,
      animTimes,
      scStates,
      bodyMeshes ? Object.fromEntries(
        Object.entries(bodyMeshes).map(([id, m]) => [id, m.position])
      ) : {},
      frameReferenceBody,
      (id) => getBodyRadiusKm(id),
      SCENE_SCALE,
    );
  }

  renderer.render(scene, camera);
}

const TWO_PI = Math.PI * 2;
const IDLE_ROTATION_PERIOD = 120;
const CLOUD_SPEED_FACTOR = 1.1;
const MAX_FRAME_DELTA_SEC = 0.25;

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

function getBodyRadiusKm(bodyId) {
  const catalog = bodyCatalog[bodyId] || {};
  return catalog.radius_km || estimateRadius(bodyId);
}

function getBodyColor(bodyId) {
  if (sceneBodyColors[bodyId]) return sceneBodyColors[bodyId];
  if (isAsteroidBodyId(bodyId)) return 0x9a9a9a;
  if (isCometBodyId(bodyId)) return 0x88ddff;
  if (isGroundStationId(bodyId)) return 0xffc832;
  return 0x888888;
}

function syncBodyMesh(bodyId, positions) {
  const radiusKm = getBodyRadiusKm(bodyId);
  const color = getBodyColor(bodyId);
  let mesh = bodyMeshes[bodyId];

  if (mesh && mesh.userData.radiusKm !== radiusKm) {
    scene.remove(mesh);
    disposeMesh(mesh);
    delete bodyMeshes[bodyId];
    mesh = null;
  }

  if (!mesh) {
    mesh = createBodyMesh(bodyId, radiusKm, color, SCENE_SCALE);
    setMeshPositionFromPositions(mesh, positions, 0);
    scene.add(mesh);
    bodyMeshes[bodyId] = mesh;
  }

  return mesh;
}

const _upVec = new THREE.Vector3(0, 1, 0);
const _dirVec = new THREE.Vector3();
const _quatAlign = new THREE.Quaternion();
const _stationLocal = new THREE.Vector3();

/**
 * Position ground-station markers on the parent body's surface using their
 * geographic coordinates.  The station is placed in the parent mesh's LOCAL
 * frame so it automatically follows the texture rotation and obliquity tilt,
 * eliminating any frame-mismatch with SPICE ephemeris data.
 */
function positionStationsOnSurface() {
  for (const [, mesh] of Object.entries(bodyMeshes)) {
    if (!mesh.userData.isStation) continue;
    const parentMesh = bodyMeshes[mesh.userData.parentBody];
    if (!parentMesh) continue;
    const lat = mesh.userData.latRad;
    const lon = mesh.userData.lonRad;
    if (lat == null || lon == null) continue;

    // Compute local-frame position on the unit sphere using the same UV
    // convention as Three.js SphereGeometry:
    //   u = (lonDeg + 180) / 360,  v = (90 - latDeg) / 180
    //   x = -cos(u·2π)·sin(v·π),  y = cos(v·π),  z = sin(u·2π)·sin(v·π)
    const u = (lon + Math.PI) / (2 * Math.PI);
    const v = (Math.PI / 2 - lat) / Math.PI;
    const sinV = Math.sin(v * Math.PI);
    _stationLocal.set(
      -Math.cos(u * 2 * Math.PI) * sinV,
      Math.cos(v * Math.PI),
      Math.sin(u * 2 * Math.PI) * sinV,
    );

    // Scale by Earth's scene radius and apply the parent mesh's full world
    // transform (position + obliquity + daily rotation + enforceMinPixelSize).
    const R = parentMesh.userData.radiusKm * SCENE_SCALE;
    _stationLocal.multiplyScalar(R);
    parentMesh.updateMatrixWorld(true);
    _stationLocal.applyMatrix4(parentMesh.matrixWorld);
    mesh.position.copy(_stationLocal);

    // Orient the marker to point outward from the parent body's center.
    _dirVec.copy(mesh.position).sub(parentMesh.position).normalize();
    _quatAlign.setFromUnitVectors(_upVec, _dirVec);
    mesh.quaternion.copy(_quatAlign);
  }
}

function applyBodyPositionsAtTime(t = animTime) {
  if (!bodyEphemerisData) return;

  if (!animTimes || animTimes.length === 0) {
    for (const [bodyId, mesh] of Object.entries(bodyMeshes)) {
      if (mesh.userData.isStation) continue; // positioned by positionStationsOnSurface
      setMeshPositionFromPositions(mesh, bodyEphemerisData[bodyId], 0);
    }
    positionStationsOnSurface();
    return;
  }

  for (const [bodyId, mesh] of Object.entries(bodyMeshes)) {
    if (mesh.userData.isStation) continue; // positioned by positionStationsOnSurface
    const pos = interpolateBodyPosition(bodyId, t);
    if (pos) mesh.position.set(pos[0], pos[1], pos[2]);
  }
  positionStationsOnSurface();
}

function refreshSunLightPosition(t = animTime) {
  const sunPos = interpolateBodyPosition("sun", t);
  if (sunPos && sunLight) {
    sunLight.position.set(sunPos[0], sunPos[1], sunPos[2]);
  }
}

function refreshSceneForCurrentTime() {
  applyBodyPositionsAtTime(animTime);
  if (animTimes && animTimes.length > 0) {
    updateOrbitTrails(orbitLines, getTimeFraction(animTime));
  }
  trajectoryRenderer.setTime(animTime);
  refreshSunLightPosition(animTime);
}

function focusReferenceBody(referenceBody) {
  const refMesh = bodyMeshes[referenceBody];
  if (refMesh) {
    cameraController.focusBody(referenceBody, refMesh.position, refMesh.userData.radiusKm * SCENE_SCALE);
  }
}

function syncFrameFocus(referenceBody) {
  const currentFocus = cameraController.currentFocus;
  if (!currentFocus) {
    focusReferenceBody(referenceBody);
    return;
  }
  if (currentFocus === "spacecraft") {
    if (!trajectoryRenderer.marker) {
      focusReferenceBody(referenceBody);
    }
    return;
  }
  if (!bodyMeshes[currentFocus]) {
    focusReferenceBody(referenceBody);
  }
}

function nextFrame() {
  return new Promise((resolve) => {
    requestAnimationFrame(resolve);
  });
}

async function applyBodyEphemeris(bodyEphemeris) {
  if (!bodyEphemeris) return;
  bodyEphemerisData = bodyEphemeris;
  const nextBodyIds = new Set(Object.keys(bodyEphemeris));
  const removedBodyIds = [];
  for (const [bodyId, mesh] of Object.entries(bodyMeshes)) {
    if (nextBodyIds.has(bodyId)) continue;
    scene.remove(mesh);
    disposeMesh(mesh);
    delete bodyMeshes[bodyId];
    removedBodyIds.push(bodyId);
  }
  if (removedBodyIds.length > 0) hud.removeLabels(removedBodyIds);

  const entries = Object.entries(bodyEphemeris);
  const BODY_BATCH = 1;
  for (let i = 0; i < entries.length; i += BODY_BATCH) {
    const batch = entries.slice(i, i + BODY_BATCH);
    for (const [bodyId, positions] of batch) {
      syncBodyMesh(bodyId, positions);
    }
    await nextFrame();
  }

  clearOrbitLines(scene, orbitLines);
  orbitLines = {};
  const ORBIT_BATCH = 1;
  for (let i = 0; i < entries.length; i += ORBIT_BATCH) {
    const batch = entries.slice(i, i + ORBIT_BATCH);
    for (const [bodyId, positions] of batch) {
      const line = createOrbitLine(scene, bodyId, positions, SCENE_SCALE, eclipticToScene);
      if (line) orbitLines[bodyId] = line;
    }
    await nextFrame();
  }
}

/**
 * Compute the frame's rotation angle in the ecliptic plane from frame_xyz
 * basis vectors.  For rotating frames (LVLH, orbital-rotating, etc.) this is
 * the angle of the frame X-axis, which must be subtracted from the sidereal
 * body spin so that body surface textures rotate correctly in the co-rotating
 * frame.  Returns 0 for inertial frames (X = [1,0,0]).
 */
function getFrameRotationOffset() {
  if (!frameVectorsData?.frame_xyz || !animTimes || animTimes.length < 2) return 0;
  const xyz = frameVectorsData.frame_xyz;
  if (!xyz || xyz.length < 2) return 0;
  let lo = 0;
  for (let i = 1; i < animTimes.length; i++) {
    if (animTimes[i] > animTime) break;
    lo = i;
  }
  const loC = Math.min(lo, xyz.length - 1);
  const hiC = Math.min(lo + 1, xyz.length - 1);
  const loT = Math.min(lo, animTimes.length - 1);
  const hiT = Math.min(lo + 1, animTimes.length - 1);
  const dt = animTimes[hiT] - animTimes[loT];
  const f = dt > 0 ? Math.max(0, Math.min(1, (animTime - animTimes[loT]) / dt)) : 0;
  const xLo = xyz[loC]?.[0];
  const xHi = xyz[hiC]?.[0];
  if (!xLo || !xHi) return 0;
  const xX = xLo[0] * (1 - f) + xHi[0] * f;
  const xY = xLo[1] * (1 - f) + xHi[1] * f;
  return Math.atan2(xY, xX);
}

function updateBodyRotations() {
  const isBodyFixed = frameVectorsData?.frame_type === "body_fixed_rotating";
  const frameRotOffset = getFrameRotationOffset();
  for (const mesh of Object.values(bodyMeshes)) {
    if (mesh.userData.isStation) continue;
    const period = mesh.userData.rotationPeriodSec;
    if (!period) continue;

    // In body-fixed rotating frame the reference body is stationary: the
    // coordinate system IS the body-fixed frame, so no obliquity tilt and
    // no spin are needed.  The old atan2-projection offset introduced a
    // slow oscillation because it projected a 3-D cone onto the ecliptic
    // plane — skip that entirely for the reference body.
    if (isBodyFixed && mesh.userData.bodyId === frameReferenceBody) {
      mesh.rotation.x = 0;
      mesh.rotation.y = 0;
      for (const child of mesh.children) {
        if (child.userData?.isCloudLayer) {
          child.rotation.y = 0;
        }
      }
      continue;
    }

    // Restore obliquity that may have been zeroed when this body was the
    // reference body in a previous body-fixed frame.
    if (mesh.userData.obliquityRad != null) {
      mesh.rotation.x = mesh.userData.obliquityRad;
    }

    const w0 = mesh.userData.primeMeridianRad || 0;
    let theta;
    if (animTimes && animTimes.length > 0) {
      // animEpochET + animTime gives the true ET (seconds past J2000).
      // This matches the IAU rotation model: W = W₀ + rate × d.
      const currentET = animEpochET + animTime;
      theta = w0 + (currentET / period) * TWO_PI - frameRotOffset;
    } else {
      theta = (performance.now() / 1000 / IDLE_ROTATION_PERIOD) * TWO_PI;
    }
    mesh.rotation.y = theta;
    for (const child of mesh.children) {
      if (child.userData?.isCloudLayer) {
        child.rotation.y = theta * (CLOUD_SPEED_FACTOR - 1);
      }
    }
  }
}

function enforceMinPixelSize() {
  const halfHeight = Math.tan(THREE.MathUtils.degToRad(camera.fov / 2));
  const canvasHeight = renderer.domElement.height;

  for (const [bodyId, mesh] of Object.entries(bodyMeshes)) {
    const dist = camera.position.distanceTo(mesh.position);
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

  trajectoryRenderer.scaleToCamera(camera, renderer.domElement.height);
}

let lastResolvedEpochs = null;

function mergeResolvedEpochs(maneuvers, resolvedEpochs) {
  if (!resolvedEpochs) return maneuvers;
  return maneuvers.map((m, i) => {
    if (m.trigger_type === "event" && resolvedEpochs[i] != null && isFinite(resolvedEpochs[i])) {
      return { ...m, epoch: resolvedEpochs[i] };
    }
    return m;
  });
}

function syncBurnMarkers() {
  if (!trajectoryRenderer?.times || !trajectoryRenderer?.positions) return;
  if (trajectoryRenderer.burnMarkers) {
    scene.remove(trajectoryRenderer.burnMarkers);
  }
  const maneuvers = mergeResolvedEpochs(getManeuvers(), lastResolvedEpochs);
  trajectoryRenderer.setManeuvers(maneuvers, SCENE_SCALE, eclipticToScene);
  if (trajectoryRenderer.burnMarkers) {
    scene.add(trajectoryRenderer.burnMarkers);
    // Update visibility for current playback time
    if (typeof animTime === "number") {
      trajectoryRenderer.setTime(animTime);
    }
  }
}

export async function handleSimulationResult(result, epoch, focusBodyId) {
  const { body_ephemeris, times, states } = result;

  trajectoryRenderer.removeFromScene(scene);
  trajectoryRenderer.dispose();
  scStates = null;
  removeFocusOption("spacecraft");

  if (epoch) epochStr = epoch;
  animEpochET = approxEpochToET(epoch);
  if (Array.isArray(times) && times.length > 0) {
    animTimes = times;
    animTime = times[0];
    animPlaying = false;
  } else {
    animTimes = null;
    animTime = 0;
    animPlaying = false;
  }

  if (Array.isArray(states) && states.length > 0) scStates = states;

  if (body_ephemeris) {
    await applyBodyEphemeris(body_ephemeris);
  }

  if (times && states && states.length >= 2) {
    trajectoryRenderer.setData(times, states, SCENE_SCALE, eclipticToScene);
    const maneuvers = getManeuvers();
    if (maneuvers.length > 0) {
      lastResolvedEpochs = result.resolved_maneuver_epochs || null;
      const renderedManeuvers = mergeResolvedEpochs(maneuvers, lastResolvedEpochs);
      trajectoryRenderer.setManeuvers(renderedManeuvers, SCENE_SCALE, eclipticToScene);
    }
    trajectoryRenderer.addToScene(scene);
  }

  refreshSceneForCurrentTime();

  if (focusBodyId === null) {
    cameraController.clearFocus();
    return;
  }

  const target = focusBodyId || "earth";
  if (target === "spacecraft" && trajectoryRenderer.marker) {
    if (cameraController.currentFocus !== "spacecraft") {
      cameraController.focusBody("spacecraft", trajectoryRenderer.marker.position, 100 * SCENE_SCALE);
    }
    return;
  }
  const mesh = bodyMeshes[target];
  if (mesh) {
    if (cameraController.currentFocus !== target) {
      cameraController.focusBody(target, mesh.position, mesh.userData.radiusKm * SCENE_SCALE);
    }
  } else if (bodyMeshes.earth) {
    const earthMesh = bodyMeshes.earth;
    if (cameraController.currentFocus !== "earth") {
      cameraController.focusBody("earth", earthMesh.position, earthMesh.userData.radiusKm * SCENE_SCALE);
    }
  }
}

export async function previewBodyEphemeris(bodyEphemeris, times, epoch = "") {
  if (epoch) epochStr = epoch;
  animEpochET = 0; // preview sample_times are absolute ET
  if (bodyEphemeris) {
    await applyBodyEphemeris(bodyEphemeris);
  }
  if (Array.isArray(times) && times.length > 0) {
    animTimes = times;
    animTime = times[0];
    animPlaying = false;
  }
  refreshSceneForCurrentTime();
}

export async function loadInitialView() {
  const allBodyNames = Object.keys(bodyCatalog);
  if (allBodyNames.length === 0) return;
  const bodyNames = allBodyNames.filter((id) => !isAsteroidBodyId(id) && !isCometBodyId(id) && !isGroundStationId(id));

  try {
    const epochEl = document.getElementById("epochInput");
    const epoch = (epochEl && epochEl.value) || new Date().toISOString().slice(0, 19);
    const ephem = await fetchEphemeris({
      bodies: bodyNames,
      epoch,
      t0_offset: 0,
      tf_offset: 31557600,
      n_samples: 1000,
    });

    if (!ephem || !ephem.bodies) return;

    const bodyEphemeris = {};
    for (const [name, data] of Object.entries(ephem.bodies)) {
      bodyEphemeris[name] = data.positions;
    }

    animTimes = ephem.sample_times;
    epochStr = epoch;
    animEpochET = 0; // sample_times are absolute ET
    await applyBodyEphemeris(bodyEphemeris);
    refreshSceneForCurrentTime();

    if (bodyMeshes.earth) {
      const mesh = bodyMeshes.earth;
      cameraController.focusBody("earth", mesh.position, mesh.userData.radiusKm * SCENE_SCALE);
    }
  } catch (e) {
    console.warn("Could not load initial solar system view:", e);
  }
}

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

export function setAnimationTime(t) {
  animTime = t;
  refreshSceneForCurrentTime();
}

export function setAnimationPlaying(playing) {
  animPlaying = playing;
  lastFrameTimestampMs = null;
}

export function setAnimationSpeed(speed) {
  animSpeed = speed;
}

export function setScrubberCallback(cb) {
  onScrubberUpdate = cb;
}

export function focusOnBody(bodyName) {
  const id = String(bodyName || "");
  if (id === "spacecraft") {
    if (!trajectoryRenderer.marker) return;
    cameraController.focusBody("spacecraft", trajectoryRenderer.marker.position, 100 * SCENE_SCALE);
    return;
  }

  if (id === "barycenter") {
    cameraController.focusBody("barycenter", new THREE.Vector3(0, 0, 0), 200 * SCENE_SCALE);
    return;
  }

  if (id === "primary" || id === "secondary") {
    const spec = resolveCr3bpSystemSpecFromUi();
    const mappedId = spec ? spec[id] : null;
    if (mappedId && bodyMeshes[mappedId]) {
      const mesh = bodyMeshes[mappedId];
      cameraController.focusBody(mappedId, mesh.position, mesh.userData.radiusKm * SCENE_SCALE);
    }
    return;
  }

  const lPointMarker = getLibrationMarker(id);
  if (lPointMarker) {
    cameraController.focusBody(
      String(lPointMarker.userData.bodyId || id),
      lPointMarker.position,
      (lPointMarker.userData.radiusKm || 5000) * SCENE_SCALE,
    );
    return;
  }

  const mesh = bodyMeshes[id];
  if (!mesh) return;
  cameraController.focusBody(id, mesh.position, mesh.userData.radiusKm * SCENE_SCALE);
}

export function hasTrajectory() {
  return trajectoryRenderer.marker != null;
}

export function getHUD() {
  return hud;
}

export function clearLibrationPoints() {
  if (librationPointGroup) {
    scene.remove(librationPointGroup);
    librationPointGroup.children.forEach((child) => {
      if (child.geometry) child.geometry.dispose();
      if (child.material) child.material.dispose();
    });
    librationPointGroup = null;
  }
  for (const id of librationPointIds) {
    removeFocusOption(id);
  }
  librationPointIds = [];
}

function disposeGroup(group) {
  if (!group) return;
  scene.remove(group);
  group.children.forEach((child) => {
    if (child.geometry) child.geometry.dispose();
    if (child.material) child.material.dispose();
  });
}

function buildTrajectoryGroup(name, trajectories, color) {
  const group = new THREE.Group();
  group.name = name;
  const material = new THREE.LineBasicMaterial({ color });
  for (const trajectory of trajectories || []) {
    const states = Array.isArray(trajectory?.states_rot_km) ? trajectory.states_rot_km : [];
    if (states.length < 2) continue;
    const points = [];
    for (const state of states) {
      if (!Array.isArray(state) || state.length < 3) continue;
      const [x, y, z] = state;
      if (![x, y, z].every((v) => Number.isFinite(v))) continue;
      const [sx, sy, sz] = eclipticToScene(x, y, z, SCENE_SCALE);
      points.push(new THREE.Vector3(sx, sy, sz));
    }
    if (points.length < 2) continue;
    const geometry = new THREE.BufferGeometry().setFromPoints(points);
    const line = new THREE.Line(geometry, material.clone());
    group.add(line);
  }
  return group;
}

function buildStateLineGroup(name, states, color) {
  const points = [];
  for (const state of states || []) {
    if (!Array.isArray(state) || state.length < 3) continue;
    const [x, y, z] = state;
    if (![x, y, z].every((v) => Number.isFinite(v))) continue;
    const [sx, sy, sz] = eclipticToScene(x, y, z, SCENE_SCALE);
    points.push(new THREE.Vector3(sx, sy, sz));
  }
  if (points.length < 2) return null;
  const geometry = new THREE.BufferGeometry().setFromPoints(points);
  const material = new THREE.LineBasicMaterial({ color });
  const group = new THREE.Group();
  group.name = name;
  group.add(new THREE.Line(geometry, material));
  return group;
}

/** Distinct colors for MGADSM legs (hex). */
const MGADSM_LEG_COLORS = [
  0xe4b8c6, 0xdd99bb, 0xac7595, 0x7b506f, 0x4d3554, 0x1f1a38,
];

function stateToScenePoint(state) {
  if (!Array.isArray(state) || state.length < 3) return null;
  const [x, y, z] = state;
  if (![x, y, z].every((v) => Number.isFinite(v))) return null;
  const [sx, sy, sz] = eclipticToScene(x, y, z, SCENE_SCALE);
  return new THREE.Vector3(sx, sy, sz);
}

function buildMgadsmTrajectoryGroup(payload, overlayId) {
  const states = Array.isArray(payload?.states) ? payload.states : [];
  const times = Array.isArray(payload?.times) ? payload.times : [];
  const legs = Array.isArray(payload?.solution?.legs) ? payload.solution.legs : payload?.legs || [];
  const launchEpochEt = Number(payload?.solution?.launch_epoch_et ?? payload?.launch_epoch_et ?? 0);

  if (states.length < 2) return null;

  const group = new THREE.Group();
  group.name = "mgadsm-trajectory";

  if (legs.length === 0) {
    const lineGroup = buildStateLineGroup("mgadsm-trajectory", states, MGADSM_LEG_COLORS[0]);
    if (lineGroup) group.add(lineGroup);
    return group;
  }

  const launchOffset = launchEpochEt;
  const legBoundaries = legs.map((leg) => ({
    start: Number(leg.departure_epoch_et ?? leg.departure_epoch ?? 0) - launchOffset,
    dsm: Number(leg.dsm_epoch_et ?? leg.dsm_epoch ?? 0) - launchOffset,
    end: Number(leg.arrival_epoch_et ?? leg.arrival_epoch ?? 0) - launchOffset,
  }));

  let legIdx = 0;
  let legPoints = [];
  const tol = 1e-6;

  for (let i = 0; i < times.length; i++) {
    const t = Number(times[i]);
    const state = states[i];
    if (!state) continue;

    while (legIdx < legBoundaries.length && t > legBoundaries[legIdx].end + tol) {
      if (legPoints.length >= 2) {
        const geometry = new THREE.BufferGeometry().setFromPoints(legPoints);
        const color = MGADSM_LEG_COLORS[legIdx % MGADSM_LEG_COLORS.length];
        group.add(new THREE.Line(geometry, new THREE.LineBasicMaterial({ color })));
      }
      legPoints = [];
      legIdx++;
    }

    if (legIdx >= legBoundaries.length) break;

    const pt = stateToScenePoint(state);
    if (pt) legPoints.push(pt);
  }
  if (legPoints.length >= 2) {
    const geometry = new THREE.BufferGeometry().setFromPoints(legPoints);
    const color = MGADSM_LEG_COLORS[legIdx % MGADSM_LEG_COLORS.length];
    group.add(new THREE.Line(geometry, new THREE.LineBasicMaterial({ color })));
  }

  const markerGeom = new THREE.SphereGeometry(0.008, 12, 10);

  const departureState = states[0];
  if (departureState) {
    const pt = stateToScenePoint(departureState);
    if (pt) {
      const m = new THREE.Mesh(markerGeom.clone(), new THREE.MeshBasicMaterial({ color: 0x00ff88 }));
      m.position.copy(pt);
      m.userData.label = "Departure";
      group.add(m);
    }
  }

  for (let i = 0; i < legs.length; i++) {
    const leg = legs[i];
    const dsmState = leg.dsm_state_post || leg.dsm_state_pre;
    if (Array.isArray(dsmState) && dsmState.length >= 3) {
      const dsmEpoch = Number(leg.dsm_epoch_et ?? leg.dsm_epoch ?? 0) - launchOffset;
      const depEpoch = Number(leg.departure_epoch_et ?? leg.departure_epoch ?? 0) - launchOffset;
      if (Math.abs(dsmEpoch - depEpoch) > 1) {
        const pt = stateToScenePoint(dsmState);
        if (pt) {
          const m = new THREE.Mesh(markerGeom.clone(), new THREE.MeshBasicMaterial({ color: 0xffaa00 }));
          m.position.copy(pt);
          m.userData.label = `DSM ${i + 1}`;
          group.add(m);
        }
      }
    }
    if (i < legs.length - 1) {
      const arrState = leg.arrival_state;
      if (Array.isArray(arrState) && arrState.length >= 3) {
        const pt = stateToScenePoint(arrState);
        if (pt) {
          const m = new THREE.Mesh(markerGeom.clone(), new THREE.MeshBasicMaterial({ color: 0xaa66ff }));
          m.position.copy(pt);
          m.userData.label = leg.arrival_body || `Flyby ${i + 1}`;
          group.add(m);
        }
      }
    }
  }

  const arrivalState = states[states.length - 1];
  if (arrivalState) {
    const pt = stateToScenePoint(arrivalState);
    if (pt) {
      const m = new THREE.Mesh(markerGeom.clone(), new THREE.MeshBasicMaterial({ color: 0xff4466 }));
      m.position.copy(pt);
      m.userData.label = "Arrival";
      group.add(m);
    }
  }

  markerGeom.dispose();
  return group;
}

export function clearCr3bpManifold() {
  for (const group of manifoldGroups.values()) {
    disposeGroup(group);
  }
  manifoldGroups.clear();
}

export function clearCr3bpManifoldOverlay(overlayId) {
  const key = String(overlayId || "");
  if (!manifoldGroups.has(key)) return;
  disposeGroup(manifoldGroups.get(key));
  manifoldGroups.delete(key);
}

export function setCr3bpManifold(trajectories, overlayId = "default") {
  clearCr3bpManifoldOverlay(overlayId);
  if (!scene || !Array.isArray(trajectories) || trajectories.length === 0) return;
  const group = buildTrajectoryGroup("cr3bp-manifold", trajectories, 0x5ad7ff);
  scene.add(group);
  manifoldGroups.set(String(overlayId), group);
}

export function clearCr3bpOrbitFamily() {
  for (const group of orbitFamilyGroups.values()) {
    disposeGroup(group);
  }
  orbitFamilyGroups.clear();
}

export function clearCr3bpOrbit() {
  for (const group of orbitGroups.values()) {
    disposeGroup(group);
  }
  orbitGroups.clear();
}

export function clearTransferArcs() {
  for (const group of transferArcGroups.values()) {
    disposeGroup(group);
  }
  transferArcGroups.clear();
}

export function clearCr3bpOrbitOverlay(overlayId) {
  const key = String(overlayId || "");
  if (!orbitGroups.has(key)) return;
  disposeGroup(orbitGroups.get(key));
  orbitGroups.delete(key);
}

export function clearTransferArcOverlay(overlayId) {
  const key = String(overlayId || "");
  if (!transferArcGroups.has(key)) return;
  disposeGroup(transferArcGroups.get(key));
  transferArcGroups.delete(key);
}

export function setCr3bpOrbit(states, overlayId = "default") {
  clearCr3bpOrbitOverlay(overlayId);
  if (!scene || !Array.isArray(states) || states.length < 2) return;
  const trajectory = { states_rot_km: states };
  const group = buildTrajectoryGroup("cr3bp-orbit", [trajectory], 0xffb347);
  scene.add(group);
  orbitGroups.set(String(overlayId), group);
}

export function setTransferArc(states, overlayId = "default") {
  clearTransferArcOverlay(overlayId);
  if (!scene || !Array.isArray(states) || states.length < 2) return;
  const group = buildStateLineGroup("transfer-arc", states, 0xff9f43);
  if (!group) return;
  scene.add(group);
  transferArcGroups.set(String(overlayId), group);
}

export function setMgadsmTrajectoryArc(payload, overlayId = "default") {
  clearTransferArcOverlay(overlayId);
  if (!scene || !payload) return;
  const group = buildMgadsmTrajectoryGroup(payload, overlayId);
  if (!group) return;
  scene.add(group);
  transferArcGroups.set(String(overlayId), group);
}

export function clearCr3bpOrbitFamilyOverlay(overlayId) {
  const key = String(overlayId || "");
  if (!orbitFamilyGroups.has(key)) return;
  disposeGroup(orbitFamilyGroups.get(key));
  orbitFamilyGroups.delete(key);
}

export function setCr3bpOrbitFamily(trajectories, overlayId = "default") {
  clearCr3bpOrbitFamilyOverlay(overlayId);
  if (!scene || !Array.isArray(trajectories) || trajectories.length === 0) return;
  const group = buildTrajectoryGroup("cr3bp-family", trajectories, 0x9dff6a);
  scene.add(group);
  orbitFamilyGroups.set(String(overlayId), group);
}

export function setLibrationPoints(points) {
  clearLibrationPoints();
  if (!Array.isArray(points) || points.length === 0) return;
  if (!scene) return;

  librationPointGroup = new THREE.Group();
  librationPointGroup.name = "libration-points";
  const markerGeometry = new THREE.SphereGeometry(0.005, 16, 12);

  for (const point of points) {
    if (!point || !Array.isArray(point.position_rot_km) || point.position_rot_km.length < 3) continue;
    const [x, y, z] = point.position_rot_km;
    if (![x, y, z].every((v) => Number.isFinite(v))) continue;
    const [sx, sy, sz] = eclipticToScene(x, y, z, SCENE_SCALE);
    const markerMaterial = new THREE.MeshBasicMaterial({ color: 0xff66aa });
    const marker = new THREE.Mesh(markerGeometry, markerMaterial);
    const bodyId = String(point.id || "");
    marker.userData.bodyId = bodyId;
    marker.userData.radiusKm = 5000;
    marker.position.set(sx, sy, sz);
    librationPointGroup.add(marker);
    if (bodyId) {
      librationPointIds.push(bodyId);
      upsertFocusOption(bodyId);
    }
  }
  scene.add(librationPointGroup);
}

export async function setReferenceFrame(frameType, referenceBody) {
  try {
    let frameParams = {};
    if (frameType === "cr3bp_rotating") {
      const systemSpec = resolveCr3bpSystemSpecFromUi();
      if (!systemSpec?.primary || !systemSpec?.secondary) {
        throw new Error("CR3BP rotating frame requires a valid primary/secondary system selection.");
      }
      frameParams = {
        primary_body: systemSpec.primary,
        secondary_body: systemSpec.secondary,
      };
    }
    const data = await fetchReframe(frameType, referenceBody, frameParams);
    if (!data || !data.body_ephemeris) return null;

    frameVectorsData = data.frame_vectors ?? null;
    frameReferenceBody = referenceBody;

    await applyBodyEphemeris(data.body_ephemeris);

    if (
      Array.isArray(data.trajectory_states)
      && data.trajectory_states.length > 0
      && Array.isArray(data.trajectory_times)
      && data.trajectory_times.length === data.trajectory_states.length
    ) {
      scStates = data.trajectory_states;
      animTimes = data.trajectory_times;
      // trajectory_times are offsets from epoch, so restore the epoch ET
      animEpochET = approxEpochToET(epochStr);
      trajectoryRenderer.rebuildVertices(data.trajectory_states, SCENE_SCALE, eclipticToScene);
      if (trajectoryRenderer.burnMarkers) {
        scene.remove(trajectoryRenderer.burnMarkers);
      }
      const maneuvers = mergeResolvedEpochs(getManeuvers(), lastResolvedEpochs);
      if (maneuvers.length > 0) {
        trajectoryRenderer.setManeuvers(maneuvers, SCENE_SCALE, eclipticToScene);
        if (trajectoryRenderer.burnMarkers) {
          scene.add(trajectoryRenderer.burnMarkers);
        }
      }
    } else {
      scStates = null;
    }

    refreshSceneForCurrentTime();
    syncFrameFocus(referenceBody);
    return data;
  } catch (e) {
    console.warn("Failed to switch reference frame:", e);
    return null;
  }
}
