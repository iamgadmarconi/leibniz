/**
 * overlay-scene.js
 *
 * Manages overlay groups in the THREE.js scene: libration points,
 * CR3BP orbits/families/manifolds, transfer arcs, and MGADSM trajectories.
 */

import * as THREE from "three";
import { eclipticToScene, SCENE_SCALE } from "./scene-context.js";

// ── Module-level overlay state ──────────────────────────────────────────────

let librationPointGroup = null;
let librationPointIds = [];
const manifoldGroups = new Map();
const orbitFamilyGroups = new Map();
const orbitGroups = new Map();
const transferArcGroups = new Map();

// ── Internal helpers ────────────────────────────────────────────────────────

function disposeGroup(sctx, group) {
  if (!group) return;
  sctx.scene.remove(group);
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

// ── Public API factory ──────────────────────────────────────────────────────

/**
 * Initialise the overlay-scene module.  Captures `sctx` and returns an object
 * whose methods manage overlay groups in the scene.
 *
 * Also requires `upsertFocusOption` and `removeFocusOption` helpers from the
 * body-manager to maintain the focus-select dropdown when libration points are
 * added/removed.
 */
export function initOverlays(sctx, { upsertFocusOption, removeFocusOption }) {
  // ── Libration points ────────────────────────────────────────────────

  function clearLibrationPoints() {
    if (librationPointGroup) {
      sctx.scene.remove(librationPointGroup);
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

  function setLibrationPoints(points) {
    clearLibrationPoints();
    if (!Array.isArray(points) || points.length === 0) return;
    if (!sctx.scene) return;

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
    sctx.scene.add(librationPointGroup);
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

  // ── CR3BP manifolds ─────────────────────────────────────────────────

  function clearCr3bpManifold() {
    for (const group of manifoldGroups.values()) {
      disposeGroup(sctx, group);
    }
    manifoldGroups.clear();
  }

  function clearCr3bpManifoldOverlay(overlayId) {
    const key = String(overlayId || "");
    if (!manifoldGroups.has(key)) return;
    disposeGroup(sctx, manifoldGroups.get(key));
    manifoldGroups.delete(key);
  }

  function setCr3bpManifold(trajectories, overlayId = "default") {
    clearCr3bpManifoldOverlay(overlayId);
    if (!sctx.scene || !Array.isArray(trajectories) || trajectories.length === 0) return;
    const group = buildTrajectoryGroup("cr3bp-manifold", trajectories, 0x5ad7ff);
    sctx.scene.add(group);
    manifoldGroups.set(String(overlayId), group);
  }

  // ── CR3BP orbits ────────────────────────────────────────────────────

  function clearCr3bpOrbit() {
    for (const group of orbitGroups.values()) {
      disposeGroup(sctx, group);
    }
    orbitGroups.clear();
  }

  function clearCr3bpOrbitOverlay(overlayId) {
    const key = String(overlayId || "");
    if (!orbitGroups.has(key)) return;
    disposeGroup(sctx, orbitGroups.get(key));
    orbitGroups.delete(key);
  }

  function setCr3bpOrbit(states, overlayId = "default") {
    clearCr3bpOrbitOverlay(overlayId);
    if (!sctx.scene || !Array.isArray(states) || states.length < 2) return;
    const trajectory = { states_rot_km: states };
    const group = buildTrajectoryGroup("cr3bp-orbit", [trajectory], 0xffb347);
    sctx.scene.add(group);
    orbitGroups.set(String(overlayId), group);
  }

  // ── CR3BP orbit families ────────────────────────────────────────────

  function clearCr3bpOrbitFamily() {
    for (const group of orbitFamilyGroups.values()) {
      disposeGroup(sctx, group);
    }
    orbitFamilyGroups.clear();
  }

  function clearCr3bpOrbitFamilyOverlay(overlayId) {
    const key = String(overlayId || "");
    if (!orbitFamilyGroups.has(key)) return;
    disposeGroup(sctx, orbitFamilyGroups.get(key));
    orbitFamilyGroups.delete(key);
  }

  function setCr3bpOrbitFamily(trajectories, overlayId = "default") {
    clearCr3bpOrbitFamilyOverlay(overlayId);
    if (!sctx.scene || !Array.isArray(trajectories) || trajectories.length === 0) return;
    const group = buildTrajectoryGroup("cr3bp-family", trajectories, 0x9dff6a);
    sctx.scene.add(group);
    orbitFamilyGroups.set(String(overlayId), group);
  }

  // ── Transfer arcs ───────────────────────────────────────────────────

  function clearTransferArcs() {
    for (const group of transferArcGroups.values()) {
      disposeGroup(sctx, group);
    }
    transferArcGroups.clear();
  }

  function clearTransferArcOverlay(overlayId) {
    const key = String(overlayId || "");
    if (!transferArcGroups.has(key)) return;
    disposeGroup(sctx, transferArcGroups.get(key));
    transferArcGroups.delete(key);
  }

  function setTransferArc(states, overlayId = "default") {
    clearTransferArcOverlay(overlayId);
    if (!sctx.scene || !Array.isArray(states) || states.length < 2) return;
    const group = buildStateLineGroup("transfer-arc", states, 0xff9f43);
    if (!group) return;
    sctx.scene.add(group);
    transferArcGroups.set(String(overlayId), group);
  }

  function setMgadsmTrajectoryArc(payload, overlayId = "default") {
    clearTransferArcOverlay(overlayId);
    if (!sctx.scene || !payload) return;
    const group = buildMgadsmTrajectoryGroup(payload, overlayId);
    if (!group) return;
    sctx.scene.add(group);
    transferArcGroups.set(String(overlayId), group);
  }

  return {
    clearLibrationPoints,
    setLibrationPoints,
    getLibrationMarker,
    clearCr3bpManifold,
    clearCr3bpManifoldOverlay,
    setCr3bpManifold,
    clearCr3bpOrbit,
    clearCr3bpOrbitOverlay,
    setCr3bpOrbit,
    clearCr3bpOrbitFamily,
    clearCr3bpOrbitFamilyOverlay,
    setCr3bpOrbitFamily,
    clearTransferArcs,
    clearTransferArcOverlay,
    setTransferArc,
    setMgadsmTrajectoryArc,
  };
}
