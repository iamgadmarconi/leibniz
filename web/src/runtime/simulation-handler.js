/**
 * simulation-handler.js
 *
 * Handles incoming simulation results, body-ephemeris preview, and
 * the initial solar-system view.
 */

import { fetchEphemeris } from "../data/api-client.js";
import { mergeResolvedEpochs } from "../data/normalize.js";
import { TrajectoryRenderer } from "./scene/trajectory.js";
import { eclipticToScene, SCENE_SCALE, approxEpochToET } from "./scene-context.js";

function parseColor(css) {
  if (typeof css !== "string" || !css) return 0x44ffff;
  const hex = css.replace(/^#/, "");
  if (/^[0-9a-fA-F]{6}$/.test(hex)) return parseInt(hex, 16);
  return 0x44ffff;
}

export function initSimulationHandler(sctx, { bodyManager, getManeuversForScId, scIdByName, bodyClassifiers }) {

  const { isAsteroidBodyId, isCometBodyId, isGroundStationId } = bodyClassifiers;

  /** Tear down all current trajectory renderers. */
  function clearRenderers() {
    for (const tr of sctx.trajectoryRenderers) {
      tr.removeFromScene(sctx.scene);
      tr.dispose();
    }
    sctx.trajectoryRenderers = [];
  }

  /** Apply burn markers to a single renderer based on its spacecraft's maneuvers. */
  function applyBurnMarkers(tr) {
    if (!tr.scId) return;
    const maneuvers = getManeuversForScId(tr.scId);
    if (maneuvers.length === 0) return;
    const merged = mergeResolvedEpochs(maneuvers, tr.resolvedEpochs);
    tr.setManeuvers(merged, SCENE_SCALE, eclipticToScene);
  }

  async function handleSimulationResult(result, epoch, focusBodyId) {
    const { body_ephemeris, body_rotations, trajectories = [] } = result;

    clearRenderers();
    bodyManager.removeFocusOption("spacecraft");

    const firstTimes = trajectories[0]?.times;
    const firstStates = trajectories[0]?.states;
    sctx.setAnimationState({
      time: Array.isArray(firstTimes) && firstTimes.length > 0 ? firstTimes[0] : 0,
      times: Array.isArray(firstTimes) && firstTimes.length > 0 ? firstTimes : null,
      playing: false,
      epochET: approxEpochToET(epoch),
      epochStr: epoch || sctx.epochStr,
    });
    sctx.setTrajectoryData(firstStates, firstTimes);

    if (body_rotations) {
      bodyManager.applyBodyRotations(body_rotations);
    }

    if (body_ephemeris) {
      await bodyManager.applyBodyEphemeris(body_ephemeris, { immediate: true });
    }

    for (const t of trajectories) {
      if (!t.times || !t.states || t.states.length < 2) continue;

      const scName = t.name || "spacecraft";
      const color = parseColor(t.color);
      const tr = new TrajectoryRenderer();
      tr.scId = scIdByName(scName);
      tr.resolvedEpochs = t.resolved_maneuver_epochs ?? null;
      tr.setData(t.times, t.states, SCENE_SCALE, eclipticToScene, { color, bodyId: scName });

      applyBurnMarkers(tr);
      tr.addToScene(sctx.scene);
      sctx.trajectoryRenderers.push(tr);
    }

    bodyManager.refreshSceneForCurrentTime();

    if (focusBodyId === null) {
      sctx.cameraController.clearFocus();
      return;
    }

    const target = focusBodyId || "earth";
    const scMarker = sctx.trajectoryRenderers[0]?.marker;
    if (target === "spacecraft" && scMarker) {
      if (sctx.cameraController.currentFocus !== "spacecraft") {
        sctx.cameraController.focusBody("spacecraft", scMarker.position, 100 * SCENE_SCALE);
      }
      return;
    }
    const mesh = sctx.bodyMeshes[target];
    if (mesh) {
      if (sctx.cameraController.currentFocus !== target) {
        sctx.cameraController.focusBody(target, mesh.position, mesh.userData.radiusKm * SCENE_SCALE);
      }
    } else if (sctx.bodyMeshes.earth) {
      const earthMesh = sctx.bodyMeshes.earth;
      if (sctx.cameraController.currentFocus !== "earth") {
        sctx.cameraController.focusBody("earth", earthMesh.position, earthMesh.userData.radiusKm * SCENE_SCALE);
      }
    }
  }

  async function previewBodyEphemeris(bodyEphemeris, times, epoch = "") {
    sctx.setAnimationState({
      epochStr: epoch || sctx.epochStr,
      epochET: 0, // preview sample_times are absolute ET
      ...(Array.isArray(times) && times.length > 0
        ? { times, time: times[0], playing: false }
        : {}),
    });
    if (bodyEphemeris) {
      await bodyManager.applyBodyEphemeris(bodyEphemeris, { immediate: true });
    }
    bodyManager.refreshSceneForCurrentTime();
  }

  async function loadInitialView() {
    const allBodyNames = Object.keys(sctx.bodyCatalog);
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

      sctx.setAnimationState({ times: ephem.sample_times, epochStr: epoch, epochET: 0 });
      if (ephem.body_rotations) {
        bodyManager.applyBodyRotations(ephem.body_rotations);
      }
      await bodyManager.applyBodyEphemeris(bodyEphemeris);
      bodyManager.refreshSceneForCurrentTime();

      if (sctx.bodyMeshes.earth) {
        const mesh = sctx.bodyMeshes.earth;
        sctx.cameraController.focusBody("earth", mesh.position, mesh.userData.radiusKm * SCENE_SCALE);
      }
    } catch (e) {
    }
  }

  return {
    handleSimulationResult,
    previewBodyEphemeris,
    loadInitialView,
  };
}
