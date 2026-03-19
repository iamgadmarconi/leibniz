/**
 * simulation-handler.js
 *
 * Handles incoming simulation results, body-ephemeris preview, and
 * the initial solar-system view.
 */

import { fetchEphemeris } from "./api.js";
import { getManeuvers } from "../app/maneuver-state.js";
import { isAsteroidBodyId, isCometBodyId, isGroundStationId } from "../features/simulation-form/body-systems.js";
import { eclipticToScene, SCENE_SCALE, approxEpochToET } from "./scene-context.js";

export function initSimulationHandler(sctx, { bodyManager }) {

  function mergeResolvedEpochs(maneuvers, resolvedEpochs) {
    if (!resolvedEpochs) return maneuvers;
    return maneuvers.map((m, i) => {
      if (m.trigger_type === "event" && resolvedEpochs[i] != null && isFinite(resolvedEpochs[i])) {
        return { ...m, epoch: resolvedEpochs[i] };
      }
      return m;
    });
  }

  async function handleSimulationResult(result, epoch, focusBodyId) {
    const { body_ephemeris, times, states } = result;

    sctx.trajectoryRenderer.removeFromScene(sctx.scene);
    sctx.trajectoryRenderer.dispose();
    bodyManager.removeFocusOption("spacecraft");

    sctx.setAnimationState({
      time: Array.isArray(times) && times.length > 0 ? times[0] : 0,
      times: Array.isArray(times) && times.length > 0 ? times : null,
      playing: false,
      epochET: approxEpochToET(epoch),
      epochStr: epoch || sctx.epochStr,
    });
    sctx.setTrajectoryData(states, times);

    if (body_ephemeris) {
      await bodyManager.applyBodyEphemeris(body_ephemeris);
    }

    if (times && states && states.length >= 2) {
      sctx.trajectoryRenderer.setData(times, states, SCENE_SCALE, eclipticToScene);
      const maneuvers = getManeuvers();
      if (maneuvers.length > 0) {
        sctx.setResolvedEpochs(result.resolved_maneuver_epochs);
        const renderedManeuvers = mergeResolvedEpochs(maneuvers, sctx.lastResolvedEpochs);
        sctx.trajectoryRenderer.setManeuvers(renderedManeuvers, SCENE_SCALE, eclipticToScene);
      }
      sctx.trajectoryRenderer.addToScene(sctx.scene);
    }

    bodyManager.refreshSceneForCurrentTime();

    if (focusBodyId === null) {
      sctx.cameraController.clearFocus();
      return;
    }

    const target = focusBodyId || "earth";
    if (target === "spacecraft" && sctx.trajectoryRenderer.marker) {
      if (sctx.cameraController.currentFocus !== "spacecraft") {
        sctx.cameraController.focusBody("spacecraft", sctx.trajectoryRenderer.marker.position, 100 * SCENE_SCALE);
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
      await bodyManager.applyBodyEphemeris(bodyEphemeris);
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
      await bodyManager.applyBodyEphemeris(bodyEphemeris);
      bodyManager.refreshSceneForCurrentTime();

      if (sctx.bodyMeshes.earth) {
        const mesh = sctx.bodyMeshes.earth;
        sctx.cameraController.focusBody("earth", mesh.position, mesh.userData.radiusKm * SCENE_SCALE);
      }
    } catch (e) {
      console.warn("Could not load initial solar system view:", e);
    }
  }

  return {
    handleSimulationResult,
    previewBodyEphemeris,
    loadInitialView,
  };
}
