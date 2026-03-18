/**
 * simulation-handler.js
 *
 * Handles incoming simulation results, body-ephemeris preview, and
 * the initial solar-system view.
 */

import { fetchEphemeris } from "./api.js";
import { getManeuvers } from "../app/maneuver-state.js";
import { eclipticToScene, SCENE_SCALE, approxEpochToET } from "./scene-context.js";

export function initSimulationHandler(sctx, { bodyManager }) {

  function isAsteroidBodyId(bodyId) {
    return /^ast_\d+$/i.test(String(bodyId || ""));
  }

  function isCometBodyId(bodyId) {
    return String(bodyId || "").startsWith("comet_");
  }

  function isGroundStationId(bodyId) {
    return String(bodyId || "").startsWith("gs_");
  }

  function removeFocusOption(bodyId) {
    const focusSelect = document.getElementById("focusSelect");
    if (!focusSelect || !bodyId) return;
    const option = focusSelect.querySelector(`option[value="${bodyId}"]`);
    if (option?.dataset?.cr3bpFocusFixed === "1") return;
    if (option) option.remove();
  }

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
    sctx.scStates = null;
    removeFocusOption("spacecraft");

    if (epoch) sctx.epochStr = epoch;
    sctx.animEpochET = approxEpochToET(epoch);
    if (Array.isArray(times) && times.length > 0) {
      sctx.animTimes = times;
      sctx.animTime = times[0];
      sctx.animPlaying = false;
    } else {
      sctx.animTimes = null;
      sctx.animTime = 0;
      sctx.animPlaying = false;
    }

    if (Array.isArray(states) && states.length > 0) sctx.scStates = states;

    if (body_ephemeris) {
      await bodyManager.applyBodyEphemeris(body_ephemeris);
    }

    if (times && states && states.length >= 2) {
      sctx.trajectoryRenderer.setData(times, states, SCENE_SCALE, eclipticToScene);
      const maneuvers = getManeuvers();
      if (maneuvers.length > 0) {
        sctx.lastResolvedEpochs = result.resolved_maneuver_epochs || null;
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
    if (epoch) sctx.epochStr = epoch;
    sctx.animEpochET = 0; // preview sample_times are absolute ET
    if (bodyEphemeris) {
      await bodyManager.applyBodyEphemeris(bodyEphemeris);
    }
    if (Array.isArray(times) && times.length > 0) {
      sctx.animTimes = times;
      sctx.animTime = times[0];
      sctx.animPlaying = false;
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

      sctx.animTimes = ephem.sample_times;
      sctx.epochStr = epoch;
      sctx.animEpochET = 0; // sample_times are absolute ET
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
