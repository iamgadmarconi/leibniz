/**
 * frame-manager.js
 *
 * Manages reference-frame switching and burn-marker synchronisation.
 */

import { fetchReframe } from "./api.js";
import { getManeuvers, subscribe as subscribeManeuvers } from "../app/maneuver-state.js";
import { eclipticToScene, SCENE_SCALE, approxEpochToET } from "./scene-context.js";

export function initFrameManager(sctx, { bodyManager }) {

  // ── Burn-marker helpers ───────────────────────────────────────────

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
    if (!sctx.trajectoryRenderer?.times || !sctx.trajectoryRenderer?.positions) return;
    if (sctx.trajectoryRenderer.burnMarkers) {
      sctx.scene.remove(sctx.trajectoryRenderer.burnMarkers);
    }
    const maneuvers = mergeResolvedEpochs(getManeuvers(), sctx.lastResolvedEpochs);
    sctx.trajectoryRenderer.setManeuvers(maneuvers, SCENE_SCALE, eclipticToScene);
    if (sctx.trajectoryRenderer.burnMarkers) {
      sctx.scene.add(sctx.trajectoryRenderer.burnMarkers);
      if (typeof sctx.animTime === "number") {
        sctx.trajectoryRenderer.setTime(sctx.animTime);
      }
    }
  }

  /** Subscribe to maneuver state changes so burn markers stay in sync. */
  function subscribeBurnMarkers() {
    subscribeManeuvers(syncBurnMarkers);
  }

  // ── Reference-frame switching ─────────────────────────────────────

  async function setReferenceFrame(frameType, referenceBody) {
    try {
      let frameParams = {};
      if (frameType === "cr3bp_rotating") {
        const systemSpec = bodyManager.resolveCr3bpSystemSpecFromUi();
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

      sctx.frameVectorsData = data.frame_vectors ?? null;
      sctx.frameReferenceBody = referenceBody;

      await bodyManager.applyBodyEphemeris(data.body_ephemeris);

      if (
        Array.isArray(data.trajectory_states)
        && data.trajectory_states.length > 0
        && Array.isArray(data.trajectory_times)
        && data.trajectory_times.length === data.trajectory_states.length
      ) {
        sctx.scStates = data.trajectory_states;
        sctx.animTimes = data.trajectory_times;
        sctx.animEpochET = approxEpochToET(sctx.epochStr);
        sctx.trajectoryRenderer.rebuildVertices(data.trajectory_states, SCENE_SCALE, eclipticToScene);
        if (sctx.trajectoryRenderer.burnMarkers) {
          sctx.scene.remove(sctx.trajectoryRenderer.burnMarkers);
        }
        const maneuvers = mergeResolvedEpochs(getManeuvers(), sctx.lastResolvedEpochs);
        if (maneuvers.length > 0) {
          sctx.trajectoryRenderer.setManeuvers(maneuvers, SCENE_SCALE, eclipticToScene);
          if (sctx.trajectoryRenderer.burnMarkers) {
            sctx.scene.add(sctx.trajectoryRenderer.burnMarkers);
          }
        }
      } else {
        sctx.scStates = null;
      }

      bodyManager.refreshSceneForCurrentTime();
      bodyManager.syncFrameFocus(referenceBody);
      return data;
    } catch (e) {
      console.warn("Failed to switch reference frame:", e);
      return null;
    }
  }

  return {
    syncBurnMarkers,
    subscribeBurnMarkers,
    setReferenceFrame,
  };
}
