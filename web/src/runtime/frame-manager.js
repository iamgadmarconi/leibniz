/**
 * frame-manager.js
 *
 * Manages reference-frame switching and burn-marker synchronisation.
 */

import { fetchReframe } from "../data/api-client.js";
import { mergeResolvedEpochs } from "../data/normalize.js";
import { eclipticToScene, SCENE_SCALE, approxEpochToET } from "./scene-context.js";

export function initFrameManager(sctx, { bodyManager, getManeuversForScId, subscribeManeuvers }) {

  // ── Burn-marker helpers ───────────────────────────────────────────

  function syncBurnMarkersForRenderer(tr) {
    if (!tr.times || !tr.positions) return;
    if (tr.burnMarkers) sctx.scene.remove(tr.burnMarkers);
    const maneuvers = tr.scId ? getManeuversForScId(tr.scId) : [];
    const merged = mergeResolvedEpochs(maneuvers, tr.resolvedEpochs);
    tr.setManeuvers(merged, SCENE_SCALE, eclipticToScene);
    if (tr.burnMarkers) {
      sctx.scene.add(tr.burnMarkers);
      if (typeof sctx.animTime === "number") tr.setTime(sctx.animTime);
    }
  }

  function syncBurnMarkers() {
    for (const tr of sctx.trajectoryRenderers) syncBurnMarkersForRenderer(tr);
  }

  /** Subscribe to maneuver state changes so burn markers stay in sync. */
  function subscribeBurnMarkers() {
    subscribeManeuvers(syncBurnMarkers);
  }

  // ── Reference-frame switching ─────────────────────────────────────

  async function setReferenceFrame(frameType, referenceBody, extraParams = {}) {
    try {
      let frameParams = { ...extraParams };
      if (frameType === "cr3bp_rotating") {
        const systemSpec = bodyManager.resolveCr3bpSystemSpecFromUi();
        if (!systemSpec?.primary || !systemSpec?.secondary) {
          throw new Error("CR3BP rotating frame requires a valid primary/secondary system selection.");
        }
        frameParams.primary_body = systemSpec.primary;
        frameParams.secondary_body = systemSpec.secondary;
      }

      const data = await fetchReframe(frameType, referenceBody, frameParams);
      if (!data || !data.body_ephemeris) return null;

      sctx.setFrameContext(data.frame_vectors, referenceBody);

      await bodyManager.applyBodyEphemeris(data.body_ephemeris, { immediate: true });

      const allStates = data.trajectory_states_list || [];
      if (allStates.length > 0 && data.trajectory_times) {
        const refIdx = data.lvlh_reference_index ?? 0;
        sctx.setTrajectoryData(allStates[refIdx] ?? allStates[0], data.trajectory_times);
        sctx.setAnimationState({ epochET: approxEpochToET(sctx.epochStr) });

        for (let i = 0; i < sctx.trajectoryRenderers.length; i++) {
          const tr = sctx.trajectoryRenderers[i];
          const states = allStates[i];
          if (states) tr.rebuildVertices(states, SCENE_SCALE, eclipticToScene);
          syncBurnMarkersForRenderer(tr);
        }
      } else {
        sctx.setTrajectoryData(null, null);
      }

      bodyManager.refreshSceneForCurrentTime();

      bodyManager.syncFrameFocus(referenceBody);

      return data;
    } catch (e) {
      return null;
    }
  }

  return {
    syncBurnMarkers,
    subscribeBurnMarkers,
    setReferenceFrame,
  };
}
