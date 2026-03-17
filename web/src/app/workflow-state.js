export function createWorkflowState(frameSelectEl, frameBodyEl) {
  return {
    currentFrameType: frameSelectEl.value || "body_inertial",
    currentReferenceBody: frameBodyEl.value || "earth",
    icGenerated: false,
    latestIcPeriodNd: null,
    icGenerating: false,
    familyGenerating: false,
    orbitComputing: false,
    manifoldComputing: false,
    centerComputing: false,
    poincareComputing: false,
    heteroclinicComputing: false,
    poincareLiftInProgress: false,
    artifactDrawerOpen: false,
  };
}

export { parsePositiveNumber, parseInteger } from "./utils.js";
