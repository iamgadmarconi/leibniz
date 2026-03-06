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

export function parsePositiveNumber(value, fallback = null) {
  const num = Number(value);
  if (!Number.isFinite(num) || num <= 0) return fallback;
  return num;
}

export function parseInteger(value, fallback = null) {
  const num = Number.parseInt(String(value), 10);
  if (!Number.isFinite(num)) return fallback;
  return num;
}
