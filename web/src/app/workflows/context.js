/**
 * WorkflowContext factory — collects all shared services into one object
 * every workflow module receives.
 */
import {
  buildOrbitSeedRequest as buildOrbitSeedFn,
  buildHeteroclinicRequest as buildHeteroRequestFn,
  buildCr3bpSeedRequest as buildCr3bpSeedFn,
} from "./form-helpers.js";
import { parsePositiveNumber, parseInteger } from "../workflow-state.js";

export function createWorkflowContext(config) {
  const {
    sessionId, els, logger, overlays, plot, scene, api,
    librationController,
    getSimulationController, getFrameController,
    setMiniStatus,
  } = config;

  // Deferred references — assigned after artifact library & UI sync are created
  let artifacts = config.artifacts || null;
  let updateArtifactStates = config.updateArtifactStates || (() => {});
  let setIcStatus = config.setIcStatus || (() => {});

  // Central workflow state — each module owns its slice
  const state = {
    orbitComputing: false,
    familyGenerating: false,
    latestIcPeriodNd: null,
    manifoldComputing: false,
    centerComputing: false,
    poincareComputing: false,
    heteroclinicComputing: false,
    icGenerated: false,
    icGenerating: false,
    poincareLiftInProgress: false,
    currentFrameType: els.frameSelectEl.value || "body_inertial",
    currentReferenceBody: els.frameBodyEl.value || "earth",
    artifactDrawerOpen: false,
  };

  // Form interaction — abstracts simulation form DOM from workflow modules
  const form = {
    setInitialState(csvString) {
      const el = document.getElementById("y0Input");
      if (el) el.value = csvString;
    },
    setTimeOfFlight(tf) {
      const el = document.getElementById("tf");
      if (el && Number.isFinite(tf) && tf > 0) el.value = Number(tf).toPrecision(12);
    },
    getIntegratorConfig() {
      const methodEl = document.getElementById("method");
      const value = String(methodEl?.value || "dop853").toLowerCase();
      const adaptive = ["dop853", "rk45"];
      return {
        method: adaptive.includes(value) ? "adaptive" : "fixed",
        order: ({ dop853: 8, rk45: 5, rk4: 4, rk6: 6, rk8: 8 })[value] ?? 8,
      };
    },
    setSimulationFields(fields) {
      for (const [id, value] of Object.entries(fields)) {
        const el = document.getElementById(id);
        if (el) {
          el.value = String(value);
          el.dispatchEvent(new Event("input", { bubbles: true }));
        }
      }
    },
    buildOrbitSeedRequest() {
      return buildOrbitSeedFn({
        workflowSessionId: sessionId,
        centralBodyEl: els.centralBodyEl,
        parsePositiveNumber,
        workflowOrbitFamilyEl: els.workflowOrbitFamilyEl,
        workflowOrbitLibrationPointEl: els.workflowOrbitLibrationPointEl,
        workflowOrbitZenithEl: els.workflowOrbitZenithEl,
        workflowOrbitAmplitudeXEl: els.workflowOrbitAmplitudeXEl,
        workflowOrbitAmplitudeYEl: els.workflowOrbitAmplitudeYEl,
        workflowOrbitAmplitudeZEl: els.workflowOrbitAmplitudeZEl,
        workflowOrbitTargetJacobiEl: els.workflowOrbitTargetJacobiEl,
        workflowFamilyTargetParameterEl: els.workflowFamilyTargetParameterEl,
        workflowOrbitPhiEl: els.workflowOrbitPhiEl,
        workflowOrbitPsiEl: els.workflowOrbitPsiEl,
      });
    },
    buildHeteroclinicRequest() {
      return buildHeteroRequestFn({
        workflowSessionId: sessionId,
        centralBodyEl: els.centralBodyEl,
        parsePositiveNumber,
        parseInteger,
        workflowHeteroclinicSourceArtifactEl: els.workflowHeteroclinicSourceArtifactEl,
        workflowHeteroclinicTargetArtifactEl: els.workflowHeteroclinicTargetArtifactEl,
        workflowHeteroclinicSectionAxisEl: els.workflowHeteroclinicSectionAxisEl,
        workflowHeteroclinicSectionOffsetEl: els.workflowHeteroclinicSectionOffsetEl,
        workflowHeteroclinicPlaneCoordXEl: els.workflowHeteroclinicPlaneCoordXEl,
        workflowHeteroclinicPlaneCoordYEl: els.workflowHeteroclinicPlaneCoordYEl,
        workflowHeteroclinicDirectionEl: els.workflowHeteroclinicDirectionEl,
        workflowHeteroclinicDeltaVTolEl: els.workflowHeteroclinicDeltaVTolEl,
        workflowHeteroclinicBallisticTolEl: els.workflowHeteroclinicBallisticTolEl,
        workflowHeteroclinicEps2dEl: els.workflowHeteroclinicEps2dEl,
        workflowHeteroclinicWorkersEl: els.workflowHeteroclinicWorkersEl,
        artifactLibraryController: artifacts,
      });
    },
    buildCr3bpSeedRequest() {
      return buildCr3bpSeedFn({
        workflowSessionId: sessionId,
        centralBodyEl: els.centralBodyEl,
        parsePositiveNumber,
        cr3bpFamilyEl: els.cr3bpFamilyEl,
        cr3bpLibrationPointEl: els.cr3bpLibrationPointEl,
        cr3bpZenithEl: els.cr3bpZenithEl,
        cr3bpAmplitudeXEl: els.cr3bpAmplitudeXEl,
        cr3bpAmplitudeZEl: els.cr3bpAmplitudeZEl,
        cr3bpTargetJacobiEl: els.cr3bpTargetJacobiEl,
      });
    },
  };

  return {
    sessionId, els, logger, overlays, plot, scene, api, state, form,
    librationController, getSimulationController, getFrameController, setMiniStatus,
    get artifacts() { return artifacts; },
    set artifacts(v) { artifacts = v; },
    get updateArtifactStates() { return updateArtifactStates; },
    set updateArtifactStates(fn) { updateArtifactStates = fn; },
    get setIcStatus() { return setIcStatus; },
    set setIcStatus(fn) { setIcStatus = fn; },
  };
}
