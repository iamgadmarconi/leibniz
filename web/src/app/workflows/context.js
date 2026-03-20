/**
 * WorkflowContext factory — collects all shared services into one object
 * every workflow module receives.
 */
import {
  buildOrbitSeedRequest as buildOrbitSeedFn,
  buildHeteroclinicRequest as buildHeteroRequestFn,
  buildCr3bpSeedRequest as buildCr3bpSeedFn,
} from "./form-helpers.js";
import { parsePositiveNumber, parseInteger } from "../utils.js";

export function createWorkflowContext(config) {
  const {
    sessionId, els, logger, scene, api,
    services,
    setMiniStatus,
  } = config;

  // Resolve simulation-form elements once (these live outside the workflow
  // element bag but are needed by form helpers).
  const epochInputEl = document.getElementById("epochInput");
  const y0InputEl = document.getElementById("y0Input");
  const tfEl = document.getElementById("tf");
  const methodEl = document.getElementById("method");

  // Map from DOM id → els key for fields used by setSimulationFields.
  const elsById = {
    dynType: els.dynTypeEl,
    modelSelect: els.modelSelectEl,
    centralBody: els.centralBodyEl,
  };

  // Deferred references — assigned after artifact library & UI sync are created
  let updateArtifactStates = config.updateArtifactStates || (() => {});
  let setIcStatus = config.setIcStatus || (() => {});

  // ── Reactive workflow state ──────────────────────────────────────────
  // Proxy intercepts property writes and schedules a batched notification
  // via queueMicrotask, so multiple synchronous mutations only trigger one
  // updateArtifactStates() call.  Existing `ctx.state.X = Y` code works
  // unchanged — no migration needed at call sites.

  const stateListeners = new Set();
  let stateNotifyScheduled = false;

  function scheduleStateNotify() {
    if (stateNotifyScheduled) return;
    stateNotifyScheduled = true;
    queueMicrotask(() => {
      stateNotifyScheduled = false;
      for (const cb of stateListeners) cb(rawState);
    });
  }

  const rawState = {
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
    artifactDrawerOpen: false,
  };

  const state = new Proxy(rawState, {
    set(target, prop, value) {
      if (target[prop] !== value) {
        target[prop] = value;
        scheduleStateNotify();
      }
      return true;
    },
  });

  // Form interaction — abstracts simulation form DOM from workflow modules
  const form = {
    setEpoch(value) {
      if (!epochInputEl) return;
      epochInputEl.value = String(value);
      epochInputEl.dispatchEvent(new Event("input", { bubbles: true }));
      epochInputEl.dispatchEvent(new Event("change", { bubbles: true }));
    },
    setCentralBody(bodyId) {
      if (els.centralBodyEl.querySelector(`option[value="${bodyId}"]`) && els.centralBodyEl.value !== bodyId) {
        els.centralBodyEl.value = bodyId;
        els.centralBodyEl.dispatchEvent(new Event("change", { bubbles: true }));
      }
    },
    getCentralBody() { return els.centralBodyEl.value; },
    setFrameType(type) { els.frameSelectEl.value = type; },
    getFrameType() { return els.frameSelectEl.value; },
    setFrameBody(bodyId) {
      if (els.frameBodyEl.querySelector(`option[value="${bodyId}"]`)) {
        els.frameBodyEl.value = bodyId;
      }
    },
    getFrameBody() { return els.frameBodyEl.value; },
    setModel(modelId) {
      if (els.modelSelectEl.querySelector(`option[value="${modelId}"]`)) {
        els.modelSelectEl.value = modelId;
        els.modelSelectEl.dispatchEvent(new Event("change", { bubbles: true }));
      }
    },
    getModel() { return els.modelSelectEl.value; },
    setDynType(dynType) {
      els.dynTypeEl.value = dynType;
      els.dynTypeEl.dispatchEvent(new Event("change", { bubbles: true }));
    },
    getDynType() { return els.dynTypeEl.value; },
    setInitialState(csvString) {
      if (y0InputEl) y0InputEl.value = csvString;
    },
    setTimeOfFlight(tf) {
      if (tfEl && Number.isFinite(tf) && tf > 0) tfEl.value = Number(tf).toPrecision(12);
    },
    getIntegratorConfig() {
      const value = String(methodEl?.value || "dop853").toLowerCase();
      const adaptive = ["dop853", "rk45"];
      return {
        method: adaptive.includes(value) ? "adaptive" : "fixed",
        order: ({ dop853: 8, rk45: 5, rk4: 4, rk6: 6, rk8: 8 })[value] ?? 8,
      };
    },
    setSimulationFields(fields) {
      for (const [id, value] of Object.entries(fields)) {
        const el = elsById[id] || document.getElementById(id);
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
        artifactLibraryController: services.get("artifactLibrary"),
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
    sessionId, els, logger, scene, api, state, form,
    setMiniStatus,
    get overlays() { return services.get("overlays"); },
    get plot() { return services.get("plot"); },
    get librationController() { return services.get("libration"); },
    get artifacts() { return services.get("artifactLibrary"); },
    getSimulationController() { return services.tryGet("simulation"); },
    getFrameController() { return services.tryGet("frame"); },
    getWorkflowController() { return services.tryGet("workflow"); },
    /** Subscribe to reactive state changes. Returns an unsubscribe function. */
    subscribeState(cb) { stateListeners.add(cb); return () => stateListeners.delete(cb); },
    get updateArtifactStates() { return updateArtifactStates; },
    set updateArtifactStates(fn) { updateArtifactStates = fn; },
    get setIcStatus() { return setIcStatus; },
    set setIcStatus(fn) { setIcStatus = fn; },
  };
}
