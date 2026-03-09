import { createFrameControlsController } from "../ui/frame-controls.js";
import { createPlotController } from "../ui/plots.js";
import { createSimulationFormController } from "../features/simulation-form/index.js";
import { createWorkflowController } from "./workflows/controller.js";
import { createArtifactLibraryController } from "./artifact-library-controller.js";
import { createOrbitActions } from "./workflows/orbit-actions.js";
import { createManifoldActions } from "./workflows/manifold-actions.js";
import { createAnalysisActions } from "./workflows/analysis-actions.js";
import { createTransferActions } from "./workflows/transfer-actions.js";
import { createOverlayManager } from "./overlay-manager.js";
import { bindArtifactButtons } from "./workflows/artifact-bindings.js";
import {
  setupWorkflowSubmenus,
  inferValidAxes,
  setPoincareAxisOptions as setPoincareAxisOptionsFn,
  syncOrbitFamilyTargetAxisOptions as syncFamilyAxisFn,
  syncOrbitSeedParamVisibility as syncSeedVisibilityFn,
  syncHeteroclinicPlaneCoordOptions as syncHeteroCoordsFn,
  buildOrbitSeedRequest as buildOrbitSeedFn,
  buildHeteroclinicRequest as buildHeteroRequestFn,
  buildCr3bpSeedRequest as buildCr3bpSeedFn,
} from "./workflows/form-helpers.js";
import {
  clearLibrationPoints,
  clearCr3bpManifold,
  clearCr3bpOrbit,
  clearCr3bpOrbitFamily,
  clearCr3bpManifoldOverlay,
  clearCr3bpOrbitOverlay,
  clearCr3bpOrbitFamilyOverlay,
  clearTransferArcOverlay,
  clearTransferArcs,
  setLibrationPoints,
  setCr3bpManifold,
  setCr3bpOrbit,
  setCr3bpOrbitFamily,
  setTransferArc,
  focusOnBody,
  handleSimulationResult,
  initScene,
  loadInitialView,
  previewBodyEphemeris,
  setSceneBodyCatalog,
  setReferenceFrame,
} from "../runtime/main.js";
import {
  fetchBodies,
  fetchLambertPorkchop,
  fetchLambertTransfer,
  fetchReframe,
  fetchCr3bpInitialCondition,
  fetchCr3bpLibrationPoints,
  fetchCr3bpManifold,
  fetchCr3bpOrbitFamily,
  fetchCr3bpCenterManifold,
  fetchCr3bpCenterManifoldMap,
  fetchCr3bpCenterManifoldMapLiftPoint,
  fetchCr3bpHeteroclinicConnections,
  fetchModels,
  runSimulation,
} from "../data/api-client.js";
import { CR3BP_SYSTEMS, bodyColors, bodyMuFallback, presets } from "./constants.js";
import { getLastResult, setBodyCatalog, setLastResult, setModels } from "./state.js";
import { getRequiredElement, setEpochInputToNow } from "./dom.js";
import { setupGlobalHotkeys } from "./hotkeys.js";
import { createLibrationOverlayController } from "./libration-overlay.js";
import {
  addSpacecraftFocusButton,
  bindGlobalPlaybackControls,
  setupPanelToggle,
  setupPlaybackUI,
  setupSidebarTabs,
} from "./ui-setup.js";

import { resolveWorkflowElements } from "./workflow-elements.js";
import { createWorkflowState, parsePositiveNumber, parseInteger } from "./workflow-state.js";
import { createWorkflowLogger } from "./workflow-log.js";
import { setMiniStatus, createArtifactUISync } from "./artifact-ui-state.js";
import { buildArtifactLibraryCallbacks } from "./artifact-library-callbacks.js";
import { createIcWorkflow } from "./ic-generation.js";
import { createModelFrameSync } from "./model-frame-sync.js";

const ARTIFACT_LIBRARY_STORAGE_KEY = "leibniz:workflow-artifacts:v1";

function buildVisibleBuiltinModels(models) {
  const hiddenModelIds = new Set(["n_body", "hamiltonian", "polynomial_hamiltonian"]);
  const visibleModels = (Array.isArray(models) ? models : [])
    .filter((model) => model && !hiddenModelIds.has(String(model.id || "").toLowerCase()));
  const nbodyModel = { id: "nbody", name: "N-Body (Solar System)", params: [] };
  return [...visibleModels, nbodyModel];
}

export async function initApp() {
  const workflowSessionId = (globalThis.crypto && typeof globalThis.crypto.randomUUID === "function")
    ? globalThis.crypto.randomUUID()
    : `wf-${Date.now().toString(36)}-${Math.random().toString(36).slice(2, 10)}`;

  await initScene(document);
  setEpochInputToNow();

  // ── DOM elements & mutable state ──────────────────────────────────
  const els = resolveWorkflowElements();
  const state = createWorkflowState(els.frameSelectEl, els.frameBodyEl);
  const logger = createWorkflowLogger(els.workflowLogStreamEl);

  // Deferred controller references (assigned after creation below)
  let frameController = null;
  let workflowController = null;
  let simulationController = null;
  let artifactLibraryController = null;

  // ── Libration overlay controller ──────────────────────────────────
  const librationController = createLibrationOverlayController({
    modelSelectEl: els.modelSelectEl,
    centralBodyEl: els.centralBodyEl,
    statusEl: els.librationStatusEl,
    getCurrentFrameType: () => state.currentFrameType,
    setLibrationPoints,
    clearLibrationPoints,
    getCachedPayloadById: (artifactId) => artifactLibraryController?.getPayloadById(artifactId),
    registerArtifact: (artifact) => artifactLibraryController?.registerArtifact(artifact),
    appendLog: (message) => logger.append(message),
    updateArtifactStates: () => updateArtifactStates(),
    loadPoints: (systemId) => fetchCr3bpLibrationPoints({
      system: systemId,
      session_id: workflowSessionId,
    }),
  });

  // ── Plot controller & overlay manager ─────────────────────────────
  const plotController = createPlotController({ root: document, plotly: window.Plotly });

  const overlays = createOverlayManager({
    plotController,
    getArtifactLibraryController: () => artifactLibraryController,
    setMiniStatus,
    scene: {
      setCr3bpOrbit, clearCr3bpOrbitOverlay,
      setCr3bpOrbitFamily, clearCr3bpOrbitFamilyOverlay,
      setCr3bpManifold, clearCr3bpManifoldOverlay,
    },
    statusElements: {
      orbitStatusEl: els.workflowArtifactOrbitStatusEl,
      familyStatusEl: els.workflowArtifactFamilyStatusEl,
      manifoldStatusEl: els.workflowArtifactManifoldStatusEl,
      poincareStatusEl: els.workflowArtifactPoincareStatusEl,
      heteroclinicStatusEl: els.workflowArtifactHeteroclinicStatusEl,
    },
  });

  // ── Artifact UI state (updateArtifactStates / setIcStatus) ────────
  // Temporarily create with a placeholder; reassigned once library controller exists.
  let updateArtifactStates = () => {};
  let setIcStatus = () => {};

  function rebuildUISync() {
    const sync = createArtifactUISync({
      els, state, overlays, librationController, artifactLibraryController,
    });
    updateArtifactStates = sync.updateArtifactStates;
    setIcStatus = sync.setIcStatus;
  }

  // ── Artifact library callbacks (show/hide/refresh) ────────────────
  // Actions are resolved lazily because they are created after the library controller.
  let actions = null;
  let runIcGeneration = null;

  const { callbacks: artLibCallbacks, refreshOverlayFlagsFromLibrary } = buildArtifactLibraryCallbacks({
    els,
    state,
    overlays,
    librationController,
    plotController,
    setIcStatus: (...args) => setIcStatus(...args),
    updateArtifactStates: () => updateArtifactStates(),
    getSimulationController: () => simulationController,
    getFrameController: () => frameController,
    getArtifactLibraryController: () => artifactLibraryController,
    getActions: () => actions,
    getRunIcGeneration: () => runIcGeneration,
    scene: {
      setCr3bpOrbitFamily, setCr3bpOrbit, setCr3bpManifold,
      clearCr3bpOrbitFamilyOverlay, clearCr3bpOrbitOverlay, clearCr3bpManifoldOverlay,
      setLibrationPoints,
      setTransferArc,
      clearTransferArcOverlay,
      previewBodyEphemeris,
    },
  });

  // ── Artifact library controller ───────────────────────────────────
  artifactLibraryController = createArtifactLibraryController({
    storageKey: ARTIFACT_LIBRARY_STORAGE_KEY,
    systemSpecs: CR3BP_SYSTEMS,
    sessionId: workflowSessionId,
    elements: {
      artifactLibraryListEl: els.artifactLibraryListEl,
      artifactShowAllBtn: els.artifactShowAllBtn,
      artifactHideAllBtn: els.artifactHideAllBtn,
      artifactClearAllBtn: els.artifactClearAllBtn,
      workflowHeteroclinicSourceArtifactEl: els.workflowHeteroclinicSourceArtifactEl,
      workflowHeteroclinicTargetArtifactEl: els.workflowHeteroclinicTargetArtifactEl,
    },
    appendWorkflowLog: logger.append,
    preloadLibrationArtifact: ({ systemId }) => fetchCr3bpLibrationPoints({
      system: systemId,
      session_id: workflowSessionId,
    }),
    ...artLibCallbacks,
  });

  rebuildUISync();
  overlays.setOnStateChange(() => updateArtifactStates());

  // ── Bound form helpers ────────────────────────────────────────────
  const setPoincareAxisOptions = (validAxes, prefX, prefY) =>
    setPoincareAxisOptionsFn(els.workflowPoincareAxisXEl, els.workflowPoincareAxisYEl, validAxes, prefX, prefY);
  const syncOrbitFamilyTargetAxisOptions = () =>
    syncFamilyAxisFn(els.workflowOrbitFamilyEl, els.workflowFamilyTargetParameterEl);
  const syncOrbitSeedParamVisibility = () =>
    syncSeedVisibilityFn(els.workflowOrbitFamilyEl, {
      zenith: els.workflowOrbitZenithFieldEl,
      amplitudeX: els.workflowOrbitAmplitudeXFieldEl,
      amplitudeY: els.workflowOrbitAmplitudeYFieldEl,
      amplitudeZ: els.workflowOrbitAmplitudeZFieldEl,
      phi: els.workflowOrbitPhiFieldEl,
      psi: els.workflowOrbitPsiFieldEl,
    });
  const syncHeteroclinicPlaneCoordOptions = () =>
    syncHeteroCoordsFn(els.workflowHeteroclinicSectionAxisEl, els.workflowHeteroclinicPlaneCoordXEl, els.workflowHeteroclinicPlaneCoordYEl);

  const formCtx = { workflowSessionId, centralBodyEl: els.centralBodyEl, parsePositiveNumber, parseInteger };
  const buildOrbitSeedRequest = () =>
    buildOrbitSeedFn({
      ...formCtx,
      workflowOrbitFamilyEl: els.workflowOrbitFamilyEl,
      workflowOrbitLibrationPointEl: els.workflowOrbitLibrationPointEl,
      workflowOrbitZenithEl: els.workflowOrbitZenithEl,
      workflowOrbitAmplitudeXEl: els.workflowOrbitAmplitudeXEl,
      workflowOrbitAmplitudeYEl: els.workflowOrbitAmplitudeYEl,
      workflowOrbitAmplitudeZEl: els.workflowOrbitAmplitudeZEl,
      workflowOrbitPhiEl: els.workflowOrbitPhiEl,
      workflowOrbitPsiEl: els.workflowOrbitPsiEl,
    });
  const buildHeteroclinicRequest = () =>
    buildHeteroRequestFn({
      ...formCtx,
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
      artifactLibraryController,
    });
  const buildCr3bpSeedRequest = () =>
    buildCr3bpSeedFn({
      ...formCtx,
      cr3bpFamilyEl: els.cr3bpFamilyEl,
      cr3bpLibrationPointEl: els.cr3bpLibrationPointEl,
      cr3bpZenithEl: els.cr3bpZenithEl,
      cr3bpAmplitudeXEl: els.cr3bpAmplitudeXEl,
      cr3bpAmplitudeZEl: els.cr3bpAmplitudeZEl,
    });

  // ── Workflow actions ──────────────────────────────────────────────
  const orbitActions = createOrbitActions({
    workflowSessionId,
    centralBodyEl: els.centralBodyEl,
    workflowOrbitFamilyEl: els.workflowOrbitFamilyEl,
    workflowFamilyTargetParameterEl: els.workflowFamilyTargetParameterEl,
    workflowFamilyStepSizeEl: els.workflowFamilyStepSizeEl,
    workflowFamilyMaxMembersEl: els.workflowFamilyMaxMembersEl,
    workflowFamilyPropagationStepsEl: els.workflowFamilyPropagationStepsEl,
    workflowArtifactFamilyStatusEl: els.workflowArtifactFamilyStatusEl,
    workflowArtifactOrbitStatusEl: els.workflowArtifactOrbitStatusEl,
    parsePositiveNumber,
    parseInteger,
    getRequiredElement,
    appendWorkflowLog: logger.append,
    appendWorkflowLogs: logger.appendMany,
    updateArtifactStates: () => updateArtifactStates(),
    setMiniStatus,
    setIcStatus: (...args) => setIcStatus(...args),
    buildOrbitSeedRequest,
    getOrbitData: overlays.getOrbitData,
    setOrbitData: overlays.setOrbitData,
    setOrbitComputing: (value) => { state.orbitComputing = value; },
    setFamilyGenerating: (value) => { state.familyGenerating = value; },
    getLatestIcPeriodNd: () => state.latestIcPeriodNd,
    setLatestIcPeriodNd: (value) => { state.latestIcPeriodNd = value; },
    getSimulationController: () => simulationController,
    fetchCr3bpOrbitFamily,
    fetchCr3bpInitialCondition,
    fetchReframe,
    artifactLibraryController,
    clearCr3bpOrbitOverlay,
    clearCr3bpOrbitFamilyOverlay,
    getCurrentReferenceBody: () => state.currentReferenceBody,
  });

  const manifoldActions = createManifoldActions({
    workflowArtifactManifoldStatusEl: els.workflowArtifactManifoldStatusEl,
    workflowManifoldStableEl: els.workflowManifoldStableEl,
    workflowManifoldDirectionEl: els.workflowManifoldDirectionEl,
    workflowManifoldNumTrajectoriesEl: els.workflowManifoldNumTrajectoriesEl,
    workflowManifoldEigenvectorIndexEl: els.workflowManifoldEigenvectorIndexEl,
    workflowManifoldDisplacementEl: els.workflowManifoldDisplacementEl,
    parsePositiveNumber,
    parseInteger,
    appendWorkflowLog: logger.append,
    appendWorkflowLogs: logger.appendMany,
    updateArtifactStates: () => updateArtifactStates(),
    setMiniStatus,
    buildOrbitSeedRequest,
    getOrbitData: overlays.getOrbitData,
    setManifoldData: overlays.setManifoldData,
    setManifoldComputing: (value) => { state.manifoldComputing = value; },
    fetchCr3bpManifold,
    artifactLibraryController,
    clearCr3bpManifoldOverlay,
  });

  const analysisActions = createAnalysisActions({
    workflowSessionId,
    centralBodyEl: els.centralBodyEl,
    workflowCenterDegreeEl: els.workflowCenterDegreeEl,
    workflowCenterLibrationPointEl: els.workflowCenterLibrationPointEl,
    workflowCenterEnergyEl: els.workflowCenterEnergyEl,
    workflowCenterSectionCoordEl: els.workflowCenterSectionCoordEl,
    workflowPoincareDegreeEl: els.workflowCenterDegreeEl,
    workflowPoincareLibrationPointEl: els.workflowCenterLibrationPointEl,
    workflowPoincareEnergyEl: els.workflowCenterEnergyEl,
    workflowPoincareSectionCoordEl: els.workflowCenterSectionCoordEl,
    workflowPoincareAxisXEl: els.workflowPoincareAxisXEl,
    workflowPoincareAxisYEl: els.workflowPoincareAxisYEl,
    workflowArtifactCenterStatusEl: els.workflowArtifactCenterStatusEl,
    workflowArtifactPoincareStatusEl: els.workflowArtifactPoincareStatusEl,
    workflowArtifactHeteroclinicStatusEl: els.workflowArtifactHeteroclinicStatusEl,
    parseInteger,
    appendWorkflowLog: logger.append,
    appendWorkflowLogs: logger.appendMany,
    updateArtifactStates: () => updateArtifactStates(),
    setMiniStatus,
    setIcStatus: (...args) => setIcStatus(...args),
    getRequiredElement,
    buildHeteroclinicRequest,
    showPoincareMapPanel: overlays.showPoincareMapPanel,
    hidePoincareMapPanel: overlays.hidePoincareMapPanel,
    showHeteroclinicMapPanel: overlays.showHeteroclinicMapPanel,
    setPoincareAxisOptions,
    setCenterData: overlays.setCenterData,
    setPoincareData: overlays.setPoincareData,
    setHeteroclinicData: overlays.setHeteroclinicData,
    setVisiblePoincareArtifactId: overlays.setVisiblePoincareArtifactId,
    setWorkflowPanelMode: overlays.setWorkflowPanelMode,
    setIcGenerated: (value) => { state.icGenerated = value; },
    setCenterComputing: (value) => { state.centerComputing = value; },
    setPoincareComputing: (value) => { state.poincareComputing = value; },
    setHeteroclinicComputing: (value) => { state.heteroclinicComputing = value; },
    artifactLibraryController,
    plotController,
    fetchCr3bpCenterManifold,
    fetchCr3bpCenterManifoldMap,
    fetchCr3bpHeteroclinicConnections,
  });

  const transferActions = createTransferActions({
    workflowTransferDepartureBodyEl: els.workflowTransferDepartureBodyEl,
    workflowTransferArrivalBodyEl: els.workflowTransferArrivalBodyEl,
    workflowTransferDepartureEpochEl: els.workflowTransferDepartureEpochEl,
    workflowTransferArrivalEpochEl: els.workflowTransferArrivalEpochEl,
    workflowTransferPathEl: els.workflowTransferPathEl,
    workflowTransferBranchEl: els.workflowTransferBranchEl,
    workflowTransferRevolutionsEl: els.workflowTransferRevolutionsEl,
    workflowTransferSamplesEl: els.workflowTransferSamplesEl,
    workflowTransferStatusEl: els.workflowTransferStatusEl,
    workflowTransferSummaryEl: els.workflowTransferSummaryEl,
    workflowTransferComputeBtn: els.workflowTransferComputeBtn,
    workflowTransferSeedBtn: els.workflowTransferSeedBtn,
    workflowTransferRunBtn: els.workflowTransferRunBtn,
    appendWorkflowLog: logger.append,
    setMiniStatus,
    artifactLibraryController,
    fetchLambertPorkchop,
    fetchLambertTransfer,
    getSimulationController: () => simulationController,
    plotController,
  });

  const { generateOrbitFamilyArtifact, computeOrbitArtifact } = orbitActions;
  const { computeManifoldArtifact } = manifoldActions;
  const { computeCenterManifoldArtifact, computePoincareMapArtifact, computeHeteroclinicWorkflow } = analysisActions;
  const { computeLambertTransferArtifact, seedLambertTransferToSimulation } = transferActions;
  actions = {
    generateOrbitFamilyArtifact,
    computeOrbitArtifact,
    computeLambertTransferArtifact,
    computeManifoldArtifact,
    computeCenterManifoldArtifact,
    computePoincareMapArtifact,
  };

  // ── IC generation & Poincare lift ─────────────────────────────────
  const icWorkflow = createIcWorkflow({
    state,
    logger,
    overlays,
    els,
    setIcStatus: (...args) => setIcStatus(...args),
    updateArtifactStates: () => updateArtifactStates(),
    getSimulationController: () => simulationController,
    artifactLibraryController,
    buildCr3bpSeedRequest,
    workflowSessionId,
    fetchCr3bpInitialCondition,
    fetchCr3bpCenterManifoldMapLiftPoint,
  });
  runIcGeneration = icWorkflow.runIcGeneration;

  // ── Model / frame synchronisation ─────────────────────────────────
  const modelFrameSync = createModelFrameSync({
    els,
    librationController,
    overlays,
    updateArtifactStates: () => updateArtifactStates(),
    getFrameController: () => frameController,
    getWorkflowController: () => workflowController,
  });
  const { syncCr3bpFrameVisibility, syncWorkflowWithModel, syncWorkflowDrawerSections } = modelFrameSync;

  // ── Artifact drawer helpers ───────────────────────────────────────
  function setArtifactDrawerOpen(nextOpen) {
    state.artifactDrawerOpen = Boolean(nextOpen);
    if (els.artifactDrawerEl) {
      els.artifactDrawerEl.classList.toggle("open", state.artifactDrawerOpen);
      els.artifactDrawerEl.setAttribute("aria-hidden", state.artifactDrawerOpen ? "false" : "true");
    }
    if (els.artifactDrawerOpenBtn) {
      els.artifactDrawerOpenBtn.setAttribute("aria-expanded", state.artifactDrawerOpen ? "true" : "false");
    }
    if (state.artifactDrawerOpen && workflowController) {
      workflowController.closeDrawer();
    }
  }

  function moveCr3bpSectionToWorkflowDrawer() {
    if (!els.workflowArtifactIcInputsHostEl || !els.cr3bpIcSectionEl) return;
    if (els.cr3bpIcSectionEl.parentElement === els.workflowArtifactIcInputsHostEl) return;
    els.workflowArtifactIcInputsHostEl.appendChild(els.cr3bpIcSectionEl);
    els.cr3bpIcSectionEl.style.marginTop = "0";
    if (els.cr3bpGenerateBtnEl) els.cr3bpGenerateBtnEl.style.display = "none";
    const librationRow = els.showLibrationBtn?.closest(".row");
    if (librationRow) librationRow.style.display = "none";
    if (els.librationStatusEl) els.librationStatusEl.style.display = "none";
  }

  // ── Simulation & frame controllers ────────────────────────────────
  plotController.bindPhaseAxisHandlers(getLastResult);
  bindGlobalPlaybackControls();

  simulationController = createSimulationFormController({
    root: document,
    focusOnBody,
    renderResults: (result, context = {}) => {
      const nextCentralBody = context.centralBody;
      if (typeof nextCentralBody === "string" && els.frameBodyEl.querySelector(`option[value="${nextCentralBody}"]`)) {
        els.frameBodyEl.value = nextCentralBody;
        state.currentReferenceBody = nextCentralBody;
      }
      setLastResult(result);
      plotController.renderResults(result, {
        frameType: state.currentFrameType,
        referenceBody: state.currentReferenceBody,
      });
    },
    handleSimulationResult,
    onPlaybackReady: (times) => setupPlaybackUI(times, (t) => plotController.updateGroundTrackMarker(t)),
    addSpacecraftFocusButton,
    bodyColors,
    bodyMuFallback,
    cr3bpSystems: CR3BP_SYSTEMS,
    presets,
    simulateRequest: runSimulation,
    cr3bpInitialConditionRequest: (payload) =>
      fetchCr3bpInitialCondition({ ...payload, session_id: workflowSessionId }),
    onFrameBodyOptionsChange: (bodyNames) => {
      if (!frameController) return;
      frameController.setAvailableBodyNames(bodyNames);
      frameController.populateFrameBodySelect();
    },
    onRunComplete: async ({ context }) => {
      if (workflowController) workflowController.openDrawer();
      setArtifactDrawerOpen(false);
      const isCr3bpRun = context?.selectedModel?.id === "cr3bp";
      if (isCr3bpRun && els.frameSelectEl.value !== "cr3bp_rotating") {
        els.frameSelectEl.value = "cr3bp_rotating";
      }
      if (isCr3bpRun && context?.centralBody) {
        const systemSpec = simulationController.getCr3bpSystemSpec(context.centralBody);
        const primary = systemSpec?.primary;
        if (typeof primary === "string" && els.frameBodyEl.querySelector(`option[value="${primary}"]`)) {
          els.frameBodyEl.value = primary;
          state.currentReferenceBody = primary;
        }
      }
      if (frameController) await frameController.handleFrameSelectChange();
      if (isCr3bpRun && librationController.isVisible()) {
        await librationController.showCurrentSystem({ artifactIdForSystem: artifactLibraryController.librationArtifactId });
      }
    },
    onSimulationError: ({ error }) => {
      alert(`Simulation failed: ${error.message}`);
    },
  });

  frameController = createFrameControlsController({
    root: document,
    setReferenceFrame,
    bodyColors,
    onFrameApplied: async ({ frameType, referenceBody, result }) => {
      state.currentFrameType = frameType;
      state.currentReferenceBody = referenceBody;
      if (state.currentFrameType !== "cr3bp_rotating") {
        librationController.clearOverlay();
        overlays.clearOrbitOverlay();
        overlays.clearOrbitFamilyOverlay();
        overlays.clearManifoldOverlay();
        overlays.hidePoincareMapPanel();
      } else if (librationController.isVisible()) {
        void librationController.showCurrentSystem({ artifactIdForSystem: artifactLibraryController.librationArtifactId }).catch(() => {});
        if (overlays.getOrbitData()?.states?.length) overlays.showOrbitOverlay();
        if (overlays.getOrbitFamilyData()?.trajectories?.length) overlays.showOrbitFamilyOverlay();
        if (overlays.getManifoldData()?.trajectories?.length) overlays.showManifoldOverlay();
        if (overlays.getPoincareData()?.points?.length) overlays.showPoincareMapPanel();
      }
      const prior = getLastResult();
      if (!prior) return;
      const merged = result && result.trajectory_states && result.trajectory_times
        ? { ...prior, states: result.trajectory_states, times: result.trajectory_times, ground_track_terminator: result.ground_track_terminator }
        : { ...prior };
      setLastResult(merged);
      plotController.renderResults(merged, {
        frameType: state.currentFrameType,
        referenceBody: state.currentReferenceBody,
      });
    },
  });

  // ── Bind events & initialise controllers ──────────────────────────
  simulationController.bindEvents();
  frameController.bindEvents();

  workflowController = createWorkflowController({
    elements: { dynType: els.dynTypeEl, modelSelect: els.modelSelectEl },
  });
  workflowController.selectWorkflow("general");

  artifactLibraryController.loadArtifactLibrary();
  artifactLibraryController.renderArtifactLibrary();
  void artifactLibraryController.ensureLibrationArtifactsOnLoad();

  setArtifactDrawerOpen(false);
  if (els.artifactDrawerOpenBtn) {
    els.artifactDrawerOpenBtn.addEventListener("click", () => setArtifactDrawerOpen(!state.artifactDrawerOpen));
  }
  if (els.workflowDrawerOpenBtn) {
    els.workflowDrawerOpenBtn.addEventListener("click", () => setArtifactDrawerOpen(false));
  }
  if (els.workflowDrawerCloseBtn) {
    els.workflowDrawerCloseBtn.addEventListener("click", () => setArtifactDrawerOpen(false));
  }

  const workflowDrawerEl = document.getElementById("workflowDrawer");
  if (workflowDrawerEl) {
    workflowDrawerEl.addEventListener("click", (event) => {
      const target = event.target instanceof Element ? event.target : null;
      const sectionToggle = target?.closest(".workflow-section-toggle");
      const sectionHeader = target?.closest(".workflow-section-header");
      if (sectionToggle || sectionHeader) {
        const section = (sectionToggle ?? sectionHeader)?.closest(".workflow-section");
        if (section) {
          const collapsed = section.classList.toggle("collapsed");
          const btn = section.querySelector(".workflow-section-toggle");
          if (btn) {
            btn.setAttribute("aria-expanded", String(!collapsed));
            btn.setAttribute("aria-label", collapsed ? "Expand" : "Collapse");
            btn.setAttribute("title", collapsed ? "Expand" : "Collapse");
          }
          return;
        }
      }
      const toggle = target?.closest(".workflow-artifact-toggle");
      const header = target?.closest(".workflow-artifact-row-header");
      if (!toggle && !header) return;
      const row = (toggle ?? header)?.closest(".workflow-artifact-row");
      if (!row) return;
      const collapsed = row.classList.toggle("collapsed");
      const btn = row.querySelector(".workflow-artifact-toggle");
      if (btn) {
        btn.setAttribute("aria-expanded", String(!collapsed));
        btn.setAttribute("aria-label", collapsed ? "Expand" : "Collapse");
        btn.setAttribute("title", collapsed ? "Expand" : "Collapse");
      }
    });
  }
  if (els.artifactDrawerCloseBtn) {
    els.artifactDrawerCloseBtn.addEventListener("click", () => setArtifactDrawerOpen(false));
  }

  artifactLibraryController.bindEvents({
    onClearAll: () => {
      clearCr3bpOrbit();
      clearCr3bpOrbitFamily();
      clearCr3bpManifold();
      clearTransferArcs();
      clearLibrationPoints();
      overlays.setVisiblePoincareArtifactId(null);
      overlays.hidePoincareMapPanel();
      overlays.clearHeteroclinicData();
      refreshOverlayFlagsFromLibrary();
      updateArtifactStates();
    },
  });

  moveCr3bpSectionToWorkflowDrawer();
  syncWorkflowDrawerSections();

  els.dynTypeEl.addEventListener("change", syncWorkflowWithModel);
  els.dynTypeEl.addEventListener("change", syncWorkflowDrawerSections);

  document.addEventListener("leibniz:cr3bp-ic-generated", (event) => {
    state.icGenerated = true;
    const detail = event?.detail;
    if (detail && Number.isFinite(Number(detail.period_nd))) {
      state.latestIcPeriodNd = Number(detail.period_nd);
    }
    updateArtifactStates();
  });

  els.modelSelectEl.addEventListener("change", () => {
    syncCr3bpFrameVisibility();
    syncWorkflowWithModel();
    syncWorkflowDrawerSections();
  });

  if (els.showLibrationBtn) {
    els.showLibrationBtn.addEventListener("click", () => {
      void librationController.showCurrentSystem({ artifactIdForSystem: artifactLibraryController.librationArtifactId }).catch((error) => {
        librationController.setStatus(error instanceof Error ? error.message : String(error), true);
      });
    });
  }
  if (els.clearLibrationBtn) {
    els.clearLibrationBtn.addEventListener("click", () => librationController.clearOverlay());
  }

  bindArtifactButtons({
    elements: {
      workflowArtifactIcGenerateBtn: els.workflowArtifactIcGenerateBtn,
      workflowArtifactIcRefreshBtn: els.workflowArtifactIcRefreshBtn,
      workflowArtifactIcClearBtn: els.workflowArtifactIcClearBtn,
      workflowArtifactLibrationShowBtn: els.workflowArtifactLibrationShowBtn,
      workflowArtifactLibrationHideBtn: els.workflowArtifactLibrationHideBtn,
      workflowArtifactLibrationRefreshBtn: els.workflowArtifactLibrationRefreshBtn,
      workflowArtifactLibrationClearBtn: els.workflowArtifactLibrationClearBtn,
      workflowArtifactFamilyGenerateBtn: els.workflowArtifactFamilyGenerateBtn,
      workflowArtifactFamilyShowBtn: els.workflowArtifactFamilyShowBtn,
      workflowArtifactFamilyHideBtn: els.workflowArtifactFamilyHideBtn,
      workflowArtifactFamilyRefreshBtn: els.workflowArtifactFamilyRefreshBtn,
      workflowArtifactFamilyClearBtn: els.workflowArtifactFamilyClearBtn,
      workflowArtifactOrbitComputeBtn: els.workflowArtifactOrbitComputeBtn,
      workflowArtifactOrbitShowBtn: els.workflowArtifactOrbitShowBtn,
      workflowArtifactOrbitHideBtn: els.workflowArtifactOrbitHideBtn,
      workflowArtifactOrbitRefreshBtn: els.workflowArtifactOrbitRefreshBtn,
      workflowArtifactOrbitClearBtn: els.workflowArtifactOrbitClearBtn,
      workflowArtifactManifoldComputeBtn: els.workflowArtifactManifoldComputeBtn,
      workflowArtifactManifoldShowBtn: els.workflowArtifactManifoldShowBtn,
      workflowArtifactManifoldHideBtn: els.workflowArtifactManifoldHideBtn,
      workflowArtifactManifoldRefreshBtn: els.workflowArtifactManifoldRefreshBtn,
      workflowArtifactManifoldClearBtn: els.workflowArtifactManifoldClearBtn,
      workflowArtifactCenterComputeBtn: els.workflowArtifactCenterComputeBtn,
      workflowArtifactCenterRefreshBtn: els.workflowArtifactCenterRefreshBtn,
      workflowArtifactCenterClearBtn: els.workflowArtifactCenterClearBtn,
      workflowArtifactPoincareComputeBtn: els.workflowArtifactPoincareComputeBtn,
      workflowArtifactPoincareShowBtn: els.workflowArtifactPoincareShowBtn,
      workflowArtifactPoincareHideBtn: els.workflowArtifactPoincareHideBtn,
      workflowArtifactPoincareRefreshBtn: els.workflowArtifactPoincareRefreshBtn,
      workflowArtifactPoincareClearBtn: els.workflowArtifactPoincareClearBtn,
      workflowArtifactHeteroclinicComputeBtn: els.workflowArtifactHeteroclinicComputeBtn,
      workflowArtifactHeteroclinicShowBtn: els.workflowArtifactHeteroclinicShowBtn,
      workflowArtifactHeteroclinicHideBtn: els.workflowArtifactHeteroclinicHideBtn,
      workflowArtifactHeteroclinicRefreshBtn: els.workflowArtifactHeteroclinicRefreshBtn,
      workflowArtifactHeteroclinicClearBtn: els.workflowArtifactHeteroclinicClearBtn,
      workflowArtifactFamilyStatusEl: els.workflowArtifactFamilyStatusEl,
      workflowArtifactOrbitStatusEl: els.workflowArtifactOrbitStatusEl,
      workflowArtifactManifoldStatusEl: els.workflowArtifactManifoldStatusEl,
      workflowArtifactCenterStatusEl: els.workflowArtifactCenterStatusEl,
      workflowArtifactPoincareStatusEl: els.workflowArtifactPoincareStatusEl,
      workflowArtifactHeteroclinicStatusEl: els.workflowArtifactHeteroclinicStatusEl,
      workflowLogStreamEl: els.workflowLogStreamEl,
      workflowLogClearBtn: els.workflowLogClearBtn,
    },
    actions: {
      generateOrbitFamilyArtifact, computeOrbitArtifact, computeManifoldArtifact,
      computeCenterManifoldArtifact, computePoincareMapArtifact, computeHeteroclinicWorkflow,
    },
    overlays,
    librationController,
    artifactLibraryController,
    appendWorkflowLog: logger.append,
    setMiniStatus,
    updateArtifactStates: () => updateArtifactStates(),
    runIcGeneration,
    setIcStatus: (...args) => setIcStatus(...args),
    clearIcState: () => { state.icGenerated = false; },
  });

  if (els.workflowTransferComputeBtn) {
    els.workflowTransferComputeBtn.addEventListener("click", () => {
      void computeLambertTransferArtifact().catch((error) => {
        setMiniStatus(
          els.workflowTransferStatusEl,
          error instanceof Error ? error.message : String(error),
          true,
        );
      });
    });
  }
  if (els.workflowTransferSeedBtn) {
    els.workflowTransferSeedBtn.addEventListener("click", () => {
      void seedLambertTransferToSimulation({ runAfterSeed: false }).catch((error) => {
        setMiniStatus(
          els.workflowTransferStatusEl,
          error instanceof Error ? error.message : String(error),
          true,
        );
      });
    });
  }
  if (els.workflowTransferRunBtn) {
    els.workflowTransferRunBtn.addEventListener("click", () => {
      void seedLambertTransferToSimulation({ runAfterSeed: true }).catch((error) => {
        setMiniStatus(
          els.workflowTransferStatusEl,
          error instanceof Error ? error.message : String(error),
          true,
        );
      });
    });
  }

  if (els.cr3bpLibrationPointEl && els.workflowCenterLibrationPointEl && els.workflowOrbitLibrationPointEl) {
    const syncLibrationPoint = () => {
      els.workflowCenterLibrationPointEl.value = els.cr3bpLibrationPointEl.value;
      els.workflowOrbitLibrationPointEl.value = els.cr3bpLibrationPointEl.value;
    };
    els.cr3bpLibrationPointEl.addEventListener("change", syncLibrationPoint);
    syncLibrationPoint();
  }
  if (els.workflowCenterSectionCoordEl) {
    const syncAxes = () => setPoincareAxisOptions(inferValidAxes(els.workflowCenterSectionCoordEl.value));
    els.workflowCenterSectionCoordEl.addEventListener("change", syncAxes);
    syncAxes();
  }
  if (els.workflowHeteroclinicSectionAxisEl || els.workflowHeteroclinicPlaneCoordXEl || els.workflowHeteroclinicPlaneCoordYEl) {
    const syncSectionPlane = () => syncHeteroclinicPlaneCoordOptions();
    els.workflowHeteroclinicSectionAxisEl?.addEventListener("change", syncSectionPlane);
    els.workflowHeteroclinicPlaneCoordXEl?.addEventListener("change", syncSectionPlane);
    els.workflowHeteroclinicPlaneCoordYEl?.addEventListener("change", syncSectionPlane);
    syncSectionPlane();
  }
  if (els.workflowOrbitFamilyEl) {
    els.workflowOrbitFamilyEl.addEventListener("change", () => {
      syncOrbitFamilyTargetAxisOptions();
      syncOrbitSeedParamVisibility();
    });
  }
  syncOrbitFamilyTargetAxisOptions();
  syncOrbitSeedParamVisibility();

  setupPanelToggle();
  setupSidebarTabs();
  setupWorkflowSubmenus();
  plotController.bindWorkflowPointClick((point) => {
    void icWorkflow.onWorkflowMapPointClick(point);
  });
  setupGlobalHotkeys();

  // ── Load remote data ──────────────────────────────────────────────
  try {
    const models = await fetchModels();
    const allModels = buildVisibleBuiltinModels(models);
    setModels(allModels);
    simulationController.setModels(allModels);
    simulationController.populateModelSelect();
    simulationController.onModelChange();
    syncCr3bpFrameVisibility();
    syncWorkflowWithModel();
    syncWorkflowDrawerSections();
    updateArtifactStates();
  } catch (error) {
    console.error("Failed to load models:", error);
  }

  try {
    const bodies = await fetchBodies();
    setSceneBodyCatalog(bodies);
    setBodyCatalog(bodies);
    simulationController.setBodyCatalog(bodies);
    frameController.setBodyCatalog(bodies);
    simulationController.buildBodyGrid();
    frameController.populateFrameBodySelect();
    if (!simulationController.isCr3bpMode()) {
      simulationController.populateCentralBodySelect();
    }
    const transferBodySelects = [els.workflowTransferDepartureBodyEl, els.workflowTransferArrivalBodyEl];
    for (const selectEl of transferBodySelects) {
      if (!selectEl) continue;
      selectEl.innerHTML = "";
      for (const body of bodies) {
        if (!body?.id) continue;
        const option = document.createElement("option");
        option.value = body.id;
        option.textContent = body.id;
        selectEl.appendChild(option);
      }
    }
    if (els.workflowTransferDepartureBodyEl) els.workflowTransferDepartureBodyEl.value = "earth";
    if (els.workflowTransferArrivalBodyEl) els.workflowTransferArrivalBodyEl.value = "mars";
    const epochValue = String(document.getElementById("epochInput")?.value || "");
    if (els.workflowTransferDepartureEpochEl && !els.workflowTransferDepartureEpochEl.value) {
      els.workflowTransferDepartureEpochEl.value = epochValue;
    }
    if (els.workflowTransferArrivalEpochEl && !els.workflowTransferArrivalEpochEl.value) {
      const baseDate = epochValue ? new Date(`${epochValue}Z`) : new Date();
      const arrivalDate = new Date(baseDate.getTime() + 240 * 86400 * 1000);
      els.workflowTransferArrivalEpochEl.value = arrivalDate.toISOString().slice(0, 19);
    }
    loadInitialView();
  } catch (error) {
    console.warn("Could not load body catalog from backend:", error);
    simulationController.buildBodyGridFallback();
    frameController.populateFrameBodySelect();
    if (!simulationController.isCr3bpMode()) {
      simulationController.populateCentralBodyFallback();
    }
  }
}
