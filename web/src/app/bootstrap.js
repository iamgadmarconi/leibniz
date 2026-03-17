import { createFrameControlsController } from "../ui/frame-controls.js";
import { createPlotController, preloadPlotAssets } from "../ui/plots.js";
import { createSimulationFormController } from "../features/simulation-form/index.js";
import { createWorkflowController } from "./workflows/controller.js";
import { createArtifactLibraryController } from "./artifact-library-controller.js";
import { createOrbitActions } from "./workflows/orbit-actions.js";
import { createManifoldActions } from "./workflows/manifold-actions.js";
import { createAnalysisActions } from "./workflows/analysis-actions.js";
import { createTransferActions, getDefaultSearchRanges } from "./workflows/transfer-actions.js";
import { createFlybyActions } from "./workflows/flyby-actions.js";
import { createOverlayManager } from "./overlay-manager.js";
import { bindArtifactButtons } from "./workflows/artifact-bindings.js";
import {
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
  setMgadsmTrajectoryArc,
  focusOnBody,
  handleSimulationResult,
  initScene,
  loadInitialView,
  previewBodyEphemeris,
  setSceneBodyCatalog,
  setGroundStationGeodata,
  setReferenceFrame,
} from "../runtime/main.js";
import { preloadSceneBackground } from "../runtime/scene/scene.js";
import { preloadBodyAssets } from "../runtime/scene/bodies.js";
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
  fetchTisserandGraph,
  fetchMGAEnumerate,
  fetchMGAOptimize,
  fetchMGADSMOptimize,
  fetchMGAPropagate,
  fetchModels,
  runSimulation,
} from "../data/api-client.js";
import { getBodyDisplayName } from "../features/simulation-form/body-systems.js";
import { CR3BP_SYSTEMS, bodyColors, bodyMuFallback, presets } from "./constants.js";
import { getLastResult, setBodyCatalog, setFormController, setLastResult, setModels } from "./state.js";
import { getRequiredElement, setEpochInputToNow } from "./dom.js";
import { setupGlobalHotkeys } from "./hotkeys.js";
import { createLibrationOverlayController } from "./libration-overlay.js";
import {
  addSpacecraftFocusButton,
  bindGlobalPlaybackControls,
  setupPanelToggle,
  setupPlaybackUI,
  setupSidebarTabs,
  setupWorkspaceTabs,
} from "./ui-setup.js";

import { resolveWorkflowElements } from "./workflow-elements.js";
import { createWorkflowState, parsePositiveNumber, parseInteger } from "./workflow-state.js";
import { createWorkflowLogger } from "./workflow-log.js";
import { setMiniStatus, createArtifactUISync } from "./artifact-ui-state.js";
import { buildArtifactLibraryCallbacks } from "./artifact-library-callbacks.js";
import { createIcWorkflow } from "./ic-generation.js";
import { createModelFrameSync } from "./model-frame-sync.js";
import { createWorkflowPanelController } from "./workflows/panel-controller.js";

const ARTIFACT_LIBRARY_STORAGE_KEY = "leibniz:workflow-artifacts:v2";

function createStartupProgressReporter(loading) {
  let status = "Preparing mission control";
  let detail = "Warming textures, models, and cached startup data.";

  function sync(nextStatus = status, nextDetail = detail) {
    status = nextStatus;
    detail = nextDetail;
    if (loading?.setState) loading.setState({ status, detail });
  }

  return {
    update(_stage, _value, nextStatus = status, nextDetail = detail) {
      sync(nextStatus, nextDetail);
    },
    complete(_stage, nextStatus = status, nextDetail = detail) {
      sync(nextStatus, nextDetail);
    },
  };
}

function buildVisibleBuiltinModels(models) {
  const hiddenModelIds = new Set(["n_body", "hamiltonian", "polynomial_hamiltonian"]);
  const visibleModels = (Array.isArray(models) ? models : [])
    .filter((model) => model && !hiddenModelIds.has(String(model.id || "").toLowerCase()));
  const nbodyModel = { id: "nbody", name: "N-Body (Solar System)", params: [] };
  return [...visibleModels, nbodyModel];
}

export async function initApp(options = {}) {
  const { loading = null } = options;
  const workflowSessionId = (globalThis.crypto && typeof globalThis.crypto.randomUUID === "function")
    ? globalThis.crypto.randomUUID()
    : `wf-${Date.now().toString(36)}-${Math.random().toString(36).slice(2, 10)}`;
  const startup = createStartupProgressReporter(loading);

  startup.update("scene", 0.05, "Starting 3D renderer", "Preparing the scene canvas and renderer.");
  const backgroundPreloadPromise = preloadSceneBackground().then(() => {
    startup.complete("background");
  });
  const plotAssetPreloadPromise = preloadPlotAssets({
    onProgress: ({ completed, total, label }) => {
      startup.update(
        "plots",
        total > 0 ? completed / total : 1,
        "Caching plot textures",
        `Loading ${label}.`,
      );
    },
  }).then(() => {
    startup.complete("plots");
  });

  await initScene(document);
  startup.complete("scene", "Renderer ready", "Scene online. Loading startup data.");
  setEpochInputToNow();

  // ── DOM elements & mutable state ──────────────────────────────────
  const els = resolveWorkflowElements();
  const state = createWorkflowState(els.frameSelectEl, els.frameBodyEl);
  const logger = createWorkflowLogger(els.workflowLogStreamEl);

  // Deferred controller references (assigned after creation below)
  let frameController = null;
  let workflowController = null;
  let workflowPanelController = null;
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

  const {
    callbacks: artLibCallbacks,
    refreshOverlayFlagsFromLibrary,
    getArtifactActionSpecs,
    onArtifactAction,
  } = buildArtifactLibraryCallbacks({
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
    openWorkflowArtifactPanel,
    scene: {
      setCr3bpOrbitFamily, setCr3bpOrbit, setCr3bpManifold,
      clearCr3bpOrbitFamilyOverlay, clearCr3bpOrbitOverlay, clearCr3bpManifoldOverlay,
      setLibrationPoints,
      setTransferArc,
      setMgadsmTrajectoryArc,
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
    getArtifactActionSpecs,
    onArtifactAction,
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
      targetJacobi: els.workflowOrbitTargetJacobiFieldEl,
      targetParameterEl: els.workflowFamilyTargetParameterEl,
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
      workflowOrbitTargetJacobiEl: els.workflowOrbitTargetJacobiEl,
      workflowFamilyTargetParameterEl: els.workflowFamilyTargetParameterEl,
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
      cr3bpTargetJacobiEl: els.cr3bpTargetJacobiEl,
    });

  // ── Workflow actions ──────────────────────────────────────────────
  const orbitActions = createOrbitActions({
    workflowSessionId,
    centralBodyEl: els.centralBodyEl,
    workflowOrbitFamilyEl: els.workflowOrbitFamilyEl,
    workflowFamilyTargetParameterEl: els.workflowFamilyTargetParameterEl,
    workflowOrbitTargetJacobiEl: els.workflowOrbitTargetJacobiEl,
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
    workflowManifoldIntegrationFractionEl: els.workflowManifoldIntegrationFractionEl,
    workflowManifoldPropagationStepsEl: els.workflowManifoldPropagationStepsEl,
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
    workflowPoincareSeedingEl: els.workflowPoincareSeedingEl,
    workflowPoincareNSeedsEl: els.workflowPoincareNSeedsEl,
    workflowPoincareIterationsEl: els.workflowPoincareIterationsEl,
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
    workflowTransferDepartureRangeEl: els.workflowTransferDepartureRangeEl,
    workflowTransferArrivalRangeEl: els.workflowTransferArrivalRangeEl,
    workflowTransferSelectedDepartureEpochEl: els.workflowTransferSelectedDepartureEpochEl,
    workflowTransferSelectedArrivalEpochEl: els.workflowTransferSelectedArrivalEpochEl,
    workflowTransferPlotViewEl: els.workflowTransferPlotViewEl,
    workflowTransferProgradeEl: els.workflowTransferProgradeEl,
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
    getEpochInputElement: () => simulationController?.getEpochInputElement?.(),
    plotController,
  });

  const flybyActions = createFlybyActions({
    appendWorkflowLog: logger.append,
    setMiniStatus,
    plotController,
    artifactLibraryController,
    fetchTisserandGraph,
    fetchMGAEnumerate,
    fetchMGAOptimize,
    fetchMGADSMOptimize,
    fetchMGAPropagate,
    handleSimulationResult,
    setupPlaybackUI: (times) => setupPlaybackUI(times, (t) => plotController.updateGroundTrackMarker(t)),
    addSpacecraftFocusButton,
    setMgadsmTrajectoryArc,
    getSimulationController: () => simulationController,
    getEpochInputElement: () => simulationController?.getEpochInputElement?.(),
    els,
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
    computeHeteroclinicWorkflow,
    computeTisserandGraph: flybyActions.computeTisserandGraph,
    optimizeMGASequence: flybyActions.optimizeMGASequence,
    optimizeMGADSMSequence: flybyActions.optimizeMGADSMSequence,
    enumerateMGASequences: flybyActions.enumerateMGASequences,
    enumerateMGADSMSequences: flybyActions.enumerateMGADSMSequences,
    restoreMgadsmSolutionArtifact: flybyActions.restoreMgadsmSolutionArtifact,
    seedMgaSolutionToSimulation: flybyActions.seedMgaSolutionToSimulation,
    seedMgadsmSolutionToSimulation: flybyActions.seedMgadsmSolutionToSimulation,
    propagateAndRenderMgaSolution: flybyActions.propagateAndRenderMgaSolution,
    propagateAndRenderMgadsmSolution: flybyActions.propagateAndRenderMgadsmSolution,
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
    const mainEl = document.querySelector(".main");
    if (mainEl) mainEl.classList.toggle("artifact-drawer-open", state.artifactDrawerOpen);
  }

  function openWorkflowArtifactPanel({ menuGroup, tabId }) {
    if (els.dynTypeEl.value !== "builtin") {
      els.dynTypeEl.value = "builtin";
      els.dynTypeEl.dispatchEvent(new Event("change"));
    }
    if (els.modelSelectEl.value !== "cr3bp" && els.modelSelectEl.querySelector('option[value="cr3bp"]')) {
      els.modelSelectEl.value = "cr3bp";
      els.modelSelectEl.dispatchEvent(new Event("change"));
    }
    workflowController?.openDrawer();
    const cr3bpPanel = menuGroup === "orbit" ? "orbit" : menuGroup === "center" ? "center" : null;
    if (cr3bpPanel) {
      workflowPanelController?.selectTool("cr3bp", cr3bpPanel);
    }
    workflowPanelController?.activateSubmenu(menuGroup, tabId, { scrollIntoView: true });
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
    previewBodyEphemeris: async (bodyEphemeris, times, epoch) => {
      // Always apply the incoming ephemeris first (handles the no-simulation
      // case and gives the render loop valid positions to work with).
      await previewBodyEphemeris(bodyEphemeris, times, epoch);

      // When a simulation has been run the scene is in a specific reference
      // frame (e.g. body-inertial around Earth).  The preview ephemeris from
      // /api/ephemeris is always sun-inertial, which creates a frame mismatch
      // — body positions reset to heliocentric while the spacecraft trajectory
      // stays in the old frame.  Re-applying the current frame fixes this:
      // the server's cached result (updated by the ephemeris call above) is
      // re-framed and the entire scene is restored to the correct frame.
      if (getLastResult()) {
        try {
          await setReferenceFrame(state.currentFrameType, state.currentReferenceBody);
        } catch {
          // Reframe failure is non-critical — scene stays in sun-inertial.
        }
      }
    },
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
    onRunComplete: async ({ result, context }) => {
      const isCr3bpRun = context?.selectedModel?.id === "cr3bp";
      const isBodyOnlyNbodyRun = context?.selectedModel?.id === "nbody"
        && !(Array.isArray(result?.states) && result.states.length >= 2);
      if (isCr3bpRun && els.frameSelectEl.value !== "cr3bp_rotating") {
        els.frameSelectEl.value = "cr3bp_rotating";
      } else if (!isCr3bpRun && els.frameSelectEl.value === "cr3bp_rotating") {
        els.frameSelectEl.value = isBodyOnlyNbodyRun ? "sun_inertial" : "body_inertial";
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
    onGroundStationCatalogLoaded: (stations) => setGroundStationGeodata(stations),
    onSimulationError: ({ error }) => {
      alert(`Simulation failed: ${error.message}`);
    },
  });
  setFormController(simulationController);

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
        overlays.hideHeteroclinicMapPanel();
      } else if (librationController.isVisible()) {
        void librationController.showCurrentSystem({ artifactIdForSystem: artifactLibraryController.librationArtifactId }).catch(() => {});
        if (overlays.getOrbitData()?.states?.length) overlays.showOrbitOverlay();
        if (overlays.getOrbitFamilyData()?.trajectories?.length) overlays.showOrbitFamilyOverlay();
        if (overlays.getManifoldData()?.trajectories?.length) overlays.showManifoldOverlay();
        if (overlays.getPoincareData()?.points?.length) overlays.showPoincareMapPanel();
        if (overlays.getHeteroclinicData()) overlays.showHeteroclinicMapPanel();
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

  const workspaceController = setupWorkspaceTabs();
  workflowController = createWorkflowController({
    elements: { dynType: els.dynTypeEl, modelSelect: els.modelSelectEl },
    getWorkspaceController: () => workspaceController,
  });
  workflowController.selectWorkflow("general");

  await artifactLibraryController.loadArtifactLibrary();
  artifactLibraryController.renderArtifactLibrary();
  void artifactLibraryController.ensureLibrationArtifactsOnLoad();

  setArtifactDrawerOpen(false);
  if (els.artifactDrawerOpenBtn) {
    els.artifactDrawerOpenBtn.addEventListener("click", () => setArtifactDrawerOpen(!state.artifactDrawerOpen));
  }

  workflowPanelController = createWorkflowPanelController({
    root: els.workspaceWorkflowWrapEl,
  });
  workflowPanelController.syncInitialState();
  workflowPanelController.bindEvents();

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
  els.workflowFamilyTargetParameterEl?.addEventListener("change", () => {
    syncOrbitSeedParamVisibility();
  });
  syncOrbitFamilyTargetAxisOptions();
  syncOrbitSeedParamVisibility();

  setupPanelToggle();
  setupSidebarTabs();
  plotController.bindWorkflowPointClick((point) => {
    void (async () => {
      const handled = await transferActions.onWorkflowPointClick(point);
      if (!handled) {
        const flybyHandled = await flybyActions.onWorkflowPointClick(point);
        if (!flybyHandled) {
          await icWorkflow.onWorkflowMapPointClick(point);
        }
      }
    })();
  });
  setupGlobalHotkeys();

  // ── Load remote data ──────────────────────────────────────────────
  startup.update("models", 0.1, "Loading startup data", "Fetching model catalog.");
  startup.update("bodies", 0.1, "Loading startup data", "Fetching body catalog.");
  const [modelsResult, bodiesResult] = await Promise.allSettled([
    fetchModels(),
    fetchBodies(),
  ]);

  if (modelsResult.status === "fulfilled") {
    const models = modelsResult.value;
    const allModels = buildVisibleBuiltinModels(models);
    setModels(allModels);
    simulationController.setModels(allModels);
    simulationController.populateModelSelect();
    simulationController.onModelChange();
    syncCr3bpFrameVisibility();
    syncWorkflowWithModel();
    syncWorkflowDrawerSections();
    updateArtifactStates();
    startup.complete("models", "Loading startup data", "Model catalog ready.");
  } else {
    startup.complete("models", "Loading startup data", "Model catalog unavailable; continuing with existing defaults.");
    console.error("Failed to load models:", modelsResult.reason);
  }

  if (bodiesResult.status === "fulfilled") {
    const bodies = bodiesResult.value;
    setSceneBodyCatalog(bodies);
    setBodyCatalog(bodies);
    simulationController.setBodyCatalog(bodies);
    frameController.setBodyCatalog(bodies);
    flybyActions.setBodyCatalog(bodies);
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
        option.textContent = getBodyDisplayName(body, bodies);
        selectEl.appendChild(option);
      }
    }
    if (els.workflowTransferDepartureBodyEl) els.workflowTransferDepartureBodyEl.value = "earth";
    if (els.workflowTransferArrivalBodyEl) els.workflowTransferArrivalBodyEl.value = "mars";
    transferActions.setSearchRanges(getDefaultSearchRanges());
    startup.complete("bodies", "Caching 3D textures", "Body catalog ready. Warming mesh and texture caches.");
    void simulationController.loadGroundStationCatalog?.();
    const coreBodyIds = bodies.map((b) => b?.id || b?.name).filter((id) => id && !/^ast_\d+$/i.test(id) && !/^comet_/i.test(id) && !/^gs_/i.test(id));
    await Promise.all([
      backgroundPreloadPromise,
      plotAssetPreloadPromise,
      preloadBodyAssets({
        bodyIds: coreBodyIds,
        onProgress: ({ completed, total, label }) => {
          startup.update(
            "bodyAssets",
            total > 0 ? completed / total : 1,
            "Caching 3D textures",
            `Loading ${label}.`,
          );
        },
      }).then(() => {
        startup.complete("bodyAssets", "Building initial scene", "Textures and meshes cached.");
      }),
    ]);
    startup.update("initialView", 0.2, "Building initial scene", "Fetching ephemeris and placing bodies.");
    await loadInitialView();
    startup.complete("initialView", "Startup complete", "Mission control is ready.");
  } else {
    const error = bodiesResult.reason;
    console.warn("Could not load body catalog from backend:", error);
    simulationController.buildBodyGridFallback();
    frameController.populateFrameBodySelect();
    if (!simulationController.isCr3bpMode()) {
      simulationController.populateCentralBodyFallback();
    }
    startup.complete("bodies", "Startup fallback", "Body catalog unavailable; using fallback controls.");
    startup.complete("bodyAssets", "Startup fallback", "Skipping startup cache warmup.");
    await Promise.allSettled([backgroundPreloadPromise, plotAssetPreloadPromise]);
    startup.complete("initialView", "Startup complete", "Fallback startup is ready.");
  }
}
