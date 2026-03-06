import { createFrameControlsController } from "../ui/frame-controls.js";
import { createPlotController } from "../ui/plots.js";
import { createSimulationFormController } from "../features/simulation-form/index.js";
import { createWorkflowController } from "./workflows/controller.js";
import { createArtifactLibraryController } from "./artifact-library-controller.js";
import { createOrbitActions } from "./workflows/orbit-actions.js";
import { createManifoldActions } from "./workflows/manifold-actions.js";
import { createAnalysisActions } from "./workflows/analysis-actions.js";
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
  clearCr3bpManifoldOverlay,
  clearCr3bpOrbit,
  clearCr3bpOrbitOverlay,
  clearCr3bpOrbitFamily,
  clearCr3bpOrbitFamilyOverlay,
  setLibrationPoints,
  setCr3bpManifold,
  setCr3bpOrbit,
  setCr3bpOrbitFamily,
  focusOnBody,
  handleSimulationResult,
  initScene,
  loadInitialView,
  setSceneBodyCatalog,
  setReferenceFrame,
} from "../runtime/main.js";
import {
  fetchBodies,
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
import {
  CR3BP_SYSTEMS,
  bodyColors,
  bodyMuFallback,
  presets,
} from "./constants.js";
import {
  getLastResult,
  setBodyCatalog,
  setLastResult,
  setModels,
} from "./state.js";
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

export async function initApp() {
  const workflowSessionId = (globalThis.crypto && typeof globalThis.crypto.randomUUID === "function")
    ? globalThis.crypto.randomUUID()
    : `wf-${Date.now().toString(36)}-${Math.random().toString(36).slice(2, 10)}`;
  await initScene(document);
  setEpochInputToNow();
  const frameSelectEl = getRequiredElement("frameSelect");
  const frameBodyEl = getRequiredElement("frameBody");
  const dynTypeEl = getRequiredElement("dynType");
  const modelSelectEl = getRequiredElement("modelSelect");
  const centralBodyEl = getRequiredElement("centralBody");
  const cr3bpGenerateBtnEl = document.getElementById("cr3bpGenerateBtn");
  const showLibrationBtn = document.getElementById("cr3bpShowLibrationBtn");
  const clearLibrationBtn = document.getElementById("cr3bpClearLibrationBtn");
  const librationStatusEl = document.getElementById("cr3bpLibrationStatus");
  const cr3bpIcStatusEl = document.getElementById("cr3bpIcStatus");
  const workflowCr3bpSectionEl = document.getElementById("workflowCr3bpSection");
  const workflowArtifactIcInputsHostEl = document.getElementById("workflowArtifactIcInputsHost");
  const workflowEmptyStateEl = document.getElementById("workflowEmptyState");
  const cr3bpIcSectionEl = document.getElementById("cr3bpIcSection");
  const workflowArtifactIcStateEl = document.getElementById("workflowArtifactIcState");
  const workflowArtifactLibrationStateEl = document.getElementById("workflowArtifactLibrationState");
  const workflowArtifactIcGenerateBtn = document.getElementById("workflowArtifactIcGenerateBtn");
  const workflowArtifactIcRefreshBtn = document.getElementById("workflowArtifactIcRefreshBtn");
  const workflowArtifactIcClearBtn = document.getElementById("workflowArtifactIcClearBtn");
  const workflowArtifactLibrationShowBtn = document.getElementById("workflowArtifactLibrationShowBtn");
  const workflowArtifactLibrationHideBtn = document.getElementById("workflowArtifactLibrationHideBtn");
  const workflowArtifactLibrationRefreshBtn = document.getElementById("workflowArtifactLibrationRefreshBtn");
  const workflowArtifactLibrationClearBtn = document.getElementById("workflowArtifactLibrationClearBtn");
  const workflowArtifactFamilyStateEl = document.getElementById("workflowArtifactFamilyState");
  const workflowArtifactOrbitStateEl = document.getElementById("workflowArtifactOrbitState");
  const workflowArtifactOrbitComputeBtn = document.getElementById("workflowArtifactOrbitComputeBtn");
  const workflowArtifactOrbitShowBtn = document.getElementById("workflowArtifactOrbitShowBtn");
  const workflowArtifactOrbitHideBtn = document.getElementById("workflowArtifactOrbitHideBtn");
  const workflowArtifactOrbitRefreshBtn = document.getElementById("workflowArtifactOrbitRefreshBtn");
  const workflowArtifactOrbitClearBtn = document.getElementById("workflowArtifactOrbitClearBtn");
  const workflowArtifactOrbitStatusEl = document.getElementById("workflowArtifactOrbitStatus");
  const workflowArtifactFamilyGenerateBtn = document.getElementById("workflowArtifactFamilyGenerateBtn");
  const workflowArtifactFamilyShowBtn = document.getElementById("workflowArtifactFamilyShowBtn");
  const workflowArtifactFamilyHideBtn = document.getElementById("workflowArtifactFamilyHideBtn");
  const workflowArtifactFamilyRefreshBtn = document.getElementById("workflowArtifactFamilyRefreshBtn");
  const workflowArtifactFamilyClearBtn = document.getElementById("workflowArtifactFamilyClearBtn");
  const workflowArtifactFamilyStatusEl = document.getElementById("workflowArtifactFamilyStatus");
  const workflowArtifactManifoldStateEl = document.getElementById("workflowArtifactManifoldState");
  const workflowArtifactManifoldComputeBtn = document.getElementById("workflowArtifactManifoldComputeBtn");
  const workflowArtifactManifoldShowBtn = document.getElementById("workflowArtifactManifoldShowBtn");
  const workflowArtifactManifoldHideBtn = document.getElementById("workflowArtifactManifoldHideBtn");
  const workflowArtifactManifoldRefreshBtn = document.getElementById("workflowArtifactManifoldRefreshBtn");
  const workflowArtifactManifoldClearBtn = document.getElementById("workflowArtifactManifoldClearBtn");
  const workflowArtifactManifoldStatusEl = document.getElementById("workflowArtifactManifoldStatus");
  const workflowArtifactCenterStateEl = document.getElementById("workflowArtifactCenterState");
  const workflowArtifactCenterComputeBtn = document.getElementById("workflowArtifactCenterComputeBtn");
  const workflowArtifactCenterRefreshBtn = document.getElementById("workflowArtifactCenterRefreshBtn");
  const workflowArtifactCenterClearBtn = document.getElementById("workflowArtifactCenterClearBtn");
  const workflowArtifactCenterStatusEl = document.getElementById("workflowArtifactCenterStatus");
  const workflowArtifactPoincareStateEl = document.getElementById("workflowArtifactPoincareState");
  const workflowArtifactPoincareComputeBtn = document.getElementById("workflowArtifactPoincareComputeBtn");
  const workflowArtifactPoincareShowBtn = document.getElementById("workflowArtifactPoincareShowBtn");
  const workflowArtifactPoincareHideBtn = document.getElementById("workflowArtifactPoincareHideBtn");
  const workflowArtifactPoincareRefreshBtn = document.getElementById("workflowArtifactPoincareRefreshBtn");
  const workflowArtifactPoincareClearBtn = document.getElementById("workflowArtifactPoincareClearBtn");
  const workflowArtifactPoincareStatusEl = document.getElementById("workflowArtifactPoincareStatus");
  const workflowArtifactHeteroclinicStateEl = document.getElementById("workflowArtifactHeteroclinicState");
  const workflowArtifactHeteroclinicComputeBtn = document.getElementById("workflowArtifactHeteroclinicComputeBtn");
  const workflowArtifactHeteroclinicShowBtn = document.getElementById("workflowArtifactHeteroclinicShowBtn");
  const workflowArtifactHeteroclinicHideBtn = document.getElementById("workflowArtifactHeteroclinicHideBtn");
  const workflowArtifactHeteroclinicRefreshBtn = document.getElementById("workflowArtifactHeteroclinicRefreshBtn");
  const workflowArtifactHeteroclinicClearBtn = document.getElementById("workflowArtifactHeteroclinicClearBtn");
  const workflowArtifactHeteroclinicStatusEl = document.getElementById("workflowArtifactHeteroclinicStatus");
  const workflowHeteroclinicSourceArtifactEl = document.getElementById("workflowHeteroclinicSourceArtifact");
  const workflowHeteroclinicTargetArtifactEl = document.getElementById("workflowHeteroclinicTargetArtifact");
  const workflowHeteroclinicSectionAxisEl = document.getElementById("workflowHeteroclinicSectionAxis");
  const workflowHeteroclinicSectionOffsetEl = document.getElementById("workflowHeteroclinicSectionOffset");
  const workflowHeteroclinicPlaneCoordXEl = document.getElementById("workflowHeteroclinicPlaneCoordX");
  const workflowHeteroclinicPlaneCoordYEl = document.getElementById("workflowHeteroclinicPlaneCoordY");
  const workflowHeteroclinicDirectionEl = document.getElementById("workflowHeteroclinicDirection");
  const workflowHeteroclinicDeltaVTolEl = document.getElementById("workflowHeteroclinicDeltaVTol");
  const workflowHeteroclinicBallisticTolEl = document.getElementById("workflowHeteroclinicBallisticTol");
  const workflowHeteroclinicEps2dEl = document.getElementById("workflowHeteroclinicEps2d");
  const workflowHeteroclinicWorkersEl = document.getElementById("workflowHeteroclinicWorkers");
  const workflowFamilyTargetParameterEl = document.getElementById("workflowFamilyTargetParameter");
  const workflowFamilyStepSizeEl = document.getElementById("workflowFamilyStepSize");
  const workflowFamilyMaxMembersEl = document.getElementById("workflowFamilyMaxMembers");
  const workflowFamilyPropagationStepsEl = document.getElementById("workflowFamilyPropagationSteps");
  const workflowOrbitFamilyEl = document.getElementById("workflowOrbitFamily");
  const workflowOrbitLibrationPointEl = document.getElementById("workflowOrbitLibrationPoint");
  const workflowOrbitZenithEl = document.getElementById("workflowOrbitZenith");
  const workflowOrbitAmplitudeXEl = document.getElementById("workflowOrbitAmplitudeX");
  const workflowOrbitAmplitudeYEl = document.getElementById("workflowOrbitAmplitudeY");
  const workflowOrbitAmplitudeZEl = document.getElementById("workflowOrbitAmplitudeZ");
  const workflowOrbitPhiEl = document.getElementById("workflowOrbitPhi");
  const workflowOrbitPsiEl = document.getElementById("workflowOrbitPsi");
  const workflowOrbitZenithFieldEl = document.getElementById("workflowOrbitZenithField");
  const workflowOrbitAmplitudeXFieldEl = document.getElementById("workflowOrbitAmplitudeXField");
  const workflowOrbitAmplitudeYFieldEl = document.getElementById("workflowOrbitAmplitudeYField");
  const workflowOrbitAmplitudeZFieldEl = document.getElementById("workflowOrbitAmplitudeZField");
  const workflowOrbitPhiFieldEl = document.getElementById("workflowOrbitPhiField");
  const workflowOrbitPsiFieldEl = document.getElementById("workflowOrbitPsiField");
  const workflowManifoldStableEl = document.getElementById("workflowManifoldStable");
  const workflowManifoldDirectionEl = document.getElementById("workflowManifoldDirection");
  const workflowManifoldNumTrajectoriesEl = document.getElementById("workflowManifoldNumTrajectories");
  const workflowManifoldEigenvectorIndexEl = document.getElementById("workflowManifoldEigenvectorIndex");
  const workflowManifoldDisplacementEl = document.getElementById("workflowManifoldDisplacement");
  const workflowCenterDegreeEl = document.getElementById("workflowCenterDegree");
  const workflowCenterLibrationPointEl = document.getElementById("workflowCenterLibrationPoint");
  const workflowCenterEnergyEl = document.getElementById("workflowCenterEnergy");
  const workflowCenterSectionCoordEl = document.getElementById("workflowCenterSectionCoord");
  const workflowPoincareDegreeEl = workflowCenterDegreeEl;
  const workflowPoincareLibrationPointEl = workflowCenterLibrationPointEl;
  const workflowPoincareEnergyEl = workflowCenterEnergyEl;
  const workflowPoincareSectionCoordEl = workflowCenterSectionCoordEl;
  const workflowPoincareAxisXEl = document.getElementById("workflowPoincareAxisX");
  const workflowPoincareAxisYEl = document.getElementById("workflowPoincareAxisY");
  const workflowLogStreamEl = document.getElementById("workflowLogStream");
  const workflowLogClearBtn = document.getElementById("workflowLogClearBtn");
  const workflowDrawerOpenBtn = document.getElementById("workflowDrawerOpen");
  const workflowDrawerCloseBtn = document.getElementById("workflowDrawerClose");
  const artifactDrawerEl = document.getElementById("artifactDrawer");
  const artifactDrawerOpenBtn = document.getElementById("artifactDrawerOpen");
  const artifactDrawerCloseBtn = document.getElementById("artifactDrawerClose");
  const artifactLibraryListEl = document.getElementById("artifactLibraryList");
  const artifactShowAllBtn = document.getElementById("artifactShowAllBtn");
  const artifactHideAllBtn = document.getElementById("artifactHideAllBtn");
  const artifactClearAllBtn = document.getElementById("artifactClearAllBtn");
  const cr3bpFamilyEl = document.getElementById("cr3bpFamily");
  const cr3bpLibrationPointEl = document.getElementById("cr3bpLibrationPoint");
  const cr3bpZenithEl = document.getElementById("cr3bpZenith");
  const cr3bpAmplitudeXEl = document.getElementById("cr3bpAmplitudeX");
  const cr3bpAmplitudeZEl = document.getElementById("cr3bpAmplitudeZ");
  let currentFrameType = frameSelectEl.value || "body_inertial";
  let currentReferenceBody = frameBodyEl.value || "earth";
  let frameController = null;
  let workflowController = null;
  let icGenerated = false;
  let latestIcPeriodNd = null;
  let icGenerating = false;
  let familyGenerating = false;
  let orbitComputing = false;
  let manifoldComputing = false;
  let centerComputing = false;
  let poincareComputing = false;
  let heteroclinicComputing = false;
  let poincareLiftInProgress = false;
  let artifactDrawerOpen = false;
  const ARTIFACT_LIBRARY_STORAGE_KEY = "leibniz:workflow-artifacts:v1";
  let artifactLibraryController = null;

  const librationController = createLibrationOverlayController({
    modelSelectEl,
    centralBodyEl,
    statusEl: librationStatusEl,
    getCurrentFrameType: () => currentFrameType,
    setLibrationPoints,
    clearLibrationPoints,
    getCachedPayloadById: (artifactId) => artifactLibraryController?.getPayloadById(artifactId),
    registerArtifact: (artifact) => artifactLibraryController?.registerArtifact(artifact),
    appendLog: (message) => appendWorkflowLog(message),
    updateArtifactStates: () => updateArtifactStates(),
    loadPoints: (systemId) => fetchCr3bpLibrationPoints({
      system: systemId,
      session_id: workflowSessionId,
    }),
  });

  function parsePositiveNumber(value, fallback = null) {
    const num = Number(value);
    if (!Number.isFinite(num) || num <= 0) return fallback;
    return num;
  }

  function parseInteger(value, fallback = null) {
    const num = Number.parseInt(String(value), 10);
    if (!Number.isFinite(num)) return fallback;
    return num;
  }

  function setMiniStatus(el, text, isError = false) {
    if (!el) return;
    el.textContent = text || "";
    el.style.color = isError ? "var(--danger)" : "var(--muted)";
  }

  function appendWorkflowLog(message) {
    if (!workflowLogStreamEl) return;
    const timestamp = new Date().toISOString().slice(11, 19);
    const line = document.createElement("div");
    line.className = "workflow-log-line";
    line.textContent = `[${timestamp}] ${message}`;
    workflowLogStreamEl.appendChild(line);
    while (workflowLogStreamEl.children.length > 200) {
      workflowLogStreamEl.removeChild(workflowLogStreamEl.firstChild);
    }
    workflowLogStreamEl.scrollTop = workflowLogStreamEl.scrollHeight;
  }

  function appendWorkflowLogs(logs) {
    if (!Array.isArray(logs)) return;
    for (const msg of logs) {
      if (typeof msg === "string" && msg.trim()) appendWorkflowLog(msg.trim());
    }
  }

  function artifactOverlayKey(type, id) {
    return `${type}:${id}`;
  }

  function syncLibrationArtifactContext(systemId) {
    const normalized = String(systemId || "").trim();
    if (!normalized) return;
    if (centralBodyEl.querySelector(`option[value="${normalized}"]`) && centralBodyEl.value !== normalized) {
      centralBodyEl.value = normalized;
      centralBodyEl.dispatchEvent(new Event("change", { bubbles: true }));
    }
    const systemSpec = simulationController?.getCr3bpSystemSpec?.(normalized);
    const primary = typeof systemSpec?.primary === "string" ? systemSpec.primary : "";
    if (primary && frameBodyEl.querySelector(`option[value="${primary}"]`)) {
      frameBodyEl.value = primary;
      currentReferenceBody = primary;
    }
  }

  artifactLibraryController = createArtifactLibraryController({
    storageKey: ARTIFACT_LIBRARY_STORAGE_KEY,
    systemSpecs: CR3BP_SYSTEMS,
    sessionId: workflowSessionId,
    elements: {
      artifactLibraryListEl,
      artifactShowAllBtn,
      artifactHideAllBtn,
      artifactClearAllBtn,
      workflowHeteroclinicSourceArtifactEl,
      workflowHeteroclinicTargetArtifactEl,
    },
    appendWorkflowLog,
    preloadLibrationArtifact: ({ systemId }) => fetchCr3bpLibrationPoints({
      system: systemId,
      session_id: workflowSessionId,
    }),
    onShowArtifact: async ({ item, payload }) => {
      if (item.type === "orbit_family") {
        setCr3bpOrbitFamily(payload.trajectories || [], artifactOverlayKey("family", item.id));
        return null;
      }
      if (item.type === "orbit") {
        setCr3bpOrbit(payload.states || [], artifactOverlayKey("orbit", item.id));
        return null;
      }
      if (item.type === "manifold") {
        setCr3bpManifold(payload.trajectories || [], artifactOverlayKey("manifold", item.id));
        return null;
      }
      if (item.type === "libration_points") {
        const systemId = String(item.params?.system || item.label || "").trim();
        syncLibrationArtifactContext(systemId);
        if (modelSelectEl.value !== "cr3bp") {
          librationController.setStatus("Libration points are available only for CR3BP.", true);
          updateArtifactStates();
          return null;
        }
        if (currentFrameType !== "cr3bp_rotating") {
          frameSelectEl.value = "cr3bp_rotating";
          if (frameController) {
            await frameController.handleFrameSelectChange();
          }
        }
        const points = Array.isArray(payload.points) ? payload.points : [];
        if (points.length === 0) {
          await artifactLibraryController.refreshArtifactById(item.id);
          return null;
        }
        setLibrationPoints(points);
        librationController.setVisible(true);
        librationController.setStatus(`Displayed ${systemId || item.label} L1-L5 overlay.`);
        return { exclusiveType: "libration_points" };
      }
      if (item.type === "poincare_map") {
        overlays.setPoincareData(payload);
        showPoincareMapPanel();
        overlays.setVisiblePoincareArtifactId(item.id);
        return { exclusiveType: "poincare_map" };
      }
      if (item.type === "center_manifold") {
        overlays.setCenterData(payload);
        plotController.renderWorkflowPanel({
          title: `Center manifold coefficients (L${payload.libration_point})`,
          xLabel: "x",
          yLabel: "y",
          points: [],
          coefficients: payload?.coefficients || [],
        });
        plotController.activateWorkflowTab();
        return null;
      }
      if (item.type === "initial_condition" && Array.isArray(payload.seed_state)) {
        const y0 = getRequiredElement("y0Input");
        y0.value = payload.seed_state.map((v) => Number(v).toPrecision(16)).join(", ");
        icGenerated = true;
        setIcStatus("Artifact seed state loaded into initial conditions.");
      }
      return null;
    },
    onHideArtifact: ({ item }) => {
      if (item.type === "orbit_family") {
        clearCr3bpOrbitFamilyOverlay(artifactOverlayKey("family", item.id));
      } else if (item.type === "orbit") {
        clearCr3bpOrbitOverlay(artifactOverlayKey("orbit", item.id));
      } else if (item.type === "manifold") {
        clearCr3bpManifoldOverlay(artifactOverlayKey("manifold", item.id));
      } else if (item.type === "libration_points") {
        librationController.clearOverlay();
      } else if (item.type === "poincare_map") {
        if (overlays.getVisiblePoincareArtifactId() === item.id) {
          hidePoincareMapPanel();
          overlays.setVisiblePoincareArtifactId(null);
        }
      } else if (item.type === "center_manifold") {
        plotController.renderWorkflowPanel({
          title: "Workflow plot",
          xLabel: "x",
          yLabel: "y",
          points: [],
        });
      }
    },
    onRefreshArtifact: async ({ item }) => {
      if (item.type === "orbit_family") {
        await generateOrbitFamilyArtifact({ requestOverride: item.params, artifactId: item.id });
      } else if (item.type === "orbit") {
        await computeOrbitArtifact({ requestOverride: item.params, artifactId: item.id });
      } else if (item.type === "manifold") {
        await computeManifoldArtifact({ requestOverride: item.params, artifactId: item.id });
      } else if (item.type === "center_manifold") {
        await computeCenterManifoldArtifact({ requestOverride: item.params, artifactId: item.id });
      } else if (item.type === "poincare_map") {
        await computePoincareMapArtifact({ requestOverride: item.params, artifactId: item.id });
      } else if (item.type === "libration_points") {
        await librationController.showOverlay({ systemOverride: item.params.system, artifactId: item.id });
      } else if (item.type === "initial_condition") {
        await runIcGeneration();
      }
    },
    onLibraryChanged: () => {
      refreshOverlayFlagsFromLibrary();
      updateArtifactStates();
    },
  });

  const plotController = createPlotController({
    root: document,
    plotly: window.Plotly,
  });

  const overlays = createOverlayManager({
    plotController,
    getArtifactLibraryController: () => artifactLibraryController,
    setMiniStatus,
    scene: {
      setCr3bpOrbit,
      clearCr3bpOrbitOverlay,
      setCr3bpOrbitFamily,
      clearCr3bpOrbitFamilyOverlay,
      setCr3bpManifold,
      clearCr3bpManifoldOverlay,
    },
    statusElements: {
      orbitStatusEl: document.getElementById("workflowArtifactOrbitStatus"),
      familyStatusEl: document.getElementById("workflowArtifactFamilyStatus"),
      manifoldStatusEl: document.getElementById("workflowArtifactManifoldStatus"),
      poincareStatusEl: document.getElementById("workflowArtifactPoincareStatus"),
      heteroclinicStatusEl: document.getElementById("workflowArtifactHeteroclinicStatus"),
    },
  });
  overlays.setOnStateChange(() => updateArtifactStates());

  function refreshOverlayFlagsFromLibrary() {
    overlays.refreshFlagsFromLibrary();
    librationController.setVisible(artifactLibraryController.isAnyVisible("libration_points"));
  }

  // Convenience aliases for overlay manager methods used frequently below
  const {
    showOrbitOverlay, clearOrbitOverlay, clearOrbitData,
    showOrbitFamilyOverlay, clearOrbitFamilyOverlay, clearOrbitFamilyData,
    showManifoldOverlay, clearManifoldOverlay, clearManifoldData,
    showPoincareMapPanel, hidePoincareMapPanel, clearPoincareMapData,
    showHeteroclinicMapPanel, hideHeteroclinicMapPanel, clearHeteroclinicData,
  } = overlays;

  // Bound form helpers that close over local DOM elements
  const setPoincareAxisOptions = (validAxes, prefX, prefY) =>
    setPoincareAxisOptionsFn(workflowPoincareAxisXEl, workflowPoincareAxisYEl, validAxes, prefX, prefY);
  const syncOrbitFamilyTargetAxisOptions = () =>
    syncFamilyAxisFn(workflowOrbitFamilyEl, workflowFamilyTargetParameterEl);
  const syncOrbitSeedParamVisibility = () =>
    syncSeedVisibilityFn(workflowOrbitFamilyEl, {
      zenith: workflowOrbitZenithFieldEl,
      amplitudeX: workflowOrbitAmplitudeXFieldEl,
      amplitudeY: workflowOrbitAmplitudeYFieldEl,
      amplitudeZ: workflowOrbitAmplitudeZFieldEl,
      phi: workflowOrbitPhiFieldEl,
      psi: workflowOrbitPsiFieldEl,
    });
  const syncHeteroclinicPlaneCoordOptions = () =>
    syncHeteroCoordsFn(workflowHeteroclinicSectionAxisEl, workflowHeteroclinicPlaneCoordXEl, workflowHeteroclinicPlaneCoordYEl);

  const formCtx = { workflowSessionId, centralBodyEl, parsePositiveNumber, parseInteger };
  const buildOrbitSeedRequest = () =>
    buildOrbitSeedFn({
      ...formCtx,
      workflowOrbitFamilyEl, workflowOrbitLibrationPointEl, workflowOrbitZenithEl,
      workflowOrbitAmplitudeXEl, workflowOrbitAmplitudeYEl, workflowOrbitAmplitudeZEl,
      workflowOrbitPhiEl, workflowOrbitPsiEl,
    });
  const buildHeteroclinicRequest = () =>
    buildHeteroRequestFn({
      ...formCtx,
      workflowHeteroclinicSourceArtifactEl, workflowHeteroclinicTargetArtifactEl,
      workflowHeteroclinicSectionAxisEl, workflowHeteroclinicSectionOffsetEl,
      workflowHeteroclinicPlaneCoordXEl, workflowHeteroclinicPlaneCoordYEl,
      workflowHeteroclinicDirectionEl, workflowHeteroclinicDeltaVTolEl,
      workflowHeteroclinicBallisticTolEl, workflowHeteroclinicEps2dEl,
      workflowHeteroclinicWorkersEl,
      artifactLibraryController,
    });
  const buildCr3bpSeedRequest = () =>
    buildCr3bpSeedFn({
      ...formCtx,
      cr3bpFamilyEl, cr3bpLibrationPointEl, cr3bpZenithEl,
      cr3bpAmplitudeXEl, cr3bpAmplitudeZEl,
    });

  const orbitActions = createOrbitActions({
    workflowSessionId,
    centralBodyEl,
    workflowOrbitFamilyEl,
    workflowFamilyTargetParameterEl,
    workflowFamilyStepSizeEl,
    workflowFamilyMaxMembersEl,
    workflowFamilyPropagationStepsEl,
    workflowArtifactFamilyStatusEl,
    workflowArtifactOrbitStatusEl,
    parsePositiveNumber,
    parseInteger,
    getRequiredElement,
    appendWorkflowLog,
    appendWorkflowLogs,
    updateArtifactStates,
    setMiniStatus,
    setIcStatus,
    buildOrbitSeedRequest,
    getOrbitData: overlays.getOrbitData,
    setOrbitData: overlays.setOrbitData,
    setOrbitComputing: (value) => {
      orbitComputing = value;
    },
    setFamilyGenerating: (value) => {
      familyGenerating = value;
    },
    getLatestIcPeriodNd: () => latestIcPeriodNd,
    setLatestIcPeriodNd: (value) => {
      latestIcPeriodNd = value;
    },
    getSimulationController: () => simulationController,
    fetchCr3bpOrbitFamily,
    fetchCr3bpInitialCondition,
    fetchReframe,
    artifactLibraryController,
    clearCr3bpOrbitOverlay,
    clearCr3bpOrbitFamilyOverlay,
    getCurrentReferenceBody: () => currentReferenceBody,
  });

  const manifoldActions = createManifoldActions({
    workflowArtifactManifoldStatusEl,
    workflowManifoldStableEl,
    workflowManifoldDirectionEl,
    workflowManifoldNumTrajectoriesEl,
    workflowManifoldEigenvectorIndexEl,
    workflowManifoldDisplacementEl,
    parsePositiveNumber,
    parseInteger,
    appendWorkflowLog,
    appendWorkflowLogs,
    updateArtifactStates,
    setMiniStatus,
    buildOrbitSeedRequest,
    getOrbitData: overlays.getOrbitData,
    setManifoldData: overlays.setManifoldData,
    setManifoldComputing: (value) => {
      manifoldComputing = value;
    },
    fetchCr3bpManifold,
    artifactLibraryController,
    clearCr3bpManifoldOverlay,
  });

  const analysisActions = createAnalysisActions({
    workflowSessionId,
    centralBodyEl,
    workflowCenterDegreeEl,
    workflowCenterLibrationPointEl,
    workflowCenterEnergyEl,
    workflowCenterSectionCoordEl,
    workflowPoincareDegreeEl,
    workflowPoincareLibrationPointEl,
    workflowPoincareEnergyEl,
    workflowPoincareSectionCoordEl,
    workflowPoincareAxisXEl,
    workflowPoincareAxisYEl,
    workflowArtifactCenterStatusEl,
    workflowArtifactPoincareStatusEl,
    workflowArtifactHeteroclinicStatusEl,
    parseInteger,
    appendWorkflowLog,
    appendWorkflowLogs,
    updateArtifactStates,
    setMiniStatus,
    setIcStatus,
    getRequiredElement,
    buildHeteroclinicRequest,
    showPoincareMapPanel,
    hidePoincareMapPanel,
    showHeteroclinicMapPanel,
    setPoincareAxisOptions,
    setCenterData: overlays.setCenterData,
    setPoincareData: overlays.setPoincareData,
    setHeteroclinicData: overlays.setHeteroclinicData,
    setVisiblePoincareArtifactId: overlays.setVisiblePoincareArtifactId,
    setWorkflowPanelMode: overlays.setWorkflowPanelMode,
    setIcGenerated: (value) => {
      icGenerated = value;
    },
    setCenterComputing: (value) => {
      centerComputing = value;
    },
    setPoincareComputing: (value) => {
      poincareComputing = value;
    },
    setHeteroclinicComputing: (value) => {
      heteroclinicComputing = value;
    },
    artifactLibraryController,
    plotController,
    fetchCr3bpCenterManifold,
    fetchCr3bpCenterManifoldMap,
    fetchCr3bpHeteroclinicConnections,
  });

  const { generateOrbitFamilyArtifact, computeOrbitArtifact } = orbitActions;
  const { computeManifoldArtifact } = manifoldActions;
  const {
    computeCenterManifoldArtifact,
    computePoincareMapArtifact,
    computeHeteroclinicWorkflow,
  } = analysisActions;

  async function runIcGeneration() {
    icGenerating = true;
    updateArtifactStates();
    try {
      const icResult = await simulationController.generateCr3bpInitialState({
        cr3bpInitialConditionRequest: (payload) =>
          fetchCr3bpInitialCondition({ ...payload, session_id: workflowSessionId }),
      });
      latestIcPeriodNd = Number.isFinite(Number(icResult?.period_nd)) ? Number(icResult.period_nd) : latestIcPeriodNd;
      const y0 = getRequiredElement("y0Input");
      const seedState = String(y0.value || "")
        .split(",")
        .map((v) => Number(v.trim()))
        .filter((v) => Number.isFinite(v));
      if (seedState.length === 6) {
        artifactLibraryController.registerArtifact({
          type: "initial_condition",
          label: `${String(cr3bpFamilyEl?.value || "halo").toLowerCase()} L${String(cr3bpLibrationPointEl?.value || "1")}`,
          params: buildCr3bpSeedRequest(),
          payload: { seed_state: seedState },
          summary: `State seed: [${seedState[0].toPrecision(4)}, ...]`,
          visible: true,
        });
      }
    } finally {
      icGenerating = false;
      updateArtifactStates();
    }
  }

  async function onWorkflowMapPointClick(point) {
    const pd = overlays.getPoincareData();
    if (!pd || poincareLiftInProgress || overlays.getWorkflowPanelMode() !== "poincare") return;
    const x = Number(point?.x);
    const y = Number(point?.y);
    if (!Number.isFinite(x) || !Number.isFinite(y)) return;
    poincareLiftInProgress = true;
    setMiniStatus(workflowArtifactPoincareStatusEl, "Lifting map point to synodic IC...");
    appendWorkflowLog(`Poincare Map: clicked point (${x.toPrecision(6)}, ${y.toPrecision(6)})`);
    try {
      const lift = await fetchCr3bpCenterManifoldMapLiftPoint({
        session_id: workflowSessionId,
        system: pd.system || centralBodyEl.value,
        libration_point: Number(pd.libration_point || workflowPoincareLibrationPointEl?.value || 1),
        degree: Number(pd.degree || workflowPoincareDegreeEl?.value || 6),
        energy: Number(pd.energy || workflowPoincareEnergyEl?.value || 0.7),
        section_coord: String(pd.section_coord || workflowPoincareSectionCoordEl?.value || "q3"),
        point: [x, y],
      });
      appendWorkflowLogs(lift?.logs);
      if (Array.isArray(lift?.seed_state) && lift.seed_state.length === 6) {
        const y0 = getRequiredElement("y0Input");
        y0.value = lift.seed_state.map((v) => Number(v).toPrecision(16)).join(", ");
        icGenerated = true;
        setIcStatus("Poincare point lifted to initial state.");
        setMiniStatus(workflowArtifactPoincareStatusEl, "Lifted point to IC. Running propagation...");
        updateArtifactStates();
        await simulationController.runSim();
        appendWorkflowLog("Propagation completed from lifted Poincare point.");
      } else {
        throw new Error("Lift endpoint returned an invalid synodic state.");
      }
    } catch (error) {
      const msg = error instanceof Error ? error.message : String(error);
      appendWorkflowLog(`Poincare lift error: ${msg}`);
      setMiniStatus(workflowArtifactPoincareStatusEl, msg, true);
    } finally {
      poincareLiftInProgress = false;
      updateArtifactStates();
    }
  }

  function setIcStatus(text, isError = false) {
    if (!cr3bpIcStatusEl) return;
    cr3bpIcStatusEl.textContent = text || "";
    cr3bpIcStatusEl.style.color = isError ? "var(--danger)" : "var(--muted)";
  }

  function setArtifactState(el, text, isActive = false) {
    if (!el) return;
    el.textContent = text;
    el.classList.toggle("active", isActive);
  }

  function updateArtifactStates() {
    const s = overlays.getState();
    setArtifactState(
      workflowArtifactIcStateEl,
      icGenerating ? "Generating..." : (icGenerated ? "Generated" : "Not generated"),
      icGenerating || icGenerated,
    );
    setArtifactState(
      workflowArtifactLibrationStateEl,
      librationController.isLoading() ? "Loading..." : (librationController.isVisible() ? "Visible" : "Hidden"),
      librationController.isLoading() || librationController.isVisible(),
    );
    if (workflowArtifactIcGenerateBtn) workflowArtifactIcGenerateBtn.disabled = icGenerating;
    if (workflowArtifactIcRefreshBtn) workflowArtifactIcRefreshBtn.disabled = icGenerating || !icGenerated;
    if (workflowArtifactIcClearBtn) workflowArtifactIcClearBtn.disabled = icGenerating || !icGenerated;
    if (workflowArtifactLibrationShowBtn) workflowArtifactLibrationShowBtn.disabled = librationController.isLoading() || librationController.isVisible();
    if (workflowArtifactLibrationHideBtn) workflowArtifactLibrationHideBtn.disabled = librationController.isLoading() || !librationController.isVisible();
    if (workflowArtifactLibrationRefreshBtn) workflowArtifactLibrationRefreshBtn.disabled = librationController.isLoading() || !librationController.isVisible();
    if (workflowArtifactLibrationClearBtn) workflowArtifactLibrationClearBtn.disabled = librationController.isLoading() || !librationController.isVisible();
    const hasFamily = Array.isArray(s.orbitFamilyData?.trajectories) && s.orbitFamilyData.trajectories.length > 0;
    const hasOrbit = Array.isArray(s.orbitData?.states) && s.orbitData.states.length > 1;
    setArtifactState(
      workflowArtifactOrbitStateEl,
      orbitComputing
        ? "Computing..."
        : (hasOrbit ? (s.orbitVisible ? "Visible" : "Computed") : "Not computed"),
      orbitComputing || hasOrbit,
    );
    if (workflowArtifactOrbitComputeBtn) workflowArtifactOrbitComputeBtn.disabled = orbitComputing;
    if (workflowArtifactOrbitShowBtn) workflowArtifactOrbitShowBtn.disabled = orbitComputing || !hasOrbit || s.orbitVisible;
    if (workflowArtifactOrbitHideBtn) workflowArtifactOrbitHideBtn.disabled = orbitComputing || !s.orbitVisible;
    if (workflowArtifactOrbitRefreshBtn) workflowArtifactOrbitRefreshBtn.disabled = orbitComputing || !hasOrbit;
    if (workflowArtifactOrbitClearBtn) workflowArtifactOrbitClearBtn.disabled = orbitComputing || !hasOrbit;
    setArtifactState(
      workflowArtifactFamilyStateEl,
      familyGenerating
        ? "Generating..."
        : (hasFamily ? (s.orbitFamilyVisible ? "Visible" : "Generated") : "Not generated"),
      familyGenerating || hasFamily,
    );
    if (workflowArtifactFamilyGenerateBtn) workflowArtifactFamilyGenerateBtn.disabled = familyGenerating || !hasOrbit;
    if (workflowArtifactFamilyShowBtn) workflowArtifactFamilyShowBtn.disabled = familyGenerating || !hasFamily || s.orbitFamilyVisible;
    if (workflowArtifactFamilyHideBtn) workflowArtifactFamilyHideBtn.disabled = familyGenerating || !s.orbitFamilyVisible;
    if (workflowArtifactFamilyRefreshBtn) workflowArtifactFamilyRefreshBtn.disabled = familyGenerating || !hasFamily || !hasOrbit;
    if (workflowArtifactFamilyClearBtn) workflowArtifactFamilyClearBtn.disabled = familyGenerating || !hasFamily;
    const hasManifold = Array.isArray(s.manifoldData?.trajectories) && s.manifoldData.trajectories.length > 0;
    setArtifactState(
      workflowArtifactManifoldStateEl,
      manifoldComputing
        ? "Computing..."
        : (hasManifold ? (s.manifoldVisible ? "Visible" : "Computed") : "Not computed"),
      manifoldComputing || hasManifold,
    );
    if (workflowArtifactManifoldComputeBtn) workflowArtifactManifoldComputeBtn.disabled = manifoldComputing || !hasOrbit;
    if (workflowArtifactManifoldShowBtn) workflowArtifactManifoldShowBtn.disabled = manifoldComputing || !hasManifold || s.manifoldVisible;
    if (workflowArtifactManifoldHideBtn) workflowArtifactManifoldHideBtn.disabled = manifoldComputing || !s.manifoldVisible;
    if (workflowArtifactManifoldRefreshBtn) workflowArtifactManifoldRefreshBtn.disabled = manifoldComputing || !hasManifold || !hasOrbit;
    if (workflowArtifactManifoldClearBtn) workflowArtifactManifoldClearBtn.disabled = manifoldComputing || !hasManifold;
    const hasCenter = Array.isArray(s.centerData?.seed_state) && s.centerData.seed_state.length === 6;
    setArtifactState(
      workflowArtifactCenterStateEl,
      centerComputing ? "Computing..." : (hasCenter ? "Computed" : "Not computed"),
      centerComputing || hasCenter,
    );
    if (workflowArtifactCenterComputeBtn) workflowArtifactCenterComputeBtn.disabled = centerComputing;
    if (workflowArtifactCenterRefreshBtn) workflowArtifactCenterRefreshBtn.disabled = centerComputing || !hasCenter;
    if (workflowArtifactCenterClearBtn) workflowArtifactCenterClearBtn.disabled = centerComputing || !hasCenter;
    const hasPoincare = Array.isArray(s.poincareData?.points) && s.poincareData.points.length > 0;
    setArtifactState(
      workflowArtifactPoincareStateEl,
      poincareComputing
        ? "Computing..."
        : (poincareLiftInProgress
          ? "Lifting..."
          : (hasPoincare ? (s.poincareVisible ? "Visible" : "Computed") : "Not computed")),
      poincareComputing || poincareLiftInProgress || hasPoincare,
    );
    if (workflowArtifactPoincareComputeBtn) {
      workflowArtifactPoincareComputeBtn.disabled = poincareComputing || poincareLiftInProgress;
    }
    if (workflowArtifactPoincareShowBtn) {
      workflowArtifactPoincareShowBtn.disabled =
        poincareComputing || poincareLiftInProgress || !hasPoincare || s.poincareVisible;
    }
    if (workflowArtifactPoincareHideBtn) {
      workflowArtifactPoincareHideBtn.disabled = poincareComputing || poincareLiftInProgress || !s.poincareVisible;
    }
    if (workflowArtifactPoincareRefreshBtn) {
      workflowArtifactPoincareRefreshBtn.disabled = poincareComputing || poincareLiftInProgress || !hasPoincare;
    }
    if (workflowArtifactPoincareClearBtn) {
      workflowArtifactPoincareClearBtn.disabled = poincareComputing || poincareLiftInProgress || !hasPoincare;
    }
    const hd = s.heteroclinicData;
    const hasHeteroclinic =
      (Array.isArray(hd?.points_src) && hd.points_src.length > 0) ||
      (Array.isArray(hd?.points_tgt) && hd.points_tgt.length > 0) ||
      (Array.isArray(hd?.connections) && hd.connections.length > 0);
    const manifoldCount = artifactLibraryController.getManifoldArtifactOptions().length;
    const canComputeHeteroclinic = manifoldCount >= 2;
    setArtifactState(
      workflowArtifactHeteroclinicStateEl,
      heteroclinicComputing
        ? "Computing..."
        : (hasHeteroclinic ? (s.heteroclinicVisible ? "Visible" : "Computed") : "Not computed"),
      heteroclinicComputing || hasHeteroclinic,
    );
    if (workflowArtifactHeteroclinicComputeBtn) {
      workflowArtifactHeteroclinicComputeBtn.disabled = heteroclinicComputing || !canComputeHeteroclinic;
    }
    if (workflowArtifactHeteroclinicShowBtn) {
      workflowArtifactHeteroclinicShowBtn.disabled = heteroclinicComputing || !hasHeteroclinic || s.heteroclinicVisible;
    }
    if (workflowArtifactHeteroclinicHideBtn) {
      workflowArtifactHeteroclinicHideBtn.disabled = heteroclinicComputing || !s.heteroclinicVisible;
    }
    if (workflowArtifactHeteroclinicRefreshBtn) {
      workflowArtifactHeteroclinicRefreshBtn.disabled = heteroclinicComputing || !hasHeteroclinic;
    }
    if (workflowArtifactHeteroclinicClearBtn) {
      workflowArtifactHeteroclinicClearBtn.disabled = heteroclinicComputing || !hasHeteroclinic;
    }
    const heteroStatusText = String(workflowArtifactHeteroclinicStatusEl?.textContent || "");
    if (!heteroclinicComputing && !hasHeteroclinic && !canComputeHeteroclinic) {
      setMiniStatus(workflowArtifactHeteroclinicStatusEl, "Create at least two manifold artifacts first.");
    } else if (!heteroclinicComputing && canComputeHeteroclinic && heteroStatusText.startsWith("Create at least two manifold artifacts")) {
      setMiniStatus(workflowArtifactHeteroclinicStatusEl, "");
    }
  }

  function syncCr3bpFrameVisibility() {
    const isCr3bp = modelSelectEl.value === "cr3bp";
    const cr3bpOption = frameSelectEl.querySelector('option[value="cr3bp_rotating"]');
    if (!cr3bpOption) return;
    cr3bpOption.hidden = !isCr3bp;
    cr3bpOption.disabled = !isCr3bp;
    if (!isCr3bp && frameSelectEl.value === "cr3bp_rotating") {
      frameSelectEl.value = "body_inertial";
      if (frameController) {
        void frameController.handleFrameSelectChange();
      }
    }
    if (!isCr3bp) {
      librationController.clearOverlay();
      clearOrbitOverlay();
      clearOrbitFamilyOverlay();
      clearManifoldOverlay();
      hidePoincareMapPanel();
      hideHeteroclinicMapPanel();
    }
  }

  function syncWorkflowWithModel() {
    if (!workflowController) return;
    const active = workflowController.getActiveWorkflowId();
    const isCr3bpModel = dynTypeEl.value === "builtin" && modelSelectEl.value === "cr3bp";
    if (isCr3bpModel && active === "general") {
      workflowController.selectWorkflow("cr3bp");
      return;
    }
    if (!isCr3bpModel && active === "cr3bp") {
      workflowController.selectWorkflow("general");
    }
  }

  function syncWorkflowDrawerSections() {
    const isCr3bpWorkflow = dynTypeEl.value === "builtin" && modelSelectEl.value === "cr3bp";
    if (workflowCr3bpSectionEl) workflowCr3bpSectionEl.hidden = !isCr3bpWorkflow;
    if (workflowEmptyStateEl) workflowEmptyStateEl.hidden = isCr3bpWorkflow;
    if (!isCr3bpWorkflow) {
      librationController.setStatus("");
      hideHeteroclinicMapPanel();
    }
    updateArtifactStates();
  }

  function setArtifactDrawerOpen(nextOpen) {
    artifactDrawerOpen = Boolean(nextOpen);
    if (artifactDrawerEl) {
      artifactDrawerEl.classList.toggle("open", artifactDrawerOpen);
      artifactDrawerEl.setAttribute("aria-hidden", artifactDrawerOpen ? "false" : "true");
    }
    if (artifactDrawerOpenBtn) {
      artifactDrawerOpenBtn.setAttribute("aria-expanded", artifactDrawerOpen ? "true" : "false");
    }
    if (artifactDrawerOpen && workflowController) {
      workflowController.closeDrawer();
    }
  }

  function moveCr3bpSectionToWorkflowDrawer() {
    if (!workflowArtifactIcInputsHostEl || !cr3bpIcSectionEl) return;
    if (cr3bpIcSectionEl.parentElement === workflowArtifactIcInputsHostEl) return;
    workflowArtifactIcInputsHostEl.appendChild(cr3bpIcSectionEl);
    cr3bpIcSectionEl.style.marginTop = "0";
    if (cr3bpGenerateBtnEl) cr3bpGenerateBtnEl.style.display = "none";
    const librationRow = showLibrationBtn?.closest(".row");
    if (librationRow) librationRow.style.display = "none";
    if (librationStatusEl) librationStatusEl.style.display = "none";
  }
  plotController.bindPhaseAxisHandlers(getLastResult);
  bindGlobalPlaybackControls();

  const simulationController = createSimulationFormController({
    root: document,
    focusOnBody,
    renderResults: (result, context = {}) => {
      const nextCentralBody = context.centralBody;
      if (
        typeof nextCentralBody === "string" &&
        frameBodyEl.querySelector(`option[value="${nextCentralBody}"]`)
      ) {
        frameBodyEl.value = nextCentralBody;
        currentReferenceBody = nextCentralBody;
      }
      setLastResult(result);
      plotController.renderResults(result, {
        frameType: currentFrameType,
        referenceBody: currentReferenceBody,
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
    onRunComplete: async ({ context }) => {
      if (workflowController) {
        workflowController.openDrawer();
      }
      setArtifactDrawerOpen(false);
      const isCr3bpRun = context?.selectedModel?.id === "cr3bp";
      if (isCr3bpRun && frameSelectEl.value !== "cr3bp_rotating") {
        frameSelectEl.value = "cr3bp_rotating";
      }
      if (isCr3bpRun && context?.centralBody) {
        const systemSpec = simulationController.getCr3bpSystemSpec(context.centralBody);
        const primary = systemSpec?.primary;
        if (
          typeof primary === "string" &&
          frameBodyEl.querySelector(`option[value="${primary}"]`)
        ) {
          frameBodyEl.value = primary;
          currentReferenceBody = primary;
        }
      }
      if (frameController) {
        await frameController.handleFrameSelectChange();
      }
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
      currentFrameType = frameType;
      currentReferenceBody = referenceBody;
      if (currentFrameType !== "cr3bp_rotating") {
        librationController.clearOverlay();
        clearOrbitOverlay();
        clearOrbitFamilyOverlay();
        clearManifoldOverlay();
        hidePoincareMapPanel();
      } else if (librationController.isVisible()) {
        void librationController.showCurrentSystem({ artifactIdForSystem: artifactLibraryController.librationArtifactId }).catch(() => {});
        if (overlays.getOrbitData()?.states?.length) showOrbitOverlay();
        if (overlays.getOrbitFamilyData()?.trajectories?.length) showOrbitFamilyOverlay();
        if (overlays.getManifoldData()?.trajectories?.length) showManifoldOverlay();
        if (overlays.getPoincareData()?.points?.length) showPoincareMapPanel();
      }
      const prior = getLastResult();
      if (!prior) return;
      const merged = result && result.trajectory_states && result.trajectory_times
        ? {
            ...prior,
            states: result.trajectory_states,
            times: result.trajectory_times,
            ground_track_terminator: result.ground_track_terminator,
          }
        : {
            ...prior,
          };
      setLastResult(merged);
      plotController.renderResults(merged, {
        frameType: currentFrameType,
        referenceBody: currentReferenceBody,
      });
    },
  });

  simulationController.bindEvents();
  frameController.bindEvents();
  workflowController = createWorkflowController({
    elements: {
      dynType: dynTypeEl,
      modelSelect: modelSelectEl,
    },
  });
  workflowController.selectWorkflow("general");
  artifactLibraryController.loadArtifactLibrary();
  artifactLibraryController.renderArtifactLibrary();
  void artifactLibraryController.ensureLibrationArtifactsOnLoad();
  setArtifactDrawerOpen(false);
  if (artifactDrawerOpenBtn) {
    artifactDrawerOpenBtn.addEventListener("click", () => setArtifactDrawerOpen(!artifactDrawerOpen));
  }
  if (workflowDrawerOpenBtn) {
    workflowDrawerOpenBtn.addEventListener("click", () => setArtifactDrawerOpen(false));
  }
  if (workflowDrawerCloseBtn) {
    workflowDrawerCloseBtn.addEventListener("click", () => setArtifactDrawerOpen(false));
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
  if (artifactDrawerCloseBtn) {
    artifactDrawerCloseBtn.addEventListener("click", () => setArtifactDrawerOpen(false));
  }
  artifactLibraryController.bindEvents({
    onClearAll: () => {
      clearCr3bpOrbit();
      clearCr3bpOrbitFamily();
      clearCr3bpManifold();
      clearLibrationPoints();
      overlays.setVisiblePoincareArtifactId(null);
      hidePoincareMapPanel();
      clearHeteroclinicData();
      refreshOverlayFlagsFromLibrary();
      updateArtifactStates();
    },
  });
  moveCr3bpSectionToWorkflowDrawer();
  syncWorkflowDrawerSections();
  dynTypeEl.addEventListener("change", syncWorkflowWithModel);
  dynTypeEl.addEventListener("change", syncWorkflowDrawerSections);
  document.addEventListener("leibniz:cr3bp-ic-generated", (event) => {
    icGenerated = true;
    const detail = event?.detail;
    if (detail && Number.isFinite(Number(detail.period_nd))) {
      latestIcPeriodNd = Number(detail.period_nd);
    }
    updateArtifactStates();
  });
  modelSelectEl.addEventListener("change", () => {
    syncCr3bpFrameVisibility();
    syncWorkflowWithModel();
    syncWorkflowDrawerSections();
  });
  if (showLibrationBtn) {
    showLibrationBtn.addEventListener("click", () => {
      void librationController.showCurrentSystem({ artifactIdForSystem: artifactLibraryController.librationArtifactId }).catch((error) => {
        librationController.setStatus(error instanceof Error ? error.message : String(error), true);
      });
    });
  }
  if (clearLibrationBtn) {
    clearLibrationBtn.addEventListener("click", () => {
      librationController.clearOverlay();
    });
  }
  bindArtifactButtons({
    elements: {
      workflowArtifactIcGenerateBtn, workflowArtifactIcRefreshBtn, workflowArtifactIcClearBtn,
      workflowArtifactLibrationShowBtn, workflowArtifactLibrationHideBtn,
      workflowArtifactLibrationRefreshBtn, workflowArtifactLibrationClearBtn,
      workflowArtifactFamilyGenerateBtn, workflowArtifactFamilyShowBtn,
      workflowArtifactFamilyHideBtn, workflowArtifactFamilyRefreshBtn, workflowArtifactFamilyClearBtn,
      workflowArtifactOrbitComputeBtn, workflowArtifactOrbitShowBtn,
      workflowArtifactOrbitHideBtn, workflowArtifactOrbitRefreshBtn, workflowArtifactOrbitClearBtn,
      workflowArtifactManifoldComputeBtn, workflowArtifactManifoldShowBtn,
      workflowArtifactManifoldHideBtn, workflowArtifactManifoldRefreshBtn, workflowArtifactManifoldClearBtn,
      workflowArtifactCenterComputeBtn, workflowArtifactCenterRefreshBtn, workflowArtifactCenterClearBtn,
      workflowArtifactPoincareComputeBtn, workflowArtifactPoincareShowBtn,
      workflowArtifactPoincareHideBtn, workflowArtifactPoincareRefreshBtn, workflowArtifactPoincareClearBtn,
      workflowArtifactHeteroclinicComputeBtn, workflowArtifactHeteroclinicShowBtn,
      workflowArtifactHeteroclinicHideBtn, workflowArtifactHeteroclinicRefreshBtn,
      workflowArtifactHeteroclinicClearBtn,
      workflowArtifactFamilyStatusEl, workflowArtifactOrbitStatusEl,
      workflowArtifactManifoldStatusEl, workflowArtifactCenterStatusEl,
      workflowArtifactPoincareStatusEl, workflowArtifactHeteroclinicStatusEl,
      workflowLogStreamEl, workflowLogClearBtn,
    },
    actions: { generateOrbitFamilyArtifact, computeOrbitArtifact, computeManifoldArtifact,
      computeCenterManifoldArtifact, computePoincareMapArtifact, computeHeteroclinicWorkflow },
    overlays,
    librationController,
    artifactLibraryController,
    appendWorkflowLog,
    setMiniStatus,
    updateArtifactStates,
    runIcGeneration,
    setIcStatus,
    clearIcState: () => { icGenerated = false; },
  });
  if (cr3bpLibrationPointEl && workflowCenterLibrationPointEl && workflowOrbitLibrationPointEl) {
    const syncLibrationPoint = () => {
      workflowCenterLibrationPointEl.value = cr3bpLibrationPointEl.value;
      workflowOrbitLibrationPointEl.value = cr3bpLibrationPointEl.value;
    };
    cr3bpLibrationPointEl.addEventListener("change", syncLibrationPoint);
    syncLibrationPoint();
  }
  if (workflowCenterSectionCoordEl) {
    const syncAxes = () => setPoincareAxisOptions(inferValidAxes(workflowCenterSectionCoordEl.value));
    workflowCenterSectionCoordEl.addEventListener("change", syncAxes);
    syncAxes();
  }
  if (workflowHeteroclinicSectionAxisEl || workflowHeteroclinicPlaneCoordXEl || workflowHeteroclinicPlaneCoordYEl) {
    const syncSectionPlane = () => syncHeteroclinicPlaneCoordOptions();
    workflowHeteroclinicSectionAxisEl?.addEventListener("change", syncSectionPlane);
    workflowHeteroclinicPlaneCoordXEl?.addEventListener("change", syncSectionPlane);
    workflowHeteroclinicPlaneCoordYEl?.addEventListener("change", syncSectionPlane);
    syncSectionPlane();
  }
  if (workflowOrbitFamilyEl) {
    workflowOrbitFamilyEl.addEventListener("change", () => {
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
    void onWorkflowMapPointClick(point);
  });
  setupGlobalHotkeys();

  try {
    const models = await fetchModels();
    const nbodyModel = { id: "nbody", name: "N-Body (Solar System)", params: [] };
    const allModels = [...models, nbodyModel];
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
