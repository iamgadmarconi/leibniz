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
  setAnimationPlaying,
  setAnimationSpeed,
  setAnimationTime,
  setSceneBodyCatalog,
  setReferenceFrame,
  setScrubberCallback,
} from "../../js/main.js";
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
} from "../../js/data/api-client.js";
import { createFrameControlsController } from "../../js/ui/frame-controls.js";
import { setupPlayback, bindPlaybackControls } from "../../js/ui/playback.js";
import { createPlotController } from "../../js/ui/plots.js";
import { createSimulationFormController } from "../features/simulation-form/index.js";
import { createWorkflowController } from "./workflows/controller.js";
import {
  CR3BP_SYSTEMS,
  bodyColors,
  bodyMuFallback,
  presets,
} from "../../js/app/constants.js";
import {
  getLastResult,
  setBodyCatalog,
  setLastResult,
  setModels,
} from "../../js/app/state.js";

function getRequiredElement(id) {
  const element = document.getElementById(id);
  if (!element) {
    throw new Error(`Missing required element #${id}`);
  }
  return element;
}

function addSpacecraftFocusButton() {
  const focusSelect = getRequiredElement("focusSelect");
  if (focusSelect.querySelector('option[value="spacecraft"]')) {
    return;
  }
  const option = document.createElement("option");
  option.value = "spacecraft";
  option.textContent = "spacecraft";
  focusSelect.appendChild(option);
}

function setupPanelToggle() {
  const panel = getRequiredElement("secondaryPanel");
  const panelToggle = getRequiredElement("panelToggle");
  panelToggle.onclick = () => {
    panel.classList.toggle("collapsed");
    panelToggle.innerHTML = panel.classList.contains("collapsed") ? "&#9650;" : "&#9660;";
  };
}

function setupSidebarTabs() {
  const root = document;
  const buttons = root.querySelectorAll(".sidebar-tabs button[data-tab]");
  buttons.forEach((btn) => {
    btn.addEventListener("click", () => {
      const tabId = btn.getAttribute("data-tab");
      if (!tabId) return;
      root.querySelectorAll(".sidebar-tabs button[data-tab]").forEach((b) => b.classList.remove("active"));
      root.querySelectorAll(".sidebar .tab-panel").forEach((p) => p.classList.remove("active"));
      btn.classList.add("active");
      const panel = root.getElementById(tabId);
      if (panel) panel.classList.add("active");
    });
  });
}

function setupPlaybackUI(times, onTimeUpdate) {
  const playbackBar = getRequiredElement("playbackBar");
  const playPauseBtn = getRequiredElement("playPauseBtn");
  playbackBar.style.display = "flex";
  playPauseBtn.textContent = "\u25B6";
  setAnimationPlaying(false);
  setupPlayback(times, {
    root: document,
    setAnimationTime,
    setScrubberCallback,
    onTimeUpdate,
  });
}

function isEditableTarget(target) {
  if (!target || !(target instanceof Element)) return false;
  if (target.isContentEditable) return true;
  const tagName = target.tagName;
  return tagName === "INPUT" || tagName === "TEXTAREA" || tagName === "SELECT";
}

function cycleSelect(selectEl, step) {
  if (!selectEl || selectEl.options.length === 0) return false;
  const currentIndex = selectEl.selectedIndex >= 0 ? selectEl.selectedIndex : 0;
  const nextIndex = (currentIndex + step + selectEl.options.length) % selectEl.options.length;
  selectEl.selectedIndex = nextIndex;
  return true;
}

function setupGlobalHotkeys() {
  const focusSelect = getRequiredElement("focusSelect");
  const speedSelect = getRequiredElement("speedSelect");

  window.addEventListener("keydown", (event) => {
    if (event.defaultPrevented) return;
    if (event.ctrlKey || event.metaKey || event.altKey) return;
    if (isEditableTarget(event.target)) return;

    if (event.key === "[") {
      event.preventDefault();
      if (cycleSelect(focusSelect, -1) && focusSelect.value) {
        focusOnBody(focusSelect.value);
      }
      return;
    }

    if (event.key === "]") {
      event.preventDefault();
      if (cycleSelect(focusSelect, 1) && focusSelect.value) {
        focusOnBody(focusSelect.value);
      }
      return;
    }

    if (event.key === "-" || event.key === "_") {
      event.preventDefault();
      if (cycleSelect(speedSelect, -1)) {
        speedSelect.dispatchEvent(new Event("change", { bubbles: true }));
      }
      return;
    }

    if (event.key === "=" || event.key === "+") {
      event.preventDefault();
      if (cycleSelect(speedSelect, 1)) {
        speedSelect.dispatchEvent(new Event("change", { bubbles: true }));
      }
    }
  });
}

function setEpochInputToNow() {
  const el = document.getElementById("epochInput");
  if (el) {
    el.value = new Date().toISOString().slice(0, 19);
  }
}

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
  let librationVisible = false;
  let icGenerated = false;
  let orbitFamilyData = null;
  let orbitFamilyVisible = false;
  let orbitData = null;
  let orbitVisible = false;
  let manifoldData = null;
  let manifoldVisible = false;
  let centerData = null;
  let poincareData = null;
  let poincareVisible = false;
  let heteroclinicData = null;
  let heteroclinicVisible = false;
  let latestIcPeriodNd = null;
  let icGenerating = false;
  let librationLoading = false;
  let familyGenerating = false;
  let orbitComputing = false;
  let manifoldComputing = false;
  let centerComputing = false;
  let poincareComputing = false;
  let heteroclinicComputing = false;
  let poincareLiftInProgress = false;
  let workflowPanelMode = null;
  let artifactDrawerOpen = false;
  let visiblePoincareArtifactId = null;
  const ARTIFACT_LIBRARY_STORAGE_KEY = "leibniz:workflow-artifacts:v1";
  const artifactLibrary = [];
  const artifactPayloadById = new Map();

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

  function librationArtifactId(systemId) {
    return `libration:${String(systemId || "").toLowerCase()}`;
  }

  function persistArtifactLibrary() {
    try {
      const serializable = artifactLibrary.map((item) => ({
        id: item.id,
        type: item.type,
        label: item.label,
        summary: item.summary || "",
        params: item.params || {},
        visible: Boolean(item.visible),
        createdAt: item.createdAt || Date.now(),
      }));
      localStorage.setItem(ARTIFACT_LIBRARY_STORAGE_KEY, JSON.stringify(serializable));
    } catch {
      // localStorage may be full or unavailable
    }
  }

  function loadArtifactLibrary() {
    try {
      const raw = localStorage.getItem(ARTIFACT_LIBRARY_STORAGE_KEY);
      if (!raw) return;
      const parsed = JSON.parse(raw);
      if (!Array.isArray(parsed)) return;
      artifactLibrary.splice(0, artifactLibrary.length);
      const dedupById = new Map();
      for (const item of parsed) {
        if (!item || typeof item !== "object") continue;
        if (!item.id || !item.type || !item.label) continue;
        let normalizedId = String(item.id);
        const type = String(item.type);
        const params = item.params && typeof item.params === "object" ? item.params : {};
        if (type === "libration_points") {
          const systemId = String(params.system || item.label || "").toLowerCase();
          if (!systemId) continue;
          normalizedId = librationArtifactId(systemId);
        }
        dedupById.set(normalizedId, {
          id: normalizedId,
          type: String(item.type),
          label: String(item.label),
          summary: typeof item.summary === "string" ? item.summary : "",
          params,
          visible: false,
          createdAt: Number(item.createdAt) || Date.now(),
        });
      }
      artifactLibrary.push(...dedupById.values());
    } catch {
      // ignore invalid persisted state
    }
  }

  async function ensureLibrationArtifactsOnLoad() {
    const systemIds = CR3BP_SYSTEMS.map((spec) => String(spec?.id || "").trim()).filter(Boolean);
    if (systemIds.length === 0) return;
    for (const systemId of systemIds) {
      const artifactId = librationArtifactId(systemId);
      registerArtifact({
        id: artifactId,
        type: "libration_points",
        label: systemId,
        params: { system: systemId },
        summary: "Prefetched on app load",
        visible: false,
      });
    }
    for (const systemId of systemIds) {
      const artifactId = librationArtifactId(systemId);
      try {
        const data = await fetchCr3bpLibrationPoints({
          system: systemId,
          session_id: workflowSessionId,
        });
        const points = Array.isArray(data?.points) ? data.points : [];
        registerArtifact({
          id: artifactId,
          type: "libration_points",
          label: systemId,
          params: { system: systemId },
          payload: data,
          summary: `${points.length} points`,
          visible: false,
        });
      } catch (error) {
        const msg = error instanceof Error ? error.message : String(error);
        appendWorkflowLog(`Libration preload failed for ${systemId}: ${msg}`);
      }
    }
  }

  function typeLabel(type) {
    const map = {
      initial_condition: "Initial Condition",
      orbit: "Orbit",
      libration_points: "Libration Points",
      orbit_family: "Orbit Family",
      manifold: "Manifold",
      center_manifold: "Center Manifold",
      poincare_map: "Poincare Map",
    };
    return map[type] || type;
  }

  function typeSortOrder(type) {
    const map = {
      initial_condition: 1,
      orbit: 2,
      libration_points: 3,
      orbit_family: 4,
      manifold: 5,
      center_manifold: 6,
      poincare_map: 7,
    };
    return map[type] || 99;
  }

  function manifoldArtifactOptions() {
    return artifactLibrary
      .filter((item) => item.type === "manifold")
      .sort((a, b) => Number(b.createdAt || 0) - Number(a.createdAt || 0));
  }

  function syncHeteroclinicArtifactSelectors() {
    if (!workflowHeteroclinicSourceArtifactEl || !workflowHeteroclinicTargetArtifactEl) return;
    const options = manifoldArtifactOptions();
    const prevSource = workflowHeteroclinicSourceArtifactEl.value;
    const prevTarget = workflowHeteroclinicTargetArtifactEl.value;

    const fill = (selectEl, fallbackLabel) => {
      selectEl.innerHTML = "";
      if (options.length === 0) {
        const option = document.createElement("option");
        option.value = "";
        option.textContent = fallbackLabel;
        selectEl.appendChild(option);
        selectEl.disabled = true;
        return;
      }
      for (const item of options) {
        const option = document.createElement("option");
        option.value = item.id;
        option.textContent = `${item.label} (${item.summary || "manifold"})`;
        selectEl.appendChild(option);
      }
      selectEl.disabled = false;
    };
    fill(workflowHeteroclinicSourceArtifactEl, "No manifold artifacts available");
    fill(workflowHeteroclinicTargetArtifactEl, "No manifold artifacts available");
    if (options.length === 0) return;

    workflowHeteroclinicSourceArtifactEl.value = options.some((item) => item.id === prevSource)
      ? prevSource
      : options[0].id;
    const preferredTarget = options.some((item) => item.id === prevTarget) ? prevTarget : (options[1]?.id || options[0].id);
    workflowHeteroclinicTargetArtifactEl.value = preferredTarget;
    if (workflowHeteroclinicTargetArtifactEl.value === workflowHeteroclinicSourceArtifactEl.value && options.length > 1) {
      const alt = options.find((item) => item.id !== workflowHeteroclinicSourceArtifactEl.value);
      workflowHeteroclinicTargetArtifactEl.value = alt ? alt.id : workflowHeteroclinicTargetArtifactEl.value;
    }
  }

  function ensureDistinctHeteroclinicArtifacts(changed = "source") {
    if (!workflowHeteroclinicSourceArtifactEl || !workflowHeteroclinicTargetArtifactEl) return;
    if (workflowHeteroclinicSourceArtifactEl.value !== workflowHeteroclinicTargetArtifactEl.value) return;
    const options = manifoldArtifactOptions();
    if (options.length < 2) return;
    if (changed === "source") {
      const altTarget = options.find((item) => item.id !== workflowHeteroclinicSourceArtifactEl.value);
      if (altTarget) workflowHeteroclinicTargetArtifactEl.value = altTarget.id;
      return;
    }
    const altSource = options.find((item) => item.id !== workflowHeteroclinicTargetArtifactEl.value);
    if (altSource) workflowHeteroclinicSourceArtifactEl.value = altSource.id;
  }

  function refreshOverlayFlagsFromLibrary() {
    orbitVisible = artifactLibrary.some((a) => a.type === "orbit" && a.visible);
    orbitFamilyVisible = artifactLibrary.some((a) => a.type === "orbit_family" && a.visible);
    manifoldVisible = artifactLibrary.some((a) => a.type === "manifold" && a.visible);
    librationVisible = artifactLibrary.some((a) => a.type === "libration_points" && a.visible);
    poincareVisible = Boolean(visiblePoincareArtifactId);
  }

  function showArtifactById(id) {
    const item = artifactLibrary.find((entry) => entry.id === id);
    if (!item) return;
    const payload = artifactPayloadById.get(id);
    if (!payload) {
      void refreshArtifactById(id);
      return;
    }
    if (item.type === "orbit_family") {
      setCr3bpOrbitFamily(payload.trajectories || [], artifactOverlayKey("family", id));
      item.visible = true;
    } else if (item.type === "orbit") {
      setCr3bpOrbit(payload.states || [], artifactOverlayKey("orbit", id));
      item.visible = true;
    } else if (item.type === "manifold") {
      setCr3bpManifold(payload.trajectories || [], artifactOverlayKey("manifold", id));
      item.visible = true;
    } else if (item.type === "libration_points") {
      setLibrationPoints(payload.points || []);
      for (const other of artifactLibrary) {
        if (other.type === "libration_points") other.visible = false;
      }
      item.visible = true;
    } else if (item.type === "poincare_map") {
      poincareData = payload;
      showPoincareMapPanel();
      visiblePoincareArtifactId = id;
      for (const other of artifactLibrary) {
        if (other.type === "poincare_map" && other.id !== id) other.visible = false;
      }
      item.visible = true;
    } else if (item.type === "center_manifold") {
      centerData = payload;
      plotController.renderWorkflowPanel({
        title: `Center manifold coefficients (L${payload.libration_point})`,
        xLabel: "x",
        yLabel: "y",
        points: [],
        coefficients: payload?.coefficients || [],
      });
      plotController.activateWorkflowTab();
      item.visible = true;
    } else if (item.type === "initial_condition" && Array.isArray(payload.seed_state)) {
      const y0 = getRequiredElement("y0Input");
      y0.value = payload.seed_state.map((v) => Number(v).toPrecision(16)).join(", ");
      item.visible = true;
      icGenerated = true;
      setIcStatus("Artifact seed state loaded into initial conditions.");
    }
    refreshOverlayFlagsFromLibrary();
    persistArtifactLibrary();
    renderArtifactLibrary();
    updateArtifactStates();
  }

  function hideArtifactById(id) {
    const item = artifactLibrary.find((entry) => entry.id === id);
    if (!item) return;
    if (item.type === "orbit_family") {
      clearCr3bpOrbitFamilyOverlay(artifactOverlayKey("family", id));
    } else if (item.type === "orbit") {
      clearCr3bpOrbitOverlay(artifactOverlayKey("orbit", id));
    } else if (item.type === "manifold") {
      clearCr3bpManifoldOverlay(artifactOverlayKey("manifold", id));
    } else if (item.type === "libration_points") {
      clearLibrationPoints();
    } else if (item.type === "poincare_map") {
      if (visiblePoincareArtifactId === id) {
        hidePoincareMapPanel();
        visiblePoincareArtifactId = null;
      }
    } else if (item.type === "center_manifold") {
      plotController.renderWorkflowPanel({
        title: "Workflow plot",
        xLabel: "x",
        yLabel: "y",
        points: [],
      });
    }
    item.visible = false;
    refreshOverlayFlagsFromLibrary();
    persistArtifactLibrary();
    renderArtifactLibrary();
    updateArtifactStates();
  }

  function registerArtifact({ id = null, type, label, params = {}, payload = null, summary = "", visible = true }) {
    const artifactId = id || (globalThis.crypto?.randomUUID?.() || `artifact-${Date.now()}-${Math.random().toString(36).slice(2, 8)}`);
    let item = artifactLibrary.find((entry) => entry.id === artifactId);
    if (!item) {
      item = {
        id: artifactId,
        type,
        label,
        params,
        summary,
        visible: false,
        createdAt: Date.now(),
      };
      artifactLibrary.push(item);
    } else {
      item.type = type;
      item.label = label;
      item.params = params;
      item.summary = summary;
    }
    if (payload) artifactPayloadById.set(artifactId, payload);
    if (visible) {
      showArtifactById(artifactId);
    } else {
      persistArtifactLibrary();
      renderArtifactLibrary();
    }
    return artifactId;
  }

  async function refreshArtifactById(id) {
    const item = artifactLibrary.find((entry) => entry.id === id);
    if (!item) return;
    try {
      if (item.type === "orbit_family") {
        await generateOrbitFamilyArtifact({ requestOverride: item.params, artifactId: id });
      } else if (item.type === "orbit") {
        await computeOrbitArtifact({ requestOverride: item.params, artifactId: id });
      } else if (item.type === "manifold") {
        await computeManifoldArtifact({ requestOverride: item.params, artifactId: id });
      } else if (item.type === "center_manifold") {
        await computeCenterManifoldArtifact({ requestOverride: item.params, artifactId: id });
      } else if (item.type === "poincare_map") {
        await computePoincareMapArtifact({ requestOverride: item.params, artifactId: id });
      } else if (item.type === "libration_points") {
        await showLibrationOverlay({ systemOverride: item.params.system, artifactId: id });
      } else if (item.type === "initial_condition") {
        await runIcGeneration();
      }
    } catch (error) {
      const msg = error instanceof Error ? error.message : String(error);
      appendWorkflowLog(`Artifact refresh failed (${item.label}): ${msg}`);
    }
  }

  function deleteArtifactById(id) {
    hideArtifactById(id);
    const index = artifactLibrary.findIndex((entry) => entry.id === id);
    if (index >= 0) artifactLibrary.splice(index, 1);
    artifactPayloadById.delete(id);
    persistArtifactLibrary();
    renderArtifactLibrary();
    updateArtifactStates();
  }

  function renderArtifactLibrary() {
    if (!artifactLibraryListEl) {
      syncHeteroclinicArtifactSelectors();
      return;
    }
    const sorted = [...artifactLibrary].sort((a, b) => {
      const typeDelta = typeSortOrder(a.type) - typeSortOrder(b.type);
      if (typeDelta !== 0) return typeDelta;
      return (b.createdAt || 0) - (a.createdAt || 0);
    });
    artifactLibraryListEl.innerHTML = "";
    if (sorted.length === 0) {
      const empty = document.createElement("div");
      empty.className = "workflow-empty";
      empty.textContent = "No artifacts yet. Generate from Workflow to populate this list.";
      artifactLibraryListEl.appendChild(empty);
      syncHeteroclinicArtifactSelectors();
      return;
    }
    for (const item of sorted) {
      const row = document.createElement("div");
      row.className = "artifact-library-row";
      row.innerHTML = `
        <div class="artifact-library-meta">
          <div class="artifact-library-name">${typeLabel(item.type)} - ${item.label}</div>
          <div class="workflow-artifact-state ${item.visible ? "active" : ""}">${item.visible ? "Visible" : "Hidden"}</div>
        </div>
        <div class="artifact-library-sub">${item.summary || "No summary"}</div>
        <div class="workflow-artifact-actions">
          <button type="button" class="subtle-btn" data-artifact-action="show" data-artifact-id="${item.id}">Show</button>
          <button type="button" class="subtle-btn" data-artifact-action="hide" data-artifact-id="${item.id}">Hide</button>
          <button type="button" class="subtle-btn" data-artifact-action="refresh" data-artifact-id="${item.id}">Refresh</button>
          <button type="button" class="subtle-btn" data-artifact-action="delete" data-artifact-id="${item.id}">Delete</button>
        </div>
      `;
      artifactLibraryListEl.appendChild(row);
    }
    syncHeteroclinicArtifactSelectors();
  }

  function setLibrationStatus(text, isError = false) {
    if (!librationStatusEl) return;
    librationStatusEl.textContent = text || "";
    librationStatusEl.style.color = isError ? "var(--danger)" : "var(--muted)";
  }

  function clearLibrationOverlay() {
    clearLibrationPoints();
    librationVisible = false;
    setLibrationStatus("");
    updateArtifactStates();
  }

  function showOrbitOverlay(data = orbitData, overlayId = "active-orbit") {
    if (!Array.isArray(data?.states) || data.states.length < 2) return;
    setCr3bpOrbit(data.states, overlayId);
    orbitVisible = true;
    updateArtifactStates();
  }

  function clearOrbitOverlay() {
    clearCr3bpOrbitOverlay("active-orbit");
    orbitVisible = artifactLibrary.some((a) => a.type === "orbit" && a.visible);
    updateArtifactStates();
  }

  function clearOrbitData() {
    orbitData = null;
    clearOrbitOverlay();
    setMiniStatus(workflowArtifactOrbitStatusEl, "");
  }

  function showOrbitFamilyOverlay(data = orbitFamilyData, overlayId = "active-family") {
    if (!data?.trajectories?.length) return;
    setCr3bpOrbitFamily(data.trajectories, overlayId);
    orbitFamilyVisible = true;
    updateArtifactStates();
  }

  function clearOrbitFamilyOverlay() {
    clearCr3bpOrbitFamilyOverlay("active-family");
    orbitFamilyVisible = artifactLibrary.some((a) => a.type === "orbit_family" && a.visible);
    updateArtifactStates();
  }

  function clearOrbitFamilyData() {
    orbitFamilyData = null;
    clearOrbitFamilyOverlay();
    setMiniStatus(workflowArtifactFamilyStatusEl, "");
  }

  function showManifoldOverlay(data = manifoldData, overlayId = "active-manifold") {
    if (!data?.trajectories?.length) return;
    setCr3bpManifold(data.trajectories, overlayId);
    manifoldVisible = true;
    updateArtifactStates();
  }

  function clearManifoldOverlay() {
    clearCr3bpManifoldOverlay("active-manifold");
    manifoldVisible = artifactLibrary.some((a) => a.type === "manifold" && a.visible);
    updateArtifactStates();
  }

  function clearManifoldData() {
    manifoldData = null;
    clearManifoldOverlay();
    setMiniStatus(workflowArtifactManifoldStatusEl, "");
  }

  function showPoincareMapPanel() {
    if (!poincareData?.points?.length) return;
    plotController.renderWorkflowPanel({
      title: `Poincare Map (${poincareData.section_coord})`,
      xLabel: poincareData.axis_x,
      yLabel: poincareData.axis_y,
      points: poincareData.points,
      coefficients: poincareData.coefficients || [],
    });
    plotController.activateWorkflowTab();
    workflowPanelMode = "poincare";
    poincareVisible = true;
    updateArtifactStates();
  }

  function hidePoincareMapPanel() {
    if (workflowPanelMode === "poincare") {
      plotController.renderWorkflowPanel({
        title: "Workflow plot",
        xLabel: "x",
        yLabel: "y",
        points: [],
      });
      workflowPanelMode = null;
    }
    poincareVisible = false;
    updateArtifactStates();
  }

  function clearPoincareMapData() {
    poincareData = null;
    hidePoincareMapPanel();
    setMiniStatus(workflowArtifactPoincareStatusEl, "");
  }

  function showHeteroclinicMapPanel(data = heteroclinicData) {
    if (!data) return;
    const sourcePoints = Array.isArray(data.points_src) ? data.points_src : [];
    const targetPoints = Array.isArray(data.points_tgt) ? data.points_tgt : [];
    const connectionPoints = Array.isArray(data.connections)
      ? data.connections.map((item) => item?.point2d).filter((p) => Array.isArray(p) && Number.isFinite(p[0]) && Number.isFinite(p[1]))
      : [];
    const labels = Array.isArray(data.labels) ? data.labels : [];
    const xLabel = String(labels[0] || data?.plane_coords?.[0] || "x");
    const yLabel = String(labels[1] || data?.plane_coords?.[1] || "y");
    const bestDeltaV = Number(data?.best_delta_v);
    const summaryHtml = `
      <div class="workflow-meta-title">Heteroclinic search</div>
      <div class="workflow-meta-empty">
        Candidates: ${Number(data?.connection_count || 0)}<br />
        Ballistic: ${Number(data?.ballistic_count || 0)}<br />
        Impulsive: ${Number(data?.impulsive_count || 0)}<br />
        Best &Delta;v: ${Number.isFinite(bestDeltaV) ? bestDeltaV.toExponential(3) : "n/a"}
      </div>
    `;
    plotController.renderWorkflowPanel({
      title: "Heteroclinic Intersection Map",
      xLabel,
      yLabel,
      traces: [
        { name: "Source manifold section", points: sourcePoints, color: "#58d5ff", size: 3, opacity: 0.35 },
        { name: "Target manifold section", points: targetPoints, color: "#b083ff", size: 3, opacity: 0.35 },
        { name: "Connections", points: connectionPoints, color: "#ff9f43", size: 5, opacity: 0.95 },
      ],
      metaHtml: summaryHtml,
    });
    plotController.activateWorkflowTab();
    workflowPanelMode = "heteroclinic";
    heteroclinicVisible = true;
    updateArtifactStates();
  }

  function hideHeteroclinicMapPanel() {
    if (workflowPanelMode === "heteroclinic") {
      plotController.renderWorkflowPanel({
        title: "Workflow plot",
        xLabel: "x",
        yLabel: "y",
        points: [],
      });
      workflowPanelMode = null;
    }
    heteroclinicVisible = false;
    updateArtifactStates();
  }

  function clearHeteroclinicData() {
    heteroclinicData = null;
    hideHeteroclinicMapPanel();
    setMiniStatus(workflowArtifactHeteroclinicStatusEl, "");
  }

  async function showLibrationOverlay({ systemOverride = null, artifactId = null, forceRefresh = false } = {}) {
    if (modelSelectEl.value !== "cr3bp") {
      clearLibrationOverlay();
      setLibrationStatus("Libration points are available only for CR3BP.", true);
      return;
    }
    if (currentFrameType !== "cr3bp_rotating") {
      setLibrationStatus("Switch frame to CR3BP Rotating to display libration points.", true);
      return;
    }
    const systemId = systemOverride || centralBodyEl.value;
    if (!systemId) {
      setLibrationStatus("Select a CR3BP system first.", true);
      return;
    }
    const preferredArtifactId = artifactId || librationArtifactId(systemId);
    if (!forceRefresh) {
      const cached = artifactPayloadById.get(preferredArtifactId);
      const cachedPoints = Array.isArray(cached?.points) ? cached.points : [];
      if (cachedPoints.length > 0) {
        setLibrationPoints(cachedPoints);
        librationVisible = true;
        setLibrationStatus("L1-L5 displayed in CR3BP rotating frame.");
        registerArtifact({
          id: preferredArtifactId,
          type: "libration_points",
          label: systemId,
          params: { system: systemId },
          payload: cached,
          summary: `${cachedPoints.length} points`,
          visible: true,
        });
        updateArtifactStates();
        return;
      }
    }

    librationLoading = true;
    updateArtifactStates();
    try {
      setLibrationStatus("Loading libration points...");
      appendWorkflowLog(`Libration: fetching points for ${systemId}`);
      const data = await fetchCr3bpLibrationPoints({
        system: systemId,
        session_id: workflowSessionId,
      });
      const points = Array.isArray(data?.points) ? data.points : [];
      setLibrationPoints(points);
      librationVisible = true;
      setLibrationStatus("L1-L5 displayed in CR3BP rotating frame.");
      appendWorkflowLog("Libration: displayed L1-L5 overlay");
      registerArtifact({
        id: preferredArtifactId,
        type: "libration_points",
        label: systemId,
        params: { system: systemId },
        payload: data,
        summary: `${points.length} points`,
        visible: true,
      });
    } finally {
      librationLoading = false;
      updateArtifactStates();
    }
  }

  function showCurrentSystemLibrationArtifact({ forceRefresh = false } = {}) {
    const systemId = centralBodyEl.value;
    if (!systemId) return Promise.resolve();
    return showLibrationOverlay({
      systemOverride: systemId,
      artifactId: librationArtifactId(systemId),
      forceRefresh,
    });
  }

  function setupWorkflowSubmenus() {
    const menuHosts = Array.from(document.querySelectorAll("[data-workflow-menu-group]"));
    for (const host of menuHosts) {
      const row = host.closest(".workflow-artifact-row");
      if (!row) continue;
      const buttons = Array.from(host.querySelectorAll("[data-workflow-menu-tab]"));
      const panels = Array.from(row.querySelectorAll("[data-workflow-menu-panel]"));
      if (buttons.length === 0 || panels.length === 0) continue;
      const setActive = (tabId) => {
        for (const btn of buttons) {
          btn.classList.toggle("active", btn.getAttribute("data-workflow-menu-tab") === tabId);
        }
        for (const panel of panels) {
          panel.classList.toggle("active", panel.getAttribute("data-workflow-menu-panel") === tabId);
        }
      };
      for (const btn of buttons) {
        btn.addEventListener("click", () => setActive(btn.getAttribute("data-workflow-menu-tab")));
      }
      setActive(buttons[0].getAttribute("data-workflow-menu-tab"));
    }
  }

  function inferValidAxes(sectionCoord) {
    const key = String(sectionCoord || "").toLowerCase();
    if (key === "q3" || key === "p3") return ["q2", "p2"];
    if (key === "q2" || key === "p2") return ["q3", "p3"];
    return ["q2", "p2"];
  }

  function setPoincareAxisOptions(validAxes, preferredX = null, preferredY = null) {
    if (!workflowPoincareAxisXEl || !workflowPoincareAxisYEl) return;
    const axes = Array.isArray(validAxes) && validAxes.length >= 2 ? validAxes : ["q2", "p2"];
    const prevX = preferredX || workflowPoincareAxisXEl.value;
    const prevY = preferredY || workflowPoincareAxisYEl.value;
    workflowPoincareAxisXEl.innerHTML = "";
    workflowPoincareAxisYEl.innerHTML = "";
    for (const axis of axes) {
      const optX = document.createElement("option");
      optX.value = axis;
      optX.textContent = axis;
      workflowPoincareAxisXEl.appendChild(optX);
      const optY = document.createElement("option");
      optY.value = axis;
      optY.textContent = axis;
      workflowPoincareAxisYEl.appendChild(optY);
    }
    workflowPoincareAxisXEl.value = axes.includes(prevX) ? prevX : axes[0];
    workflowPoincareAxisYEl.value = axes.includes(prevY) ? prevY : (axes[1] || axes[0]);
    if (workflowPoincareAxisXEl.value === workflowPoincareAxisYEl.value && axes.length > 1) {
      workflowPoincareAxisYEl.value = axes.find((x) => x !== workflowPoincareAxisXEl.value) || axes[0];
    }
  }

  function syncOrbitFamilyTargetAxisOptions() {
    if (!workflowFamilyTargetParameterEl) return;
    const family = String(workflowOrbitFamilyEl?.value || "halo").toLowerCase();
    const previous = String(workflowFamilyTargetParameterEl.value || "auto").toLowerCase();
    const allowedByFamily = {
      halo: ["auto", "z"],
      lyapunov: ["auto", "x", "y"],
      vertical: ["auto", "x", "y", "z"],
      lissajous: ["auto", "z"],
    };
    const allowed = allowedByFamily[family] || ["auto"];
    workflowFamilyTargetParameterEl.innerHTML = "";
    for (const axis of allowed) {
      const option = document.createElement("option");
      option.value = axis;
      option.textContent = axis;
      workflowFamilyTargetParameterEl.appendChild(option);
    }
    workflowFamilyTargetParameterEl.value = allowed.includes(previous) ? previous : "auto";
  }

  function syncOrbitSeedParamVisibility() {
    const family = String(workflowOrbitFamilyEl?.value || "halo").toLowerCase();
    const setVisible = (el, visible) => {
      if (!el) return;
      el.style.display = visible ? "" : "none";
    };
    const isHalo = family === "halo";
    const isLyapunov = family === "lyapunov";
    const isVertical = family === "vertical";
    const isLissajous = family === "lissajous";
    setVisible(workflowOrbitZenithFieldEl, isHalo);
    setVisible(workflowOrbitAmplitudeXFieldEl, isLyapunov);
    setVisible(workflowOrbitAmplitudeYFieldEl, isLissajous);
    setVisible(workflowOrbitAmplitudeZFieldEl, isHalo || isVertical || isLissajous);
    setVisible(workflowOrbitPhiFieldEl, isLissajous);
    setVisible(workflowOrbitPsiFieldEl, isLissajous);
  }

  function syncHeteroclinicPlaneCoordOptions() {
    if (!workflowHeteroclinicSectionAxisEl || !workflowHeteroclinicPlaneCoordXEl || !workflowHeteroclinicPlaneCoordYEl) return;
    const axis = String(workflowHeteroclinicSectionAxisEl.value || "x").toLowerCase();
    const candidates = ["x", "y", "z"].filter((item) => item !== axis);
    const prevX = workflowHeteroclinicPlaneCoordXEl.value;
    const prevY = workflowHeteroclinicPlaneCoordYEl.value;
    workflowHeteroclinicPlaneCoordXEl.innerHTML = "";
    workflowHeteroclinicPlaneCoordYEl.innerHTML = "";
    for (const item of candidates) {
      const optionX = document.createElement("option");
      optionX.value = item;
      optionX.textContent = item;
      workflowHeteroclinicPlaneCoordXEl.appendChild(optionX);
      const optionY = document.createElement("option");
      optionY.value = item;
      optionY.textContent = item;
      workflowHeteroclinicPlaneCoordYEl.appendChild(optionY);
    }
    workflowHeteroclinicPlaneCoordXEl.value = candidates.includes(prevX) ? prevX : candidates[0];
    workflowHeteroclinicPlaneCoordYEl.value = candidates.includes(prevY) ? prevY : (candidates[1] || candidates[0]);
    if (workflowHeteroclinicPlaneCoordXEl.value === workflowHeteroclinicPlaneCoordYEl.value && candidates.length > 1) {
      workflowHeteroclinicPlaneCoordYEl.value = candidates.find((item) => item !== workflowHeteroclinicPlaneCoordXEl.value) || candidates[0];
    }
  }

  function buildOrbitSeedRequest() {
    const family = String(workflowOrbitFamilyEl?.value || "halo");
    const librationPoint = Number(workflowOrbitLibrationPointEl?.value || "1");
    const req = {
      session_id: workflowSessionId,
      system: centralBodyEl.value,
      family,
      libration_point: librationPoint,
      zenith: String(workflowOrbitZenithEl?.value || "northern"),
    };
    const amplitudeX = parsePositiveNumber(workflowOrbitAmplitudeXEl?.value, null);
    const amplitudeY = parsePositiveNumber(workflowOrbitAmplitudeYEl?.value, null);
    const amplitudeZ = parsePositiveNumber(workflowOrbitAmplitudeZEl?.value, null);
    if (amplitudeX != null) req.amplitude_x = amplitudeX;
    if (amplitudeY != null) req.amplitude_y = amplitudeY;
    if (amplitudeZ != null) req.amplitude_z = amplitudeZ;
    if (family.toLowerCase() === "lissajous") {
      const phi = Number(workflowOrbitPhiEl?.value ?? 0);
      const psi = Number(workflowOrbitPsiEl?.value ?? 0);
      if (Number.isFinite(phi)) req.phi = phi;
      if (Number.isFinite(psi)) req.psi = psi;
    }
    return req;
  }

  function buildHeteroclinicRequest() {
    const sourceId = String(workflowHeteroclinicSourceArtifactEl?.value || "");
    const targetId = String(workflowHeteroclinicTargetArtifactEl?.value || "");
    if (!sourceId || !targetId) {
      throw new Error("Select source and target manifold artifacts first.");
    }
    if (sourceId === targetId) {
      throw new Error("Select two distinct manifold artifacts (source and target).");
    }
    const source = artifactLibrary.find((item) => item.id === sourceId && item.type === "manifold");
    const target = artifactLibrary.find((item) => item.id === targetId && item.type === "manifold");
    if (!source || !target) {
      throw new Error("Selected manifold artifacts are no longer available. Recreate them and retry.");
    }
    const sourceParams = source.params && typeof source.params === "object" ? source.params : {};
    const targetParams = target.params && typeof target.params === "object" ? target.params : {};
    const sourceSystem = String(sourceParams.system || centralBodyEl.value);
    const targetSystem = String(targetParams.system || centralBodyEl.value);
    if (sourceSystem !== targetSystem) {
      throw new Error("Source and target manifolds must belong to the same CR3BP system.");
    }
    const directionRaw = String(workflowHeteroclinicDirectionEl?.value || "both").trim();
    const direction = directionRaw === "1" ? 1 : (directionRaw === "-1" ? -1 : null);
    const sectionOffsetValue = Number(workflowHeteroclinicSectionOffsetEl?.value);
    const workersValue = parseInteger(workflowHeteroclinicWorkersEl?.value, null);
    const buildSeed = (params) => ({
      family: String(params.family || "halo").toLowerCase(),
      libration_point: Number(params.libration_point || 1),
      amplitude_x: Number.isFinite(Number(params.amplitude_x)) ? Number(params.amplitude_x) : null,
      amplitude_z: Number.isFinite(Number(params.amplitude_z)) ? Number(params.amplitude_z) : null,
      zenith: String(params.zenith || "northern").toLowerCase(),
    });
    const buildManifold = (params) => ({
      stable: Boolean(params.stable),
      direction: String(params.direction || "positive"),
      step: parsePositiveNumber(params.step, 0.02),
      integration_fraction: parsePositiveNumber(params.integration_fraction, 0.75),
      eigenvector_index: parseInteger(params.eigenvector_index, 1),
      displacement: parsePositiveNumber(params.displacement, 1e-6),
      dt: parsePositiveNumber(params.dt, 1e-3),
      method: String(params.method || "adaptive"),
      order: parseInteger(params.order, 8),
      propagation_steps: parseInteger(params.propagation_steps, 1000),
    });
    return {
      session_id: workflowSessionId,
      system: sourceSystem,
      source_seed: buildSeed(sourceParams),
      target_seed: buildSeed(targetParams),
      source_manifold: buildManifold(sourceParams),
      target_manifold: buildManifold(targetParams),
      section: {
        section_axis: String(workflowHeteroclinicSectionAxisEl?.value || "x"),
        section_offset: Number.isFinite(sectionOffsetValue) ? sectionOffsetValue : null,
        plane_coords: [
          String(workflowHeteroclinicPlaneCoordXEl?.value || "y"),
          String(workflowHeteroclinicPlaneCoordYEl?.value || "z"),
        ],
        direction,
      },
      search: {
        delta_v_tol: parsePositiveNumber(workflowHeteroclinicDeltaVTolEl?.value, 1.0),
        ballistic_tol: parsePositiveNumber(workflowHeteroclinicBallisticTolEl?.value, 1e-8),
        eps2d: parsePositiveNumber(workflowHeteroclinicEps2dEl?.value, 1e-3),
        n_workers: workersValue,
      },
      source_artifact_id: sourceId,
      target_artifact_id: targetId,
    };
  }

  function buildCr3bpSeedRequest() {
    const family = String(cr3bpFamilyEl?.value || "halo");
    const librationPoint = Number(cr3bpLibrationPointEl?.value || "1");
    const req = {
      session_id: workflowSessionId,
      system: centralBodyEl.value,
      family,
      libration_point: librationPoint,
      zenith: String(cr3bpZenithEl?.value || "northern"),
    };
    const amplitudeX = parsePositiveNumber(cr3bpAmplitudeXEl?.value, null);
    const amplitudeZ = parsePositiveNumber(cr3bpAmplitudeZEl?.value, null);
    if (amplitudeX != null) req.amplitude_x = amplitudeX;
    if (amplitudeZ != null) req.amplitude_z = amplitudeZ;
    return req;
  }

  async function generateOrbitFamilyArtifact({ requestOverride = null, artifactId = null } = {}) {
    familyGenerating = true;
    updateArtifactStates();
    try {
      const seedReq = buildOrbitSeedRequest();
      if (!requestOverride && !orbitData?.seed_request) {
        throw new Error("Compute Orbit first; Orbit Family is based on the current Orbit seed.");
      }
      if (seedReq.family === "lissajous") {
        throw new Error("Orbit-family workflow currently supports halo, lyapunov, and vertical.");
      }
      const familyForTarget = seedReq.family === "lyapunov" ? seedReq.amplitude_x : seedReq.amplitude_z;
      const targetAxis = String(requestOverride?.target_axis || workflowFamilyTargetParameterEl?.value || "auto").toLowerCase();
      const target = Number.isFinite(familyForTarget) ? Number(familyForTarget) + 0.2 : undefined;
      const stepSize = parsePositiveNumber(requestOverride?.step_size ?? workflowFamilyStepSizeEl?.value, 0.01);
      const maxMembers = parseInteger(requestOverride?.max_members ?? workflowFamilyMaxMembersEl?.value, 25);
      const propagationSteps = parseInteger(requestOverride?.propagation_steps ?? workflowFamilyPropagationStepsEl?.value, 800);
      const requestPayload = {
        ...(orbitData?.seed_request || seedReq),
        ...(requestOverride && typeof requestOverride === "object" ? requestOverride : {}),
        target_axis: targetAxis,
        target_parameter: requestOverride?.target_parameter ?? target,
        step_size: stepSize,
        max_members: maxMembers,
        propagation_steps: propagationSteps,
      };
      setMiniStatus(workflowArtifactFamilyStatusEl, "Generating orbit family...");
      appendWorkflowLog("Orbit Family: generation requested");
      const data = await fetchCr3bpOrbitFamily(requestPayload);
      orbitFamilyData = data;
      appendWorkflowLogs(data?.logs);
      if (Array.isArray(data?.trajectories) && data.trajectories.length > 0) {
        clearCr3bpOrbitFamilyOverlay("active-family");
        registerArtifact({
          id: artifactId,
          type: "orbit_family",
          label: `${String(seedReq.family).toLowerCase()} L${seedReq.libration_point}`,
          params: requestPayload,
          payload: data,
          summary: `${data.trajectories.length} members`,
          visible: true,
        });
        setMiniStatus(
          workflowArtifactFamilyStatusEl,
          `Generated ${data.trajectories.length} members (${Math.round((data.success_rate || 0) * 100)}% success).`,
        );
      } else {
        clearOrbitFamilyOverlay();
        setMiniStatus(workflowArtifactFamilyStatusEl, "No family members returned.", true);
      }
    } finally {
      familyGenerating = false;
      updateArtifactStates();
    }
  }

  async function computeOrbitArtifact({ requestOverride = null, artifactId = null } = {}) {
    orbitComputing = true;
    updateArtifactStates();
    try {
      const tfEl = document.getElementById("tf");
      const orbitSeedReq = {
        ...buildOrbitSeedRequest(),
        ...(requestOverride?.seed_request && typeof requestOverride.seed_request === "object" ? requestOverride.seed_request : {}),
      };
      const ic = await fetchCr3bpInitialCondition(orbitSeedReq);
      if (!Array.isArray(ic?.initial_state) || ic.initial_state.length !== 6) {
        throw new Error("Orbit seed generation failed for selected orbit parameters.");
      }
      const y0 = getRequiredElement("y0Input");
      y0.value = ic.initial_state.map((v) => Number(v).toPrecision(16)).join(", ");
      const explicitPeriod = Number(requestOverride?.period_nd);
      const fallbackTf = Number(tfEl?.value);
      const periodNd = Number.isFinite(explicitPeriod) && explicitPeriod > 0
        ? explicitPeriod
        : (Number.isFinite(Number(ic.period_nd)) && Number(ic.period_nd) > 0
          ? Number(ic.period_nd)
          : (Number.isFinite(latestIcPeriodNd) && latestIcPeriodNd > 0 ? latestIcPeriodNd : fallbackTf));
      if (tfEl && Number.isFinite(periodNd) && periodNd > 0) {
        tfEl.value = Number(periodNd).toPrecision(12);
      }
      setMiniStatus(workflowArtifactOrbitStatusEl, "Computing one-period orbit...");
      appendWorkflowLog("Orbit: one-period propagation requested");
      await simulationController.runSim();
      const systemSpec = simulationController.getCr3bpSystemSpec(orbitSeedReq.system || centralBodyEl.value);
      const rotatingReferenceBody = String(systemSpec?.primary || currentReferenceBody || "earth");
      const reframed = await fetchReframe("cr3bp_rotating", rotatingReferenceBody);
      const states = Array.isArray(reframed?.trajectory_states)
        ? reframed.trajectory_states
          .map((state) => (Array.isArray(state) ? state.slice(0, 3).map((v) => Number(v)) : null))
          .filter((state) => Array.isArray(state) && state.length === 3 && state.every((v) => Number.isFinite(v)))
        : [];
      if (states.length < 2) {
        throw new Error("Simulation did not return enough CR3BP rotating-frame states for orbit artifact.");
      }
      orbitData = { states, period_nd: periodNd, seed_request: orbitSeedReq };
      clearCr3bpOrbitOverlay("active-orbit");
      registerArtifact({
        id: artifactId,
        type: "orbit",
        label: `${String(orbitSeedReq.family || "orbit").toLowerCase()} L${String(orbitSeedReq.libration_point || "1")}`,
        params: { period_nd: periodNd, seed_request: orbitSeedReq },
        payload: orbitData,
        summary: `${states.length} propagated states`,
        visible: true,
      });
      setMiniStatus(workflowArtifactOrbitStatusEl, `Computed one-period orbit (${states.length} states).`);
    } finally {
      orbitComputing = false;
      updateArtifactStates();
    }
  }

  function mapSidebarIntegratorToManifold() {
    const methodEl = document.getElementById("method");
    const value = String(methodEl?.value || "dop853").toLowerCase();
    const adaptive = ["dop853", "rk45"];
    const method = adaptive.includes(value) ? "adaptive" : "fixed";
    const orderMap = { dop853: 8, rk45: 5, rk4: 4, rk6: 6, rk8: 8 };
    const order = orderMap[value] ?? 8;
    return { method, order };
  }

  async function computeManifoldArtifact({ requestOverride = null, artifactId = null } = {}) {
    manifoldComputing = true;
    updateArtifactStates();
    try {
      const seedReq = buildOrbitSeedRequest();
      if (!requestOverride && !orbitData?.seed_request) {
        throw new Error("Compute Orbit first; Manifold is based on the current Orbit seed.");
      }
      if (seedReq.family === "lissajous") {
        throw new Error("Manifold workflow currently supports halo, lyapunov, and vertical seeds.");
      }
      setMiniStatus(workflowArtifactManifoldStatusEl, "Computing manifold...");
      const stable = String((requestOverride?.stable ?? workflowManifoldStableEl?.value) || "true") !== "false";
      const direction = String((requestOverride?.direction ?? workflowManifoldDirectionEl?.value) || "positive");
      const numTrajectories = parseInteger(requestOverride?.num_trajectories ?? workflowManifoldNumTrajectoriesEl?.value, 50);
      const step = numTrajectories > 0 ? 1 / numTrajectories : 0.02;
      const eigenvectorIndex = parseInteger(requestOverride?.eigenvector_index ?? workflowManifoldEigenvectorIndexEl?.value, 1);
      const displacement = parsePositiveNumber(requestOverride?.displacement ?? workflowManifoldDisplacementEl?.value, 1e-6);

      const t0El = document.getElementById("t0");
      const tfEl = document.getElementById("tf");
      const nptsEl = document.getElementById("npts");
      const t0 = Number(t0El?.value) || 0;
      const tf = Number(tfEl?.value) || 2 * Math.PI * 0.75;
      const npts = parseInteger(nptsEl?.value, 2000) || 2000;
      const integrationFraction = tf / (2 * Math.PI);
      const propagationSteps = Math.max(10, parseInteger(requestOverride?.propagation_steps ?? npts, 2000) || 2000);
      const dt = Number.isFinite(Number(requestOverride?.dt))
        ? Number(requestOverride.dt)
        : (tf > t0 && propagationSteps > 0 ? (tf - t0) / propagationSteps : 1e-3);

      const { method, order } = mapSidebarIntegratorToManifold();

      appendWorkflowLog("Manifold: computation requested");
      const requestPayload = {
        ...(orbitData?.seed_request || seedReq),
        ...(requestOverride && typeof requestOverride === "object" ? requestOverride : {}),
        stable,
        direction,
        step,
        integration_fraction: integrationFraction,
        eigenvector_index: eigenvectorIndex,
        displacement,
        dt,
        method,
        order,
        propagation_steps: propagationSteps,
      };
      const data = await fetchCr3bpManifold(requestPayload);
      manifoldData = data;
      appendWorkflowLogs(data?.logs);
      if (Array.isArray(data?.trajectories) && data.trajectories.length > 0) {
        clearCr3bpManifoldOverlay("active-manifold");
        registerArtifact({
          id: artifactId,
          type: "manifold",
          label: `${String(seedReq.family).toLowerCase()} L${seedReq.libration_point} ${stable ? "stable" : "unstable"}`,
          params: requestPayload,
          payload: data,
          summary: `${data.trajectories.length} branches`,
          visible: true,
        });
        setMiniStatus(
          workflowArtifactManifoldStatusEl,
          `Computed ${data.trajectories.length} branches (${Math.round((data.success_rate || 0) * 100)}% success).`,
        );
      } else {
        clearManifoldOverlay();
        setMiniStatus(workflowArtifactManifoldStatusEl, "No manifold trajectories returned.", true);
      }
    } finally {
      manifoldComputing = false;
      updateArtifactStates();
    }
  }

  async function computeCenterManifoldArtifact({ requestOverride = null, artifactId = null } = {}) {
    centerComputing = true;
    updateArtifactStates();
    const degree = parseInteger(requestOverride?.degree ?? workflowCenterDegreeEl?.value, 6);
    const librationPoint = Number((requestOverride?.libration_point ?? workflowCenterLibrationPointEl?.value) || "1");
    const energy = Number(requestOverride?.energy ?? workflowCenterEnergyEl?.value);
    const sectionCoord = String((requestOverride?.section_coord ?? workflowCenterSectionCoordEl?.value) || "q3");
    try {
      setMiniStatus(workflowArtifactCenterStatusEl, "Computing center manifold...");
      appendWorkflowLog(`Center Manifold: compute requested for L${librationPoint}`);
      const requestPayload = {
        session_id: workflowSessionId,
        system: requestOverride?.system || centralBodyEl.value,
        libration_point: librationPoint,
        degree,
        energy: Number.isFinite(energy) ? energy : 0.7,
        section_coord: sectionCoord,
      };
      const data = await fetchCr3bpCenterManifold(requestPayload);
      centerData = data;
      appendWorkflowLogs(data?.logs);
      setMiniStatus(
        workflowArtifactCenterStatusEl,
        `Computed degree ${data.degree} center manifold at L${data.libration_point}.`,
      );
      icGenerated = true;
      if (Array.isArray(data.seed_state) && data.seed_state.length === 6) {
        const y0 = getRequiredElement("y0Input");
        y0.value = data.seed_state.map((v) => Number(v).toPrecision(16)).join(", ");
        setIcStatus("Center manifold seed pushed to initial state.");
      }
      plotController.renderWorkflowPanel({
        title: `Center manifold coefficients (L${librationPoint})`,
        xLabel: "x",
        yLabel: "y",
        points: [],
        coefficients: data?.coefficients || [],
      });
      plotController.activateWorkflowTab();
      workflowPanelMode = "center";
      registerArtifact({
        id: artifactId,
        type: "center_manifold",
        label: `L${librationPoint} d${degree}`,
        params: requestPayload,
        payload: data,
        summary: `Degree ${degree}, section ${sectionCoord}`,
        visible: true,
      });
    } finally {
      centerComputing = false;
      updateArtifactStates();
    }
  }

  async function computePoincareMapArtifact({ requestOverride = null, artifactId = null } = {}) {
    poincareComputing = true;
    updateArtifactStates();
    const degree = parseInteger(requestOverride?.degree ?? workflowPoincareDegreeEl?.value, 6);
    const librationPoint = Number((requestOverride?.libration_point ?? workflowPoincareLibrationPointEl?.value) || "1");
    const energy = Number(requestOverride?.energy ?? workflowPoincareEnergyEl?.value);
    const sectionCoord = String((requestOverride?.section_coord ?? workflowPoincareSectionCoordEl?.value) || "q3");
    const axisX = String((requestOverride?.axis_x ?? workflowPoincareAxisXEl?.value) || "q2");
    const axisY = String((requestOverride?.axis_y ?? workflowPoincareAxisYEl?.value) || "p2");
    try {
      setMiniStatus(workflowArtifactPoincareStatusEl, "Computing Poincare map...");
      appendWorkflowLog(`Poincare Map: compute requested for L${librationPoint}`);
      const requestPayload = {
        session_id: workflowSessionId,
        system: requestOverride?.system || centralBodyEl.value,
        libration_point: librationPoint,
        degree,
        energy: Number.isFinite(energy) ? energy : 0.7,
        section_coord: sectionCoord,
        axis_x: axisX,
        axis_y: axisY,
      };
      const data = await fetchCr3bpCenterManifoldMap(requestPayload);
      poincareData = data;
      appendWorkflowLogs(data?.logs);
      setPoincareAxisOptions(data?.valid_axes, data?.axis_x, data?.axis_y);
      if (Array.isArray(data.points) && data.points.length > 0) {
        showPoincareMapPanel();
        const artifactRef = registerArtifact({
          id: artifactId,
          type: "poincare_map",
          label: `L${librationPoint} (${axisX},${axisY})`,
          params: requestPayload,
          payload: data,
          summary: `${data.points.length} map points`,
          visible: true,
        });
        visiblePoincareArtifactId = artifactRef;
        setMiniStatus(
          workflowArtifactPoincareStatusEl,
          `Computed ${data.points.length} section points (${axisX}, ${axisY}).`,
        );
      } else {
        hidePoincareMapPanel();
        setMiniStatus(workflowArtifactPoincareStatusEl, "No Poincare points returned.", true);
      }
    } finally {
      poincareComputing = false;
      updateArtifactStates();
    }
  }

  async function computeHeteroclinicWorkflow({ requestOverride = null } = {}) {
    heteroclinicComputing = true;
    updateArtifactStates();
    try {
      setMiniStatus(workflowArtifactHeteroclinicStatusEl, "Computing heteroclinic connections...");
      appendWorkflowLog("Heteroclinic: compute requested");
      const requestPayload = {
        ...buildHeteroclinicRequest(),
        ...(requestOverride && typeof requestOverride === "object" ? requestOverride : {}),
      };
      const data = await fetchCr3bpHeteroclinicConnections(requestPayload);
      heteroclinicData = data;
      appendWorkflowLogs(data?.logs);
      showHeteroclinicMapPanel(data);
      const bestDeltaV = Number(data?.best_delta_v);
      setMiniStatus(
        workflowArtifactHeteroclinicStatusEl,
        `Found ${Number(data?.connection_count || 0)} connections (best delta-v ${Number.isFinite(bestDeltaV) ? bestDeltaV.toExponential(3) : "n/a"}).`,
      );
    } finally {
      heteroclinicComputing = false;
      updateArtifactStates();
    }
  }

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
        registerArtifact({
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
    if (!poincareData || poincareLiftInProgress || workflowPanelMode !== "poincare") return;
    const x = Number(point?.x);
    const y = Number(point?.y);
    if (!Number.isFinite(x) || !Number.isFinite(y)) return;
    poincareLiftInProgress = true;
    setMiniStatus(workflowArtifactPoincareStatusEl, "Lifting map point to synodic IC...");
    appendWorkflowLog(`Poincare Map: clicked point (${x.toPrecision(6)}, ${y.toPrecision(6)})`);
    try {
      const lift = await fetchCr3bpCenterManifoldMapLiftPoint({
        session_id: workflowSessionId,
        system: poincareData.system || centralBodyEl.value,
        libration_point: Number(poincareData.libration_point || workflowPoincareLibrationPointEl?.value || 1),
        degree: Number(poincareData.degree || workflowPoincareDegreeEl?.value || 6),
        energy: Number(poincareData.energy || workflowPoincareEnergyEl?.value || 0.7),
        section_coord: String(poincareData.section_coord || workflowPoincareSectionCoordEl?.value || "q3"),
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
    setArtifactState(
      workflowArtifactIcStateEl,
      icGenerating ? "Generating..." : (icGenerated ? "Generated" : "Not generated"),
      icGenerating || icGenerated,
    );
    setArtifactState(
      workflowArtifactLibrationStateEl,
      librationLoading ? "Loading..." : (librationVisible ? "Visible" : "Hidden"),
      librationLoading || librationVisible,
    );
    if (workflowArtifactIcGenerateBtn) workflowArtifactIcGenerateBtn.disabled = icGenerating;
    if (workflowArtifactIcRefreshBtn) workflowArtifactIcRefreshBtn.disabled = icGenerating || !icGenerated;
    if (workflowArtifactIcClearBtn) workflowArtifactIcClearBtn.disabled = icGenerating || !icGenerated;
    if (workflowArtifactLibrationShowBtn) workflowArtifactLibrationShowBtn.disabled = librationLoading || librationVisible;
    if (workflowArtifactLibrationHideBtn) workflowArtifactLibrationHideBtn.disabled = librationLoading || !librationVisible;
    if (workflowArtifactLibrationRefreshBtn) workflowArtifactLibrationRefreshBtn.disabled = librationLoading || !librationVisible;
    if (workflowArtifactLibrationClearBtn) workflowArtifactLibrationClearBtn.disabled = librationLoading || !librationVisible;
    const hasFamily = Array.isArray(orbitFamilyData?.trajectories) && orbitFamilyData.trajectories.length > 0;
    const hasOrbit = Array.isArray(orbitData?.states) && orbitData.states.length > 1;
    setArtifactState(
      workflowArtifactOrbitStateEl,
      orbitComputing
        ? "Computing..."
        : (hasOrbit ? (orbitVisible ? "Visible" : "Computed") : "Not computed"),
      orbitComputing || hasOrbit,
    );
    if (workflowArtifactOrbitComputeBtn) workflowArtifactOrbitComputeBtn.disabled = orbitComputing;
    if (workflowArtifactOrbitShowBtn) workflowArtifactOrbitShowBtn.disabled = orbitComputing || !hasOrbit || orbitVisible;
    if (workflowArtifactOrbitHideBtn) workflowArtifactOrbitHideBtn.disabled = orbitComputing || !orbitVisible;
    if (workflowArtifactOrbitRefreshBtn) workflowArtifactOrbitRefreshBtn.disabled = orbitComputing || !hasOrbit;
    if (workflowArtifactOrbitClearBtn) workflowArtifactOrbitClearBtn.disabled = orbitComputing || !hasOrbit;
    setArtifactState(
      workflowArtifactFamilyStateEl,
      familyGenerating
        ? "Generating..."
        : (hasFamily ? (orbitFamilyVisible ? "Visible" : "Generated") : "Not generated"),
      familyGenerating || hasFamily,
    );
    if (workflowArtifactFamilyGenerateBtn) workflowArtifactFamilyGenerateBtn.disabled = familyGenerating || !hasOrbit;
    if (workflowArtifactFamilyShowBtn) workflowArtifactFamilyShowBtn.disabled = familyGenerating || !hasFamily || orbitFamilyVisible;
    if (workflowArtifactFamilyHideBtn) workflowArtifactFamilyHideBtn.disabled = familyGenerating || !orbitFamilyVisible;
    if (workflowArtifactFamilyRefreshBtn) workflowArtifactFamilyRefreshBtn.disabled = familyGenerating || !hasFamily || !hasOrbit;
    if (workflowArtifactFamilyClearBtn) workflowArtifactFamilyClearBtn.disabled = familyGenerating || !hasFamily;
    const hasManifold = Array.isArray(manifoldData?.trajectories) && manifoldData.trajectories.length > 0;
    setArtifactState(
      workflowArtifactManifoldStateEl,
      manifoldComputing
        ? "Computing..."
        : (hasManifold ? (manifoldVisible ? "Visible" : "Computed") : "Not computed"),
      manifoldComputing || hasManifold,
    );
    if (workflowArtifactManifoldComputeBtn) workflowArtifactManifoldComputeBtn.disabled = manifoldComputing || !hasOrbit;
    if (workflowArtifactManifoldShowBtn) workflowArtifactManifoldShowBtn.disabled = manifoldComputing || !hasManifold || manifoldVisible;
    if (workflowArtifactManifoldHideBtn) workflowArtifactManifoldHideBtn.disabled = manifoldComputing || !manifoldVisible;
    if (workflowArtifactManifoldRefreshBtn) workflowArtifactManifoldRefreshBtn.disabled = manifoldComputing || !hasManifold || !hasOrbit;
    if (workflowArtifactManifoldClearBtn) workflowArtifactManifoldClearBtn.disabled = manifoldComputing || !hasManifold;
    const hasCenter = Array.isArray(centerData?.seed_state) && centerData.seed_state.length === 6;
    setArtifactState(
      workflowArtifactCenterStateEl,
      centerComputing ? "Computing..." : (hasCenter ? "Computed" : "Not computed"),
      centerComputing || hasCenter,
    );
    if (workflowArtifactCenterComputeBtn) workflowArtifactCenterComputeBtn.disabled = centerComputing;
    if (workflowArtifactCenterRefreshBtn) workflowArtifactCenterRefreshBtn.disabled = centerComputing || !hasCenter;
    if (workflowArtifactCenterClearBtn) workflowArtifactCenterClearBtn.disabled = centerComputing || !hasCenter;
    const hasPoincare = Array.isArray(poincareData?.points) && poincareData.points.length > 0;
    setArtifactState(
      workflowArtifactPoincareStateEl,
      poincareComputing
        ? "Computing..."
        : (poincareLiftInProgress
          ? "Lifting..."
          : (hasPoincare ? (poincareVisible ? "Visible" : "Computed") : "Not computed")),
      poincareComputing || poincareLiftInProgress || hasPoincare,
    );
    if (workflowArtifactPoincareComputeBtn) {
      workflowArtifactPoincareComputeBtn.disabled = poincareComputing || poincareLiftInProgress;
    }
    if (workflowArtifactPoincareShowBtn) {
      workflowArtifactPoincareShowBtn.disabled =
        poincareComputing || poincareLiftInProgress || !hasPoincare || poincareVisible;
    }
    if (workflowArtifactPoincareHideBtn) {
      workflowArtifactPoincareHideBtn.disabled = poincareComputing || poincareLiftInProgress || !poincareVisible;
    }
    if (workflowArtifactPoincareRefreshBtn) {
      workflowArtifactPoincareRefreshBtn.disabled = poincareComputing || poincareLiftInProgress || !hasPoincare;
    }
    if (workflowArtifactPoincareClearBtn) {
      workflowArtifactPoincareClearBtn.disabled = poincareComputing || poincareLiftInProgress || !hasPoincare;
    }
    const hasHeteroclinic =
      (Array.isArray(heteroclinicData?.points_src) && heteroclinicData.points_src.length > 0) ||
      (Array.isArray(heteroclinicData?.points_tgt) && heteroclinicData.points_tgt.length > 0) ||
      (Array.isArray(heteroclinicData?.connections) && heteroclinicData.connections.length > 0);
    const manifoldCount = manifoldArtifactOptions().length;
    const canComputeHeteroclinic = manifoldCount >= 2;
    setArtifactState(
      workflowArtifactHeteroclinicStateEl,
      heteroclinicComputing
        ? "Computing..."
        : (hasHeteroclinic ? (heteroclinicVisible ? "Visible" : "Computed") : "Not computed"),
      heteroclinicComputing || hasHeteroclinic,
    );
    if (workflowArtifactHeteroclinicComputeBtn) {
      workflowArtifactHeteroclinicComputeBtn.disabled = heteroclinicComputing || !canComputeHeteroclinic;
    }
    if (workflowArtifactHeteroclinicShowBtn) {
      workflowArtifactHeteroclinicShowBtn.disabled = heteroclinicComputing || !hasHeteroclinic || heteroclinicVisible;
    }
    if (workflowArtifactHeteroclinicHideBtn) {
      workflowArtifactHeteroclinicHideBtn.disabled = heteroclinicComputing || !heteroclinicVisible;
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
      clearLibrationOverlay();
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
      setLibrationStatus("");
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
  const plotController = createPlotController({
    root: document,
    plotly: window.Plotly,
  });
  plotController.bindPhaseAxisHandlers(getLastResult);
  bindPlaybackControls({
    root: document,
    setAnimationPlaying,
    setAnimationSpeed,
  });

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
      if (isCr3bpRun && librationVisible) {
        await showCurrentSystemLibrationArtifact();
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
        clearLibrationOverlay();
        clearOrbitOverlay();
        clearOrbitFamilyOverlay();
        clearManifoldOverlay();
        hidePoincareMapPanel();
      } else if (librationVisible) {
        void showCurrentSystemLibrationArtifact().catch(() => {});
        if (orbitData?.states?.length) showOrbitOverlay();
        if (orbitFamilyData?.trajectories?.length) showOrbitFamilyOverlay();
        if (manifoldData?.trajectories?.length) showManifoldOverlay();
        if (poincareData?.points?.length) showPoincareMapPanel();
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
  loadArtifactLibrary();
  persistArtifactLibrary();
  renderArtifactLibrary();
  void ensureLibrationArtifactsOnLoad();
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
  if (artifactLibraryListEl) {
    artifactLibraryListEl.addEventListener("click", (event) => {
      const target = event.target instanceof Element ? event.target.closest("button[data-artifact-action]") : null;
      if (!target) return;
      const action = target.getAttribute("data-artifact-action");
      const artifactId = target.getAttribute("data-artifact-id");
      if (!action || !artifactId) return;
      if (action === "show") {
        showArtifactById(artifactId);
      } else if (action === "hide") {
        hideArtifactById(artifactId);
      } else if (action === "refresh") {
        void refreshArtifactById(artifactId);
      } else if (action === "delete") {
        deleteArtifactById(artifactId);
      }
    });
  }
  if (artifactShowAllBtn) {
    artifactShowAllBtn.addEventListener("click", () => {
      for (const item of artifactLibrary) showArtifactById(item.id);
    });
  }
  if (artifactHideAllBtn) {
    artifactHideAllBtn.addEventListener("click", () => {
      for (const item of artifactLibrary) hideArtifactById(item.id);
    });
  }
  if (artifactClearAllBtn) {
    artifactClearAllBtn.addEventListener("click", () => {
      const ids = artifactLibrary.map((item) => item.id);
      for (const id of ids) deleteArtifactById(id);
      clearCr3bpOrbit();
      clearCr3bpOrbitFamily();
      clearCr3bpManifold();
      clearLibrationPoints();
      visiblePoincareArtifactId = null;
      hidePoincareMapPanel();
      clearHeteroclinicData();
      refreshOverlayFlagsFromLibrary();
      updateArtifactStates();
    });
  }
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
      void showCurrentSystemLibrationArtifact().catch((error) => {
        setLibrationStatus(error instanceof Error ? error.message : String(error), true);
      });
    });
  }
  if (clearLibrationBtn) {
    clearLibrationBtn.addEventListener("click", () => {
      clearLibrationOverlay();
    });
  }
  if (workflowArtifactIcGenerateBtn) {
    workflowArtifactIcGenerateBtn.addEventListener("click", () => {
      void runIcGeneration().catch(() => {});
    });
  }
  if (workflowArtifactIcRefreshBtn) {
    workflowArtifactIcRefreshBtn.addEventListener("click", () => {
      void runIcGeneration().catch(() => {});
    });
  }
  if (workflowArtifactIcClearBtn) {
    workflowArtifactIcClearBtn.addEventListener("click", () => {
      icGenerated = false;
      setIcStatus("");
      updateArtifactStates();
    });
  }
  if (workflowArtifactLibrationShowBtn) {
    workflowArtifactLibrationShowBtn.addEventListener("click", () => {
      void showCurrentSystemLibrationArtifact().catch((error) => {
        setLibrationStatus(error instanceof Error ? error.message : String(error), true);
      });
    });
  }
  if (workflowArtifactLibrationHideBtn) {
    workflowArtifactLibrationHideBtn.addEventListener("click", () => {
      clearLibrationOverlay();
    });
  }
  if (workflowArtifactLibrationRefreshBtn) {
    workflowArtifactLibrationRefreshBtn.addEventListener("click", () => {
      void showCurrentSystemLibrationArtifact({ forceRefresh: true }).catch((error) => {
        setLibrationStatus(error instanceof Error ? error.message : String(error), true);
      });
    });
  }
  if (workflowArtifactLibrationClearBtn) {
    workflowArtifactLibrationClearBtn.addEventListener("click", () => {
      clearLibrationOverlay();
    });
  }
  if (workflowArtifactFamilyGenerateBtn) {
    workflowArtifactFamilyGenerateBtn.addEventListener("click", () => {
      void generateOrbitFamilyArtifact().catch((error) => {
        setMiniStatus(workflowArtifactFamilyStatusEl, error instanceof Error ? error.message : String(error), true);
      });
    });
  }
  if (workflowArtifactOrbitComputeBtn) {
    workflowArtifactOrbitComputeBtn.addEventListener("click", () => {
      void computeOrbitArtifact().catch((error) => {
        setMiniStatus(workflowArtifactOrbitStatusEl, error instanceof Error ? error.message : String(error), true);
      });
    });
  }
  if (workflowArtifactOrbitShowBtn) {
    workflowArtifactOrbitShowBtn.addEventListener("click", () => showOrbitOverlay());
  }
  if (workflowArtifactOrbitHideBtn) {
    workflowArtifactOrbitHideBtn.addEventListener("click", () => clearOrbitOverlay());
  }
  if (workflowArtifactOrbitRefreshBtn) {
    workflowArtifactOrbitRefreshBtn.addEventListener("click", () => {
      void computeOrbitArtifact().catch((error) => {
        setMiniStatus(workflowArtifactOrbitStatusEl, error instanceof Error ? error.message : String(error), true);
      });
    });
  }
  if (workflowArtifactOrbitClearBtn) {
    workflowArtifactOrbitClearBtn.addEventListener("click", () => clearOrbitData());
  }
  if (workflowArtifactFamilyShowBtn) {
    workflowArtifactFamilyShowBtn.addEventListener("click", () => showOrbitFamilyOverlay());
  }
  if (workflowArtifactFamilyHideBtn) {
    workflowArtifactFamilyHideBtn.addEventListener("click", () => clearOrbitFamilyOverlay());
  }
  if (workflowArtifactFamilyRefreshBtn) {
    workflowArtifactFamilyRefreshBtn.addEventListener("click", () => {
      void generateOrbitFamilyArtifact().catch((error) => {
        setMiniStatus(workflowArtifactFamilyStatusEl, error instanceof Error ? error.message : String(error), true);
      });
    });
  }
  if (workflowArtifactFamilyClearBtn) {
    workflowArtifactFamilyClearBtn.addEventListener("click", () => clearOrbitFamilyData());
  }
  if (workflowArtifactManifoldComputeBtn) {
    workflowArtifactManifoldComputeBtn.addEventListener("click", () => {
      void computeManifoldArtifact().catch((error) => {
        setMiniStatus(workflowArtifactManifoldStatusEl, error instanceof Error ? error.message : String(error), true);
      });
    });
  }
  if (workflowArtifactManifoldShowBtn) {
    workflowArtifactManifoldShowBtn.addEventListener("click", () => showManifoldOverlay());
  }
  if (workflowArtifactManifoldHideBtn) {
    workflowArtifactManifoldHideBtn.addEventListener("click", () => clearManifoldOverlay());
  }
  if (workflowArtifactManifoldRefreshBtn) {
    workflowArtifactManifoldRefreshBtn.addEventListener("click", () => {
      void computeManifoldArtifact().catch((error) => {
        setMiniStatus(workflowArtifactManifoldStatusEl, error instanceof Error ? error.message : String(error), true);
      });
    });
  }
  if (workflowArtifactManifoldClearBtn) {
    workflowArtifactManifoldClearBtn.addEventListener("click", () => clearManifoldData());
  }
  if (workflowArtifactCenterComputeBtn) {
    workflowArtifactCenterComputeBtn.addEventListener("click", () => {
      void computeCenterManifoldArtifact().catch((error) => {
        appendWorkflowLog(`Center Manifold error: ${error instanceof Error ? error.message : String(error)}`);
        setMiniStatus(workflowArtifactCenterStatusEl, error instanceof Error ? error.message : String(error), true);
      });
    });
  }
  if (workflowArtifactCenterRefreshBtn) {
    workflowArtifactCenterRefreshBtn.addEventListener("click", () => {
      void computeCenterManifoldArtifact().catch((error) => {
        appendWorkflowLog(`Center Manifold error: ${error instanceof Error ? error.message : String(error)}`);
        setMiniStatus(workflowArtifactCenterStatusEl, error instanceof Error ? error.message : String(error), true);
      });
    });
  }
  if (workflowArtifactCenterClearBtn) {
    workflowArtifactCenterClearBtn.addEventListener("click", () => {
      centerData = null;
      setMiniStatus(workflowArtifactCenterStatusEl, "");
      updateArtifactStates();
    });
  }
  if (workflowArtifactPoincareComputeBtn) {
    workflowArtifactPoincareComputeBtn.addEventListener("click", () => {
      void computePoincareMapArtifact().catch((error) => {
        appendWorkflowLog(`Poincare Map error: ${error instanceof Error ? error.message : String(error)}`);
        setMiniStatus(workflowArtifactPoincareStatusEl, error instanceof Error ? error.message : String(error), true);
      });
    });
  }
  if (workflowArtifactPoincareShowBtn) {
    workflowArtifactPoincareShowBtn.addEventListener("click", () => showPoincareMapPanel());
  }
  if (workflowArtifactPoincareHideBtn) {
    workflowArtifactPoincareHideBtn.addEventListener("click", () => hidePoincareMapPanel());
  }
  if (workflowArtifactPoincareRefreshBtn) {
    workflowArtifactPoincareRefreshBtn.addEventListener("click", () => {
      void computePoincareMapArtifact().catch((error) => {
        appendWorkflowLog(`Poincare Map error: ${error instanceof Error ? error.message : String(error)}`);
        setMiniStatus(workflowArtifactPoincareStatusEl, error instanceof Error ? error.message : String(error), true);
      });
    });
  }
  if (workflowArtifactPoincareClearBtn) {
    workflowArtifactPoincareClearBtn.addEventListener("click", () => clearPoincareMapData());
  }
  if (workflowArtifactHeteroclinicComputeBtn) {
    workflowArtifactHeteroclinicComputeBtn.addEventListener("click", () => {
      void computeHeteroclinicWorkflow().catch((error) => {
        const msg = error instanceof Error ? error.message : String(error);
        appendWorkflowLog(`Heteroclinic error: ${msg}`);
        setMiniStatus(workflowArtifactHeteroclinicStatusEl, msg, true);
      });
    });
  }
  if (workflowArtifactHeteroclinicShowBtn) {
    workflowArtifactHeteroclinicShowBtn.addEventListener("click", () => showHeteroclinicMapPanel());
  }
  if (workflowArtifactHeteroclinicHideBtn) {
    workflowArtifactHeteroclinicHideBtn.addEventListener("click", () => hideHeteroclinicMapPanel());
  }
  if (workflowArtifactHeteroclinicRefreshBtn) {
    workflowArtifactHeteroclinicRefreshBtn.addEventListener("click", () => {
      void computeHeteroclinicWorkflow().catch((error) => {
        const msg = error instanceof Error ? error.message : String(error);
        appendWorkflowLog(`Heteroclinic error: ${msg}`);
        setMiniStatus(workflowArtifactHeteroclinicStatusEl, msg, true);
      });
    });
  }
  if (workflowArtifactHeteroclinicClearBtn) {
    workflowArtifactHeteroclinicClearBtn.addEventListener("click", () => clearHeteroclinicData());
  }
  if (workflowHeteroclinicSourceArtifactEl) {
    workflowHeteroclinicSourceArtifactEl.addEventListener("change", () => ensureDistinctHeteroclinicArtifacts("source"));
  }
  if (workflowHeteroclinicTargetArtifactEl) {
    workflowHeteroclinicTargetArtifactEl.addEventListener("change", () => ensureDistinctHeteroclinicArtifacts("target"));
  }
  if (workflowLogClearBtn) {
    workflowLogClearBtn.addEventListener("click", () => {
      if (workflowLogStreamEl) workflowLogStreamEl.innerHTML = "";
    });
  }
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
