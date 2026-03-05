import {
  clearLibrationPoints,
  setLibrationPoints,
  focusOnBody,
  handleSimulationResult,
  loadInitialView,
  setAnimationPlaying,
  setAnimationSpeed,
  setAnimationTime,
  setReferenceFrame,
  setScrubberCallback,
} from "../main.js";
import {
  fetchBodies,
  fetchCr3bpLibrationPoints,
  fetchModels,
  runSimulation,
} from "../data/api-client.js";
import { createFrameControlsController } from "../ui/frame-controls.js";
import { setupPlayback, bindPlaybackControls } from "../ui/playback.js";
import { createPlotController } from "../ui/plots.js";
import { createSimulationFormController } from "../ui/simulation-form.js";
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

function setupPresetGlobal(simulationController) {
  window.setPreset = (key) => simulationController.applyPreset(key);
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

async function init() {
  setEpochInputToNow();
  const frameSelectEl = getRequiredElement("frameSelect");
  const frameBodyEl = getRequiredElement("frameBody");
  const modelSelectEl = getRequiredElement("modelSelect");
  const centralBodyEl = getRequiredElement("centralBody");
  const showLibrationBtn = document.getElementById("cr3bpShowLibrationBtn");
  const clearLibrationBtn = document.getElementById("cr3bpClearLibrationBtn");
  const librationStatusEl = document.getElementById("cr3bpLibrationStatus");
  let currentFrameType = frameSelectEl.value || "body_inertial";
  let currentReferenceBody = frameBodyEl.value || "earth";
  let librationVisible = false;

  function setLibrationStatus(text, isError = false) {
    if (!librationStatusEl) return;
    librationStatusEl.textContent = text || "";
    librationStatusEl.style.color = isError ? "var(--danger)" : "var(--muted)";
  }

  function clearLibrationOverlay() {
    clearLibrationPoints();
    librationVisible = false;
    setLibrationStatus("");
  }

  async function showLibrationOverlay() {
    if (modelSelectEl.value !== "cr3bp") {
      clearLibrationOverlay();
      setLibrationStatus("Libration points are available only for CR3BP.", true);
      return;
    }
    if (currentFrameType !== "cr3bp_rotating") {
      setLibrationStatus("Switch frame to CR3BP Rotating to display libration points.", true);
      return;
    }
    const systemId = centralBodyEl.value;
    if (!systemId) {
      setLibrationStatus("Select a CR3BP system first.", true);
      return;
    }
    setLibrationStatus("Loading libration points...");
    const data = await fetchCr3bpLibrationPoints(systemId);
    const points = Array.isArray(data?.points) ? data.points : [];
    setLibrationPoints(points);
    librationVisible = true;
    setLibrationStatus("L1-L5 displayed in CR3BP rotating frame.");
  }

  function syncCr3bpFrameVisibility() {
    const isCr3bp = modelSelectEl.value === "cr3bp";
    const cr3bpOption = frameSelectEl.querySelector('option[value="cr3bp_rotating"]');
    if (!cr3bpOption) return;
    cr3bpOption.hidden = !isCr3bp;
    cr3bpOption.disabled = !isCr3bp;
    if (!isCr3bp && frameSelectEl.value === "cr3bp_rotating") {
      frameSelectEl.value = "body_inertial";
      void frameController.handleFrameSelectChange();
    }
    if (!isCr3bp) {
      clearLibrationOverlay();
    }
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
    onSimulationError: ({ error }) => {
      alert(`Simulation failed: ${error.message}`);
    },
  });

  const frameController = createFrameControlsController({
    root: document,
    setReferenceFrame,
    bodyColors,
    onFrameApplied: async ({ frameType, referenceBody, result }) => {
      currentFrameType = frameType;
      currentReferenceBody = referenceBody;
      if (currentFrameType !== "cr3bp_rotating") {
        clearLibrationPoints();
      } else if (librationVisible) {
        void showLibrationOverlay().catch(() => {});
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
  modelSelectEl.addEventListener("change", syncCr3bpFrameVisibility);
  if (showLibrationBtn) {
    showLibrationBtn.addEventListener("click", () => {
      void showLibrationOverlay().catch((error) => {
        setLibrationStatus(error instanceof Error ? error.message : String(error), true);
      });
    });
  }
  if (clearLibrationBtn) {
    clearLibrationBtn.addEventListener("click", () => {
      clearLibrationOverlay();
    });
  }
  setupPanelToggle();
  setupSidebarTabs();
  setupPresetGlobal(simulationController);
  setupGlobalHotkeys();

  const runBtn = getRequiredElement("runBtn");
  runBtn.onclick = () => {
    const modelSelectEl = getRequiredElement("modelSelect");
    const frameSelectEl = getRequiredElement("frameSelect");
    const centralBodyEl = getRequiredElement("centralBody");
    const frameBodyEl = getRequiredElement("frameBody");
    void simulationController.runSim({
      simulateRequest: (payload) => runSimulation(payload),
    }).then(() => {
      if (modelSelectEl.value === "cr3bp" && frameSelectEl.value !== "cr3bp_rotating") {
        frameSelectEl.value = "cr3bp_rotating";
      }
      if (modelSelectEl.value === "cr3bp") {
        const systemSpec = simulationController.getCr3bpSystemSpec(centralBodyEl.value);
        const primary = systemSpec?.primary;
        if (
          typeof primary === "string" &&
          frameBodyEl.querySelector(`option[value="${primary}"]`)
        ) {
          frameBodyEl.value = primary;
        }
      }
      return frameController.handleFrameSelectChange().then(() => {
        if (modelSelectEl.value === "cr3bp" && librationVisible) {
          return showLibrationOverlay();
        }
        return null;
      });
    });
  };

  try {
    const models = await fetchModels();
    const nbodyModel = { id: "nbody", name: "N-Body (Solar System)", params: [] };
    const allModels = [...models, nbodyModel];
    setModels(allModels);
    simulationController.setModels(allModels);
    simulationController.populateModelSelect();
    simulationController.onModelChange();
    syncCr3bpFrameVisibility();
  } catch (error) {
    console.error("Failed to load models:", error);
  }

  try {
    const bodies = await fetchBodies();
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

void init();
