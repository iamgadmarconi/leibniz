import {
  clearLibrationPoints,
  setLibrationPoints,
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
  fetchCr3bpLibrationPoints,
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
  let currentFrameType = frameSelectEl.value || "body_inertial";
  let currentReferenceBody = frameBodyEl.value || "earth";
  let frameController = null;
  let workflowController = null;
  let librationVisible = false;
  let icGenerated = false;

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
    updateArtifactStates();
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
    setArtifactState(workflowArtifactIcStateEl, icGenerated ? "Generated" : "Not generated", icGenerated);
    setArtifactState(
      workflowArtifactLibrationStateEl,
      librationVisible ? "Visible" : "Hidden",
      librationVisible,
    );
    if (workflowArtifactIcRefreshBtn) workflowArtifactIcRefreshBtn.disabled = !icGenerated;
    if (workflowArtifactIcClearBtn) workflowArtifactIcClearBtn.disabled = !icGenerated;
    if (workflowArtifactLibrationShowBtn) workflowArtifactLibrationShowBtn.disabled = librationVisible;
    if (workflowArtifactLibrationHideBtn) workflowArtifactLibrationHideBtn.disabled = !librationVisible;
    if (workflowArtifactLibrationRefreshBtn) workflowArtifactLibrationRefreshBtn.disabled = !librationVisible;
    if (workflowArtifactLibrationClearBtn) workflowArtifactLibrationClearBtn.disabled = !librationVisible;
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
    }
    updateArtifactStates();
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
    onRunComplete: async ({ context }) => {
      if (workflowController) {
        workflowController.openDrawer();
      }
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
        await showLibrationOverlay();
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
  workflowController = createWorkflowController({
    elements: {
      dynType: dynTypeEl,
      modelSelect: modelSelectEl,
    },
  });
  workflowController.selectWorkflow("general");
  moveCr3bpSectionToWorkflowDrawer();
  syncWorkflowDrawerSections();
  dynTypeEl.addEventListener("change", syncWorkflowWithModel);
  dynTypeEl.addEventListener("change", syncWorkflowDrawerSections);
  document.addEventListener("leibniz:cr3bp-ic-generated", () => {
    icGenerated = true;
    updateArtifactStates();
  });
  modelSelectEl.addEventListener("change", () => {
    syncCr3bpFrameVisibility();
    syncWorkflowWithModel();
    syncWorkflowDrawerSections();
  });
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
  if (workflowArtifactIcGenerateBtn) {
    workflowArtifactIcGenerateBtn.addEventListener("click", () => {
      void simulationController.generateCr3bpInitialState().catch(() => {});
    });
  }
  if (workflowArtifactIcRefreshBtn) {
    workflowArtifactIcRefreshBtn.addEventListener("click", () => {
      void simulationController.generateCr3bpInitialState().catch(() => {});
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
      void showLibrationOverlay().catch((error) => {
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
      void showLibrationOverlay().catch((error) => {
        setLibrationStatus(error instanceof Error ? error.message : String(error), true);
      });
    });
  }
  if (workflowArtifactLibrationClearBtn) {
    workflowArtifactLibrationClearBtn.addEventListener("click", () => {
      clearLibrationOverlay();
    });
  }
  setupPanelToggle();
  setupSidebarTabs();
  setupGlobalHotkeys();

  try {
    const models = await fetchModels();
    setModels(models);
    simulationController.setModels(models);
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
