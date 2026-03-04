import {
  clearLibrationPoints,
  clearCr3bpManifold,
  clearCr3bpOrbitFamily,
  setLibrationPoints,
  setCr3bpManifold,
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
  fetchCr3bpLibrationPoints,
  fetchCr3bpManifold,
  fetchCr3bpOrbitFamily,
  fetchCr3bpCenterManifold,
  fetchCr3bpCenterManifoldMap,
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
  const workflowArtifactFamilyStateEl = document.getElementById("workflowArtifactFamilyState");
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
  const workflowFamilyTargetParameterEl = document.getElementById("workflowFamilyTargetParameter");
  const workflowFamilyStepSizeEl = document.getElementById("workflowFamilyStepSize");
  const workflowFamilyMaxMembersEl = document.getElementById("workflowFamilyMaxMembers");
  const workflowFamilyPropagationStepsEl = document.getElementById("workflowFamilyPropagationSteps");
  const workflowManifoldStableEl = document.getElementById("workflowManifoldStable");
  const workflowManifoldDirectionEl = document.getElementById("workflowManifoldDirection");
  const workflowManifoldStepEl = document.getElementById("workflowManifoldStep");
  const workflowManifoldIntegrationFractionEl = document.getElementById("workflowManifoldIntegrationFraction");
  const workflowManifoldEigenvectorIndexEl = document.getElementById("workflowManifoldEigenvectorIndex");
  const workflowManifoldDisplacementEl = document.getElementById("workflowManifoldDisplacement");
  const workflowManifoldDtEl = document.getElementById("workflowManifoldDt");
  const workflowManifoldMethodEl = document.getElementById("workflowManifoldMethod");
  const workflowManifoldOrderEl = document.getElementById("workflowManifoldOrder");
  const workflowManifoldPropagationStepsEl = document.getElementById("workflowManifoldPropagationSteps");
  const workflowCenterDegreeEl = document.getElementById("workflowCenterDegree");
  const workflowCenterEnergyEl = document.getElementById("workflowCenterEnergy");
  const workflowCenterSectionCoordEl = document.getElementById("workflowCenterSectionCoord");
  const workflowPoincareDegreeEl = document.getElementById("workflowPoincareDegree");
  const workflowPoincareEnergyEl = document.getElementById("workflowPoincareEnergy");
  const workflowPoincareSectionCoordEl = document.getElementById("workflowPoincareSectionCoord");
  const workflowPoincareAxisXEl = document.getElementById("workflowPoincareAxisX");
  const workflowPoincareAxisYEl = document.getElementById("workflowPoincareAxisY");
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
  let manifoldData = null;
  let manifoldVisible = false;
  let centerData = null;
  let poincareData = null;
  let poincareVisible = false;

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

  function showOrbitFamilyOverlay() {
    if (!orbitFamilyData?.trajectories?.length) return;
    setCr3bpOrbitFamily(orbitFamilyData.trajectories);
    orbitFamilyVisible = true;
    updateArtifactStates();
  }

  function clearOrbitFamilyOverlay() {
    clearCr3bpOrbitFamily();
    orbitFamilyVisible = false;
    updateArtifactStates();
  }

  function clearOrbitFamilyData() {
    orbitFamilyData = null;
    clearOrbitFamilyOverlay();
    setMiniStatus(workflowArtifactFamilyStatusEl, "");
  }

  function showManifoldOverlay() {
    if (!manifoldData?.trajectories?.length) return;
    setCr3bpManifold(manifoldData.trajectories);
    manifoldVisible = true;
    updateArtifactStates();
  }

  function clearManifoldOverlay() {
    clearCr3bpManifold();
    manifoldVisible = false;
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
    });
    plotController.activateWorkflowTab();
    poincareVisible = true;
    updateArtifactStates();
  }

  function hidePoincareMapPanel() {
    plotController.renderWorkflowPanel({
      title: "Workflow plot",
      xLabel: "x",
      yLabel: "y",
      points: [],
    });
    poincareVisible = false;
    updateArtifactStates();
  }

  function clearPoincareMapData() {
    poincareData = null;
    hidePoincareMapPanel();
    setMiniStatus(workflowArtifactPoincareStatusEl, "");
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

  function setupWorkflowArtifactTabs() {
    const buttons = Array.from(document.querySelectorAll("[data-artifact-tab]"));
    const panels = Array.from(document.querySelectorAll("[data-artifact-panel]"));
    if (buttons.length === 0 || panels.length === 0) return;
    const setActive = (tabId) => {
      for (const btn of buttons) {
        btn.classList.toggle("active", btn.getAttribute("data-artifact-tab") === tabId);
      }
      for (const panel of panels) {
        panel.classList.toggle("active", panel.getAttribute("data-artifact-panel") === tabId);
      }
    };
    for (const btn of buttons) {
      btn.addEventListener("click", () => setActive(btn.getAttribute("data-artifact-tab")));
    }
    setActive("ic");
  }

  function buildCr3bpSeedRequest() {
    const family = String(cr3bpFamilyEl?.value || "halo");
    const librationPoint = Number(cr3bpLibrationPointEl?.value || "1");
    const req = {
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

  async function generateOrbitFamilyArtifact() {
    const seedReq = buildCr3bpSeedRequest();
    if (seedReq.family === "lissajous") {
      throw new Error("Orbit-family workflow currently supports halo, lyapunov, and vertical.");
    }
    const familyForTarget = seedReq.family === "lyapunov" ? seedReq.amplitude_x : seedReq.amplitude_z;
    const targetInput = Number(workflowFamilyTargetParameterEl?.value);
    const target = Number.isFinite(targetInput)
      ? targetInput
      : (Number.isFinite(familyForTarget) ? Number(familyForTarget) + 0.2 : undefined);
    const stepSize = parsePositiveNumber(workflowFamilyStepSizeEl?.value, 0.01);
    const maxMembers = parseInteger(workflowFamilyMaxMembersEl?.value, 25);
    const propagationSteps = parseInteger(workflowFamilyPropagationStepsEl?.value, 800);
    setMiniStatus(workflowArtifactFamilyStatusEl, "Generating orbit family...");
    const data = await fetchCr3bpOrbitFamily({
      ...seedReq,
      target_parameter: target,
      step_size: stepSize,
      max_members: maxMembers,
      propagation_steps: propagationSteps,
    });
    orbitFamilyData = data;
    if (Array.isArray(data?.trajectories) && data.trajectories.length > 0) {
      showOrbitFamilyOverlay();
      setMiniStatus(
        workflowArtifactFamilyStatusEl,
        `Generated ${data.trajectories.length} members (${Math.round((data.success_rate || 0) * 100)}% success).`,
      );
    } else {
      clearOrbitFamilyOverlay();
      setMiniStatus(workflowArtifactFamilyStatusEl, "No family members returned.", true);
    }
  }

  async function computeManifoldArtifact() {
    const seedReq = buildCr3bpSeedRequest();
    if (seedReq.family === "lissajous") {
      throw new Error("Manifold workflow currently supports halo, lyapunov, and vertical seeds.");
    }
    setMiniStatus(workflowArtifactManifoldStatusEl, "Computing manifold...");
    const stable = String(workflowManifoldStableEl?.value || "true") !== "false";
    const direction = String(workflowManifoldDirectionEl?.value || "positive");
    const step = parsePositiveNumber(workflowManifoldStepEl?.value, 0.02);
    const integrationFraction = parsePositiveNumber(workflowManifoldIntegrationFractionEl?.value, 0.75);
    const eigenvectorIndex = parseInteger(workflowManifoldEigenvectorIndexEl?.value, 1);
    const displacement = parsePositiveNumber(workflowManifoldDisplacementEl?.value, 1e-6);
    const dt = parsePositiveNumber(workflowManifoldDtEl?.value, 1e-3);
    const method = String(workflowManifoldMethodEl?.value || "adaptive");
    const order = parseInteger(workflowManifoldOrderEl?.value, 8);
    const propagationSteps = parseInteger(workflowManifoldPropagationStepsEl?.value, 1000);
    const data = await fetchCr3bpManifold({
      ...seedReq,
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
    });
    manifoldData = data;
    if (Array.isArray(data?.trajectories) && data.trajectories.length > 0) {
      showManifoldOverlay();
      setMiniStatus(
        workflowArtifactManifoldStatusEl,
        `Computed ${data.trajectories.length} branches (${Math.round((data.success_rate || 0) * 100)}% success).`,
      );
    } else {
      clearManifoldOverlay();
      setMiniStatus(workflowArtifactManifoldStatusEl, "No manifold trajectories returned.", true);
    }
  }

  async function computeCenterManifoldArtifact() {
    const degree = parseInteger(workflowCenterDegreeEl?.value, 6);
    const energy = Number(workflowCenterEnergyEl?.value);
    const sectionCoord = String(workflowCenterSectionCoordEl?.value || "q3");
    setMiniStatus(workflowArtifactCenterStatusEl, "Computing center manifold...");
    const data = await fetchCr3bpCenterManifold({
      system: centralBodyEl.value,
      libration_point: Number(cr3bpLibrationPointEl?.value || "1"),
      degree,
      energy: Number.isFinite(energy) ? energy : 0.7,
      section_coord: sectionCoord,
    });
    centerData = data;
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
    updateArtifactStates();
  }

  async function computePoincareMapArtifact() {
    const degree = parseInteger(workflowPoincareDegreeEl?.value, 6);
    const energy = Number(workflowPoincareEnergyEl?.value);
    const sectionCoord = String(workflowPoincareSectionCoordEl?.value || "q3");
    const axisX = String(workflowPoincareAxisXEl?.value || "p2");
    const axisY = String(workflowPoincareAxisYEl?.value || "q3");
    setMiniStatus(workflowArtifactPoincareStatusEl, "Computing Poincare map...");
    const data = await fetchCr3bpCenterManifoldMap({
      system: centralBodyEl.value,
      libration_point: Number(cr3bpLibrationPointEl?.value || "1"),
      degree,
      energy: Number.isFinite(energy) ? energy : 0.7,
      section_coord: sectionCoord,
      axis_x: axisX,
      axis_y: axisY,
    });
    poincareData = data;
    if (Array.isArray(data.points) && data.points.length > 0) {
      showPoincareMapPanel();
      setMiniStatus(
        workflowArtifactPoincareStatusEl,
        `Computed ${data.points.length} section points (${axisX}, ${axisY}).`,
      );
    } else {
      hidePoincareMapPanel();
      setMiniStatus(workflowArtifactPoincareStatusEl, "No Poincare points returned.", true);
    }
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
    const hasFamily = Array.isArray(orbitFamilyData?.trajectories) && orbitFamilyData.trajectories.length > 0;
    setArtifactState(
      workflowArtifactFamilyStateEl,
      hasFamily ? (orbitFamilyVisible ? "Visible" : "Generated") : "Not generated",
      hasFamily,
    );
    if (workflowArtifactFamilyShowBtn) workflowArtifactFamilyShowBtn.disabled = !hasFamily || orbitFamilyVisible;
    if (workflowArtifactFamilyHideBtn) workflowArtifactFamilyHideBtn.disabled = !orbitFamilyVisible;
    if (workflowArtifactFamilyRefreshBtn) workflowArtifactFamilyRefreshBtn.disabled = !hasFamily;
    if (workflowArtifactFamilyClearBtn) workflowArtifactFamilyClearBtn.disabled = !hasFamily;
    const hasManifold = Array.isArray(manifoldData?.trajectories) && manifoldData.trajectories.length > 0;
    setArtifactState(
      workflowArtifactManifoldStateEl,
      hasManifold ? (manifoldVisible ? "Visible" : "Computed") : "Not computed",
      hasManifold,
    );
    if (workflowArtifactManifoldShowBtn) workflowArtifactManifoldShowBtn.disabled = !hasManifold || manifoldVisible;
    if (workflowArtifactManifoldHideBtn) workflowArtifactManifoldHideBtn.disabled = !manifoldVisible;
    if (workflowArtifactManifoldRefreshBtn) workflowArtifactManifoldRefreshBtn.disabled = !hasManifold;
    if (workflowArtifactManifoldClearBtn) workflowArtifactManifoldClearBtn.disabled = !hasManifold;
    const hasCenter = Array.isArray(centerData?.seed_state) && centerData.seed_state.length === 6;
    setArtifactState(workflowArtifactCenterStateEl, hasCenter ? "Computed" : "Not computed", hasCenter);
    if (workflowArtifactCenterRefreshBtn) workflowArtifactCenterRefreshBtn.disabled = !hasCenter;
    if (workflowArtifactCenterClearBtn) workflowArtifactCenterClearBtn.disabled = !hasCenter;
    const hasPoincare = Array.isArray(poincareData?.points) && poincareData.points.length > 0;
    setArtifactState(
      workflowArtifactPoincareStateEl,
      hasPoincare ? (poincareVisible ? "Visible" : "Computed") : "Not computed",
      hasPoincare,
    );
    if (workflowArtifactPoincareShowBtn) workflowArtifactPoincareShowBtn.disabled = !hasPoincare || poincareVisible;
    if (workflowArtifactPoincareHideBtn) workflowArtifactPoincareHideBtn.disabled = !poincareVisible;
    if (workflowArtifactPoincareRefreshBtn) workflowArtifactPoincareRefreshBtn.disabled = !hasPoincare;
    if (workflowArtifactPoincareClearBtn) workflowArtifactPoincareClearBtn.disabled = !hasPoincare;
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
      clearOrbitFamilyOverlay();
      clearManifoldOverlay();
      hidePoincareMapPanel();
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
        clearOrbitFamilyOverlay();
        clearManifoldOverlay();
        hidePoincareMapPanel();
      } else if (librationVisible) {
        void showLibrationOverlay().catch(() => {});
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
  if (workflowArtifactFamilyGenerateBtn) {
    workflowArtifactFamilyGenerateBtn.addEventListener("click", () => {
      void generateOrbitFamilyArtifact().catch((error) => {
        setMiniStatus(workflowArtifactFamilyStatusEl, error instanceof Error ? error.message : String(error), true);
      });
    });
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
        setMiniStatus(workflowArtifactCenterStatusEl, error instanceof Error ? error.message : String(error), true);
      });
    });
  }
  if (workflowArtifactCenterRefreshBtn) {
    workflowArtifactCenterRefreshBtn.addEventListener("click", () => {
      void computeCenterManifoldArtifact().catch((error) => {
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
        setMiniStatus(workflowArtifactPoincareStatusEl, error instanceof Error ? error.message : String(error), true);
      });
    });
  }
  if (workflowArtifactPoincareClearBtn) {
    workflowArtifactPoincareClearBtn.addEventListener("click", () => clearPoincareMapData());
  }
  setupPanelToggle();
  setupSidebarTabs();
  setupWorkflowArtifactTabs();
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
