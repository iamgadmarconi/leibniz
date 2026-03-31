import { renderCr3bpTools } from "./templates/cr3bp-tools.js";
import { renderInterplanetaryTools } from "./templates/interplanetary-tools.js";
import { renderArtifactDrawer } from "./templates/artifact-drawer.js";
import { renderInstrumentsDrawer } from "../ui/instruments/drawer.js";
import { loadFragments } from "../features/simulation-form/fragments/loader.js";

const SCENE_TEMPLATE_PATHS = [
  "../templates/main-scene.html",
  "../templates/main-plots.html",
];

const VITE_CLIENT_TAG_RE = /<script[^>]*src="\/@vite\/client"[^>]*><\/script>\s*/gi;
let cachedTemplatesPromise = null;

function sanitizeTemplate(templateHtml) {
  if (!templateHtml) return "";
  return templateHtml.replace(VITE_CLIENT_TAG_RE, "").trim();
}

async function loadSceneTemplates() {
  if (!cachedTemplatesPromise) {
    cachedTemplatesPromise = Promise.all(
      SCENE_TEMPLATE_PATHS.map(async (relativePath) => {
        const url = new URL(relativePath, import.meta.url);
        const response = await fetch(url);
        if (!response.ok) {
          throw new Error(`Failed to load template ${relativePath}`);
        }
        return sanitizeTemplate(await response.text());
      }),
    );
  }
  return cachedTemplatesPromise;
}

// -- Sidebar fragment composition -----------------------------------------
// Each tab is composed from atomic HTML fragments aligned to the domain model.

const SCENARIO_FRAGMENTS = [
  "dynamics-source",
  "nbody-selector",
  "central-body",
  "epoch",
  "perturbation-gravity",
  "perturbation-drag",
  "perturbation-srp",
];

// Spacecraft tab is rendered dynamically by SpacecraftController (card list).
// No static fragments needed.

const PROPAGATOR_FRAGMENTS = [
  "time-span",
  "integrator",
  "diagnostics",
  "ephemeris-extras",
];

async function loadSidebarTabs() {
  const allNames = [...SCENARIO_FRAGMENTS, ...PROPAGATOR_FRAGMENTS];
  const allHtml = await loadFragments(...allNames);

  const htmlMap = {};
  allNames.forEach((name, i) => { htmlMap[name] = allHtml[i]; });

  const compose = (names) => names.map((n) => htmlMap[n]).join("\n");

  // Perturbation panels are built dynamically by the perturbations controller.
  const perturbationContainer = `
    <fieldset id="perturbationsSection" data-role="perturbationsSection" class="scenario-sidebar-fieldset">
      <legend>Perturbations</legend>
      <div id="perturbationsFieldset" data-role="perturbationsFieldset"></div>
    </fieldset>
  `;
  const scenarioCore = [htmlMap["dynamics-source"], htmlMap["nbody-selector"], htmlMap["central-body"], htmlMap["epoch"]].join("\n");

  // Spacecraft tab is a dynamic card list rendered by SpacecraftController.
  const spacecraftHtml = `
    <div id="spacecraftCardList" data-role="spacecraftCardList" class="sc-card-list"></div>
    <div class="sc-add-bar">
      <button type="button" id="scAddBtn" data-role="scAddBtn" class="subtle-btn sc-add-btn">+ Add Spacecraft</button>
      <button type="button" data-role="scConstellationBtn" class="subtle-btn sc-add-btn">+ Constellation</button>
    </div>
    <div data-role="constellationForm" class="constellation-form" style="display:none">
      <div class="constellation-tabs" style="display:flex; gap:4px; margin-bottom:8px;">
        <button type="button" data-role="constellationTabWalker" class="subtle-btn constellation-tab active" style="flex:1">Walker</button>
        <button type="button" data-role="constellationTabCGT" class="subtle-btn constellation-tab" style="flex:1">CGT</button>
      </div>
      <div data-role="walkerFields">
        <label style="font-size:11px; text-transform:uppercase; letter-spacing:0.5px; color:var(--muted);">Walker Constellation (i: T/P/F)</label>
        <div class="row">
          <div><label>i (&deg;)</label><input data-role="walkerInc" type="number" value="55" step="any" /></div>
          <div><label>T (satellites)</label><input data-role="walkerT" type="number" value="24" step="1" min="1" /></div>
        </div>
        <div class="row">
          <div><label>P (planes)</label><input data-role="walkerP" type="number" value="6" step="1" min="1" /></div>
          <div><label>F (phasing)</label><input data-role="walkerF" type="number" value="1" step="1" min="0" /></div>
        </div>
        <div class="row">
          <div><label>a (km)</label><input data-role="walkerA" type="number" value="6778" step="any" min="0" /></div>
          <div><label>e</label><input data-role="walkerE" type="number" value="0" step="0.0001" min="0" /></div>
        </div>
        <button type="button" data-role="walkerGenerate" class="subtle-btn" style="margin-top:8px">Generate</button>
      </div>
      <div data-role="cgtFields" style="display:none">
        <label style="font-size:11px; text-transform:uppercase; letter-spacing:0.5px; color:var(--muted);">CGT / Repeat Ground Track</label>
        <div class="row">
          <div><label>R (revolutions)</label><input data-role="cgtRevolutions" type="number" value="15" step="1" min="1" /></div>
          <div><label>D (days)</label><input data-role="cgtDays" type="number" value="1" step="1" min="1" /></div>
        </div>
        <div class="row">
          <div><label>N (satellites)</label><input data-role="cgtNSat" type="number" value="3" step="1" min="1" /></div>
          <div><label>i (&deg;)</label><input data-role="cgtInc" type="number" value="98" step="any" /></div>
        </div>
        <div class="row">
          <div><label>e</label><input data-role="cgtE" type="number" value="0" step="0.0001" min="0" /></div>
        </div>
        <button type="button" data-role="cgtGenerate" class="subtle-btn" style="margin-top:8px">Generate</button>
      </div>
    </div>
  `;

  return {
    scenario: scenarioCore + "\n" + perturbationContainer,
    spacecraft: spacecraftHtml,
    propagator: compose(PROPAGATOR_FRAGMENTS),
  };
}

export async function renderAppShell(root = document) {
  const mount = root.getElementById("app");
  if (!mount) {
    throw new Error("Missing #app mount point");
  }

  const [
    [mainSceneTemplate, mainPlotsTemplate],
    sidebar,
  ] = await Promise.all([loadSceneTemplates(), loadSidebarTabs()]);

  mount.innerHTML = `
    <div
      id="appLoadingOverlay"
      class="app-loading-overlay"
      role="status"
      aria-live="polite"
      aria-busy="true"
    >
      <div class="app-loading-card">
        <div class="app-loading-animation" aria-hidden="true">
          <svg class="app-loading-graphic" viewBox="0 0 160 160">
            <circle class="app-loading-orbit-line" cx="80" cy="80" r="50" />
            <circle class="app-loading-body" cx="80" cy="80" r="50" />
            <g class="app-loading-comet-frame" transform="matrix(0.866, -0.5, 0.25, 0.433, 80, 80)">
              <path
                class="app-loading-comet"
                d="M 0,70 A 65,70 0 0,0 65,0 5,5 0 0,1 75,0 75,70 0 0,1 0,70Z"
              />
            </g>
            <path
              class="app-loading-near-hemi"
              d="M 50,0 A 50,50 0 0,0 -50,0Z"
              transform="matrix(0.866, -0.5, 0.5, 0.866, 80, 80)"
            />
            <path
              class="app-loading-trail"
              d="M 50,0 A 50,50 0 0,0 -50,0Z"
              transform="matrix(0.866, -0.5, 0.5, 0.866, 80, 80)"
            />
            <path
              class="app-loading-front-arc"
              d="M 50,0 A 50,50 0 0,0 -50,0"
              transform="matrix(0.866, -0.5, 0.5, 0.866, 80, 80)"
            />
          </svg>
        </div>
        <div class="app-loading-kicker">LEIBNIZ</div>
        <h2 id="appLoadingStatus" class="app-loading-title">Initializing runtime</h2>
        <p id="appLoadingDetail" class="app-loading-detail">
          Loading scene assets and warming startup caches.
        </p>
      </div>
    </div>
    <div class="app-shell">
      <header>
        <h1>LEIBNIZ</h1>
        <span>Astrodynamics Toolkit</span>
        <button
          type="button"
          id="artifactDrawerOpen"
          class="workflow-drawer-open"
          aria-controls="artifactDrawer"
          aria-expanded="false"
        >
          Artifacts
        </button>
      </header>

      <div class="sidebar">
        <div class="sidebar-tabs">
          <button type="button" class="active" data-tab="sidebarScenario">Scenario</button>
          <button type="button" data-tab="sidebarSpacecraft">Spacecraft</button>
          <button type="button" data-tab="sidebarPropagator">Propagator</button>
        </div>
        <div class="sidebar-content">
          <div id="sidebarScenario" class="tab-panel active">
            ${sidebar.scenario}
          </div>
          <div id="sidebarSpacecraft" class="tab-panel">
            ${sidebar.spacecraft}
          </div>
          <div id="sidebarPropagator" class="tab-panel">
            ${sidebar.propagator}
          </div>
        </div>
        <div class="sidebar-run">
          <button class="run" id="runBtn" data-role="runBtn">Run Simulation</button>
        </div>
      </div>

      <div class="main">
        <div class="main-workspace" id="mainWorkspace" data-workspace-mode="scene">
          <div class="main-workspace-tabs">
            <button type="button" class="active" data-workspace-tab="scene" aria-selected="true">Scene</button>
            <button type="button" data-workspace-tab="workflow" aria-selected="false">Workflow</button>
            <button type="button" data-workspace-tab="scripting" aria-selected="false">Scripting</button>
            <button type="button" data-workspace-tab="split" aria-selected="false">Split</button>
          </div>
          <div class="main-workspace-content">
            <div class="workspace-scene-wrap" id="workspaceSceneWrap">
              ${mainSceneTemplate}
            </div>
            <div class="workspace-scripting-wrap" id="workspaceScriptingWrap">
              <fieldset id="maneuversFieldset" data-role="maneuversFieldset" class="scripting-panel-fieldset">
                <legend>Maneuvers</legend>
                <div class="maneuver-sc-selector">
                  <label>Spacecraft</label>
                  <select id="maneuverSpacecraftSelect" data-role="maneuverSpacecraftSelect"></select>
                </div>
                <div id="maneuverNodesList" class="maneuver-nodes-list" data-role="maneuverNodesList"></div>
                <div class="maneuver-toolbar">
                  <button type="button" id="maneuverAddBtn" data-role="maneuverAddBtn" class="subtle-btn">Add maneuver</button>
                  <button type="button" id="maneuverClearBtn" data-role="maneuverClearBtn" class="subtle-btn">Clear all</button>
                </div>
                <div id="maneuversStatus" data-role="maneuversStatus" class="mini-status"></div>
              </fieldset>
              <fieldset id="objectiveFieldset" class="scripting-panel-fieldset">
                <legend>Mission Script</legend>
                <div id="objectivePanel" class="objective-panel"></div>
              </fieldset>
            </div>
            <div class="workspace-workflow-wrap" id="workspaceWorkflowWrap">
              <div id="workflowContent" class="workflow-content workflow-panel-layout">
${renderCr3bpTools()}
${renderInterplanetaryTools()}
            <div id="workflowEmptyState" class="workflow-empty">
              No workflow actions available for the current model.
            </div>
          </div>
          <div id="workflowLogDock" class="workflow-log-dock">
            <div class="workflow-log-header">
              <span>Workflow Log</span>
              <button id="workflowLogClearBtn" type="button">Clear</button>
            </div>
            <div id="workflowLogStream" class="workflow-log-stream"></div>
          </div>
            </div>
          </div>
        </div>
        ${mainPlotsTemplate}
${renderArtifactDrawer()}
${renderInstrumentsDrawer()}
      </div>
    </div>
  `;
}
