import { renderCr3bpTools } from "./templates/cr3bp-tools.js";
import { renderInterplanetaryTools } from "./templates/interplanetary-tools.js";
import { renderArtifactDrawer } from "./templates/artifact-drawer.js";

const TEMPLATE_PATHS = [
  "../templates/sidebar-setup.html",
  "../templates/sidebar-perturbations.html",
  "../templates/sidebar-advanced.html",
  "../templates/main-scene.html",
  "../templates/main-plots.html",
];

const VITE_CLIENT_TAG_RE = /<script[^>]*src="\/@vite\/client"[^>]*><\/script>\s*/gi;
let cachedTemplatesPromise = null;

function sanitizeTemplate(templateHtml) {
  if (!templateHtml) return "";
  return templateHtml.replace(VITE_CLIENT_TAG_RE, "").trim();
}

async function loadTemplates() {
  if (!cachedTemplatesPromise) {
    cachedTemplatesPromise = Promise.all(
      TEMPLATE_PATHS.map(async (relativePath) => {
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

export async function renderAppShell(root = document) {
  const mount = root.getElementById("app");
  if (!mount) {
    throw new Error("Missing #app mount point");
  }

  const [
    sidebarSetupTemplate,
    sidebarPerturbationsTemplate,
    sidebarAdvancedTemplate,
    mainSceneTemplate,
    mainPlotsTemplate,
  ] = await loadTemplates();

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
          <button type="button" class="active" data-tab="sidebarSetup">Setup</button>
          <button type="button" data-tab="sidebarPerturbations">Perturbations</button>
          <button type="button" data-tab="sidebarAdvanced">Advanced</button>
        </div>
        <div class="sidebar-content">
          <div id="sidebarSetup" class="tab-panel active">
            ${sidebarSetupTemplate}
          </div>
          <div id="sidebarPerturbations" class="tab-panel">
            ${sidebarPerturbationsTemplate}
          </div>
          <div id="sidebarAdvanced" class="tab-panel">
            ${sidebarAdvancedTemplate}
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
      </div>
    </div>
  `;
}
