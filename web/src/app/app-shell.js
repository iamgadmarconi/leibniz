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
    <div class="app-shell">
      <header>
        <h1>LEIBNIZ</h1>
        <span>Astrodynamics Toolkit</span>
        <button
          type="button"
          id="workflowDrawerOpen"
          class="workflow-drawer-open"
          aria-controls="workflowDrawer"
          aria-expanded="false"
        >
          Workflow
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
        ${mainSceneTemplate}
        ${mainPlotsTemplate}
        <aside id="workflowDrawer" class="workflow-drawer" aria-hidden="true">
          <div class="workflow-drawer-header">
            <span>Workflow</span>
            <button type="button" id="workflowDrawerClose" class="workflow-drawer-close" aria-label="Close workflow">
              &times;
            </button>
          </div>
          <div id="workflowContent" class="workflow-content">
            <section id="workflowCr3bpSection" class="workflow-section" hidden>
              <div class="workflow-section-title">CR3BP</div>
              <button id="workflowShowLibrationBtn" type="button" class="subtle-btn">
                Show Libration Points
              </button>
              <button id="workflowHideLibrationBtn" type="button" class="subtle-btn">
                Hide Libration Points
              </button>
              <div id="workflowLibrationStatus" class="mini-status"></div>
            </section>
            <div id="workflowEmptyState" class="workflow-empty">
              No workflow actions available for the current model.
            </div>
          </div>
        </aside>
      </div>
    </div>
  `;
}
