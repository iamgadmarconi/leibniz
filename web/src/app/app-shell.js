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
      </div>
    </div>
  `;
}
