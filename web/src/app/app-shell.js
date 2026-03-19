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
            <section id="workflowCr3bpSection" class="workflow-section workflow-section-flat" hidden>
              <nav id="workflowCr3bpNav" class="workflow-tool-nav workflow-tool-nav-horizontal" aria-label="CR3BP tools">
                <button type="button" class="workflow-tool-nav-item active" data-workflow-cr3bp-tool="ic">Initial Condition</button>
                <button type="button" class="workflow-tool-nav-item" data-workflow-cr3bp-tool="orbit">Orbit</button>
                <button type="button" class="workflow-tool-nav-item" data-workflow-cr3bp-tool="center">Center Manifold</button>
                <button type="button" class="workflow-tool-nav-item" data-workflow-cr3bp-tool="heteroclinic">Heteroclinic</button>
                <button type="button" class="workflow-tool-nav-item" data-workflow-cr3bp-tool="libration">Libration Points</button>
              </nav>
              <div id="workflowArtifactList" class="workflow-artifact-list">
                <div class="workflow-tool-block" data-workflow-cr3bp-panel="ic">
                  <div class="workflow-tool-heading">
                    <span class="workflow-artifact-name">Initial Condition</span>
                    <span id="workflowArtifactIcState" class="workflow-artifact-state">Not generated</span>
                  </div>
                  <div class="workflow-artifact-actions">
                    <button id="workflowArtifactIcGenerateBtn" type="button" class="subtle-btn">Generate</button>
                    <button id="workflowArtifactIcRefreshBtn" type="button" class="subtle-btn">Refresh</button>
                    <button id="workflowArtifactIcClearBtn" type="button" class="subtle-btn">Clear</button>
                  </div>
                  <div id="workflowArtifactIcInputsHost" class="workflow-artifact-inputs-host"></div>
                </div>
                <div class="workflow-tool-block" data-workflow-cr3bp-panel="orbit" hidden>
                  <div class="workflow-tool-heading">
                    <span class="workflow-artifact-name">Orbit Workflows</span>
                  </div>
                  <div class="workflow-param-grid">
                    <div id="workflowOrbitFamilyField">
                      <label>Orbit family</label>
                      <select id="workflowOrbitFamily">
                        <option value="halo" selected>Halo</option>
                        <option value="lyapunov">Lyapunov</option>
                        <option value="vertical">Vertical</option>
                        <option value="lissajous">Lissajous</option>
                      </select>
                    </div>
                    <div id="workflowOrbitLibrationPointField">
                      <label>Libration point</label>
                      <select id="workflowOrbitLibrationPoint">
                        <option value="1" selected>L1</option>
                        <option value="2">L2</option>
                      </select>
                    </div>
                    <div id="workflowOrbitZenithField">
                      <label>Zenith</label>
                      <select id="workflowOrbitZenith">
                        <option value="northern" selected>Northern</option>
                        <option value="southern">Southern</option>
                      </select>
                    </div>
                    <div id="workflowFamilyTargetParameterField">
                      <label>Target continuation</label>
                      <select id="workflowFamilyTargetParameter">
                        <option value="amplitude" selected>Amplitude</option>
                        <option value="jacobi">Jacobi</option>
                        <option value="advanced">Advanced</option>
                      </select>
                    </div>
                    <div id="workflowOrbitAmplitudeXField">
                      <label>Amplitude X</label>
                      <input id="workflowOrbitAmplitudeX" type="number" step="any" value="0.01" />
                    </div>
                    <div id="workflowOrbitAmplitudeYField">
                      <label>Amplitude Y</label>
                      <input id="workflowOrbitAmplitudeY" type="number" step="any" value="0.01" />
                    </div>
                    <div id="workflowOrbitAmplitudeZField">
                      <label>Amplitude Z</label>
                      <input id="workflowOrbitAmplitudeZ" type="number" step="any" value="0.01" />
                    </div>
                    <div id="workflowOrbitTargetJacobiField">
                      <label>Target Jacobi</label>
                      <input id="workflowOrbitTargetJacobi" type="number" step="any" placeholder="Target Jacobi" />
                    </div>
                    <div id="workflowOrbitPhiField">
                      <label>phi (rad)</label>
                      <input id="workflowOrbitPhi" type="number" step="any" value="0" />
                    </div>
                    <div id="workflowOrbitPsiField">
                      <label>psi (rad)</label>
                      <input id="workflowOrbitPsi" type="number" step="any" value="0" />
                    </div>
                  </div>
                  <div class="workflow-artifact-tabs" data-workflow-menu-group="orbit">
                    <button type="button" class="active" data-workflow-menu-tab="orbit">Orbit</button>
                    <button type="button" data-workflow-menu-tab="family">Orbit Family</button>
                    <button type="button" data-workflow-menu-tab="manifold">Manifold</button>
                  </div>
                  <div class="workflow-submenu-panel active" data-workflow-menu-panel="orbit">
                    <div class="workflow-artifact-meta">
                      <div class="workflow-artifact-name">Orbit</div>
                      <div id="workflowArtifactOrbitState" class="workflow-artifact-state">Not computed</div>
                    </div>
                    <div class="workflow-artifact-actions">
                      <button id="workflowArtifactOrbitComputeBtn" type="button" class="subtle-btn">Compute</button>
                      <button id="workflowArtifactOrbitShowBtn" type="button" class="subtle-btn">Show</button>
                      <button id="workflowArtifactOrbitHideBtn" type="button" class="subtle-btn">Hide</button>
                      <button id="workflowArtifactOrbitRefreshBtn" type="button" class="subtle-btn">Refresh</button>
                      <button id="workflowArtifactOrbitClearBtn" type="button" class="subtle-btn">Clear</button>
                    </div>
                    <div id="workflowArtifactOrbitStatus" class="mini-status"></div>
                  </div>
                  <div class="workflow-submenu-panel" data-workflow-menu-panel="family">
                    <div class="workflow-artifact-meta">
                      <div class="workflow-artifact-name">Orbit Family</div>
                      <div id="workflowArtifactFamilyState" class="workflow-artifact-state">Not generated</div>
                    </div>
                    <div class="workflow-artifact-actions">
                      <button id="workflowArtifactFamilyGenerateBtn" type="button" class="subtle-btn">Generate</button>
                      <button id="workflowArtifactFamilyShowBtn" type="button" class="subtle-btn">Show</button>
                      <button id="workflowArtifactFamilyHideBtn" type="button" class="subtle-btn">Hide</button>
                      <button id="workflowArtifactFamilyRefreshBtn" type="button" class="subtle-btn">Refresh</button>
                      <button id="workflowArtifactFamilyClearBtn" type="button" class="subtle-btn">Clear</button>
                    </div>
                    <div class="workflow-param-grid">
                      <div><label>Step size</label><input id="workflowFamilyStepSize" type="number" step="any" value="0.01" /></div>
                      <div><label>Max members</label><input id="workflowFamilyMaxMembers" type="number" step="1" min="2" value="25" /></div>
                      <div><label>Propagation steps</label><input id="workflowFamilyPropagationSteps" type="number" step="1" min="100" value="800" /></div>
                    </div>
                    <div id="workflowArtifactFamilyStatus" class="mini-status"></div>
                  </div>
                  <div class="workflow-submenu-panel" data-workflow-menu-panel="manifold">
                    <div class="workflow-artifact-meta">
                      <div class="workflow-artifact-name">Manifold</div>
                      <div id="workflowArtifactManifoldState" class="workflow-artifact-state">Not computed</div>
                    </div>
                    <div class="workflow-artifact-actions">
                      <button id="workflowArtifactManifoldComputeBtn" type="button" class="subtle-btn">Compute</button>
                      <button id="workflowArtifactManifoldShowBtn" type="button" class="subtle-btn">Show</button>
                      <button id="workflowArtifactManifoldHideBtn" type="button" class="subtle-btn">Hide</button>
                      <button id="workflowArtifactManifoldRefreshBtn" type="button" class="subtle-btn">Refresh</button>
                      <button id="workflowArtifactManifoldClearBtn" type="button" class="subtle-btn">Clear</button>
                    </div>
                    <div class="workflow-param-grid">
                      <div><label>Stable</label><select id="workflowManifoldStable"><option value="true" selected>Stable</option><option value="false">Unstable</option></select></div>
                      <div><label>Direction</label><select id="workflowManifoldDirection"><option value="positive" selected>Positive</option><option value="negative">Negative</option></select></div>
                      <div><label>Number of trajectories</label><input id="workflowManifoldNumTrajectories" type="number" step="1" min="2" value="50" title="Step = 1 / this value (e.g. 50 → step 0.02)" /></div>
                      <div><label>Integration fraction</label><input id="workflowManifoldIntegrationFraction" type="number" step="any" min="0.01" max="10" value="0.75" title="Fraction of orbit period per branch (0.75 = 3/4 period)" /></div>
                      <div><label>Propagation steps</label><input id="workflowManifoldPropagationSteps" type="number" step="1" min="100" value="2000" /></div>
                      <div><label>Eigenvector index</label><input id="workflowManifoldEigenvectorIndex" type="number" step="1" min="1" value="1" /></div>
                      <div><label>Displacement</label><input id="workflowManifoldDisplacement" type="number" step="any" value="0.000001" /></div>
                    </div>
                    <div id="workflowArtifactManifoldStatus" class="mini-status"></div>
                  </div>
                </div>
                <div class="workflow-tool-block" data-workflow-cr3bp-panel="center" hidden>
                  <div class="workflow-tool-heading">
                    <span class="workflow-artifact-name">Center Manifold Workflows</span>
                  </div>
                  <div class="workflow-param-grid">
                    <div><label>Libration point</label><select id="workflowCenterLibrationPoint"><option value="1" selected>L1</option><option value="2">L2</option></select></div>
                    <div><label>Degree</label><input id="workflowCenterDegree" type="number" step="1" min="2" value="6" /></div>
                    <div><label>Energy</label><input id="workflowCenterEnergy" type="number" step="any" value="0.7" /></div>
                    <div><label>Section coordinate</label><select id="workflowCenterSectionCoord"><option value="q3" selected>q3</option><option value="p3">p3</option><option value="q2">q2</option><option value="p2">p2</option></select></div>
                  </div>
                  <div class="workflow-artifact-tabs" data-workflow-menu-group="center">
                    <button type="button" class="active" data-workflow-menu-tab="center">Center Manifold</button>
                    <button type="button" data-workflow-menu-tab="poincare">Poincare Map</button>
                  </div>
                  <div class="workflow-submenu-panel active" data-workflow-menu-panel="center">
                    <div class="workflow-artifact-meta">
                      <div class="workflow-artifact-name">Center Manifold</div>
                      <div id="workflowArtifactCenterState" class="workflow-artifact-state">Not computed</div>
                    </div>
                    <div class="workflow-artifact-actions">
                      <button id="workflowArtifactCenterComputeBtn" type="button" class="subtle-btn">Compute</button>
                      <button id="workflowArtifactCenterRefreshBtn" type="button" class="subtle-btn">Refresh</button>
                      <button id="workflowArtifactCenterClearBtn" type="button" class="subtle-btn">Clear</button>
                    </div>
                    <div id="workflowArtifactCenterStatus" class="mini-status"></div>
                  </div>
                  <div class="workflow-submenu-panel" data-workflow-menu-panel="poincare">
                    <div class="workflow-artifact-meta">
                      <div class="workflow-artifact-name">Poincare Map</div>
                      <div id="workflowArtifactPoincareState" class="workflow-artifact-state">Not computed</div>
                    </div>
                    <div class="workflow-artifact-actions">
                      <button id="workflowArtifactPoincareComputeBtn" type="button" class="subtle-btn">Compute</button>
                      <button id="workflowArtifactPoincareShowBtn" type="button" class="subtle-btn">Show</button>
                      <button id="workflowArtifactPoincareHideBtn" type="button" class="subtle-btn">Hide</button>
                      <button id="workflowArtifactPoincareRefreshBtn" type="button" class="subtle-btn">Refresh</button>
                      <button id="workflowArtifactPoincareClearBtn" type="button" class="subtle-btn">Clear</button>
                    </div>
                    <div class="workflow-param-grid">
                      <div><label>Seeding</label><select id="workflowPoincareSeeding"><option value="axis_aligned" selected>Axis aligned</option><option value="single_axis">Single axis</option><option value="level_sets">Level sets</option><option value="radial">Radial</option><option value="random">Random</option></select></div>
                      <div><label>Seeds</label><input id="workflowPoincareNSeeds" type="number" min="1" max="10000" step="1" value="20" /></div>
                      <div><label>Iterations</label><input id="workflowPoincareIterations" type="number" min="1" max="10000" step="1" value="10" /></div>
                      <div><label>X axis</label><select id="workflowPoincareAxisX"></select></div>
                      <div><label>Y axis</label><select id="workflowPoincareAxisY"></select></div>
                    </div>
                    <div id="workflowArtifactPoincareStatus" class="mini-status"></div>
                  </div>
                </div>
                <div class="workflow-tool-block" data-workflow-cr3bp-panel="heteroclinic" hidden>
                  <div class="workflow-tool-heading">
                    <span class="workflow-artifact-name">Heteroclinic Connections</span>
                    <span id="workflowArtifactHeteroclinicState" class="workflow-artifact-state">Not computed</span>
                  </div>
                  <div class="workflow-artifact-actions">
                    <button id="workflowArtifactHeteroclinicComputeBtn" type="button" class="subtle-btn">Compute</button>
                    <button id="workflowArtifactHeteroclinicShowBtn" type="button" class="subtle-btn">Show map</button>
                    <button id="workflowArtifactHeteroclinicHideBtn" type="button" class="subtle-btn">Hide map</button>
                    <button id="workflowArtifactHeteroclinicRefreshBtn" type="button" class="subtle-btn">Refresh</button>
                    <button id="workflowArtifactHeteroclinicClearBtn" type="button" class="subtle-btn">Clear</button>
                  </div>
                  <div class="workflow-subsection">
                    <div class="workflow-artifact-name">Select manifold artifacts</div>
                    <div class="workflow-param-grid">
                      <div>
                        <label>Source manifold artifact</label>
                        <select id="workflowHeteroclinicSourceArtifact"></select>
                      </div>
                      <div>
                        <label>Target manifold artifact</label>
                        <select id="workflowHeteroclinicTargetArtifact"></select>
                      </div>
                    </div>
                    <div class="workflow-shared-note">Uses existing Manifold artifacts from the library.</div>
                  </div>
                  <div class="workflow-subsection">
                    <div class="workflow-artifact-name">Shared section + search</div>
                    <div class="workflow-param-grid">
                      <div><label>Section axis</label><select id="workflowHeteroclinicSectionAxis"><option value="x" selected>x</option><option value="y">y</option><option value="z">z</option></select></div>
                      <div><label>Section offset</label><input id="workflowHeteroclinicSectionOffset" type="number" step="any" placeholder="auto (1-mu)" /></div>
                      <div><label>Plane coord 1</label><select id="workflowHeteroclinicPlaneCoordX"><option value="x">x</option><option value="y" selected>y</option><option value="z">z</option></select></div>
                      <div><label>Plane coord 2</label><select id="workflowHeteroclinicPlaneCoordY"><option value="x">x</option><option value="y">y</option><option value="z" selected>z</option></select></div>
                      <div><label>Crossing direction</label><select id="workflowHeteroclinicDirection"><option value="both" selected>Both</option><option value="1">+1</option><option value="-1">-1</option></select></div>
                      <div><label>Delta-v tol</label><input id="workflowHeteroclinicDeltaVTol" type="number" step="any" value="1.0" /></div>
                      <div><label>Ballistic tol</label><input id="workflowHeteroclinicBallisticTol" type="number" step="any" value="1e-8" /></div>
                      <div><label>eps2d</label><input id="workflowHeteroclinicEps2d" type="number" step="any" value="0.1" /></div>
                      <div><label>Workers</label><input id="workflowHeteroclinicWorkers" type="number" step="1" min="1" value="1" /></div>
                    </div>
                  </div>
                  <div id="workflowArtifactHeteroclinicStatus" class="mini-status"></div>
                </div>
                <div class="workflow-tool-block" data-workflow-cr3bp-panel="libration" hidden>
                  <div class="workflow-tool-heading">
                    <span class="workflow-artifact-name">Libration Points</span>
                    <span id="workflowArtifactLibrationState" class="workflow-artifact-state">Hidden</span>
                  </div>
                  <div class="workflow-artifact-actions">
                    <button id="workflowArtifactLibrationShowBtn" type="button" class="subtle-btn">Show</button>
                    <button id="workflowArtifactLibrationHideBtn" type="button" class="subtle-btn">Hide</button>
                    <button id="workflowArtifactLibrationRefreshBtn" type="button" class="subtle-btn">Refresh</button>
                    <button id="workflowArtifactLibrationClearBtn" type="button" class="subtle-btn">Clear</button>
                  </div>
                </div>
              </div>
            </section>
            <section id="workflowInterplanetarySection" class="workflow-section workflow-section-flat" hidden>
              <nav id="workflowInterplanetaryNav" class="workflow-tool-nav workflow-tool-nav-horizontal" aria-label="Interplanetary tools">
                <button type="button" class="workflow-tool-nav-item active" data-workflow-ip-tool="lambert">Lambert</button>
                <button type="button" class="workflow-tool-nav-item" data-workflow-ip-tool="tisserand">Tisserand</button>
                <button type="button" class="workflow-tool-nav-item" data-workflow-ip-tool="mga">MGA</button>
                <button type="button" class="workflow-tool-nav-item" data-workflow-ip-tool="mgadsm">MGADSM</button>
              </nav>
              <div class="workflow-artifact-list">
                <div class="workflow-tool-block" data-workflow-ip-panel="lambert">
                  <div class="workflow-tool-heading">
                    <span class="workflow-artifact-name">Lambert Transfer</span>
                  </div>
                  <div class="workflow-param-grid">
                    <div>
                      <label>Departure body</label>
                      <select id="workflowTransferDepartureBody"></select>
                    </div>
                    <div>
                      <label>Arrival body</label>
                      <select id="workflowTransferArrivalBody"></select>
                    </div>
                    <div>
                      <label>Departure range (UTC)</label>
                      <input
                        id="workflowTransferDepartureRange"
                        type="text"
                        readonly
                        placeholder="Select departure date range"
                      />
                    </div>
                    <div>
                      <label>Arrival range (UTC)</label>
                      <input
                        id="workflowTransferArrivalRange"
                        type="text"
                        readonly
                        placeholder="Select arrival date range"
                      />
                    </div>
                    <div>
                      <label>Selected departure epoch (UTC)</label>
                      <input id="workflowTransferSelectedDepartureEpoch" type="text" readonly placeholder="Click a porkchop point" />
                    </div>
                    <div>
                      <label>Selected arrival epoch (UTC)</label>
                      <input id="workflowTransferSelectedArrivalEpoch" type="text" readonly placeholder="Click a porkchop point" />
                    </div>
                    <div>
                      <label>Direction</label>
                      <select id="workflowTransferPrograde">
                        <option value="true" selected>Prograde</option>
                        <option value="false">Retrograde</option>
                      </select>
                    </div>
                    <div>
                      <label>Path</label>
                      <select id="workflowTransferPath">
                        <option value="short" selected>Short way</option>
                        <option value="long">Long way</option>
                      </select>
                    </div>
                    <div>
                      <label>Branch</label>
                      <select id="workflowTransferBranch">
                        <option value="right" selected>Right branch</option>
                        <option value="left">Left branch</option>
                      </select>
                    </div>
                    <div>
                      <label>Revolutions</label>
                      <input id="workflowTransferRevolutions" type="number" min="0" step="1" value="0" />
                    </div>
                    <div>
                      <label>Samples</label>
                      <input id="workflowTransferSamples" type="number" min="50" step="1" value="400" />
                    </div>
                  </div>
                  <div class="workflow-artifact-actions">
                    <button id="workflowTransferComputeBtn" type="button" class="subtle-btn">Solve Lambert</button>
                    <button id="workflowTransferSeedBtn" type="button" class="subtle-btn">Seed Simulation</button>
                    <button id="workflowTransferRunBtn" type="button" class="subtle-btn">Seed + Run</button>
                  </div>
                  <div id="workflowTransferStatus" class="mini-status"></div>
                  <div id="workflowTransferSummary" class="workflow-shared-note"></div>
                </div>

                <div class="workflow-tool-block" data-workflow-ip-panel="tisserand" hidden>
                  <div class="workflow-tool-heading">
                    <span class="workflow-artifact-name">Tisserand Graph</span>
                  </div>
                  <div class="workflow-param-grid">
                    <div>
                      <label>Bodies</label>
                      <div id="workflowTisserandBodies" class="workflow-body-selector-host"></div>
                    </div>
                    <div>
                      <label>v∞ min (km/s)</label>
                      <input id="workflowTisserandVinfMin" type="number" min="0.1" step="0.5" value="1.0" />
                    </div>
                    <div>
                      <label>v∞ max (km/s)</label>
                      <input id="workflowTisserandVinfMax" type="number" min="1" step="1" value="15.0" />
                    </div>
                    <div>
                      <label>Contours</label>
                      <input id="workflowTisserandNContours" type="number" min="2" max="30" step="1" value="10" />
                    </div>
                  </div>
                  <div class="workflow-artifact-actions">
                    <button id="workflowTisserandComputeBtn" type="button" class="subtle-btn">Compute Tisserand</button>
                  </div>
                  <div id="workflowTisserandStatus" class="mini-status"></div>
                </div>

                <div class="workflow-tool-block" data-workflow-ip-panel="mga" hidden>
                  <div class="workflow-tool-heading">
                    <span class="workflow-artifact-name">Patched-Conic MGA</span>
                  </div>
                  <div class="workflow-param-grid">
                    <div>
                      <label>Departure body</label>
                      <select id="workflowMgaDepartureBody">
                        <option value="earth" selected>Earth</option>
                        <option value="venus">Venus</option>
                        <option value="mars">Mars</option>
                        <option value="jupiter">Jupiter</option>
                      </select>
                    </div>
                    <div>
                      <label>Arrival body</label>
                      <select id="workflowMgaArrivalBody">
                        <option value="jupiter">Jupiter</option>
                        <option value="saturn">Saturn</option>
                        <option value="mars" selected>Mars</option>
                        <option value="venus">Venus</option>
                      </select>
                    </div>
                    <div>
                      <label>Target asteroid number</label>
                      <input id="workflowMgaArrivalAsteroidNumber" type="number" min="1" step="1" placeholder="e.g. 433" />
                    </div>
                    <div>
                      <label>Flyby candidates</label>
                      <div id="workflowMgaFlybyCandidates" class="workflow-body-selector-host"></div>
                    </div>
                    <div>
                      <label>Max flybys</label>
                      <input id="workflowMgaMaxFlybys" type="number" min="0" max="5" step="1" value="2" />
                    </div>
                    <div>
                      <label>Allow resonant</label>
                      <select id="workflowMgaAllowResonant">
                        <option value="false" selected>No</option>
                        <option value="true">Yes</option>
                      </select>
                    </div>
                    <div>
                      <label>Mission mode</label>
                      <select id="workflowMgaMissionMode">
                        <option value="total_dv_orbit_insertion" selected>Total ΔV + launch</option>
                        <option value="orbit_insertion">Onboard ΔV only</option>
                        <option value="total_dv_rendezvous">Total ΔV + rendezvous</option>
                        <option value="rendezvous">Rendezvous only</option>
                        <option value="asteroid_target">Asteroid target</option>
                      </select>
                    </div>
                    <div>
                      <label>Launch window (UTC)</label>
                      <input
                        id="workflowMgaLaunchRange"
                        type="text"
                        readonly
                        placeholder="Select launch date range"
                      />
                    </div>
                    <div>
                      <label>Min launch v∞ (km/s)</label>
                      <input id="workflowMgaLaunchVinfMin" type="number" min="0" step="0.25" value="0.0" />
                    </div>
                    <div>
                      <label>Max launch v∞ (km/s)</label>
                      <input id="workflowMgaLaunchVinfMax" type="number" min="0.5" step="0.25" value="8.0" />
                    </div>
                    <div>
                      <label>Min TOF per leg (days)</label>
                      <input id="workflowMgaTofMin" type="number" min="10" step="10" value="60" />
                    </div>
                    <div>
                      <label>Max TOF per leg (days)</label>
                      <input id="workflowMgaTofMax" type="number" min="30" step="10" value="500" />
                    </div>
                    <div>
                      <label>Max total TOF (days, opt.)</label>
                      <input id="workflowMgaMaxTotalTof" type="number" min="0" step="30" placeholder="optional" />
                    </div>
                    <div>
                      <label>Max C3 (km²/s², opt.)</label>
                      <input id="workflowMgaMaxC3" type="number" min="0" step="1" placeholder="optional" />
                    </div>
                    <div>
                      <label>Max arrival v∞ (km/s, opt.)</label>
                      <input id="workflowMgaMaxArrVinf" type="number" min="0" step="0.5" placeholder="optional" />
                    </div>
                    <div>
                      <label>Departure parking alt (km)</label>
                      <input id="workflowMgaDepartureAltitude" type="number" min="100" step="10" value="200" />
                    </div>
                    <div>
                      <label>Arrival orbit alt (km)</label>
                      <input id="workflowMgaArrivalAltitude" type="number" min="100" step="10" value="300" />
                    </div>
                    <div>
                      <label>Arrival eccentricity</label>
                      <input id="workflowMgaArrivalEccentricity" type="number" min="0" max="0.99" step="0.05" value="0.0" />
                    </div>
                    <div>
                      <label>Max revolutions / leg</label>
                      <input id="workflowMgaMaxRevolutions" type="number" min="0" max="4" step="1" value="0" />
                    </div>
                    <div>
                      <label>Search short-way</label>
                      <select id="workflowMgaAllowShortWay">
                        <option value="false">No</option>
                        <option value="true" selected>Yes</option>
                      </select>
                    </div>
                    <div>
                      <label>Search long-way</label>
                      <select id="workflowMgaAllowLongWay">
                        <option value="false" selected>No</option>
                        <option value="true">Yes</option>
                      </select>
                    </div>
                    <div>
                      <label>Right branch</label>
                      <select id="workflowMgaAllowRightBranch">
                        <option value="false">No</option>
                        <option value="true" selected>Yes</option>
                      </select>
                    </div>
                    <div>
                      <label>Left branch</label>
                      <select id="workflowMgaAllowLeftBranch">
                        <option value="false">No</option>
                        <option value="true" selected>Yes</option>
                      </select>
                    </div>
                    <div>
                      <label>Population size (0 = auto)</label>
                      <input id="workflowMgaPopSize" type="number" min="0" step="10" value="0" />
                    </div>
                    <div>
                      <label>DE generations</label>
                      <input id="workflowMgaGenerations" type="number" min="50" step="50" value="500" />
                    </div>
                  </div>
                  <div class="workflow-artifact-actions">
                    <button id="workflowMgaOptimizeBtn" type="button" class="subtle-btn">Optimize MGA</button>
                    <button id="workflowMgaSeedBtn" type="button" class="subtle-btn">Seed Simulation</button>
                    <button id="workflowMgaRunBtn" type="button" class="subtle-btn">Seed + Run</button>
                  </div>
                  <div id="workflowMgaStatus" class="mini-status"></div>
                  <div id="workflowMgaSequenceList" class="workflow-shared-note"></div>
                  <div id="workflowMgaResult" class="workflow-shared-note"></div>
                </div>

                <div class="workflow-tool-block" data-workflow-ip-panel="mgadsm" hidden>
                  <div class="workflow-tool-heading">
                    <span class="workflow-artifact-name">Patched-Conic MGADSM</span>
                  </div>
                  <div class="workflow-param-grid">
                    <div>
                      <label>Departure body</label>
                      <select id="workflowMgadsmDepartureBody">
                        <option value="earth" selected>Earth</option>
                        <option value="venus">Venus</option>
                        <option value="mars">Mars</option>
                        <option value="jupiter">Jupiter</option>
                      </select>
                    </div>
                    <div>
                      <label>Arrival body</label>
                      <select id="workflowMgadsmArrivalBody">
                        <option value="jupiter">Jupiter</option>
                        <option value="saturn">Saturn</option>
                        <option value="mars" selected>Mars</option>
                        <option value="venus">Venus</option>
                      </select>
                    </div>
                    <div>
                      <label>Target asteroid number</label>
                      <input id="workflowMgadsmArrivalAsteroidNumber" type="number" min="1" step="1" placeholder="e.g. 433" />
                    </div>
                    <div>
                      <label>Flyby candidates</label>
                      <div id="workflowMgadsmFlybyCandidates" class="workflow-body-selector-host"></div>
                    </div>
                    <div>
                      <label>Max flybys</label>
                      <input id="workflowMgadsmMaxFlybys" type="number" min="0" max="5" step="1" value="2" />
                    </div>
                    <div>
                      <label>Allow resonant</label>
                      <select id="workflowMgadsmAllowResonant">
                        <option value="false" selected>No</option>
                        <option value="true">Yes</option>
                      </select>
                    </div>
                    <div>
                      <label>Mission mode</label>
                      <select id="workflowMgadsmMissionMode">
                        <option value="total_dv_orbit_insertion" selected>Total ΔV + launch</option>
                        <option value="orbit_insertion">Onboard ΔV only</option>
                        <option value="total_dv_rendezvous">Total ΔV + rendezvous</option>
                        <option value="rendezvous">Rendezvous only</option>
                        <option value="asteroid_target">Asteroid target</option>
                      </select>
                    </div>
                    <div>
                      <label>Launch window (UTC)</label>
                      <input
                        id="workflowMgadsmLaunchRange"
                        type="text"
                        readonly
                        placeholder="Select launch date range"
                      />
                    </div>
                    <div>
                      <label>Min launch v∞ (km/s)</label>
                      <input id="workflowMgadsmLaunchVinfMin" type="number" min="0" step="0.25" value="0.0" />
                    </div>
                    <div>
                      <label>Max launch v∞ (km/s)</label>
                      <input id="workflowMgadsmLaunchVinfMax" type="number" min="0.5" step="0.25" value="8.0" />
                    </div>
                    <div>
                      <label>Min TOF per leg (days)</label>
                      <input id="workflowMgadsmTofMin" type="number" min="10" step="10" value="60" />
                    </div>
                    <div>
                      <label>Max TOF per leg (days)</label>
                      <input id="workflowMgadsmTofMax" type="number" min="30" step="10" value="500" />
                    </div>
                    <div>
                      <label>Max total TOF (days, opt.)</label>
                      <input id="workflowMgadsmMaxTotalTof" type="number" min="0" step="30" placeholder="optional" />
                    </div>
                    <div>
                      <label>Max C3 (km²/s², opt.)</label>
                      <input id="workflowMgadsmMaxC3" type="number" min="0" step="1" placeholder="optional" />
                    </div>
                    <div>
                      <label>Max arrival v∞ (km/s, opt.)</label>
                      <input id="workflowMgadsmMaxArrVinf" type="number" min="0" step="0.5" placeholder="optional" />
                    </div>
                    <div>
                      <label>Departure parking alt (km)</label>
                      <input id="workflowMgadsmDepartureAltitude" type="number" min="100" step="10" value="200" />
                    </div>
                    <div>
                      <label>Arrival orbit alt (km)</label>
                      <input id="workflowMgadsmArrivalAltitude" type="number" min="100" step="10" value="300" />
                    </div>
                    <div>
                      <label>Arrival eccentricity</label>
                      <input id="workflowMgadsmArrivalEccentricity" type="number" min="0" max="0.99" step="0.05" value="0.0" />
                    </div>
                    <div>
                      <label>Max revolutions / leg</label>
                      <input id="workflowMgadsmMaxRevolutions" type="number" min="0" max="4" step="1" value="0" />
                    </div>
                    <div>
                      <label>Search short-way</label>
                      <select id="workflowMgadsmAllowShortWay">
                        <option value="false">No</option>
                        <option value="true" selected>Yes</option>
                      </select>
                    </div>
                    <div>
                      <label>Search long-way</label>
                      <select id="workflowMgadsmAllowLongWay">
                        <option value="false" selected>No</option>
                        <option value="true">Yes</option>
                      </select>
                    </div>
                    <div>
                      <label>Right branch</label>
                      <select id="workflowMgadsmAllowRightBranch">
                        <option value="false">No</option>
                        <option value="true" selected>Yes</option>
                      </select>
                    </div>
                    <div>
                      <label>Left branch</label>
                      <select id="workflowMgadsmAllowLeftBranch">
                        <option value="false">No</option>
                        <option value="true" selected>Yes</option>
                      </select>
                    </div>
                    <div>
                      <label>Population size (0 = auto)</label>
                      <input id="workflowMgadsmPopSize" type="number" min="0" step="10" value="0" />
                    </div>
                    <div>
                      <label>DE generations</label>
                      <input id="workflowMgadsmGenerations" type="number" min="50" step="50" value="500" />
                    </div>
                  </div>
                  <div class="workflow-artifact-actions">
                    <button id="workflowMgadsmOptimizeBtn" type="button" class="subtle-btn">Optimize MGADSM</button>
                    <button id="workflowMgadsmSeedBtn" type="button" class="subtle-btn">Seed Simulation</button>
                    <button id="workflowMgadsmRunBtn" type="button" class="subtle-btn">Seed + Run</button>
                  </div>
                  <div id="workflowMgadsmStatus" class="mini-status"></div>
                  <div id="workflowMgadsmSequenceList" class="workflow-shared-note"></div>
                  <div id="workflowMgadsmResult" class="workflow-shared-note"></div>
                </div>
              </div>
            </section>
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
        <aside id="artifactDrawer" class="workflow-drawer artifact-drawer" aria-hidden="true">
          <div class="workflow-drawer-header">
            <span>Artifacts</span>
            <button type="button" id="artifactDrawerClose" class="workflow-drawer-close" aria-label="Close artifacts">
              &times;
            </button>
          </div>
          <div class="workflow-content">
            <div class="workflow-section">
              <div class="workflow-section-title">Artifact Library</div>
              <div class="workflow-artifact-actions">
                <button id="artifactShowAllBtn" type="button" class="subtle-btn">Show all</button>
                <button id="artifactHideAllBtn" type="button" class="subtle-btn">Hide all</button>
                <button id="artifactClearAllBtn" type="button" class="subtle-btn">Delete all</button>
              </div>
              <div id="artifactLibraryList" class="workflow-artifact-list"></div>
            </div>
          </div>
        </aside>
      </div>
    </div>
  `;
}
