export function renderCr3bpTools() {
  return `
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
                  <fieldset class="workflow-param-fieldset">
                    <legend>Controls</legend>
                    <div class="workflow-artifact-actions">
                      <button id="workflowArtifactIcGenerateBtn" type="button" class="subtle-btn">Generate</button>
                      <button id="workflowArtifactIcRefreshBtn" type="button" class="subtle-btn">Refresh</button>
                      <button id="workflowArtifactIcClearBtn" type="button" class="subtle-btn">Clear</button>
                    </div>
                    <div id="workflowArtifactIcInputsHost" class="workflow-artifact-inputs-host"></div>
                  </fieldset>
                </div>
                <div class="workflow-tool-block" data-workflow-cr3bp-panel="orbit" hidden>
                  <div class="workflow-tool-heading">
                    <span class="workflow-artifact-name">Orbit Workflows</span>
                  </div>
                  <fieldset class="workflow-param-fieldset">
                    <legend>Orbit family</legend>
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
                  </fieldset>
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
                    <fieldset class="workflow-param-fieldset">
                      <legend>Continuation</legend>
                      <div class="workflow-param-grid">
                        <div><label>Step size</label><input id="workflowFamilyStepSize" type="number" step="any" value="0.01" /></div>
                        <div><label>Max members</label><input id="workflowFamilyMaxMembers" type="number" step="1" min="2" value="25" /></div>
                        <div><label>Propagation steps</label><input id="workflowFamilyPropagationSteps" type="number" step="1" min="100" value="800" /></div>
                      </div>
                    </fieldset>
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
                    <fieldset class="workflow-param-fieldset">
                      <legend>Manifold</legend>
                      <div class="workflow-param-grid">
                        <div><label>Stable</label><select id="workflowManifoldStable"><option value="true" selected>Stable</option><option value="false">Unstable</option></select></div>
                        <div><label>Direction</label><select id="workflowManifoldDirection"><option value="positive" selected>Positive</option><option value="negative">Negative</option></select></div>
                        <div><label>Number of trajectories</label><input id="workflowManifoldNumTrajectories" type="number" step="1" min="2" value="50" title="Step = 1 / this value (e.g. 50 → step 0.02)" /></div>
                        <div><label>Integration fraction</label><input id="workflowManifoldIntegrationFraction" type="number" step="any" min="0.01" max="10" value="0.75" title="Fraction of orbit period per branch (0.75 = 3/4 period)" /></div>
                        <div><label>Propagation steps</label><input id="workflowManifoldPropagationSteps" type="number" step="1" min="100" value="2000" /></div>
                        <div><label>Eigenvector index</label><input id="workflowManifoldEigenvectorIndex" type="number" step="1" min="1" value="1" /></div>
                        <div><label>Displacement</label><input id="workflowManifoldDisplacement" type="number" step="any" value="0.000001" /></div>
                      </div>
                    </fieldset>
                    <div id="workflowArtifactManifoldStatus" class="mini-status"></div>
                  </div>
                </div>
                <div class="workflow-tool-block" data-workflow-cr3bp-panel="center" hidden>
                  <div class="workflow-tool-heading">
                    <span class="workflow-artifact-name">Center Manifold Workflows</span>
                  </div>
                  <fieldset class="workflow-param-fieldset">
                    <legend>Reduced space</legend>
                    <div class="workflow-param-grid">
                      <div><label>Libration point</label><select id="workflowCenterLibrationPoint"><option value="1" selected>L1</option><option value="2">L2</option></select></div>
                      <div><label>Degree</label><input id="workflowCenterDegree" type="number" step="1" min="2" value="6" /></div>
                      <div><label>Energy</label><input id="workflowCenterEnergy" type="number" step="any" value="0.7" /></div>
                      <div><label>Section coordinate</label><select id="workflowCenterSectionCoord"><option value="q3" selected>q3</option><option value="p3">p3</option><option value="q2">q2</option><option value="p2">p2</option></select></div>
                    </div>
                  </fieldset>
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
                    <fieldset class="workflow-param-fieldset">
                      <legend>Poincaré map</legend>
                      <div class="workflow-param-grid">
                        <div><label>Seeding</label><select id="workflowPoincareSeeding"><option value="axis_aligned" selected>Axis aligned</option><option value="single_axis">Single axis</option><option value="level_sets">Level sets</option><option value="radial">Radial</option><option value="random">Random</option></select></div>
                        <div><label>Seeds</label><input id="workflowPoincareNSeeds" type="number" min="1" max="10000" step="1" value="20" /></div>
                        <div><label>Iterations</label><input id="workflowPoincareIterations" type="number" min="1" max="10000" step="1" value="10" /></div>
                        <div><label>X axis</label><select id="workflowPoincareAxisX"></select></div>
                        <div><label>Y axis</label><select id="workflowPoincareAxisY"></select></div>
                      </div>
                    </fieldset>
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
                  <fieldset class="workflow-param-fieldset">
                    <legend>Manifold artifacts</legend>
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
                  </fieldset>
                  <fieldset class="workflow-param-fieldset">
                    <legend>Section &amp; search</legend>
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
                  </fieldset>
                  <div id="workflowArtifactHeteroclinicStatus" class="mini-status"></div>
                </div>
                <div class="workflow-tool-block" data-workflow-cr3bp-panel="libration" hidden>
                  <div class="workflow-tool-heading">
                    <span class="workflow-artifact-name">Libration Points</span>
                    <span id="workflowArtifactLibrationState" class="workflow-artifact-state">Hidden</span>
                  </div>
                  <fieldset class="workflow-param-fieldset">
                    <legend>Scene overlay</legend>
                    <div class="workflow-artifact-actions">
                      <button id="workflowArtifactLibrationShowBtn" type="button" class="subtle-btn">Show</button>
                      <button id="workflowArtifactLibrationHideBtn" type="button" class="subtle-btn">Hide</button>
                      <button id="workflowArtifactLibrationRefreshBtn" type="button" class="subtle-btn">Refresh</button>
                      <button id="workflowArtifactLibrationClearBtn" type="button" class="subtle-btn">Clear</button>
                    </div>
                  </fieldset>
                </div>
              </div>
            </section>`;
}
