export function renderInterplanetaryTools() {
  return `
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
                  <fieldset class="workflow-param-fieldset">
                    <legend>Bodies</legend>
                    <div class="workflow-param-grid">
                      <div>
                        <label>Departure body</label>
                        <select id="workflowTransferDepartureBody"></select>
                      </div>
                      <div>
                        <label>Arrival body</label>
                        <select id="workflowTransferArrivalBody"></select>
                      </div>
                    </div>
                  </fieldset>
                  <fieldset class="workflow-param-fieldset">
                    <legend>Epoch windows</legend>
                    <div class="workflow-param-grid">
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
                    </div>
                  </fieldset>
                  <fieldset class="workflow-param-fieldset">
                    <legend>Transfer</legend>
                    <div class="workflow-param-grid">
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
                      <div>
                        <label>Porkchop dep. grid</label>
                        <input
                          id="workflowTransferPorkchopDepGrid"
                          type="number"
                          min="5"
                          max="81"
                          step="1"
                          value="31"
                          title="Lambert porkchop: number of departure epoch samples"
                        />
                      </div>
                      <div>
                        <label>Porkchop arr. grid</label>
                        <input
                          id="workflowTransferPorkchopArrGrid"
                          type="number"
                          min="5"
                          max="81"
                          step="1"
                          value="31"
                          title="Lambert porkchop: number of arrival epoch samples"
                        />
                      </div>
                    </div>
                  </fieldset>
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
                  <fieldset class="workflow-param-fieldset">
                    <legend>Bodies</legend>
                    <div class="workflow-param-grid">
                      <div class="workflow-param-full-width">
                        <label>Bodies</label>
                        <div id="workflowTisserandBodies" class="workflow-body-selector-host"></div>
                      </div>
                    </div>
                  </fieldset>
                  <fieldset class="workflow-param-fieldset">
                    <legend>Graph</legend>
                    <div class="workflow-param-grid">
                      <div>
                        <label>v\u221e min (km/s)</label>
                        <input id="workflowTisserandVinfMin" type="number" min="0.1" step="0.5" value="1.0" />
                      </div>
                      <div>
                        <label>v\u221e max (km/s)</label>
                        <input id="workflowTisserandVinfMax" type="number" min="1" step="1" value="15.0" />
                      </div>
                      <div>
                        <label>Contours</label>
                        <input id="workflowTisserandNContours" type="number" min="2" max="30" step="1" value="10" />
                      </div>
                    </div>
                  </fieldset>
                  <div class="workflow-artifact-actions">
                    <button id="workflowTisserandComputeBtn" type="button" class="subtle-btn">Compute Tisserand</button>
                  </div>
                  <div id="workflowTisserandStatus" class="mini-status"></div>
                </div>

                <div class="workflow-tool-block" data-workflow-ip-panel="mga" hidden>
                  <div class="workflow-tool-heading">
                    <span class="workflow-artifact-name">Patched-Conic MGA</span>
                  </div>
                  <fieldset class="workflow-param-fieldset">
                    <legend>Route</legend>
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
                    </div>
                  </fieldset>
                  <fieldset class="workflow-param-fieldset">
                    <legend>Flyby candidates</legend>
                    <div class="workflow-param-grid">
                      <div class="workflow-param-full-width">
                        <label>Flyby candidates</label>
                        <div id="workflowMgaFlybyCandidates" class="workflow-body-selector-host"></div>
                      </div>
                    </div>
                  </fieldset>
                  <fieldset class="workflow-param-fieldset">
                    <legend>Mission</legend>
                    <div class="workflow-param-grid">
                      <div>
                        <label>Mission mode</label>
                        <select id="workflowMgaMissionMode">
                          <option value="total_dv_orbit_insertion" selected>Total \u0394V + launch</option>
                          <option value="orbit_insertion">Onboard \u0394V only</option>
                          <option value="total_dv_rendezvous">Total \u0394V + rendezvous</option>
                          <option value="rendezvous">Rendezvous only</option>
                          <option value="asteroid_target">Asteroid target</option>
                        </select>
                      </div>
                    </div>
                  </fieldset>
                  <fieldset class="workflow-param-fieldset">
                    <legend>Launch</legend>
                    <div class="workflow-param-grid">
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
                        <label>Min launch v\u221e (km/s)</label>
                        <input id="workflowMgaLaunchVinfMin" type="number" min="0" step="0.25" value="0.0" />
                      </div>
                      <div>
                        <label>Max launch v\u221e (km/s)</label>
                        <input id="workflowMgaLaunchVinfMax" type="number" min="0.5" step="0.25" value="8.0" />
                      </div>
                    </div>
                  </fieldset>
                  <fieldset class="workflow-param-fieldset">
                    <legend>Time of flight</legend>
                    <div class="workflow-param-grid">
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
                    </div>
                  </fieldset>
                  <fieldset class="workflow-param-fieldset">
                    <legend>Constraints</legend>
                    <div class="workflow-param-grid">
                      <div>
                        <label>Max C3 (km\u00b2/s\u00b2, opt.)</label>
                        <input id="workflowMgaMaxC3" type="number" min="0" step="1" placeholder="optional" />
                      </div>
                      <div>
                        <label>Max arrival v\u221e (km/s, opt.)</label>
                        <input id="workflowMgaMaxArrVinf" type="number" min="0" step="0.5" placeholder="optional" />
                      </div>
                    </div>
                  </fieldset>
                  <fieldset class="workflow-param-fieldset">
                    <legend>Terminal orbits</legend>
                    <div class="workflow-param-grid">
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
                    </div>
                  </fieldset>
                  <fieldset class="workflow-param-fieldset">
                    <legend>Lambert search</legend>
                    <div class="workflow-param-grid">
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
                    </div>
                  </fieldset>
                  <fieldset class="workflow-param-fieldset">
                    <legend>Optimizer</legend>
                    <div class="workflow-param-grid">
                      <div>
                        <label>Population size (0 = auto)</label>
                        <input id="workflowMgaPopSize" type="number" min="0" step="10" value="0" />
                      </div>
                      <div>
                        <label>DE generations</label>
                        <input id="workflowMgaGenerations" type="number" min="50" step="50" value="500" />
                      </div>
                    </div>
                  </fieldset>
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
                  <fieldset class="workflow-param-fieldset">
                    <legend>Route</legend>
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
                    </div>
                  </fieldset>
                  <fieldset class="workflow-param-fieldset">
                    <legend>Flyby candidates</legend>
                    <div class="workflow-param-grid">
                      <div class="workflow-param-full-width">
                        <label>Flyby candidates</label>
                        <div id="workflowMgadsmFlybyCandidates" class="workflow-body-selector-host"></div>
                      </div>
                    </div>
                  </fieldset>
                  <fieldset class="workflow-param-fieldset">
                    <legend>Mission</legend>
                    <div class="workflow-param-grid">
                      <div>
                        <label>Mission mode</label>
                        <select id="workflowMgadsmMissionMode">
                          <option value="total_dv_orbit_insertion" selected>Total \u0394V + launch</option>
                          <option value="orbit_insertion">Onboard \u0394V only</option>
                          <option value="total_dv_rendezvous">Total \u0394V + rendezvous</option>
                          <option value="rendezvous">Rendezvous only</option>
                          <option value="asteroid_target">Asteroid target</option>
                        </select>
                      </div>
                    </div>
                  </fieldset>
                  <fieldset class="workflow-param-fieldset">
                    <legend>Launch</legend>
                    <div class="workflow-param-grid">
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
                        <label>Min launch v\u221e (km/s)</label>
                        <input id="workflowMgadsmLaunchVinfMin" type="number" min="0" step="0.25" value="0.0" />
                      </div>
                      <div>
                        <label>Max launch v\u221e (km/s)</label>
                        <input id="workflowMgadsmLaunchVinfMax" type="number" min="0.5" step="0.25" value="8.0" />
                      </div>
                    </div>
                  </fieldset>
                  <fieldset class="workflow-param-fieldset">
                    <legend>Time of flight</legend>
                    <div class="workflow-param-grid">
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
                    </div>
                  </fieldset>
                  <fieldset class="workflow-param-fieldset">
                    <legend>Constraints</legend>
                    <div class="workflow-param-grid">
                      <div>
                        <label>Max C3 (km\u00b2/s\u00b2, opt.)</label>
                        <input id="workflowMgadsmMaxC3" type="number" min="0" step="1" placeholder="optional" />
                      </div>
                      <div>
                        <label>Max arrival v\u221e (km/s, opt.)</label>
                        <input id="workflowMgadsmMaxArrVinf" type="number" min="0" step="0.5" placeholder="optional" />
                      </div>
                    </div>
                  </fieldset>
                  <fieldset class="workflow-param-fieldset">
                    <legend>Terminal orbits</legend>
                    <div class="workflow-param-grid">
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
                    </div>
                  </fieldset>
                  <fieldset class="workflow-param-fieldset">
                    <legend>Lambert search</legend>
                    <div class="workflow-param-grid">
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
                    </div>
                  </fieldset>
                  <fieldset class="workflow-param-fieldset">
                    <legend>Optimizer</legend>
                    <div class="workflow-param-grid">
                      <div>
                        <label>Population size (0 = auto)</label>
                        <input id="workflowMgadsmPopSize" type="number" min="0" step="10" value="0" />
                      </div>
                      <div>
                        <label>DE generations</label>
                        <input id="workflowMgadsmGenerations" type="number" min="50" step="50" value="500" />
                      </div>
                    </div>
                  </fieldset>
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
            </section>`;
}
