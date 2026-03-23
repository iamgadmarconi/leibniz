import { createDomMap } from "./dom-map.js";
import { runSimulation as centralRunSimulation, fetchEphemeris as centralFetchEphemeris, fetchGroundStations } from "../../data/api-core.js";
import { fetchCr3bpInitialCondition as centralFetchCr3bpIc } from "../../data/api-cr3bp.js";
import {
  populateModelSelect,
  populateCentralBodySelect,
  populateCentralBodyFallback,
  toggleStateType,
  onModelChange,
  toggleDynType,
  applyPreset,
} from "./modes.js";
import {
  buildBodyGrid,
  buildBodyGridFallback,
  getSelectedBodies,
  ensureBodyChipSelected,
  setNbodyFilter,
  selectAllBodies,
  deselectAllBodies,
  applyNbodyPreset,
} from "./nbody-ui.js";
import { buildSimulationPayload } from "./payload.js";
import { bindSimulationEvents } from "./events.js";
import {
  isCr3bpMode,
  setCr3bpMode,
  syncCr3bpIcControls,
  setCr3bpIcStatus,
  populateCentralBodyAsSystems,
  syncCr3bpFocusTargets,
  getCr3bpSystemSpecForCurrent,
  computeCr3bpMuForCurrent,
  updateCr3bpMuDisplay,
  generateCr3bpInitialState,
} from "./cr3bp.js";

// Composable controllers
import { createPropagatorController } from "./controllers/propagator.js";
import { createSpacecraftController } from "./controllers/spacecraft.js";
import { createPlannerController } from "./controllers/planner.js";
import { createSceneController } from "./controllers/scene.js";
import { createScenarioController } from "./controllers/scenario.js";
import { initInstrumentsDrawer } from "../../ui/instruments/index.js";

export function createSimulationFormController(config) {
  const {
    root,
    focusOnBody = () => {},
    renderResults = () => {},
    handleSimulationResult = () => {},
    previewBodyEphemeris = async () => {},
    onPlaybackReady = () => {},
    addSpacecraftFocusButton = () => {},
    onSimulationError = () => {},
    onRunComplete = null,
    bodyColors = {},
    bodyMuFallback = {},
    cr3bpSystems = [],
    presets = {},
    getManeuvers = () => [],
    onManeuverInit = () => {},
    onObjectivePanelRender = () => {},
    onObjectiveStateSubscribe = () => {},
    initialModels = [],
    initialBodyCatalog = [],
    simulateRequest = null,
    cr3bpInitialConditionRequest = null,
    onFrameBodyOptionsChange = () => {},
  } = config || {};

  if (!root) {
    throw new Error("createSimulationFormController requires a root document");
  }

  const defaultSimulateRequest = simulateRequest || centralRunSimulation;
  const defaultEphemerisRequest = centralFetchEphemeris;
  const defaultCr3bpInitialConditionRequest =
    cr3bpInitialConditionRequest || centralFetchCr3bpIc;

  const elements = createDomMap(root);
  const state = {
    models: Array.isArray(initialModels) ? [...initialModels] : [],
    bodyCatalog: Array.isArray(initialBodyCatalog) ? [...initialBodyCatalog] : [],
    cr3bpMode: false,
    lastResult: null,
    hasObjectAdded: false,
    previewRequestSeq: 0,
    nbodyFilter: "",
    nbodySelectionInitialized: false,
    nbodyOpenGroups: null,
    asteroidToggles: {
      render: !!elements.optional.renderAsteroids?.checked,
      renderComets: !!elements.optional.renderComets?.checked,
      includePhysics: !!elements.optional.includeAsteroidPhysics?.checked,
      includeCometPhysics: !!elements.optional.includeCometPhysics?.checked,
    },
    asteroidTogglesForcedOff: false,
    groundStationsEnabled: !!elements.optional.groundStationsEnabled?.checked,
    groundStationCatalog: [],
    selectedGroundStations: new Set(),
  };
  // Strategy objects — implementations injected by modes.js, nbody-ui.js, cr3bp.js.
  // Grouping related methods makes ownership clear and prevents "half-initialized" reads.
  const noopModes = {
    populateModelSelect: () => {},
    populateCentralBodySelect: () => {},
    populateCentralBodyFallback: () => {},
    toggleStateType: () => {},
    onModelChange: () => {},
    toggleDynType: () => {},
    applyPreset: () => {},
    onCentralBodyChange: () => {},
  };
  const noopNbody = {
    buildBodyGrid: () => {},
    buildBodyGridFallback: () => {},
    getSelectedBodies: () => [],
    ensureBodyChipSelected: () => {},
    setNbodyFilter: () => {},
    selectAllBodies: () => {},
    deselectAllBodies: () => {},
    applyNbodyPreset: () => {},
    onSelectedBodiesChange: () => {},
    syncFrameBodyOptions: () => {},
  };
  const noopCr3bp = {
    isCr3bpMode: () => false,
    setCr3bpMode: () => {},
    syncCr3bpIcControls: () => {},
    setCr3bpIcStatus: () => {},
    populateCentralBodyAsSystems: () => {},
    syncCr3bpFocusTargets: () => {},
    getCr3bpSystemSpec: () => null,
    computeCr3bpMu: () => NaN,
    updateCr3bpMuDisplay: () => {},
  };

  const ctx = {
    root,
    elements,
    state,
    bodyColors,
    bodyMuFallback,
    cr3bpSystems,
    presets,
    getManeuvers,
    onManeuverInit,
    onObjectivePanelRender,
    onObjectiveStateSubscribe,
    focusOnBody,
    // Strategy groups — replaced wholesale by modes.js, nbody-ui.js, cr3bp.js
    ...noopModes,
    ...noopNbody,
    ...noopCr3bp,
    // Core operations
    buildSimulationPayload: () => ({ payload: {}, context: {} }),
    generateCr3bpInitialState: async () => null,
    refreshEphemerisPreview: async () => null,
    runSim: async () => null,
    bindEvents: () => {},
    cr3bpInitialConditionRequest: defaultCr3bpInitialConditionRequest,
  };

  // -- Composable controllers -----------------------------------------------
  const propagatorCtrl = createPropagatorController({ root });
  const spacecraftCtrl = createSpacecraftController({ root });
  const instrDrawer = initInstrumentsDrawer(root);
  spacecraftCtrl.setOnInstrumentsBadgeClick((scId) => instrDrawer.openForSpacecraft(scId));
  const plannerCtrl = createPlannerController({ getManeuvers });
  const sceneCtrl = createSceneController({ root });
  const scenarioCtrl = createScenarioController({ root, ctx, bodyColors });

  ctx.controllers = {
    propagator: propagatorCtrl,
    spacecraft: spacecraftCtrl,
    planner: plannerCtrl,
    scene: sceneCtrl,
    scenario: scenarioCtrl,
  };

  ctx.setExtraToggleState = (key, value) => {
    if (key === "render") {
      state.asteroidToggles.render = !!value;
      return;
    }
    if (key === "renderComets") {
      state.asteroidToggles.renderComets = !!value;
      return;
    }
    if (key === "includePhysics") {
      state.asteroidToggles.includePhysics = !!value;
      return;
    }
    if (key === "includeCometPhysics") {
      state.asteroidToggles.includeCometPhysics = !!value;
      return;
    }
    if (key === "groundStations") {
      state.groundStationsEnabled = !!value;
    }
  };
  ctx.syncAsteroidOptionAvailability = () => {
    const renderAsteroidsEl = elements.optional.renderAsteroids;
    const renderCometsEl = elements.optional.renderComets;
    const includeAsteroidPhysicsEl = elements.optional.includeAsteroidPhysics;
    const asteroidOptionsEnabled = ctx.isNbodyMode?.();

    if (!asteroidOptionsEnabled && !state.asteroidTogglesForcedOff) {
      if (renderAsteroidsEl) {
        state.asteroidToggles.render = !!renderAsteroidsEl.checked;
      }
      if (renderCometsEl) {
        state.asteroidToggles.renderComets = !!renderCometsEl.checked;
      }
      if (includeAsteroidPhysicsEl) {
        state.asteroidToggles.includePhysics = !!includeAsteroidPhysicsEl.checked;
      }
      const includeCometPhysicsEl2 = elements.optional.includeCometPhysics;
      if (includeCometPhysicsEl2) {
        state.asteroidToggles.includeCometPhysics = !!includeCometPhysicsEl2.checked;
      }
    }

    if (renderAsteroidsEl) {
      renderAsteroidsEl.disabled = !asteroidOptionsEnabled;
      renderAsteroidsEl.checked = asteroidOptionsEnabled
        ? !!state.asteroidToggles.render
        : false;
    }
    if (renderCometsEl) {
      renderCometsEl.disabled = !asteroidOptionsEnabled;
      renderCometsEl.checked = asteroidOptionsEnabled
        ? !!state.asteroidToggles.renderComets
        : false;
    }
    if (includeAsteroidPhysicsEl) {
      includeAsteroidPhysicsEl.disabled = !asteroidOptionsEnabled;
      includeAsteroidPhysicsEl.checked = asteroidOptionsEnabled
        ? !!state.asteroidToggles.includePhysics
        : false;
    }
    const includeCometPhysicsEl = elements.optional.includeCometPhysics;
    if (includeCometPhysicsEl) {
      includeCometPhysicsEl.disabled = !asteroidOptionsEnabled;
      includeCometPhysicsEl.checked = asteroidOptionsEnabled
        ? !!state.asteroidToggles.includeCometPhysics
        : false;
    }

    state.asteroidTogglesForcedOff = !asteroidOptionsEnabled;
  };

  function buildGroundStationGrid(stations) {
    state.groundStationCatalog = stations;
    const grid = elements.optional.gsStationGrid || root.getElementById("gsStationGrid") || root.querySelector('[data-role="gsStationGrid"]');
    if (!grid) return;
    const panel =
      elements.optional.groundStationsPanelContent
      || root.getElementById("groundStationsPanelContent")
      || root.querySelector('[data-role="groundStationsPanelContent"]');
    const showAllBtn = panel?.querySelector?.('[data-role="gsShowAllBtn"]');
    if (showAllBtn) {
      showAllBtn.onclick = () => {
        for (const s of stations) {
          state.selectedGroundStations.add(s.id);
        }
        for (const card of grid.querySelectorAll(".gs-card")) {
          card.classList.add("selected");
          const cb = card.querySelector(".gs-card-toggle");
          if (cb) cb.checked = true;
        }
        ctx.notifyGroundStationsChanged?.();
      };
    }
    const hideAllBtn = panel?.querySelector?.('[data-role="gsHideAllBtn"]');
    if (hideAllBtn) {
      hideAllBtn.onclick = () => {
        state.selectedGroundStations.clear();
        for (const card of grid.querySelectorAll(".gs-card")) {
          card.classList.remove("selected");
          const cb = card.querySelector(".gs-card-toggle");
          if (cb) cb.checked = false;
        }
        ctx.notifyGroundStationsChanged?.();
      };
    }
    grid.innerHTML = "";
    for (const gs of stations) {
      const card = document.createElement("div");
      card.className = "gs-card";
      card.dataset.gs = gs.id;
      const selected = state.selectedGroundStations.has(gs.id);
      if (selected) card.classList.add("selected");

      const header = document.createElement("div");
      header.className = "gs-card-header";
      const toggle = document.createElement("input");
      toggle.type = "checkbox";
      toggle.checked = selected;
      toggle.className = "gs-card-toggle";
      const title = document.createElement("span");
      title.className = "gs-card-title";
      title.textContent = gs.name;
      const badge = document.createElement("span");
      badge.className = "gs-card-badge";
      badge.textContent = gs.network;
      header.appendChild(toggle);
      header.appendChild(title);
      header.appendChild(badge);

      const details = document.createElement("div");
      details.className = "gs-card-details";
      details.innerHTML =
        `<span>Code: <strong>${gs.code}</strong></span>` +
        `<span>Complex: <strong>${gs.station_complex}</strong></span>` +
        `<span>SPICE ID: <strong>${gs.spice_id}</strong></span>` +
        `<span>Network: <strong>${gs.network}</strong></span>`;

      card.appendChild(header);
      card.appendChild(details);

      const syncSelection = () => {
        if (toggle.checked) {
          state.selectedGroundStations.add(gs.id);
          card.classList.add("selected");
        } else {
          state.selectedGroundStations.delete(gs.id);
          card.classList.remove("selected");
        }
        ctx.notifyGroundStationsChanged?.();
      };
      toggle.onchange = syncSelection;
      card.onclick = (e) => {
        if (e.target === toggle) return;
        toggle.checked = !toggle.checked;
        syncSelection();
      };
      grid.appendChild(card);
    }
  }

  ctx.getSelectedGroundStations = () => [...state.selectedGroundStations];
  ctx.notifyGroundStationsChanged = () => {
    const gsIds = state.groundStationsEnabled ? ctx.getSelectedGroundStations() : [];
    config.onGroundStationsChanged?.(gsIds);
  };
  ctx.loadGroundStationCatalog = async () => {
    try {
      const stations = await fetchGroundStations();
      buildGroundStationGrid(stations);
      config.onGroundStationCatalogLoaded?.(stations);
    } catch (e) {
    }
  };
  ctx.syncGroundStationsTab = (opts = {}) => {
    const { activateTab = true } = opts;
    const tabBtn = elements.optional.groundStationsTabBtn
      || root.getElementById("groundStationsTabBtn");
    if (!tabBtn) return;
    const enabled = state.groundStationsEnabled;
    tabBtn.style.display = enabled ? "" : "none";
    if (enabled) {
      if (activateTab) tabBtn.click();
    } else {
      // If ground stations tab is active, switch back to timeseries
      if (tabBtn.classList.contains("active")) {
        const tsBtn = root.querySelector('.secondary-panel .tabs button[data-tab="timeseries"]');
        if (tsBtn) tsBtn.click();
      }
    }
  };

  function getPreviewBaseBodies() {
    const lastBodyEphemeris = state.lastResult?.body_ephemeris;
    if (lastBodyEphemeris && typeof lastBodyEphemeris === "object") {
      return Object.keys(lastBodyEphemeris)
        .filter((name) => !/^ast_\d+$/i.test(String(name || "")) && !/^comet_/i.test(String(name || "")) && !/^gs_/i.test(String(name || "")));
    }
    return state.bodyCatalog
      .map((body) => body?.id || body?.name || "")
      .filter((id) => id && !/^ast_\d+$/i.test(id) && !/^comet_/i.test(id) && !/^gs_/i.test(id));
  }

  function getPreviewRange() {
    const times = state.lastResult?.times;
    if (Array.isArray(times) && times.length > 0) {
      return {
        t0_offset: Number(times[0]) || 0,
        tf_offset: Number(times[times.length - 1]) || 0,
        n_samples: times.length,
      };
    }
    return {
      t0_offset: 0,
      tf_offset: 31557600,
      n_samples: 1000,
    };
  }

  function setModels(nextModels) {
    state.models = Array.isArray(nextModels) ? [...nextModels] : [];
  }

  function getModels() {
    return [...state.models];
  }

  function setBodyCatalog(nextBodyCatalog) {
    state.bodyCatalog = Array.isArray(nextBodyCatalog) ? [...nextBodyCatalog] : [];
    ctx.syncFrameBodyOptions();
  }
  function getDerivedFrameBodyOptions() {
    const dynType = elements.required.dynType.value;
    const modelId = elements.required.modelSelect.value;
    const centralBody = String(elements.required.centralBody.value || "").trim();
    if (dynType !== "builtin") return null;
    if (modelId === "two_body") {
      const names = ["sun", centralBody].filter(Boolean);
      return names.length > 0 ? [...new Set(names)] : null;
    }
    if (modelId === "nbody") {
      const names = [...ctx.getSelectedBodies(), centralBody, "sun"].filter(Boolean);
      return names.length > 0 ? [...new Set(names)] : null;
    }
    return null;
  }


  function getBodyCatalog() {
    return [...state.bodyCatalog];
  }

  function getLastResult() {
    return state.lastResult;
  }

  ctx.populateModelSelect = () => populateModelSelect(ctx);
  ctx.populateCentralBodySelect = () => {
    populateCentralBodySelect(ctx);
    ctx.syncFrameBodyOptions();
    if (!ctx.isCr3bpMode()) {
      const cb = elements.required.centralBody.value;
      const bodies = ctx.isNbodyMode() ? ctx.getSelectedBodies() : [];
      void ctx.controllers.scenario.perturbations.syncBodies(bodies, cb, state.bodyCatalog);
    }
  };
  ctx.populateCentralBodyFallback = () => {
    populateCentralBodyFallback(ctx);
    ctx.syncFrameBodyOptions();
    if (!ctx.isCr3bpMode()) {
      const cb = elements.required.centralBody.value;
      const bodies = ctx.isNbodyMode() ? ctx.getSelectedBodies() : [];
      void ctx.controllers.scenario.perturbations.syncBodies(bodies, cb, state.bodyCatalog);
    }
  };
  ctx.toggleStateType = () => toggleStateType(ctx);
  ctx.applyPreset = (key) => {
    applyPreset(ctx, key);
    ctx.syncFrameBodyOptions();
  };
  ctx.isCr3bpMode = () => isCr3bpMode(ctx);
  ctx.isNbodyMode = () =>
    elements.required.dynType.value === "builtin" && elements.required.modelSelect.value === "nbody";
  ctx.setCr3bpMode = (enabled) => setCr3bpMode(ctx, enabled);
  ctx.onModelChange = () => {
    onModelChange(ctx);
    ctx.syncAsteroidOptionAvailability();
    ctx.syncInitialStateVisibility?.();
    ctx.syncFrameBodyOptions();
    const cb = elements.required.centralBody.value;
    const bodies = ctx.isNbodyMode() ? ctx.getSelectedBodies() : [];
    void ctx.controllers.scenario.perturbations.syncBodies(bodies, cb, state.bodyCatalog);
  };
  ctx.toggleDynType = () => {
    toggleDynType(ctx);
    ctx.syncAsteroidOptionAvailability();
    ctx.syncInitialStateVisibility?.();
    ctx.syncFrameBodyOptions();
    const cb = elements.required.centralBody.value;
    const bodies = ctx.isNbodyMode() ? ctx.getSelectedBodies() : [];
    void ctx.controllers.scenario.perturbations.syncBodies(bodies, cb, state.bodyCatalog);
  };
  ctx.buildBodyGrid = () => {
    buildBodyGrid(ctx);
    ctx.syncFrameBodyOptions();
  };
  ctx.buildBodyGridFallback = () => {
    buildBodyGridFallback(ctx);
    ctx.syncFrameBodyOptions();
  };
  ctx.getSelectedBodies = () => getSelectedBodies(ctx);
  ctx.ensureBodyChipSelected = (bodyId) => ensureBodyChipSelected(ctx, bodyId);
  ctx.setNbodyFilter = (value) => setNbodyFilter(ctx, value);
  ctx.selectAllBodies = () => selectAllBodies(ctx);
  ctx.deselectAllBodies = () => deselectAllBodies(ctx);
  ctx.applyNbodyPreset = (presetId) => applyNbodyPreset(ctx, presetId);
  ctx.syncCr3bpIcControls = () => syncCr3bpIcControls(ctx);
  ctx.setCr3bpIcStatus = (text, isError = false) => setCr3bpIcStatus(ctx, text, isError);
  ctx.populateCentralBodyAsSystems = () => {
    populateCentralBodyAsSystems(ctx);
    ctx.syncFrameBodyOptions();
  };
  ctx.syncCr3bpFocusTargets = () => syncCr3bpFocusTargets(ctx);
  ctx.getCr3bpSystemSpec = (systemId) => getCr3bpSystemSpecForCurrent(ctx, systemId);
  ctx.computeCr3bpMu = (systemId) => computeCr3bpMuForCurrent(ctx, systemId);
  ctx.updateCr3bpMuDisplay = () => updateCr3bpMuDisplay(ctx);
  ctx.onSelectedBodiesChange = () => {
    ctx.syncFrameBodyOptions();
    const cb = elements.required.centralBody.value;
    const bodies = ctx.isNbodyMode() ? ctx.getSelectedBodies() : [];
    void ctx.controllers.scenario.perturbations.syncBodies(bodies, cb, state.bodyCatalog);
  };
  ctx.syncFrameBodyOptions = () => onFrameBodyOptionsChange(getDerivedFrameBodyOptions());
  ctx.buildSimulationPayload = () => buildSimulationPayload(ctx);
  ctx.generateCr3bpInitialState = (runOptions) => generateCr3bpInitialState(ctx, runOptions);
  ctx.refreshEphemerisPreview = async () => {
    if (ctx.isCr3bpMode()) return null;
    const requestSeq = ++state.previewRequestSeq;
    const baseBodies = getPreviewBaseBodies();
    if (baseBodies.length === 0) return null;
    const epoch = elements.required.epochInput.value || new Date().toISOString().slice(0, 19);
    const payload = {
      bodies: baseBodies,
      epoch,
      ...getPreviewRange(),
      render_asteroids: ctx.isNbodyMode() && !!elements.optional.renderAsteroids?.checked,
      render_comets: ctx.isNbodyMode() && !!elements.optional.renderComets?.checked,
    };
    const ephem = await defaultEphemerisRequest(payload);
    if (requestSeq !== state.previewRequestSeq) return ephem;
    if (!ephem || !ephem.bodies) return ephem;
    const bodyEphemeris = Object.fromEntries(
      Object.entries(ephem.bodies).map(([name, data]) => [name, data.positions]),
    );
    await previewBodyEphemeris(bodyEphemeris, ephem.sample_times, epoch);
    return ephem;
  };

  ctx.syncInitialStateVisibility = () => {
    const addSection = elements.optional.addObjectSection;
    const formEl = elements.optional.initialStateForm;
    if (addSection && formEl) {
      if (!state.hasObjectAdded) {
        addSection.style.display = "block";
        formEl.style.display = "none";
      } else {
        addSection.style.display = "none";
        formEl.style.display = "";
      }
    }
    // Run button must always sync (do not return early when add-object UI is absent from shell).
    const runBtn = elements.required.runBtn;
    if (runBtn) {
      const legacyObjectGate =
        !!(elements.optional.addObjectSection && elements.optional.initialStateForm);
      // Legacy layout: two-body / non-nbody required "Add object" before run. Current shell uses
      // spacecraft cards only — no gate (otherwise the button stays disabled after every run).
      runBtn.disabled = legacyObjectGate && !ctx.isNbodyMode() && !state.hasObjectAdded;
    }
  };

  ctx.onAddObjectClick = () => {
    state.hasObjectAdded = true;
    if (ctx.isCr3bpMode()) {
      ctx.populateCentralBodyAsSystems();
    } else if (state.bodyCatalog.length) {
      ctx.populateCentralBodySelect();
    } else {
      ctx.populateCentralBodyFallback();
    }
    if (!ctx.isCr3bpMode()) ctx.applyPreset("leo");
    ctx.syncInitialStateVisibility();
    ctx.syncFrameBodyOptions();
  };

  ctx.hasObjectAdded = () => state.hasObjectAdded;
  ctx.setHasObjectAdded = (v) => {
    state.hasObjectAdded = !!v;
    ctx.syncInitialStateVisibility();
  };

  ctx.onCentralBodyChange = () => {
    const value = elements.required.centralBody.value;
    if (ctx.isCr3bpMode()) {
      ctx.updateCr3bpMuDisplay();
      ctx.syncCr3bpFocusTargets();
      ctx.setCr3bpIcStatus("");
      ctx.syncFrameBodyOptions();
      return;
    }
    if (ctx.isNbodyMode()) {
      ctx.ensureBodyChipSelected(value);
    }
    ctx.syncFrameBodyOptions();
    const bodies = ctx.isNbodyMode() ? ctx.getSelectedBodies() : [];
    void ctx.controllers.scenario.perturbations.syncBodies(bodies, value, state.bodyCatalog);
  };

  ctx.runSim = async (runOptions = {}) => {
    const options = runOptions || {};
    const simulateRequestFn = options.simulateRequest || defaultSimulateRequest;
    elements.required.runBtn.disabled = true;
    elements.required.runBtn.textContent = "Running...";

    try {
      const { payload, context } = ctx.buildSimulationPayload();
      const result = await simulateRequestFn(payload, context);
      state.lastResult = result;

      renderResults(result, context);

      const hasTrajectories = result.trajectories?.length > 0;
      const firstTraj = result.trajectories?.[0];
      const hasStates = firstTraj?.states?.length >= 2;

      const focusTarget = context.selectedModel && context.selectedModel.id === "cr3bp"
        ? (hasStates ? "spacecraft" : ctx.getCr3bpSystemSpec(context.centralBody).primary)
        : (context.selectedModel?.id === "nbody" && !hasStates ? null : context.centralBody);

      await handleSimulationResult(result, payload.scenario.epoch, focusTarget, context);

      if (hasTrajectories && firstTraj.times.length > 1) {
        onPlaybackReady(firstTraj.times, result, context);
        if (hasStates) {
          addSpacecraftFocusButton();
        }
      }

      if (typeof onRunComplete === "function") {
        await onRunComplete({ result, payload, context });
      }

      return result;
    } catch (error) {
      onSimulationError({ error });
      throw error;
    } finally {
      elements.required.runBtn.textContent = "Run Simulation";
      ctx.syncInitialStateVisibility?.();
    }
  };

  ctx.bindEvents = () => {
    // Spacecraft controller renders cards and wires add/remove/accordion
    spacecraftCtrl.bindEvents();
    bindSimulationEvents(ctx);
    // Initial perturbation panel sync for the default model
    if (!ctx.isCr3bpMode()) {
      const cb = elements.required.centralBody.value;
      const bodies = ctx.isNbodyMode() ? ctx.getSelectedBodies() : [];
      void ctx.controllers.scenario.perturbations.syncBodies(bodies, cb, state.bodyCatalog);
    }
  };

  return {
    populateModelSelect: ctx.populateModelSelect,
    populateCentralBodySelect: ctx.populateCentralBodySelect,
    populateCentralBodyFallback: ctx.populateCentralBodyFallback,
    populateCentralBodyAsSystems: ctx.populateCentralBodyAsSystems,
    buildBodyGrid: ctx.buildBodyGrid,
    buildBodyGridFallback: ctx.buildBodyGridFallback,
    getSelectedBodies: ctx.getSelectedBodies,
    ensureBodyChipSelected: ctx.ensureBodyChipSelected,
    setNbodyFilter: ctx.setNbodyFilter,
    selectAllBodies: ctx.selectAllBodies,
    deselectAllBodies: ctx.deselectAllBodies,
    applyNbodyPreset: ctx.applyNbodyPreset,
    getCr3bpSystemSpec: ctx.getCr3bpSystemSpec,
    computeCr3bpMu: ctx.computeCr3bpMu,
    isCr3bpMode: ctx.isCr3bpMode,
    setCr3bpMode: ctx.setCr3bpMode,
    onModelChange: ctx.onModelChange,
    toggleDynType: ctx.toggleDynType,
    toggleStateType: ctx.toggleStateType,
    applyPreset: ctx.applyPreset,
    refreshEphemerisPreview: ctx.refreshEphemerisPreview,
    buildSimulationPayload: ctx.buildSimulationPayload,
    generateCr3bpInitialState: ctx.generateCr3bpInitialState,
    runSim: ctx.runSim,
    bindEvents: ctx.bindEvents,
    setModels,
    getModels,
    setBodyCatalog,
    getBodyCatalog,
    getLastResult,
    getEpochInputElement: () => elements.required.epochInput,
    setHasObjectAdded: ctx.setHasObjectAdded,
    loadGroundStationCatalog: ctx.loadGroundStationCatalog,
  };
}

