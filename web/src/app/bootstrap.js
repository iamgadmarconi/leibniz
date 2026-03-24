import { createFrameControlsController } from "../ui/frame-controls.js";
import { createPlotController, preloadPlotAssets } from "../ui/plots.js";
import { createSimulationFormController } from "../features/simulation-form/index.js";
import { createWorkflowController } from "./workflows/controller.js";
import { createArtifactLibraryController } from "./artifact-library-controller.js";
import { createWorkflowContext } from "./workflows/context.js";
import { createOrbitWorkflow } from "./workflows/orbit.js";
import { createManifoldWorkflow } from "./workflows/manifold.js";
import { createCenterWorkflow } from "./workflows/center.js";
import { createPoincareWorkflow } from "./workflows/poincare.js";
import { createHeteroclinicWorkflow } from "./workflows/heteroclinic.js";
import { createLambertWorkflow, getDefaultSearchRanges } from "./workflows/lambert.js";
import { createTisserandWorkflow } from "./workflows/tisserand.js";
import { createMgaWorkflow } from "./workflows/mga.js";
import { createMgadsmWorkflow } from "./workflows/mgadsm.js";
import { createOverlayManager } from "./overlay-manager.js";
import { bindArtifactButtons } from "./workflows/bindings.js";
import {
  inferValidAxes,
  syncOrbitFamilyTargetAxisOptions as syncFamilyAxisFn,
  syncOrbitSeedParamVisibility as syncSeedVisibilityFn,
  syncHeteroclinicPlaneCoordOptions as syncHeteroCoordsFn,
} from "./workflows/form-helpers.js";
import {
  clearLibrationPoints,
  clearCr3bpManifold,
  clearCr3bpOrbit,
  clearCr3bpOrbitFamily,
  clearCr3bpManifoldOverlay,
  clearCr3bpOrbitOverlay,
  clearCr3bpOrbitFamilyOverlay,
  clearTransferArcOverlay,
  clearTransferArcs,
  setLibrationPoints,
  setCr3bpManifold,
  setCr3bpOrbit,
  setCr3bpOrbitFamily,
  setTransferArc,
  setMgadsmTrajectoryArc,
  focusOnBody,
  handleSimulationResult,
  initScene,
  loadInitialView,
  previewBodyEphemeris,
  setSceneBodyCatalog,
  setGroundStationGeodata,
  syncGroundStationMeshes,
  setReferenceFrame,
} from "../runtime/main.js";
import { preloadSceneBackground } from "../runtime/scene/scene.js";
import { preloadBodyAssets } from "../runtime/scene/bodies.js";
import {
  fetchBodies,
  fetchLambertPorkchop,
  fetchLambertTransfer,
  fetchReframe,
  fetchGroundTracks,
  fetchTerminator,
  fetchCr3bpInitialCondition,
  fetchCr3bpLibrationPoints,
  fetchCr3bpLibrationPointsBulk,
  fetchCr3bpManifold,
  fetchCr3bpOrbitFamily,
  fetchCr3bpCenterManifold,
  fetchCr3bpCenterManifoldMap,
  fetchCr3bpCenterManifoldMapLiftPoint,
  fetchCr3bpHeteroclinicConnections,
  fetchTisserandGraph,
  fetchMGAEnumerate,
  fetchMGAOptimize,
  fetchMGADSMOptimize,
  fetchMGAPropagate,
  fetchModels,
  runSimulation,
} from "../data/api-client.js";
import { CR3BP_SYSTEMS, bodyColors, bodyMuFallback, presets } from "./constants.js";
import { getManeuvers } from "./maneuver-state.js";
import { getSpacecraft, subscribe as subscribeSpacecraft } from "./spacecraft-state.js";
import { initManeuverUI } from "./maneuver-ui.js";
import { renderObjectivePanel } from "./objective-ui.js";
import { subscribe as subscribeObjective } from "./objective-state.js";
import { getLastResult, setBodyCatalog, setFormController, setLastResult, setModels } from "./state.js";
import { setEpochInputToNow } from "./dom.js";
import { setupGlobalHotkeys } from "./hotkeys.js";
import { createLibrationOverlayController } from "./libration-overlay.js";
import {
  addSpacecraftFocusButton,
  bindGlobalPlaybackControls,
  setupPanelToggle,
  setupPlaybackUI,
  setupSidebarTabs,
  setupWorkspaceTabs,
} from "./ui-setup.js";
import { resolveWorkflowElements } from "./workflow-elements.js";
import { setMiniStatus, createArtifactUISync } from "./artifact-ui-state.js";
import { catchToStatus, swallow } from "./errors.js";
import { buildArtifactLibraryCallbacks } from "./artifact-library-callbacks.js";
import { createIcWorkflow } from "./ic-generation.js";
import { createModelFrameSync } from "./model-frame-sync.js";
import { createWorkflowPanelController } from "./workflows/panel-controller.js";
import { createArtifactDrawerToggle, createWorkflowArtifactPanelOpener, moveCr3bpSectionToWorkflowDrawer as moveCr3bpSection } from "./bootstrap-helpers.js";

const ARTIFACT_LIBRARY_STORAGE_KEY = "leibniz:workflow-artifacts:v2";

/**
 * Convert reframed acceleration diagnostics from flat wire format
 * (sample_times, term_ids, values_flat) into the values_by_term dict
 * that the perturbation plot expects.
 */
function mergeReframedDiagnostics(reframed, original) {
  if (!reframed || !original) return original;
  const { sample_times, term_ids, values_flat } = reframed;
  if (!sample_times || !term_ids || !values_flat) return original;
  const values_by_term = {};
  for (const tid of term_ids) values_by_term[tid] = [];
  let k = 0;
  for (let i = 0; i < sample_times.length; i++) {
    for (const tid of term_ids) {
      values_by_term[tid].push([values_flat[k], values_flat[k + 1], values_flat[k + 2]]);
      k += 3;
    }
  }
  return { ...original, sample_times, term_ids, values_by_term };
}

function createStartupProgressReporter(loading) {
  let status = "Preparing mission control";
  let detail = "Warming textures, models, and cached startup data.";
  function sync(nextStatus = status, nextDetail = detail) {
    status = nextStatus;
    detail = nextDetail;
    if (loading?.setState) loading.setState({ status, detail });
  }
  return {
    update(_stage, _value, nextStatus = status, nextDetail = detail) { sync(nextStatus, nextDetail); },
    complete(_stage, nextStatus = status, nextDetail = detail) { sync(nextStatus, nextDetail); },
  };
}

function buildVisibleBuiltinModels(models) {
  const hiddenModelIds = new Set(["n_body", "hamiltonian", "polynomial_hamiltonian"]);
  const visibleModels = (Array.isArray(models) ? models : [])
    .filter((model) => model && !hiddenModelIds.has(String(model.id || "").toLowerCase()));
  const nbodyModel = { id: "nbody", name: "N-Body (Solar System)", params: [] };
  return [...visibleModels, nbodyModel];
}

// ── Startup data loading (extracted from initApp for readability) ─────────

async function loadStartupCatalogs({
  startup, ctx, els,
  simulationController, frameController,
  tisserand, mga, mgadsm, lambert,
  syncCr3bpFrameVisibility, syncWorkflowWithModel, syncWorkflowDrawerSections,
  backgroundPreloadPromise, plotAssetPreloadPromise,
}) {
  startup.update("models", 0.1, "Loading startup data", "Fetching model catalog.");
  startup.update("bodies", 0.1, "Loading startup data", "Fetching body catalog.");
  const [modelsResult, bodiesResult] = await Promise.allSettled([fetchModels(), fetchBodies()]);

  if (modelsResult.status === "fulfilled") {
    const models = modelsResult.value;
    const allModels = buildVisibleBuiltinModels(models);
    setModels(allModels);
    simulationController.setModels(allModels);
    simulationController.populateModelSelect();
    simulationController.onModelChange();
    syncCr3bpFrameVisibility();
    syncWorkflowWithModel();
    syncWorkflowDrawerSections();
    ctx.updateArtifactStates();
    startup.complete("models", "Loading startup data", "Model catalog ready.");
  } else {
    startup.complete("models", "Loading startup data", "Model catalog unavailable; continuing with existing defaults.");
  }

  if (bodiesResult.status === "fulfilled") {
    const bodies = bodiesResult.value;
    setSceneBodyCatalog(bodies);
    setBodyCatalog(bodies);
    simulationController.setBodyCatalog(bodies);
    frameController.setBodyCatalog(bodies);
    tisserand.setBodyCatalog(bodies);
    mga.setBodyCatalog(bodies);
    mgadsm.setBodyCatalog(bodies);
    simulationController.buildBodyGrid();
    if (!simulationController.isCr3bpMode()) simulationController.populateCentralBodySelect();
    frameController.populateFrameBodySelect();
    lambert.setBodyCatalog(bodies);
    lambert.setSearchRanges(getDefaultSearchRanges());
    startup.complete("bodies", "Caching 3D textures", "Body catalog ready. Warming mesh and texture caches.");
    void simulationController.loadGroundStationCatalog?.();
    const coreBodyIds = bodies.map((b) => b?.id || b?.name).filter((id) => id && !/^ast_\d+$/i.test(id) && !/^comet_/i.test(id) && !/^gs_/i.test(id));
    await Promise.all([
      backgroundPreloadPromise,
      plotAssetPreloadPromise,
      preloadBodyAssets({
        bodyIds: coreBodyIds,
        onProgress: ({ completed, total, label }) => {
          startup.update("bodyAssets", total > 0 ? completed / total : 1, "Caching 3D textures", `Loading ${label}.`);
        },
      }).then(() => { startup.complete("bodyAssets", "Building initial scene", "Textures and meshes cached."); }),
    ]);
    startup.update("initialView", 0.2, "Building initial scene", "Fetching ephemeris and placing bodies.");
    await loadInitialView();
    startup.complete("initialView", "Startup complete", "Mission control is ready.");
  } else {
    simulationController.buildBodyGridFallback();
    if (!simulationController.isCr3bpMode()) simulationController.populateCentralBodyFallback();
    frameController.populateFrameBodySelect();
    startup.complete("bodies", "Startup fallback", "Body catalog unavailable; using fallback controls.");
    startup.complete("bodyAssets", "Startup fallback", "Skipping startup cache warmup.");
    await Promise.allSettled([backgroundPreloadPromise, plotAssetPreloadPromise]);
    startup.complete("initialView", "Startup complete", "Fallback startup is ready.");
  }
}

// ── Phase 1: Scene & DOM ───────────────────────────────────────────────
// Initialises the 3D scene, kicks off background preloads, and resolves
// all DOM element references needed by later phases.

async function initScenePhase(startup) {
  startup.update("scene", 0.05, "Starting 3D renderer", "Preparing the scene canvas and renderer.");
  const backgroundPreloadPromise = preloadSceneBackground().then(() => { startup.complete("background"); });
  const plotAssetPreloadPromise = preloadPlotAssets({
    onProgress: ({ completed, total, label }) => {
      startup.update("plots", total > 0 ? completed / total : 1, "Caching plot textures", `Loading ${label}.`);
    },
  }).then(() => { startup.complete("plots"); });

  await initScene(document);
  startup.complete("scene", "Renderer ready", "Scene online. Loading startup data.");
  setEpochInputToNow();

  const els = resolveWorkflowElements();
  const logger = { append: () => {}, appendMany: () => {} };

  return { els, logger, backgroundPreloadPromise, plotAssetPreloadPromise };
}

// ── Phase 2: Services ──────────────────────────────────────────────────
// Creates the service registry, workflow context, and all service-level
// controllers (libration, plots, overlays, artifact library).  Returns
// the fully-wired context and the deferred-action containers that later
// phases will populate.

function initServicesPhase({ sessionId, els, logger, startup }) {
  // Service registry — collects all services so deferred references
  // resolve through a single, inspectable object rather than scattered
  // closures.  Accessing a service before it is registered throws an
  // explicit error instead of silently returning null.
  const services = {
    _refs: {},
    register(name, impl) { this._refs[name] = impl; },
    get(name) {
      const c = this._refs[name];
      if (!c) throw new Error(`Service "${name}" accessed before registration`);
      return c;
    },
    tryGet(name) { return this._refs[name] ?? null; },
  };

  const ctx = createWorkflowContext({
    sessionId,
    els,
    logger,
    scene: {
      setCr3bpOrbit, clearCr3bpOrbitOverlay,
      setCr3bpOrbitFamily, clearCr3bpOrbitFamilyOverlay,
      setCr3bpManifold, clearCr3bpManifoldOverlay,
      setTransferArc, clearTransferArcOverlay,
      setMgadsmTrajectoryArc, setLibrationPoints,
      previewBodyEphemeris, handleSimulationResult,
      setupPlaybackUI: (times) => {
        setupPlaybackUI(times, (t) => {
          ctx.plot.updateGroundTrackMarker(t);
          ctx.plot.updateCoverageMarker(t);
        });
        ctx.plot.runSensorCoverage().catch(() => {});
      },
      addSpacecraftFocusButton,
    },
    api: {
      fetchCr3bpOrbitFamily, fetchCr3bpInitialCondition, fetchReframe,
      fetchCr3bpManifold, fetchCr3bpCenterManifold, fetchCr3bpCenterManifoldMap,
      fetchCr3bpCenterManifoldMapLiftPoint, fetchCr3bpHeteroclinicConnections,
      fetchLambertPorkchop, fetchLambertTransfer, fetchTisserandGraph,
      fetchMGAEnumerate, fetchMGAOptimize, fetchMGADSMOptimize, fetchMGAPropagate,
    },
    services,
    setMiniStatus,
  });

  // Libration overlay controller
  const librationController = createLibrationOverlayController({
    modelSelectEl: els.modelSelectEl,
    centralBodyEl: els.centralBodyEl,
    statusEl: els.librationStatusEl,
    getCurrentFrameType: () => ctx.form.getFrameType(),
    setLibrationPoints,
    clearLibrationPoints,
    getCachedPayloadById: (artifactId) => services.tryGet("artifactLibrary")?.getPayloadById(artifactId),
    registerArtifact: (artifact) => services.tryGet("artifactLibrary")?.registerArtifact(artifact),
    appendLog: () => {},
    updateArtifactStates: () => ctx.updateArtifactStates(),
    loadPoints: (systemId) => fetchCr3bpLibrationPoints({ system: systemId, session_id: sessionId }),
  });
  services.register("libration", librationController);

  // Plot controller & overlay manager
  const plotController = createPlotController({ root: document });
  services.register("plot", plotController);

  const overlays = createOverlayManager({
    plotController,
    getArtifactLibraryController: () => services.tryGet("artifactLibrary"),
    setMiniStatus,
    scene: {
      setCr3bpOrbit, clearCr3bpOrbitOverlay,
      setCr3bpOrbitFamily, clearCr3bpOrbitFamilyOverlay,
      setCr3bpManifold, clearCr3bpManifoldOverlay,
    },
    statusElements: {
      orbitStatusEl: els.workflowArtifactOrbitStatusEl,
      familyStatusEl: els.workflowArtifactFamilyStatusEl,
      manifoldStatusEl: els.workflowArtifactManifoldStatusEl,
      poincareStatusEl: els.workflowArtifactPoincareStatusEl,
      heteroclinicStatusEl: els.workflowArtifactHeteroclinicStatusEl,
    },
  });
  services.register("overlays", overlays);

  // Artifact UI state
  function rebuildUISync() {
    const sync = createArtifactUISync({ els, state: ctx.state, overlays, librationController, artifactLibraryController: services.tryGet("artifactLibrary") });
    ctx.updateArtifactStates = sync.updateArtifactStates;
    ctx.setIcStatus = sync.setIcStatus;
  }

  // Deferred action containers — populated by the workflow phase
  let allActions = null;
  let runIcGeneration = null;

  const openWorkflowArtifactPanel = createWorkflowArtifactPanelOpener(ctx.form, {
    getWorkflowController: () => services.tryGet("workflow"),
    getWorkflowPanelController: () => services.tryGet("workflowPanel"),
  });

  // Set deferred getters on ctx for artifact-library-callbacks
  ctx.getActions = () => allActions;
  ctx.getRunIcGeneration = () => runIcGeneration;
  ctx.getOpenWorkflowArtifactPanel = () => openWorkflowArtifactPanel;

  const {
    callbacks: artLibCallbacks,
    refreshOverlayFlagsFromLibrary,
    getArtifactActionSpecs,
    onArtifactAction,
  } = buildArtifactLibraryCallbacks(ctx);

  // Artifact library controller
  const artifactLibraryController = createArtifactLibraryController({
    storageKey: ARTIFACT_LIBRARY_STORAGE_KEY,
    systemSpecs: CR3BP_SYSTEMS,
    sessionId,
    elements: {
      artifactLibraryListEl: els.artifactLibraryListEl,
      artifactShowAllBtn: els.artifactShowAllBtn,
      artifactHideAllBtn: els.artifactHideAllBtn,
      artifactClearAllBtn: els.artifactClearAllBtn,
      workflowHeteroclinicSourceArtifactEl: els.workflowHeteroclinicSourceArtifactEl,
      workflowHeteroclinicTargetArtifactEl: els.workflowHeteroclinicTargetArtifactEl,
    },
    appendWorkflowLog: () => {},
    preloadLibrationArtifacts: ({ systemIds }) =>
      fetchCr3bpLibrationPointsBulk({ systems: systemIds, session_id: sessionId }),
    getArtifactActionSpecs,
    onArtifactAction,
    ...artLibCallbacks,
  });
  services.register("artifactLibrary", artifactLibraryController);

  rebuildUISync();
  // App-lifetime subscriptions — no unsubscribe needed for this SPA.
  // If modules are ever conditionally loaded/unloaded, capture return values.
  overlays.setOnStateChange(() => ctx.updateArtifactStates());
  ctx.subscribeState(() => ctx.updateArtifactStates());

  return {
    services, ctx,
    librationController, plotController, overlays, artifactLibraryController,
    refreshOverlayFlagsFromLibrary,
    // Mutable containers — the workflow phase writes into these so that
    // deferred getters on ctx already installed above see the real values.
    _deferred: {
      setAllActions(v) { allActions = v; },
      setRunIcGeneration(v) { runIcGeneration = v; },
    },
  };
}

// ── Phase 3: Workflows ─────────────────────────────────────────────────
// Creates every workflow module and merges their action maps into a single
// allActions object.  Also creates the IC-generation workflow and wires the
// model/frame synchronisation helpers.

function initWorkflowPhase({ ctx, _deferred }) {
  const orbit = createOrbitWorkflow(ctx);
  const manifold = createManifoldWorkflow(ctx);
  const center = createCenterWorkflow(ctx);
  const poincare = createPoincareWorkflow(ctx);
  const heteroclinic = createHeteroclinicWorkflow(ctx);
  const lambert = createLambertWorkflow(ctx);
  const tisserand = createTisserandWorkflow(ctx);
  const mga = createMgaWorkflow(ctx);
  const mgadsm = createMgadsmWorkflow(ctx);

  const allActions = {
    ...orbit.actions, ...manifold.actions, ...center.actions,
    ...poincare.actions, ...heteroclinic.actions, ...lambert.actions,
    ...tisserand.actions, ...mga.actions, ...mgadsm.actions,
  };
  _deferred.setAllActions(allActions);

  const icWorkflow = createIcWorkflow(ctx);
  _deferred.setRunIcGeneration(icWorkflow.runIcGeneration);

  const modelFrameSync = createModelFrameSync(ctx);
  const { syncCr3bpFrameVisibility, syncWorkflowWithModel, syncWorkflowDrawerSections } = modelFrameSync;

  return {
    allActions, icWorkflow,
    poincare, lambert, mgadsm,
    tisserand, mga,
    syncCr3bpFrameVisibility, syncWorkflowWithModel, syncWorkflowDrawerSections,
  };
}

// ── Phase 4: Controllers ───────────────────────────────────────────────
// Creates the simulation form controller, frame controller, workspace /
// workflow controllers, and the workflow panel.  Loads and renders the
// artifact library.

async function initControllersPhase({
  sessionId, els, ctx, services,
  librationController, plotController, overlays, artifactLibraryController,
  refreshOverlayFlagsFromLibrary,
  syncCr3bpFrameVisibility, syncWorkflowWithModel, syncWorkflowDrawerSections,
}) {
  plotController.bindPhaseAxisHandlers(getLastResult);
  bindGlobalPlaybackControls();

  const simulationController = createSimulationFormController({
    root: document,
    focusOnBody,
    renderResults: (result, context = {}) => {
      const nextCentralBody = context.centralBody;
      if (typeof nextCentralBody === "string") {
        ctx.form.setFrameBody(nextCentralBody);
      }
      setLastResult(result);
      plotController.renderResults(result, { frameType: ctx.form.getFrameType(), referenceBody: ctx.form.getFrameBody(), centralBody: nextCentralBody });
    },
    handleSimulationResult,
    previewBodyEphemeris: async (bodyEphemeris, times, epoch) => {
      await previewBodyEphemeris(bodyEphemeris, times, epoch);
      if (getLastResult()) {
        try { await setReferenceFrame(ctx.form.getFrameType(), ctx.form.getFrameBody()); } catch { /* non-critical */ }
      }
    },
    onPlaybackReady: (times) => {
      setupPlaybackUI(times, (t) => {
        plotController.updateGroundTrackMarker(t);
        plotController.updateCoverageMarker(t);
      });
      // Sensor coverage auto-runs for all sensor-equipped spacecraft
      plotController.runSensorCoverage().catch(() => {});
    },
    addSpacecraftFocusButton,
    bodyColors, bodyMuFallback,
    cr3bpSystems: CR3BP_SYSTEMS, presets,
    getManeuvers,
    onManeuverInit: (root) => initManeuverUI(root),
    onObjectivePanelRender: (el) => renderObjectivePanel(el),
    onObjectiveStateSubscribe: (cb) => subscribeObjective(cb),
    simulateRequest: runSimulation,
    cr3bpInitialConditionRequest: (payload) => fetchCr3bpInitialCondition({ ...payload, session_id: sessionId }),
    onFrameBodyOptionsChange: (bodyNames) => {
      const fc = services.tryGet("frame");
      if (!fc) return;
      fc.setAvailableBodyNames(bodyNames);
      fc.populateFrameBodySelect();
    },
    onRunComplete: async ({ result, context }) => {
      const isCr3bpRun = context?.selectedModel?.id === "cr3bp";
      const isBodyOnlyNbodyRun = context?.selectedModel?.id === "nbody" && !(result?.trajectories?.[0]?.states?.length >= 2);
      if (isCr3bpRun && ctx.form.getFrameType() !== "cr3bp_rotating") {
        ctx.form.setFrameType("cr3bp_rotating");
      } else if (!isCr3bpRun && ctx.form.getFrameType() === "cr3bp_rotating") {
        ctx.form.setFrameType(isBodyOnlyNbodyRun ? "sun_inertial" : "body_inertial");
      }
      if (isCr3bpRun && context?.centralBody) {
        const systemSpec = simulationController.getCr3bpSystemSpec(context.centralBody);
        const primary = systemSpec?.primary;
        if (typeof primary === "string") {
          ctx.form.setFrameBody(primary);
        }
      }
      const fc = services.tryGet("frame");
      if (fc) await fc.handleFrameSelectChange();
      if (isCr3bpRun && librationController.isVisible()) {
        await librationController.showCurrentSystem({ artifactIdForSystem: services.get("artifactLibrary").librationArtifactId });
      }
    },
    onGroundStationCatalogLoaded: (stations) => setGroundStationGeodata(stations),
    onGroundStationsChanged: (stationIds) => syncGroundStationMeshes(stationIds),
    onSimulationError: ({ error }) => {
      const msg = error instanceof Error ? error.message : String(error);
      setMiniStatus(els.workflowArtifactOrbitStatusEl, `Simulation failed: ${msg}`, true);
    },
  });
  setFormController(simulationController);
  services.register("simulation", simulationController);

  const frameController = createFrameControlsController({
    root: document,
    setReferenceFrame,
    bodyColors,
    onFrameApplied: async ({ frameType, referenceBody, result }) => {
      if (frameType !== "cr3bp_rotating") {
        librationController.clearOverlay();
        overlays.clearOrbitOverlay();
        overlays.clearOrbitFamilyOverlay();
        overlays.clearManifoldOverlay();
        await overlays.hidePoincareMapPanel();
        await overlays.hideHeteroclinicMapPanel();
      } else if (librationController.isVisible()) {
        void librationController.showCurrentSystem({ artifactIdForSystem: services.get("artifactLibrary").librationArtifactId }).catch(swallow);
        if (overlays.getOrbitData()?.states?.length) overlays.showOrbitOverlay();
        if (overlays.getOrbitFamilyData()?.trajectories?.length) overlays.showOrbitFamilyOverlay();
        if (overlays.getManifoldData()?.trajectories?.length) overlays.showManifoldOverlay();
        if (overlays.getPoincareData()?.points?.length) await overlays.showPoincareMapPanel();
        if (overlays.getHeteroclinicData()) await overlays.showHeteroclinicMapPanel();
      }
      const prior = getLastResult();
      if (!prior) return;
      const reframedStates = result?.trajectory_states_list;
      const reframedDiagList = result?.reframed_diagnostics;
      const merged = reframedStates?.length > 0 && result.trajectory_times
        ? {
            ...prior,
            trajectories: prior.trajectories.map((t, i) => ({
              ...t,
              states: reframedStates[i] ?? t.states,
              times: result.trajectory_times,
              acceleration_diagnostics: mergeReframedDiagnostics(
                reframedDiagList?.[i], t.acceleration_diagnostics,
              ),
            })),
            ground_tracks: prior.ground_tracks,
            terminator: prior.terminator,
          }
        : { ...prior };

      // Ground tracks / terminator only change when the reference body changes.
      const prevRef = prior._groundTrackRefBody;
      if (referenceBody !== prevRef) {
        const [gtResult, termResult] = await Promise.all([
          fetchGroundTracks(referenceBody),
          fetchTerminator(referenceBody),
        ]);
        merged.ground_tracks = gtResult?.ground_tracks ?? [];
        merged.terminator = termResult?.terminator ?? null;
        merged._groundTrackRefBody = referenceBody;
      }

      setLastResult(merged);
      plotController.renderResults(merged, { frameType, referenceBody });
    },
  });
  services.register("frame", frameController);

  simulationController.bindEvents();
  frameController.bindEvents();

  // Keep the LVLH spacecraft selector in sync with the spacecraft list.
  const syncScNames = () => frameController.setSpacecraftNames(getSpacecraft().map((s) => s.name));
  syncScNames();
  subscribeSpacecraft(syncScNames);

  const workspaceController = setupWorkspaceTabs();
  const workflowController = createWorkflowController({
    elements: { dynType: els.dynTypeEl, modelSelect: els.modelSelectEl },
    getWorkspaceController: () => workspaceController,
  });
  workflowController.selectWorkflow("general");
  services.register("workflow", workflowController);

  await artifactLibraryController.loadArtifactLibrary();
  artifactLibraryController.renderArtifactLibrary();
  void artifactLibraryController.ensureLibrationArtifactsOnLoad();

  const setArtifactDrawerOpen = createArtifactDrawerToggle(els, ctx.state);
  setArtifactDrawerOpen(false);
  if (els.artifactDrawerOpenBtn) els.artifactDrawerOpenBtn.addEventListener("click", () => setArtifactDrawerOpen(!ctx.state.artifactDrawerOpen));

  const workflowPanelController = createWorkflowPanelController({ root: els.workspaceWorkflowWrapEl });
  workflowPanelController.syncInitialState();
  workflowPanelController.bindEvents();
  services.register("workflowPanel", workflowPanelController);

  if (els.artifactDrawerCloseBtn) els.artifactDrawerCloseBtn.addEventListener("click", () => setArtifactDrawerOpen(false));

  artifactLibraryController.bindEvents({
    onClearAll: async () => {
      clearCr3bpOrbit(); clearCr3bpOrbitFamily(); clearCr3bpManifold();
      clearTransferArcs(); clearLibrationPoints();
      overlays.setVisiblePoincareArtifactId(null);
      await overlays.hidePoincareMapPanel();
      await overlays.clearHeteroclinicData();
      refreshOverlayFlagsFromLibrary();
      ctx.updateArtifactStates();
    },
  });

  moveCr3bpSection(els);
  syncWorkflowDrawerSections();

  return { simulationController, frameController, setArtifactDrawerOpen };
}

// ── Phase 5: Event bindings ────────────────────────────────────────────
// Wires all remaining DOM event listeners: model/dyntype change handlers,
// libration buttons, artifact/transfer buttons, form-sync bindings,
// workflow point-click chain, panel toggles, sidebar tabs, and hotkeys.

function bindEventsPhase({
  els, ctx, services,
  allActions, icWorkflow, poincare, lambert, mgadsm,
  librationController, artifactLibraryController, plotController,
  syncCr3bpFrameVisibility, syncWorkflowWithModel, syncWorkflowDrawerSections,
}) {
  els.dynTypeEl.addEventListener("change", syncWorkflowWithModel);
  els.dynTypeEl.addEventListener("change", syncWorkflowDrawerSections);

  document.addEventListener("leibniz:cr3bp-ic-generated", (event) => {
    ctx.state.icGenerated = true;
    const detail = event?.detail;
    if (detail && Number.isFinite(Number(detail.period_nd))) ctx.state.latestIcPeriodNd = Number(detail.period_nd);
    // Reactive state auto-triggers updateArtifactStates via subscribeState
  });

  els.modelSelectEl.addEventListener("change", () => {
    syncCr3bpFrameVisibility();
    syncWorkflowWithModel();
    syncWorkflowDrawerSections();
  });

  if (els.showLibrationBtn) {
    els.showLibrationBtn.addEventListener("click", () => {
      void librationController.showCurrentSystem({ artifactIdForSystem: artifactLibraryController.librationArtifactId }).catch((error) => {
        librationController.setStatus(error instanceof Error ? error.message : String(error), true);
      });
    });
  }
  if (els.clearLibrationBtn) els.clearLibrationBtn.addEventListener("click", () => librationController.clearOverlay());

  // Artifact & transfer button bindings
  bindArtifactButtons(ctx, { ...allActions, runIcGeneration: icWorkflow.runIcGeneration });

  if (els.workflowTransferComputeBtn) {
    els.workflowTransferComputeBtn.addEventListener("click", () => {
      void allActions.computeLambertTransferArtifact().catch(catchToStatus(els.workflowTransferStatusEl));
    });
  }
  if (els.workflowTransferSeedBtn) {
    els.workflowTransferSeedBtn.addEventListener("click", () => {
      void allActions.seedLambertTransferToSimulation({ runAfterSeed: false }).catch(catchToStatus(els.workflowTransferStatusEl));
    });
  }
  if (els.workflowTransferRunBtn) {
    els.workflowTransferRunBtn.addEventListener("click", () => {
      void allActions.seedLambertTransferToSimulation({ runAfterSeed: true }).catch(catchToStatus(els.workflowTransferStatusEl));
    });
  }

  // Form sync bindings
  if (els.cr3bpLibrationPointEl && els.workflowCenterLibrationPointEl && els.workflowOrbitLibrationPointEl) {
    const syncLibrationPoint = () => {
      els.workflowCenterLibrationPointEl.value = els.cr3bpLibrationPointEl.value;
      els.workflowOrbitLibrationPointEl.value = els.cr3bpLibrationPointEl.value;
    };
    els.cr3bpLibrationPointEl.addEventListener("change", syncLibrationPoint);
    syncLibrationPoint();
  }
  if (els.workflowCenterSectionCoordEl) {
    const syncAxes = () => poincare.setPoincareAxisOptions(inferValidAxes(els.workflowCenterSectionCoordEl.value));
    els.workflowCenterSectionCoordEl.addEventListener("change", syncAxes);
    syncAxes();
  }
  if (els.workflowHeteroclinicSectionAxisEl || els.workflowHeteroclinicPlaneCoordXEl || els.workflowHeteroclinicPlaneCoordYEl) {
    const syncSectionPlane = () => syncHeteroCoordsFn(els.workflowHeteroclinicSectionAxisEl, els.workflowHeteroclinicPlaneCoordXEl, els.workflowHeteroclinicPlaneCoordYEl);
    els.workflowHeteroclinicSectionAxisEl?.addEventListener("change", syncSectionPlane);
    els.workflowHeteroclinicPlaneCoordXEl?.addEventListener("change", syncSectionPlane);
    els.workflowHeteroclinicPlaneCoordYEl?.addEventListener("change", syncSectionPlane);
    syncSectionPlane();
  }
  if (els.workflowOrbitFamilyEl) {
    const seedFieldEls = {
      zenith: els.workflowOrbitZenithFieldEl, amplitudeX: els.workflowOrbitAmplitudeXFieldEl,
      amplitudeY: els.workflowOrbitAmplitudeYFieldEl, amplitudeZ: els.workflowOrbitAmplitudeZFieldEl,
      targetJacobi: els.workflowOrbitTargetJacobiFieldEl, targetParameterEl: els.workflowFamilyTargetParameterEl,
      phi: els.workflowOrbitPhiFieldEl, psi: els.workflowOrbitPsiFieldEl,
    };
    els.workflowOrbitFamilyEl.addEventListener("change", () => {
      syncFamilyAxisFn(els.workflowOrbitFamilyEl, els.workflowFamilyTargetParameterEl);
      syncSeedVisibilityFn(els.workflowOrbitFamilyEl, seedFieldEls);
    });
    els.workflowFamilyTargetParameterEl?.addEventListener("change", () => syncSeedVisibilityFn(els.workflowOrbitFamilyEl, seedFieldEls));
    syncFamilyAxisFn(els.workflowOrbitFamilyEl, els.workflowFamilyTargetParameterEl);
    syncSeedVisibilityFn(els.workflowOrbitFamilyEl, seedFieldEls);
  }

  setupPanelToggle();
  setupSidebarTabs();
  // Chain of responsibility — each handler returns true if it consumed the click
  const workflowPointClickHandlers = [
    (point) => lambert.actions.onWorkflowPointClick(point),
    (point) => mgadsm.actions.onWorkflowPointClick(point),
    (point) => icWorkflow.onWorkflowMapPointClick(point),
  ];
  plotController.bindWorkflowPointClick((point) => {
    void (async () => {
      for (const handler of workflowPointClickHandlers) {
        if (await handler(point)) return;
      }
    })();
  });
  setupGlobalHotkeys();
}

// ── initApp ────────────────────────────────────────────────────────────

export async function initApp(options = {}) {
  const { loading = null } = options;
  const sessionId = (globalThis.crypto && typeof globalThis.crypto.randomUUID === "function")
    ? globalThis.crypto.randomUUID()
    : `wf-${Date.now().toString(36)}-${Math.random().toString(36).slice(2, 10)}`;
  const startup = createStartupProgressReporter(loading);

  // Phase 1: Scene & DOM
  const { els, logger, backgroundPreloadPromise, plotAssetPreloadPromise } = await initScenePhase(startup);

  // Phase 2: Services
  const {
    services, ctx,
    librationController, plotController, overlays, artifactLibraryController,
    refreshOverlayFlagsFromLibrary, _deferred,
  } = initServicesPhase({ sessionId, els, logger, startup });

  // Phase 3: Workflows
  const {
    allActions, icWorkflow,
    poincare, lambert, mgadsm, tisserand, mga,
    syncCr3bpFrameVisibility, syncWorkflowWithModel, syncWorkflowDrawerSections,
  } = initWorkflowPhase({ ctx, _deferred });

  // Phase 4: Controllers
  const { simulationController, frameController } = await initControllersPhase({
    sessionId, els, ctx, services,
    librationController, plotController, overlays, artifactLibraryController,
    refreshOverlayFlagsFromLibrary,
    syncCr3bpFrameVisibility, syncWorkflowWithModel, syncWorkflowDrawerSections,
  });

  // Phase 5: Event bindings
  bindEventsPhase({
    els, ctx, services,
    allActions, icWorkflow, poincare, lambert, mgadsm,
    librationController, artifactLibraryController, plotController,
    syncCr3bpFrameVisibility, syncWorkflowWithModel, syncWorkflowDrawerSections,
  });

  // Phase 6: Load remote data
  await loadStartupCatalogs({
    startup, ctx, els,
    simulationController, frameController,
    tisserand, mga, mgadsm, lambert,
    syncCr3bpFrameVisibility, syncWorkflowWithModel, syncWorkflowDrawerSections,
    backgroundPreloadPromise, plotAssetPreloadPromise,
  });
}
