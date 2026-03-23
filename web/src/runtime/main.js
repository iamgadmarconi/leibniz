/**
 * main.js  —  Thin re-export facade
 *
 * Creates the shared scene context, initialises each sub-module, and
 * re-exports every public symbol so that existing consumers
 * (bootstrap.js, ui-setup.js, hotkeys.js, etc.) continue to work
 * without any import-path changes.
 */

import { setGroundStationGeodata } from "./scene/bodies.js";
import { createSceneContext, eclipticToScene, SCENE_SCALE } from "./scene-context.js";
import { initOverlays } from "./overlay-scene.js";
import { initCoverageOverlay } from "./coverage-overlay.js";
import { initSensorView, setSensorViewPlotConfig } from "./scene/sensor-view.js";
import { initBodyManager } from "./body-manager.js";
import { initFrameManager } from "./frame-manager.js";
import { initSimulationHandler } from "./simulation-handler.js";
import { initSceneLifecycle } from "./scene-lifecycle.js";
import { CR3BP_SYSTEMS } from "../app/constants.js";
import { getManeuvers, subscribe as subscribeManeuvers } from "../app/maneuver-state.js";
import { getSpacecraft } from "../app/spacecraft-state.js";
import { isAsteroidBodyId, isGroundStationId, isCometBodyId } from "../features/simulation-form/body-systems.js";

/** Return maneuvers belonging to a given spacecraft-state id. */
function getManeuversForScId(scId) {
  return getManeuvers().filter((m) => m.spacecraft_id === scId);
}

/** Map spacecraft name → spacecraft-state id. */
function scIdByName(name) {
  const sc = getSpacecraft().find((s) => s.name === name);
  return sc?.id ?? null;
}

// ── Shared mutable state bag ────────────────────────────────────────────────
const sctx = createSceneContext();

// ── Initialise sub-modules (order matters: later modules depend on earlier) ─
const bodyManager = initBodyManager(sctx, { cr3bpSystems: CR3BP_SYSTEMS });

const overlays = initOverlays(sctx, {
  upsertFocusOption: bodyManager.upsertFocusOption,
  removeFocusOption: bodyManager.removeFocusOption,
});

const frameManager = initFrameManager(sctx, {
  bodyManager, getManeuversForScId, subscribeManeuvers,
});

const simulationHandler = initSimulationHandler(sctx, {
  bodyManager,
  getManeuversForScId,
  scIdByName,
  bodyClassifiers: { isAsteroidBodyId, isGroundStationId, isCometBodyId },
});

const coverageOverlay = initCoverageOverlay(sctx, { bodyManager });

const sensorView = initSensorView(sctx, bodyManager);

const sceneLifecycle = initSceneLifecycle(sctx, { bodyManager, frameManager, coverageOverlay, sensorView });

// ── Re-exports ──────────────────────────────────────────────────────────────

// scene-context
export { eclipticToScene, SCENE_SCALE };

// scene/bodies.js pass-through
export { setGroundStationGeodata };

// body-manager
export const setSceneBodyCatalog = bodyManager.setSceneBodyCatalog;
export const syncGroundStationMeshes = bodyManager.syncGroundStationMeshes;
export function focusOnBody(bodyName) {
  return bodyManager.focusOnBody(bodyName, overlays);
}

// overlay-scene
export const clearLibrationPoints = overlays.clearLibrationPoints;
export const setLibrationPoints = overlays.setLibrationPoints;
export const setCr3bpManifold = overlays.setCr3bpManifold;
export const clearCr3bpManifold = overlays.clearCr3bpManifold;
export const clearCr3bpManifoldOverlay = overlays.clearCr3bpManifoldOverlay;
export const setCr3bpOrbit = overlays.setCr3bpOrbit;
export const clearCr3bpOrbit = overlays.clearCr3bpOrbit;
export const clearCr3bpOrbitOverlay = overlays.clearCr3bpOrbitOverlay;
export const setCr3bpOrbitFamily = overlays.setCr3bpOrbitFamily;
export const clearCr3bpOrbitFamily = overlays.clearCr3bpOrbitFamily;
export const clearCr3bpOrbitFamilyOverlay = overlays.clearCr3bpOrbitFamilyOverlay;
export const setTransferArc = overlays.setTransferArc;
export const clearTransferArcs = overlays.clearTransferArcs;
export const clearTransferArcOverlay = overlays.clearTransferArcOverlay;
export const setMgadsmTrajectoryArc = overlays.setMgadsmTrajectoryArc;

// coverage-overlay
export const setCoverageFootprintData = coverageOverlay.setCoverageFootprintData;
export const setCoverageFootprintVisible = coverageOverlay.setCoverageFootprintVisible;
export const setCoverageHeatmapData = coverageOverlay.setCoverageHeatmapData;
export const setCoverageHeatmapMetric = coverageOverlay.setCoverageHeatmapMetric;
export const setCoverageHeatmapVisible = coverageOverlay.setCoverageHeatmapVisible;
export const getCoverageHeatmapLegend = coverageOverlay.getCoverageHeatmapLegend;

// sensor view (second viewport in Sensor tab)
export { setSensorViewPlotConfig };

// frame-manager
export const setReferenceFrame = frameManager.setReferenceFrame;

// simulation-handler
export const handleSimulationResult = simulationHandler.handleSimulationResult;
export const previewBodyEphemeris = simulationHandler.previewBodyEphemeris;
export const loadInitialView = simulationHandler.loadInitialView;

// scene-lifecycle
export const initScene = sceneLifecycle.initScene;
export const setAnimationTime = sceneLifecycle.setAnimationTime;
export const setAnimationPlaying = sceneLifecycle.setAnimationPlaying;
export const setAnimationSpeed = sceneLifecycle.setAnimationSpeed;
export const setScrubberCallback = sceneLifecycle.setScrubberCallback;
export const hasTrajectory = sceneLifecycle.hasTrajectory;
export const getHUD = sceneLifecycle.getHUD;
