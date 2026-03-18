/**
 * scene-context.js
 *
 * Shared mutable state bag for the runtime scene modules.
 * Also exports the coordinate-system constant and conversion helper.
 */

export const SCENE_SCALE = 1e-6;

export function eclipticToScene(x, y, z, scale) {
  return [x * scale, z * scale, -y * scale];
}

const J2000_UNIX_MS = Date.UTC(2000, 0, 1, 12, 0, 0);

export function approxEpochToET(epoch) {
  if (!epoch) return 0;
  const ms = new Date(epoch).getTime();
  if (Number.isNaN(ms)) return 0;
  return (ms - J2000_UNIX_MS) / 1000;
}

export function createSceneContext() {
  return {
    renderer: null,
    scene: null,
    camera: null,
    sunLight: null,
    cameraController: null,
    hud: null,
    trajectoryRenderer: null,
    bodyMeshes: {},
    orbitLines: {},
    bodyCatalog: {},
    animTime: 0,
    animTimes: null,
    animPlaying: false,
    animSpeed: 1,
    lastFrameTimestampMs: null,
    bodyEphemerisData: null,
    scStates: null,
    epochStr: "",
    // Approximate ET (seconds past J2000) that corresponds to animTime = 0.
    // When animTimes are absolute ET values (preview mode) this is 0;
    // when they are offsets from the simulation epoch this is the epoch's ET.
    animEpochET: 0,
    onScrubberUpdate: null,
    sceneInitialized: false,
    sceneInitPromise: null,
    frameVectorsData: null,
    frameReferenceBody: null,
    vectorsOverlay: null,
    lastResolvedEpochs: null,
  };
}
