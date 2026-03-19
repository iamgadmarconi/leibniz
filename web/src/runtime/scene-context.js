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

/**
 * Create the shared scene context with typed accessor methods.
 *
 * Raw field access (`sctx.animTime`, `sctx.bodyMeshes`, etc.) is still
 * supported for backward-compatibility with the render loop and other
 * hot-path code.  The facade methods below provide validated, intention-
 * revealing writes for the primary mutation paths.
 */
export function createSceneContext() {
  const sctx = {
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

    // ── Facade methods ─────────────────────────────────────────────

    /** Set animation timeline state in one call (prevents partial updates). */
    setAnimationState({ time, times, playing, speed, epochET, epochStr: epoch }) {
      if (time !== undefined) sctx.animTime = time;
      if (times !== undefined) sctx.animTimes = times;
      if (playing !== undefined) sctx.animPlaying = playing;
      if (speed !== undefined) sctx.animSpeed = speed;
      if (epochET !== undefined) sctx.animEpochET = epochET;
      if (epoch !== undefined) sctx.epochStr = epoch;
      sctx.lastFrameTimestampMs = null;
    },

    /** Set trajectory data (spacecraft states + times). */
    setTrajectoryData(states, times) {
      sctx.scStates = Array.isArray(states) && states.length > 0 ? states : null;
      if (Array.isArray(times) && times.length > 0) {
        sctx.animTimes = times;
        sctx.animTime = times[0];
      }
    },

    /** Set reference frame context. */
    setFrameContext(vectorsData, referenceBody) {
      sctx.frameVectorsData = vectorsData ?? null;
      sctx.frameReferenceBody = referenceBody ?? null;
    },

    /** Store resolved maneuver epochs from the most recent simulation. */
    setResolvedEpochs(epochs) {
      sctx.lastResolvedEpochs = epochs ?? null;
    },
  };

  return sctx;
}
