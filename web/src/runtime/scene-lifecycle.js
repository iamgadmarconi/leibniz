/**
 * scene-lifecycle.js
 *
 * Scene initialisation, the render/animation loop, and animation-state
 * accessors (play/pause, speed, scrubber, time).
 */

import { Raycaster, Vector2 } from "three";
import { fetchBodies } from "../data/api-client.js";
import { createScene, resizeRenderer } from "./scene/scene.js";
import { CameraController } from "./scene/camera.js";
import { updateOrbitTrails } from "./scene/orbits.js";
import { HUD } from "./scene/hud.js";
import { createFrameVectorsOverlay } from "./scene/vectors.js";
import { eclipticToScene, SCENE_SCALE } from "./scene-context.js";

const MAX_FRAME_DELTA_SEC = 0.25;

function queryFrameAxesToggle() {
  return document.getElementById("frameAxesToggle")
    || document.querySelector('[data-role="frameAxesToggle"]');
}

function queryFocusSelect() {
  return document.getElementById("focusSelect")
    || document.querySelector('[data-role="focusSelect"]');
}

export function initSceneLifecycle(sctx, { bodyManager, frameManager, coverageOverlay }) {

  // ── Animation-state accessors ─────────────────────────────────────

  function setAnimationTime(t) {
    sctx.animTime = t;
    bodyManager.refreshSceneForCurrentTime();
    if (coverageOverlay) coverageOverlay.updateFootprintTime(t);
  }

  function setAnimationPlaying(playing) {
    sctx.animPlaying = playing;
    sctx.lastFrameTimestampMs = null;
  }

  function setAnimationSpeed(speed) {
    sctx.animSpeed = speed;
  }

  function setScrubberCallback(cb) {
    sctx.onScrubberUpdate = cb;
  }

  function hasTrajectory() {
    return sctx.trajectoryRenderers.some((tr) => tr.marker != null);
  }

  function getHUD() {
    return sctx.hud;
  }

  // ── Render loop helpers ───────────────────────────────────────────

  function advanceAnimation(frameDeltaSec) {
    if (!(sctx.animPlaying && sctx.animTimes && sctx.animTimes.length > 1)) return;

    const startTime = sctx.animTimes[0];
    const endTime = sctx.animTimes[sctx.animTimes.length - 1];
    const span = endTime - startTime;
    if (span > 0 && frameDeltaSec > 0) {
      sctx.animTime += frameDeltaSec * sctx.animSpeed;
      if (sctx.animTime > endTime) {
        sctx.animTime = startTime + ((sctx.animTime - startTime) % span);
      }
    }

    for (const tr of sctx.trajectoryRenderers) tr.setTime(sctx.animTime);

    for (const [id, mesh] of Object.entries(sctx.bodyMeshes)) {
      if (mesh.userData.isStation) continue;
      const pos = bodyManager.interpolateBodyPosition(id, sctx.animTime);
      if (pos) mesh.position.set(pos[0], pos[1], pos[2]);
    }
    bodyManager.positionStationsOnSurface();

    updateOrbitTrails(sctx.orbitLines, bodyManager.getTimeFraction(sctx.animTime));

    if (sctx.onScrubberUpdate) sctx.onScrubberUpdate(sctx.animTime);
  }

  function findSpacecraftMarker(focusId) {
    for (const tr of sctx.trajectoryRenderers) {
      if (tr.marker?.userData.bodyId === focusId) return tr.marker;
    }
    return null;
  }

  function updateCameraTracking() {
    if (!sctx.cameraController.currentFocus) return;

    const marker = findSpacecraftMarker(sctx.cameraController.currentFocus);
    if (marker) {
      sctx.cameraController.trackBody(marker.position);
    } else {
      const focusMesh = sctx.bodyMeshes[sctx.cameraController.currentFocus];
      if (focusMesh) {
        sctx.cameraController.trackBody(focusMesh.position);
      }
    }
  }

  function buildHudData() {
    const bodyPositions = {};
    for (const [id, mesh] of Object.entries(sctx.bodyMeshes)) {
      bodyPositions[id] = mesh.position;
    }
    sctx.hud.updateLabels(bodyPositions, sctx.camera, sctx.renderer, { getDisplayName: bodyManager.getBodyDisplayName });

    const hudData = {
      epoch: sctx.epochStr,
      elapsed: sctx.animTimes ? sctx.animTime - sctx.animTimes[0] : 0,
      focusedBody: bodyManager.getBodyDisplayName(sctx.cameraController.currentFocus) || "\u2014",
      bodyDistances: {},
    };

    if (sctx.cameraController.currentFocus) {
      const focusMesh = sctx.bodyMeshes[sctx.cameraController.currentFocus];
      if (focusMesh) {
        hudData.bodyDistances.sun = focusMesh.position.length() / SCENE_SCALE;
        const primaryMarker = sctx.trajectoryRenderers[0]?.marker;
        if (primaryMarker) {
          hudData.bodyDistances._spacecraft =
            focusMesh.position.distanceTo(primaryMarker.position) / SCENE_SCALE;
        }
      }
    }

    const scState = bodyManager.interpolateSpacecraftState(sctx.animTime);
    if (scState && scState.length >= 6) {
      let relPos = [scState[0], scState[1], scState[2]];
      let relVel = [scState[3], scState[4], scState[5]];

      const focusedId = sctx.cameraController.currentFocus;
      if (focusedId && !findSpacecraftMarker(focusedId)) {
        const bodyState = bodyManager.interpolateBodyEclipticState(focusedId, sctx.animTime);
        if (bodyState) {
          relPos = [relPos[0] - bodyState.pos[0], relPos[1] - bodyState.pos[1], relPos[2] - bodyState.pos[2]];
          relVel = [relVel[0] - bodyState.vel[0], relVel[1] - bodyState.vel[1], relVel[2] - bodyState.vel[2]];
        }
      }

      hudData.scPosition = relPos;
      hudData.scVelocity = relVel;
    }

    return hudData;
  }

  function updateVectorsOverlay() {
    if (!sctx.vectorsOverlay) return;

    // Query each frame: #frameAxesToggle is not in the document when this module loads
    // (runtime/main.js imports run before renderAppShell mounts main-scene.html).
    const axesVisible = queryFrameAxesToggle()?.checked ?? false;
    sctx.vectorsOverlay.update(
      sctx.animTime,
      axesVisible ? sctx.frameVectorsData : null,
      sctx.animTimes,
      sctx.scStates,
      sctx.bodyMeshes ? Object.fromEntries(
        Object.entries(sctx.bodyMeshes).map(([id, m]) => [id, m.position])
      ) : {},
      sctx.frameReferenceBody,
      (id) => bodyManager.getBodyRadiusKm(id),
      SCENE_SCALE,
    );
  }

  // ── Render loop ───────────────────────────────────────────────────

  function renderLoop(frameTimestampMs = 0) {
    requestAnimationFrame(renderLoop);

    const container = sctx.renderer.domElement.parentElement;
    resizeRenderer(sctx.renderer, sctx.camera, container);

    const frameDeltaSec = sctx.lastFrameTimestampMs == null
      ? 0
      : Math.min(Math.max((frameTimestampMs - sctx.lastFrameTimestampMs) / 1000, 0), MAX_FRAME_DELTA_SEC);
    sctx.lastFrameTimestampMs = frameTimestampMs;

    advanceAnimation(frameDeltaSec);
    if (coverageOverlay) coverageOverlay.updateFootprintTime(sctx.animTime);
    updateCameraTracking();
    sctx.cameraController.update();

    bodyManager.updateBodyRotations();

    const earthMesh = sctx.bodyMeshes["earth"];
    if (earthMesh?.userData.earthLOD) {
      earthMesh.userData.earthLOD.update(sctx.camera, earthMesh.matrixWorld);
    }

    bodyManager.enforceMinPixelSize();

    sctx.hud.update(buildHudData());
    updateVectorsOverlay();

    sctx.renderer.render(sctx.scene, sctx.camera);
  }

  // ── Scene initialisation ──────────────────────────────────────────

  async function initializeScene(root = document) {
    if (sctx.sceneInitialized) return true;

    const canvas = root.getElementById("solarCanvas");
    if (!canvas) return false;

    const sceneData = createScene(canvas);
    sctx.renderer = sceneData.renderer;
    sctx.scene = sceneData.scene;
    sctx.camera = sceneData.camera;
    sctx.sunLight = sceneData.sunLight;

    sctx.cameraController = new CameraController(sctx.camera, sctx.renderer.domElement, sctx.scene, {
      onFocusChange(bodyId) {
        const sel = queryFocusSelect();
        if (!sel) return;
        if (bodyId && sel.querySelector(`option[value="${bodyId}"]`)) {
          sel.value = bodyId;
        } else if (!bodyId) {
          sel.value = "";
        }
      },
    });

    const container = canvas.parentElement;
    container.style.position = "relative";
    sctx.hud = new HUD(container);

    // trajectoryRenderers starts empty — populated per simulation

    sctx.vectorsOverlay = createFrameVectorsOverlay(eclipticToScene, SCENE_SCALE);
    sctx.scene.add(sctx.vectorsOverlay.group);

    const raycaster = new Raycaster();
    const mouse = new Vector2();

    sctx.renderer.domElement.addEventListener("dblclick", (event) => {
      const rect = sctx.renderer.domElement.getBoundingClientRect();
      mouse.x = ((event.clientX - rect.left) / rect.width) * 2 - 1;
      mouse.y = -((event.clientY - rect.top) / rect.height) * 2 + 1;
      raycaster.setFromCamera(mouse, sctx.camera);

      const targets = Object.values(sctx.bodyMeshes);
      for (const tr of sctx.trajectoryRenderers) {
        if (tr.marker) targets.push(tr.marker);
      }
      const hits = raycaster.intersectObjects(targets, true);
      if (hits.length > 0) {
        let obj = hits[0].object;
        while (obj && !obj.userData.bodyId && obj.parent) obj = obj.parent;
        const bodyId = obj?.userData?.bodyId || "spacecraft";
        const radius = (obj?.userData?.radiusKm || 100) * SCENE_SCALE;
        sctx.cameraController.focusBody(bodyId, obj.position, radius);
      }
    });

    try {
      const bodies = await fetchBodies();
      bodyManager.setSceneBodyCatalog(bodies);
    } catch {
      // bodies endpoint may not be available yet
    }

    frameManager.subscribeBurnMarkers();

    sctx.sceneInitialized = true;
    requestAnimationFrame(renderLoop);
    return true;
  }

  function initScene(root = document) {
    if (sctx.sceneInitialized) {
      return Promise.resolve(true);
    }

    if (!sctx.sceneInitPromise) {
      sctx.sceneInitPromise = initializeScene(root).catch((error) => {
        sctx.sceneInitPromise = null;
        throw error;
      });
    }

    return sctx.sceneInitPromise.then((initialized) => {
      if (!initialized) {
        sctx.sceneInitPromise = null;
      }
      return initialized;
    });
  }

  return {
    initScene,
    setAnimationTime,
    setAnimationPlaying,
    setAnimationSpeed,
    setScrubberCallback,
    hasTrajectory,
    getHUD,
  };
}
