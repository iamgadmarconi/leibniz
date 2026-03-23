/**
 * Second viewport: renders the main scene from the sensor boresight (LVLH, matching
 * native coverage/footprint.rs) for the selected spacecraft and instrument.
 */

import { MathUtils, PerspectiveCamera, Vector3, WebGLRenderer } from "three";
import { SCENE_SCALE } from "../scene-context.js";

const _posRel = new Vector3();
const _scVel = new Vector3();
const _velRel = new Vector3();
const _bodyVelScene = new Vector3();
const _rHat = new Vector3();
const _sHat = new Vector3();
const _wHat = new Vector3();
const _bLvlh = new Vector3();
const _worldDir = new Vector3();
const _bodyScene = new Vector3();
const _lookTarget = new Vector3();

/** @type {import("three").WebGLRenderer | null} */
let renderer = null;
/** @type {import("three").PerspectiveCamera | null} */
let camera = null;

let plotConfig = {
  enabled: false,
  /** @type {HTMLCanvasElement | null} */
  canvas: null,
  trajectoryIndex: 0,
  referenceBodyId: "earth",
  /** @type {Record<string, unknown> | null} */
  instrumentConfig: null,
};

export function setSensorViewPlotConfig(partial) {
  Object.assign(plotConfig, partial);
}

function pointingRotationMatrix(pointing, rollDeg, pitchDeg) {
  if (pointing !== "off-nadir") {
    return [
      [1, 0, 0],
      [0, 1, 0],
      [0, 0, 1],
    ];
  }
  const roll = MathUtils.degToRad(rollDeg ?? 0);
  const pitch = MathUtils.degToRad(pitchDeg ?? 0);
  const sr = Math.sin(roll);
  const cr = Math.cos(roll);
  const sp = Math.sin(pitch);
  const cp = Math.cos(pitch);
  return [
    [cp * cr, -sp, cp * sr],
    [sp * cr, cp, sp * sr],
    [-sr, 0, cr],
  ];
}

/** mul_mat3_vec3(rot, [-1,0,0]) — boresight in LVLH (Rust coverage/footprint.rs). */
function boresightLvlh(pointing, rollDeg, pitchDeg) {
  const rot = pointingRotationMatrix(pointing, rollDeg, pitchDeg);
  return _bLvlh.set(-rot[0][0], -rot[1][0], -rot[2][0]);
}

function rswBasis(posRel, velRel, rHat, sHat, wHat) {
  const rMag = posRel.length();
  if (rMag < 1e-30 || !Number.isFinite(rMag)) {
    rHat.set(1, 0, 0);
    sHat.set(0, 1, 0);
    wHat.set(0, 0, 1);
    return;
  }
  rHat.copy(posRel).multiplyScalar(1 / rMag);
  wHat.copy(posRel).cross(velRel);
  const hMag = wHat.length();
  if (hMag < 1e-30 || !Number.isFinite(hMag)) {
    wHat.set(0, 0, 1);
    sHat.crossVectors(wHat, rHat).normalize();
    return;
  }
  wHat.multiplyScalar(1 / hMag);
  sHat.crossVectors(wHat, rHat).normalize();
}

function eclipticVelToScene(vx, vy, vz, scale, out) {
  return out.set(vx * scale, vz * scale, -vy * scale);
}

function applyInstrumentFov(cam, cfg, canvas) {
  const w = Math.max(1, canvas.clientWidth);
  const h = Math.max(1, canvas.clientHeight);
  cam.aspect = w / h;
  const fovType = cfg.fov_type || "circular";
  if (fovType === "circular") {
    const half = cfg.half_angle_deg ?? 30;
    cam.fov = Math.min(2 * half, 120);
    return;
  }
  const cross = cfg.cross_track_deg ?? 10;
  const along = cfg.along_track_deg ?? 20;
  cam.fov = Math.min(2 * Math.max(cross, along), 120);
}

/**
 * @param {*} sctx
 * @param {*} bodyManager
 */
export function initSensorView(sctx, bodyManager) {
  function ensureRenderer(canvas) {
    if (renderer && renderer.domElement === canvas) return;
    if (renderer) {
      renderer.dispose();
      renderer = null;
    }
    renderer = new WebGLRenderer({ canvas, antialias: true, alpha: false });
    renderer.setPixelRatio(Math.min(typeof window !== "undefined" ? window.devicePixelRatio : 1, 2));
    if (sctx.renderer?.outputColorSpace) {
      renderer.outputColorSpace = sctx.renderer.outputColorSpace;
    }
    camera = new PerspectiveCamera(40, 16 / 9, 0.0001, 200000);
  }

  function resizeToCanvas(canvas) {
    if (!renderer || !camera) return;
    const w = Math.max(1, canvas.clientWidth);
    const h = Math.max(1, canvas.clientHeight);
    if (renderer.domElement.width !== w || renderer.domElement.height !== h) {
      renderer.setSize(w, h, false);
    }
  }

  function render() {
    if (!plotConfig.enabled || !plotConfig.canvas || !plotConfig.instrumentConfig) return;
    if (!sctx.scene || !sctx.trajectoryRenderers?.length) return;

    const trIdx = plotConfig.trajectoryIndex;
    const tr = sctx.trajectoryRenderers[trIdx];
    if (!tr?.marker) return;

    const bodyId = plotConfig.referenceBodyId || "earth";
    const bodyPosArr = bodyManager.interpolateBodyPosition(bodyId, sctx.animTime);
    if (!bodyPosArr) return;

    const times = tr.times;
    const positions = tr.positions;
    if (!times?.length || !positions?.length) return;

    const t = sctx.animTime;
    const scPos = tr.marker.position;
    _bodyScene.set(bodyPosArr[0], bodyPosArr[1], bodyPosArr[2]);
    _posRel.copy(scPos).sub(_bodyScene);

    let lo = 0;
    let hi = times.length - 1;
    if (t <= times[0]) {
      lo = 0;
      hi = Math.min(1, times.length - 1);
    } else if (t >= times[times.length - 1]) {
      lo = Math.max(0, times.length - 2);
      hi = times.length - 1;
    } else {
      lo = 0;
      hi = times.length - 1;
      while (hi - lo > 1) {
        const mid = (lo + hi) >> 1;
        if (times[mid] <= t) lo = mid;
        else hi = mid;
      }
    }
    const a = positions[lo];
    const b = positions[hi];
    const dt = times[hi] - times[lo];
    const vx = dt > 0 ? (b[0] - a[0]) / dt : 0;
    const vy = dt > 0 ? (b[1] - a[1]) / dt : 0;
    const vz = dt > 0 ? (b[2] - a[2]) / dt : 0;
    _scVel.set(vx, vy, vz);

    const eph = bodyManager.interpolateBodyEclipticState(bodyId, sctx.animTime);
    if (eph) {
      eclipticVelToScene(eph.vel[0], eph.vel[1], eph.vel[2], SCENE_SCALE, _bodyVelScene);
    } else {
      _bodyVelScene.set(0, 0, 0);
    }
    _velRel.copy(_scVel).sub(_bodyVelScene);

    rswBasis(_posRel, _velRel, _rHat, _sHat, _wHat);

    const cfg = plotConfig.instrumentConfig;
    const pointing = cfg.pointing === "off-nadir" ? "off-nadir" : "nadir";
    boresightLvlh(pointing, cfg.roll_deg ?? 0, cfg.pitch_deg ?? 0);

    _worldDir.set(0, 0, 0);
    _worldDir.addScaledVector(_rHat, _bLvlh.x);
    _worldDir.addScaledVector(_sHat, _bLvlh.y);
    _worldDir.addScaledVector(_wHat, _bLvlh.z);
    if (_worldDir.lengthSq() < 1e-30) return;
    _worldDir.normalize();

    const canvas = plotConfig.canvas;
    ensureRenderer(canvas);
    resizeToCanvas(canvas);

    applyInstrumentFov(camera, cfg, canvas);
    camera.updateProjectionMatrix();

    camera.position.copy(scPos);
    camera.up.copy(_wHat);
    _lookTarget.copy(scPos).add(_worldDir);
    camera.lookAt(_lookTarget);

    const prevVis = tr.marker.visible;
    tr.marker.visible = false;
    renderer.render(sctx.scene, camera);
    tr.marker.visible = prevVis;
  }

  return { render };
}
