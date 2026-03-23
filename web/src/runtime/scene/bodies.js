import { Box3, BufferAttribute, CanvasTexture, ClampToEdgeWrapping, Color, ConeGeometry, CylinderGeometry, DoubleSide, FrontSide, Group, MathUtils, Mesh, MeshBasicMaterial, MeshPhongMaterial, MeshStandardMaterial, NoColorSpace, RepeatWrapping, RingGeometry, SphereGeometry, SRGBColorSpace, Texture, TextureLoader, Vector3 } from "three";
import { OBJLoader } from "three/examples/jsm/loaders/OBJLoader.js";
import { createEarthSurfaceMaterial, setupEarthLOD, loadEarthDetailTextures, loadMoonDetailTextures } from "./earth-renderer.js";
import { swallow } from "../../app/errors.js";

export const MIN_PIXEL_SIZE = 6;

/** Base path for asteroid OBJ and spin.txt assets (per-asteroid folders: {base}/{number}/{number}.obj, {base}/{number}/spin.txt). */
export const ASTEROID_ASSETS_BASE = "assets/asteroids";

/** Base path for comet OBJ and texture assets (per-comet folders: {base}/{key}/{key}.obj, {base}/{key}/{key}.jpg). */
export const COMET_ASSETS_BASE = "assets/comets";

/** Comet keys that have model/texture assets under assets/comets/{key}/. */
const COMET_ASSET_KEYS = ["67p", "halley", "tempel1", "wild2"];

/** Bodies with custom OBJ models (path relative to project root). */
export const BODY_MODELS = {
  // Moon uses the shared sphere + equirectangular moon.jpg so the map aligns with IAU spin.
  // Triplanar texturing on the OBJ does not match a globe texture.
  phobos: "assets/mars/satellites/phobos.obj",
  deimos: "assets/mars/satellites/deimos.obj",
  io: "assets/jupiter/satellites/io.obj",
  amalthea: "assets/jupiter/satellites/amalthea.obj",
  thebe: "assets/jupiter/satellites/thebe.obj",
  mimas: "assets/saturn/satellites/mimas.obj",
  enceladus: "assets/saturn/satellites/enceladus.obj",
  tethys: "assets/saturn/satellites/tethys.obj",
  dione: "assets/saturn/satellites/dione.obj",
  rhea: "assets/saturn/satellites/rhea.obj",
  hyperion: "assets/saturn/satellites/hyperion.obj",
  iapetus: "assets/saturn/satellites/iapetus.obj",
  phoebe: "assets/saturn/satellites/phoebe.obj",
  pan: "assets/saturn/satellites/pan.obj",
  helene: "assets/saturn/satellites/helene.obj",
  larissa: "assets/neptune/satellites/larissa.obj",
  proteus: "assets/neptune/satellites/proteus.obj",
};

export const BODY_DEFAULTS = {
  sun: { texture: "assets/sun/sun.jpg", baseColor: [253, 184, 19], accent: [255, 120, 0], emissive: true, style: "star", obliquity: 7.25, rotationPeriod: 25.05, primeMeridianDeg: 84.176, poleRA: 286.13 },
  mercury: { texture: "assets/mercury/mercury.jpg", baseColor: [140, 126, 108], accent: [90, 80, 70], emissive: false, style: "cratered", obliquity: 0.034, rotationPeriod: 58.646, primeMeridianDeg: 329.5469, poleRA: 281.0103 },
  venus: { texture: "assets/venus/venus_surface.jpg", atmosphereTexture: "assets/venus/venus_atmosphere.jpg", atmosphereOpacity: 0.55, baseColor: [232, 205, 160], accent: [200, 170, 120], emissive: false, style: "banded", obliquity: 177.36, rotationPeriod: 243.023, primeMeridianDeg: 160.20, poleRA: 272.76 },
  earth: {
    texture: "assets/earth/earth_daymap.jpg",
    normalTexture: "assets/earth/earth_normal.png",
    specularTexture: "assets/earth/earth_spec.jpg",
    atmosphereTexture: "assets/earth/earth_clouds.jpg",
    atmosphereMode: "clouds",
    atmosphereOpacity: 0.55,
    baseColor: [43, 101, 236],
    accent: [34, 139, 34],
    emissive: false,
    style: "earthlike",
    obliquity: 23.44,
    rotationPeriod: 0.99727,
    primeMeridianDeg: 190.147,
    poleRA: 0.00,
  },
  moon: {
    texture: "assets/earth/satellites/moon.jpg",
    normalTexture: "assets/earth/satellites/moon_normal.png",
    baseColor: [180, 180, 180],
    accent: [120, 120, 120],
    emissive: false,
    style: "cratered",
    obliquity: 6.68,
    rotationPeriod: 27.322,
    primeMeridianDeg: 38.3213,
    poleRA: 269.9949,
  },
  mars: { texture: "assets/mars/mars.jpg", baseColor: [193, 68, 14], accent: [160, 50, 10], emissive: false, style: "banded", obliquity: 25.19, rotationPeriod: 1.02596, primeMeridianDeg: 176.630, poleRA: 317.269 },
  phobos: { texture: "assets/mars/satellites/phobos.jpg", baseColor: [184, 115, 51], accent: [139, 90, 43], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 0.31891 },
  deimos: { texture: "assets/mars/satellites/deimos.jpg", baseColor: [139, 115, 85], accent: [100, 85, 65], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 1.26244 },
  jupiter: { texture: "assets/jupiter/jupiter.jpg", baseColor: [210, 165, 120], accent: [180, 130, 80], emissive: false, style: "banded", obliquity: 3.13, rotationPeriod: 0.41354, primeMeridianDeg: 284.95, poleRA: 268.057 },
  io: { texture: "assets/jupiter/satellites/io.jpg", baseColor: [244, 208, 63], accent: [200, 160, 40], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 1.76914 },
  europa: { texture: "assets/jupiter/satellites/europa.jpg", baseColor: [245, 245, 220], accent: [220, 220, 180], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 3.55118 },
  ganymede: { texture: "assets/jupiter/satellites/ganymede.jpg", baseColor: [192, 192, 192], accent: [140, 140, 140], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 7.15455 },
  callisto: { texture: "assets/jupiter/satellites/callisto.jpg", baseColor: [74, 74, 74], accent: [50, 50, 50], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 16.68902 },
  amalthea: { texture: "assets/jupiter/satellites/amalthea.jpg", baseColor: [205, 133, 63], accent: [160, 100, 50], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 0.49818 },
  himalia: { texture: "assets/jupiter/satellites/himalia.jpg", baseColor: [139, 115, 85], accent: [100, 85, 65], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 0.324 },
  thebe: { texture: "assets/jupiter/satellites/thebe.jpg", baseColor: [160, 82, 45], accent: [120, 60, 30], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 0.6745 },
  adrastea: { texture: "assets/jupiter/satellites/adrastea.jpg", baseColor: [139, 90, 43], accent: [100, 65, 30], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 0.29826 },
  metis: { texture: "assets/jupiter/satellites/metis.jpg", baseColor: [210, 105, 30], accent: [160, 80, 25], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 0.29478 },
  saturn: {
    texture: "assets/saturn/saturn.jpg",
    ringTexture: "assets/saturn/saturn_ring_alpha.png",
    ringInnerRadiusKm: 66900,
    ringOuterRadiusKm: 140220,
    ringOpacity: 0.95,
    ringZones: [
      { innerRadiusKm: 66900, outerRadiusKm: 74510, opacity: 0.08 },
      { innerRadiusKm: 74658, outerRadiusKm: 91975, opacity: 0.22 },
      { innerRadiusKm: 92000, outerRadiusKm: 117580, opacity: 0.95 },
      { innerRadiusKm: 122170, outerRadiusKm: 136775, opacity: 0.62 },
      { innerRadiusKm: 140180, outerRadiusKm: 140220, opacity: 0.35 },
    ],
    baseColor: [240, 220, 180],
    accent: [200, 170, 130],
    emissive: false,
    style: "banded",
    obliquity: 26.73,
    rotationPeriod: 0.44401,
    primeMeridianDeg: 38.90,
    poleRA: 40.589,
  },
  mimas: { texture: "assets/saturn/satellites/mimas.jpg", baseColor: [211, 211, 211], accent: [180, 180, 180], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 0.94242 },
  enceladus: { texture: "assets/saturn/satellites/enceladus.jpg", baseColor: [255, 250, 240], accent: [240, 235, 220], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 1.37022 },
  tethys: { texture: "assets/saturn/satellites/tethys.jpg", baseColor: [245, 245, 245], accent: [220, 220, 220], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 1.88780 },
  dione: { texture: "assets/saturn/satellites/dione.jpg", baseColor: [232, 232, 232], accent: [200, 200, 200], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 2.73692 },
  rhea: { texture: "assets/saturn/satellites/rhea.jpg", baseColor: [192, 192, 192], accent: [160, 160, 160], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 4.51750 },
  titan: { texture: "assets/saturn/satellites/titan.jpg", atmosphereTexture: "assets/saturn/satellites/titan_atmosphere.jpg", atmosphereOpacity: 0.4, baseColor: [255, 165, 0], accent: [200, 130, 0], emissive: false, style: "banded", obliquity: 0, rotationPeriod: 15.94542 },
  hyperion: { texture: "assets/saturn/satellites/hyperion.jpg", baseColor: [139, 115, 85], accent: [100, 85, 65], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 21.27661 },
  iapetus: { texture: "assets/saturn/satellites/iapetus.jpg", baseColor: [47, 79, 79], accent: [35, 60, 60], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 79.32154 },
  phoebe: { texture: "assets/saturn/satellites/phoebe.jpg", baseColor: [74, 74, 74], accent: [50, 50, 50], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 0.386 },
  uranus: { texture: "assets/uranus/uranus.jpg", baseColor: [180, 220, 230], accent: [140, 190, 210], emissive: false, style: "banded", obliquity: 97.77, rotationPeriod: 0.71833, primeMeridianDeg: 203.81, poleRA: 257.311 },
  ariel: { texture: "assets/uranus/satellites/ariel.jpg", baseColor: [176, 224, 230], accent: [140, 190, 200], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 2.52038 },
  umbriel: { texture: "assets/uranus/satellites/umbirel.jpg", baseColor: [74, 74, 74], accent: [50, 50, 50], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 4.14418 },
  titania: { texture: "assets/uranus/satellites/titania.jpg", baseColor: [192, 192, 192], accent: [160, 160, 160], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 8.70587 },
  oberon: { texture: "assets/uranus/satellites/oberon.jpg", baseColor: [128, 128, 128], accent: [100, 100, 100], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 13.46323 },
  miranda: { texture: "assets/uranus/satellites/miranda.jpg", baseColor: [211, 211, 211], accent: [180, 180, 180], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 1.41348 },
  puck: { texture: "assets/uranus/satellites/puck.jpg", baseColor: [169, 169, 169], accent: [140, 140, 140], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 0.76183 },
  neptune: { texture: "assets/neptune/neptune.jpg", baseColor: [65, 105, 225], accent: [45, 85, 200], emissive: false, style: "banded", obliquity: 28.32, rotationPeriod: 0.67125, primeMeridianDeg: 253.18, poleRA: 299.36 },
  triton: { texture: "assets/neptune/satellites/triton.jpg", baseColor: [224, 255, 255], accent: [200, 235, 235], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 5.87685 },
  nereid: { texture: "assets/neptune/satellites/nereid.jpg", baseColor: [176, 196, 222], accent: [140, 160, 190], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 360.14 },
  proteus: { texture: "assets/neptune/satellites/proteus.jpg", baseColor: [105, 105, 105], accent: [80, 80, 80], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 1.12231 },
  pluto: { texture: "assets/pluto/pluto.jpg", baseColor: [222, 184, 135], accent: [180, 150, 100], emissive: false, style: "cratered", obliquity: 122.53, rotationPeriod: 6.38723, primeMeridianDeg: 302.695, poleRA: 132.993 },
};

/** Parse spin.txt: line 1 = λ (deg), β (deg), P (hours); line 2 = t0 (JD), φ0 (deg). Returns obliquity (deg) and rotationPeriod (days). */
function parseSpinTxt(text) {
  const lines = String(text).trim().split(/\r?\n/).filter((l) => l.trim());
  if (lines.length < 2) return null;
  const line1 = lines[0].trim().split(/\s+/);
  if (line1.length < 3) return null;
  const lambdaDeg = parseFloat(line1[0]);
  const betaDeg = parseFloat(line1[1]);
  const pHours = parseFloat(line1[2]);
  if (!Number.isFinite(betaDeg) || !Number.isFinite(pHours)) return null;
  const obliquityDeg = 90 - betaDeg;
  const rotationPeriodDays = pHours / 24;
  return { obliquityDeg, rotationPeriodDays };
}

function getAsteroidNumber(bodyId) {
  const m = /^ast_(\d+)$/i.exec(String(bodyId || ""));
  return m ? parseInt(m[1], 10) : null;
}

export function getAsteroidModelPath(bodyId) {
  const n = getAsteroidNumber(bodyId);
  return n != null ? `${ASTEROID_ASSETS_BASE}/${n}/${n}.obj` : null;
}

export function getAsteroidSpinPath(bodyId) {
  const n = getAsteroidNumber(bodyId);
  return n != null ? `${ASTEROID_ASSETS_BASE}/${n}/spin.txt` : null;
}

function getCometKey(bodyId) {
  if (!isCometBody(bodyId)) return null;
  const key = String(bodyId).replace(/^comet_/i, "").toLowerCase();
  return key || null;
}

export function getCometModelPath(bodyId) {
  const key = getCometKey(bodyId);
  return key && COMET_ASSET_KEYS.includes(key) ? `${COMET_ASSETS_BASE}/${key}/${key}.obj` : null;
}

export function getCometTexturePath(bodyId) {
  const key = getCometKey(bodyId);
  return key && COMET_ASSET_KEYS.includes(key) ? `${COMET_ASSETS_BASE}/${key}/${key}.jpg` : null;
}

function getAsteroidDefaults(bodyId) {
  if (getAsteroidNumber(bodyId) == null) return null;
  return {
    baseColor: [138, 138, 138],
    accent: [120, 120, 120],
    emissive: false,
    style: "cratered",
    obliquity: 0,
    rotationPeriod: 1,
  };
}

export function isCometBody(bodyId) {
  return String(bodyId || "").startsWith("comet_");
}

function getCometDefaults(bodyId) {
  if (!isCometBody(bodyId)) return null;
  const texture = getCometTexturePath(bodyId);
  return {
    texture,
    baseColor: [136, 221, 255],
    accent: [180, 240, 255],
    emissive: false,
    style: "cratered",
    obliquity: 0,
    rotationPeriod: 1,
  };
}

export function isGroundStation(bodyId) {
  return String(bodyId || "").startsWith("gs_");
}

function getGroundStationDefaults(bodyId) {
  if (!isGroundStation(bodyId)) return null;
  return {
    baseColor: [255, 200, 50],
    accent: [255, 255, 200],
    emissive: true,
    style: "station",
  };
}

function loadAsteroidSpinAndApply(spinPath, mesh) {
  fetch(spinPath)
    .then((r) => (r.ok ? r.text() : Promise.reject(new Error("spin.txt not found"))))
    .then(parseSpinTxt)
    .then((parsed) => {
      if (!parsed || !mesh.userData) return;
      mesh.userData.rotationPeriodSec = parsed.rotationPeriodDays * 86400;
      mesh.userData.obliquityRad = MathUtils.degToRad(parsed.obliquityDeg);
      mesh.rotation.x = mesh.userData.obliquityRad;
    })
    .catch(swallow);
}

const TEX_SIZE = 128;
const BODY_SPHERE_SEGMENTS = 64;
const textureCache = {};
const sharedSphereGeometry = new SphereGeometry(1, BODY_SPHERE_SEGMENTS, BODY_SPHERE_SEGMENTS);
sharedSphereGeometry.userData.shared = true;

function seededRandom(seed) {
  let s = seed;
  return () => {
    s = (s * 16807 + 0) % 2147483647;
    return (s - 1) / 2147483646;
  };
}

function generateProceduralTexture(bodyId) {
  if (textureCache[bodyId]) return textureCache[bodyId];

  const canvas = document.createElement("canvas");
  canvas.width = TEX_SIZE;
  canvas.height = TEX_SIZE;
  const ctx = canvas.getContext("2d", { willReadFrequently: true });
  const defaults = BODY_DEFAULTS[bodyId] ?? getAsteroidDefaults(bodyId) ?? getCometDefaults(bodyId) ?? getGroundStationDefaults(bodyId);
  if (!defaults) {
    ctx.fillStyle = "#888888";
    ctx.fillRect(0, 0, TEX_SIZE, TEX_SIZE);
    const tex = new CanvasTexture(canvas);
    textureCache[bodyId] = tex;
    return tex;
  }

  const [br, bg, bb] = defaults.baseColor;
  const [ar, ag, ab] = defaults.accent;
  const rng = seededRandom(bodyId.length * 7919 + bodyId.charCodeAt(0) * 131);

  if (defaults.style === "star") {
    drawStar(ctx, br, bg, bb, ar, ag, ab, rng);
  } else if (defaults.style === "earthlike") {
    drawEarthlike(ctx, br, bg, bb, ar, ag, ab, rng);
  } else if (defaults.style === "cratered") {
    drawCratered(ctx, br, bg, bb, ar, ag, ab, rng);
  } else if (defaults.style === "banded") {
    drawBanded(ctx, br, bg, bb, ar, ag, ab, rng);
  }

  const tex = new CanvasTexture(canvas);
  tex.colorSpace = SRGBColorSpace;
  textureCache[bodyId] = tex;
  return tex;
}

function drawStar(ctx, br, bg, bb, ar, ag, ab, rng) {
  for (let y = 0; y < TEX_SIZE; y++) {
    for (let x = 0; x < TEX_SIZE; x += 4) {
      const u = x / TEX_SIZE;
      const v = y / TEX_SIZE;
      const n = simplex2D(u * 6, v * 6, rng) * 0.3 + simplex2D(u * 12, v * 12, rng) * 0.15;
      const t = 0.5 + n;
      const r = Math.min(255, br + (ar - br) * t + rng() * 20);
      const g = Math.min(255, bg + (ag - bg) * t + rng() * 10);
      const b = Math.min(255, bb + (ab - bb) * t);
      ctx.fillStyle = `rgb(${r | 0},${g | 0},${b | 0})`;
      ctx.fillRect(x, y, 4, 1);
    }
  }
}

function drawEarthlike(ctx, br, bg, bb, ar, ag, ab, rng) {
  for (let y = 0; y < TEX_SIZE; y++) {
    for (let x = 0; x < TEX_SIZE; x += 2) {
      const u = x / TEX_SIZE;
      const v = y / TEX_SIZE;
      const n1 = simplex2D(u * 5, v * 5, rng);
      const n2 = simplex2D(u * 10 + 3.7, v * 10 + 2.1, rng) * 0.5;
      const n3 = simplex2D(u * 20 + 7, v * 20 + 11, rng) * 0.25;
      const val = n1 + n2 + n3;

      let r;
      let g;
      let b;
      if (val > 0.1) {
        const t = Math.min(1, (val - 0.1) * 2);
        r = ar + t * 40;
        g = ag + t * 60;
        b = ab - t * 10;
      } else if (val > -0.15) {
        r = 210;
        g = 200;
        b = 160;
      } else {
        const depth = Math.min(1, (-val - 0.15) * 3);
        r = br * (1 - depth * 0.3);
        g = bg * (1 - depth * 0.2);
        b = bb * (1 - depth * 0.1);
      }

      const lat = Math.abs(v - 0.5) * 2;
      if (lat > 0.8 && val < 0.2) {
        const snow = (lat - 0.8) * 5;
        r = r + (240 - r) * snow;
        g = g + (245 - g) * snow;
        b = b + (255 - b) * snow;
      }

      ctx.fillStyle = `rgb(${clamp(r)},${clamp(g)},${clamp(b)})`;
      ctx.fillRect(x, y, 2, 1);
    }
  }
}

function drawCratered(ctx, br, bg, bb, ar, ag, ab, rng) {
  ctx.fillStyle = `rgb(${br},${bg},${bb})`;
  ctx.fillRect(0, 0, TEX_SIZE, TEX_SIZE);

  for (let y = 0; y < TEX_SIZE; y++) {
    for (let x = 0; x < TEX_SIZE; x += 2) {
      const u = x / TEX_SIZE;
      const v = y / TEX_SIZE;
      const n = simplex2D(u * 8, v * 8, rng) * 0.15 + simplex2D(u * 16, v * 16, rng) * 0.08;
      const r = clamp(n * 80 + br);
      const g = clamp(n * 80 + bg);
      const b = clamp(n * 80 + bb);
      ctx.fillStyle = `rgb(${r},${g},${b})`;
      ctx.fillRect(x, y, 2, 1);
    }
  }

  const craterCount = 40 + ((rng() * 30) | 0);
  for (let i = 0; i < craterCount; i++) {
    const cx = rng() * TEX_SIZE;
    const cy = rng() * TEX_SIZE;
    const radius = 3 + rng() * 15;
    const dark = 0.7 + rng() * 0.2;

    ctx.beginPath();
    ctx.arc(cx, cy, radius, 0, Math.PI * 2);
    ctx.fillStyle = `rgb(${clamp(ar * dark)},${clamp(ag * dark)},${clamp(ab * dark)})`;
    ctx.fill();

    ctx.beginPath();
    ctx.arc(cx - radius * 0.2, cy - radius * 0.2, radius * 0.7, 0, Math.PI * 2);
    ctx.fillStyle = `rgba(${br},${bg},${bb},0.4)`;
    ctx.fill();
  }
}

function drawBanded(ctx, br, bg, bb, ar, ag, ab, rng) {
  for (let y = 0; y < TEX_SIZE; y++) {
    const v = y / TEX_SIZE;
    const band = Math.sin(v * Math.PI * 8) * 0.3 + simplex2D(0.5, v * 4, rng) * 0.2;
    const t = 0.5 + band;
    for (let x = 0; x < TEX_SIZE; x += 4) {
      const u = x / TEX_SIZE;
      const detail = simplex2D(u * 12, v * 12, rng) * 0.1;
      const f = Math.max(0, Math.min(1, t + detail));
      const r = clamp(br + (ar - br) * f + rng() * 8);
      const g = clamp(bg + (ag - bg) * f + rng() * 8);
      const b = clamp(bb + (ab - bb) * f);
      ctx.fillStyle = `rgb(${r},${g},${b})`;
      ctx.fillRect(x, y, 4, 1);
    }
  }
}

function simplex2D(x, y, rng) {
  const ix = Math.floor(x);
  const iy = Math.floor(y);
  const fx = x - ix;
  const fy = y - iy;
  const sx = fx * fx * (3 - 2 * fx);
  const sy = fy * fy * (3 - 2 * fy);

  const hash = (i, j) => {
    const h = ((i * 374761393 + j * 668265263 + ((rng() * 100) | 0)) ^ 0x5bd1e995);
    return ((h >> 16) ^ h) / 2147483647;
  };

  const n00 = hash(ix, iy);
  const n10 = hash(ix + 1, iy);
  const n01 = hash(ix, iy + 1);
  const n11 = hash(ix + 1, iy + 1);

  const nx0 = n00 + sx * (n10 - n00);
  const nx1 = n01 + sx * (n11 - n01);
  return (nx0 + sy * (nx1 - nx0)) * 2 - 1;
}

function clamp(v) {
  return Math.max(0, Math.min(255, v | 0));
}

const textureLoader = new TextureLoader();
const realTextureCache = {};
const surfaceDetailTextureCache = {};
const atmosphereTextureCache = {};
const ringTextureCache = {};
const ringProfileTextureCache = {};
const textureLoadPromises = new Map();

function getTexturePromiseKey(cache, cacheKey) {
  if (cache === realTextureCache) return `real:${cacheKey}`;
  if (cache === surfaceDetailTextureCache) return `detail:${cacheKey}`;
  if (cache === atmosphereTextureCache) return `atmosphere:${cacheKey}`;
  if (cache === ringTextureCache) return `rings:${cacheKey}`;
  return `texture:${cacheKey}`;
}

/**
 * Creates ring geometry with polar UV mapping so textures map correctly:
 * - u = radial (0 at inner edge, 1 at outer edge)
 * - v = angular (0 to 1 around the ring)
 * This matches Saturn ring textures where horizontal = radial, vertical = angular.
 */
function createRingGeometryWithPolarUVs(innerRadius, outerRadius, thetaSegments, phiSegments) {
  const geom = new RingGeometry(innerRadius, outerRadius, thetaSegments, phiSegments);
  const pos = geom.attributes.position;
  const uvs = new Float32Array(pos.count * 2);
  const radiusSpan = outerRadius - innerRadius;

  for (let i = 0; i < pos.count; i++) {
    const x = pos.getX(i);
    const y = pos.getY(i);
    const r = Math.hypot(x, y);
    const angle = Math.atan2(y, x);
    const u = (r - innerRadius) / radiusSpan;
    const v = (angle + Math.PI) / (2 * Math.PI);
    uvs[i * 2] = u;
    uvs[i * 2 + 1] = v;
  }
  geom.setAttribute("uv", new BufferAttribute(uvs, 2));
  return geom;
}

/**
 * Generates a radial profile texture for ring alpha. Uses horizontal axis = radial
 * (0 = inner edge, 1 = outer edge) to match polar UV mapping. Vertical is uniform.
 */
function generateRingProfileTexture(bodyId) {
  if (ringProfileTextureCache[bodyId]) return ringProfileTextureCache[bodyId];

  const defaults = BODY_DEFAULTS[bodyId];
  const ringZones = defaults?.ringZones;
  if (!ringZones?.length) return null;

  const outerRadiusKm = defaults.ringOuterRadiusKm ?? Math.max(...ringZones.map((zone) => zone.outerRadiusKm));
  const innerRadiusKm = defaults.ringInnerRadiusKm ?? Math.min(...ringZones.map((zone) => zone.innerRadiusKm));
  const featherKm = Math.max(80, (outerRadiusKm - innerRadiusKm) * 0.002);
  const width = 1024;
  const height = 64;
  const canvas = document.createElement("canvas");
  canvas.width = width;
  canvas.height = height;
  const ctx = canvas.getContext("2d");
  const image = ctx.createImageData(width, height);
  const data = image.data;

  for (let y = 0; y < height; y++) {
    for (let x = 0; x < width; x++) {
      const u = (x + 0.5) / width;
      const radiusKm = innerRadiusKm + u * (outerRadiusKm - innerRadiusKm);

      let alpha = 0;
      for (const zone of ringZones) {
        if (radiusKm < zone.innerRadiusKm || radiusKm > zone.outerRadiusKm) continue;
        const edgeFade = Math.min(
          1,
          (radiusKm - zone.innerRadiusKm) / featherKm,
          (zone.outerRadiusKm - radiusKm) / featherKm,
        );
        alpha = Math.max(alpha, (zone.opacity ?? 1) * edgeFade);
      }

      const shade = Math.round(255 * alpha);
      const idx = (y * width + x) * 4;
      data[idx] = shade;
      data[idx + 1] = shade;
      data[idx + 2] = shade;
      data[idx + 3] = 255;
    }
  }

  ctx.putImageData(image, 0, 0);
  const tex = new CanvasTexture(canvas);
  tex.wrapS = ClampToEdgeWrapping;
  tex.wrapT = RepeatWrapping;
  tex.needsUpdate = true;
  ringProfileTextureCache[bodyId] = tex;
  return tex;
}

function createBodySurfaceMaterial(bodyId, texture) {
  const defaults = BODY_DEFAULTS[bodyId] ?? getAsteroidDefaults(bodyId) ?? getCometDefaults(bodyId) ?? getGroundStationDefaults(bodyId);
  if (defaults?.emissive) {
    return new MeshBasicMaterial({ map: texture });
  }
  if (bodyId === "earth") {
    return createEarthSurfaceMaterial(texture);
  }
  return new MeshStandardMaterial({
    map: texture,
    roughness: 0.85,
    metalness: 0.05,
  });
}

function createTriplanarBodyMaterial(bodyId, texture, projectionScale = 1) {
  const defaults = BODY_DEFAULTS[bodyId] ?? getAsteroidDefaults(bodyId) ?? getCometDefaults(bodyId) ?? getGroundStationDefaults(bodyId);
  const material = defaults?.emissive
    ? new MeshBasicMaterial()
    : new MeshStandardMaterial({
      roughness: 0.85,
      metalness: 0.05,
    });

  material.userData.triplanar = {
    texture,
    projectionScale,
    shader: null,
  };

  material.customProgramCacheKey = () => `triplanar:${bodyId}:${defaults?.emissive ? "basic" : "standard"}`;
  material.onBeforeCompile = (shader) => {
    shader.uniforms.triplanarMap = { value: material.userData.triplanar.texture };
    shader.uniforms.triplanarScale = { value: material.userData.triplanar.projectionScale };
    material.userData.triplanar.shader = shader;

    shader.vertexShader = shader.vertexShader
      .replace(
        "#include <common>",
        `#include <common>
varying vec3 vTriplanarPosition;
varying vec3 vTriplanarNormal;
uniform float triplanarScale;`,
      )
      .replace(
        "#include <begin_vertex>",
        `#include <begin_vertex>
vTriplanarPosition = position / max(triplanarScale, 0.0001);
vTriplanarNormal = normalize(position);`,
      );

    shader.fragmentShader = shader.fragmentShader
      .replace(
        "#include <common>",
        `#include <common>
uniform sampler2D triplanarMap;
varying vec3 vTriplanarPosition;
varying vec3 vTriplanarNormal;

vec4 sampleTriplanarMap(sampler2D tex, vec3 position, vec3 normal) {
  vec3 blend = pow(abs(normalize(normal)), vec3(4.0));
  blend = max(blend, vec3(0.00001));
  blend /= (blend.x + blend.y + blend.z);

  vec2 uvX = clamp(position.yz * 0.5 + 0.5, 0.0, 1.0);
  vec2 uvY = clamp(position.xz * 0.5 + 0.5, 0.0, 1.0);
  vec2 uvZ = clamp(position.xy * 0.5 + 0.5, 0.0, 1.0);

  vec4 sampleX = texture2D(tex, vec2(1.0 - uvX.x, uvX.y));
  vec4 sampleY = texture2D(tex, vec2(uvY.x, 1.0 - uvY.y));
  vec4 sampleZ = texture2D(tex, vec2(uvZ.x, uvZ.y));
  return sampleX * blend.x + sampleY * blend.y + sampleZ * blend.z;
}`,
      )
      .replace(
        "#include <map_fragment>",
        "diffuseColor *= sampleTriplanarMap(triplanarMap, vTriplanarPosition, vTriplanarNormal);",
      );
  };

  return material;
}

function setTriplanarTexture(material, texture) {
  const triplanar = material?.userData?.triplanar;
  if (!triplanar) return;
  triplanar.texture = texture;
  if (triplanar.shader) {
    triplanar.shader.uniforms.triplanarMap.value = texture;
  }
}

function setTriplanarProjectionScale(material, projectionScale) {
  const triplanar = material?.userData?.triplanar;
  if (!triplanar) return;
  triplanar.projectionScale = Math.max(projectionScale, 0.0001);
  if (triplanar.shader) {
    triplanar.shader.uniforms.triplanarScale.value = triplanar.projectionScale;
  }
}

function getLoadedTexture(cache, cacheKey) {
  const cached = cache[cacheKey];
  return cached instanceof Texture ? cached : null;
}

function loadRealTexture(bodyId) {
  const cached = getLoadedTexture(realTextureCache, bodyId);
  if (cached) return cached;
  if (realTextureCache[bodyId] !== undefined) return realTextureCache[bodyId];
  const defaults = BODY_DEFAULTS[bodyId] ?? getAsteroidDefaults(bodyId) ?? getCometDefaults(bodyId) ?? getGroundStationDefaults(bodyId);
  if (!defaults?.texture) return null;

  loadTextureWithFallback(defaults.texture, realTextureCache, bodyId, { colorSpace: SRGBColorSpace });
  return null;
}

function loadAtmosphereTexture(bodyId, onLoaded) {
  const defaults = BODY_DEFAULTS[bodyId];
  if (!defaults?.atmosphereTexture) return;
  const colorSpace = defaults.atmosphereMode === "clouds" ? undefined : SRGBColorSpace;
  loadTextureWithFallback(defaults.atmosphereTexture, atmosphereTextureCache, bodyId, {
    colorSpace,
    onLoaded,
  });
}

function loadRingTexture(bodyId, onLoaded) {
  const defaults = BODY_DEFAULTS[bodyId];
  if (!defaults?.ringTexture) return;
  loadTextureWithFallback(defaults.ringTexture, ringTextureCache, bodyId, {
    colorSpace: SRGBColorSpace,
    onLoaded,
  });
}

function loadSurfaceDetailTexture(bodyId, key, onLoaded, options = {}) {
  const defaults = BODY_DEFAULTS[bodyId];
  const texturePath = defaults?.[key];
  if (!texturePath) return;
  loadTextureWithFallback(texturePath, surfaceDetailTextureCache, `${bodyId}:${key}`, { onLoaded, ...options });
}

function loadTextureCandidate(path) {
  return new Promise((resolve, reject) => {
    textureLoader.load(path, resolve, undefined, reject);
  });
}

function ensureTextureLoaded(paths, cache, cacheKey, options = {}) {
  const { colorSpace } = options;
  const cached = cache[cacheKey];
  const pendingKey = getTexturePromiseKey(cache, cacheKey);
  if (cached instanceof Texture) return Promise.resolve(cached);
  if (cached === false) return Promise.resolve(false);
  if (textureLoadPromises.has(pendingKey)) return textureLoadPromises.get(pendingKey);

  const candidates = Array.isArray(paths) ? paths : [paths];
  cache[cacheKey] = null;

  const promise = (async () => {
    for (const candidate of candidates) {
      if (!candidate) continue;
      try {
        const tex = await loadTextureCandidate(candidate);
        if (colorSpace) {
          tex.colorSpace = colorSpace;
        }
        cache[cacheKey] = tex;
        return tex;
      } catch {
        // Try the next fallback candidate.
      }
    }
    cache[cacheKey] = false;
    return false;
  })().finally(() => {
    textureLoadPromises.delete(pendingKey);
  });

  textureLoadPromises.set(pendingKey, promise);
  return promise;
}

function loadTextureWithFallback(paths, cache, cacheKey, options = {}) {
  const { onLoaded } = options;
  const cached = cache[cacheKey];
  if (cached instanceof Texture) {
    onLoaded?.(cached);
    return cached;
  }
  if (cached === false) {
    return false;
  }
  void ensureTextureLoaded(paths, cache, cacheKey, options).then((tex) => {
    if (tex instanceof Texture) {
      onLoaded?.(tex);
    }
  });
  return null;
}

const objLoader = new OBJLoader();
/** Cache: modelPath -> { object, maxDim } (unscaled) */
const modelCache = new Map();
const modelLoadPromises = new Map();

function finalizeModelTemplate(obj) {
  const box = new Box3().setFromObject(obj);
  const size = box.getSize(new Vector3());
  const maxDim = Math.max(size.x, size.y, size.z) || 1;

  obj.traverse((child) => {
    if (child.isMesh && !child.geometry.getAttribute("normal")) {
      child.geometry.computeVertexNormals();
    }
  });

  return { object: obj, maxDim };
}

function ensureModelTemplate(modelPath) {
  if (modelCache.has(modelPath)) return Promise.resolve(modelCache.get(modelPath));
  if (modelLoadPromises.has(modelPath)) return modelLoadPromises.get(modelPath);

  const promise = objLoader.loadAsync(modelPath)
    .then((obj) => {
      const template = finalizeModelTemplate(obj);
      modelCache.set(modelPath, template);
      return template;
    })
    .catch(() => {
      modelCache.set(modelPath, null);
      return null;
    })
    .finally(() => {
      modelLoadPromises.delete(modelPath);
    });

  modelLoadPromises.set(modelPath, promise);
  return promise;
}

function loadBodyModel(bodyId, modelPath, sceneRadius, material, onLoaded) {
  const applyModel = (cached) => {
    if (!cached) {
      onLoaded(null);
      return;
    }
    const clone = cached.object.clone();
    setTriplanarProjectionScale(material, cached.maxDim * 0.5);
    clone.traverse((child) => {
      if (child.isMesh) {
        child.material = material;
      }
    });
    const scale = (2 * sceneRadius) / cached.maxDim;
    clone.scale.setScalar(scale);
    onLoaded(clone);
  };

  if (modelCache.has(modelPath)) {
    applyModel(modelCache.get(modelPath));
    return;
  }
  void ensureModelTemplate(modelPath).then(applyModel);
}

function enqueueAssetTask(tasks, seenKeys, key, label, run) {
  if (!key || seenKeys.has(key)) return;
  seenKeys.add(key);
  tasks.push({ label, run });
}

export async function preloadBodyAssets({ bodyIds = Object.keys(BODY_DEFAULTS), onProgress } = {}) {
  const tasks = [];
  const seenKeys = new Set();
  const normalizedBodyIds = [...new Set((Array.isArray(bodyIds) ? bodyIds : []).map((bodyId) => String(bodyId || "").toLowerCase()).filter(Boolean))];

  for (const bodyId of normalizedBodyIds) {
    const defaults = BODY_DEFAULTS[bodyId] ?? getAsteroidDefaults(bodyId) ?? getCometDefaults(bodyId) ?? getGroundStationDefaults(bodyId);
    if (!defaults) continue;

    if (defaults.texture) {
      enqueueAssetTask(
        tasks,
        seenKeys,
        `surface:${bodyId}`,
        `${bodyId} surface`,
        () => ensureTextureLoaded(defaults.texture, realTextureCache, bodyId, { colorSpace: SRGBColorSpace }),
      );
    }
    if (defaults.atmosphereTexture) {
      enqueueAssetTask(
        tasks,
        seenKeys,
        `atmosphere:${bodyId}`,
        `${bodyId} atmosphere`,
        () => ensureTextureLoaded(defaults.atmosphereTexture, atmosphereTextureCache, bodyId, {
          colorSpace: defaults.atmosphereMode === "clouds" ? undefined : SRGBColorSpace,
        }),
      );
    }
    if (defaults.bumpTexture) {
      enqueueAssetTask(
        tasks,
        seenKeys,
        `detail:${bodyId}:bump`,
        `${bodyId} bump map`,
        () => ensureTextureLoaded(defaults.bumpTexture, surfaceDetailTextureCache, `${bodyId}:bumpTexture`),
      );
    }
    if (defaults.normalTexture) {
      enqueueAssetTask(
        tasks,
        seenKeys,
        `detail:${bodyId}:normal`,
        `${bodyId} normal map`,
        () =>
          ensureTextureLoaded(defaults.normalTexture, surfaceDetailTextureCache, `${bodyId}:normalTexture`, {
            colorSpace: NoColorSpace,
          }),
      );
    }
    if (defaults.specularTexture) {
      enqueueAssetTask(
        tasks,
        seenKeys,
        `detail:${bodyId}:specular`,
        `${bodyId} specular map`,
        () => ensureTextureLoaded(defaults.specularTexture, surfaceDetailTextureCache, `${bodyId}:specularTexture`),
      );
    }
    if (defaults.ringTexture) {
      enqueueAssetTask(
        tasks,
        seenKeys,
        `rings:${bodyId}`,
        `${bodyId} rings`,
        () => ensureTextureLoaded(defaults.ringTexture, ringTextureCache, bodyId, { colorSpace: SRGBColorSpace }),
      );
    }
    if (BODY_MODELS[bodyId]) {
      enqueueAssetTask(
        tasks,
        seenKeys,
        `model:${BODY_MODELS[bodyId]}`,
        `${bodyId} mesh`,
        () => ensureModelTemplate(BODY_MODELS[bodyId]),
      );
    }
    const asteroidModelPath = getAsteroidModelPath(bodyId);
    if (asteroidModelPath) {
      enqueueAssetTask(
        tasks,
        seenKeys,
        `model:${asteroidModelPath}`,
        `${bodyId} asteroid mesh`,
        () => ensureModelTemplate(asteroidModelPath),
      );
    }
    const cometModelPath = getCometModelPath(bodyId);
    if (cometModelPath) {
      enqueueAssetTask(
        tasks,
        seenKeys,
        `model:${cometModelPath}`,
        `${bodyId} comet mesh`,
        () => ensureModelTemplate(cometModelPath),
      );
    }
  }

  const total = tasks.length;
  let completed = 0;

  if (total === 0) {
    onProgress?.({ completed: 0, total: 0, label: "assets" });
    return [];
  }

  return Promise.all(tasks.map(async ({ label, run }) => {
    const result = await run();
    completed += 1;
    onProgress?.({ completed, total, label });
    return result;
  }));
}

// Station geodetic coordinates set by setGroundStationGeodata().
const _stationGeodata = {};

export function setGroundStationGeodata(catalog) {
  for (const gs of catalog) {
    if (gs.id && gs.lat_deg != null && gs.lon_deg != null) {
      _stationGeodata[gs.id] = { latDeg: gs.lat_deg, lonDeg: gs.lon_deg };
    }
  }
}

export function createBodyMesh(bodyId, radiusKm, color, sceneScale) {
  const sceneRadius = radiusKm * sceneScale;

  const defaults = BODY_DEFAULTS[bodyId] ?? getAsteroidDefaults(bodyId) ?? getCometDefaults(bodyId) ?? getGroundStationDefaults(bodyId);
  const realTexture = loadRealTexture(bodyId);
  const baseTexture = realTexture instanceof Texture ? realTexture : generateProceduralTexture(bodyId);
  const surfaceMaterial = createBodySurfaceMaterial(bodyId, baseTexture);

  const mesh = new Group();
  const rotPeriodSec = (defaults?.rotationPeriod ?? 1) * 86400;
  const primeMeridianRad = (defaults?.primeMeridianDeg ?? 0) * (Math.PI / 180);
  const obliquityRad = defaults?.obliquity != null ? MathUtils.degToRad(defaults.obliquity) : 0;
  // IAU W is measured from the ascending node Q of the body's equator on the
  // ICRF equator, located at RA = α₀ + 90°.  This offset converts W from the
  // node to the vernal equinox so the texture aligns in ecliptic-based frames.
  const poleRARad = (defaults?.poleRA ?? 0) * (Math.PI / 180);
  const nodeOffsetRad = poleRARad + Math.PI / 2;
  mesh.userData = { bodyId, radiusKm, baseScale: 1, rotationPeriodSec: rotPeriodSec, primeMeridianRad, obliquityRad, poleRARad, nodeOffsetRad };
  mesh.rotation.x = obliquityRad;

  // Ground stations: render as a small antenna marker instead of a sphere.
  // The marker is built pointing along +Y; orientation is applied in main.js
  // by looking up the parent body position and aligning to the surface normal.
  if (defaults?.style === "station") {
    const markerColor = new Color(
      (defaults.baseColor[0] / 255),
      (defaults.baseColor[1] / 255),
      (defaults.baseColor[2] / 255),
    );
    const markerMat = new MeshBasicMaterial({ color: markerColor });
    // Size relative to Earth radius (~6378 km) so markers are visible at planetary scale.
    const ms = 6378.0 * sceneScale * 0.06;
    const coneGeom = new ConeGeometry(ms * 0.3, ms * 0.8, 6);
    const cone = new Mesh(coneGeom, markerMat);
    cone.position.y = ms * 0.6;
    mesh.add(cone);
    const baseGeom = new CylinderGeometry(ms * 0.1, ms * 0.15, ms * 0.2, 6);
    const base = new Mesh(baseGeom, markerMat);
    base.position.y = ms * 0.1;
    mesh.add(base);
    mesh.userData.isStation = true;
    mesh.userData.parentBody = "earth";
    const geo = _stationGeodata[bodyId];
    if (geo) {
      mesh.userData.latRad = geo.latDeg * (Math.PI / 180);
      mesh.userData.lonRad = geo.lonDeg * (Math.PI / 180);
    }
    return mesh;
  }

  const modelPath = BODY_MODELS[bodyId] ?? getAsteroidModelPath(bodyId) ?? getCometModelPath(bodyId);
  let placeholderMaterial = null;
  let modelMaterial = null;
  if (modelPath) {
    placeholderMaterial = surfaceMaterial.clone();
    modelMaterial = createTriplanarBodyMaterial(bodyId, baseTexture);
    const spherePlaceholder = new Mesh(sharedSphereGeometry, placeholderMaterial);
    spherePlaceholder.scale.setScalar(sceneRadius);
    mesh.add(spherePlaceholder);

    loadBodyModel(bodyId, modelPath, sceneRadius, modelMaterial, (modelMesh) => {
      if (modelMesh) {
        spherePlaceholder.visible = false;
        mesh.add(modelMesh);
      }
    });
  } else if (bodyId === "earth") {
    setupEarthLOD(mesh, sceneRadius, surfaceMaterial, sharedSphereGeometry);
  } else {
    const bodySurfaceMesh = new Mesh(sharedSphereGeometry, surfaceMaterial);
    bodySurfaceMesh.scale.setScalar(sceneRadius);
    mesh.add(bodySurfaceMesh);
  }

  const spinPath = getAsteroidSpinPath(bodyId);
  if (spinPath) loadAsteroidSpinAndApply(spinPath, mesh);

  const checkTexture = () => {
    const real = getLoadedTexture(realTextureCache, bodyId);
    if (real) {
      surfaceMaterial.map = real;
      surfaceMaterial.needsUpdate = true;
      if (placeholderMaterial) {
        placeholderMaterial.map = real;
        placeholderMaterial.needsUpdate = true;
      }
      if (modelMaterial) {
        setTriplanarTexture(modelMaterial, real);
      }
      // earthLOD tiles use their own textures, no equirect fallback needed
    } else if (realTextureCache[bodyId] === null) {
      requestAnimationFrame(checkTexture);
    }
  };
  if (!(realTexture instanceof Texture)) {
    requestAnimationFrame(checkTexture);
  }

  if (bodyId === "earth" && surfaceMaterial.isMeshPhongMaterial) {
    loadEarthDetailTextures(surfaceMaterial, placeholderMaterial, loadSurfaceDetailTexture);
  } else if (bodyId === "moon" && surfaceMaterial.isMeshStandardMaterial) {
    loadMoonDetailTextures(surfaceMaterial, loadSurfaceDetailTexture);
  }

  if (defaults?.atmosphereTexture) {
    const atmosphereRadius = sceneRadius * 1.02;
    const atmosphereOpacity = defaults.atmosphereOpacity ?? 0.35;
    const isCloudLayer = defaults.atmosphereMode === "clouds";
    const atmMat = new MeshStandardMaterial({
      color: 0xffffff,
      transparent: true,
      opacity: atmosphereOpacity,
      depthWrite: false,
      roughness: 1.0,
      metalness: 0.0,
      side: FrontSide,
    });
    const atmMesh = new Mesh(sharedSphereGeometry, atmMat);
    atmMesh.scale.setScalar(atmosphereRadius);
    if (isCloudLayer) atmMesh.userData.isCloudLayer = true;
    mesh.add(atmMesh);
    loadAtmosphereTexture(bodyId, (tex) => {
      if (isCloudLayer) {
        atmMat.alphaMap = tex;
      } else {
        atmMat.map = tex;
      }
      atmMat.needsUpdate = true;
    });
  }

  if (defaults?.ringTexture) {
    const innerRadius = (defaults.ringInnerRadiusKm ?? radiusKm * (defaults.ringInnerRadius ?? 1.2)) * sceneScale;
    const outerRadius = (defaults.ringOuterRadiusKm ?? radiusKm * (defaults.ringOuterRadius ?? 2.3)) * sceneScale;
    const ringProfile = generateRingProfileTexture(bodyId);
    const ringGeom = createRingGeometryWithPolarUVs(innerRadius, outerRadius, 128, 64);
    const ringMat = new MeshStandardMaterial({
      color: 0xf0dfc2,
      transparent: true,
      opacity: defaults.ringOpacity ?? 0.9,
      side: DoubleSide,
      depthWrite: false,
      roughness: 1.0,
      metalness: 0.0,
      alphaTest: 0.05,
      alphaMap: ringProfile,
    });
    const ringMesh = new Mesh(ringGeom, ringMat);
    ringMesh.rotation.x = Math.PI / 2;
    mesh.add(ringMesh);
    loadRingTexture(bodyId, (tex) => {
      if (tex) {
        tex.wrapS = ClampToEdgeWrapping;
        tex.wrapT = RepeatWrapping;
      }
      ringMat.map = tex;
      ringMat.needsUpdate = true;
    });
  }

  return mesh;
}

