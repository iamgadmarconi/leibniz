import * as THREE from "three";
import { OBJLoader } from "three/examples/jsm/loaders/OBJLoader.js";

export const MIN_PIXEL_SIZE = 6;

/** Bodies with custom OBJ models (path relative to project root). */
export const BODY_MODELS = {
  moon: "models/moon.obj",
  phobos: "models/phobos.obj",
  deimos: "models/deimos.obj",
  io: "models/io.obj",
  amalthea: "models/amalthea.obj",
  thebe: "models/thebe.obj",
  mimas: "models/mimas.obj",
  enceladus: "models/enceladus.obj",
  tethys: "models/tethys.obj",
  dione: "models/dione.obj",
  rhea: "models/rhea.obj",
  hyperion: "models/hyperion.obj",
  iapetus: "models/iapetus.obj",
  phoebe: "models/phoebe.obj",
  janus: "models/janus.obj",
  epimetheus: "models/epimetheus.obj",
  atlas: "models/atlas.obj",
  prometheus: "models/prometheus.obj",
  pandora: "models/pandora.obj",
  pan: "models/pan.obj",
  helene: "models/helene.obj",
  larissa: "models/larissa.obj",
  proteus: "models/proteus.obj",
};

export const BODY_DEFAULTS = {
  sun: { texture: "textures/sun.jpg", baseColor: [253, 184, 19], accent: [255, 120, 0], emissive: true, style: "star", obliquity: 7.25, rotationPeriod: 25.05 },
  mercury: { texture: "textures/mercury.jpg", baseColor: [140, 126, 108], accent: [90, 80, 70], emissive: false, style: "cratered", obliquity: 0.034, rotationPeriod: 58.646 },
  venus: { texture: "textures/venus_surface.jpg", atmosphereTexture: "textures/venus_atmosphere.jpg", atmosphereOpacity: 0.55, baseColor: [232, 205, 160], accent: [200, 170, 120], emissive: false, style: "banded", obliquity: 177.36, rotationPeriod: 243.023 },
  earth: { texture: "textures/earth_daymap.jpg", atmosphereTexture: "textures/earth_clouds.jpg", atmosphereOpacity: 0.35, baseColor: [43, 101, 236], accent: [34, 139, 34], emissive: false, style: "earthlike", obliquity: 23.44, rotationPeriod: 0.99727 },
  moon: { texture: "textures/moon.jpg", baseColor: [180, 180, 180], accent: [120, 120, 120], emissive: false, style: "cratered", obliquity: 6.68, rotationPeriod: 27.322 },
  mars: { texture: "textures/mars.jpg", baseColor: [193, 68, 14], accent: [160, 50, 10], emissive: false, style: "banded", obliquity: 25.19, rotationPeriod: 1.02596 },
  phobos: { texture: "textures/phobos.jpg", baseColor: [184, 115, 51], accent: [139, 90, 43], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 0.31891 },
  deimos: { texture: "textures/deimos.jpg", baseColor: [139, 115, 85], accent: [100, 85, 65], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 1.26244 },
  jupiter: { texture: "textures/jupiter.jpg", baseColor: [210, 165, 120], accent: [180, 130, 80], emissive: false, style: "banded", obliquity: 3.13, rotationPeriod: 0.41354 },
  io: { texture: "textures/io.jpg", baseColor: [244, 208, 63], accent: [200, 160, 40], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 1.76914 },
  europa: { texture: "textures/europa.jpg", baseColor: [245, 245, 220], accent: [220, 220, 180], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 3.55118 },
  ganymede: { texture: "textures/ganymede.jpg", baseColor: [192, 192, 192], accent: [140, 140, 140], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 7.15455 },
  callisto: { texture: "textures/callisto.jpg", baseColor: [74, 74, 74], accent: [50, 50, 50], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 16.68902 },
  amalthea: { texture: "textures/amalthea.jpg", baseColor: [205, 133, 63], accent: [160, 100, 50], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 0.49818 },
  himalia: { texture: "textures/himalia.jpg", baseColor: [139, 115, 85], accent: [100, 85, 65], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 0.324 },
  thebe: { texture: "textures/thebe.jpg", baseColor: [160, 82, 45], accent: [120, 60, 30], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 0.6745 },
  adrastea: { texture: "textures/adrastea.jpg", baseColor: [139, 90, 43], accent: [100, 65, 30], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 0.29826 },
  metis: { texture: "textures/metis.jpg", baseColor: [210, 105, 30], accent: [160, 80, 25], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 0.29478 },
  saturn: { texture: "textures/saturn.jpg", baseColor: [240, 220, 180], accent: [200, 170, 130], emissive: false, style: "banded", obliquity: 26.73, rotationPeriod: 0.44401 },
  mimas: { texture: "textures/mimas.jpg", baseColor: [211, 211, 211], accent: [180, 180, 180], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 0.94242 },
  enceladus: { texture: "textures/enceladus.jpg", baseColor: [255, 250, 240], accent: [240, 235, 220], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 1.37022 },
  tethys: { texture: "textures/tethys.jpg", baseColor: [245, 245, 245], accent: [220, 220, 220], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 1.88780 },
  dione: { texture: "textures/dione.jpg", baseColor: [232, 232, 232], accent: [200, 200, 200], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 2.73692 },
  rhea: { texture: "textures/rhea.jpg", baseColor: [192, 192, 192], accent: [160, 160, 160], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 4.51750 },
  titan: { texture: "textures/titan.jpg", atmosphereTexture: "textures/titan_atmosphere.jpg", atmosphereOpacity: 0.4, baseColor: [255, 165, 0], accent: [200, 130, 0], emissive: false, style: "banded", obliquity: 0, rotationPeriod: 15.94542 },
  hyperion: { texture: "textures/hyperion.jpg", baseColor: [139, 115, 85], accent: [100, 85, 65], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 21.27661 },
  iapetus: { texture: "textures/iapetus.jpg", baseColor: [47, 79, 79], accent: [35, 60, 60], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 79.32154 },
  phoebe: { texture: "textures/phoebe.jpg", baseColor: [74, 74, 74], accent: [50, 50, 50], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 0.386 },
  janus: { texture: "textures/janus.jpg", baseColor: [169, 169, 169], accent: [140, 140, 140], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 0.69466 },
  epimetheus: { texture: "textures/epimetheus.jpg", baseColor: [128, 128, 128], accent: [100, 100, 100], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 0.69433 },
  atlas: { texture: "textures/atlas.jpg", baseColor: [222, 184, 135], accent: [180, 150, 100], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 0.60169 },
  prometheus: { texture: "textures/prometheus.jpg", baseColor: [205, 133, 63], accent: [160, 100, 50], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 0.61299 },
  pandora: { texture: "textures/pandora.jpg", baseColor: [210, 105, 30], accent: [160, 80, 25], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 0.62850 },
  uranus: { texture: "textures/uranus.jpg", baseColor: [180, 220, 230], accent: [140, 190, 210], emissive: false, style: "banded", obliquity: 97.77, rotationPeriod: 0.71833 },
  ariel: { texture: "textures/ariel.jpg", baseColor: [176, 224, 230], accent: [140, 190, 200], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 2.52038 },
  umbriel: { texture: "textures/umbirel.jpg", baseColor: [74, 74, 74], accent: [50, 50, 50], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 4.14418 },
  titania: { texture: "textures/titania.jpg", baseColor: [192, 192, 192], accent: [160, 160, 160], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 8.70587 },
  oberon: { texture: "textures/oberon.jpg", baseColor: [128, 128, 128], accent: [100, 100, 100], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 13.46323 },
  miranda: { texture: "textures/miranda.jpg", baseColor: [211, 211, 211], accent: [180, 180, 180], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 1.41348 },
  puck: { texture: "textures/puck.jpg", baseColor: [169, 169, 169], accent: [140, 140, 140], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 0.76183 },
  neptune: { texture: "textures/neptune.jpg", baseColor: [65, 105, 225], accent: [45, 85, 200], emissive: false, style: "banded", obliquity: 28.32, rotationPeriod: 0.67125 },
  triton: { texture: "textures/triton.jpg", baseColor: [224, 255, 255], accent: [200, 235, 235], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 5.87685 },
  nereid: { texture: "textures/nereid.jpg", baseColor: [176, 196, 222], accent: [140, 160, 190], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 360.14 },
  proteus: { texture: "textures/proteus.jpg", baseColor: [105, 105, 105], accent: [80, 80, 80], emissive: false, style: "cratered", obliquity: 0, rotationPeriod: 1.12231 },
  pluto: { texture: "textures/pluto.jpg", baseColor: [222, 184, 135], accent: [180, 150, 100], emissive: false, style: "cratered", obliquity: 122.53, rotationPeriod: 6.38723 },
};

const TEX_SIZE = 512;
const textureCache = {};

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
  const defaults = BODY_DEFAULTS[bodyId];
  if (!defaults) {
    ctx.fillStyle = "#888888";
    ctx.fillRect(0, 0, TEX_SIZE, TEX_SIZE);
    const tex = new THREE.CanvasTexture(canvas);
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

  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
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

const textureLoader = new THREE.TextureLoader();
const realTextureCache = {};
const atmosphereTextureCache = {};

function loadRealTexture(bodyId) {
  if (realTextureCache[bodyId] !== undefined) return realTextureCache[bodyId];
  const defaults = BODY_DEFAULTS[bodyId];
  if (!defaults?.texture) return null;

  realTextureCache[bodyId] = null;
  textureLoader.load(
    defaults.texture,
    (tex) => {
      tex.colorSpace = THREE.SRGBColorSpace;
      realTextureCache[bodyId] = tex;
    },
    undefined,
    () => {
      realTextureCache[bodyId] = false;
    },
  );
  return null;
}

function loadAtmosphereTexture(bodyId, onLoaded) {
  const defaults = BODY_DEFAULTS[bodyId];
  if (!defaults?.atmosphereTexture) return;
  if (atmosphereTextureCache[bodyId] instanceof THREE.Texture) {
    onLoaded?.(atmosphereTextureCache[bodyId]);
    return;
  }
  if (atmosphereTextureCache[bodyId] === null) {
    requestAnimationFrame(() => loadAtmosphereTexture(bodyId, onLoaded));
    return;
  }
  atmosphereTextureCache[bodyId] = null;
  textureLoader.load(
    defaults.atmosphereTexture,
    (tex) => {
      tex.colorSpace = THREE.SRGBColorSpace;
      atmosphereTextureCache[bodyId] = tex;
      onLoaded?.(tex);
    },
    undefined,
    () => {
      atmosphereTextureCache[bodyId] = false;
    },
  );
}

const objLoader = new OBJLoader();
/** Cache: modelPath -> { object, maxDim } (unscaled) */
const modelCache = new Map();

function loadBodyModel(bodyId, modelPath, sceneRadius, material, onLoaded) {
  const cached = modelCache.get(modelPath);
  if (cached) {
    const clone = cached.object.clone();
    clone.traverse((child) => {
      if (child.isMesh) {
        child.material = material.clone();
      }
    });
    const scale = sceneRadius / cached.maxDim;
    clone.scale.setScalar(scale);
    onLoaded(clone);
    return;
  }

  objLoader.load(
    modelPath,
    (obj) => {
      const box = new THREE.Box3().setFromObject(obj);
      const size = box.getSize(new THREE.Vector3());
      const maxDim = Math.max(size.x, size.y, size.z) || 1;
      const scale = sceneRadius / maxDim;

      const unscaled = obj.clone();
      modelCache.set(modelPath, { object: unscaled, maxDim });

      obj.traverse((child) => {
        if (child.isMesh) {
          child.material = material;
        }
      });
      obj.scale.setScalar(scale);
      onLoaded(obj);
    },
    undefined,
    () => {
      onLoaded(null);
    },
  );
}

export function createBodyMesh(bodyId, radiusKm, color, sceneScale) {
  const sceneRadius = radiusKm * sceneScale;
  const geometry = new THREE.SphereGeometry(sceneRadius, 48, 48);

  const defaults = BODY_DEFAULTS[bodyId];
  const fallbackTex = generateProceduralTexture(bodyId);
  let material;

  if (defaults?.emissive) {
    material = new THREE.MeshBasicMaterial({ map: fallbackTex });
  } else {
    material = new THREE.MeshStandardMaterial({
      map: fallbackTex,
      roughness: 0.85,
      metalness: 0.05,
    });
  }

  loadRealTexture(bodyId);

  const mesh = new THREE.Group();
  const rotPeriodSec = (defaults?.rotationPeriod ?? 1) * 86400;
  mesh.userData = { bodyId, radiusKm, baseScale: 1, rotationPeriodSec: rotPeriodSec };

  if (defaults?.obliquity != null) {
    mesh.rotation.x = THREE.MathUtils.degToRad(defaults.obliquity);
  }

  const modelPath = BODY_MODELS[bodyId];
  if (modelPath) {
    const spherePlaceholder = new THREE.Mesh(geometry, material.clone());
    mesh.add(spherePlaceholder);

    loadBodyModel(bodyId, modelPath, sceneRadius, material, (modelMesh) => {
      if (modelMesh) {
        spherePlaceholder.visible = false;
        mesh.add(modelMesh);
      }
    });
  } else {
    mesh.add(new THREE.Mesh(geometry, material));
  }

  const checkTexture = () => {
    const real = realTextureCache[bodyId];
    if (real instanceof THREE.Texture) {
      material.map = real;
      material.needsUpdate = true;
    } else if (real === null) {
      requestAnimationFrame(checkTexture);
    }
  };
  requestAnimationFrame(checkTexture);

  if (defaults?.atmosphereTexture) {
    const atmosphereRadius = sceneRadius * 1.02;
    const atmGeom = new THREE.SphereGeometry(atmosphereRadius, 48, 48);
    const atmosphereOpacity = defaults.atmosphereOpacity ?? 0.35;
    const atmMat = new THREE.MeshStandardMaterial({
      transparent: true,
      opacity: atmosphereOpacity,
      depthWrite: false,
      roughness: 1.0,
      metalness: 0.0,
      side: THREE.FrontSide,
    });
    const atmMesh = new THREE.Mesh(atmGeom, atmMat);
    mesh.add(atmMesh);
    loadAtmosphereTexture(bodyId, (tex) => {
      atmMat.map = tex;
      atmMat.needsUpdate = true;
    });
  }

  return mesh;
}
