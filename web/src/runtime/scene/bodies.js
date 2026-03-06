import * as THREE from "three";

export const MIN_PIXEL_SIZE = 6;

export const BODY_DEFAULTS = {
  sun: { texture: "textures/8k_sun.jpg", baseColor: [253, 184, 19], accent: [255, 120, 0], emissive: true, style: "star", obliquity: 7.25, rotationPeriod: 25.05 },
  mercury: { texture: "textures/8k_mercury.jpg", baseColor: [140, 126, 108], accent: [90, 80, 70], emissive: false, style: "cratered", obliquity: 0.034, rotationPeriod: 58.646 },
  venus: { texture: "textures/8k_venus_surface.jpg", atmosphereTexture: "textures/4k_venus_atmosphere.jpg", atmosphereOpacity: 0.55, baseColor: [232, 205, 160], accent: [200, 170, 120], emissive: false, style: "banded", obliquity: 177.36, rotationPeriod: 243.023 },
  earth: { texture: "textures/8k_earth_daymap.jpg", atmosphereTexture: "textures/8k_earth_clouds.jpg", atmosphereOpacity: 0.35, baseColor: [43, 101, 236], accent: [34, 139, 34], emissive: false, style: "earthlike", obliquity: 23.44, rotationPeriod: 0.99727 },
  moon: { texture: "textures/8k_moon.jpg", baseColor: [180, 180, 180], accent: [120, 120, 120], emissive: false, style: "cratered", obliquity: 6.68, rotationPeriod: 27.322 },
  mars: { texture: "textures/8k_mars.jpg", baseColor: [193, 68, 14], accent: [160, 50, 10], emissive: false, style: "banded", obliquity: 25.19, rotationPeriod: 1.02596 },
  jupiter: { texture: "textures/8k_jupiter.jpg", baseColor: [210, 165, 120], accent: [180, 130, 80], emissive: false, style: "banded", obliquity: 3.13, rotationPeriod: 0.41354 },
  saturn: { texture: "textures/8k_saturn.jpg", baseColor: [240, 220, 180], accent: [200, 170, 130], emissive: false, style: "banded", obliquity: 26.73, rotationPeriod: 0.44401 },
  uranus: { texture: "textures/2k_uranus.jpg", baseColor: [180, 220, 230], accent: [140, 190, 210], emissive: false, style: "banded", obliquity: 97.77, rotationPeriod: 0.71833 },
  neptune: { texture: "textures/2k_neptune.jpg", baseColor: [65, 105, 225], accent: [45, 85, 200], emissive: false, style: "banded", obliquity: 28.32, rotationPeriod: 0.67125 },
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

  const mesh = new THREE.Mesh(geometry, material);
  const rotPeriodSec = (defaults?.rotationPeriod ?? 1) * 86400;
  mesh.userData = { bodyId, radiusKm, baseScale: 1, rotationPeriodSec: rotPeriodSec };

  if (defaults?.obliquity != null) {
    mesh.rotation.x = THREE.MathUtils.degToRad(defaults.obliquity);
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
