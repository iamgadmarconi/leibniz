import {
  GROUND_TRACK_TEXTURES,
  GROUND_TRACK_NIGHT_TEXTURES,
  BACKDROP_BLEND_WIDTH,
  BACKDROP_BLEND_HEIGHT,
  TWILIGHT_HALF_BAND_DEG,
} from "./constants.js";
import {
  getBackdropSourceCandidates,
  getAssetLabel,
  angularDistanceDeg,
  smoothstep,
} from "./utils.js";

export const textureImagePromiseCache = new Map();
export const blendedBackdropPromiseCache = new Map();
export const blendedBackdropSourceCache = new Map();

export const blendCanvas = typeof document !== "undefined" ? document.createElement("canvas") : null;
export const blendCtx = blendCanvas ? blendCanvas.getContext("2d", { willReadFrequently: true }) : null;
if (blendCanvas) {
  blendCanvas.width = BACKDROP_BLEND_WIDTH;
  blendCanvas.height = BACKDROP_BLEND_HEIGHT;
}

export function loadTextureImage(source) {
  if (!source) return Promise.resolve(null);
  if (textureImagePromiseCache.has(source)) return textureImagePromiseCache.get(source);

  const promise = new Promise((resolve) => {
    const img = new Image();
    img.decoding = "async";
    img.onload = () => resolve(img);
    img.onerror = () => resolve(null);
    img.src = source;
  });

  textureImagePromiseCache.set(source, promise);
  return promise;
}

export async function loadTextureImageWithFallback(sources) {
  const candidates = Array.isArray(sources) ? sources : [sources];
  const resolved = candidates.flatMap((s) => getBackdropSourceCandidates(s));
  for (const src of resolved) {
    const img = await loadTextureImage(src);
    if (img) return img;
  }
  return null;
}

export async function buildBlendedBackdropSource(referenceBody, idx, subsolarLon, subsolarLat) {
  if (!blendCanvas || !blendCtx) return "";
  const dayCandidates = getBackdropSourceCandidates(GROUND_TRACK_TEXTURES[referenceBody]);
  const nightCandidates = getBackdropSourceCandidates(GROUND_TRACK_NIGHT_TEXTURES[referenceBody]);
  if (!dayCandidates.length || !nightCandidates.length) return dayCandidates[0] || "";

  const dayImg = await loadTextureImageWithFallback(dayCandidates);
  const nightImg = await loadTextureImageWithFallback(nightCandidates);
  if (!dayImg || !nightImg) return dayCandidates[0] || "";

  const w = blendCanvas.width;
  const h = blendCanvas.height;
  blendCtx.clearRect(0, 0, w, h);
  blendCtx.drawImage(dayImg, 0, 0, w, h);
  const dayData = blendCtx.getImageData(0, 0, w, h);

  blendCtx.clearRect(0, 0, w, h);
  blendCtx.drawImage(nightImg, 0, 0, w, h);
  const nightData = blendCtx.getImageData(0, 0, w, h);

  const out = blendCtx.createImageData(w, h);
  for (let y = 0; y < h; y += 1) {
    const lat = 90 - (y / (h - 1)) * 180;
    for (let x = 0; x < w; x += 1) {
      const lon = (x / (w - 1)) * 360 - 180;
      const gamma = angularDistanceDeg(lon, lat, subsolarLon, subsolarLat);
      const nightMix = smoothstep(90 - TWILIGHT_HALF_BAND_DEG, 90 + TWILIGHT_HALF_BAND_DEG, gamma);
      const i = (y * w + x) * 4;
      out.data[i] = Math.round(dayData.data[i] * (1 - nightMix) + nightData.data[i] * nightMix);
      out.data[i + 1] = Math.round(dayData.data[i + 1] * (1 - nightMix) + nightData.data[i + 1] * nightMix);
      out.data[i + 2] = Math.round(dayData.data[i + 2] * (1 - nightMix) + nightData.data[i + 2] * nightMix);
      out.data[i + 3] = 255;
    }
  }
  blendCtx.putImageData(out, 0, 0);
  const dataUrl = blendCanvas.toDataURL("image/jpeg", 0.9);
  blendedBackdropSourceCache.set(`${referenceBody}:${idx}`, dataUrl);
  return dataUrl;
}

export async function preloadPlotAssets({ onProgress } = {}) {
  const sources = [
    ...Object.values(GROUND_TRACK_TEXTURES),
    ...Object.values(GROUND_TRACK_NIGHT_TEXTURES),
  ]
    .flatMap((source) => getBackdropSourceCandidates(source))
    .filter(Boolean);
  const uniqueSources = [...new Set(sources)];
  const total = uniqueSources.length;
  let completed = 0;

  if (total === 0) {
    onProgress?.({ completed: 0, total: 0, label: "textures" });
    return [];
  }

  return Promise.all(uniqueSources.map(async (source) => {
    const image = await loadTextureImage(source);
    completed += 1;
    onProgress?.({ completed, total, label: getAssetLabel(source) });
    return image;
  }));
}
