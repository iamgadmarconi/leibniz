import {
  GROUND_TRACK_TEXTURES,
  GROUND_TRACK_NIGHT_TEXTURES,
  BACKDROP_BLEND_WIDTH,
  BACKDROP_BLEND_HEIGHT,
  TWILIGHT_HALF_BAND_DEG,
} from "./constants.js";
import { getBackdropSourceCandidates, getAssetLabel, smoothstep } from "./utils.js";

export const textureImagePromiseCache = new Map();
export const blendedBackdropPromiseCache = new Map();
export const blendedBackdropSourceCache = new Map();

export const blendCanvas = typeof document !== "undefined" ? document.createElement("canvas") : null;
export const blendCtx = blendCanvas ? blendCanvas.getContext("2d", { willReadFrequently: true }) : null;
if (blendCanvas) {
  blendCanvas.width = BACKDROP_BLEND_WIDTH;
  blendCanvas.height = BACKDROP_BLEND_HEIGHT;
}

/** Reused output buffer to avoid allocating 2M+ RGBA bytes per blend. */
let blendOutputScratch = null;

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

export async function buildBlendedBackdropSource(referenceBody, backdropCacheKey, subsolarLon, subsolarLat) {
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

  if (!blendOutputScratch || blendOutputScratch.width !== w || blendOutputScratch.height !== h) {
    blendOutputScratch = blendCtx.createImageData(w, h);
  }
  const out = blendOutputScratch;
  const outU8 = out.data;
  const dayU8 = dayData.data;
  const nightU8 = nightData.data;

  const RAD = Math.PI / 180;
  const subsolarLonRad = subsolarLon * RAD;
  const sslat = Math.sin(subsolarLat * RAD);
  const cslat = Math.cos(subsolarLat * RAD);
  const invHm1 = h > 1 ? 1 / (h - 1) : 1;
  const invWm1 = w > 1 ? 1 / (w - 1) : 1;
  const twLo = 90 - TWILIGHT_HALF_BAND_DEG;
  const twHi = 90 + TWILIGHT_HALF_BAND_DEG;

  for (let y = 0; y < h; y += 1) {
    const lat = 90 - y * invHm1 * 180;
    const latRad = lat * RAD;
    const slat = Math.sin(latRad);
    const clat = Math.cos(latRad);
    const rowOff = y * w * 4;
    for (let x = 0; x < w; x += 1) {
      const lon = x * invWm1 * 360 - 180;
      const dlon = lon * RAD - subsolarLonRad;
      const cosSep = slat * sslat + clat * cslat * Math.cos(dlon);
      const c = cosSep <= -1 ? -1 : cosSep >= 1 ? 1 : cosSep;
      const gammaDeg = (Math.acos(c) * 180) / Math.PI;
      const nightMix = smoothstep(twLo, twHi, gammaDeg);
      const om = 1 - nightMix;
      const i = rowOff + x * 4;
      outU8[i] = Math.round(dayU8[i] * om + nightU8[i] * nightMix);
      outU8[i + 1] = Math.round(dayU8[i + 1] * om + nightU8[i + 1] * nightMix);
      outU8[i + 2] = Math.round(dayU8[i + 2] * om + nightU8[i + 2] * nightMix);
      outU8[i + 3] = 255;
    }
  }
  blendCtx.putImageData(out, 0, 0);
  const dataUrl = blendCanvas.toDataURL("image/jpeg", 0.9);
  blendedBackdropSourceCache.set(backdropCacheKey, dataUrl);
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
