export function normalizeFrameType(frameType) {
  if (!frameType) return "body_inertial";
  return frameType;
}

export function getGroundTrackFrameMode(frameType) {
  const normalized = normalizeFrameType(frameType);
  if (normalized === "body_fixed_rotating") return "body_fixed";
  if (normalized === "body_orbital_rotating") return "orbital_rotating";
  if (normalized === "cr3bp_rotating") return "orbital_rotating";
  return "inertial";
}

export function getRequiredElement(root, id) {
  const el = root.getElementById(id);
  if (!el) throw new Error(`Missing required element #${id}`);
  return el;
}

export function getOptionalElement(root, id) {
  return root.getElementById(id);
}

export function findGraphDiv(el) {
  if (!el) return null;
  let node = el;
  while (node) {
    if (node.classList?.contains("js-plotly-plot") && node._fullLayout) return node;
    node = node.parentElement;
  }
  return null;
}

export function getStateLabels(dim, baseStateNames) {
  return Array.from({ length: dim }, (_, idx) => baseStateNames[idx] || `y[${idx}]`);
}

export function getDefaultPhaseYIndex(dim) {
  if (dim <= 1) return 0;
  return dim > 3 ? 3 : 1;
}

export function parseAxisIndex(value, fallback, dim) {
  const idx = parseInt(value, 10);
  if (Number.isNaN(idx)) return fallback;
  return Math.max(0, Math.min(dim - 1, idx));
}

export function findNearestTimeIndex(times, t) {
  if (!times || times.length === 0) return 0;
  const lastIdx = times.length - 1;
  if (t <= times[0]) return 0;
  if (t >= times[lastIdx]) return lastIdx;

  let lo = 0;
  let hi = lastIdx;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (times[mid] <= t) lo = mid;
    else hi = mid;
  }
  return Math.abs(times[lo] - t) <= Math.abs(times[hi] - t) ? lo : hi;
}

export function clampAngleDeg(angle) {
  if (!Number.isFinite(angle)) return 0;
  let wrapped = angle;
  while (wrapped > 180) wrapped -= 360;
  while (wrapped < -180) wrapped += 360;
  return wrapped;
}

export function clamp01(v) {
  return Math.max(0, Math.min(1, v));
}

export function smoothstep(edge0, edge1, x) {
  if (edge1 <= edge0) return x < edge0 ? 0 : 1;
  const t = clamp01((x - edge0) / (edge1 - edge0));
  return t * t * (3 - 2 * t);
}

/**
 * Night blend factor [0 = day … 1 = night] from dot product `cosSep` of unit directions
 * (same as cos(angular separation)). Edges are cos((90±twilight)°); precompute once per blend.
 */
export function nightMixFromCosSepEdges(cosSep, edgeCosNightward, edgeCosDayward) {
  const c = cosSep <= -1 ? -1 : cosSep >= 1 ? 1 : cosSep;
  return 1 - smoothstep(edgeCosNightward, edgeCosDayward, c);
}

/** Convenience when edges are not hoisted (e.g. tests). */
export function nightMixFromCosSep(cosSep, twilightHalfBandDeg) {
  const RAD = Math.PI / 180;
  const edgeCosNightward = Math.cos((90 + twilightHalfBandDeg) * RAD);
  const edgeCosDayward = Math.cos((90 - twilightHalfBandDeg) * RAD);
  return nightMixFromCosSepEdges(cosSep, edgeCosNightward, edgeCosDayward);
}

export function angularDistanceDeg(lonA, latA, lonB, latB) {
  const r = Math.PI / 180;
  const p1 = latA * r;
  const p2 = latB * r;
  const dLon = (lonA - lonB) * r;
  const c = Math.sin(p1) * Math.sin(p2) + Math.cos(p1) * Math.cos(p2) * Math.cos(dLon);
  return (Math.acos(Math.max(-1, Math.min(1, c))) * 180) / Math.PI;
}

export function vecComponent(sample, component) {
  const x = sample[0] ?? 0;
  const y = sample[1] ?? 0;
  const z = sample[2] ?? 0;
  if (component === "ax") return x;
  if (component === "ay") return y;
  if (component === "az") return z;
  return Math.hypot(x, y, z);
}

export function componentAxisLabel(component) {
  if (component === "ax") return "ax";
  if (component === "ay") return "ay";
  if (component === "az") return "az";
  return "|a|";
}

export function formatTimeSeconds(t) {
  if (!Number.isFinite(t) || t < 0) return null;
  if (t < 60) return t.toFixed(2) + " s";
  if (t < 3600) return (t / 60).toFixed(2) + " min";
  if (t < 86400) return (t / 3600).toFixed(2) + " h";
  const d = Math.floor(t / 86400);
  const h = Math.floor((t % 86400) / 3600);
  const m = Math.floor((t % 3600) / 60);
  if (d > 0) return `${d}d ${h}h ${m}m`;
  return `${h}h ${m}m`;
}

export function isPointInSunlight(lonDeg, latDeg, subsolarLonDeg, subsolarLatDeg) {
  const toRad = (deg) => (deg * Math.PI) / 180;
  const slat = Math.sin(toRad(latDeg));
  const clat = Math.cos(toRad(latDeg));
  const sslat = Math.sin(toRad(subsolarLatDeg));
  const cslat = Math.cos(toRad(subsolarLatDeg));
  const dlon = toRad(subsolarLonDeg - lonDeg);
  const cosSep = slat * sslat + clat * cslat * Math.cos(dlon);
  return cosSep > 0;
}

export function resolveBackdropSource(source) {
  if (!source) return "";
  const raw = Array.isArray(source) ? source[0] : source;
  if (!raw) return "";
  if (typeof window === "undefined") return raw;
  try {
    return new URL(raw, window.location.href).href;
  } catch {
    return raw;
  }
}

export function getBackdropSourceCandidates(source) {
  const arr = Array.isArray(source) ? source : [source];
  return arr.filter(Boolean).map((s) => {
    if (typeof window === "undefined") return s;
    try {
      return new URL(s, window.location.href).href;
    } catch {
      return s;
    }
  });
}

export function getAssetLabel(source) {
  if (!source) return "texture";
  const normalized = String(source).replace(/\\/g, "/");
  const parts = normalized.split("/");
  return parts[parts.length - 1] || normalized;
}
