import { toTitleCase } from "./parsers.js";

export function getBodyName(body) {
  if (!body) return "";
  return body.id || body.name || "";
}

export function isAsteroidBodyId(bodyId) {
  return /^ast_\d+$/i.test(String(bodyId || ""));
}

export function isCometBodyId(bodyId) {
  return String(bodyId || "").startsWith("comet_");
}

export function isGroundStationId(bodyId) {
  return String(bodyId || "").startsWith("gs_");
}

export function getAsteroidBodyNumber(bodyId) {
  const match = /^ast_(\d+)$/i.exec(String(bodyId || ""));
  return match ? parseInt(match[1], 10) : null;
}

function formatBodyId(bodyId) {
  return String(bodyId || "")
    .split("_")
    .filter(Boolean)
    .map((part) => toTitleCase(part))
    .join(" ");
}

export function getBodyDisplayName(bodyOrId, bodyCatalog = []) {
  if (bodyOrId && typeof bodyOrId === "object") {
    const id = getBodyName(bodyOrId);
    const explicitName = typeof bodyOrId.name === "string" ? bodyOrId.name.trim() : "";
    if (explicitName) return explicitName;
    if (isAsteroidBodyId(id)) {
      const asteroidNumber = getAsteroidBodyNumber(id);
      return asteroidNumber != null ? `Asteroid ${asteroidNumber}` : formatBodyId(id);
    }
    return formatBodyId(id);
  }

  const id = String(bodyOrId || "").trim();
  if (!id) return "";

  const normalizedId = id.toLowerCase();
  const catalogHit = Array.isArray(bodyCatalog)
    ? bodyCatalog.find((body) => getBodyName(body) === normalizedId)
    : null;
  if (catalogHit) {
    return getBodyDisplayName(catalogHit);
  }

  if (isAsteroidBodyId(normalizedId)) {
    const asteroidNumber = getAsteroidBodyNumber(normalizedId);
    return asteroidNumber != null ? `Asteroid ${asteroidNumber}` : formatBodyId(normalizedId);
  }
  return formatBodyId(normalizedId);
}

export function getBodyMu(name, bodyCatalog, bodyMuFallback) {
  const key = (name || "").toLowerCase();
  const hit = bodyCatalog.find((body) => getBodyName(body) === key);
  if (hit && Number.isFinite(hit.mu)) return hit.mu;
  return bodyMuFallback[key];
}

export function getCr3bpSystemSpec(systemId, cr3bpSystems) {
  return cr3bpSystems.find((spec) => spec.id === systemId) || cr3bpSystems[0];
}

export function computeCr3bpMu(systemId, bodyCatalog, bodyMuFallback, cr3bpSystems) {
  const spec = getCr3bpSystemSpec(systemId, cr3bpSystems);
  const muPrimary = getBodyMu(spec.primary, bodyCatalog, bodyMuFallback);
  const muSecondary = getBodyMu(spec.secondary, bodyCatalog, bodyMuFallback);
  return muSecondary / (muPrimary + muSecondary);
}

/**
 * Patched-conics central body for Lambert (matches server `infer_central_body`).
 * Uses `orbital_parent_key` from the body catalog when present; otherwise "sun".
 */
export function inferLambertCentralBody(departureId, arrivalId, bodyCatalog = []) {
  const dep = String(departureId || "").trim().toLowerCase();
  const arr = String(arrivalId || "").trim().toLowerCase();
  if (!dep || !arr || dep === arr) return "sun";
  if (dep === "sun" || arr === "sun") return "sun";

  const find = (id) =>
    Array.isArray(bodyCatalog) ? bodyCatalog.find((b) => getBodyName(b) === id) : null;
  const d = find(dep);
  const a = find(arr);
  if (!d || !a) return "sun";

  const p = (b) => (b && b.orbital_parent_key ? String(b.orbital_parent_key).trim().toLowerCase() : null);
  const pD = p(d);
  const pA = p(a);

  if (pA === dep) return dep;
  if (pD === arr) return arr;
  if (pD && pA && pD === pA && pD !== "sun") return pD;
  if (pD === "sun" && pA === "sun") return "sun";
  return "sun";
}
