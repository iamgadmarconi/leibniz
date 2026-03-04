export function getBodyName(body) {
  if (!body) return "";
  return body.id || body.name || "";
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
