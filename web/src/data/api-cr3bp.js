import { postJson } from "./api-base.js";

export function fetchCr3bpLibrationPoints(system) {
  return postJson("/cr3bp/libration-points", typeof system === "string" ? { system } : system);
}

/** Libration points for many systems in one request (artifact preload). */
export function fetchCr3bpLibrationPointsBulk(body) {
  return postJson("/cr3bp/libration-points/bulk", body);
}

export function fetchCr3bpInitialCondition(body) {
  return postJson("/cr3bp/initial-conditions", body);
}

export function fetchCr3bpOrbitFamily(body) {
  return postJson("/cr3bp/orbit-family", body);
}

export function fetchCr3bpManifold(body) {
  return postJson("/cr3bp/manifold", body);
}

export function fetchCr3bpCenterManifold(body) {
  return postJson("/cr3bp/center-manifold", body);
}

export function fetchCr3bpCenterManifoldMap(body) {
  return postJson("/cr3bp/center-manifold-map", body);
}

export function fetchCr3bpCenterManifoldMapLiftPoint(body) {
  return postJson("/cr3bp/center-manifold-map/lift-point", body);
}

export function fetchCr3bpHeteroclinicConnections(body) {
  return postJson("/cr3bp/heteroclinic-connections", body);
}
