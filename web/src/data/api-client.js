const API_BASE = "/api";

function extractErrorDetail(payload) {
  if (payload == null) return "";
  if (typeof payload === "string") return payload;

  if (typeof payload === "object") {
    if (typeof payload.detail === "string") return payload.detail;
    if (Array.isArray(payload.detail)) return JSON.stringify(payload.detail);
    try {
      return JSON.stringify(payload);
    } catch {
      return String(payload);
    }
  }

  return String(payload);
}

async function readErrorDetail(response) {
  const contentType = (response.headers.get("content-type") || "").toLowerCase();

  try {
    if (contentType.includes("application/json") || contentType.includes("+json")) {
      const payload = await response.json();
      return extractErrorDetail(payload);
    }

    const text = await response.text();
    return text ? text.trim() : "";
  } catch {
    return "";
  }
}

async function parseResponseJson(response, path) {
  if (response.status === 204) return null;

  try {
    return await response.json();
  } catch (error) {
    const message = error instanceof Error ? error.message : String(error);
    throw new Error(`Invalid JSON response from ${path}: ${message}`);
  }
}

async function request(path, options = {}) {
  let response;

  try {
    response = await fetch(`${API_BASE}${path}`, options);
  } catch (error) {
    const message = error instanceof Error ? error.message : String(error);
    throw new Error(`Network error while requesting ${path}: ${message}`);
  }

  if (!response.ok) {
    const status = `${response.status} ${response.statusText}`.trim();
    const detail = await readErrorDetail(response);
    const suffix = detail ? `: ${detail}` : "";
    throw new Error(`Request failed for ${path} (${status})${suffix}`);
  }

  return parseResponseJson(response, path);
}

function postJson(path, body) {
  return request(path, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(body),
  });
}

export function fetchModels() {
  return request("/models");
}

export function fetchBodies() {
  return request("/bodies");
}

export function runSimulation(body) {
  return postJson("/simulate", body);
}

export function fetchEphemeris(body) {
  return postJson("/ephemeris", body);
}

export function fetchLambertTransfer(body) {
  return postJson("/transfers/lambert", body);
}

export function fetchLambertPorkchop(body) {
  return postJson("/transfers/lambert/porkchop", body);
}

export function fetchReframe(frameType, referenceBody, frameParams = {}) {
  return postJson("/reframe", {
    frame_type: frameType,
    reference_body: referenceBody,
    frame_params: frameParams,
  });
}

export function fetchCr3bpLibrationPoints(system) {
  return postJson("/cr3bp/libration-points", typeof system === "string" ? { system } : system);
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

export function fetchTisserandGraph(body) {
  return postJson("/transfers/tisserand", body);
}

export function fetchFlyby(body) {
  return postJson("/transfers/flyby", body);
}

export function fetchMGAEnumerate(body) {
  return postJson("/transfers/mga/enumerate", body);
}

export function fetchMGADSMOptimize(body) {
  return postJson("/transfers/mgadsm/optimize", body);
}

export function fetchMGAOptimize(body) {
  return postJson("/transfers/mga/optimize", body);
}

export function fetchMGAPropagate(body) {
  return postJson("/transfers/mga/propagate", body);
}
