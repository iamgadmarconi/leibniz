export const API_BASE = "/api";

// ── Response cache for stable GET endpoints ──────────────────────────────────

const responseCache = new Map();

/**
 * Cache a response for a given key with a TTL.
 * @param {string} key
 * @param {*} data
 * @param {number} ttlMs - time-to-live in milliseconds (default 5 min)
 */
export function cacheSet(key, data, ttlMs = 5 * 60 * 1000) {
  responseCache.set(key, { data, expiresAt: Date.now() + ttlMs });
}

export function cacheGet(key) {
  const entry = responseCache.get(key);
  if (!entry) return undefined;
  if (Date.now() > entry.expiresAt) {
    responseCache.delete(key);
    return undefined;
  }
  return entry.data;
}

export function cacheClear() {
  responseCache.clear();
}

// ── Error extraction ─────────────────────────────────────────────────────────

export function extractErrorDetail(payload) {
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

export async function readErrorDetail(response) {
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

export async function parseResponseJson(response, path) {
  if (response.status === 204) return null;

  try {
    return await response.json();
  } catch (error) {
    const message = error instanceof Error ? error.message : String(error);
    throw new Error(`Invalid JSON response from ${path}: ${message}`);
  }
}

// ── Core request function ────────────────────────────────────────────────────

export async function request(path, options = {}) {
  let response;

  try {
    response = await fetch(`${API_BASE}${path}`, options);
  } catch (error) {
    if (error instanceof DOMException && error.name === "AbortError") {
      throw error;
    }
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

export function postJson(path, body, { signal } = {}) {
  return request(path, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(body),
    signal,
  });
}

/**
 * POST JSON body, accept binary (LBE) or JSON response.
 * Returns { binary: true, arrayBuffer } for LBE responses,
 * or the parsed JSON object for JSON responses.
 */
export async function postBinary(path, body, { signal } = {}) {
  let response;
  try {
    response = await fetch(`${API_BASE}${path}`, {
      method: "POST",
      headers: {
        "Content-Type": "application/json",
        "Accept": "application/x-leibniz-binary, application/json",
      },
      body: JSON.stringify(body),
      signal,
    });
  } catch (error) {
    if (error instanceof DOMException && error.name === "AbortError") throw error;
    const message = error instanceof Error ? error.message : String(error);
    throw new Error(`Network error while requesting ${path}: ${message}`);
  }

  if (!response.ok) {
    const status = `${response.status} ${response.statusText}`.trim();
    const detail = await readErrorDetail(response);
    const suffix = detail ? `: ${detail}` : "";
    throw new Error(`Request failed for ${path} (${status})${suffix}`);
  }

  const contentType = response.headers.get("content-type") || "";
  if (contentType.includes("x-leibniz-binary")) {
    return { binary: true, arrayBuffer: await response.arrayBuffer() };
  }
  return parseResponseJson(response, path);
}

/**
 * GET with session-level caching. Avoids re-fetching stable data
 * (e.g. model catalog, body catalog) within the same session.
 */
export async function cachedGet(path, { signal, ttlMs } = {}) {
  const cached = cacheGet(path);
  if (cached !== undefined) return cached;
  const data = await request(path, { signal });
  cacheSet(path, data, ttlMs);
  return data;
}

// ── Abortable request helpers ────────────────────────────────────────────────

/**
 * Create a cancellable request wrapper. Calling the returned function again
 * aborts the previous in-flight request for the same slot.
 *
 * Usage:
 *   const runSim = createAbortable((signal, payload) => postJson("/simulate", payload, { signal }));
 *   runSim(payload);  // first call
 *   runSim(payload2); // aborts first, starts second
 */
export function createAbortable(fn) {
  let controller = null;
  return function abortableCall(...args) {
    if (controller) controller.abort();
    controller = new AbortController();
    const { signal } = controller;
    return fn(signal, ...args).finally(() => {
      controller = null;
    });
  };
}
