/**
 * Shared utility functions used across the frontend.
 */

import { getBodyCatalog } from "./state.js";
import { getBodyDisplayName } from "../features/simulation-form/body-systems.js";

const FALLBACK_BODY_IDS = [
  "mercury", "venus", "earth", "moon", "mars", "phobos", "deimos",
  "jupiter", "io", "europa", "ganymede", "callisto",
  "saturn", "titan", "enceladus", "uranus", "neptune", "triton", "pluto",
];

// ---------------------------------------------------------------------------
// DOM helpers
// ---------------------------------------------------------------------------

export function el(tag, className, text) {
  const e = document.createElement(tag);
  if (className) e.className = className;
  if (text) e.textContent = text;
  return e;
}

export function escapeHtml(value) {
  return String(value ?? "")
    .replaceAll("&", "&amp;")
    .replaceAll("<", "&lt;")
    .replaceAll(">", "&gt;")
    .replaceAll('"', "&quot;")
    .replaceAll("'", "&#39;");
}

// ---------------------------------------------------------------------------
// Number parsing
// ---------------------------------------------------------------------------

export function parseNum(val, fallback = 0) {
  const n = Number(val);
  return Number.isFinite(n) ? n : fallback;
}

export function parsePositiveNumber(value, fallback = null) {
  const num = Number(value);
  if (!Number.isFinite(num) || num <= 0) return fallback;
  return num;
}

export function parseInteger(value, fallback = null) {
  const num = Number.parseInt(String(value), 10);
  if (!Number.isFinite(num)) return fallback;
  return num;
}

// ---------------------------------------------------------------------------
// Body catalog helpers
// ---------------------------------------------------------------------------

export function getBodyOptions(catalog) {
  if (Array.isArray(catalog) && catalog.length > 0) {
    return catalog
      .map((b) => ({ id: (b.id || b.name || "").toString().toLowerCase().trim() }))
      .filter((b) => b.id && b.id !== "sun" && !/^ast_\d+$/i.test(b.id) && !/^comet_/i.test(b.id));
  }
  return FALLBACK_BODY_IDS.map((id) => ({ id }));
}

export function buildBodySelectOptions(selectedBody, catalog) {
  const bodies = getBodyOptions(catalog);
  const selNorm = selectedBody ? String(selectedBody).toLowerCase().trim() : "";
  const emptyOpt = `<option value="">Select body\u2026</option>`;
  let options = bodies
    .map((b) => {
      const label = getBodyDisplayName(b.id, catalog);
      const val = b.id;
      const sel = selNorm && val === selNorm ? " selected" : "";
      return `<option value="${escapeHtml(val)}"${sel}>${escapeHtml(label)}</option>`;
    })
    .join("");
  if (selNorm && !bodies.some((b) => b.id === selNorm)) {
    const label = getBodyDisplayName(selNorm, catalog);
    options = `<option value="${escapeHtml(selNorm)}" selected>${escapeHtml(label || selNorm)}</option>` + options;
  }
  return emptyOpt + options;
}
