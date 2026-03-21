/**
 * Shared maneuver state for scripting and interactive UIs.
 * Maneuvers: { id, trigger_type, epoch, event_condition, event_occurrence,
 *              event_offset, event_threshold, event_direction, event_body,
 *              delta_v: [vx, vy, vz], frame }
 * Epoch is in seconds from t0 (simulation start).
 * trigger_type: "epoch" (default) or "event".
 */

import { createStore } from "./store.js";

/** All supported event conditions. */
export const EVENT_CONDITIONS = [
  { id: "periapsis", label: "Periapsis", tier: 1 },
  { id: "apoapsis", label: "Apoapsis", tier: 1 },
  { id: "ascending_node", label: "Ascending Node", tier: 1 },
  { id: "descending_node", label: "Descending Node", tier: 1 },
  { id: "true_anomaly", label: "True Anomaly", tier: 2, hasThreshold: true, thresholdLabel: "Angle (deg)", thresholdDefault: 90 },
  { id: "radius", label: "Radius Crossing", tier: 2, hasThreshold: true, thresholdLabel: "Radius (km)", thresholdDefault: 7000, hasDirection: true },
  { id: "closest_approach", label: "Closest Approach", tier: 3, hasBody: true },
  { id: "soi_entry", label: "SOI Entry", tier: 3, hasBody: true, hasSoiRadius: true },
  { id: "soi_exit", label: "SOI Exit", tier: 3, hasBody: true, hasSoiRadius: true },
  { id: "eclipse_entry", label: "Eclipse Entry", tier: 3, hasBody: true },
  { id: "eclipse_exit", label: "Eclipse Exit", tier: 3, hasBody: true },
];

const store = createStore([]);

let _idCounter = 0;
function nextManeuverID() {
  return (typeof crypto !== "undefined" && crypto.randomUUID)
    ? crypto.randomUUID()
    : `m-${Date.now().toString(36)}-${(++_idCounter).toString(36)}`;
}

const VALID_TRIGGER_TYPES = new Set(["epoch", "event"]);

function normalizeManeuver(m, index) {
  const tt = VALID_TRIGGER_TYPES.has(m.trigger_type) ? m.trigger_type : "epoch";
  return {
    id: m.id ?? `m${index}`,
    spacecraft_id: m.spacecraft_id || null,
    trigger_type: tt,
    epoch: Number(m.epoch ?? 0),
    event_condition: m.event_condition || "periapsis",
    event_occurrence: Number(m.event_occurrence ?? 1),
    event_offset: Number(m.event_offset ?? 0),
    event_threshold: m.event_threshold != null ? Number(m.event_threshold) : null,
    event_direction: m.event_direction || "either",
    event_body: m.event_body || null,
    event_soi_radius: m.event_soi_radius != null ? Number(m.event_soi_radius) : null,
    delta_v: Array.isArray(m.delta_v) ? m.delta_v.map(Number) : [0, 0, 0],
    frame: m.frame || "inertial",
    frame_origin_body: m.frame_origin_body || null,
  };
}

export function getManeuvers() {
  return [...store.getState()];
}

export function setManeuvers(list) {
  const normalized = (list || []).map((m, i) => normalizeManeuver(m, i));
  store.setState(normalized);
}

export function addManeuver(m) {
  const id = m.id ?? nextManeuverID();
  store.setState((prev) => [...prev, normalizeManeuver({ ...m, id }, prev.length)]);
  return id;
}

export function updateManeuver(id, m) {
  store.setState((prev) => {
    const idx = prev.findIndex((x) => x.id === id);
    if (idx < 0) return prev;
    const updated = [...prev];
    const existing = updated[idx];
    updated[idx] = {
      ...existing,
      ...Object.fromEntries(
        Object.entries(m).filter(([, v]) => v !== undefined),
      ),
      id,
    };
    return updated;
  });
}

export function removeManeuver(id) {
  store.setState((prev) => prev.filter((x) => x.id !== id));
}

export function reorderManeuvers(fromIndex, toIndex) {
  if (fromIndex === toIndex || fromIndex < 0 || toIndex < 0) return;
  store.setState((prev) => {
    const list = [...prev];
    const [removed] = list.splice(fromIndex, 1);
    list.splice(toIndex, 0, removed);
    return list;
  });
}

export function clearManeuvers() {
  store.setState([]);
}

export function clearManeuversForSpacecraft(spacecraftId) {
  store.setState((prev) => prev.filter((m) => m.spacecraft_id !== spacecraftId));
}

export function subscribe(callback) {
  return store.subscribe(() => callback());
}
