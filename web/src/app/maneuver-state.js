/**
 * Shared maneuver state for scripting and interactive UIs.
 * Maneuvers: { id, trigger_type, epoch, event_condition, event_occurrence,
 *              event_offset, event_threshold, event_direction, event_body,
 *              delta_v: [vx, vy, vz], frame }
 * Epoch is in seconds from t0 (simulation start).
 * trigger_type: "epoch" (default) or "event".
 */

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

let maneuvers = [];
const listeners = new Set();

function notify() {
  for (const cb of listeners) cb();
}

const VALID_TRIGGER_TYPES = new Set(["epoch", "event"]);

function normalizeManeuver(m, index) {
  const tt = VALID_TRIGGER_TYPES.has(m.trigger_type) ? m.trigger_type : "epoch";
  return {
    id: m.id ?? `m${index}`,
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
  };
}

export function getManeuvers() {
  return [...maneuvers];
}

export function setManeuvers(list) {
  maneuvers = (list || []).map((m, i) => normalizeManeuver(m, i));
  notify();
}

export function addManeuver(m) {
  const id = m.id ?? `m${Date.now()}`;
  maneuvers = [...maneuvers, normalizeManeuver({ ...m, id }, maneuvers.length)];
  notify();
  return id;
}

export function updateManeuver(id, m) {
  const idx = maneuvers.findIndex((x) => x.id === id);
  if (idx < 0) return;
  maneuvers = [...maneuvers];
  const prev = maneuvers[idx];
  maneuvers[idx] = {
    ...prev,
    ...Object.fromEntries(
      Object.entries(m).filter(([, v]) => v !== undefined),
    ),
    id,
  };
  notify();
}

export function removeManeuver(id) {
  maneuvers = maneuvers.filter((x) => x.id !== id);
  notify();
}

export function reorderManeuvers(fromIndex, toIndex) {
  if (fromIndex === toIndex || fromIndex < 0 || toIndex < 0) return;
  const list = [...maneuvers];
  const [removed] = list.splice(fromIndex, 1);
  list.splice(toIndex, 0, removed);
  maneuvers = list;
  notify();
}

export function clearManeuvers() {
  maneuvers = [];
  notify();
}

export function subscribe(callback) {
  listeners.add(callback);
  return () => listeners.delete(callback);
}
