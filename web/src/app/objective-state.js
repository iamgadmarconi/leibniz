/**
 * Reactive state for the mission script queue.
 *
 * The queue is an ordered list of items — either objectives ("do X") or
 * conditions ("wait for Y"). When "Plan All" is clicked, the queue is sent
 * as a Sequence to the backend, which threads state through each item.
 */

import { createStore } from "./store.js";

/** All supported objective types, grouped by tier for the UI selector. */
export const OBJECTIVE_TYPES = [
  // Tier 1: Element targeting
  { id: "set_apoapsis", label: "Set Apoapsis", tier: 1, group: "Orbit Adjustment" },
  { id: "set_periapsis", label: "Set Periapsis", tier: 1, group: "Orbit Adjustment" },
  { id: "set_semi_major_axis", label: "Set Semi-Major Axis", tier: 1, group: "Orbit Adjustment" },
  { id: "set_eccentricity", label: "Set Eccentricity", tier: 1, group: "Orbit Adjustment" },
  { id: "set_inclination", label: "Set Inclination", tier: 1, group: "Orbit Adjustment" },
  { id: "set_raan", label: "Set RAAN", tier: 1, group: "Orbit Adjustment" },
  { id: "set_arg_periapsis", label: "Set Arg. of Periapsis", tier: 1, group: "Orbit Adjustment" },
  { id: "set_period", label: "Set Orbital Period", tier: 1, group: "Orbit Adjustment" },
  { id: "circularize", label: "Circularize", tier: 1, group: "Orbit Adjustment" },
  { id: "target_orbit", label: "Target Orbit", tier: 1, group: "Orbit Adjustment" },
  // Tier 2: Transfers
  { id: "hohmann_transfer", label: "Hohmann Transfer", tier: 2, group: "Transfer" },
  { id: "bielliptic_transfer", label: "Bi-Elliptic Transfer", tier: 2, group: "Transfer" },
  { id: "phasing_maneuver", label: "Phasing Maneuver", tier: 2, group: "Transfer" },
  { id: "general_transfer", label: "General Transfer", tier: 2, group: "Transfer" },
  // Tier 3: Body-relative
  { id: "match_element", label: "Match Element of Body", tier: 3, group: "Body-Relative" },
  { id: "match_plane", label: "Match Orbital Plane", tier: 3, group: "Body-Relative" },
  { id: "coplanar_transfer", label: "Coplanar Transfer to Body", tier: 3, group: "Body-Relative" },
  { id: "rendezvous", label: "Rendezvous", tier: 3, group: "Body-Relative" },
  { id: "flyby", label: "Flyby", tier: 3, group: "Body-Relative" },
  { id: "orbit_insertion", label: "Orbit Insertion", tier: 3, group: "Body-Relative" },
  // Tier 4: Escape/Capture
  { id: "escape", label: "Escape", tier: 4, group: "Escape/Capture" },
  { id: "capture", label: "Capture", tier: 4, group: "Escape/Capture" },
];

/** Parameter definitions for each objective type. */
export const OBJECTIVE_PARAMS = {
  set_apoapsis: [
    { key: "target_km", label: "Target (km)", type: "number", default: 42164 },
    { key: "is_altitude", label: "Is Altitude", type: "checkbox", default: false, inline: true },
  ],
  set_periapsis: [
    { key: "target_km", label: "Target (km)", type: "number", default: 6578 },
    { key: "is_altitude", label: "Is Altitude", type: "checkbox", default: false, inline: true },
  ],
  set_semi_major_axis: [
    { key: "target_km", label: "Target SMA (km)", type: "number", default: 7000 },
  ],
  set_eccentricity: [
    { key: "target", label: "Target Eccentricity", type: "number", default: 0.0, step: 0.01 },
  ],
  set_inclination: [
    { key: "target_deg", label: "Target Inclination (deg)", type: "number", default: 28.5 },
  ],
  set_raan: [
    { key: "target_deg", label: "Target RAAN (deg)", type: "number", default: 0 },
  ],
  set_arg_periapsis: [
    { key: "target_deg", label: "Target AoP (deg)", type: "number", default: 0 },
  ],
  set_period: [
    { key: "target_seconds", label: "Target Period (s)", type: "number", default: 86164 },
  ],
  circularize: [
    { key: "at", label: "Location", type: "select", options: ["optimal", "apoapsis", "periapsis"], default: "optimal" },
  ],
  target_orbit: [
    { key: "targets", label: "Orbital Elements", type: "element_targets", default: [{ element: "semi_major_axis", value: 7000 }] },
  ],
  hohmann_transfer: [
    { key: "target_km", label: "Target Radius (km)", type: "number", default: 42164 },
    { key: "is_altitude", label: "Is Altitude", type: "checkbox", default: false, inline: true },
  ],
  bielliptic_transfer: [
    { key: "target_km", label: "Target Radius (km)", type: "number", default: 42164 },
    { key: "is_altitude", label: "Is Altitude", type: "checkbox", default: false, inline: true },
    { key: "intermediate_km", label: "Intermediate Radius (km)", type: "number", default: 100000 },
  ],
  phasing_maneuver: [
    { key: "target_phase_deg", label: "Phase Change (deg)", type: "number", default: 30 },
    { key: "n_revs", label: "Revolutions", type: "number", default: 1 },
  ],
  general_transfer: [
    { key: "target_orbit", label: "Target Orbit Elements", type: "element_targets", default: [{ element: "semi_major_axis", value: 7000 }] },
  ],
  match_element: [
    { key: "body", label: "Reference Body", type: "body", default: "" },
    { key: "element_name", label: "Element", type: "select", options: ["semi_major_axis", "eccentricity", "inclination", "raan", "arg_periapsis"], default: "inclination" },
  ],
  match_plane: [{ key: "body", label: "Reference Body", type: "body", default: "" }],
  coplanar_transfer: [{ key: "body", label: "Target Body", type: "body", default: "" }],
  rendezvous: [
    { key: "body", label: "Target Body", type: "body", default: "" },
    { key: "window", label: "Arrival Window", type: "time_window", default: { earliest_days: 30, latest_days: 90 } },
  ],
  flyby: [
    { key: "body", label: "Target Body", type: "body", default: "" },
    { key: "periapsis_km", label: "Periapsis (km)", type: "number", default: 500 },
    { key: "window", label: "Arrival Window", type: "time_window", default: { earliest_days: 30, latest_days: 90 } },
  ],
  orbit_insertion: [
    { key: "body", label: "Target Body", type: "body", default: "" },
    { key: "window", label: "Arrival Window", type: "time_window", default: { earliest_days: 30, latest_days: 90 } },
    { key: "target_orbit", label: "Target Orbit Elements", type: "element_targets", default: [{ element: "semi_major_axis", value: 7000 }] },
  ],
  escape: [
    { key: "energy_type", label: "Energy Type", type: "select", options: ["c3", "vinf"], default: "c3" },
    { key: "energy_value", label: "Energy Value (km²/s² or km/s)", type: "number", default: 10 },
  ],
  capture: [
    { key: "target_orbit", label: "Target Orbit Elements", type: "element_targets", default: [{ element: "semi_major_axis", value: 7000 }] },
  ],
};

/** Wait condition types for the queue. */
export const CONDITION_TYPES = [
  // Tier 1
  { id: "periapsis", label: "Periapsis", group: "Apsidal/Nodal" },
  { id: "apoapsis", label: "Apoapsis", group: "Apsidal/Nodal" },
  { id: "ascending_node", label: "Ascending Node", group: "Apsidal/Nodal" },
  { id: "descending_node", label: "Descending Node", group: "Apsidal/Nodal" },
  // Tier 2
  { id: "true_anomaly", label: "True Anomaly", group: "Threshold", params: [{ key: "threshold", label: "Angle (deg)", type: "number", default: 180 }] },
  { id: "radius", label: "Radius Crossing", group: "Threshold", params: [
    { key: "threshold", label: "Radius (km)", type: "number", default: 42164 },
    { key: "direction", label: "Direction", type: "select", options: ["either", "ascending", "descending"], default: "either" },
  ]},
  // Tier 3
  { id: "closest_approach", label: "Closest Approach", group: "Multi-Body", params: [{ key: "body", label: "Body", type: "body", default: "earth" }] },
  { id: "soi_entry", label: "SOI Entry", group: "Multi-Body", params: [
    { key: "body", label: "Body", type: "body", default: "earth" },
  ]},
  { id: "soi_exit", label: "SOI Exit", group: "Multi-Body", params: [
    { key: "body", label: "Body", type: "body", default: "earth" },
  ]},
  { id: "eclipse_entry", label: "Eclipse Entry", group: "Multi-Body", params: [
    { key: "body", label: "Body", type: "body", default: "earth" },
  ]},
  { id: "eclipse_exit", label: "Eclipse Exit", group: "Multi-Body", params: [
    { key: "body", label: "Body", type: "body", default: "earth" },
  ]},
  // Time-based
  { id: "duration", label: "Duration", group: "Time", params: [{ key: "seconds", label: "Seconds", type: "number", default: 3600 }] },
  { id: "epoch", label: "Until Epoch", group: "Time", params: [{ key: "seconds", label: "Epoch (s)", type: "number", default: 0 }] },
];

// ---------------------------------------------------------------------------
// State
// ---------------------------------------------------------------------------

function nextId() {
  return (typeof crypto !== "undefined" && crypto.randomUUID)
    ? crypto.randomUUID()
    : `obj-${Date.now().toString(36)}-${Math.random().toString(36).slice(2, 10)}`;
}

/**
 * Queue item: { id, kind: "objective"|"condition", objectiveType?, conditionType?, params: {} }
 */
const store = createStore({
  queue: [],
  strategy: "auto",
  primer_refine: false,
  plan_result: null,
  planning: false,
});

export function subscribe(cb) { return store.subscribe(cb); }
export function getState() { return store.getState(); }
export function getQueue() { return [...store.getState().queue]; }

/** Build default params from param defs. */
function defaultParams(type) {
  const defs = OBJECTIVE_PARAMS[type] || [];
  const p = {};
  for (const d of defs) {
    if (d.default !== undefined) p[d.key] = d.default;
  }
  return p;
}

function condDefaultParams(condType) {
  const def = CONDITION_TYPES.find((c) => c.id === condType);
  const p = {};
  for (const d of def?.params || []) {
    if (d.default !== undefined) p[d.key] = d.default;
  }
  return p;
}

export function addObjective(objectiveType = "set_apoapsis") {
  store.setState((prev) => ({
    ...prev,
    queue: [...prev.queue, { id: nextId(), kind: "objective", objectiveType, params: defaultParams(objectiveType) }],
    plan_result: null,
  }));
}

export function addCondition(conditionType = "apoapsis") {
  store.setState((prev) => ({
    ...prev,
    queue: [...prev.queue, { id: nextId(), kind: "condition", conditionType, params: condDefaultParams(conditionType) }],
    plan_result: null,
  }));
}

export function removeItem(id) {
  store.setState((prev) => ({ ...prev, queue: prev.queue.filter((item) => item.id !== id), plan_result: null }));
}

export function updateItem(id, updates) {
  store.setState((prev) => ({
    ...prev,
    queue: prev.queue.map((item) =>
      item.id === id ? { ...item, ...updates, plan_result: null } : item
    ),
    plan_result: null,
  }));
}

export function updateItemParam(id, key, value) {
  store.setState((prev) => ({
    ...prev,
    queue: prev.queue.map((item) =>
      item.id === id ? { ...item, params: { ...item.params, [key]: value } } : item
    ),
    plan_result: null,
  }));
}

export function reorderQueue(fromIndex, toIndex) {
  if (fromIndex === toIndex) return;
  store.setState((prev) => {
    const q = [...prev.queue];
    const [item] = q.splice(fromIndex, 1);
    q.splice(toIndex, 0, item);
    return { ...prev, queue: q, plan_result: null };
  });
}

export function clearQueue() {
  store.setState((prev) => ({ ...prev, queue: [], plan_result: null }));
}

export function setStrategy(strategy) {
  store.setState({ strategy });
}

export function setPrimerRefine(enabled) {
  store.setState({ primer_refine: enabled });
}

export function setPlanResult(result) {
  store.setState({ plan_result: result, planning: false });
}

export function setPlanning(planning) {
  store.setState({ planning });
}

/**
 * Build the Sequence payload from the queue for the API.
 */
export function buildSequencePayload() {
  const objectives = store.getState().queue.map((item) => {
    if (item.kind === "condition") {
      return { type: "wait_for", condition: item.conditionType, ...item.params };
    }
    return { type: item.objectiveType, ...item.params };
  });

  // If single item, send directly. Otherwise wrap in sequence.
  if (objectives.length === 1) return objectives[0];
  return { type: "sequence", objectives };
}
