/**
 * Shared maneuver state for scripting and interactive UIs.
 * Maneuvers: { id, epoch, delta_v: [vx, vy, vz] }
 * Epoch is in seconds from t0 (simulation start).
 */

let maneuvers = [];
const listeners = new Set();

function notify() {
  for (const cb of listeners) cb();
}

export function getManeuvers() {
  return [...maneuvers];
}

export function setManeuvers(list) {
  maneuvers = (list || []).map((m, i) => ({
    id: m.id ?? `m${i}`,
    epoch: Number(m.epoch),
    delta_v: Array.isArray(m.delta_v) ? m.delta_v.map(Number) : [0, 0, 0],
    frame: m.frame || "inertial",
  }));
  notify();
}

export function addManeuver(m) {
  const id = m.id ?? `m${Date.now()}`;
  maneuvers = [
    ...maneuvers,
    {
      id,
      epoch: Number(m.epoch ?? 0),
      delta_v: Array.isArray(m.delta_v) ? m.delta_v.map(Number) : [0, 0, 0],
      frame: m.frame || "inertial",
    },
  ];
  notify();
  return id;
}

export function updateManeuver(id, m) {
  const idx = maneuvers.findIndex((x) => x.id === id);
  if (idx < 0) return;
  maneuvers = [...maneuvers];
  maneuvers[idx] = {
    id,
    epoch: m.epoch !== undefined ? Number(m.epoch) : maneuvers[idx].epoch,
    delta_v:
      m.delta_v !== undefined
        ? (Array.isArray(m.delta_v) ? m.delta_v : maneuvers[idx].delta_v).map(Number)
        : maneuvers[idx].delta_v,
    frame: m.frame !== undefined ? m.frame : maneuvers[idx].frame,
  };
  notify();
}

export function removeManeuver(id) {
  maneuvers = maneuvers.filter((x) => x.id !== id);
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
