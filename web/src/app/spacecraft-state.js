/**
 * Reactive state store for the spacecraft list.
 * Follows the same pattern as maneuver-state.js.
 */

import { presets } from "./constants.js";

const leoDefault = presets.leo;

const SC_COLORS = [
  "#6c8cff", "#4cdf8b", "#ff5c5c", "#f0ad4e",
  "#4fd0e6", "#c88b3a", "#e8cda0", "#c0c0c0",
];

let nextIndex = 1;
const subscribers = new Set();
let spacecraft = [];
let activeId = null;

function notify() {
  for (const cb of subscribers) cb();
}

function init() {
  const first = createEntry({ name: "Spacecraft 1", color: SC_COLORS[0] });
  spacecraft = [first];
  activeId = first.id;
}

/** Lowest positive integer N not already used as "Spacecraft N" (case-insensitive). */
function nextDefaultSpacecraftName() {
  const used = new Set();
  const re = /^Spacecraft (\d+)$/i;
  for (const sc of spacecraft) {
    const m = re.exec(String(sc.name ?? "").trim());
    if (m) used.add(Number(m[1]));
  }
  let n = 1;
  while (used.has(n)) n += 1;
  return `Spacecraft ${n}`;
}

/** First palette color not already used; if all are taken, cycle by list length. */
function nextDefaultColor() {
  const used = new Set(spacecraft.map((sc) => sc.color));
  for (const c of SC_COLORS) {
    if (!used.has(c)) return c;
  }
  return SC_COLORS[spacecraft.length % SC_COLORS.length];
}

function createEntry(opts = {}) {
  const id = opts.id || `spacecraft-${nextIndex++}`;
  return {
    id,
    type: opts.type || "spacecraft",
    name: opts.name ?? nextDefaultSpacecraftName(),
    color: opts.color ?? nextDefaultColor(),
    stateType: opts.stateType ?? leoDefault.stateType,
    y0: opts.y0 ?? leoDefault.y0,
    coe: opts.coe ?? { ...leoDefault.coe },
    mass_kg: opts.mass_kg ?? 1000,
    area_m2: opts.area_m2 ?? 10,
    cd: opts.cd ?? 2.2,
    cr: opts.cr ?? 1.2,
    instruments: opts.instruments || [],
  };
}

// Initialize with default spacecraft
init();

export function getSpacecraft() {
  return [...spacecraft];
}

export function getActiveSpacecraftId() {
  return activeId;
}

/** Id of the expanded card, or first spacecraft when none expanded (maneuver defaults, etc.). */
export function getResolvedActiveSpacecraftId() {
  return activeId ?? spacecraft[0]?.id ?? null;
}

export function setActiveSpacecraft(id) {
  if (id == null) {
    activeId = null;
    notify();
    return;
  }
  if (spacecraft.some((sc) => sc.id === id)) {
    activeId = id;
    notify();
  }
}

export function addSpacecraft(opts = {}) {
  const entry = createEntry(opts);
  spacecraft = [...spacecraft, entry];
  activeId = entry.id;
  notify();
  return entry.id;
}

export function updateSpacecraft(id, patch) {
  spacecraft = spacecraft.map((sc) => (sc.id === id ? { ...sc, ...patch } : sc));
  notify();
}

export function removeSpacecraft(id) {
  if (spacecraft.length <= 1) return;
  spacecraft = spacecraft.filter((sc) => sc.id !== id);
  if (activeId === id) activeId = spacecraft[0].id;
  notify();
}

export function subscribe(cb) {
  subscribers.add(cb);
  return () => subscribers.delete(cb);
}

// ---------------------------------------------------------------------------
// Instrument CRUD (thin wrappers — all mutations go through updateSpacecraft)
// ---------------------------------------------------------------------------

/** Add an instrument to a spacecraft. */
export function addInstrument(spacecraftId, instrument) {
  const sc = spacecraft.find((s) => s.id === spacecraftId);
  if (!sc) return;
  updateSpacecraft(spacecraftId, {
    instruments: [...(sc.instruments || []), instrument],
  });
}

/** Remove an instrument from a spacecraft by instrument ID. */
export function removeInstrument(spacecraftId, instrumentId) {
  const sc = spacecraft.find((s) => s.id === spacecraftId);
  if (!sc) return;
  updateSpacecraft(spacecraftId, {
    instruments: (sc.instruments || []).filter((i) => i.id !== instrumentId),
  });
}

/** Update an instrument's fields (immutable merge). */
export function updateInstrument(spacecraftId, instrumentId, patch) {
  const sc = spacecraft.find((s) => s.id === spacecraftId);
  if (!sc) return;
  updateSpacecraft(spacecraftId, {
    instruments: (sc.instruments || []).map((i) =>
      i.id === instrumentId ? { ...i, ...patch } : i,
    ),
  });
}

/** Get instruments for a spacecraft (derived read). */
export function getInstruments(spacecraftId) {
  const sc = spacecraft.find((s) => s.id === spacecraftId);
  return sc?.instruments || [];
}

/** Get only sensor-type instruments for a spacecraft (derived read). */
export function getSensors(spacecraftId) {
  return getInstruments(spacecraftId).filter((i) => i.type === "sensor");
}

export { SC_COLORS };
