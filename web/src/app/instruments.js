/**
 * Instrument type registry and factory.
 *
 * Single source of truth for what instrument types exist and their default configs.
 * Each type entry defines a label (for UI) and default config values.
 * Adding a new type = one entry here + one renderer in instrument-card.js.
 */

const INSTRUMENT_TYPES = {
  sensor: {
    label: "Sensor",
    defaults: {
      fov_type: "circular",
      half_angle_deg: 30,
      cross_track_deg: 10,
      along_track_deg: 20,
      pointing: "nadir",
      roll_deg: 0,
      pitch_deg: 0,
    },
  },
  // Future types:
  // actuator: { label: "Actuator", defaults: { type: "reaction_wheel", ... } },
  // payload:  { label: "Payload",  defaults: { data_rate_mbps: 100, ... } },
};

let _idCounter = 0;

function nextInstrumentId() {
  return (typeof crypto !== "undefined" && crypto.randomUUID)
    ? `instr-${crypto.randomUUID().slice(0, 8)}`
    : `instr-${Date.now().toString(36)}-${(++_idCounter).toString(36)}`;
}

/** Get the type registry (read-only view). */
export function getInstrumentTypes() {
  return INSTRUMENT_TYPES;
}

/** Get ordered list of type keys for UI dropdowns. */
export function getInstrumentTypeKeys() {
  return Object.keys(INSTRUMENT_TYPES);
}

/**
 * Factory: create a new instrument with defaults for the given type.
 *
 * @param {string} type - Instrument type key (e.g. "sensor")
 * @param {object} overrides - Override specific config fields
 * @returns {{ id: string, name: string, type: string, config: object }}
 */
export function createInstrument(type = "sensor", overrides = {}) {
  const typeDef = INSTRUMENT_TYPES[type];
  if (!typeDef) {
    throw new Error(`Unknown instrument type: ${type}`);
  }

  return {
    id: nextInstrumentId(),
    name: overrides.name || `${typeDef.label} ${++_idCounter}`,
    type,
    config: { ...typeDef.defaults, ...overrides.config },
  };
}

/**
 * Convert an instrument to the server InstrumentSpec schema.
 * Used by coverage analysis to build API requests.
 *
 * @param {{ type: string, config: object }} instrument
 * @returns {object} InstrumentSpec matching server schema
 */
export function instrumentToServerSpec(instrument) {
  if (instrument.type !== "sensor") {
    throw new Error(`Cannot convert instrument type "${instrument.type}" to server spec`);
  }
  const c = instrument.config;
  return {
    fov_type: c.fov_type || "circular",
    half_angle_deg: c.fov_type === "circular" ? (c.half_angle_deg ?? 30) : null,
    cross_track_deg: c.fov_type === "rectangular" ? (c.cross_track_deg ?? 10) : null,
    along_track_deg: c.fov_type === "rectangular" ? (c.along_track_deg ?? 20) : null,
    pointing: c.pointing || "nadir",
    roll_deg: c.roll_deg ?? 0,
    pitch_deg: c.pitch_deg ?? 0,
  };
}

/** Human-readable summary for UI display (e.g. "30° circular, nadir"). */
export function instrumentSummary(instrument) {
  if (instrument.type !== "sensor") return instrument.type;
  const c = instrument.config;
  const fov = c.fov_type === "circular"
    ? `${c.half_angle_deg}° circular`
    : `${c.cross_track_deg}°×${c.along_track_deg}° rect`;
  const pointing = c.pointing === "nadir" ? "nadir" : `off-nadir ${c.roll_deg}°/${c.pitch_deg}°`;
  return `${fov}, ${pointing}`;
}
