/**
 * Dynamics model registry and switching logic.
 * Extracted from modes.js — provides an extensible registry for dynamics models.
 */

const dynamicsRegistry = new Map();

/**
 * Register a dynamics model type.
 * @param {Object} spec - { id, label, createParamUI(container), readParams(), toPayload(params, ctx) }
 */
export function registerDynamicsModel(spec) {
  dynamicsRegistry.set(spec.id, spec);
}

export function getDynamicsRegistry() {
  return dynamicsRegistry;
}

// Built-in registrations
registerDynamicsModel({
  id: "two_body",
  label: "Two-Body (Keplerian)",
});

registerDynamicsModel({
  id: "cr3bp",
  label: "CR3BP (Circular Restricted Three-Body)",
});

registerDynamicsModel({
  id: "nbody",
  label: "N-Body",
});

registerDynamicsModel({
  id: "custom",
  label: "Custom ODE",
});
