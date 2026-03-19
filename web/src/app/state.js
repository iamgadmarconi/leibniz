import { createStore } from "./store.js";

const store = createStore({
  models: [],
  lastResult: null,
  bodyCatalog: [],
  cr3bpMode: false,
  /** Planning context used by the objective planner. Updated by the form controller. */
  planningContext: {
    initial_state: [7000, 0, 0, 0, 7.546, 0],
    epoch: 0,
    mu: 398600.4418,
    dynamics_mode: "two_body",
    central_body_radius: 6378.137,
    state_type: "cartesian",
  },
});

/** Subscribe to all app state changes. */
export function subscribeAppState(cb) {
  return store.subscribe(cb);
}

export function getModels() {
  return store.getState().models;
}

export function setModels(models) {
  store.setState({ models });
  return store.getState().models;
}

export function getLastResult() {
  return store.getState().lastResult;
}

export function setLastResult(lastResult) {
  store.setState({ lastResult });
  return store.getState().lastResult;
}

export function getBodyCatalog() {
  return store.getState().bodyCatalog;
}

export function setBodyCatalog(bodyCatalog) {
  store.setState({ bodyCatalog });
  return store.getState().bodyCatalog;
}

export function getCr3bpMode() {
  return store.getState().cr3bpMode;
}

export function setCr3bpMode(cr3bpMode) {
  store.setState({ cr3bpMode });
  return store.getState().cr3bpMode;
}

export function getPlanningContext() {
  return store.getState().planningContext;
}

export function updatePlanningContext(updates) {
  const current = store.getState().planningContext;
  store.setState({ planningContext: { ...current, ...updates } });
}

/** Store a reference to the simulation form controller for the objective planner. */
export function setFormController(controller) {
  store.setState({ formController: controller });
}

/** Read the current simulation form controller. */
export function getFormController() {
  return store.getState().formController ?? null;
}

/**
 * Read the current simulation form state and return a planning context.
 * Falls back to the store's planningContext if the form controller isn't available.
 */
export function readFormPlanningContext() {
  const s = store.getState();
  const ctrl = s.formController;
  if (!ctrl?.buildSimulationPayload) {
    throw new Error("Simulation form not initialized — cannot read planning context");
  }

  const { payload } = ctrl.buildSimulationPayload();

  const state = payload.initial_state;
  if (!Array.isArray(state) || state.length < 6) {
    throw new Error(
      `No initial state in simulation form (got ${JSON.stringify(state)}). ` +
      "Set an initial state in the form before planning."
    );
  }

  // Resolve mu: from dynamics params (two-body/CR3BP) or central body catalog (n-body)
  let mu = payload.dynamics?.params?.mu;
  if (mu == null || !Number.isFinite(mu) || mu <= 0) {
    const cb = (payload.central_body || "earth").toLowerCase();
    const catalog = s.bodyCatalog || [];
    const entry = catalog.find((b) => (b.id || b.name || "").toLowerCase() === cb);
    mu = entry?.mu;
  }
  if (mu == null || !Number.isFinite(mu) || mu <= 0) {
    throw new Error(
      `Cannot determine mu for central body "${payload.central_body || "?"}". ` +
      "Ensure a central body with a known gravitational parameter is selected."
    );
  }

  const dynamicsMode = payload.dynamics?.type === "nbody" ? "n_body"
    : (payload.dynamics?.model_id === "cr3bp" ? "cr3bp" : "two_body");

  const cb = (payload.central_body || "earth").toLowerCase();
  const catalog = s.bodyCatalog || [];
  const bodyEntry = catalog.find((b) => (b.id || b.name || "").toLowerCase() === cb);
  const radius = bodyEntry?.radius_km ?? null;

  return {
    initial_state: state,
    state_type: payload.state_type || "cartesian",
    epoch: payload.epoch || null,
    mu,
    dynamics_mode: dynamicsMode,
    central_body: cb,
    central_body_radius: radius,
  };
}
