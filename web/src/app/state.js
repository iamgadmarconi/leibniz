export const appState = {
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
};

export function getModels() {
  return appState.models;
}

export function setModels(models) {
  appState.models = models;
  return appState.models;
}

export function getLastResult() {
  return appState.lastResult;
}

export function setLastResult(lastResult) {
  appState.lastResult = lastResult;
  return appState.lastResult;
}

export function getBodyCatalog() {
  return appState.bodyCatalog;
}

export function setBodyCatalog(bodyCatalog) {
  appState.bodyCatalog = bodyCatalog;
  return appState.bodyCatalog;
}

export function getCr3bpMode() {
  return appState.cr3bpMode;
}

export function setCr3bpMode(cr3bpMode) {
  appState.cr3bpMode = cr3bpMode;
  return appState.cr3bpMode;
}

export function getPlanningContext() {
  return appState.planningContext;
}

export function updatePlanningContext(updates) {
  Object.assign(appState.planningContext, updates);
}

/** Store a reference to the simulation form controller for the objective planner. */
export function setFormController(controller) {
  appState.formController = controller;
}

/**
 * Read the current simulation form state and return a planning context.
 * Falls back to appState.planningContext if the form controller isn't available.
 */
export function readFormPlanningContext() {
  const ctrl = appState.formController;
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
    const catalog = appState.bodyCatalog || [];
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
  const catalog = appState.bodyCatalog || [];
  const bodyEntry = catalog.find((b) => (b.id || b.name || "").toLowerCase() === cb);
  const radius = bodyEntry?.radius_km ?? null;

  return {
    initial_state: state,
    state_type: payload.state_type || "cartesian",
    epoch: 0,
    epoch_iso: payload.epoch || null,
    mu,
    dynamics_mode: dynamicsMode,
    central_body: cb,
    central_body_radius: radius,
  };
}
