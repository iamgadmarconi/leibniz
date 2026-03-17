/**
 * Plan execution and domain transforms for the mission script queue.
 * Separated from objective-ui.js to keep UI rendering and API/domain logic apart.
 */

import {
  getState,
  buildSequencePayload,
  setPlanning,
  setPlanResult,
} from "./objective-state.js";
import { readFormPlanningContext, appState } from "./state.js";

const SECONDS_PER_DAY = 86400;

function getBodiesFromForm() {
  const ctrl = appState.formController;
  if (!ctrl?.buildSimulationPayload) {
    return ["sun", "earth", "moon", "mars", "jupiter", "saturn"];
  }
  try {
    const { payload } = ctrl.buildSimulationPayload();
    const bodies = payload.dynamics?.bodies;
    if (Array.isArray(bodies) && bodies.length > 0) {
      return bodies.map((b) => String(b || "").toLowerCase().trim()).filter(Boolean);
    }
    const cb = (payload.central_body || "earth").toLowerCase();
    return ["sun", cb].filter(Boolean);
  } catch {
    return ["sun", "earth", "moon", "mars", "jupiter", "saturn"];
  }
}

function resolveBodyToIndex(obj, bodies) {
  if (!obj || typeof obj !== "object") return;
  if (obj.type === "wait_for" && obj.body != null) {
    const name = String(obj.body).toLowerCase().trim();
    const idx = bodies.findIndex((b) => b === name);
    obj.body_index = idx >= 0 ? idx : 0;
    delete obj.body;
  }
  if (obj.type === "sequence" && Array.isArray(obj.objectives)) {
    for (const o of obj.objectives) resolveBodyToIndex(o, bodies);
  }
}

/** Expand window.{earliest_days, latest_days} to window.{earliest, latest} in epoch seconds. */
function expandTimeWindows(obj, epoch) {
  if (!obj || typeof obj !== "object") return;
  const win = obj.window;
  if (win && typeof win.earliest_days === "number" && typeof win.latest_days === "number") {
    obj.window = {
      earliest: epoch + win.earliest_days * SECONDS_PER_DAY,
      latest: epoch + win.latest_days * SECONDS_PER_DAY,
    };
  } else if (
    (obj.type === "rendezvous" || obj.type === "flyby" || obj.type === "orbit_insertion") &&
    (!win || typeof win?.earliest !== "number" || typeof win?.latest !== "number")
  ) {
    obj.window = {
      earliest: epoch + 30 * SECONDS_PER_DAY,
      latest: epoch + 90 * SECONDS_PER_DAY,
    };
  }
  if (obj.type === "sequence" && Array.isArray(obj.objectives)) {
    for (const o of obj.objectives) expandTimeWindows(o, epoch);
  }
}

export async function executePlan() {
  setPlanning(true);
  try {
    const formCtx = readFormPlanningContext();
    let objective = buildSequencePayload();
    const bodies = getBodiesFromForm();
    resolveBodyToIndex(objective, bodies);
    expandTimeWindows(objective, formCtx.epoch || 0);

    const payload = {
      objective,
      body_names: bodies,
      initial_state: formCtx.initial_state,
      state_type: formCtx.state_type,
      epoch: formCtx.epoch || 0,
      epoch_iso: formCtx.epoch_iso || null,
      mu: formCtx.mu,
      dynamics_mode: formCtx.dynamics_mode,
      central_body: formCtx.central_body || null,
      central_body_radius: formCtx.central_body_radius || null,
      strategy: getState().strategy,
    };

    const resp = await fetch("/api/objective/plan", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(payload),
    });

    if (!resp.ok) throw new Error(await resp.text());
    const result = await resp.json();
    queueMicrotask(() => setPlanResult(result));
  } catch (err) {
    console.error("Mission script plan failed:", err);
    queueMicrotask(() => {
      setPlanning(false);
      setPlanResult({
        burns: [], total_delta_v: 0, converged: false,
        recipe_used: `error: ${err.message || err}`, steps: [],
      });
    });
  }
}
