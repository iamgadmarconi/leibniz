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
import { readFormPlanningContext, getFormController } from "./state.js";
import { getSpacecraft } from "./spacecraft-state.js";
import { postJson } from "../data/api-client.js";

const SECONDS_PER_DAY = 86400;

function getBodiesFromForm() {
  const ctrl = getFormController();
  if (!ctrl?.buildSimulationPayload) {
    return ["sun", "earth", "moon", "mars", "jupiter", "saturn"];
  }
  try {
    const { payload } = ctrl.buildSimulationPayload();
    const dynamics = payload.scenario?.dynamics;
    const bodies = dynamics?.bodies;
    if (Array.isArray(bodies) && bodies.length > 0) {
      return bodies.map((b) => String(b || "").toLowerCase().trim()).filter(Boolean);
    }
    const cb = (payload.scenario?.central_body || "earth").toLowerCase();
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
    // Determine which spacecraft the plan targets from the scripting dropdown
    const scSelect = document.getElementById("maneuverSpacecraftSelect");
    const selectedScId = scSelect?.value || null;
    const scList = getSpacecraft();
    const scIndex = selectedScId
      ? scList.findIndex((sc) => sc.id === selectedScId)
      : 0;

    const formCtx = readFormPlanningContext(Math.max(0, scIndex));
    let objective = buildSequencePayload();
    const bodies = getBodiesFromForm();
    resolveBodyToIndex(objective, bodies);
    // Windows are computed as offsets from mission start (epoch=0 locally).
    // The server offsets them by the real ET epoch for ephemeris alignment.
    expandTimeWindows(objective, 0);

    const st = getState();
    const constraints = {};
    if (st.primer_refine) constraints.primer_refine = true;

    const payload = {
      scenario: formCtx.scenario,
      spacecraft: formCtx.spacecraft,
      objective,
      strategy: st.strategy,
      constraints,
    };

    const result = await postJson("/objective/plan", payload);
    // Tag the result with the spacecraft it was planned for
    result._spacecraft_id = selectedScId || scList[0]?.id || null;
    queueMicrotask(() => setPlanResult(result));
  } catch (err) {
    queueMicrotask(() => {
      setPlanning(false);
      setPlanResult({
        burns: [], total_delta_v: 0, converged: false,
        recipe_used: `error: ${err.message || err}`, steps: [],
      });
    });
  }
}
