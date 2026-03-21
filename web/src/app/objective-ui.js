/**
 * Mission script queue UI.
 *
 * Renders a list of objectives and conditions that the user can add, remove,
 * reorder, and plan as a single Sequence.
 */

import {
  OBJECTIVE_TYPES,
  OBJECTIVE_PARAMS,
  CONDITION_TYPES,
  getState,
  addObjective,
  addCondition,
  removeItem,
  updateItem,
  updateItemParam,
  clearQueue,
  setStrategy,
  setPrimerRefine,
  subscribe,
} from "./objective-state.js";
import { addManeuver } from "./maneuver-state.js";
import { el } from "./utils.js";
import { renderParamFields } from "./param-renderers.js";
import { executePlan } from "./objective-api.js";

const STRATEGY_OPTIONS = [
  { value: "auto", label: "Auto" },
  { value: "analytical", label: "Analytical" },
  { value: "local", label: "Local (SQP)" },
  { value: "global", label: "Global (DE+SQP)" },
  { value: "hybrid", label: "Hybrid (MBH+SQP)" },
];

// ---------------------------------------------------------------------------
// Main render
// ---------------------------------------------------------------------------

export function renderObjectivePanel(container) {
  container.innerHTML = "";
  const state = getState();

  // Queue items
  const list = el("div", "script-queue");
  if (state.queue.length === 0) {
    list.appendChild(el("p", "script-empty", "No items. Add an objective or condition to begin."));
  } else {
    for (const [i, item] of state.queue.entries()) {
      list.appendChild(renderQueueItem(item, i));
    }
  }
  container.appendChild(list);

  // Add buttons
  const toolbar = el("div", "script-toolbar");

  const addObjBtn = el("button", "subtle-btn", "+ Objective");
  addObjBtn.addEventListener("click", () => addObjective());
  toolbar.appendChild(addObjBtn);

  const addCondBtn = el("button", "subtle-btn", "+ Condition");
  addCondBtn.addEventListener("click", () => addCondition());
  toolbar.appendChild(addCondBtn);

  if (state.queue.length > 0) {
    const clearBtn = el("button", "subtle-btn", "Clear");
    clearBtn.addEventListener("click", () => clearQueue());
    toolbar.appendChild(clearBtn);
  }
  container.appendChild(toolbar);

  // Strategy + Plan All
  if (state.queue.length > 0) {
    const actionRow = el("div", "script-actions");
    const stratSelect = document.createElement("select");
    stratSelect.className = "script-strategy";
    for (const s of STRATEGY_OPTIONS) {
      const o = document.createElement("option");
      o.value = s.value;
      o.textContent = s.label;
      if (state.strategy === s.value) o.selected = true;
      stratSelect.appendChild(o);
    }
    stratSelect.addEventListener("change", (e) => setStrategy(e.target.value));
    actionRow.appendChild(stratSelect);

    const primerLabel = document.createElement("label");
    primerLabel.className = "frame-axes-toggle";
    const primerCb = document.createElement("input");
    primerCb.type = "checkbox";
    primerCb.checked = state.primer_refine;
    primerCb.addEventListener("change", (e) => setPrimerRefine(e.target.checked));
    primerLabel.appendChild(primerCb);
    const primerSpan = document.createElement("span");
    primerSpan.textContent = "Primer Refine";
    primerLabel.appendChild(primerSpan);
    actionRow.appendChild(primerLabel);

    const planBtn = el("button", "script-plan-btn", state.planning ? "Planning..." : "Plan All");
    planBtn.disabled = state.planning;
    planBtn.addEventListener("click", () => executePlan());
    actionRow.appendChild(planBtn);
    container.appendChild(actionRow);
  }

  // Result
  if (state.plan_result) {
    container.appendChild(renderResult(state.plan_result));
  }
}

// ---------------------------------------------------------------------------
// Queue item rendering
// ---------------------------------------------------------------------------

function renderQueueItem(item, index) {
  const row = el("div", `script-item script-item-${item.kind}`);
  row.dataset.itemId = item.id;

  // Header: icon + type selector + remove
  const header = el("div", "script-item-header");
  const icon = el("span", "script-item-icon", item.kind === "objective" ? "\u25b7" : "\u25c7");
  header.appendChild(icon);

  if (item.kind === "objective") {
    const select = document.createElement("select");
    select.className = "script-item-type";
    let lastGroup = "";
    for (const t of OBJECTIVE_TYPES) {
      if (t.group !== lastGroup) {
        const og = document.createElement("optgroup");
        og.label = t.group;
        for (const t2 of OBJECTIVE_TYPES.filter((x) => x.group === t.group)) {
          const o = document.createElement("option");
          o.value = t2.id;
          o.textContent = t2.label;
          if (t2.id === item.objectiveType) o.selected = true;
          og.appendChild(o);
        }
        select.appendChild(og);
        lastGroup = t.group;
      }
    }
    select.addEventListener("change", (e) => {
      const newType = e.target.value;
      const defs = OBJECTIVE_PARAMS[newType] || [];
      const p = {};
      for (const d of defs) { if (d.default !== undefined) p[d.key] = d.default; }
      updateItem(item.id, { objectiveType: newType, params: p });
    });
    header.appendChild(select);
  } else {
    const waitLabel = el("span", "script-item-wait-label", "Wait for");
    header.appendChild(waitLabel);
    const select = document.createElement("select");
    select.className = "script-item-type";
    let lastGroup = "";
    for (const c of CONDITION_TYPES) {
      if (c.group !== lastGroup) {
        const og = document.createElement("optgroup");
        og.label = c.group;
        for (const c2 of CONDITION_TYPES.filter((x) => x.group === c.group)) {
          const o = document.createElement("option");
          o.value = c2.id;
          o.textContent = c2.label;
          if (c2.id === item.conditionType) o.selected = true;
          og.appendChild(o);
        }
        select.appendChild(og);
        lastGroup = c.group;
      }
    }
    select.addEventListener("change", (e) => {
      const newType = e.target.value;
      const def = CONDITION_TYPES.find((c) => c.id === newType);
      const p = {};
      for (const d of def?.params || []) { if (d.default !== undefined) p[d.key] = d.default; }
      updateItem(item.id, { conditionType: newType, params: p });
    });
    header.appendChild(select);
  }

  const removeBtn = el("button", "script-item-remove", "\u00d7");
  removeBtn.addEventListener("click", () => removeItem(item.id));
  header.appendChild(removeBtn);
  row.appendChild(header);

  // Params
  const paramDefs = item.kind === "objective"
    ? (OBJECTIVE_PARAMS[item.objectiveType] || [])
    : (CONDITION_TYPES.find((c) => c.id === item.conditionType)?.params || []);

  renderParamFields(row, item, paramDefs, updateItemParam);

  // Occurrence field for conditions (event-based only)
  if (item.kind === "condition") {
    const condDef = CONDITION_TYPES.find((c) => c.id === item.conditionType);
    const isEvent = condDef && condDef.group !== "Time";
    if (isEvent) {
      const occDiv = el("div", "script-item-params");
      const field = el("div", "script-param-field");
      field.appendChild(el("label", "", "Occurrence"));
      const input = document.createElement("input");
      input.type = "number"; input.min = "1"; input.step = "1";
      input.value = item.params.occurrence ?? 1;
      input.addEventListener("change", (e) => updateItemParam(item.id, "occurrence", parseInt(e.target.value, 10) || 1));
      field.appendChild(input);
      occDiv.appendChild(field);
      row.appendChild(occDiv);
    }
  }

  return row;
}

// ---------------------------------------------------------------------------
// Result rendering
// ---------------------------------------------------------------------------

function renderResult(result) {
  const section = el("div", "script-result");
  const header = el("div", "script-result-header");
  header.appendChild(
    el("span", result.converged ? "script-converged" : "script-failed",
      result.converged ? "Converged" : "Failed")
  );
  const dv = typeof result.total_delta_v === "number" ? result.total_delta_v.toFixed(4) : "?";
  header.appendChild(el("span", "", ` | Total \u0394v: ${dv} km/s`));
  if (result.primer_refined) {
    header.appendChild(el("span", "script-primer-tag", " | Primer Refined"));
  }
  section.appendChild(header);

  if (result.burns?.length > 0) {
    const burnsList = el("div", "script-burns");
    for (const [i, burn] of result.burns.entries()) {
      const bEpoch = typeof burn.epoch === "number" ? burn.epoch.toFixed(1) : "?";
      const bDv = Array.isArray(burn.delta_v) ? burn.delta_v.map((v) => (v ?? 0).toFixed(4)).join(", ") : "?";
      const bMag = typeof burn.magnitude === "number" ? burn.magnitude.toFixed(4) : "?";
      burnsList.appendChild(el("div", "script-burn-line",
        `#${i + 1}: t=${bEpoch}s  \u0394v=[${bDv}] km/s  |\u0394v|=${bMag} km/s`));
    }
    section.appendChild(burnsList);

    const applyBtn = el("button", "script-apply-btn subtle-btn", "Apply Burns to Timeline");
    applyBtn.type = "button";
    applyBtn.addEventListener("click", (e) => {
      e.preventDefault();
      const scId = result._spacecraft_id || null;
      for (const burn of result.burns) {
        addManeuver({
          trigger_type: "epoch",
          epoch: burn.epoch,
          delta_v: burn.delta_v,
          frame: burn.frame || "inertial",
          frame_origin_body: burn.frame_origin_body || null,
          spacecraft_id: scId,
        });
      }
      document.getElementById("maneuverNodesList")?.scrollIntoView({ behavior: "smooth", block: "nearest" });
    });
    section.appendChild(applyBtn);
  }

  if (result.steps?.length > 0) {
    const stepsDiv = el("div", "script-steps");
    for (const step of result.steps) {
      const stepDv = typeof step.delta_v === "number" ? step.delta_v.toFixed(4) : "?";
      stepsDiv.appendChild(el("div", "script-step-line",
        `${step.label} (${step.n_burns} burns, \u0394v=${stepDv} km/s)`));
    }
    section.appendChild(stepsDiv);
  }

  return section;
}


