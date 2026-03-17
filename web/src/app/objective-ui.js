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
  reorderQueue,
  clearQueue,
  setStrategy,
  setPlanResult,
  setPlanning,
  buildSequencePayload,
  subscribe,
} from "./objective-state.js";
import { addManeuver } from "./maneuver-state.js";
import { readFormPlanningContext, getBodyCatalog, appState } from "./state.js";
import { getBodyDisplayName } from "../features/simulation-form/body-systems.js";

const STRATEGY_OPTIONS = [
  { value: "auto", label: "Auto" },
  { value: "analytical", label: "Analytical" },
  { value: "local", label: "Local (SQP)" },
  { value: "global", label: "Global (DE+SQP)" },
  { value: "hybrid", label: "Hybrid (MBH+SQP)" },
];

function getBodyOptions() {
  const catalog = getBodyCatalog();
  if (Array.isArray(catalog) && catalog.length > 0) {
    return catalog
      .map((b) => ({ id: (b.id || b.name || "").toString().toLowerCase().trim() }))
      .filter((b) => b.id && b.id !== "sun" && !/^ast_\d+$/i.test(b.id) && !/^comet_/i.test(b.id));
  }
  return [
    "mercury", "venus", "earth", "moon", "mars", "phobos", "deimos",
    "jupiter", "io", "europa", "ganymede", "callisto",
    "saturn", "titan", "enceladus", "uranus", "neptune", "triton", "pluto",
  ].map((id) => ({ id }));
}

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

  if (paramDefs.length > 0) {
    const paramsDiv = el("div", "script-item-params");
    let lastControlRow = null;
    for (let i = 0; i < paramDefs.length; i++) {
      const p = paramDefs[i];
      const nextInline = paramDefs[i + 1]?.type === "checkbox" && paramDefs[i + 1]?.inline;
      const field = el("div", "script-param-field");
      if (p.type === "body") {
        field.appendChild(el("label", "", p.label));
        const row = el("div", "script-param-row");
        const sel = document.createElement("select");
        const catalog = getBodyCatalog();
        const bodies = getBodyOptions();
        const selVal = (item.params[p.key] ?? p.default ?? "").toString().toLowerCase().trim();
        const emptyOpt = document.createElement("option");
        emptyOpt.value = "";
        emptyOpt.textContent = "Select body…";
        sel.appendChild(emptyOpt);
        for (const b of bodies) {
          const o = document.createElement("option");
          o.value = b.id;
          o.textContent = getBodyDisplayName(b.id, catalog);
          if (selVal && b.id === selVal) o.selected = true;
          sel.appendChild(o);
        }
        if (selVal && !bodies.some((x) => x.id === selVal)) {
          const o = document.createElement("option");
          o.value = selVal;
          o.textContent = getBodyDisplayName(selVal, catalog) || selVal;
          o.selected = true;
          sel.insertBefore(o, sel.options[1]);
        }
        sel.addEventListener("change", (e) => updateItemParam(item.id, p.key, e.target.value));
        row.appendChild(sel);
        field.appendChild(row);
        lastControlRow = null;
      } else if (p.type === "select") {
        field.appendChild(el("label", "", p.label));
        const row = el("div", "script-param-row");
        const sel = document.createElement("select");
        for (const opt of p.options || []) {
          const o = document.createElement("option");
          o.value = opt; o.textContent = opt;
          if ((item.params[p.key] ?? p.default) === opt) o.selected = true;
          sel.appendChild(o);
        }
        sel.addEventListener("change", (e) => updateItemParam(item.id, p.key, e.target.value));
        row.appendChild(sel);
        field.appendChild(row);
        lastControlRow = nextInline ? row : null;
      } else if (p.type === "element_targets") {
        const ELEMENT_OPTIONS = [
          { value: "semi_major_axis", label: "SMA (km)" },
          { value: "eccentricity", label: "e" },
          { value: "inclination", label: "i (deg)" },
          { value: "raan", label: "RAAN (deg)" },
          { value: "arg_periapsis", label: "AoP (deg)" },
          { value: "true_anomaly", label: "TA (deg)" },
          { value: "semi_latus_rectum", label: "p (km)" },
        ];
        const raw = item.params[p.key] ?? p.default ?? [{ element: "semi_major_axis", value: 7000 }];
        const targets = Array.isArray(raw)
          ? raw.map((t) => ({ element: t?.element || "semi_major_axis", value: typeof t?.value === "number" ? t.value : 7000 }))
          : [{ element: "semi_major_axis", value: 7000 }];
        field.appendChild(el("label", "", p.label));
        const list = el("div", "script-element-targets");
        function renderTargets() {
          list.innerHTML = "";
          for (let i = 0; i < targets.length; i++) {
            const t = targets[i];
            const row = el("div", "script-param-row");
            const sel = document.createElement("select");
            for (const opt of ELEMENT_OPTIONS) {
              const o = document.createElement("option");
              o.value = opt.value;
              o.textContent = opt.label;
              if ((t?.element || "semi_major_axis") === opt.value) o.selected = true;
              sel.appendChild(o);
            }
            sel.addEventListener("change", () => {
              targets[i] = { ...targets[i], element: sel.value };
              updateItemParam(item.id, p.key, [...targets]);
            });
            const input = document.createElement("input");
            input.type = "number";
            input.step = "any";
            input.value = typeof t?.value === "number" ? t.value : "";
            input.addEventListener("change", () => {
              const v = parseFloat(input.value);
              targets[i] = { ...targets[i], value: Number.isFinite(v) ? v : 0 };
              updateItemParam(item.id, p.key, [...targets]);
            });
            const rmBtn = el("button", "script-target-remove", "\u00d7");
            rmBtn.addEventListener("click", () => {
              targets.splice(i, 1);
              if (targets.length === 0) targets.push({ element: "semi_major_axis", value: 7000 });
              updateItemParam(item.id, p.key, [...targets]);
            });
            row.appendChild(sel);
            row.appendChild(input);
            row.appendChild(rmBtn);
            list.appendChild(row);
          }
        }
        renderTargets();
        const addBtn = el("button", "subtle-btn script-add-target", "+ Add element");
        addBtn.addEventListener("click", () => {
          targets.push({ element: "semi_major_axis", value: 7000 });
          updateItemParam(item.id, p.key, [...targets]);
          renderTargets();
        });
        field.appendChild(list);
        field.appendChild(addBtn);
        lastControlRow = null;
      } else if (p.type === "time_window") {
        const win = item.params[p.key] ?? p.default ?? { earliest_days: 30, latest_days: 90 };
        const earliestDays = typeof win?.earliest_days === "number" ? win.earliest_days : 30;
        const latestDays = typeof win?.latest_days === "number" ? win.latest_days : 90;
        field.appendChild(el("label", "", p.label));
        const row = el("div", "script-param-row");
        const earliestLabel = document.createElement("label");
        earliestLabel.className = "script-param-inline-label";
        earliestLabel.textContent = "Earliest (+days)";
        const earliestInput = document.createElement("input");
        earliestInput.type = "number";
        earliestInput.min = "0";
        earliestInput.step = "1";
        earliestInput.placeholder = "30";
        earliestInput.value = earliestDays;
        earliestInput.addEventListener("change", (e) => {
          const v = parseFloat(e.target.value);
          const w = item.params[p.key] ?? { earliest_days: 30, latest_days: 90 };
          updateItemParam(item.id, p.key, { ...w, earliest_days: Number.isFinite(v) ? v : 30 });
        });
        const latestLabel = document.createElement("label");
        latestLabel.className = "script-param-inline-label";
        latestLabel.textContent = "Latest (+days)";
        const latestInput = document.createElement("input");
        latestInput.type = "number";
        latestInput.min = "0";
        latestInput.step = "1";
        latestInput.placeholder = "90";
        latestInput.value = latestDays;
        latestInput.addEventListener("change", (e) => {
          const v = parseFloat(e.target.value);
          const w = item.params[p.key] ?? { earliest_days: 30, latest_days: 90 };
          updateItemParam(item.id, p.key, { ...w, latest_days: Number.isFinite(v) ? v : 90 });
        });
        row.appendChild(earliestLabel);
        row.appendChild(earliestInput);
        row.appendChild(latestLabel);
        row.appendChild(latestInput);
        field.appendChild(row);
        lastControlRow = null;
      } else if (p.type === "checkbox") {
        if (p.inline && lastControlRow) {
          const label = document.createElement("label");
          label.className = "frame-axes-toggle";
          const cb = document.createElement("input");
          cb.type = "checkbox";
          cb.checked = item.params[p.key] ?? p.default;
          cb.addEventListener("change", (e) => updateItemParam(item.id, p.key, e.target.checked));
          label.appendChild(cb);
          const span = document.createElement("span");
          span.textContent = p.label;
          label.appendChild(span);
          lastControlRow.appendChild(label);
          lastControlRow = null;
          continue;
        }
        const label = document.createElement("label");
        label.className = "frame-axes-toggle";
        const cb = document.createElement("input");
        cb.type = "checkbox";
        cb.checked = item.params[p.key] ?? p.default;
        cb.addEventListener("change", (e) => updateItemParam(item.id, p.key, e.target.checked));
        label.appendChild(cb);
        const span = document.createElement("span");
        span.textContent = p.label;
        label.appendChild(span);
        field.appendChild(label);
        lastControlRow = null;
      } else {
        field.appendChild(el("label", "", p.label));
        const row = el("div", "script-param-row");
        const input = document.createElement("input");
        input.type = "number";
        input.step = p.step || "any";
        input.value = item.params[p.key] ?? p.default ?? "";
        input.addEventListener("change", (e) => updateItemParam(item.id, p.key, parseFloat(e.target.value)));
        row.appendChild(input);
        field.appendChild(row);
        lastControlRow = nextInline ? row : null;
      }
      paramsDiv.appendChild(field);
    }
    row.appendChild(paramsDiv);
  }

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
    applyBtn.addEventListener("click", () => {
      for (const burn of result.burns) {
        addManeuver({ trigger_type: "epoch", epoch: burn.epoch, delta_v: burn.delta_v, frame: "inertial" });
      }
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

// ---------------------------------------------------------------------------
// Plan execution
// ---------------------------------------------------------------------------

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

const SECONDS_PER_DAY = 86400;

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

async function executePlan() {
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

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

function el(tag, className, text) {
  const e = document.createElement(tag);
  if (className) e.className = className;
  if (text) e.textContent = text;
  return e;
}
