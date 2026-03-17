/**
 * Reusable parameter field renderers for the mission script queue UI.
 * Each renderer populates a container element for a specific param type.
 */

import { el, getBodyOptions } from "./utils.js";
import { getBodyCatalog } from "./state.js";
import { getBodyDisplayName } from "../features/simulation-form/body-systems.js";

// ---------------------------------------------------------------------------
// Individual param type renderers
// ---------------------------------------------------------------------------

function renderBodyParam(field, item, p, updateItemParam) {
  field.appendChild(el("label", "", p.label));
  const row = el("div", "script-param-row");
  const sel = document.createElement("select");
  const catalog = getBodyCatalog();
  const bodies = getBodyOptions(catalog);
  const selVal = (item.params[p.key] ?? p.default ?? "").toString().toLowerCase().trim();
  const emptyOpt = document.createElement("option");
  emptyOpt.value = "";
  emptyOpt.textContent = "Select body\u2026";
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
}

function renderSelectParam(field, item, p, updateItemParam) {
  field.appendChild(el("label", "", p.label));
  const row = el("div", "script-param-row");
  const sel = document.createElement("select");
  for (const opt of p.options || []) {
    const o = document.createElement("option");
    o.value = opt;
    o.textContent = opt;
    if ((item.params[p.key] ?? p.default) === opt) o.selected = true;
    sel.appendChild(o);
  }
  sel.addEventListener("change", (e) => updateItemParam(item.id, p.key, e.target.value));
  row.appendChild(sel);
  field.appendChild(row);
  return row;
}

const ELEMENT_OPTIONS = [
  { value: "semi_major_axis", label: "SMA (km)" },
  { value: "eccentricity", label: "e" },
  { value: "inclination", label: "i (deg)" },
  { value: "raan", label: "RAAN (deg)" },
  { value: "arg_periapsis", label: "AoP (deg)" },
  { value: "true_anomaly", label: "TA (deg)" },
  { value: "semi_latus_rectum", label: "p (km)" },
];

function renderElementTargetsParam(field, item, p, updateItemParam) {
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
}

function renderTimeWindowParam(field, item, p, updateItemParam) {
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
}

function renderCheckboxParam(field, item, p, updateItemParam) {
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
}

function renderNumberParam(field, item, p, updateItemParam, nextInline) {
  field.appendChild(el("label", "", p.label));
  const row = el("div", "script-param-row");
  const input = document.createElement("input");
  input.type = "number";
  input.step = p.step || "any";
  input.value = item.params[p.key] ?? p.default ?? "";
  input.addEventListener("change", (e) => updateItemParam(item.id, p.key, parseFloat(e.target.value)));
  row.appendChild(input);
  field.appendChild(row);
  return nextInline ? row : null;
}

// ---------------------------------------------------------------------------
// Dispatcher — renders all params for a queue item
// ---------------------------------------------------------------------------

/**
 * Render all parameter fields for a queue item into the given container.
 * @param {HTMLElement} container - The parent element to append fields to.
 * @param {Object} item - The queue item.
 * @param {Array} paramDefs - Parameter definitions for the item type.
 * @param {Function} updateItemParam - Callback to update a param value.
 */
export function renderParamFields(container, item, paramDefs, updateItemParam) {
  if (paramDefs.length === 0) return;

  const paramsDiv = el("div", "script-item-params");
  let lastControlRow = null;

  for (let i = 0; i < paramDefs.length; i++) {
    const p = paramDefs[i];
    const nextInline = paramDefs[i + 1]?.type === "checkbox" && paramDefs[i + 1]?.inline;
    const field = el("div", "script-param-field");

    if (p.type === "body") {
      renderBodyParam(field, item, p, updateItemParam);
      lastControlRow = null;
    } else if (p.type === "select") {
      const row = renderSelectParam(field, item, p, updateItemParam);
      lastControlRow = nextInline ? row : null;
    } else if (p.type === "element_targets") {
      renderElementTargetsParam(field, item, p, updateItemParam);
      lastControlRow = null;
    } else if (p.type === "time_window") {
      renderTimeWindowParam(field, item, p, updateItemParam);
      lastControlRow = null;
    } else if (p.type === "checkbox") {
      if (p.inline && lastControlRow) {
        // Inline checkbox appends to the previous field's row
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
      renderCheckboxParam(field, item, p, updateItemParam);
      lastControlRow = null;
    } else {
      lastControlRow = renderNumberParam(field, item, p, updateItemParam, nextInline);
    }

    paramsDiv.appendChild(field);
  }

  container.appendChild(paramsDiv);
}
