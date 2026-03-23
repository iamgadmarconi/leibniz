/**
 * Instrument card: editable card for a single instrument inside the drawer.
 * Type-specific fields swap based on the instrument type (Strategy pattern).
 */

import { getInstrumentTypes, getInstrumentTypeKeys } from "../../app/instruments.js";

/**
 * Create a DOM element for one instrument card.
 *
 * @param {Document} doc
 * @param {{ id: string, name: string, type: string, config: object }} instrument
 * @returns {HTMLElement}
 */
export function createInstrumentCardElement(doc, instrument) {
  const card = doc.createElement("div");
  card.className = "instr-card";
  card.dataset.instrId = instrument.id;

  // Header: name input + remove button
  const header = doc.createElement("div");
  header.className = "instr-card-header";

  const nameInput = doc.createElement("input");
  nameInput.className = "instr-card-name";
  nameInput.type = "text";
  nameInput.value = instrument.name;
  nameInput.setAttribute("aria-label", "Instrument name");
  header.appendChild(nameInput);

  const removeBtn = doc.createElement("button");
  removeBtn.className = "instr-card-remove";
  removeBtn.innerHTML = "&times;";
  removeBtn.setAttribute("aria-label", "Remove instrument");
  header.appendChild(removeBtn);

  card.appendChild(header);

  // Body: type selector + type-specific fields
  const body = doc.createElement("div");
  body.className = "instr-card-body";

  // Type selector
  const typeRow = doc.createElement("div");
  typeRow.className = "instr-field-row";
  const typeLabel = doc.createElement("label");
  typeLabel.textContent = "Type";
  typeRow.appendChild(typeLabel);

  const typeSelect = doc.createElement("select");
  typeSelect.dataset.role = "instrType";
  const types = getInstrumentTypes();
  for (const key of getInstrumentTypeKeys()) {
    const opt = doc.createElement("option");
    opt.value = key;
    opt.textContent = types[key].label;
    if (key === instrument.type) opt.selected = true;
    typeSelect.appendChild(opt);
  }
  typeRow.appendChild(typeSelect);
  body.appendChild(typeRow);

  // Type-specific fields container
  const fieldsContainer = doc.createElement("div");
  fieldsContainer.dataset.role = "instrTypeFields";
  body.appendChild(fieldsContainer);

  card.appendChild(body);

  // Render initial type-specific fields
  renderTypeFields(fieldsContainer, instrument.type, instrument.config);

  return card;
}

/**
 * Read the current instrument state from a card's DOM inputs.
 *
 * @param {HTMLElement} cardEl
 * @returns {{ name: string, type: string, config: object }}
 */
export function readInstrumentFromCard(cardEl) {
  const name = cardEl.querySelector(".instr-card-name")?.value || "";
  const type = cardEl.querySelector('[data-role="instrType"]')?.value || "sensor";
  const fields = cardEl.querySelector('[data-role="instrTypeFields"]');

  let config = {};
  if (type === "sensor" && fields) {
    config = readSensorFields(fields);
  }

  return { name, type, config };
}

// ---------------------------------------------------------------------------
// Type-specific field rendering (Strategy pattern)
// ---------------------------------------------------------------------------

/**
 * Dispatch to the correct field renderer based on instrument type.
 * Adding a new type = adding a case here + a render function.
 */
function renderTypeFields(container, type, config) {
  container.innerHTML = "";
  switch (type) {
    case "sensor":
      renderSensorFields(container, config);
      break;
    default:
      container.textContent = `No configuration for type "${type}"`;
  }
}

/** Re-render type fields when the type dropdown changes. */
export function onTypeChange(cardEl) {
  const type = cardEl.querySelector('[data-role="instrType"]')?.value || "sensor";
  const container = cardEl.querySelector('[data-role="instrTypeFields"]');
  if (!container) return;
  const types = getInstrumentTypes();
  const defaults = types[type]?.defaults || {};
  renderTypeFields(container, type, defaults);
}

// ---------------------------------------------------------------------------
// Sensor fields
// ---------------------------------------------------------------------------

function renderSensorFields(container, config) {
  const c = config || {};

  // FOV type
  appendFieldRow(container, "FOV", () => {
    const sel = document.createElement("select");
    sel.dataset.role = "sensorFovType";
    for (const opt of ["circular", "rectangular"]) {
      const o = document.createElement("option");
      o.value = opt;
      o.textContent = opt;
      if (opt === (c.fov_type || "circular")) o.selected = true;
      sel.appendChild(o);
    }
    sel.addEventListener("change", () => toggleSensorFovFields(container, sel.value));
    return sel;
  });

  // Half-angle (circular)
  appendFieldRow(container, "Half-angle (deg)", () => {
    const inp = numInput(c.half_angle_deg ?? 30, 0.1, 89, 0.1);
    inp.dataset.role = "sensorHalfAngle";
    return inp;
  }, "sensorCircularRow");

  // Cross-track (rectangular)
  appendFieldRow(container, "Cross-track (deg)", () => {
    const inp = numInput(c.cross_track_deg ?? 10, 0.1, 89, 0.1);
    inp.dataset.role = "sensorCrossTrack";
    return inp;
  }, "sensorRectRow1");

  // Along-track (rectangular)
  appendFieldRow(container, "Along-track (deg)", () => {
    const inp = numInput(c.along_track_deg ?? 20, 0.1, 89, 0.1);
    inp.dataset.role = "sensorAlongTrack";
    return inp;
  }, "sensorRectRow2");

  // Pointing
  appendFieldRow(container, "Pointing", () => {
    const sel = document.createElement("select");
    sel.dataset.role = "sensorPointing";
    for (const opt of ["nadir", "off-nadir"]) {
      const o = document.createElement("option");
      o.value = opt;
      o.textContent = opt;
      if (opt === (c.pointing || "nadir")) o.selected = true;
      sel.appendChild(o);
    }
    sel.addEventListener("change", () => toggleSensorPointingFields(container, sel.value));
    return sel;
  });

  // Roll (off-nadir)
  appendFieldRow(container, "Roll (deg)", () => {
    const inp = numInput(c.roll_deg ?? 0, -90, 90, 0.1);
    inp.dataset.role = "sensorRoll";
    return inp;
  }, "sensorOffNadirRow1");

  // Pitch (off-nadir)
  appendFieldRow(container, "Pitch (deg)", () => {
    const inp = numInput(c.pitch_deg ?? 0, -90, 90, 0.1);
    inp.dataset.role = "sensorPitch";
    return inp;
  }, "sensorOffNadirRow2");

  // Set initial visibility
  toggleSensorFovFields(container, c.fov_type || "circular");
  toggleSensorPointingFields(container, c.pointing || "nadir");
}

function readSensorFields(container) {
  const q = (role) => container.querySelector(`[data-role="${role}"]`);
  const fov_type = q("sensorFovType")?.value || "circular";
  return {
    fov_type,
    half_angle_deg: parseFloat(q("sensorHalfAngle")?.value) || 30,
    cross_track_deg: parseFloat(q("sensorCrossTrack")?.value) || 10,
    along_track_deg: parseFloat(q("sensorAlongTrack")?.value) || 20,
    pointing: q("sensorPointing")?.value || "nadir",
    roll_deg: parseFloat(q("sensorRoll")?.value) || 0,
    pitch_deg: parseFloat(q("sensorPitch")?.value) || 0,
  };
}

function toggleSensorFovFields(container, fovType) {
  const isCircular = fovType === "circular";
  const show = (cls, visible) => {
    const el = container.querySelector(`.${cls}`);
    if (el) el.style.display = visible ? "" : "none";
  };
  show("sensorCircularRow", isCircular);
  show("sensorRectRow1", !isCircular);
  show("sensorRectRow2", !isCircular);
}

function toggleSensorPointingFields(container, pointing) {
  const isOffNadir = pointing === "off-nadir";
  const show = (cls, visible) => {
    const el = container.querySelector(`.${cls}`);
    if (el) el.style.display = visible ? "" : "none";
  };
  show("sensorOffNadirRow1", isOffNadir);
  show("sensorOffNadirRow2", isOffNadir);
}

// ---------------------------------------------------------------------------
// DOM helpers
// ---------------------------------------------------------------------------

function appendFieldRow(container, labelText, inputFactory, extraClass) {
  const row = document.createElement("div");
  row.className = "instr-field-row" + (extraClass ? ` ${extraClass}` : "");
  const label = document.createElement("label");
  label.textContent = labelText;
  row.appendChild(label);
  row.appendChild(inputFactory());
  container.appendChild(row);
}

function numInput(value, min, max, step) {
  const inp = document.createElement("input");
  inp.type = "number";
  inp.value = value;
  inp.min = min;
  inp.max = max;
  inp.step = step;
  return inp;
}
