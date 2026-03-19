/**
 * Structured UI for maneuver nodes: add/remove, epoch + delta-v fields,
 * and event-triggered burn configuration.
 */

import { getBodyCatalog } from "./state.js";
import {
  addManeuver,
  clearManeuvers,
  EVENT_CONDITIONS,
  getManeuvers,
  removeManeuver,
  reorderManeuvers,
  subscribe,
  updateManeuver,
} from "./maneuver-state.js";
import {
  getSpacecraft,
  getResolvedActiveSpacecraftId,
  subscribe as subscribeSc,
} from "./spacecraft-state.js";
import { parseNum, escapeHtml, buildBodySelectOptions } from "./utils.js";

let draggingManeuverId = null;

const FRAME_LABELS = {
  inertial: ["vx (km/s)", "vy (km/s)", "vz (km/s)"],
  lvlh: ["R (km/s)", "S (km/s)", "W (km/s)"],
  vnb: ["V (km/s)", "N (km/s)", "B (km/s)"],
};

function conditionMeta(condId) {
  return EVENT_CONDITIONS.find((c) => c.id === condId) || EVENT_CONDITIONS[0];
}

function createNodeEl(m, index) {
  const div = document.createElement("div");
  div.className = "maneuver-node";
  div.dataset.maneuverId = m.id;
  const frame = m.frame || "inertial";
  const labels = FRAME_LABELS[frame] || FRAME_LABELS.inertial;
  const isEvent = m.trigger_type === "event";
  const meta = conditionMeta(m.event_condition);

  const conditionOptions = EVENT_CONDITIONS.map(
    (c) =>
      `<option value="${c.id}"${c.id === m.event_condition ? " selected" : ""}>${c.label}</option>`,
  ).join("");

  div.innerHTML = `
    <div class="maneuver-node-header">
      <span class="maneuver-node-drag" draggable="true" data-drag-handle aria-label="Drag to reorder">⋮⋮</span>
      <span class="maneuver-node-label">Maneuver ${index + 1}</span>
      <button type="button" class="maneuver-node-remove" aria-label="Remove maneuver">&times;</button>
    </div>
    <div class="maneuver-trigger-frame-row">
      <div class="maneuver-trigger-row">
        <label>Trigger</label>
        <select data-field="trigger_type" class="maneuver-trigger-select">
          <option value="epoch"${m.trigger_type === "epoch" ? " selected" : ""}>Epoch</option>
          <option value="event"${isEvent ? " selected" : ""}>Event</option>
        </select>
      </div>
      <div class="maneuver-frame-row">
        <label>Frame</label>
        <select data-field="frame" class="maneuver-frame-select">
          <option value="inertial"${frame === "inertial" ? " selected" : ""}>Inertial</option>
          <option value="lvlh"${frame === "lvlh" ? " selected" : ""}>LVLH (RSW)</option>
          <option value="vnb"${frame === "vnb" ? " selected" : ""}>VNB</option>
        </select>
      </div>
    </div>
    <div class="maneuver-epoch-row" ${isEvent ? 'style="display:none"' : ""}>
      <div class="maneuver-field">
        <label>Epoch (s)</label>
        <input type="number" step="any" data-field="epoch" value="${m.epoch}" placeholder="0" />
      </div>
    </div>
    <div class="maneuver-event-row" ${!isEvent ? 'style="display:none"' : ""}>
      <div class="maneuver-condition-body-row">
        <div class="maneuver-field">
          <label>Condition</label>
          <select data-field="event_condition" class="maneuver-event-condition">${conditionOptions}</select>
        </div>
        <div class="maneuver-field maneuver-body-field" ${!meta.hasBody ? 'style="display:none"' : ""}>
          <label>Body</label>
          <select data-field="event_body" class="maneuver-body-select">${buildBodySelectOptions(m.event_body, getBodyCatalog())}</select>
        </div>
      </div>
      <div class="maneuver-field">
        <label>Occurrence</label>
        <input type="number" min="1" step="1" data-field="event_occurrence" value="${m.event_occurrence}" />
      </div>
      <div class="maneuver-field">
        <label>Offset (s)</label>
        <input type="number" step="any" data-field="event_offset" value="${m.event_offset}" placeholder="0" />
      </div>
      <div class="maneuver-field maneuver-threshold-field" ${!meta.hasThreshold ? 'style="display:none"' : ""}>
        <label data-threshold-label>${meta.thresholdLabel || "Threshold"}</label>
        <input type="number" step="any" data-field="event_threshold" value="${m.event_threshold ?? meta.thresholdDefault ?? ""}" />
      </div>
      <div class="maneuver-field maneuver-direction-field" ${!meta.hasDirection ? 'style="display:none"' : ""}>
        <label>Direction</label>
        <select data-field="event_direction">
          <option value="either"${m.event_direction === "either" ? " selected" : ""}>Either</option>
          <option value="ascending"${m.event_direction === "ascending" ? " selected" : ""}>Ascending</option>
          <option value="descending"${m.event_direction === "descending" ? " selected" : ""}>Descending</option>
        </select>
      </div>
    </div>
    <div class="maneuver-node-fields">
      <div class="maneuver-field">
        <label data-dv-label="0">${labels[0]}</label>
        <input type="number" step="any" data-field="vx" value="${m.delta_v[0]}" placeholder="0" />
      </div>
      <div class="maneuver-field">
        <label data-dv-label="1">${labels[1]}</label>
        <input type="number" step="any" data-field="vy" value="${m.delta_v[1]}" placeholder="0" />
      </div>
      <div class="maneuver-field">
        <label data-dv-label="2">${labels[2]}</label>
        <input type="number" step="any" data-field="vz" value="${m.delta_v[2]}" placeholder="0" />
      </div>
    </div>
  `;

  // --- Event handlers ---
  const removeBtn = div.querySelector(".maneuver-node-remove");
  removeBtn.onclick = () => removeManeuver(m.id);

  // Trigger type toggle
  const triggerSelect = div.querySelector('select[data-field="trigger_type"]');
  triggerSelect.onchange = () => {
    const tt = triggerSelect.value;
    updateManeuver(m.id, { trigger_type: tt });
    div.querySelector(".maneuver-epoch-row").style.display = tt === "epoch" ? "" : "none";
    div.querySelector(".maneuver-event-row").style.display = tt === "event" ? "" : "none";
  };

  // Drag to reorder
  const dragHandle = div.querySelector("[data-drag-handle]");
  if (dragHandle) {
    dragHandle.ondragstart = (e) => {
      e.dataTransfer.effectAllowed = "move";
      const fromIndex = getManeuvers().findIndex((x) => x.id === m.id);
      e.dataTransfer.setData("application/json", JSON.stringify({ maneuverId: m.id, index: fromIndex }));
      draggingManeuverId = m.id;
      div.classList.add("maneuver-node-dragging");
    };
    dragHandle.ondragend = () => {
      draggingManeuverId = null;
      div.classList.remove("maneuver-node-dragging");
    };
  }
  div.ondragover = (e) => {
    if (e.dataTransfer.types.includes("application/json") && draggingManeuverId !== m.id) {
      e.preventDefault();
      e.dataTransfer.dropEffect = "move";
      div.classList.add("maneuver-node-drag-over");
    }
  };
  div.ondragleave = () => div.classList.remove("maneuver-node-drag-over");
  div.ondrop = (e) => {
    e.preventDefault();
    div.classList.remove("maneuver-node-drag-over");
    try {
      const { maneuverId, index: fromIndex } = JSON.parse(e.dataTransfer.getData("application/json"));
      if (maneuverId === m.id) return;
      const toIndex = getManeuvers().findIndex((x) => x.id === m.id);
      if (fromIndex >= 0 && toIndex >= 0 && fromIndex !== toIndex) {
        reorderManeuvers(fromIndex, toIndex);
      }
    } catch (_) {}
  };

  // Event condition change → show/hide threshold and direction fields
  const condSelect = div.querySelector('select[data-field="event_condition"]');
  condSelect.onchange = () => {
    const newMeta = conditionMeta(condSelect.value);
    updateManeuver(m.id, { event_condition: condSelect.value });
    const threshField = div.querySelector(".maneuver-threshold-field");
    const dirField = div.querySelector(".maneuver-direction-field");
    const bodyField = div.querySelector(".maneuver-body-field");
    threshField.style.display = newMeta.hasThreshold ? "" : "none";
    dirField.style.display = newMeta.hasDirection ? "" : "none";
    if (bodyField) bodyField.style.display = newMeta.hasBody ? "" : "none";
    const threshLabel = div.querySelector("[data-threshold-label]");
    if (threshLabel) threshLabel.textContent = newMeta.thresholdLabel || "Threshold";
  };

  // Frame select
  const frameSelect = div.querySelector('select[data-field="frame"]');
  frameSelect.onchange = () => {
    const newFrame = frameSelect.value;
    updateManeuver(m.id, { frame: newFrame });
    const newLabels = FRAME_LABELS[newFrame] || FRAME_LABELS.inertial;
    div.querySelectorAll("[data-dv-label]").forEach((lbl) => {
      const idx = parseInt(lbl.dataset.dvLabel, 10);
      lbl.textContent = newLabels[idx];
    });
  };

  // Body select (event_body)
  const bodySelect = div.querySelector('select[data-field="event_body"]');
  if (bodySelect) {
    bodySelect.onchange = () => syncNodeFromInputs(div, m.id);
  }

  // All inputs
  const inputs = div.querySelectorAll("input[data-field], select[data-field]");
  inputs.forEach((input) => {
    if (input.tagName === "SELECT") return; // handled above
    input.onchange = () => syncNodeFromInputs(div, m.id);
    input.onblur = () => syncNodeFromInputs(div, m.id);
  });

  return div;
}

function syncNodeFromInputs(nodeEl, id) {
  const get = (field) => nodeEl.querySelector(`[data-field="${field}"]`);
  updateManeuver(id, {
    epoch: parseNum(get("epoch")?.value, 0),
    delta_v: [
      parseNum(get("vx")?.value, 0),
      parseNum(get("vy")?.value, 0),
      parseNum(get("vz")?.value, 0),
    ],
    frame: get("frame")?.value || "inertial",
    trigger_type: get("trigger_type")?.value || "epoch",
    event_condition: get("event_condition")?.value || "periapsis",
    event_occurrence: parseNum(get("event_occurrence")?.value, 1),
    event_offset: parseNum(get("event_offset")?.value, 0),
    event_threshold: get("event_threshold")?.value !== "" ? parseNum(get("event_threshold")?.value) : null,
    event_direction: get("event_direction")?.value || "either",
    event_body: get("event_body")?.value?.trim() || null,
  });
}

/** Return the spacecraft id selected in the maneuver spacecraft dropdown, or null. */
function getSelectedManeuverScId() {
  const sel = document.getElementById("maneuverSpacecraftSelect");
  return sel?.value || null;
}

/** Patch existing DOM to match state without destroying focused inputs. */
function patchList(container, statusEl) {
  const filterScId = getSelectedManeuverScId();
  const all = getManeuvers();
  // Show maneuvers assigned to the selected spacecraft (or unassigned)
  const list = filterScId
    ? all.filter((m) => !m.spacecraft_id || m.spacecraft_id === filterScId)
    : all;

  if (list.length === 0) {
    container.innerHTML = "";
    const empty = document.createElement("p");
    empty.className = "maneuver-empty";
    empty.textContent = "No maneuvers. Click Add to insert a burn.";
    container.appendChild(empty);
    if (statusEl) statusEl.textContent = "";
    return;
  }

  const emptyEl = container.querySelector(".maneuver-empty");
  if (emptyEl) emptyEl.remove();

  const existing = new Map();
  for (const child of Array.from(container.children)) {
    if (child.dataset.maneuverId) existing.set(child.dataset.maneuverId, child);
  }

  const activeEl = document.activeElement;

  let prevNode = null;
  for (let i = 0; i < list.length; i++) {
    const m = list[i];
    let nodeEl = existing.get(m.id);

    if (nodeEl) {
      // Update label index
      const label = nodeEl.querySelector(".maneuver-node-label");
      const expectedLabel = `Maneuver ${i + 1}`;
      if (label && label.textContent !== expectedLabel) {
        label.textContent = expectedLabel;
      }

      // Update trigger type visibility
      const triggerSelect = nodeEl.querySelector('select[data-field="trigger_type"]');
      const isEvent = m.trigger_type === "event";
      if (triggerSelect && triggerSelect !== activeEl && triggerSelect.value !== m.trigger_type) {
        triggerSelect.value = m.trigger_type;
      }
      const epochRow = nodeEl.querySelector(".maneuver-epoch-row");
      const eventRow = nodeEl.querySelector(".maneuver-event-row");
      if (epochRow) epochRow.style.display = m.trigger_type === "epoch" ? "" : "none";
      if (eventRow) eventRow.style.display = isEvent ? "" : "none";

      // Update frame select and labels
      const frameSelect = nodeEl.querySelector('select[data-field="frame"]');
      const currentFrame = m.frame || "inertial";
      if (frameSelect && frameSelect !== activeEl && frameSelect.value !== currentFrame) {
        frameSelect.value = currentFrame;
      }
      const frameLabels = FRAME_LABELS[currentFrame] || FRAME_LABELS.inertial;
      nodeEl.querySelectorAll("[data-dv-label]").forEach((lbl) => {
        const idx = parseInt(lbl.dataset.dvLabel, 10);
        if (lbl.textContent !== frameLabels[idx]) lbl.textContent = frameLabels[idx];
      });

      // Update input values (skip focused input)
      const fieldMap = {
        epoch: m.epoch,
        vx: m.delta_v[0],
        vy: m.delta_v[1],
        vz: m.delta_v[2],
        event_occurrence: m.event_occurrence,
        event_offset: m.event_offset,
        event_threshold: m.event_threshold ?? "",
      };
      for (const [field, val] of Object.entries(fieldMap)) {
        const input = nodeEl.querySelector(`input[data-field="${field}"]`);
        if (input && input !== activeEl) {
          const strVal = String(val);
          if (input.value !== strVal) input.value = strVal;
        }
      }

      // Update selects
      const selectMap = {
        event_condition: m.event_condition,
        event_direction: m.event_direction,
        event_body: m.event_body || "",
      };
      for (const [field, val] of Object.entries(selectMap)) {
        const sel = nodeEl.querySelector(`select[data-field="${field}"]`);
        if (sel && sel !== activeEl && sel.value !== val) sel.value = val;
      }

      // Show/hide conditional fields
      const meta = conditionMeta(m.event_condition);
      const threshField = nodeEl.querySelector(".maneuver-threshold-field");
      const dirField = nodeEl.querySelector(".maneuver-direction-field");
      const bodyField = nodeEl.querySelector(".maneuver-body-field");
      if (threshField) threshField.style.display = meta.hasThreshold ? "" : "none";
      if (dirField) dirField.style.display = meta.hasDirection ? "" : "none";
      if (bodyField) bodyField.style.display = meta.hasBody ? "" : "none";

      existing.delete(m.id);
    } else {
      nodeEl = createNodeEl(m, i);
    }

    const expectedAfter = prevNode ? prevNode.nextSibling : container.firstChild;
    if (nodeEl !== expectedAfter) {
      if (prevNode) {
        prevNode.after(nodeEl);
      } else {
        container.prepend(nodeEl);
      }
    }
    prevNode = nodeEl;
  }

  for (const orphan of existing.values()) {
    orphan.remove();
  }

  // Update status
  const total = list.reduce(
    (sum, m) =>
      sum +
      Math.sqrt(
        m.delta_v[0] ** 2 + m.delta_v[1] ** 2 + m.delta_v[2] ** 2,
      ),
    0,
  );
  if (statusEl) {
    statusEl.textContent = `${list.length} maneuver(s) · Total Δv: ${total.toFixed(4)} km/s`;
  }
}

function populateSpacecraftSelector(selectEl) {
  if (!selectEl) return;
  const scList = getSpacecraft();
  const prevValue = selectEl.value;
  selectEl.innerHTML = scList
    .map((sc) => `<option value="${sc.id}">${sc.name}</option>`)
    .join("");
  // Restore previous selection if still valid
  if (scList.some((sc) => sc.id === prevValue)) {
    selectEl.value = prevValue;
  } else if (scList.length > 0) {
    selectEl.value = scList[0].id;
  }
}

export function initManeuverUI(root = document) {
  const container = root.getElementById("maneuverNodesList");
  const wrap = root.getElementById("workspaceScriptingWrap");
  const statusEl = root.getElementById("maneuversStatus");
  const scSelect = root.getElementById("maneuverSpacecraftSelect");

  if (!container) return;

  // Populate spacecraft selector
  populateSpacecraftSelector(scSelect);

  // Re-render when spacecraft selector changes
  if (scSelect) {
    scSelect.onchange = () => patchList(container, statusEl);
  }

  wrap?.addEventListener("click", (e) => {
    const addBtn = e.target.closest("#maneuverAddBtn, [data-role='maneuverAddBtn']");
    const clearBtn = e.target.closest("#maneuverClearBtn, [data-role='maneuverClearBtn']");
    if (addBtn) {
      e.preventDefault();
      e.stopPropagation();
      const scId = getSelectedManeuverScId() || getResolvedActiveSpacecraftId();
      addManeuver({ epoch: 0, delta_v: [0, 0, 0], spacecraft_id: scId });
    } else if (clearBtn) {
      e.preventDefault();
      e.stopPropagation();
      clearManeuvers();
    }
  });

  const unsub = subscribe(() => patchList(container, statusEl));
  const unsubSc = subscribeSc(() => {
    populateSpacecraftSelector(scSelect);
    patchList(container, statusEl);
  });
  patchList(container, statusEl);

  return () => { unsub(); unsubSc(); };
}
