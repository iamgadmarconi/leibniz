/**
 * Structured UI for maneuver nodes: add/remove, epoch + delta-v fields.
 */

import {
  addManeuver,
  clearManeuvers,
  getManeuvers,
  removeManeuver,
  subscribe,
  updateManeuver,
} from "./maneuver-state.js";

function parseNum(val, fallback = 0) {
  const n = Number(val);
  return Number.isFinite(n) ? n : fallback;
}

function createNodeEl(m, index) {
  const div = document.createElement("div");
  div.className = "maneuver-node";
  div.dataset.maneuverId = m.id;
  div.innerHTML = `
    <div class="maneuver-node-header">
      <span class="maneuver-node-label">Maneuver ${index + 1}</span>
      <button type="button" class="maneuver-node-remove" aria-label="Remove maneuver">&times;</button>
    </div>
    <div class="maneuver-node-fields">
      <div class="maneuver-field">
        <label>Epoch (s)</label>
        <input type="number" step="any" data-field="epoch" value="${m.epoch}" placeholder="0" />
      </div>
      <div class="maneuver-field">
        <label>vx (km/s)</label>
        <input type="number" step="any" data-field="vx" value="${m.delta_v[0]}" placeholder="0" />
      </div>
      <div class="maneuver-field">
        <label>vy (km/s)</label>
        <input type="number" step="any" data-field="vy" value="${m.delta_v[1]}" placeholder="0" />
      </div>
      <div class="maneuver-field">
        <label>vz (km/s)</label>
        <input type="number" step="any" data-field="vz" value="${m.delta_v[2]}" placeholder="0" />
      </div>
    </div>
  `;

  const removeBtn = div.querySelector(".maneuver-node-remove");
  removeBtn.onclick = () => removeManeuver(m.id);

  const inputs = div.querySelectorAll("input[data-field]");
  inputs.forEach((input) => {
    input.onchange = () => syncNodeFromInputs(div, m.id);
    input.onblur = () => syncNodeFromInputs(div, m.id);
  });

  return div;
}

function syncNodeFromInputs(nodeEl, id) {
  const epochInput = nodeEl.querySelector('input[data-field="epoch"]');
  const vxInput = nodeEl.querySelector('input[data-field="vx"]');
  const vyInput = nodeEl.querySelector('input[data-field="vy"]');
  const vzInput = nodeEl.querySelector('input[data-field="vz"]');
  updateManeuver(id, {
    epoch: parseNum(epochInput?.value, 0),
    delta_v: [
      parseNum(vxInput?.value, 0),
      parseNum(vyInput?.value, 0),
      parseNum(vzInput?.value, 0),
    ],
  });
}

function renderList(container, statusEl) {
  const list = getManeuvers();
  container.innerHTML = "";

  if (list.length === 0) {
    const empty = document.createElement("p");
    empty.className = "maneuver-empty";
    empty.textContent = "No maneuvers. Click Add to insert a burn.";
    container.appendChild(empty);
    if (statusEl) statusEl.textContent = "";
    return;
  }

  list.forEach((m, i) => {
    container.appendChild(createNodeEl(m, i));
  });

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

export function initManeuverUI(root = document) {
  const container = root.getElementById("maneuverNodesList");
  const addBtn = root.getElementById("maneuverAddBtn");
  const clearBtn = root.getElementById("maneuverClearBtn");
  const statusEl = root.getElementById("maneuversStatus");

  if (!container) return;

  addBtn?.addEventListener("click", () => {
    addManeuver({ epoch: 0, delta_v: [0, 0, 0] });
  });

  clearBtn?.addEventListener("click", () => {
    clearManeuvers();
  });

  const unsub = subscribe(() => renderList(container, statusEl));
  renderList(container, statusEl);

  return () => unsub();
}
