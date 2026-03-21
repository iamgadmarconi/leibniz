import { escapeHtml } from "../utils.js";

/**
 * Render a list of solution cards into a container element.
 * @param {HTMLElement} containerEl
 * @param {Array} solutions
 * @param {object} opts
 * @param {function} opts.formatSolution - (sol, idx) => HTML string for one card
 * @param {function} opts.onSelect - (idx) => void
 * @param {number} [opts.maxCards=15]
 */
export function renderSolutionCards(containerEl, solutions, { formatSolution, onSelect, maxCards = 15 }) {
  if (!containerEl) return;
  if (!solutions || solutions.length === 0) {
    containerEl.innerHTML = '<div class="workflow-meta-empty">No feasible solutions.</div>';
    return;
  }
  const rows = solutions.slice(0, maxCards).map((sol, idx) => formatSolution(sol, idx));
  containerEl.innerHTML =
    '<div class="workflow-meta-title">Ranked Solutions (click to inspect)</div>' +
    `<div class="workflow-sequence-list">${rows.join("")}</div>`;
  containerEl.querySelectorAll(".workflow-solution-card").forEach((row) => {
    row.addEventListener("click", () => {
      const idx = parseInt(row.dataset.solIdx ?? row.dataset.mgaSolIdx, 10);
      if (Number.isFinite(idx)) onSelect(idx);
    });
  });
}

/**
 * Render a meta table from rows of [label, value] pairs.
 * @param {Array<[string, string]>} rows
 * @returns {string} HTML table string
 */
export function renderMetaTable(rows) {
  const body = rows
    .filter(([, value]) => value != null && value !== "")
    .map(([label, value]) => `<tr><td>${escapeHtml(String(label))}</td><td>${value}</td></tr>`)
    .join("");
  return `<table class="workflow-coeff-table" style="width:100%;font-size:0.82em;"><tbody>${body}</tbody></table>`;
}

/** Status-type icon map for mini-status cards. */
const STATUS_ICONS = { ok: "✓", error: "✗", info: "ℹ" };

/**
 * Set status text and type on a mini-status element.
 * @param {HTMLElement} el
 * @param {string} text
 * @param {string} [type=""]  - "ok" | "error" | "info" | ""
 */
export function setStatus(el, text, type = "") {
  if (!el) return;
  const icon = STATUS_ICONS[type] || "";
  el.textContent = icon ? `${icon}  ${text}` : text;
  el.className = "mini-status" + (type ? ` mini-status--${type}` : "");
}
