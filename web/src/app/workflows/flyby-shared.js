/**
 * Shared utilities for flyby workflows: formatting, sequence manipulation,
 * body catalog helpers, and result HTML rendering.
 */

import {
  getBodyDisplayName,
  getBodyName,
  isAsteroidBodyId,
} from "../../features/simulation-form/body-systems.js";
import { formatEpoch } from "../../data/epoch-utils.js";
import { bodyColors } from "../constants.js";
import { escapeHtml } from "../utils.js";

export const TISSERAND_COLORS = {
  mercury: "#8C7E6C",
  venus: "#E8CDA0",
  earth: "#2B65EC",
  mars: "#C1440E",
  jupiter: "#C88B3A",
  saturn: "#F4D03F",
};

export const MGADSM_BODY_FALLBACK_IDS = [
  "mercury",
  "venus",
  "earth",
  "mars",
  "jupiter",
  "saturn",
  "uranus",
  "neptune",
];

export function formatMissionMode(mode) {
  switch (String(mode || "")) {
    case "orbit_insertion":
      return "Onboard insertion";
    case "total_dv_orbit_insertion":
      return "Total insertion";
    case "rendezvous":
      return "Rendezvous";
    case "total_dv_rendezvous":
      return "Total rendezvous";
    case "asteroid_target":
      return "Asteroid target";
    default:
      return String(mode || "Unknown");
  }
}

export function formatTrajectoryModelLabel(model) {
  return String(model || "").toLowerCase() === "mga" ? "MGA" : "MGADSM";
}

export function formatSequenceLabel(sequence) {
  return (Array.isArray(sequence) ? sequence : [])
    .map((bodyId) => getBodyDisplayName(bodyId))
    .join(" → ");
}

export function formatLegFamily(leg) {
  const revs = Number(leg?.revolutions ?? 0);
  const path = String(leg?.path || "short");
  const branch = String(leg?.branch || "right");
  return `${revs} rev, ${path}, ${branch}`;
}

export function summarizeMgadsmSolution(result) {
  if (!result) return "No solution";
  const launch = formatEpoch(result.launch_epoch, "launch n/a").trim() || "launch n/a";
  const tof = Number.isFinite(Number(result.total_tof_days))
    ? `${Number(result.total_tof_days).toFixed(0)} d`
    : "TOF n/a";
  const objective = Number.isFinite(Number(result.total_dv))
    ? `J ${Number(result.total_dv).toFixed(3)} km/s`
    : "J n/a";
  return `${objective} | ${launch} | ${tof}`;
}

export function buildMgadsmSolutionArtifactId(sequence, result) {
  const seq = (Array.isArray(sequence) ? sequence : []).map((part) => String(part || "").toLowerCase()).join("-");
  const launchKey = String(formatEpoch(result?.launch_epoch) || "unknown")
    .toLowerCase()
    .replaceAll(/[^a-z0-9]+/g, "-")
    .replaceAll(/^-+|-+$/g, "");
  return `mgadsm-solution:${seq || "sequence"}:${launchKey || "launch"}`;
}

export function buildMgadsmTrajectoryArtifactId(sequence, result) {
  return `mgadsm-trajectory:${buildMgadsmSolutionArtifactId(sequence, result).replace(/^mgadsm-solution:/, "")}`;
}

export function bodyEntriesFromIds(ids, colors = bodyColors) {
  return ids.map((id) => ({
    id,
    label: getBodyDisplayName(id),
    color: colors[id] || "#808080",
  }));
}

export function getMgadsmSelectableBodies(bodyCatalog) {
  const catalogBodies = (Array.isArray(bodyCatalog) ? bodyCatalog : [])
    .map((body) => {
      const id = String(getBodyName(body) || "").trim().toLowerCase();
      return id ? { ...body, id } : null;
    })
    .filter((body) => body && body.id !== "sun" && !isAsteroidBodyId(body.id));

  if (catalogBodies.length > 0) return catalogBodies;
  return MGADSM_BODY_FALLBACK_IDS.map((id) => ({ id }));
}

export function bodyEntriesFromCatalog(bodyCatalog) {
  return getMgadsmSelectableBodies(bodyCatalog).map((body) => ({
    id: body.id,
    label: getBodyDisplayName(body, bodyCatalog),
    color: body.color || bodyColors[body.id] || "#808080",
  }));
}

export function sameSequence(a, b) {
  if (!Array.isArray(a) || !Array.isArray(b) || a.length !== b.length) return false;
  return a.every((value, index) => value === b[index]);
}

export function buildInitialSequencePrefix(departureBody, prefix = []) {
  const start = String(departureBody || "").trim().toLowerCase();
  if (!start) return [];

  const normalized = Array.isArray(prefix)
    ? prefix.map((value) => String(value || "").trim().toLowerCase()).filter(Boolean)
    : [];
  if (normalized[0] !== start) return [start];
  return normalized;
}

export function getMatchingSequences(prefix, sequences) {
  const normalizedPrefix = Array.isArray(prefix) ? prefix : [];
  return (Array.isArray(sequences) ? sequences : []).filter((sequence) =>
    normalizedPrefix.every((bodyId, index) => sequence[index] === bodyId));
}

export function getNextBodyOptions(prefix, sequences, bodyCatalog) {
  const counts = new Map();
  for (const sequence of getMatchingSequences(prefix, sequences)) {
    const nextBodyId = sequence[prefix.length];
    if (!nextBodyId) continue;
    counts.set(nextBodyId, (counts.get(nextBodyId) || 0) + 1);
  }

  return Array.from(counts.entries())
    .map(([bodyId, count]) => ({ bodyId, count }))
    .sort((left, right) =>
      getBodyDisplayName(left.bodyId, bodyCatalog).localeCompare(
        getBodyDisplayName(right.bodyId, bodyCatalog),
      ));
}

export function resolveCompletedSequence(prefix, sequences) {
  const matching = getMatchingSequences(prefix, sequences);
  if (matching.length !== 1) return null;
  return sameSequence(matching[0], prefix) ? matching[0] : null;
}

export function normalizeSequencePrefix(prefix, sequences, departureBody) {
  let nextPrefix = buildInitialSequencePrefix(departureBody, prefix);
  while (nextPrefix.length > 1 && getMatchingSequences(nextPrefix, sequences).length === 0) {
    nextPrefix = nextPrefix.slice(0, -1);
  }
  return nextPrefix;
}

export function buildMgadsmResultHtml(result) {
  if (!result) {
    return '<div class="workflow-meta-empty">No result.</div>';
  }

  const launchStr = formatEpoch(result.launch_epoch, "—");
  const decision = result.decision || {};
  const trajectoryModel = String(result.trajectory_model || "mgadsm").toLowerCase();
  const isMga = trajectoryModel === "mga";
  const legRows = (result.legs || []).map((leg, i) => {
    const dsmCell = leg.dsm_dv > 0.001 ? `${leg.dsm_dv.toFixed(3)} km/s` : "—";
    if (isMga) {
      return `<tr>
        <td>${i + 1}</td>
        <td>${escapeHtml(formatSequenceLabel([leg.departure_body, leg.arrival_body]))}</td>
        <td>${escapeHtml(formatLegFamily(leg))}</td>
        <td>${leg.tof_days?.toFixed(1) ?? "—"}</td>
        <td>${leg.v_inf_dep_mag?.toFixed(3) ?? "—"}</td>
        <td>${leg.v_inf_arr_mag?.toFixed(3) ?? "—"}</td>
      </tr>`;
    }
    return `<tr>
      <td>${i + 1}</td>
      <td>${escapeHtml(formatSequenceLabel([leg.departure_body, leg.arrival_body]))}</td>
      <td>${escapeHtml(formatLegFamily(leg))}</td>
      <td>${leg.tof_days?.toFixed(1) ?? "—"}</td>
      <td>${escapeHtml(formatEpoch(leg.dsm_epoch, "—"))}</td>
      <td>${dsmCell}</td>
      <td>${leg.v_inf_dep_mag?.toFixed(3) ?? "—"}</td>
      <td>${leg.v_inf_arr_mag?.toFixed(3) ?? "—"}</td>
    </tr>`;
  }).join("");

  const flybyRows = (result.flybys || []).map((flyby, i) => {
    if (isMga) {
      return `<tr>
        <td>${i + 1}</td>
        <td>${escapeHtml(getBodyDisplayName(flyby.body))}</td>
        <td>${escapeHtml(formatEpoch(flyby.epoch, "—"))}</td>
        <td>${flyby.periapsis_radius_km?.toFixed(0) ?? "—"}</td>
        <td>${flyby.periapsis_altitude_km?.toFixed(0) ?? "—"}</td>
        <td>${Number(flyby.delta_v ?? 0).toFixed(3)}</td>
        <td>${flyby.turning_angle_deg?.toFixed(2) ?? "—"}</td>
        <td>${flyby.v_inf_in_mag?.toFixed(3) ?? "—"}</td>
        <td>${flyby.v_inf_out_mag?.toFixed(3) ?? "—"}</td>
      </tr>`;
    }
    return `<tr>
      <td>${i + 1}</td>
      <td>${escapeHtml(getBodyDisplayName(flyby.body))}</td>
      <td>${escapeHtml(formatEpoch(flyby.epoch, "—"))}</td>
      <td>${flyby.periapsis_radius_km?.toFixed(0) ?? "—"}</td>
      <td>${flyby.periapsis_altitude_km?.toFixed(0) ?? "—"}</td>
      <td>${flyby.turning_angle_deg?.toFixed(2) ?? "—"}</td>
      <td>${flyby.v_inf_in_mag?.toFixed(3) ?? "—"}</td>
      <td>${flyby.v_inf_out_mag?.toFixed(3) ?? "—"}</td>
    </tr>`;
  }).join("");
  const launchDirectionRow = isMga
    ? ""
    : `<tr><td>Launch direction</td><td>u=${Number(decision.launch_dir_u ?? 0).toFixed(3)}, v=${Number(decision.launch_dir_v ?? 0).toFixed(3)}</td></tr>`;
  const dsmSummaryRow = isMga
    ? `<tr><td>Total flyby ΔV</td><td>${Number(result.total_flyby_dv ?? 0).toFixed(3)} km/s</td></tr>`
    : `<tr><td>Total DSM ΔV</td><td>${result.total_dsm_dv.toFixed(3)} km/s</td></tr>`;
  const legHeader = isMga
    ? `<thead><tr><th>#</th><th>Leg</th><th>Family</th><th>TOF (d)</th><th>v∞ dep</th><th>v∞ arr</th></tr></thead>`
    : `<thead><tr><th>#</th><th>Leg</th><th>Family</th><th>TOF (d)</th><th>DSM epoch</th><th>DSM ΔV</th><th>v∞ dep</th><th>v∞ arr</th></tr></thead>`;
  const flybyHeader = isMga
    ? `<thead><tr><th>#</th><th>Body</th><th>Epoch</th><th>rp (km)</th><th>Alt (km)</th><th>Flyby ΔV</th><th>Turn (deg)</th><th>v∞ in</th><th>v∞ out</th></tr></thead>`
    : `<thead><tr><th>#</th><th>Body</th><th>Epoch</th><th>rp (km)</th><th>Alt (km)</th><th>Turn (deg)</th><th>v∞ in</th><th>v∞ out</th></tr></thead>`;

  return `
    <div class="workflow-meta-title">Mission Summary</div>
    <table class="workflow-coeff-table" style="width:100%;font-size:0.82em;">
      <tbody>
        <tr><td>Trajectory model</td><td>${escapeHtml(formatTrajectoryModelLabel(trajectoryModel))}</td></tr>
        <tr><td>Mode</td><td>${escapeHtml(formatMissionMode(result.mission_mode))}</td></tr>
        <tr><td>Launch</td><td>${escapeHtml(launchStr)}</td></tr>
        <tr><td>Objective J</td><td><strong>${result.total_dv.toFixed(3)} km/s</strong></td></tr>
        <tr><td>Onboard ΔV</td><td>${result.onboard_dv.toFixed(3)} km/s</td></tr>
        <tr><td>Launch v∞</td><td>${result.launch_vinf.toFixed(3)} km/s</td></tr>
        <tr><td>C3 (departure)</td><td>${result.c3_departure.toFixed(2)} km²/s²</td></tr>
        <tr><td>Departure ΔV eqv</td><td>${result.departure_dv.toFixed(3)} km/s</td></tr>
        ${dsmSummaryRow}
        <tr><td>Arrival ΔV</td><td>${result.arrival_dv.toFixed(3)} km/s</td></tr>
        <tr><td>Arrival v∞</td><td>${result.v_inf_arrival.toFixed(3)} km/s</td></tr>
        <tr><td>Total TOF</td><td>${result.total_tof_days.toFixed(1)} days</td></tr>
        ${launchDirectionRow}
      </tbody>
    </table>
    ${legRows ? `
    <div class="workflow-meta-title" style="margin-top:6px;">Leg Details</div>
    <table class="workflow-coeff-table" style="width:100%;font-size:0.78em;">
      ${legHeader}
      <tbody>${legRows}</tbody>
    </table>` : ""}
    ${flybyRows ? `
    <div class="workflow-meta-title" style="margin-top:6px;">Flyby Details</div>
    <table class="workflow-coeff-table" style="width:100%;font-size:0.78em;">
      ${flybyHeader}
      <tbody>${flybyRows}</tbody>
    </table>` : ""}
  `;
}

export function syncSelectOptions(selectEl, bodyEntries, preferredValue) {
  if (!selectEl) return;
  const currentValue = String(selectEl.value || "").trim().toLowerCase();
  const nextValue = currentValue || preferredValue;

  selectEl.innerHTML = "";
  for (const optionDef of bodyEntries) {
    const option = document.createElement("option");
    option.value = optionDef.id;
    option.textContent = optionDef.label;
    selectEl.appendChild(option);
  }

  if (bodyEntries.some((option) => option.id === nextValue)) {
    selectEl.value = nextValue;
  } else if (bodyEntries.some((option) => option.id === preferredValue)) {
    selectEl.value = preferredValue;
  } else if (bodyEntries[0]) {
    selectEl.value = bodyEntries[0].id;
  }
}
