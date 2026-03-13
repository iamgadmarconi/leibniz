/**
 * Flyby workflow actions: Tisserand graph rendering, MGADSM sequence enumeration,
 * global optimization, and ranked result display.
 */

import flatpickr from "flatpickr";
import { createBodySelector } from "../../ui/body-selector.js";
import {
  getBodyDisplayName,
  getBodyName,
  isAsteroidBodyId,
} from "../../features/simulation-form/body-systems.js";
import { bodyColors } from "../constants.js";

const TISSERAND_COLORS = {
  mercury: "#8C7E6C",
  venus: "#E8CDA0",
  earth: "#2B65EC",
  mars: "#C1440E",
  jupiter: "#C88B3A",
  saturn: "#F4D03F",
};

function escapeHtml(value) {
  return String(value ?? "")
    .replaceAll("&", "&amp;")
    .replaceAll("<", "&lt;")
    .replaceAll(">", "&gt;")
    .replaceAll('"', "&quot;")
    .replaceAll("'", "&#39;");
}

function formatMissionMode(mode) {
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

function formatTrajectoryModelLabel(model) {
  return String(model || "").toLowerCase() === "mga" ? "MGA" : "MGADSM";
}

function formatSequenceLabel(sequence) {
  return (Array.isArray(sequence) ? sequence : [])
    .map((bodyId) => getBodyDisplayName(bodyId))
    .join(" → ");
}

function formatLegFamily(leg) {
  const revs = Number(leg?.revolutions ?? 0);
  const path = String(leg?.path || "short");
  const branch = String(leg?.branch || "right");
  return `${revs} rev, ${path}, ${branch}`;
}

function summarizeMgadsmSolution(result) {
  if (!result) return "No solution";
  const launch = String(result.launch_epoch_utc || "").trim() || "launch n/a";
  const tof = Number.isFinite(Number(result.total_tof_days))
    ? `${Number(result.total_tof_days).toFixed(0)} d`
    : "TOF n/a";
  const objective = Number.isFinite(Number(result.total_dv))
    ? `J ${Number(result.total_dv).toFixed(3)} km/s`
    : "J n/a";
  return `${objective} | ${launch} | ${tof}`;
}

function buildMgadsmSolutionArtifactId(sequence, result) {
  const seq = (Array.isArray(sequence) ? sequence : []).map((part) => String(part || "").toLowerCase()).join("-");
  const launchKey = String(result?.launch_epoch_utc || "unknown")
    .toLowerCase()
    .replaceAll(/[^a-z0-9]+/g, "-")
    .replaceAll(/^-+|-+$/g, "");
  return `mgadsm-solution:${seq || "sequence"}:${launchKey || "launch"}`;
}

function buildMgadsmTrajectoryArtifactId(sequence, result) {
  return `mgadsm-trajectory:${buildMgadsmSolutionArtifactId(sequence, result).replace(/^mgadsm-solution:/, "")}`;
}

const MGADSM_BODY_FALLBACK_IDS = [
  "mercury",
  "venus",
  "earth",
  "mars",
  "jupiter",
  "saturn",
  "uranus",
  "neptune",
];

function bodyEntriesFromIds(ids, colors = bodyColors) {
  return ids.map((id) => ({
    id,
    label: getBodyDisplayName(id),
    color: colors[id] || "#808080",
  }));
}

function getMgadsmSelectableBodies(bodyCatalog) {
  const catalogBodies = (Array.isArray(bodyCatalog) ? bodyCatalog : [])
    .map((body) => {
      const id = String(getBodyName(body) || "").trim().toLowerCase();
      return id ? { ...body, id } : null;
    })
    .filter((body) => body && body.id !== "sun" && !isAsteroidBodyId(body.id));

  if (catalogBodies.length > 0) return catalogBodies;
  return MGADSM_BODY_FALLBACK_IDS.map((id) => ({ id }));
}

function bodyEntriesFromCatalog(bodyCatalog) {
  return getMgadsmSelectableBodies(bodyCatalog).map((body) => ({
    id: body.id,
    label: getBodyDisplayName(body, bodyCatalog),
    color: body.color || bodyColors[body.id] || "#808080",
  }));
}

export function createFlybyActions({
  appendWorkflowLog,
  setMiniStatus,
  plotController,
  artifactLibraryController,
  fetchTisserandGraph,
  fetchMGAEnumerate,
  fetchMGAOptimize,
  fetchMGADSMOptimize,
  fetchMGAPropagate,
  handleSimulationResult,
  setupPlaybackUI,
  addSpacecraftFocusButton,
  setMgadsmTrajectoryArc,
  getSimulationController,
  getEpochInputElement,
  els,
}) {
  let tisserandData = null;
  let mgadsmResult = null;
  let optimizeResult = null;
  let selectedSolutionIndex = -1;
  let latestMgadsmSolutionArtifactId = null;
  let latestMgadsmTrajectoryArtifactId = null;
  let enumeratedSequences = [];
  let selectedSequence = null;
  let selectedSequencePrefix = [];
  let mgaResult = null;
  let mgaOptimizeResult = null;
  let mgaSelectedSolutionIndex = -1;
  let mgaLatestSolutionArtifactId = null;
  let mgaLatestTrajectoryArtifactId = null;
  let mgaEnumeratedSequences = [];
  let mgaSelectedSequence = null;
  let mgaSelectedSequencePrefix = [];
  let mgadsmBodyCatalog = [];
  let isMgadsmEnumerating = false;
  let hasMgadsmEnumerationStarted = false;
  let mgadsmEnumerationError = "";
  let mgadsmEnumerateTimer = null;
  let mgadsmEnumerateRequestId = 0;
  let isMgaEnumerating = false;
  let hasMgaEnumerationStarted = false;
  let mgaEnumerationError = "";
  let mgaEnumerateTimer = null;
  let mgaEnumerateRequestId = 0;

  let tisserandSelectedIds = new Set(["venus", "earth", "mars", "jupiter"]);
  let flybySelectedIds = new Set(["venus", "earth", "mars"]);
  let mgaFlybySelectedIds = new Set(["venus", "earth", "mars"]);

  function getTisserandBodyEntries() {
    return bodyEntriesFromCatalog(mgadsmBodyCatalog);
  }

  function getMgadsmBodyEntries() {
    return bodyEntriesFromCatalog(mgadsmBodyCatalog);
  }

  function getMgaBodyEntries() {
    return bodyEntriesFromCatalog(mgadsmBodyCatalog);
  }

  function syncTisserandBodyControls() {
    const entries = getTisserandBodyEntries();
    const validIds = new Set(entries.map((entry) => entry.id));

    tisserandSelectedIds = new Set(
      Array.from(tisserandSelectedIds).filter((id) => validIds.has(id)),
    );
    tisserandBodySelector?.update({
      bodyEntries: entries,
      selectedIds: tisserandSelectedIds,
    });
  }

  function syncMgadsmSelectOptions(selectEl, preferredValue) {
    if (!selectEl) return;
    const options = getMgadsmBodyEntries();
    const currentValue = String(selectEl.value || "").trim().toLowerCase();
    const nextValue = currentValue || preferredValue;

    selectEl.innerHTML = "";
    for (const optionDef of options) {
      const option = document.createElement("option");
      option.value = optionDef.id;
      option.textContent = optionDef.label;
      selectEl.appendChild(option);
    }

    if (options.some((option) => option.id === nextValue)) {
      selectEl.value = nextValue;
    } else if (options.some((option) => option.id === preferredValue)) {
      selectEl.value = preferredValue;
    } else if (options[0]) {
      selectEl.value = options[0].id;
    }
  }

  function syncMgadsmBodyControls() {
    const entries = getMgadsmBodyEntries();
    const validIds = new Set(entries.map((entry) => entry.id));

    flybySelectedIds = new Set(
      Array.from(flybySelectedIds).filter((id) => validIds.has(id)),
    );
    syncMgadsmSelectOptions(els.workflowMgadsmDepartureBodyEl, "earth");
    syncMgadsmSelectOptions(els.workflowMgadsmArrivalBodyEl, "mars");
    flybyBodySelector?.update({
      bodyEntries: entries,
      selectedIds: flybySelectedIds,
    });
  }

  function syncMgaBodyControls() {
    const entries = getMgaBodyEntries();
    const validIds = new Set(entries.map((entry) => entry.id));

    mgaFlybySelectedIds = new Set(
      Array.from(mgaFlybySelectedIds).filter((id) => validIds.has(id)),
    );
    syncMgadsmSelectOptions(els.workflowMgaDepartureBodyEl, "earth");
    syncMgadsmSelectOptions(els.workflowMgaArrivalBodyEl, "mars");
    mgaFlybyBodySelector?.update({
      bodyEntries: entries,
      selectedIds: mgaFlybySelectedIds,
    });
  }

  function setBodyCatalog(nextBodyCatalog) {
    mgadsmBodyCatalog = Array.isArray(nextBodyCatalog) ? [...nextBodyCatalog] : [];
    syncTisserandBodyControls();
    syncMgadsmBodyControls();
    syncMgaBodyControls();
    scheduleMgadsmEnumeration();
    scheduleMgaEnumeration();
  }

  const tisserandBodySelector = els.workflowTisserandBodiesEl
    ? createBodySelector({
        container: els.workflowTisserandBodiesEl,
        bodyEntries: getTisserandBodyEntries(),
        selectedIds: tisserandSelectedIds,
        onSelectionChange: (next) => {
          tisserandSelectedIds = next;
          tisserandBodySelector?.update({ selectedIds: next });
        },
        groupLabel: "Bodies",
      })
    : null;

  const flybyBodySelector = els.workflowMgadsmFlybyCandidatesEl
    ? createBodySelector({
        container: els.workflowMgadsmFlybyCandidatesEl,
        bodyEntries: getMgadsmBodyEntries(),
        selectedIds: flybySelectedIds,
        onSelectionChange: (next) => {
          flybySelectedIds = next;
          flybyBodySelector?.update({ selectedIds: next });
          scheduleMgadsmEnumeration();
        },
        groupLabel: "Flyby candidates",
      })
    : null;

  const mgaFlybyBodySelector = els.workflowMgaFlybyCandidatesEl
    ? createBodySelector({
        container: els.workflowMgaFlybyCandidatesEl,
        bodyEntries: getMgaBodyEntries(),
        selectedIds: mgaFlybySelectedIds,
        onSelectionChange: (next) => {
          mgaFlybySelectedIds = next;
          mgaFlybyBodySelector?.update({ selectedIds: next });
          scheduleMgaEnumeration();
        },
        groupLabel: "Flyby candidates",
      })
    : null;

  syncTisserandBodyControls();
  syncMgadsmBodyControls();
  syncMgaBodyControls();

  const launchRangePicker = els.workflowMgadsmLaunchRangeEl
    ? flatpickr(els.workflowMgadsmLaunchRangeEl, {
        mode: "range",
        dateFormat: "Y-m-d",
        allowInput: false,
        clickOpens: true,
        disableMobile: true,
        defaultDate: (() => {
          const y = new Date().getUTCFullYear();
          return [`${y}-01-01`, `${y}-12-31`];
        })(),
      })
    : null;

  const mgaLaunchRangePicker = els.workflowMgaLaunchRangeEl
    ? flatpickr(els.workflowMgaLaunchRangeEl, {
        mode: "range",
        dateFormat: "Y-m-d",
        allowInput: false,
        clickOpens: true,
        disableMobile: true,
        defaultDate: (() => {
          const y = new Date().getUTCFullYear();
          return [`${y}-01-01`, `${y}-12-31`];
        })(),
      })
    : null;

  function readLaunchRange() {
    const picker = launchRangePicker;
    const selectedDates = Array.isArray(picker?.selectedDates) ? picker.selectedDates : [];
    if (selectedDates.length >= 2 && typeof picker?.formatDate === "function") {
      return {
        start: picker.formatDate(selectedDates[0], "Y-m-d"),
        end: picker.formatDate(selectedDates[1], "Y-m-d"),
      };
    }
    const raw = String(els.workflowMgadsmLaunchRangeEl?.value || "").trim();
    const parts = raw.split(" to ").map((p) => p.trim()).filter(Boolean);
    return { start: parts[0] || "", end: parts[1] || "" };
  }

  function readMgaLaunchRange() {
    const picker = mgaLaunchRangePicker;
    const selectedDates = Array.isArray(picker?.selectedDates) ? picker.selectedDates : [];
    if (selectedDates.length >= 2 && typeof picker?.formatDate === "function") {
      return {
        start: picker.formatDate(selectedDates[0], "Y-m-d"),
        end: picker.formatDate(selectedDates[1], "Y-m-d"),
      };
    }
    const raw = String(els.workflowMgaLaunchRangeEl?.value || "").trim();
    const parts = raw.split(" to ").map((p) => p.trim()).filter(Boolean);
    return { start: parts[0] || "", end: parts[1] || "" };
  }

  function readTisserandParams() {
    const bodies = Array.from(tisserandSelectedIds);
    return {
      bodies: bodies.length > 0 ? bodies : ["venus", "earth", "mars", "jupiter"],
      v_inf_min: parseFloat(els.workflowTisserandVinfMinEl?.value) || 1.0,
      v_inf_max: parseFloat(els.workflowTisserandVinfMaxEl?.value) || 15.0,
      n_contours: parseInt(els.workflowTisserandNContoursEl?.value, 10) || 10,
    };
  }

  function readMgadsmParams() {
    const flybyCandidates = Array.from(flybySelectedIds);

    const maxTotalTofRaw = els.workflowMgadsmMaxTotalTofEl?.value;
    const maxC3Raw = els.workflowMgadsmMaxC3El?.value;
    const maxArrVinfRaw = els.workflowMgadsmMaxArrVinfEl?.value;
    const minLaunchVinfRaw = els.workflowMgadsmLaunchVinfMinEl?.value;
    const maxLaunchVinfRaw = els.workflowMgadsmLaunchVinfMaxEl?.value;
    const missionMode = els.workflowMgadsmMissionModeEl?.value || "total_dv_orbit_insertion";
    const asteroidNumberRaw = String(els.workflowMgadsmArrivalAsteroidNumberEl?.value || "").trim();
    const asteroidNumber = asteroidNumberRaw ? parseInt(asteroidNumberRaw, 10) : null;
    const arrivalBody = missionMode === "asteroid_target" && Number.isFinite(asteroidNumber) && asteroidNumber > 0
      ? `ast_${asteroidNumber}`
      : (els.workflowMgadsmArrivalBodyEl?.value || "mars");

    return {
      departure_body: els.workflowMgadsmDepartureBodyEl?.value || "earth",
      arrival_body: arrivalBody,
      target_asteroid_number: Number.isFinite(asteroidNumber) ? asteroidNumber : null,
      flyby_candidates: flybyCandidates.length > 0 ? flybyCandidates : ["venus", "earth", "mars"],
      max_flybys: parseInt(els.workflowMgadsmMaxFlybysEl?.value, 10) || 2,
      allow_resonant: els.workflowMgadsmAllowResonantEl?.value === "true",
      mission_mode: missionMode,
      ...(function () {
        const r = readLaunchRange();
        return { launch_start: r.start, launch_end: r.end };
      })(),
      launch_vinf_min: minLaunchVinfRaw ? parseFloat(minLaunchVinfRaw) : 0.0,
      launch_vinf_max: maxLaunchVinfRaw ? parseFloat(maxLaunchVinfRaw) : 8.0,
      tof_min: parseFloat(els.workflowMgadsmTofMinEl?.value) || 60,
      tof_max: parseFloat(els.workflowMgadsmTofMaxEl?.value) || 500,
      max_total_tof_days: maxTotalTofRaw ? parseFloat(maxTotalTofRaw) : null,
      max_c3: maxC3Raw ? parseFloat(maxC3Raw) : null,
      max_arrival_vinf: maxArrVinfRaw ? parseFloat(maxArrVinfRaw) : null,
      departure_altitude_km: parseFloat(els.workflowMgadsmDepartureAltitudeEl?.value) || 200,
      arrival_altitude_km: parseFloat(els.workflowMgadsmArrivalAltitudeEl?.value) || 300,
      arrival_eccentricity: parseFloat(els.workflowMgadsmArrivalEccentricityEl?.value) || 0,
      max_revolutions: parseInt(els.workflowMgadsmMaxRevolutionsEl?.value, 10) || 0,
      allow_short_way: els.workflowMgadsmAllowShortWayEl?.value === "true",
      allow_long_way: els.workflowMgadsmAllowLongWayEl?.value === "true",
      allow_right_branch: els.workflowMgadsmAllowRightBranchEl?.value === "true",
      allow_left_branch: els.workflowMgadsmAllowLeftBranchEl?.value === "true",
      population_size: parseInt(els.workflowMgadsmPopSizeEl?.value, 10) || 0,
      generations: parseInt(els.workflowMgadsmGenerationsEl?.value, 10) || 500,
    };
  }

  function readMgaParams() {
    const flybyCandidates = Array.from(mgaFlybySelectedIds);

    const maxTotalTofRaw = els.workflowMgaMaxTotalTofEl?.value;
    const maxC3Raw = els.workflowMgaMaxC3El?.value;
    const maxArrVinfRaw = els.workflowMgaMaxArrVinfEl?.value;
    const minLaunchVinfRaw = els.workflowMgaLaunchVinfMinEl?.value;
    const maxLaunchVinfRaw = els.workflowMgaLaunchVinfMaxEl?.value;
    const missionMode = els.workflowMgaMissionModeEl?.value || "total_dv_orbit_insertion";
    const asteroidNumberRaw = String(els.workflowMgaArrivalAsteroidNumberEl?.value || "").trim();
    const asteroidNumber = asteroidNumberRaw ? parseInt(asteroidNumberRaw, 10) : null;
    const arrivalBody = missionMode === "asteroid_target" && Number.isFinite(asteroidNumber) && asteroidNumber > 0
      ? `ast_${asteroidNumber}`
      : (els.workflowMgaArrivalBodyEl?.value || "mars");

    return {
      trajectory_model: "mga",
      departure_body: els.workflowMgaDepartureBodyEl?.value || "earth",
      arrival_body: arrivalBody,
      target_asteroid_number: Number.isFinite(asteroidNumber) ? asteroidNumber : null,
      flyby_candidates: flybyCandidates.length > 0 ? flybyCandidates : ["venus", "earth", "mars"],
      max_flybys: parseInt(els.workflowMgaMaxFlybysEl?.value, 10) || 2,
      allow_resonant: els.workflowMgaAllowResonantEl?.value === "true",
      mission_mode: missionMode,
      ...(function () {
        const r = readMgaLaunchRange();
        return { launch_start: r.start, launch_end: r.end };
      })(),
      launch_vinf_min: minLaunchVinfRaw ? parseFloat(minLaunchVinfRaw) : 0.0,
      launch_vinf_max: maxLaunchVinfRaw ? parseFloat(maxLaunchVinfRaw) : 8.0,
      tof_min: parseFloat(els.workflowMgaTofMinEl?.value) || 60,
      tof_max: parseFloat(els.workflowMgaTofMaxEl?.value) || 500,
      max_total_tof_days: maxTotalTofRaw ? parseFloat(maxTotalTofRaw) : null,
      max_c3: maxC3Raw ? parseFloat(maxC3Raw) : null,
      max_arrival_vinf: maxArrVinfRaw ? parseFloat(maxArrVinfRaw) : null,
      departure_altitude_km: parseFloat(els.workflowMgaDepartureAltitudeEl?.value) || 200,
      arrival_altitude_km: parseFloat(els.workflowMgaArrivalAltitudeEl?.value) || 300,
      arrival_eccentricity: parseFloat(els.workflowMgaArrivalEccentricityEl?.value) || 0,
      max_revolutions: parseInt(els.workflowMgaMaxRevolutionsEl?.value, 10) || 0,
      allow_short_way: els.workflowMgaAllowShortWayEl?.value === "true",
      allow_long_way: els.workflowMgaAllowLongWayEl?.value === "true",
      allow_right_branch: els.workflowMgaAllowRightBranchEl?.value === "true",
      allow_left_branch: els.workflowMgaAllowLeftBranchEl?.value === "true",
      population_size: parseInt(els.workflowMgaPopSizeEl?.value, 10) || 0,
      generations: parseInt(els.workflowMgaGenerationsEl?.value, 10) || 500,
    };
  }

  function setStatus(el, text, type = "") {
    if (!el) return;
    el.textContent = text;
    el.className = "mini-status" + (type ? ` mini-status--${type}` : "");
  }

  function sameSequence(a, b) {
    if (!Array.isArray(a) || !Array.isArray(b) || a.length !== b.length) return false;
    return a.every((value, index) => value === b[index]);
  }

  function buildInitialSequencePrefix(departureBody, prefix = []) {
    const start = String(departureBody || "").trim().toLowerCase();
    if (!start) return [];

    const normalized = Array.isArray(prefix)
      ? prefix.map((value) => String(value || "").trim().toLowerCase()).filter(Boolean)
      : [];
    if (normalized[0] !== start) return [start];
    return normalized;
  }

  function getMatchingSequences(prefix, sequences = enumeratedSequences) {
    const normalizedPrefix = Array.isArray(prefix) ? prefix : [];
    return (Array.isArray(sequences) ? sequences : []).filter((sequence) =>
      normalizedPrefix.every((bodyId, index) => sequence[index] === bodyId));
  }

  function getNextBodyOptions(prefix, sequences = enumeratedSequences) {
    const counts = new Map();
    for (const sequence of getMatchingSequences(prefix, sequences)) {
      const nextBodyId = sequence[prefix.length];
      if (!nextBodyId) continue;
      counts.set(nextBodyId, (counts.get(nextBodyId) || 0) + 1);
    }

    return Array.from(counts.entries())
      .map(([bodyId, count]) => ({ bodyId, count }))
      .sort((left, right) =>
        getBodyDisplayName(left.bodyId, mgadsmBodyCatalog).localeCompare(
          getBodyDisplayName(right.bodyId, mgadsmBodyCatalog),
        ));
  }

  function resolveCompletedSequence(prefix, sequences = enumeratedSequences) {
    const matching = getMatchingSequences(prefix, sequences);
    if (matching.length !== 1) return null;
    return sameSequence(matching[0], prefix) ? matching[0] : null;
  }

  function normalizeSequencePrefix(prefix, sequences, departureBody) {
    let nextPrefix = buildInitialSequencePrefix(departureBody, prefix);
    while (nextPrefix.length > 1 && getMatchingSequences(nextPrefix, sequences).length === 0) {
      nextPrefix = nextPrefix.slice(0, -1);
    }
    return nextPrefix;
  }

  function syncMgadsmActionState() {
    if (els.workflowMgadsmOptimizeBtnEl) {
      els.workflowMgadsmOptimizeBtnEl.disabled = isMgadsmEnumerating || !selectedSequence;
    }

    const hasSelectedSolution = Boolean(
      !isMgadsmEnumerating && mgadsmResult && Array.isArray(optimizeResult?.sequence),
    );
    if (els.workflowMgadsmSeedBtnEl) {
      els.workflowMgadsmSeedBtnEl.disabled = !hasSelectedSolution;
    }
    if (els.workflowMgadsmRunBtnEl) {
      els.workflowMgadsmRunBtnEl.disabled = !hasSelectedSolution;
    }
  }

  function setSelectedSolutionCard(idx) {
    if (!els.workflowMgadsmResultEl) return;
    els.workflowMgadsmResultEl.querySelectorAll(".workflow-solution-card").forEach((card, cardIdx) => {
      card.classList.toggle("workflow-sequence-card--selected", cardIdx === idx);
    });
  }

  function renderMgadsmTradePlot(result, selectedIdx = 0) {
    if (!plotController) return;

    const solutions = Array.isArray(result?.solutions) ? result.solutions : [];
    const selected = Number.isInteger(selectedIdx) && selectedIdx >= 0 && selectedIdx < solutions.length
      ? solutions[selectedIdx]
      : null;

    if (solutions.length === 0) {
      plotController.renderWorkflowPanel({
        traces: [],
        title: "MGADSM Trade Space",
        xLabel: "Total TOF (days)",
        yLabel: "Objective J (km/s)",
        showLegend: false,
        metaHtml: buildMgadsmResultHtml(selected),
      });
      plotController.activateWorkflowTab();
      return;
    }

    const baseTrace = {
      x: solutions.map((sol) => Number(sol.total_tof_days)),
      y: solutions.map((sol) => Number(sol.total_dv)),
      customdata: solutions.map((sol, idx) => ([
        idx,
        String(sol.launch_epoch_utc || ""),
        Number(sol.c3_departure),
        Number(sol.launch_vinf),
        Number(sol.v_inf_arrival),
        String(formatMissionMode(sol.mission_mode)),
      ])),
      type: "scatter",
      mode: "markers",
      name: "Ranked solutions",
      marker: {
        size: solutions.map((sol) => {
          const dsm = Number(sol.total_dsm_dv);
          return Number.isFinite(dsm) ? Math.max(9, Math.min(18, 9 + dsm * 2.5)) : 10;
        }),
        color: solutions.map((sol) => Number(sol.c3_departure)),
        colorscale: "Viridis",
        opacity: 0.9,
        line: { color: "rgba(12, 16, 24, 0.85)", width: 1 },
        colorbar: {
          title: { text: "C3 (km²/s²)", side: "right" },
          tickfont: { color: "#8b8fa3", size: 10 },
          titlefont: { color: "#8b8fa3", size: 10 },
        },
      },
      hovertemplate: [
        "<b>%{customdata[5]}</b>",
        "TOF: %{x:.1f} d",
        "Objective J: %{y:.3f} km/s",
        "Launch: %{customdata[1]}",
        "C3: %{customdata[2]:.2f} km²/s²",
        "Launch v∞: %{customdata[3]:.3f} km/s",
        "Arrival v∞: %{customdata[4]:.3f} km/s",
        "<extra></extra>",
      ].join("<br>"),
    };

    const traces = [baseTrace];

    if (selected) {
      traces.push({
        x: [Number(selected.total_tof_days)],
        y: [Number(selected.total_dv)],
        customdata: [[
          selectedIdx,
          String(selected.launch_epoch_utc || ""),
          Number(selected.c3_departure),
          Number(selected.launch_vinf),
          Number(selected.v_inf_arrival),
          String(formatMissionMode(selected.mission_mode)),
        ]],
        type: "scatter",
        mode: "markers",
        name: "Selected solution",
        marker: {
          size: 20,
          color: "rgba(0,0,0,0)",
          symbol: "circle-open",
          line: { color: "#ffffff", width: 2.5 },
        },
        hovertemplate: baseTrace.hovertemplate,
        showlegend: false,
      });
    }

    plotController.renderWorkflowPanel({
      traces,
      title: `MGADSM Trade Space — ${solutions.length} solution${solutions.length === 1 ? "" : "s"}`,
      xLabel: "Total TOF (days)",
      yLabel: "Objective J (km/s)",
      showLegend: false,
      metaHtml: buildMgadsmResultHtml(selected),
      layout: {
        hovermode: "closest",
      },
    });
    plotController.activateWorkflowTab();
  }

  function registerSelectedMgadsmSolutionArtifact(solution = mgadsmResult, optimization = optimizeResult) {
    if (!artifactLibraryController || !solution || !Array.isArray(optimization?.sequence)) return null;
    const artifactId = latestMgadsmSolutionArtifactId || buildMgadsmSolutionArtifactId(optimization.sequence, solution);
    const payload = {
      sequence: optimization.sequence,
      optimization_request: optimization.request || null,
      selected_solution_index: selectedSolutionIndex,
      solution,
      optimization,
    };
    latestMgadsmSolutionArtifactId = artifactLibraryController.registerArtifact({
      id: artifactId,
      type: "mgadsm_solution",
      label: formatSequenceLabel(optimization.sequence),
      params: {
        sequence: optimization.sequence,
        selected_solution_index: selectedSolutionIndex,
        optimization_request: optimization.request || null,
      },
      payload,
      summary: summarizeMgadsmSolution(solution),
      visible: false,
    });
    return latestMgadsmSolutionArtifactId;
  }

  function restoreMgadsmSolutionArtifact(payload) {
    const solution = payload?.solution;
    const optimization = payload?.optimization;
    const sequence = Array.isArray(payload?.sequence) ? payload.sequence : optimization?.sequence;
    if (!solution || !Array.isArray(sequence) || sequence.length < 2) return false;
    optimizeResult = optimization && typeof optimization === "object"
      ? optimization
      : { sequence, solutions: [solution] };
    if (!Array.isArray(optimizeResult.solutions) || optimizeResult.solutions.length === 0) {
      optimizeResult.solutions = [solution];
    }
    const matchedIndex = optimizeResult.solutions.findIndex((item) => item === solution
      || (item?.launch_epoch_utc === solution?.launch_epoch_utc && item?.total_dv === solution?.total_dv));
    selectedSolutionIndex = matchedIndex >= 0 ? matchedIndex : 0;
    renderOptimizeResults(optimizeResult);
    if (selectedSolutionIndex >= 0) {
      selectMgadsmSolution(selectedSolutionIndex);
    }
    return true;
  }

  function selectMgadsmSolution(idx) {
    const solutions = Array.isArray(optimizeResult?.solutions) ? optimizeResult.solutions : [];
    if (!Number.isInteger(idx) || idx < 0 || idx >= solutions.length) return false;
    selectedSolutionIndex = idx;
    mgadsmResult = solutions[idx];
    setSelectedSolutionCard(idx);
    renderMgadsmTradePlot(optimizeResult, idx);
    registerSelectedMgadsmSolutionArtifact();
    syncMgadsmActionState();
    return true;
  }

  function renderOptimizeResults(result) {
    if (!els.workflowMgadsmResultEl) return;
    if (!result) {
      mgadsmResult = null;
      selectedSolutionIndex = -1;
      els.workflowMgadsmResultEl.innerHTML =
        '<div class="workflow-meta-empty">Optimize a resolved chain to see ranked solutions.</div>';
      renderMgadsmTradePlot(null, -1);
      syncMgadsmActionState();
      return;
    }

    const solutions = result.solutions || [];
    if (solutions.length === 0) {
      mgadsmResult = null;
      selectedSolutionIndex = -1;
      els.workflowMgadsmResultEl.innerHTML =
        '<div class="workflow-meta-empty">No feasible solutions.</div>';
      renderMgadsmTradePlot(result, -1);
      syncMgadsmActionState();
      return;
    }

    const rows = solutions.slice(0, 15).map((sol, idx) => {
      const launchStr = sol.launch_epoch_utc || sol.launch_epoch_et?.toFixed(0) || "—";
      const tofStr = sol.total_tof_days?.toFixed(0) || "—";
      return `<div class="workflow-sequence-card workflow-solution-card" data-sol-idx="${idx}">
        <strong>#${idx + 1}</strong> J = ${sol.total_dv.toFixed(3)} km/s &middot;
        ${escapeHtml(formatMissionMode(sol.mission_mode))} &middot;
        Launch: ${escapeHtml(launchStr)} &middot; TOF: ${tofStr} d
      </div>`;
    });

    els.workflowMgadsmResultEl.innerHTML =
      `<div class="workflow-meta-title">Ranked Solutions (click to inspect)</div>` +
      `<div class="workflow-sequence-list">${rows.join("")}</div>`;

    els.workflowMgadsmResultEl.querySelectorAll(".workflow-solution-card").forEach((row) => {
      row.addEventListener("click", () => {
        const idx = parseInt(row.dataset.solIdx, 10);
        if (Number.isFinite(idx) && solutions[idx]) selectMgadsmSolution(idx);
      });
    });

    selectMgadsmSolution(0);
  }

  function clearMgadsmOptimizationState() {
    optimizeResult = null;
    mgadsmResult = null;
    selectedSolutionIndex = -1;
    latestMgadsmSolutionArtifactId = null;
    renderOptimizeResults(null);
  }

  function renderSequenceList(sequences = enumeratedSequences) {
    if (!els.workflowMgadsmSequenceListEl) return;

    const params = readMgadsmParams();
    const departureBody = params.departure_body;
    selectedSequencePrefix = buildInitialSequencePrefix(departureBody, selectedSequencePrefix);

    const currentPathLabel = formatSequenceLabel(selectedSequencePrefix);
    const matching = getMatchingSequences(selectedSequencePrefix, sequences);
    const resolvedSequence = resolveCompletedSequence(selectedSequencePrefix, sequences);

    let summaryText = "Adjust MGADSM inputs to build a candidate chain.";
    if (mgadsmEnumerationError) {
      summaryText = mgadsmEnumerationError;
    } else if (isMgadsmEnumerating) {
      summaryText = "Updating candidate chains...";
    } else if (resolvedSequence) {
      summaryText = "Resolved sequence selected. Ready to optimize.";
    } else if (matching.length > 0) {
      summaryText = `${matching.length} valid completion(s) remain for this prefix.`;
    } else if (hasMgadsmEnumerationStarted) {
      summaryText = "No valid sequences match the current settings.";
    }

    const parts = [
      '<div class="workflow-meta-title">Candidate Chain</div>',
      `<div class="workflow-chain-summary">
        <div class="workflow-chain-path">${escapeHtml(currentPathLabel)}</div>
        <div class="workflow-chain-caption">${escapeHtml(summaryText)}</div>
      </div>`,
    ];

    if (mgadsmEnumerationError) {
      parts.push(`<div class="workflow-meta-empty workflow-chain-empty">${escapeHtml(mgadsmEnumerationError)}</div>`);
      els.workflowMgadsmSequenceListEl.innerHTML = parts.join("");
      return;
    }

    if (isMgadsmEnumerating) {
      parts.push('<div class="workflow-meta-empty workflow-chain-empty">Enumerating candidate chains...</div>');
      els.workflowMgadsmSequenceListEl.innerHTML = parts.join("");
      return;
    }

    if (!hasMgadsmEnumerationStarted) {
      parts.push('<div class="workflow-meta-empty workflow-chain-empty">Waiting for MGADSM settings...</div>');
      els.workflowMgadsmSequenceListEl.innerHTML = parts.join("");
      return;
    }

    if (!Array.isArray(sequences) || sequences.length === 0) {
      parts.push('<div class="workflow-meta-empty workflow-chain-empty">No candidate sequences found for the current settings.</div>');
      els.workflowMgadsmSequenceListEl.innerHTML = parts.join("");
      return;
    }

    const stepCards = [
      `<div class="workflow-chain-step workflow-chain-step--fixed">
        <div class="workflow-chain-step-header">
          <span class="workflow-chain-step-title">Start</span>
          <span class="workflow-chain-step-meta">fixed</span>
        </div>
        <div class="workflow-chain-fixed">${escapeHtml(getBodyDisplayName(departureBody, mgadsmBodyCatalog))}</div>
      </div>`,
    ];

    let stepPrefix = [departureBody];
    let stepIndex = 1;
    while (true) {
      const options = getNextBodyOptions(stepPrefix, sequences);
      if (options.length === 0) break;

      const selectedBodyId = options.some((option) => option.bodyId === selectedSequencePrefix[stepIndex])
        ? selectedSequencePrefix[stepIndex]
        : "";
      const selectedDisplay = selectedBodyId
        ? getBodyDisplayName(selectedBodyId, mgadsmBodyCatalog)
        : "Select next body";

      stepCards.push(
        `<div class="workflow-chain-step">
          <div class="workflow-chain-step-header">
            <span class="workflow-chain-step-title">Body ${stepIndex}</span>
            <span class="workflow-chain-step-meta">${escapeHtml(selectedDisplay)}</span>
          </div>
          <div class="workflow-chain-options">
            ${options.map((option) => {
              const isSelected = option.bodyId === selectedBodyId;
              return `<button
                type="button"
                class="workflow-chain-option${isSelected ? " selected" : ""}"
                data-step-idx="${stepIndex}"
                data-body-id="${escapeHtml(option.bodyId)}"
                aria-pressed="${isSelected ? "true" : "false"}"
              >
                <span class="workflow-chain-option-label">${escapeHtml(getBodyDisplayName(option.bodyId, mgadsmBodyCatalog))}</span>
                <span class="workflow-chain-option-count">${option.count}</span>
              </button>`;
            }).join("")}
          </div>
        </div>`,
      );

      if (!selectedBodyId) break;
      stepPrefix = [...stepPrefix, selectedBodyId];
      stepIndex += 1;
    }

    if (resolvedSequence) {
      const flybyCount = Math.max(0, resolvedSequence.length - 2);
      stepCards.push(
        `<div class="workflow-chain-resolution">
          Ready to optimize · ${flybyCount} flyby${flybyCount === 1 ? "" : "s"}
        </div>`,
      );
    }

    parts.push(`<div class="workflow-chain-builder">${stepCards.join("")}</div>`);
    els.workflowMgadsmSequenceListEl.innerHTML = parts.join("");

    els.workflowMgadsmSequenceListEl.querySelectorAll(".workflow-chain-option").forEach((button) => {
      button.addEventListener("click", () => {
        const stepIdx = parseInt(button.dataset.stepIdx, 10);
        const bodyId = String(button.dataset.bodyId || "").trim().toLowerCase();
        if (!Number.isFinite(stepIdx) || !bodyId) return;

        const departure = readMgadsmParams().departure_body;
        const nextPrefix = buildInitialSequencePrefix(departure, selectedSequencePrefix).slice(0, stepIdx);
        nextPrefix.push(bodyId);
        const normalizedPrefix = normalizeSequencePrefix(nextPrefix, enumeratedSequences, departure);
        const prefixChanged = !sameSequence(selectedSequencePrefix, normalizedPrefix);
        const nextSelectedSequence = resolveCompletedSequence(normalizedPrefix, enumeratedSequences);
        const selectionChanged = !sameSequence(selectedSequence, nextSelectedSequence);
        if (!prefixChanged && !selectionChanged) return;

        selectedSequencePrefix = normalizedPrefix;
        selectedSequence = nextSelectedSequence;
        clearMgadsmOptimizationState();
        renderSequenceList(enumeratedSequences);
        syncMgadsmActionState();

        if (nextSelectedSequence) {
          appendWorkflowLog(`Selected sequence: ${formatSequenceLabel(nextSelectedSequence)}`);
        }
      });
    });
  }

  function scheduleMgadsmEnumeration({ immediate = false } = {}) {
    if (mgadsmEnumerateTimer) {
      clearTimeout(mgadsmEnumerateTimer);
      mgadsmEnumerateTimer = null;
    }

    const params = readMgadsmParams();
    selectedSequence = null;
    selectedSequencePrefix = buildInitialSequencePrefix(params.departure_body, selectedSequencePrefix);
    mgadsmEnumerationError = "";
    hasMgadsmEnumerationStarted = true;
    isMgadsmEnumerating = true;
    clearMgadsmOptimizationState();
    renderSequenceList(enumeratedSequences);
    syncMgadsmActionState();

    const runEnumeration = () => {
      mgadsmEnumerateTimer = null;
      enumerateMGADSMSequences().catch(() => {});
    };

    if (immediate) {
      runEnumeration();
    } else {
      mgadsmEnumerateTimer = setTimeout(runEnumeration, 250);
    }
  }

  // ---- Tisserand ----

  async function computeTisserandGraph() {
    const params = readTisserandParams();
    setStatus(els.workflowTisserandStatusEl, "Computing...");
    appendWorkflowLog(`Computing Tisserand graph for ${params.bodies.join(", ")}...`);

    try {
      const data = await fetchTisserandGraph({
        bodies: params.bodies,
        v_inf_min: params.v_inf_min,
        v_inf_max: params.v_inf_max,
        n_contours: params.n_contours,
        n_points: 100,
      });

      tisserandData = data;
      renderTisserandPlot(data);
      const bodyCount = data.grids?.length || 0;
      setStatus(els.workflowTisserandStatusEl, `Done (${bodyCount} bodies)`, "ok");
      appendWorkflowLog(`Tisserand graph ready (${bodyCount} bodies).`);
      return data;
    } catch (error) {
      const msg = error instanceof Error ? error.message : String(error);
      setStatus(els.workflowTisserandStatusEl, `Error: ${msg}`, "error");
      appendWorkflowLog(`Tisserand graph failed: ${msg}`);
      throw error;
    }
  }

  function renderTisserandPlot(data) {
    if (!plotController || !data?.grids?.length) return;

    const traces = [];

    for (const grid of data.grids) {
      const bodyColor = grid.color || TISSERAND_COLORS[grid.body_id] || "#888888";

      for (let i = 0; i < (grid.contours || []).length; i++) {
        const contour = grid.contours[i];
        if (!contour.r_p_au?.length) continue;

        traces.push({
          x: contour.r_p_au,
          y: contour.r_a_au,
          type: "scatter",
          mode: "lines",
          name: `${grid.body_id} v∞=${contour.v_inf.toFixed(1)}`,
          line: {
            color: bodyColor,
            width: i === 0 ? 2 : 1,
            dash: i % 3 === 0 ? "solid" : "dash",
          },
          showlegend: i === 0,
          legendgroup: grid.body_id,
          hovertemplate:
            `${grid.body_id} v∞=${contour.v_inf.toFixed(1)} km/s<br>` +
            `r_p: %{x:.2f} AU<br>r_a: %{y:.2f} AU<extra></extra>`,
        });
      }
    }

    plotController.renderWorkflowPanel({
      traces,
      title: "Tisserand Graph",
      xLabel: "Periapsis Distance (AU)",
      yLabel: "Apoapsis Distance (AU)",
      showLegend: true,
      layout: {
        xaxis: { range: [0, 6] },
        yaxis: { range: [0, 12] },
      },
    });
    plotController.activateWorkflowTab();
  }

  // ---- Enumerate ----

  async function enumerateMGADSMSequences() {
    const params = readMgadsmParams();
    const requestId = ++mgadsmEnumerateRequestId;
    selectedSequence = null;
    selectedSequencePrefix = buildInitialSequencePrefix(params.departure_body, selectedSequencePrefix);
    mgadsmEnumerationError = "";
    hasMgadsmEnumerationStarted = true;
    isMgadsmEnumerating = true;
    clearMgadsmOptimizationState();
    renderSequenceList(enumeratedSequences);
    syncMgadsmActionState();

    if (params.mission_mode === "asteroid_target" && !(params.target_asteroid_number > 0)) {
      isMgadsmEnumerating = false;
      enumeratedSequences = [];
      selectedSequencePrefix = buildInitialSequencePrefix(params.departure_body);
      mgadsmEnumerationError = "Target asteroid number required";
      setStatus(els.workflowMgadsmStatusEl, "Target asteroid number required", "error");
      renderSequenceList(enumeratedSequences);
      syncMgadsmActionState();
      return null;
    }
    setStatus(els.workflowMgadsmStatusEl, "Enumerating...");
    appendWorkflowLog(
      `Enumerating sequences: ${formatSequenceLabel([params.departure_body, params.arrival_body])}, ` +
      `candidates: ${params.flyby_candidates.join(", ")}, max flybys: ${params.max_flybys}...`,
    );

    try {
      const result = await fetchMGAEnumerate({
        departure_body: params.departure_body,
        arrival_body: params.arrival_body,
        flyby_candidates: params.flyby_candidates,
        max_flybys: params.max_flybys,
        allow_resonant: params.allow_resonant,
      });

      if (requestId !== mgadsmEnumerateRequestId) return null;

      enumeratedSequences = result.sequences || [];
      const count = enumeratedSequences.length;
      isMgadsmEnumerating = false;
      selectedSequencePrefix = normalizeSequencePrefix(
        selectedSequencePrefix,
        enumeratedSequences,
        params.departure_body,
      );
      selectedSequence = resolveCompletedSequence(selectedSequencePrefix, enumeratedSequences);

      setStatus(els.workflowMgadsmStatusEl, `Found ${count} sequence(s)`, "ok");
      appendWorkflowLog(`Found ${count} candidate sequence(s).`);
      renderSequenceList(enumeratedSequences);
      syncMgadsmActionState();
      return result;
    } catch (error) {
      if (requestId !== mgadsmEnumerateRequestId) return null;
      const msg = error instanceof Error ? error.message : String(error);
      isMgadsmEnumerating = false;
      enumeratedSequences = [];
      selectedSequence = null;
      selectedSequencePrefix = buildInitialSequencePrefix(params.departure_body);
      mgadsmEnumerationError = msg;
      setStatus(els.workflowMgadsmStatusEl, `Error: ${msg}`, "error");
      appendWorkflowLog(`Sequence enumeration failed: ${msg}`);
      renderSequenceList(enumeratedSequences);
      syncMgadsmActionState();
      throw error;
    }
  }

  // ---- Optimize ----

  async function optimizeMGADSMSequence() {
    const params = readMgadsmParams();

    if (!params.launch_start || !params.launch_end) {
      setStatus(els.workflowMgadsmStatusEl, "Launch window start/end required", "error");
      return;
    }
    if (!selectedSequence) {
      setStatus(els.workflowMgadsmStatusEl, "Resolve a candidate chain first", "error");
      return;
    }
    if (!params.allow_short_way && !params.allow_long_way) {
      setStatus(els.workflowMgadsmStatusEl, "Enable at least one Lambert path", "error");
      return;
    }
    if (params.mission_mode === "asteroid_target" && !(params.target_asteroid_number > 0)) {
      setStatus(els.workflowMgadsmStatusEl, "Target asteroid number required", "error");
      return;
    }
    if (!params.allow_left_branch && !params.allow_right_branch) {
      setStatus(els.workflowMgadsmStatusEl, "Enable at least one multi-rev branch", "error");
      return;
    }
    if (!(params.launch_vinf_max > params.launch_vinf_min)) {
      setStatus(els.workflowMgadsmStatusEl, "Launch v∞ bounds are invalid", "error");
      return;
    }

    const sequence = selectedSequence;

    setStatus(els.workflowMgadsmStatusEl, "Optimizing (this may take a while)...");
    appendWorkflowLog(
      `Optimizing sequence: ${formatSequenceLabel(sequence)} ` +
      `(${formatMissionMode(params.mission_mode)}, ` +
      `launch v∞ ${params.launch_vinf_min}–${params.launch_vinf_max} km/s, ` +
      `TOF ${params.tof_min}–${params.tof_max} d, ` +
      `max rev ${params.max_revolutions})...`,
    );

    try {
      const body = {
        sequence,
        mission_mode: params.mission_mode,
        launch_window: [params.launch_start, params.launch_end],
        launch_vinf_bounds_kms: [params.launch_vinf_min, params.launch_vinf_max],
        tof_bounds_days: [params.tof_min, params.tof_max],
        departure_altitude_km: params.departure_altitude_km,
        arrival_altitude_km: params.arrival_altitude_km,
        arrival_eccentricity: params.arrival_eccentricity,
        max_revolutions: params.max_revolutions,
        allow_short_way: params.allow_short_way,
        allow_long_way: params.allow_long_way,
        allow_right_branch: params.allow_right_branch,
        allow_left_branch: params.allow_left_branch,
        population_size: params.population_size,
        generations: params.generations,
      };
      if (params.max_total_tof_days != null) body.max_total_tof_days = params.max_total_tof_days;
      if (params.max_c3 != null) body.max_c3 = params.max_c3;
      if (params.max_arrival_vinf != null) body.max_arrival_vinf = params.max_arrival_vinf;

      const result = await fetchMGADSMOptimize(body);
      optimizeResult = { ...result, request: body };

      const nSolutions = result.solutions?.length || 0;
      if (nSolutions > 0) {
        setStatus(
          els.workflowMgadsmStatusEl,
          `Best objective = ${result.best_dv.toFixed(3)} km/s (${nSolutions} solutions, ${result.family_assignments_considered} families)`,
          "ok",
        );
        appendWorkflowLog(
          `Optimization complete: best objective = ${result.best_dv.toFixed(3)} km/s, ` +
          `${nSolutions} solution(s), ${result.f_evals} evaluations, ` +
          `${result.family_assignments_considered} family assignments.`,
        );
        renderOptimizeResults(result);
      } else {
        setStatus(els.workflowMgadsmStatusEl, "No feasible solutions found", "error");
        appendWorkflowLog("Optimization found no feasible solutions.");
        renderOptimizeResults(result);
      }

      return result;
    } catch (error) {
      const msg = error instanceof Error ? error.message : String(error);
      setStatus(els.workflowMgadsmStatusEl, `Error: ${msg}`, "error");
      appendWorkflowLog(`MGADSM optimization failed: ${msg}`);
      throw error;
    }
  }

  function renderSolutionDetail(sol) {
    const solutions = Array.isArray(optimizeResult?.solutions) ? optimizeResult.solutions : [];
    const idx = solutions.indexOf(sol);
    if (idx >= 0) {
      selectMgadsmSolution(idx);
      return;
    }
    mgadsmResult = sol;
    renderMgadsmTradePlot({ solutions: [sol] }, 0);
    syncMgadsmActionState();
  }

  // ---- Result rendering ----

  function buildMgadsmResultHtml(result) {
    if (!result) {
      return '<div class="workflow-meta-empty">No result.</div>';
    }

    const launchStr = result.launch_epoch_utc || "—";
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
        <td>${escapeHtml(leg.dsm_epoch_utc || "—")}</td>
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
          <td>${escapeHtml(flyby.epoch_utc || "—")}</td>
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
        <td>${escapeHtml(flyby.epoch_utc || "—")}</td>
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

  async function onWorkflowPointClick(point) {
    const idx = parseInt(point?.customdata?.[0], 10);
    if (!Number.isFinite(idx)) return false;
    return selectMgadsmSolution(idx);
  }

  // ---- Seed simulation ----

  async function seedMgadsmSolutionToSimulation({ runAfterSeed = false, solutionOverride = null, sequenceOverride = null } = {}) {
    const sol = solutionOverride || mgadsmResult;
    const sequence = Array.isArray(sequenceOverride) ? sequenceOverride : optimizeResult?.sequence;
    if (!sol || !Array.isArray(sequence)) {
      throw new Error("Optimize an MGADSM sequence and select a solution first.");
    }
    if (!Array.isArray(sol.departure_state) || sol.departure_state.length < 6) {
      throw new Error("Selected solution has no departure state. Restart the backend and re-run the optimization.");
    }

    const simulationController = getSimulationController();
    if (!simulationController) {
      throw new Error("Simulation controller is unavailable.");
    }

    const uniqueBodies = [...new Set(sequence.map((b) => b.trim().toLowerCase()))];

    const dynTypeEl = document.getElementById("dynType");
    const modelSelectEl = document.getElementById("modelSelect");
    const epochInputEl = getEpochInputElement?.() ?? document.getElementById("epochInput");
    const y0El = document.getElementById("y0Input");
    const t0El = document.getElementById("t0");
    const tfEl = document.getElementById("tf");
    const nptsEl = document.getElementById("npts");
    const stateTypeEl = document.getElementById("stateType");
    const centralBodyEl = document.getElementById("centralBody");

    if (epochInputEl) {
      epochInputEl.value = String(sol.launch_epoch_utc || "");
      epochInputEl.dispatchEvent(new Event("input", { bubbles: true }));
      epochInputEl.dispatchEvent(new Event("change", { bubbles: true }));
    }

    if (dynTypeEl && dynTypeEl.value !== "builtin") {
      dynTypeEl.value = "builtin";
      dynTypeEl.dispatchEvent(new Event("change", { bubbles: true }));
    }
    if (modelSelectEl && modelSelectEl.value !== "nbody") {
      modelSelectEl.value = "nbody";
      modelSelectEl.dispatchEvent(new Event("change", { bubbles: true }));
    }
    if (stateTypeEl && stateTypeEl.value !== "cartesian") {
      stateTypeEl.value = "cartesian";
      stateTypeEl.dispatchEvent(new Event("change", { bubbles: true }));
    }

    if (centralBodyEl && centralBodyEl.value !== "sun") {
      centralBodyEl.value = "sun";
      centralBodyEl.dispatchEvent(new Event("change", { bubbles: true }));
    }

    simulationController.setHasObjectAdded(true);
    simulationController.ensureBodyChipSelected("sun");
    for (const bodyId of uniqueBodies) {
      simulationController.ensureBodyChipSelected(bodyId);
    }

    if (y0El) {
      y0El.value = sol.departure_state
        .map((v) => Number(v).toPrecision(16))
        .join(", ");
    }

    const totalTofSeconds = (sol.total_tof_days || 0) * 86400;
    if (t0El) t0El.value = "0";
    if (tfEl && totalTofSeconds > 0) tfEl.value = String(totalTofSeconds);
    if (nptsEl) nptsEl.value = "2000";

    const seqLabel = formatSequenceLabel(sequence);
    setStatus(els.workflowMgadsmStatusEl, `Seeded heliocentric patch state for ${seqLabel}.`);
    appendWorkflowLog(
      `MGADSM seed: ${seqLabel}, launch ${sol.launch_epoch_utc || ""}, ` +
      `TOF ${sol.total_tof_days?.toFixed(0) || "?"} d, objective ${sol.total_dv?.toFixed(3)} km/s`,
    );
    return sol;
  }

  async function propagateAndRenderMgadsmSolution({
    requestOverride = null,
    artifactId = null,
    solutionOverride = null,
    sequenceOverride = null,
  } = {}) {
    const sol = solutionOverride || mgadsmResult;
    const sequence = Array.isArray(sequenceOverride) ? sequenceOverride : optimizeResult?.sequence;
    if (!sol || !Array.isArray(sequence)) {
      throw new Error("Optimize an MGADSM sequence and select a solution first.");
    }

    const seqLabel = formatSequenceLabel(sequence);
    setStatus(els.workflowMgadsmStatusEl, `Propagating ${seqLabel}...`);
    appendWorkflowLog(`Propagating MGADSM trajectory: ${seqLabel}...`);

    const propagateRequest = requestOverride || {
      sequence,
      launch_epoch_et: sol.launch_epoch_et,
      launch_epoch_utc: sol.launch_epoch_utc,
      total_tof_days: sol.total_tof_days,
      departure_state: sol.departure_state,
      legs: sol.legs,
      samples_per_leg: 300,
    };

    const result = await fetchMGAPropagate(propagateRequest);

    await handleSimulationResult(result, sol.launch_epoch_utc, "sun");

    const mgadsmPayload = { ...result, sequence, launch_epoch_utc: sol.launch_epoch_utc, solution: sol };

    if (result.times && result.times.length > 1) {
      setupPlaybackUI(result.times);
      if (result.states && result.states.length >= 2) {
        addSpacecraftFocusButton();
      }
    }

    setStatus(els.workflowMgadsmStatusEl,
      `Rendered ${seqLabel} — J ${sol.total_dv?.toFixed(3)} km/s, TOF ${sol.total_tof_days?.toFixed(0)} d`,
      "ok",
    );
    appendWorkflowLog(`MGADSM patched-conic trajectory rendered: ${seqLabel}`);
    let overlayKey = "transfer:mgadsm";
    if (artifactLibraryController) {
      const trajectoryArtifactId = artifactId || latestMgadsmTrajectoryArtifactId || buildMgadsmTrajectoryArtifactId(sequence, sol);
      latestMgadsmTrajectoryArtifactId = artifactLibraryController.registerArtifact({
        id: trajectoryArtifactId,
        type: "mgadsm_trajectory",
        label: seqLabel,
        params: propagateRequest,
        payload: mgadsmPayload,
        summary: summarizeMgadsmSolution(sol),
        visible: true,
      });
      overlayKey = `transfer:${latestMgadsmTrajectoryArtifactId}`;
    }
    if (setMgadsmTrajectoryArc && result.states?.length >= 2) {
      setMgadsmTrajectoryArc(mgadsmPayload, overlayKey);
    }
    return result;
  }

  function syncMgaActionState() {
    if (els.workflowMgaOptimizeBtnEl) {
      els.workflowMgaOptimizeBtnEl.disabled = isMgaEnumerating || !mgaSelectedSequence;
    }
    const hasSelectedSolution = Boolean(
      !isMgaEnumerating && mgaResult && Array.isArray(mgaOptimizeResult?.sequence),
    );
    if (els.workflowMgaSeedBtnEl) {
      els.workflowMgaSeedBtnEl.disabled = !hasSelectedSolution;
    }
    if (els.workflowMgaRunBtnEl) {
      els.workflowMgaRunBtnEl.disabled = !hasSelectedSolution;
    }
  }

  function setSelectedMgaSolutionCard(idx) {
    if (!els.workflowMgaResultEl) return;
    els.workflowMgaResultEl.querySelectorAll(".workflow-solution-card").forEach((card, cardIdx) => {
      card.classList.toggle("workflow-sequence-card--selected", cardIdx === idx);
    });
  }

  function renderMgaTradePlot(result, selectedIdx = 0) {
    if (!plotController) return;
    const solutions = Array.isArray(result?.solutions) ? result.solutions : [];
    const selected = Number.isInteger(selectedIdx) && selectedIdx >= 0 && selectedIdx < solutions.length
      ? solutions[selectedIdx]
      : null;
    if (solutions.length === 0) {
      plotController.renderWorkflowPanel({
        traces: [],
        title: "MGA Trade Space",
        xLabel: "Total TOF (days)",
        yLabel: "Objective J (km/s)",
        showLegend: false,
        metaHtml: buildMgadsmResultHtml(selected),
      });
      plotController.activateWorkflowTab();
      return;
    }
    const traces = [{
      x: solutions.map((sol) => Number(sol.total_tof_days)),
      y: solutions.map((sol) => Number(sol.total_dv)),
      customdata: solutions.map((sol, idx) => ([idx, String(sol.launch_epoch_utc || ""), String(formatMissionMode(sol.mission_mode))])),
      type: "scatter",
      mode: "markers",
      name: "Ranked solutions",
      marker: {
        size: 10,
        color: solutions.map((sol) => Number(sol.c3_departure)),
        colorscale: "Viridis",
        opacity: 0.9,
        line: { color: "rgba(12, 16, 24, 0.85)", width: 1 },
      },
      hovertemplate: [
        "<b>%{customdata[2]}</b>",
        "TOF: %{x:.1f} d",
        "Objective J: %{y:.3f} km/s",
        "Launch: %{customdata[1]}",
        "<extra></extra>",
      ].join("<br>"),
    }];
    if (selected) {
      traces.push({
        x: [Number(selected.total_tof_days)],
        y: [Number(selected.total_dv)],
        type: "scatter",
        mode: "markers",
        marker: {
          size: 20,
          color: "rgba(0,0,0,0)",
          symbol: "circle-open",
          line: { color: "#ffffff", width: 2.5 },
        },
        showlegend: false,
        hoverinfo: "skip",
      });
    }
    plotController.renderWorkflowPanel({
      traces,
      title: `MGA Trade Space — ${solutions.length} solution${solutions.length === 1 ? "" : "s"}`,
      xLabel: "Total TOF (days)",
      yLabel: "Objective J (km/s)",
      showLegend: false,
      metaHtml: buildMgadsmResultHtml(selected),
      layout: { hovermode: "closest" },
    });
    plotController.activateWorkflowTab();
  }

  function selectMgaSolution(idx) {
    const solutions = Array.isArray(mgaOptimizeResult?.solutions) ? mgaOptimizeResult.solutions : [];
    if (!Number.isInteger(idx) || idx < 0 || idx >= solutions.length) return false;
    mgaSelectedSolutionIndex = idx;
    mgaResult = solutions[idx];
    setSelectedMgaSolutionCard(idx);
    renderMgaTradePlot(mgaOptimizeResult, idx);
    syncMgaActionState();
    return true;
  }

  function renderMgaOptimizeResults(result) {
    if (!els.workflowMgaResultEl) return;
    if (!result) {
      mgaResult = null;
      mgaSelectedSolutionIndex = -1;
      els.workflowMgaResultEl.innerHTML =
        '<div class="workflow-meta-empty">Optimize a resolved chain to see ranked solutions.</div>';
      renderMgaTradePlot(null, -1);
      syncMgaActionState();
      return;
    }
    const solutions = result.solutions || [];
    if (solutions.length === 0) {
      mgaResult = null;
      mgaSelectedSolutionIndex = -1;
      els.workflowMgaResultEl.innerHTML =
        '<div class="workflow-meta-empty">No feasible solutions.</div>';
      renderMgaTradePlot(result, -1);
      syncMgaActionState();
      return;
    }
    const rows = solutions.slice(0, 15).map((sol, idx) => {
      const launchStr = sol.launch_epoch_utc || sol.launch_epoch_et?.toFixed(0) || "—";
      const tofStr = sol.total_tof_days?.toFixed(0) || "—";
      return `<div class="workflow-sequence-card workflow-solution-card" data-mga-sol-idx="${idx}">
        <strong>#${idx + 1}</strong> J = ${sol.total_dv.toFixed(3)} km/s &middot;
        ${escapeHtml(formatMissionMode(sol.mission_mode))} &middot;
        Launch: ${escapeHtml(launchStr)} &middot; TOF: ${tofStr} d
      </div>`;
    });
    els.workflowMgaResultEl.innerHTML =
      `<div class="workflow-meta-title">Ranked Solutions (click to inspect)</div>` +
      `<div class="workflow-sequence-list">${rows.join("")}</div>`;
    els.workflowMgaResultEl.querySelectorAll(".workflow-solution-card").forEach((row) => {
      row.addEventListener("click", () => {
        const idx = parseInt(row.dataset.mgaSolIdx, 10);
        if (Number.isFinite(idx) && solutions[idx]) selectMgaSolution(idx);
      });
    });
    selectMgaSolution(0);
  }

  function clearMgaOptimizationState() {
    mgaOptimizeResult = null;
    mgaResult = null;
    mgaSelectedSolutionIndex = -1;
    mgaLatestSolutionArtifactId = null;
    mgaLatestTrajectoryArtifactId = null;
    renderMgaOptimizeResults(null);
  }

  function renderMgaSequenceList(sequences = mgaEnumeratedSequences) {
    if (!els.workflowMgaSequenceListEl) return;
    const params = readMgaParams();
    const departureBody = params.departure_body;
    mgaSelectedSequencePrefix = buildInitialSequencePrefix(departureBody, mgaSelectedSequencePrefix);
    const currentPathLabel = formatSequenceLabel(mgaSelectedSequencePrefix);
    const matching = getMatchingSequences(mgaSelectedSequencePrefix, sequences);
    const resolvedSequence = resolveCompletedSequence(mgaSelectedSequencePrefix, sequences);

    let summaryText = "Adjust MGA inputs to build a candidate chain.";
    if (mgaEnumerationError) {
      summaryText = mgaEnumerationError;
    } else if (isMgaEnumerating) {
      summaryText = "Updating candidate chains...";
    } else if (resolvedSequence) {
      summaryText = "Resolved sequence selected. Ready to optimize.";
    } else if (matching.length > 0) {
      summaryText = `${matching.length} valid completion(s) remain for this prefix.`;
    } else if (hasMgaEnumerationStarted) {
      summaryText = "No valid sequences match the current settings.";
    }

    const parts = [
      '<div class="workflow-meta-title">Candidate Chain</div>',
      `<div class="workflow-chain-summary"><div class="workflow-chain-path">${escapeHtml(currentPathLabel)}</div><div class="workflow-chain-caption">${escapeHtml(summaryText)}</div></div>`,
    ];
    if (mgaEnumerationError) {
      parts.push(`<div class="workflow-meta-empty workflow-chain-empty">${escapeHtml(mgaEnumerationError)}</div>`);
      els.workflowMgaSequenceListEl.innerHTML = parts.join("");
      return;
    }
    if (isMgaEnumerating) {
      parts.push('<div class="workflow-meta-empty workflow-chain-empty">Enumerating candidate chains...</div>');
      els.workflowMgaSequenceListEl.innerHTML = parts.join("");
      return;
    }
    if (!hasMgaEnumerationStarted) {
      parts.push('<div class="workflow-meta-empty workflow-chain-empty">Waiting for MGA settings...</div>');
      els.workflowMgaSequenceListEl.innerHTML = parts.join("");
      return;
    }
    if (!Array.isArray(sequences) || sequences.length === 0) {
      parts.push('<div class="workflow-meta-empty workflow-chain-empty">No candidate sequences found for the current settings.</div>');
      els.workflowMgaSequenceListEl.innerHTML = parts.join("");
      return;
    }

    const stepCards = [
      `<div class="workflow-chain-step workflow-chain-step--fixed"><div class="workflow-chain-step-header"><span class="workflow-chain-step-title">Start</span><span class="workflow-chain-step-meta">fixed</span></div><div class="workflow-chain-fixed">${escapeHtml(getBodyDisplayName(departureBody, mgadsmBodyCatalog))}</div></div>`,
    ];
    let stepPrefix = [departureBody];
    let stepIndex = 1;
    while (true) {
      const options = getNextBodyOptions(stepPrefix, sequences);
      if (options.length === 0) break;
      const selectedBodyId = options.some((option) => option.bodyId === mgaSelectedSequencePrefix[stepIndex])
        ? mgaSelectedSequencePrefix[stepIndex]
        : "";
      const selectedDisplay = selectedBodyId
        ? getBodyDisplayName(selectedBodyId, mgadsmBodyCatalog)
        : "Select next body";
      stepCards.push(
        `<div class="workflow-chain-step"><div class="workflow-chain-step-header"><span class="workflow-chain-step-title">Body ${stepIndex}</span><span class="workflow-chain-step-meta">${escapeHtml(selectedDisplay)}</span></div><div class="workflow-chain-options">${options.map((option) => {
          const isSelected = option.bodyId === selectedBodyId;
          return `<button type="button" class="workflow-chain-option${isSelected ? " selected" : ""}" data-mga-step-idx="${stepIndex}" data-body-id="${escapeHtml(option.bodyId)}" aria-pressed="${isSelected ? "true" : "false"}"><span class="workflow-chain-option-label">${escapeHtml(getBodyDisplayName(option.bodyId, mgadsmBodyCatalog))}</span><span class="workflow-chain-option-count">${option.count}</span></button>`;
        }).join("")}</div></div>`,
      );
      if (!selectedBodyId) break;
      stepPrefix = [...stepPrefix, selectedBodyId];
      stepIndex += 1;
    }
    if (resolvedSequence) {
      const flybyCount = Math.max(0, resolvedSequence.length - 2);
      stepCards.push(`<div class="workflow-chain-resolution">Ready to optimize · ${flybyCount} flyby${flybyCount === 1 ? "" : "s"}</div>`);
    }
    parts.push(`<div class="workflow-chain-builder">${stepCards.join("")}</div>`);
    els.workflowMgaSequenceListEl.innerHTML = parts.join("");
    els.workflowMgaSequenceListEl.querySelectorAll(".workflow-chain-option").forEach((button) => {
      button.addEventListener("click", () => {
        const stepIdx = parseInt(button.dataset.mgaStepIdx, 10);
        const bodyId = String(button.dataset.bodyId || "").trim().toLowerCase();
        if (!Number.isFinite(stepIdx) || !bodyId) return;
        const departure = readMgaParams().departure_body;
        const nextPrefix = buildInitialSequencePrefix(departure, mgaSelectedSequencePrefix).slice(0, stepIdx);
        nextPrefix.push(bodyId);
        const normalizedPrefix = normalizeSequencePrefix(nextPrefix, mgaEnumeratedSequences, departure);
        const prefixChanged = !sameSequence(mgaSelectedSequencePrefix, normalizedPrefix);
        const nextSelectedSequence = resolveCompletedSequence(normalizedPrefix, mgaEnumeratedSequences);
        const selectionChanged = !sameSequence(mgaSelectedSequence, nextSelectedSequence);
        if (!prefixChanged && !selectionChanged) return;
        mgaSelectedSequencePrefix = normalizedPrefix;
        mgaSelectedSequence = nextSelectedSequence;
        clearMgaOptimizationState();
        renderMgaSequenceList(mgaEnumeratedSequences);
        syncMgaActionState();
        if (nextSelectedSequence) {
          appendWorkflowLog(`Selected MGA sequence: ${formatSequenceLabel(nextSelectedSequence)}`);
        }
      });
    });
  }

  async function enumerateMGASequences() {
    const params = readMgaParams();
    const requestId = ++mgaEnumerateRequestId;
    mgaSelectedSequence = null;
    mgaSelectedSequencePrefix = buildInitialSequencePrefix(params.departure_body, mgaSelectedSequencePrefix);
    mgaEnumerationError = "";
    hasMgaEnumerationStarted = true;
    isMgaEnumerating = true;
    clearMgaOptimizationState();
    renderMgaSequenceList(mgaEnumeratedSequences);
    syncMgaActionState();
    if (params.mission_mode === "asteroid_target" && !(params.target_asteroid_number > 0)) {
      isMgaEnumerating = false;
      mgaEnumeratedSequences = [];
      mgaSelectedSequencePrefix = buildInitialSequencePrefix(params.departure_body);
      mgaEnumerationError = "Target asteroid number required";
      setStatus(els.workflowMgaStatusEl, "Target asteroid number required", "error");
      renderMgaSequenceList(mgaEnumeratedSequences);
      syncMgaActionState();
      return null;
    }
    setStatus(els.workflowMgaStatusEl, "Enumerating...");
    appendWorkflowLog(
      `Enumerating MGA sequences: ${formatSequenceLabel([params.departure_body, params.arrival_body])}, ` +
      `candidates: ${params.flyby_candidates.join(", ")}, max flybys: ${params.max_flybys}...`,
    );
    try {
      const result = await fetchMGAEnumerate({
        departure_body: params.departure_body,
        arrival_body: params.arrival_body,
        flyby_candidates: params.flyby_candidates,
        max_flybys: params.max_flybys,
        allow_resonant: params.allow_resonant,
      });
      if (requestId !== mgaEnumerateRequestId) return null;
      mgaEnumeratedSequences = result.sequences || [];
      const count = mgaEnumeratedSequences.length;
      isMgaEnumerating = false;
      mgaSelectedSequencePrefix = normalizeSequencePrefix(
        mgaSelectedSequencePrefix,
        mgaEnumeratedSequences,
        params.departure_body,
      );
      mgaSelectedSequence = resolveCompletedSequence(mgaSelectedSequencePrefix, mgaEnumeratedSequences);
      setStatus(els.workflowMgaStatusEl, `Found ${count} sequence(s)`, "ok");
      appendWorkflowLog(`Found ${count} MGA candidate sequence(s).`);
      renderMgaSequenceList(mgaEnumeratedSequences);
      syncMgaActionState();
      return result;
    } catch (error) {
      if (requestId !== mgaEnumerateRequestId) return null;
      const msg = error instanceof Error ? error.message : String(error);
      isMgaEnumerating = false;
      mgaEnumeratedSequences = [];
      mgaSelectedSequence = null;
      mgaSelectedSequencePrefix = buildInitialSequencePrefix(params.departure_body);
      mgaEnumerationError = msg;
      setStatus(els.workflowMgaStatusEl, `Error: ${msg}`, "error");
      appendWorkflowLog(`MGA sequence enumeration failed: ${msg}`);
      renderMgaSequenceList(mgaEnumeratedSequences);
      syncMgaActionState();
      throw error;
    }
  }

  function scheduleMgaEnumeration({ immediate = false } = {}) {
    if (mgaEnumerateTimer) {
      clearTimeout(mgaEnumerateTimer);
      mgaEnumerateTimer = null;
    }
    const params = readMgaParams();
    mgaSelectedSequence = null;
    mgaSelectedSequencePrefix = buildInitialSequencePrefix(params.departure_body, mgaSelectedSequencePrefix);
    mgaEnumerationError = "";
    hasMgaEnumerationStarted = true;
    isMgaEnumerating = true;
    clearMgaOptimizationState();
    renderMgaSequenceList(mgaEnumeratedSequences);
    syncMgaActionState();
    const runEnumeration = () => {
      mgaEnumerateTimer = null;
      enumerateMGASequences().catch(() => {});
    };
    if (immediate) {
      runEnumeration();
    } else {
      mgaEnumerateTimer = setTimeout(runEnumeration, 250);
    }
  }

  async function optimizeMGASequence() {
    const params = readMgaParams();
    if (!params.launch_start || !params.launch_end) {
      setStatus(els.workflowMgaStatusEl, "Launch window start/end required", "error");
      return;
    }
    if (!mgaSelectedSequence) {
      setStatus(els.workflowMgaStatusEl, "Resolve a candidate chain first", "error");
      return;
    }
    if (!params.allow_short_way && !params.allow_long_way) {
      setStatus(els.workflowMgaStatusEl, "Enable at least one Lambert path", "error");
      return;
    }
    if (params.mission_mode === "asteroid_target" && !(params.target_asteroid_number > 0)) {
      setStatus(els.workflowMgaStatusEl, "Target asteroid number required", "error");
      return;
    }
    if (!params.allow_left_branch && !params.allow_right_branch) {
      setStatus(els.workflowMgaStatusEl, "Enable at least one multi-rev branch", "error");
      return;
    }
    if (!(params.launch_vinf_max > params.launch_vinf_min)) {
      setStatus(els.workflowMgaStatusEl, "Launch v∞ bounds are invalid", "error");
      return;
    }
    const sequence = mgaSelectedSequence;
    setStatus(els.workflowMgaStatusEl, "Optimizing (this may take a while)...");
    appendWorkflowLog(
      `Optimizing MGA sequence: ${formatSequenceLabel(sequence)} (${formatMissionMode(params.mission_mode)})...`,
    );
    try {
      const body = {
        trajectory_model: "mga",
        sequence,
        mission_mode: params.mission_mode,
        launch_window: [params.launch_start, params.launch_end],
        launch_vinf_bounds_kms: [params.launch_vinf_min, params.launch_vinf_max],
        tof_bounds_days: [params.tof_min, params.tof_max],
        departure_altitude_km: params.departure_altitude_km,
        arrival_altitude_km: params.arrival_altitude_km,
        arrival_eccentricity: params.arrival_eccentricity,
        max_revolutions: params.max_revolutions,
        allow_short_way: params.allow_short_way,
        allow_long_way: params.allow_long_way,
        allow_right_branch: params.allow_right_branch,
        allow_left_branch: params.allow_left_branch,
        population_size: params.population_size,
        generations: params.generations,
      };
      if (params.max_total_tof_days != null) body.max_total_tof_days = params.max_total_tof_days;
      if (params.max_c3 != null) body.max_c3 = params.max_c3;
      if (params.max_arrival_vinf != null) body.max_arrival_vinf = params.max_arrival_vinf;
      const result = await fetchMGAOptimize(body);
      mgaOptimizeResult = { ...result, request: body };
      const nSolutions = result.solutions?.length || 0;
      if (nSolutions > 0) {
        setStatus(
          els.workflowMgaStatusEl,
          `Best objective = ${result.best_dv.toFixed(3)} km/s (${nSolutions} solutions, ${result.family_assignments_considered} families)`,
          "ok",
        );
        appendWorkflowLog(
          `MGA optimization complete: best objective = ${result.best_dv.toFixed(3)} km/s, ${nSolutions} solution(s).`,
        );
        renderMgaOptimizeResults(result);
      } else {
        setStatus(els.workflowMgaStatusEl, "No feasible solutions found", "error");
        appendWorkflowLog("MGA optimization found no feasible solutions.");
        renderMgaOptimizeResults(result);
      }
      return result;
    } catch (error) {
      const msg = error instanceof Error ? error.message : String(error);
      setStatus(els.workflowMgaStatusEl, `Error: ${msg}`, "error");
      appendWorkflowLog(`MGA optimization failed: ${msg}`);
      throw error;
    }
  }

  async function seedMgaSolutionToSimulation() {
    const sol = mgaResult;
    const sequence = Array.isArray(mgaOptimizeResult?.sequence) ? mgaOptimizeResult.sequence : null;
    if (!sol || !Array.isArray(sequence)) {
      throw new Error("Optimize an MGA sequence and select a solution first.");
    }
    if (!Array.isArray(sol.departure_state) || sol.departure_state.length < 6) {
      throw new Error("Selected MGA solution has no departure state. Restart the backend and re-run the optimization.");
    }
    const simulationController = getSimulationController();
    if (!simulationController) {
      throw new Error("Simulation controller is unavailable.");
    }
    const uniqueBodies = [...new Set(sequence.map((b) => b.trim().toLowerCase()))];
    const dynTypeEl = document.getElementById("dynType");
    const modelSelectEl = document.getElementById("modelSelect");
    const epochInputEl = getEpochInputElement?.() ?? document.getElementById("epochInput");
    const y0El = document.getElementById("y0Input");
    const t0El = document.getElementById("t0");
    const tfEl = document.getElementById("tf");
    const nptsEl = document.getElementById("npts");
    const stateTypeEl = document.getElementById("stateType");
    const centralBodyEl = document.getElementById("centralBody");
    if (epochInputEl) {
      epochInputEl.value = String(sol.launch_epoch_utc || "");
      epochInputEl.dispatchEvent(new Event("input", { bubbles: true }));
      epochInputEl.dispatchEvent(new Event("change", { bubbles: true }));
    }
    if (dynTypeEl && dynTypeEl.value !== "builtin") dynTypeEl.value = "builtin";
    if (modelSelectEl && modelSelectEl.value !== "nbody") modelSelectEl.value = "nbody";
    if (stateTypeEl && stateTypeEl.value !== "cartesian") stateTypeEl.value = "cartesian";
    if (centralBodyEl && centralBodyEl.value !== "sun") centralBodyEl.value = "sun";
    simulationController.setHasObjectAdded(true);
    simulationController.ensureBodyChipSelected("sun");
    for (const bodyId of uniqueBodies) simulationController.ensureBodyChipSelected(bodyId);
    if (y0El) y0El.value = sol.departure_state.map((v) => Number(v).toPrecision(16)).join(", ");
    const totalTofSeconds = (sol.total_tof_days || 0) * 86400;
    if (t0El) t0El.value = "0";
    if (tfEl && totalTofSeconds > 0) tfEl.value = String(totalTofSeconds);
    if (nptsEl) nptsEl.value = "2000";
    setStatus(els.workflowMgaStatusEl, `Seeded heliocentric patch state for ${formatSequenceLabel(sequence)}.`);
    appendWorkflowLog(
      `MGA seed: ${formatSequenceLabel(sequence)}, launch ${sol.launch_epoch_utc || ""}, TOF ${sol.total_tof_days?.toFixed(0) || "?"} d`,
    );
    return sol;
  }

  async function propagateAndRenderMgaSolution() {
    const sol = mgaResult;
    const sequence = Array.isArray(mgaOptimizeResult?.sequence) ? mgaOptimizeResult.sequence : null;
    if (!sol || !Array.isArray(sequence)) {
      throw new Error("Optimize an MGA sequence and select a solution first.");
    }
    const seqLabel = formatSequenceLabel(sequence);
    setStatus(els.workflowMgaStatusEl, `Propagating ${seqLabel}...`);
    appendWorkflowLog(`Propagating MGA trajectory: ${seqLabel}...`);
    const propagateRequest = {
      sequence,
      launch_epoch_et: sol.launch_epoch_et,
      launch_epoch_utc: sol.launch_epoch_utc,
      total_tof_days: sol.total_tof_days,
      departure_state: sol.departure_state,
      legs: sol.legs,
      samples_per_leg: 300,
    };
    const result = await fetchMGAPropagate(propagateRequest);
    await handleSimulationResult(result, sol.launch_epoch_utc, "sun");
    const mgaPayload = { ...result, sequence, launch_epoch_utc: sol.launch_epoch_utc, solution: sol };
    if (result.times && result.times.length > 1) {
      setupPlaybackUI(result.times);
      if (result.states && result.states.length >= 2) addSpacecraftFocusButton();
    }
    setStatus(
      els.workflowMgaStatusEl,
      `Rendered ${seqLabel} — J ${sol.total_dv?.toFixed(3)} km/s, TOF ${sol.total_tof_days?.toFixed(0)} d`,
      "ok",
    );
    appendWorkflowLog(`MGA patched-conic trajectory rendered: ${seqLabel}`);
    let overlayKey = "transfer:mga";
    if (artifactLibraryController) {
      const trajectoryArtifactId = mgaLatestTrajectoryArtifactId || `mga-trajectory:${Date.now()}`;
      mgaLatestTrajectoryArtifactId = artifactLibraryController.registerArtifact({
        id: trajectoryArtifactId,
        type: "mgadsm_trajectory",
        label: seqLabel,
        params: propagateRequest,
        payload: mgaPayload,
        summary: summarizeMgadsmSolution(sol),
        visible: true,
      });
      overlayKey = `transfer:${mgaLatestTrajectoryArtifactId}`;
    }
    if (setMgadsmTrajectoryArc && result.states?.length >= 2) {
      setMgadsmTrajectoryArc(mgaPayload, overlayKey);
    }
    return result;
  }

  // ---- Bind events ----

  function bindEvents() {
    els.workflowTisserandComputeBtnEl?.addEventListener("click", () => {
      computeTisserandGraph().catch(() => {});
    });
    els.workflowMgadsmOptimizeBtnEl?.addEventListener("click", () => {
      optimizeMGADSMSequence().catch(() => {});
    });
    els.workflowMgadsmSeedBtnEl?.addEventListener("click", () => {
      seedMgadsmSolutionToSimulation({ runAfterSeed: false }).catch((error) => {
        const msg = error instanceof Error ? error.message : String(error);
        setStatus(els.workflowMgadsmStatusEl, `Error: ${msg}`, "error");
      });
    });
    els.workflowMgadsmRunBtnEl?.addEventListener("click", () => {
      propagateAndRenderMgadsmSolution().catch((error) => {
        const msg = error instanceof Error ? error.message : String(error);
        setStatus(els.workflowMgadsmStatusEl, `Error: ${msg}`, "error");
      });
    });
    els.workflowMgaOptimizeBtnEl?.addEventListener("click", () => {
      optimizeMGASequence().catch(() => {});
    });
    els.workflowMgaSeedBtnEl?.addEventListener("click", () => {
      seedMgaSolutionToSimulation().catch((error) => {
        const msg = error instanceof Error ? error.message : String(error);
        setStatus(els.workflowMgaStatusEl, `Error: ${msg}`, "error");
      });
    });
    els.workflowMgaRunBtnEl?.addEventListener("click", () => {
      propagateAndRenderMgaSolution().catch((error) => {
        const msg = error instanceof Error ? error.message : String(error);
        setStatus(els.workflowMgaStatusEl, `Error: ${msg}`, "error");
      });
    });

    const autoEnumerateBindings = [
      [els.workflowMgadsmDepartureBodyEl, "change"],
      [els.workflowMgadsmArrivalBodyEl, "change"],
      [els.workflowMgadsmMissionModeEl, "change"],
      [els.workflowMgadsmArrivalAsteroidNumberEl, "input"],
      [els.workflowMgadsmMaxFlybysEl, "input"],
      [els.workflowMgadsmAllowResonantEl, "change"],
    ];

    for (const [element, eventName] of autoEnumerateBindings) {
      element?.addEventListener(eventName, () => {
        scheduleMgadsmEnumeration();
      });
    }

    const mgaAutoEnumerateBindings = [
      [els.workflowMgaDepartureBodyEl, "change"],
      [els.workflowMgaArrivalBodyEl, "change"],
      [els.workflowMgaMissionModeEl, "change"],
      [els.workflowMgaArrivalAsteroidNumberEl, "input"],
      [els.workflowMgaMaxFlybysEl, "input"],
      [els.workflowMgaAllowResonantEl, "change"],
    ];

    for (const [element, eventName] of mgaAutoEnumerateBindings) {
      element?.addEventListener(eventName, () => {
        scheduleMgaEnumeration();
      });
    }
  }

  bindEvents();
  renderSequenceList(enumeratedSequences);
  renderOptimizeResults(null);
  syncMgadsmActionState();
  scheduleMgadsmEnumeration({ immediate: true });
  renderMgaSequenceList(mgaEnumeratedSequences);
  renderMgaOptimizeResults(null);
  syncMgaActionState();
  scheduleMgaEnumeration({ immediate: true });

  return {
    computeTisserandGraph,
    optimizeMGADSMSequence,
    optimizeMGASequence,
    enumerateMGADSMSequences,
    enumerateMGASequences,
    onWorkflowPointClick,
    restoreMgadsmSolutionArtifact,
    seedMgadsmSolutionToSimulation,
    seedMgaSolutionToSimulation,
    propagateAndRenderMgadsmSolution,
    propagateAndRenderMgaSolution,
    setBodyCatalog,
    getTisserandData() { return tisserandData; },
    getMgadsmResult() { return mgadsmResult; },
    getMgaResult() { return mgaResult; },
    getOptimizeResult() { return optimizeResult; },
    getMgaOptimizeResult() { return mgaOptimizeResult; },
  };
}
