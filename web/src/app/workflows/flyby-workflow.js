/**
 * Shared flyby workflow factory for MGA and MGADSM workflows.
 * Implements: sequence enumeration, chain builder, optimization,
 * solution selection, seeding to simulation, and propagation/rendering.
 *
 * @param {Object} ctx  Workflow context
 * @param {Object} spec Variant-specific configuration
 * @param {string} spec.label              Display label ("MGA" or "MGADSM")
 * @param {string} spec.prefix             Element ID prefix ("workflowMga" or "workflowMgadsm")
 * @param {string} spec.trajectoryModel    "mga" or "mgadsm"
 * @param {Function} spec.fetchOptimize    API function for optimization
 * @param {Function} spec.buildTradeTraces (solutions, selected, selectedIdx) => { traces, title }
 * @param {Function} [spec.onSolutionSelected]       (solution, idx, state) => void
 * @param {Function} [spec.buildTrajectoryArtifactId] (sequence, solution) => string
 * @param {Function} [spec.buildExtraActions]         (internals) => extra action methods
 */

import flatpickr from "flatpickr";
import { createBodySelector } from "../../ui/body-selector.js";
import { getBodyDisplayName } from "../../features/simulation-form/body-systems.js";
import { formatEpoch } from "../../data/epoch-utils.js";
import { normalizeBodyEphemeris } from "../../data/normalize.js";
import { escapeHtml } from "../utils.js";
import { swallow } from "../errors.js";
import { setStatus } from "./workflow-ui.js";
import {
  formatMissionMode, formatSequenceLabel, summarizeMgadsmSolution,
  bodyEntriesFromCatalog, sameSequence, buildInitialSequencePrefix,
  getMatchingSequences, getNextBodyOptions, resolveCompletedSequence,
  normalizeSequencePrefix, buildMgadsmResultHtml, syncSelectOptions,
} from "./flyby-shared.js";

export function createFlybyWorkflow(ctx, spec) {
  /** Resolve a DOM element by suffix relative to the variant prefix. */
  function el(suffix) {
    return ctx.els[spec.prefix + suffix];
  }

  // ── Mutable state ──────────────────────────────────────────────────
  const s = {
    result: null,
    optimizeResult: null,
    selectedSolutionIndex: -1,
    latestSolutionArtifactId: null,
    latestTrajectoryArtifactId: null,
    enumeratedSequences: [],
    selectedSequence: null,
    selectedSequencePrefix: [],
    bodyCatalog: [],
    isEnumerating: false,
    hasEnumerationStarted: false,
    enumerationError: "",
    enumerateTimer: null,
    enumerateRequestId: 0,
    flybySelectedIds: new Set(["venus", "earth", "mars"]),
  };

  // ── Body controls ──────────────────────────────────────────────────

  function getBodyEntries() {
    return bodyEntriesFromCatalog(s.bodyCatalog);
  }

  function syncBodyControls() {
    const entries = getBodyEntries();
    const validIds = new Set(entries.map((e) => e.id));
    s.flybySelectedIds = new Set(
      Array.from(s.flybySelectedIds).filter((id) => validIds.has(id)),
    );
    syncSelectOptions(el("DepartureBodyEl"), entries, "earth");
    syncSelectOptions(el("ArrivalBodyEl"), entries, "mars");
    flybyBodySelector?.update({ bodyEntries: entries, selectedIds: s.flybySelectedIds });
  }

  const flybyBodySelector = el("FlybyCandidatesEl")
    ? createBodySelector({
        container: el("FlybyCandidatesEl"),
        bodyEntries: getBodyEntries(),
        selectedIds: s.flybySelectedIds,
        onSelectionChange: (next) => {
          s.flybySelectedIds = next;
          flybyBodySelector?.update({ selectedIds: next });
          scheduleEnumeration();
        },
        groupLabel: "Flyby candidates",
      })
    : null;

  const launchRangePicker = el("LaunchRangeEl")
    ? flatpickr(el("LaunchRangeEl"), {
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

  // ── Parameter reading ──────────────────────────────────────────────

  function readLaunchRange() {
    const picker = launchRangePicker;
    const dates = Array.isArray(picker?.selectedDates) ? picker.selectedDates : [];
    if (dates.length >= 2 && typeof picker?.formatDate === "function") {
      return { start: picker.formatDate(dates[0], "Y-m-d"), end: picker.formatDate(dates[1], "Y-m-d") };
    }
    const raw = String(el("LaunchRangeEl")?.value || "").trim();
    const parts = raw.split(" to ").map((p) => p.trim()).filter(Boolean);
    return { start: parts[0] || "", end: parts[1] || "" };
  }

  function readParams() {
    const flybyCandidates = Array.from(s.flybySelectedIds);
    const maxTotalTofRaw = el("MaxTotalTofEl")?.value;
    const maxC3Raw = el("MaxC3El")?.value;
    const maxArrVinfRaw = el("MaxArrVinfEl")?.value;
    const minLaunchVinfRaw = el("LaunchVinfMinEl")?.value;
    const maxLaunchVinfRaw = el("LaunchVinfMaxEl")?.value;
    const missionMode = el("MissionModeEl")?.value || "total_dv_orbit_insertion";
    const asteroidNumberRaw = String(el("ArrivalAsteroidNumberEl")?.value || "").trim();
    const asteroidNumber = asteroidNumberRaw ? parseInt(asteroidNumberRaw, 10) : null;
    const arrivalBody = missionMode === "asteroid_target" && Number.isFinite(asteroidNumber) && asteroidNumber > 0
      ? `ast_${asteroidNumber}`
      : (el("ArrivalBodyEl")?.value || "mars");
    const range = readLaunchRange();

    const params = {
      departure_body: el("DepartureBodyEl")?.value || "earth",
      arrival_body: arrivalBody,
      target_asteroid_number: Number.isFinite(asteroidNumber) ? asteroidNumber : null,
      flyby_candidates: flybyCandidates.length > 0 ? flybyCandidates : ["venus", "earth", "mars"],
      max_flybys: parseInt(el("MaxFlybysEl")?.value, 10) || 2,
      allow_resonant: el("AllowResonantEl")?.value === "true",
      mission_mode: missionMode,
      launch_start: range.start,
      launch_end: range.end,
      launch_vinf_min: minLaunchVinfRaw ? parseFloat(minLaunchVinfRaw) : 0.0,
      launch_vinf_max: maxLaunchVinfRaw ? parseFloat(maxLaunchVinfRaw) : 8.0,
      tof_min: parseFloat(el("TofMinEl")?.value) || 60,
      tof_max: parseFloat(el("TofMaxEl")?.value) || 500,
      max_total_tof_days: maxTotalTofRaw ? parseFloat(maxTotalTofRaw) : null,
      max_c3: maxC3Raw ? parseFloat(maxC3Raw) : null,
      max_arrival_vinf: maxArrVinfRaw ? parseFloat(maxArrVinfRaw) : null,
      departure_altitude_km: parseFloat(el("DepartureAltitudeEl")?.value) || 200,
      arrival_altitude_km: parseFloat(el("ArrivalAltitudeEl")?.value) || 300,
      arrival_eccentricity: parseFloat(el("ArrivalEccentricityEl")?.value) || 0,
      max_revolutions: parseInt(el("MaxRevolutionsEl")?.value, 10) || 0,
      allow_short_way: el("AllowShortWayEl")?.value === "true",
      allow_long_way: el("AllowLongWayEl")?.value === "true",
      allow_right_branch: el("AllowRightBranchEl")?.value === "true",
      allow_left_branch: el("AllowLeftBranchEl")?.value === "true",
      population_size: parseInt(el("PopSizeEl")?.value, 10) || 0,
      generations: parseInt(el("GenerationsEl")?.value, 10) || 500,
    };
    if (spec.trajectoryModel === "mga") params.trajectory_model = "mga";
    return params;
  }

  // ── UI state helpers ───────────────────────────────────────────────

  function syncActionState() {
    const optimizeBtn = el("OptimizeBtnEl");
    if (optimizeBtn) optimizeBtn.disabled = s.isEnumerating || !s.selectedSequence;
    const hasSelected = Boolean(
      !s.isEnumerating && s.result && Array.isArray(s.optimizeResult?.request?.sequence),
    );
    if (el("SeedBtnEl")) el("SeedBtnEl").disabled = !hasSelected;
    if (el("RunBtnEl")) el("RunBtnEl").disabled = !hasSelected;
  }

  function setSelectedSolutionCard(idx) {
    const resultEl = el("ResultEl");
    if (!resultEl) return;
    resultEl.querySelectorAll(".workflow-solution-card").forEach((card, i) => {
      card.classList.toggle("workflow-sequence-card--selected", i === idx);
    });
  }

  // ── Trade plot ─────────────────────────────────────────────────────

  async function renderTradePlot(result, selectedIdx = 0) {
    if (!ctx.plot) return;
    const solutions = Array.isArray(result?.solutions) ? result.solutions : [];
    const selected = Number.isInteger(selectedIdx) && selectedIdx >= 0 && selectedIdx < solutions.length
      ? solutions[selectedIdx] : null;

    if (solutions.length === 0) {
      await ctx.plot.renderWorkflowPanel({
        traces: [],
        title: `${spec.label} Trade Space`,
        xLabel: "Total TOF (days)",
        yLabel: "Objective J (km/s)",
        showLegend: false,
        metaHtml: buildMgadsmResultHtml(selected),
      });
      ctx.plot.activateWorkflowTab();
      return;
    }

    const { traces, title } = spec.buildTradeTraces(solutions, selected, selectedIdx);
    await ctx.plot.renderWorkflowPanel({
      traces, title,
      xLabel: "Total TOF (days)",
      yLabel: "Objective J (km/s)",
      showLegend: false,
      metaHtml: buildMgadsmResultHtml(selected),
      layout: { hovermode: "closest" },
    });
    ctx.plot.activateWorkflowTab();
  }

  // ── Solution selection ─────────────────────────────────────────────

  function selectSolution(idx) {
    const solutions = Array.isArray(s.optimizeResult?.solutions) ? s.optimizeResult.solutions : [];
    if (!Number.isInteger(idx) || idx < 0 || idx >= solutions.length) return false;
    s.selectedSolutionIndex = idx;
    s.result = solutions[idx];
    setSelectedSolutionCard(idx);
    void renderTradePlot(s.optimizeResult, idx);
    spec.onSolutionSelected?.(s.result, idx, s);
    syncActionState();
    return true;
  }

  // ── Optimize results rendering ─────────────────────────────────────

  function renderOptimizeResults(result) {
    const resultEl = el("ResultEl");
    if (!resultEl) return;
    if (!result) {
      s.result = null;
      s.selectedSolutionIndex = -1;
      resultEl.innerHTML = '<div class="workflow-meta-empty">Optimize a resolved chain to see ranked solutions.</div>';
      void renderTradePlot(null, -1);
      syncActionState();
      return;
    }
    const solutions = result.solutions || [];
    if (solutions.length === 0) {
      s.result = null;
      s.selectedSolutionIndex = -1;
      resultEl.innerHTML = '<div class="workflow-meta-empty">No feasible solutions.</div>';
      void renderTradePlot(result, -1);
      syncActionState();
      return;
    }
    const rows = solutions.slice(0, 15).map((sol, idx) => {
      const launchStr = formatEpoch(sol.launch_epoch) || "\u2014";
      const tofStr = sol.total_tof_days?.toFixed(0) || "\u2014";
      return `<div class="workflow-sequence-card workflow-solution-card" data-sol-idx="${idx}">
        <strong>#${idx + 1}</strong> J = ${sol.total_dv.toFixed(3)} km/s &middot;
        ${escapeHtml(formatMissionMode(sol.mission_mode))} &middot;
        Launch: ${escapeHtml(launchStr)} &middot; TOF: ${tofStr} d
      </div>`;
    });
    resultEl.innerHTML =
      `<div class="workflow-meta-title">Ranked Solutions (click to inspect)</div>` +
      `<div class="workflow-sequence-list">${rows.join("")}</div>`;
    resultEl.querySelectorAll(".workflow-solution-card").forEach((row) => {
      row.addEventListener("click", () => {
        const idx = parseInt(row.dataset.solIdx, 10);
        if (Number.isFinite(idx) && solutions[idx]) selectSolution(idx);
      });
    });
    selectSolution(0);
  }

  // ── Optimization state ─────────────────────────────────────────────

  function clearOptimizationState() {
    s.optimizeResult = null;
    s.result = null;
    s.selectedSolutionIndex = -1;
    s.latestSolutionArtifactId = null;
    renderOptimizeResults(null);
  }

  // ── Sequence list / chain builder ──────────────────────────────────

  function renderSequenceList(sequences = s.enumeratedSequences) {
    const listEl = el("SequenceListEl");
    if (!listEl) return;
    const params = readParams();
    const departureBody = params.departure_body;
    s.selectedSequencePrefix = buildInitialSequencePrefix(departureBody, s.selectedSequencePrefix);
    const currentPathLabel = formatSequenceLabel(s.selectedSequencePrefix);
    const matching = getMatchingSequences(s.selectedSequencePrefix, sequences);
    const resolvedSequence = resolveCompletedSequence(s.selectedSequencePrefix, sequences);

    let summaryText = `Adjust ${spec.label} inputs to build a candidate chain.`;
    if (s.enumerationError) {
      summaryText = s.enumerationError;
    } else if (s.isEnumerating) {
      summaryText = "Updating candidate chains...";
    } else if (resolvedSequence) {
      summaryText = "Resolved sequence selected. Ready to optimize.";
    } else if (matching.length > 0) {
      summaryText = `${matching.length} valid completion(s) remain for this prefix.`;
    } else if (s.hasEnumerationStarted) {
      summaryText = "No valid sequences match the current settings.";
    }

    const parts = [
      '<div class="workflow-meta-title">Candidate Chain</div>',
      `<div class="workflow-chain-summary"><div class="workflow-chain-path">${escapeHtml(currentPathLabel)}</div><div class="workflow-chain-caption">${escapeHtml(summaryText)}</div></div>`,
    ];

    if (s.enumerationError) {
      parts.push(`<div class="workflow-meta-empty workflow-chain-empty">${escapeHtml(s.enumerationError)}</div>`);
      listEl.innerHTML = parts.join("");
      return;
    }
    if (s.isEnumerating) {
      parts.push('<div class="workflow-meta-empty workflow-chain-empty">Enumerating candidate chains...</div>');
      listEl.innerHTML = parts.join("");
      return;
    }
    if (!s.hasEnumerationStarted) {
      parts.push(`<div class="workflow-meta-empty workflow-chain-empty">Waiting for ${spec.label} settings...</div>`);
      listEl.innerHTML = parts.join("");
      return;
    }
    if (!Array.isArray(sequences) || sequences.length === 0) {
      parts.push('<div class="workflow-meta-empty workflow-chain-empty">No candidate sequences found for the current settings.</div>');
      listEl.innerHTML = parts.join("");
      return;
    }

    const stepCards = [
      `<div class="workflow-chain-step workflow-chain-step--fixed"><div class="workflow-chain-step-header"><span class="workflow-chain-step-title">Start</span><span class="workflow-chain-step-meta">fixed</span></div><div class="workflow-chain-fixed">${escapeHtml(getBodyDisplayName(departureBody, s.bodyCatalog))}</div></div>`,
    ];
    let stepPrefix = [departureBody];
    let stepIndex = 1;
    while (true) {
      const options = getNextBodyOptions(stepPrefix, sequences, s.bodyCatalog);
      if (options.length === 0) break;
      const selectedBodyId = options.some((o) => o.bodyId === s.selectedSequencePrefix[stepIndex])
        ? s.selectedSequencePrefix[stepIndex] : "";
      const selectedDisplay = selectedBodyId
        ? getBodyDisplayName(selectedBodyId, s.bodyCatalog) : "Select next body";
      stepCards.push(
        `<div class="workflow-chain-step"><div class="workflow-chain-step-header"><span class="workflow-chain-step-title">Body ${stepIndex}</span><span class="workflow-chain-step-meta">${escapeHtml(selectedDisplay)}</span></div><div class="workflow-chain-options">${options.map((option) => {
          const isSelected = option.bodyId === selectedBodyId;
          return `<button type="button" class="workflow-chain-option${isSelected ? " selected" : ""}" data-step-idx="${stepIndex}" data-body-id="${escapeHtml(option.bodyId)}" aria-pressed="${isSelected ? "true" : "false"}"><span class="workflow-chain-option-label">${escapeHtml(getBodyDisplayName(option.bodyId, s.bodyCatalog))}</span><span class="workflow-chain-option-count">${option.count}</span></button>`;
        }).join("")}</div></div>`,
      );
      if (!selectedBodyId) break;
      stepPrefix = [...stepPrefix, selectedBodyId];
      stepIndex += 1;
    }
    if (resolvedSequence) {
      const flybyCount = Math.max(0, resolvedSequence.length - 2);
      stepCards.push(`<div class="workflow-chain-resolution">Ready to optimize \u00b7 ${flybyCount} flyby${flybyCount === 1 ? "" : "s"}</div>`);
    }
    parts.push(`<div class="workflow-chain-builder">${stepCards.join("")}</div>`);
    listEl.innerHTML = parts.join("");
    listEl.querySelectorAll(".workflow-chain-option").forEach((button) => {
      button.addEventListener("click", () => {
        const stepIdx = parseInt(button.dataset.stepIdx, 10);
        const bodyId = String(button.dataset.bodyId || "").trim().toLowerCase();
        if (!Number.isFinite(stepIdx) || !bodyId) return;
        const departure = readParams().departure_body;
        const nextPrefix = buildInitialSequencePrefix(departure, s.selectedSequencePrefix).slice(0, stepIdx);
        nextPrefix.push(bodyId);
        const normalized = normalizeSequencePrefix(nextPrefix, s.enumeratedSequences, departure);
        const prefixChanged = !sameSequence(s.selectedSequencePrefix, normalized);
        const nextSelected = resolveCompletedSequence(normalized, s.enumeratedSequences);
        const selectionChanged = !sameSequence(s.selectedSequence, nextSelected);
        if (!prefixChanged && !selectionChanged) return;
        s.selectedSequencePrefix = normalized;
        s.selectedSequence = nextSelected;
        clearOptimizationState();
        renderSequenceList(s.enumeratedSequences);
        syncActionState();
      });
    });
  }

  // ── Enumeration ────────────────────────────────────────────────────

  function scheduleEnumeration({ immediate = false } = {}) {
    if (s.enumerateTimer) { clearTimeout(s.enumerateTimer); s.enumerateTimer = null; }
    const params = readParams();
    s.selectedSequence = null;
    s.selectedSequencePrefix = buildInitialSequencePrefix(params.departure_body, s.selectedSequencePrefix);
    s.enumerationError = "";
    s.hasEnumerationStarted = true;
    s.isEnumerating = true;
    clearOptimizationState();
    renderSequenceList(s.enumeratedSequences);
    syncActionState();
    const run = () => { s.enumerateTimer = null; enumerateSequences().catch(swallow); };
    if (immediate) run(); else s.enumerateTimer = setTimeout(run, 250);
  }

  async function enumerateSequences() {
    const params = readParams();
    const requestId = ++s.enumerateRequestId;
    s.selectedSequence = null;
    s.selectedSequencePrefix = buildInitialSequencePrefix(params.departure_body, s.selectedSequencePrefix);
    s.enumerationError = "";
    s.hasEnumerationStarted = true;
    s.isEnumerating = true;
    clearOptimizationState();
    renderSequenceList(s.enumeratedSequences);
    syncActionState();

    if (params.mission_mode === "asteroid_target" && !(params.target_asteroid_number > 0)) {
      s.isEnumerating = false;
      s.enumeratedSequences = [];
      s.selectedSequencePrefix = buildInitialSequencePrefix(params.departure_body);
      s.enumerationError = "Target asteroid number required";
      setStatus(el("StatusEl"), "Target asteroid number required", "error");
      renderSequenceList(s.enumeratedSequences);
      syncActionState();
      return null;
    }

    setStatus(el("StatusEl"), "Enumerating...");

    try {
      const result = await ctx.api.fetchMGAEnumerate({
        departure_body: params.departure_body,
        arrival_body: params.arrival_body,
        flyby_candidates: params.flyby_candidates,
        max_flybys: params.max_flybys,
        allow_resonant: params.allow_resonant,
      });
      if (requestId !== s.enumerateRequestId) return null;
      s.enumeratedSequences = result.sequences || [];
      const count = s.enumeratedSequences.length;
      s.isEnumerating = false;
      s.selectedSequencePrefix = normalizeSequencePrefix(s.selectedSequencePrefix, s.enumeratedSequences, params.departure_body);
      s.selectedSequence = resolveCompletedSequence(s.selectedSequencePrefix, s.enumeratedSequences);
      setStatus(el("StatusEl"), `Found ${count} sequence(s)`, "ok");
      renderSequenceList(s.enumeratedSequences);
      syncActionState();
      return result;
    } catch (error) {
      if (requestId !== s.enumerateRequestId) return null;
      const msg = error instanceof Error ? error.message : String(error);
      s.isEnumerating = false;
      s.enumeratedSequences = [];
      s.selectedSequence = null;
      s.selectedSequencePrefix = buildInitialSequencePrefix(params.departure_body);
      s.enumerationError = msg;
      setStatus(el("StatusEl"), `Error: ${msg}`, "error");
      renderSequenceList(s.enumeratedSequences);
      syncActionState();
      throw error;
    }
  }

  // ── Optimization ───────────────────────────────────────────────────

  async function optimizeSequence() {
    const params = readParams();
    if (!params.launch_start || !params.launch_end) {
      setStatus(el("StatusEl"), "Launch window start/end required", "error"); return;
    }
    if (!s.selectedSequence) {
      setStatus(el("StatusEl"), "Resolve a candidate chain first", "error"); return;
    }
    if (!params.allow_short_way && !params.allow_long_way) {
      setStatus(el("StatusEl"), "Enable at least one Lambert path", "error"); return;
    }
    if (params.mission_mode === "asteroid_target" && !(params.target_asteroid_number > 0)) {
      setStatus(el("StatusEl"), "Target asteroid number required", "error"); return;
    }
    if (!params.allow_left_branch && !params.allow_right_branch) {
      setStatus(el("StatusEl"), "Enable at least one multi-rev branch", "error"); return;
    }
    if (!(params.launch_vinf_max > params.launch_vinf_min)) {
      setStatus(el("StatusEl"), "Launch v\u221e bounds are invalid", "error"); return;
    }

    const sequence = s.selectedSequence;
    setStatus(el("StatusEl"), "Optimizing (this may take a while)...");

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
      if (spec.trajectoryModel === "mga") body.trajectory_model = "mga";
      if (params.max_total_tof_days != null) body.max_total_tof_days = params.max_total_tof_days;
      if (params.max_c3 != null) body.max_c3 = params.max_c3;
      if (params.max_arrival_vinf != null) body.max_arrival_vinf = params.max_arrival_vinf;

      const result = await spec.fetchOptimize(body);
      s.optimizeResult = { ...result, request: body };
      const nSolutions = result.solutions?.length || 0;
      const bestDv = nSolutions > 0 ? Math.min(...result.solutions.map((sol) => sol.total_dv)) : 0;

      if (nSolutions > 0) {
        setStatus(el("StatusEl"), `Best objective = ${bestDv.toFixed(3)} km/s (${nSolutions} solutions)`, "ok");
      } else {
        setStatus(el("StatusEl"), "No feasible solutions found", "error");
      }
      renderOptimizeResults(result);
      return result;
    } catch (error) {
      const msg = error instanceof Error ? error.message : String(error);
      setStatus(el("StatusEl"), `Error: ${msg}`, "error");
      throw error;
    }
  }

  // ── Seed to simulation ─────────────────────────────────────────────

  async function seedSolutionToSimulation({ solutionOverride = null, sequenceOverride = null } = {}) {
    const sol = solutionOverride || s.result;
    const sequence = Array.isArray(sequenceOverride)
      ? sequenceOverride
      : (Array.isArray(s.optimizeResult?.request?.sequence) ? s.optimizeResult.request.sequence : null);
    if (!sol || !Array.isArray(sequence)) {
      throw new Error(`Optimize an ${spec.label} sequence and select a solution first.`);
    }
    if (!Array.isArray(sol.departure_state) || sol.departure_state.length < 6) {
      throw new Error("Selected solution has no departure state. Restart the backend and re-run the optimization.");
    }
    const simulationController = ctx.getSimulationController();
    if (!simulationController) throw new Error("Simulation controller is unavailable.");

    const uniqueBodies = [...new Set(sequence.map((b) => b.trim().toLowerCase()))];

    ctx.form.setEpoch(formatEpoch(sol.launch_epoch));

    ctx.form.setSimulationFields({ dynType: "builtin", modelSelect: "nbody", stateType: "cartesian", centralBody: "sun" });
    simulationController.setHasObjectAdded(true);
    simulationController.ensureBodyChipSelected("sun");
    for (const bodyId of uniqueBodies) simulationController.ensureBodyChipSelected(bodyId);
    ctx.form.setInitialState(sol.departure_state.map((v) => Number(v).toPrecision(16)).join(", "));

    const totalTofSeconds = (sol.total_tof_days || 0) * 86400;
    const t0El = document.getElementById("t0");
    const tfEl = document.getElementById("tf");
    const nptsEl = document.getElementById("npts");
    if (t0El) t0El.value = "0";
    if (tfEl && totalTofSeconds > 0) tfEl.value = String(totalTofSeconds);
    if (nptsEl) nptsEl.value = "2000";

    const seqLabel = formatSequenceLabel(sequence);
    setStatus(el("StatusEl"), `Seeded heliocentric patch state for ${seqLabel}.`, "ok");
    return sol;
  }

  // ── Propagation and rendering ──────────────────────────────────────

  async function propagateAndRenderSolution({
    requestOverride = null, artifactId = null,
    solutionOverride = null, sequenceOverride = null,
  } = {}) {
    const sol = solutionOverride || s.result;
    const sequence = Array.isArray(sequenceOverride)
      ? sequenceOverride
      : (Array.isArray(s.optimizeResult?.request?.sequence) ? s.optimizeResult.request.sequence : null);
    if (!sol || !Array.isArray(sequence)) {
      throw new Error(`Optimize an ${spec.label} sequence and select a solution first.`);
    }
    const seqLabel = formatSequenceLabel(sequence);
    setStatus(el("StatusEl"), `Propagating ${seqLabel}...`);

    const propagateRequest = requestOverride || { sequence, solution: sol, samples_per_leg: 300 };
    const result = await ctx.api.fetchMGAPropagate(propagateRequest);

    const bodyEphem = normalizeBodyEphemeris(result.body_ephemeris);
    await ctx.scene.handleSimulationResult(
      {
        trajectories: [{ times: result.trajectory?.times, states: result.trajectory?.states, name: "spacecraft" }],
        body_ephemeris: bodyEphem,
      },
      formatEpoch(sol.launch_epoch), "sun",
    );
    const payload = { ...result, sequence, launch_epoch_utc: formatEpoch(sol.launch_epoch), solution: sol };

    if (result.trajectory?.times?.length > 1) {
      ctx.scene.setupPlaybackUI(result.trajectory.times);
      if (result.trajectory?.states?.length >= 2) ctx.scene.addSpacecraftFocusButton();
    }

    setStatus(el("StatusEl"), `Rendered ${seqLabel} \u2014 J ${sol.total_dv?.toFixed(3)} km/s, TOF ${sol.total_tof_days?.toFixed(0)} d`, "ok");

    let overlayKey = `transfer:${spec.trajectoryModel}`;
    if (ctx.artifacts) {
      const trajId = artifactId
        || s.latestTrajectoryArtifactId
        || (spec.buildTrajectoryArtifactId
          ? spec.buildTrajectoryArtifactId(sequence, sol)
          : `${spec.trajectoryModel}-trajectory:${Date.now()}`);
      s.latestTrajectoryArtifactId = ctx.artifacts.registerArtifact({
        id: trajId,
        type: "mgadsm_trajectory",
        label: seqLabel,
        params: propagateRequest,
        payload,
        summary: summarizeMgadsmSolution(sol),
        visible: true,
      });
      overlayKey = `transfer:${s.latestTrajectoryArtifactId}`;
    }
    if (ctx.scene.setMgadsmTrajectoryArc && result.trajectory?.states?.length >= 2) {
      ctx.scene.setMgadsmTrajectoryArc(payload, overlayKey);
    }
    return result;
  }

  // ── Point click handler ────────────────────────────────────────────

  async function onWorkflowPointClick(point) {
    const idx = parseInt(point?.customdata?.[0], 10);
    if (!Number.isFinite(idx)) return false;
    return selectSolution(idx);
  }

  // ── Body catalog ───────────────────────────────────────────────────

  function setBodyCatalog(catalog) {
    s.bodyCatalog = Array.isArray(catalog) ? [...catalog] : [];
    syncBodyControls();
    scheduleEnumeration();
  }

  // ── Event binding ──────────────────────────────────────────────────

  function bindEvents() {
    el("OptimizeBtnEl")?.addEventListener("click", () => { optimizeSequence().catch(swallow); });
    el("SeedBtnEl")?.addEventListener("click", () => {
      seedSolutionToSimulation().catch((error) => {
        setStatus(el("StatusEl"), `Error: ${error instanceof Error ? error.message : String(error)}`, "error");
      });
    });
    el("RunBtnEl")?.addEventListener("click", () => {
      propagateAndRenderSolution().catch((error) => {
        setStatus(el("StatusEl"), `Error: ${error instanceof Error ? error.message : String(error)}`, "error");
      });
    });

    for (const [element, eventName] of [
      [el("DepartureBodyEl"), "change"], [el("ArrivalBodyEl"), "change"],
      [el("MissionModeEl"), "change"], [el("ArrivalAsteroidNumberEl"), "input"],
      [el("MaxFlybysEl"), "input"], [el("AllowResonantEl"), "change"],
    ]) {
      element?.addEventListener(eventName, () => { scheduleEnumeration(); });
    }
  }

  // ── Initialization ─────────────────────────────────────────────────

  syncBodyControls();
  bindEvents();
  renderSequenceList(s.enumeratedSequences);
  renderOptimizeResults(null);
  syncActionState();
  // Enumeration is deferred until setBodyCatalog is called with real data.
  // The previous eager call here was wasteful since the body catalog is empty
  // at construction time and setBodyCatalog triggers enumeration anyway.

  // ── Build return interface ─────────────────────────────────────────

  const internals = { state: s, selectSolution, renderOptimizeResults };
  const extraActions = spec.buildExtraActions ? spec.buildExtraActions(internals) : {};

  return {
    actions: {
      enumerateSequences,
      optimizeSequence,
      onWorkflowPointClick,
      seedSolutionToSimulation,
      propagateAndRenderSolution,
      ...extraActions,
    },
    setBodyCatalog,
  };
}
