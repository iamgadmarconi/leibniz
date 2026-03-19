/**
 * MGA (no DSM) workflow: sequence enumeration, optimization,
 * solution selection, seeding to simulation, and propagation/rendering.
 */

import flatpickr from "flatpickr";
import { createBodySelector } from "../../ui/body-selector.js";
import { getBodyDisplayName } from "../../features/simulation-form/body-systems.js";
import { formatEpoch } from "../../data/epoch-utils.js";
import { escapeHtml } from "../utils.js";
import { swallow } from "../errors.js";
import { setStatus } from "./workflow-ui.js";
import {
  formatMissionMode, formatSequenceLabel, summarizeMgadsmSolution,
  bodyEntriesFromCatalog, sameSequence, buildInitialSequencePrefix,
  getMatchingSequences, getNextBodyOptions, resolveCompletedSequence,
  normalizeSequencePrefix, buildMgadsmResultHtml, syncSelectOptions,
} from "./flyby-shared.js";

export function createMgaWorkflow(ctx) {
  const els = ctx.els;

  let mgaResult = null;
  let mgaOptimizeResult = null;
  let mgaSelectedSolutionIndex = -1;
  let mgaLatestSolutionArtifactId = null;
  let mgaLatestTrajectoryArtifactId = null;
  let mgaEnumeratedSequences = [];
  let mgaSelectedSequence = null;
  let mgaSelectedSequencePrefix = [];
  let mgadsmBodyCatalog = [];
  let isMgaEnumerating = false;
  let hasMgaEnumerationStarted = false;
  let mgaEnumerationError = "";
  let mgaEnumerateTimer = null;
  let mgaEnumerateRequestId = 0;

  let mgaFlybySelectedIds = new Set(["venus", "earth", "mars"]);

  function getMgaBodyEntries() {
    return bodyEntriesFromCatalog(mgadsmBodyCatalog);
  }

  function syncMgaBodyControls() {
    const entries = getMgaBodyEntries();
    const validIds = new Set(entries.map((entry) => entry.id));

    mgaFlybySelectedIds = new Set(
      Array.from(mgaFlybySelectedIds).filter((id) => validIds.has(id)),
    );
    syncSelectOptions(els.workflowMgaDepartureBodyEl, entries, "earth");
    syncSelectOptions(els.workflowMgaArrivalBodyEl, entries, "mars");
    mgaFlybyBodySelector?.update({
      bodyEntries: entries,
      selectedIds: mgaFlybySelectedIds,
    });
  }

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

  function syncMgaActionState() {
    if (els.workflowMgaOptimizeBtnEl) {
      els.workflowMgaOptimizeBtnEl.disabled = isMgaEnumerating || !mgaSelectedSequence;
    }
    const hasSelectedSolution = Boolean(
      !isMgaEnumerating && mgaResult && Array.isArray(mgaOptimizeResult?.request?.sequence),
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
    if (!ctx.plot) return;
    const solutions = Array.isArray(result?.solutions) ? result.solutions : [];
    const selected = Number.isInteger(selectedIdx) && selectedIdx >= 0 && selectedIdx < solutions.length
      ? solutions[selectedIdx]
      : null;
    if (solutions.length === 0) {
      ctx.plot.renderWorkflowPanel({
        traces: [],
        title: "MGA Trade Space",
        xLabel: "Total TOF (days)",
        yLabel: "Objective J (km/s)",
        showLegend: false,
        metaHtml: buildMgadsmResultHtml(selected),
      });
      ctx.plot.activateWorkflowTab();
      return;
    }
    const traces = [{
      x: solutions.map((sol) => Number(sol.total_tof_days)),
      y: solutions.map((sol) => Number(sol.total_dv)),
      customdata: solutions.map((sol, idx) => ([idx, String(formatEpoch(sol.launch_epoch)), String(formatMissionMode(sol.mission_mode))])),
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
    ctx.plot.renderWorkflowPanel({
      traces,
      title: `MGA Trade Space — ${solutions.length} solution${solutions.length === 1 ? "" : "s"}`,
      xLabel: "Total TOF (days)",
      yLabel: "Objective J (km/s)",
      showLegend: false,
      metaHtml: buildMgadsmResultHtml(selected),
      layout: { hovermode: "closest" },
    });
    ctx.plot.activateWorkflowTab();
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
      const launchStr = formatEpoch(sol.launch_epoch) || "—";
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
      const options = getNextBodyOptions(stepPrefix, sequences, mgadsmBodyCatalog);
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
          ctx.logger.append(`Selected MGA sequence: ${formatSequenceLabel(nextSelectedSequence)}`);
        }
      });
    });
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
      enumerateMGASequences().catch(swallow);
    };
    if (immediate) {
      runEnumeration();
    } else {
      mgaEnumerateTimer = setTimeout(runEnumeration, 250);
    }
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
    ctx.logger.append(
      `Enumerating MGA sequences: ${formatSequenceLabel([params.departure_body, params.arrival_body])}, ` +
      `candidates: ${params.flyby_candidates.join(", ")}, max flybys: ${params.max_flybys}...`,
    );
    try {
      const result = await ctx.api.fetchMGAEnumerate({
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
      ctx.logger.append(`Found ${count} MGA candidate sequence(s).`);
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
      ctx.logger.append(`MGA sequence enumeration failed: ${msg}`);
      renderMgaSequenceList(mgaEnumeratedSequences);
      syncMgaActionState();
      throw error;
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
    ctx.logger.append(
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
      const result = await ctx.api.fetchMGAOptimize(body);
      mgaOptimizeResult = { ...result, request: body };
      const nSolutions = result.solutions?.length || 0;
      const bestDv = nSolutions > 0 ? Math.min(...result.solutions.map(s => s.total_dv)) : 0;
      if (nSolutions > 0) {
        setStatus(
          els.workflowMgaStatusEl,
          `Best objective = ${bestDv.toFixed(3)} km/s (${nSolutions} solutions)`,
          "ok",
        );
        ctx.logger.append(
          `MGA optimization complete: best objective = ${bestDv.toFixed(3)} km/s, ${nSolutions} solution(s).`,
        );
        renderMgaOptimizeResults(result);
      } else {
        setStatus(els.workflowMgaStatusEl, "No feasible solutions found", "error");
        ctx.logger.append("MGA optimization found no feasible solutions.");
        renderMgaOptimizeResults(result);
      }
      return result;
    } catch (error) {
      const msg = error instanceof Error ? error.message : String(error);
      setStatus(els.workflowMgaStatusEl, `Error: ${msg}`, "error");
      ctx.logger.append(`MGA optimization failed: ${msg}`);
      throw error;
    }
  }

  async function seedMgaSolutionToSimulation() {
    const sol = mgaResult;
    const sequence = Array.isArray(mgaOptimizeResult?.request?.sequence) ? mgaOptimizeResult.request.sequence : null;
    if (!sol || !Array.isArray(sequence)) {
      throw new Error("Optimize an MGA sequence and select a solution first.");
    }
    if (!Array.isArray(sol.departure_state) || sol.departure_state.length < 6) {
      throw new Error("Selected MGA solution has no departure state. Restart the backend and re-run the optimization.");
    }
    const simulationController = ctx.getSimulationController();
    if (!simulationController) {
      throw new Error("Simulation controller is unavailable.");
    }
    const uniqueBodies = [...new Set(sequence.map((b) => b.trim().toLowerCase()))];

    const epochInputEl = ctx.getSimulationController()?.getEpochInputElement?.() ?? document.getElementById("epochInput");
    if (epochInputEl) {
      epochInputEl.value = String(formatEpoch(sol.launch_epoch));
      epochInputEl.dispatchEvent(new Event("input", { bubbles: true }));
      epochInputEl.dispatchEvent(new Event("change", { bubbles: true }));
    }

    ctx.form.setSimulationFields({
      dynType: "builtin",
      modelSelect: "nbody",
      stateType: "cartesian",
      centralBody: "sun",
    });

    simulationController.setHasObjectAdded(true);
    simulationController.ensureBodyChipSelected("sun");
    for (const bodyId of uniqueBodies) simulationController.ensureBodyChipSelected(bodyId);

    ctx.form.setInitialState(
      sol.departure_state.map((v) => Number(v).toPrecision(16)).join(", "),
    );

    const totalTofSeconds = (sol.total_tof_days || 0) * 86400;
    const t0El = document.getElementById("t0");
    const tfEl = document.getElementById("tf");
    const nptsEl = document.getElementById("npts");
    if (t0El) t0El.value = "0";
    if (tfEl && totalTofSeconds > 0) tfEl.value = String(totalTofSeconds);
    if (nptsEl) nptsEl.value = "2000";

    setStatus(els.workflowMgaStatusEl, `Seeded heliocentric patch state for ${formatSequenceLabel(sequence)}.`);
    ctx.logger.append(
      `MGA seed: ${formatSequenceLabel(sequence)}, launch ${formatEpoch(sol.launch_epoch)}, TOF ${sol.total_tof_days?.toFixed(0) || "?"} d`,
    );
    return sol;
  }

  async function propagateAndRenderMgaSolution() {
    const sol = mgaResult;
    const sequence = Array.isArray(mgaOptimizeResult?.request?.sequence) ? mgaOptimizeResult.request.sequence : null;
    if (!sol || !Array.isArray(sequence)) {
      throw new Error("Optimize an MGA sequence and select a solution first.");
    }
    const seqLabel = formatSequenceLabel(sequence);
    setStatus(els.workflowMgaStatusEl, `Propagating ${seqLabel}...`);
    ctx.logger.append(`Propagating MGA trajectory: ${seqLabel}...`);
    const propagateRequest = {
      sequence,
      solution: sol,
      samples_per_leg: 300,
    };
    const result = await ctx.api.fetchMGAPropagate(propagateRequest);
    // Normalize for handleSimulationResult which expects top-level times/states
    // and body_ephemeris as { name: [[x,y,z], ...] } position arrays
    const bodyEphem = result.body_ephemeris
      ? Object.fromEntries(
          Object.entries(result.body_ephemeris).map(([k, v]) => [k, (v?.states ?? v)?.map?.(s => s.slice(0, 3)) ?? v]),
        )
      : null;
    await ctx.scene.handleSimulationResult(
      { times: result.trajectory?.times, states: result.trajectory?.states, body_ephemeris: bodyEphem },
      formatEpoch(sol.launch_epoch), "sun",
    );
    const mgaPayload = { ...result, sequence, launch_epoch_utc: formatEpoch(sol.launch_epoch), solution: sol };
    if (result.trajectory?.times?.length > 1) {
      ctx.scene.setupPlaybackUI(result.trajectory.times);
      if (result.trajectory?.states?.length >= 2) ctx.scene.addSpacecraftFocusButton();
    }
    setStatus(
      els.workflowMgaStatusEl,
      `Rendered ${seqLabel} — J ${sol.total_dv?.toFixed(3)} km/s, TOF ${sol.total_tof_days?.toFixed(0)} d`,
      "ok",
    );
    ctx.logger.append(`MGA patched-conic trajectory rendered: ${seqLabel}`);
    let overlayKey = "transfer:mga";
    if (ctx.artifacts) {
      const trajectoryArtifactId = mgaLatestTrajectoryArtifactId || `mga-trajectory:${Date.now()}`;
      mgaLatestTrajectoryArtifactId = ctx.artifacts.registerArtifact({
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
    if (ctx.scene.setMgadsmTrajectoryArc && result.trajectory?.states?.length >= 2) {
      ctx.scene.setMgadsmTrajectoryArc(mgaPayload, overlayKey);
    }
    return result;
  }

  function setBodyCatalog(catalog) {
    mgadsmBodyCatalog = Array.isArray(catalog) ? [...catalog] : [];
    syncMgaBodyControls();
    scheduleMgaEnumeration();
  }

  function bindEvents() {
    els.workflowMgaOptimizeBtnEl?.addEventListener("click", () => {
      optimizeMGASequence().catch(swallow);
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

  // Self-initialization
  syncMgaBodyControls();
  bindEvents();
  renderMgaSequenceList(mgaEnumeratedSequences);
  renderMgaOptimizeResults(null);
  syncMgaActionState();
  scheduleMgaEnumeration({ immediate: true });

  return {
    actions: {
      enumerateMGASequences,
      optimizeMGASequence,
      seedMgaSolutionToSimulation,
      propagateAndRenderMgaSolution,
    },
    setBodyCatalog,
  };
}
