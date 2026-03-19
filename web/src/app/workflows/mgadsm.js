import flatpickr from "flatpickr";
import { createBodySelector } from "../../ui/body-selector.js";
import { getBodyDisplayName } from "../../features/simulation-form/body-systems.js";
import { formatEpoch } from "../../data/epoch-utils.js";
import { escapeHtml } from "../utils.js";
import { swallow } from "../errors.js";
import { setStatus } from "./workflow-ui.js";
import {
  formatMissionMode, formatSequenceLabel, summarizeMgadsmSolution,
  buildMgadsmSolutionArtifactId, buildMgadsmTrajectoryArtifactId,
  bodyEntriesFromCatalog, sameSequence, buildInitialSequencePrefix,
  getMatchingSequences, getNextBodyOptions, resolveCompletedSequence,
  normalizeSequencePrefix, buildMgadsmResultHtml, syncSelectOptions,
} from "./flyby-shared.js";

export function createMgadsmWorkflow(ctx) {
  let mgadsmResult = null;
  let optimizeResult = null;
  let selectedSolutionIndex = -1;
  let latestMgadsmSolutionArtifactId = null;
  let latestMgadsmTrajectoryArtifactId = null;
  let enumeratedSequences = [];
  let selectedSequence = null;
  let selectedSequencePrefix = [];
  let mgadsmBodyCatalog = [];
  let isMgadsmEnumerating = false;
  let hasMgadsmEnumerationStarted = false;
  let mgadsmEnumerationError = "";
  let mgadsmEnumerateTimer = null;
  let mgadsmEnumerateRequestId = 0;
  let flybySelectedIds = new Set(["venus", "earth", "mars"]);

  function getMgadsmBodyEntries() {
    return bodyEntriesFromCatalog(mgadsmBodyCatalog);
  }

  function syncMgadsmBodyControls() {
    const entries = getMgadsmBodyEntries();
    const validIds = new Set(entries.map((entry) => entry.id));

    flybySelectedIds = new Set(
      Array.from(flybySelectedIds).filter((id) => validIds.has(id)),
    );
    syncSelectOptions(ctx.els.workflowMgadsmDepartureBodyEl, entries, "earth");
    syncSelectOptions(ctx.els.workflowMgadsmArrivalBodyEl, entries, "mars");
    flybyBodySelector?.update({
      bodyEntries: entries,
      selectedIds: flybySelectedIds,
    });
  }

  function readLaunchRange() {
    const picker = launchRangePicker;
    const selectedDates = Array.isArray(picker?.selectedDates) ? picker.selectedDates : [];
    if (selectedDates.length >= 2 && typeof picker?.formatDate === "function") {
      return {
        start: picker.formatDate(selectedDates[0], "Y-m-d"),
        end: picker.formatDate(selectedDates[1], "Y-m-d"),
      };
    }
    const raw = String(ctx.els.workflowMgadsmLaunchRangeEl?.value || "").trim();
    const parts = raw.split(" to ").map((p) => p.trim()).filter(Boolean);
    return { start: parts[0] || "", end: parts[1] || "" };
  }

  function readMgadsmParams() {
    const flybyCandidates = Array.from(flybySelectedIds);

    const maxTotalTofRaw = ctx.els.workflowMgadsmMaxTotalTofEl?.value;
    const maxC3Raw = ctx.els.workflowMgadsmMaxC3El?.value;
    const maxArrVinfRaw = ctx.els.workflowMgadsmMaxArrVinfEl?.value;
    const minLaunchVinfRaw = ctx.els.workflowMgadsmLaunchVinfMinEl?.value;
    const maxLaunchVinfRaw = ctx.els.workflowMgadsmLaunchVinfMaxEl?.value;
    const missionMode = ctx.els.workflowMgadsmMissionModeEl?.value || "total_dv_orbit_insertion";
    const asteroidNumberRaw = String(ctx.els.workflowMgadsmArrivalAsteroidNumberEl?.value || "").trim();
    const asteroidNumber = asteroidNumberRaw ? parseInt(asteroidNumberRaw, 10) : null;
    const arrivalBody = missionMode === "asteroid_target" && Number.isFinite(asteroidNumber) && asteroidNumber > 0
      ? `ast_${asteroidNumber}`
      : (ctx.els.workflowMgadsmArrivalBodyEl?.value || "mars");

    return {
      departure_body: ctx.els.workflowMgadsmDepartureBodyEl?.value || "earth",
      arrival_body: arrivalBody,
      target_asteroid_number: Number.isFinite(asteroidNumber) ? asteroidNumber : null,
      flyby_candidates: flybyCandidates.length > 0 ? flybyCandidates : ["venus", "earth", "mars"],
      max_flybys: parseInt(ctx.els.workflowMgadsmMaxFlybysEl?.value, 10) || 2,
      allow_resonant: ctx.els.workflowMgadsmAllowResonantEl?.value === "true",
      mission_mode: missionMode,
      ...(function () {
        const r = readLaunchRange();
        return { launch_start: r.start, launch_end: r.end };
      })(),
      launch_vinf_min: minLaunchVinfRaw ? parseFloat(minLaunchVinfRaw) : 0.0,
      launch_vinf_max: maxLaunchVinfRaw ? parseFloat(maxLaunchVinfRaw) : 8.0,
      tof_min: parseFloat(ctx.els.workflowMgadsmTofMinEl?.value) || 60,
      tof_max: parseFloat(ctx.els.workflowMgadsmTofMaxEl?.value) || 500,
      max_total_tof_days: maxTotalTofRaw ? parseFloat(maxTotalTofRaw) : null,
      max_c3: maxC3Raw ? parseFloat(maxC3Raw) : null,
      max_arrival_vinf: maxArrVinfRaw ? parseFloat(maxArrVinfRaw) : null,
      departure_altitude_km: parseFloat(ctx.els.workflowMgadsmDepartureAltitudeEl?.value) || 200,
      arrival_altitude_km: parseFloat(ctx.els.workflowMgadsmArrivalAltitudeEl?.value) || 300,
      arrival_eccentricity: parseFloat(ctx.els.workflowMgadsmArrivalEccentricityEl?.value) || 0,
      max_revolutions: parseInt(ctx.els.workflowMgadsmMaxRevolutionsEl?.value, 10) || 0,
      allow_short_way: ctx.els.workflowMgadsmAllowShortWayEl?.value === "true",
      allow_long_way: ctx.els.workflowMgadsmAllowLongWayEl?.value === "true",
      allow_right_branch: ctx.els.workflowMgadsmAllowRightBranchEl?.value === "true",
      allow_left_branch: ctx.els.workflowMgadsmAllowLeftBranchEl?.value === "true",
      population_size: parseInt(ctx.els.workflowMgadsmPopSizeEl?.value, 10) || 0,
      generations: parseInt(ctx.els.workflowMgadsmGenerationsEl?.value, 10) || 500,
    };
  }

  function syncMgadsmActionState() {
    if (ctx.els.workflowMgadsmOptimizeBtnEl) {
      ctx.els.workflowMgadsmOptimizeBtnEl.disabled = isMgadsmEnumerating || !selectedSequence;
    }

    const hasSelectedSolution = Boolean(
      !isMgadsmEnumerating && mgadsmResult && Array.isArray(optimizeResult?.request?.sequence),
    );
    if (ctx.els.workflowMgadsmSeedBtnEl) {
      ctx.els.workflowMgadsmSeedBtnEl.disabled = !hasSelectedSolution;
    }
    if (ctx.els.workflowMgadsmRunBtnEl) {
      ctx.els.workflowMgadsmRunBtnEl.disabled = !hasSelectedSolution;
    }
  }

  function setSelectedSolutionCard(idx) {
    if (!ctx.els.workflowMgadsmResultEl) return;
    ctx.els.workflowMgadsmResultEl.querySelectorAll(".workflow-solution-card").forEach((card, cardIdx) => {
      card.classList.toggle("workflow-sequence-card--selected", cardIdx === idx);
    });
  }

  function renderMgadsmTradePlot(result, selectedIdx = 0) {
    if (!ctx.plot) return;

    const solutions = Array.isArray(result?.solutions) ? result.solutions : [];
    const selected = Number.isInteger(selectedIdx) && selectedIdx >= 0 && selectedIdx < solutions.length
      ? solutions[selectedIdx]
      : null;

    if (solutions.length === 0) {
      ctx.plot.renderWorkflowPanel({
        traces: [],
        title: "MGADSM Trade Space",
        xLabel: "Total TOF (days)",
        yLabel: "Objective J (km/s)",
        showLegend: false,
        metaHtml: buildMgadsmResultHtml(selected),
      });
      ctx.plot.activateWorkflowTab();
      return;
    }

    const baseTrace = {
      x: solutions.map((sol) => Number(sol.total_tof_days)),
      y: solutions.map((sol) => Number(sol.total_dv)),
      customdata: solutions.map((sol, idx) => ([
        idx,
        String(formatEpoch(sol.launch_epoch)),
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
          title: { text: "C3 (km\u00b2/s\u00b2)", side: "right" },
          tickfont: { color: "#8b8fa3", size: 10 },
          titlefont: { color: "#8b8fa3", size: 10 },
        },
      },
      hovertemplate: [
        "<b>%{customdata[5]}</b>",
        "TOF: %{x:.1f} d",
        "Objective J: %{y:.3f} km/s",
        "Launch: %{customdata[1]}",
        "C3: %{customdata[2]:.2f} km\u00b2/s\u00b2",
        "Launch v\u221e: %{customdata[3]:.3f} km/s",
        "Arrival v\u221e: %{customdata[4]:.3f} km/s",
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
          String(formatEpoch(selected.launch_epoch)),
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

    ctx.plot.renderWorkflowPanel({
      traces,
      title: `MGADSM Trade Space \u2014 ${solutions.length} solution${solutions.length === 1 ? "" : "s"}`,
      xLabel: "Total TOF (days)",
      yLabel: "Objective J (km/s)",
      showLegend: false,
      metaHtml: buildMgadsmResultHtml(selected),
      layout: {
        hovermode: "closest",
      },
    });
    ctx.plot.activateWorkflowTab();
  }

  function registerSelectedMgadsmSolutionArtifact(solution = mgadsmResult, optimization = optimizeResult) {
    if (!ctx.artifacts || !solution || !Array.isArray(optimization?.sequence)) return null;
    const artifactId = latestMgadsmSolutionArtifactId || buildMgadsmSolutionArtifactId(optimization.sequence, solution);
    const payload = {
      sequence: optimization.sequence,
      optimization_request: optimization.request || null,
      selected_solution_index: selectedSolutionIndex,
      solution,
      optimization,
    };
    latestMgadsmSolutionArtifactId = ctx.artifacts.registerArtifact({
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
      || (formatEpoch(item?.launch_epoch) === formatEpoch(solution?.launch_epoch) && item?.total_dv === solution?.total_dv));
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
    if (!ctx.els.workflowMgadsmResultEl) return;
    if (!result) {
      mgadsmResult = null;
      selectedSolutionIndex = -1;
      ctx.els.workflowMgadsmResultEl.innerHTML =
        '<div class="workflow-meta-empty">Optimize a resolved chain to see ranked solutions.</div>';
      renderMgadsmTradePlot(null, -1);
      syncMgadsmActionState();
      return;
    }

    const solutions = result.solutions || [];
    if (solutions.length === 0) {
      mgadsmResult = null;
      selectedSolutionIndex = -1;
      ctx.els.workflowMgadsmResultEl.innerHTML =
        '<div class="workflow-meta-empty">No feasible solutions.</div>';
      renderMgadsmTradePlot(result, -1);
      syncMgadsmActionState();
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

    ctx.els.workflowMgadsmResultEl.innerHTML =
      `<div class="workflow-meta-title">Ranked Solutions (click to inspect)</div>` +
      `<div class="workflow-sequence-list">${rows.join("")}</div>`;

    ctx.els.workflowMgadsmResultEl.querySelectorAll(".workflow-solution-card").forEach((row) => {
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
    if (!ctx.els.workflowMgadsmSequenceListEl) return;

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
      ctx.els.workflowMgadsmSequenceListEl.innerHTML = parts.join("");
      return;
    }

    if (isMgadsmEnumerating) {
      parts.push('<div class="workflow-meta-empty workflow-chain-empty">Enumerating candidate chains...</div>');
      ctx.els.workflowMgadsmSequenceListEl.innerHTML = parts.join("");
      return;
    }

    if (!hasMgadsmEnumerationStarted) {
      parts.push('<div class="workflow-meta-empty workflow-chain-empty">Waiting for MGADSM settings...</div>');
      ctx.els.workflowMgadsmSequenceListEl.innerHTML = parts.join("");
      return;
    }

    if (!Array.isArray(sequences) || sequences.length === 0) {
      parts.push('<div class="workflow-meta-empty workflow-chain-empty">No candidate sequences found for the current settings.</div>');
      ctx.els.workflowMgadsmSequenceListEl.innerHTML = parts.join("");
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
      const options = getNextBodyOptions(stepPrefix, sequences, mgadsmBodyCatalog);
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
          Ready to optimize \u00b7 ${flybyCount} flyby${flybyCount === 1 ? "" : "s"}
        </div>`,
      );
    }

    parts.push(`<div class="workflow-chain-builder">${stepCards.join("")}</div>`);
    ctx.els.workflowMgadsmSequenceListEl.innerHTML = parts.join("");

    ctx.els.workflowMgadsmSequenceListEl.querySelectorAll(".workflow-chain-option").forEach((button) => {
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
          ctx.logger.append(`Selected sequence: ${formatSequenceLabel(nextSelectedSequence)}`);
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
      enumerateMGADSMSequences().catch(swallow);
    };

    if (immediate) {
      runEnumeration();
    } else {
      mgadsmEnumerateTimer = setTimeout(runEnumeration, 250);
    }
  }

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
      setStatus(ctx.els.workflowMgadsmStatusEl, "Target asteroid number required", "error");
      renderSequenceList(enumeratedSequences);
      syncMgadsmActionState();
      return null;
    }
    setStatus(ctx.els.workflowMgadsmStatusEl, "Enumerating...");
    ctx.logger.append(
      `Enumerating sequences: ${formatSequenceLabel([params.departure_body, params.arrival_body])}, ` +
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

      setStatus(ctx.els.workflowMgadsmStatusEl, `Found ${count} sequence(s)`, "ok");
      ctx.logger.append(`Found ${count} candidate sequence(s).`);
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
      setStatus(ctx.els.workflowMgadsmStatusEl, `Error: ${msg}`, "error");
      ctx.logger.append(`Sequence enumeration failed: ${msg}`);
      renderSequenceList(enumeratedSequences);
      syncMgadsmActionState();
      throw error;
    }
  }

  async function optimizeMGADSMSequence() {
    const params = readMgadsmParams();

    if (!params.launch_start || !params.launch_end) {
      setStatus(ctx.els.workflowMgadsmStatusEl, "Launch window start/end required", "error");
      return;
    }
    if (!selectedSequence) {
      setStatus(ctx.els.workflowMgadsmStatusEl, "Resolve a candidate chain first", "error");
      return;
    }
    if (!params.allow_short_way && !params.allow_long_way) {
      setStatus(ctx.els.workflowMgadsmStatusEl, "Enable at least one Lambert path", "error");
      return;
    }
    if (params.mission_mode === "asteroid_target" && !(params.target_asteroid_number > 0)) {
      setStatus(ctx.els.workflowMgadsmStatusEl, "Target asteroid number required", "error");
      return;
    }
    if (!params.allow_left_branch && !params.allow_right_branch) {
      setStatus(ctx.els.workflowMgadsmStatusEl, "Enable at least one multi-rev branch", "error");
      return;
    }
    if (!(params.launch_vinf_max > params.launch_vinf_min)) {
      setStatus(ctx.els.workflowMgadsmStatusEl, "Launch v\u221e bounds are invalid", "error");
      return;
    }

    const sequence = selectedSequence;

    setStatus(ctx.els.workflowMgadsmStatusEl, "Optimizing (this may take a while)...");
    ctx.logger.append(
      `Optimizing sequence: ${formatSequenceLabel(sequence)} ` +
      `(${formatMissionMode(params.mission_mode)}, ` +
      `launch v\u221e ${params.launch_vinf_min}\u2013${params.launch_vinf_max} km/s, ` +
      `TOF ${params.tof_min}\u2013${params.tof_max} d, ` +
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

      const result = await ctx.api.fetchMGADSMOptimize(body);
      optimizeResult = { ...result, request: body };

      const nSolutions = result.solutions?.length || 0;
      const bestDv = nSolutions > 0 ? Math.min(...result.solutions.map(s => s.total_dv)) : 0;
      if (nSolutions > 0) {
        setStatus(
          ctx.els.workflowMgadsmStatusEl,
          `Best objective = ${bestDv.toFixed(3)} km/s (${nSolutions} solutions)`,
          "ok",
        );
        ctx.logger.append(
          `Optimization complete: best objective = ${bestDv.toFixed(3)} km/s, ${nSolutions} solution(s).`,
        );
        renderOptimizeResults(result);
      } else {
        setStatus(ctx.els.workflowMgadsmStatusEl, "No feasible solutions found", "error");
        ctx.logger.append("Optimization found no feasible solutions.");
        renderOptimizeResults(result);
      }

      return result;
    } catch (error) {
      const msg = error instanceof Error ? error.message : String(error);
      setStatus(ctx.els.workflowMgadsmStatusEl, `Error: ${msg}`, "error");
      ctx.logger.append(`MGADSM optimization failed: ${msg}`);
      throw error;
    }
  }

  async function onWorkflowPointClick(point) {
    const idx = parseInt(point?.customdata?.[0], 10);
    if (!Number.isFinite(idx)) return false;
    return selectMgadsmSolution(idx);
  }

  async function seedMgadsmSolutionToSimulation({ runAfterSeed = false, solutionOverride = null, sequenceOverride = null } = {}) {
    const sol = solutionOverride || mgadsmResult;
    const sequence = Array.isArray(sequenceOverride) ? sequenceOverride : optimizeResult?.request?.sequence;
    if (!sol || !Array.isArray(sequence)) {
      throw new Error("Optimize an MGADSM sequence and select a solution first.");
    }
    if (!Array.isArray(sol.departure_state) || sol.departure_state.length < 6) {
      throw new Error("Selected solution has no departure state. Restart the backend and re-run the optimization.");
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
    for (const bodyId of uniqueBodies) {
      simulationController.ensureBodyChipSelected(bodyId);
    }

    const csv = sol.departure_state
      .map((v) => Number(v).toPrecision(16))
      .join(", ");
    ctx.form.setInitialState(csv);

    const totalTofSeconds = (sol.total_tof_days || 0) * 86400;
    const t0El = document.getElementById("t0");
    const tfEl = document.getElementById("tf");
    const nptsEl = document.getElementById("npts");
    if (t0El) t0El.value = "0";
    if (tfEl && totalTofSeconds > 0) tfEl.value = String(totalTofSeconds);
    if (nptsEl) nptsEl.value = "2000";

    const seqLabel = formatSequenceLabel(sequence);
    setStatus(ctx.els.workflowMgadsmStatusEl, `Seeded heliocentric patch state for ${seqLabel}.`);
    ctx.logger.append(
      `MGADSM seed: ${seqLabel}, launch ${formatEpoch(sol.launch_epoch)}, ` +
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
    const sequence = Array.isArray(sequenceOverride) ? sequenceOverride : optimizeResult?.request?.sequence;
    if (!sol || !Array.isArray(sequence)) {
      throw new Error("Optimize an MGADSM sequence and select a solution first.");
    }

    const seqLabel = formatSequenceLabel(sequence);
    setStatus(ctx.els.workflowMgadsmStatusEl, `Propagating ${seqLabel}...`);
    ctx.logger.append(`Propagating MGADSM trajectory: ${seqLabel}...`);

    const propagateRequest = requestOverride || {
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

    const mgadsmPayload = { ...result, sequence, launch_epoch_utc: formatEpoch(sol.launch_epoch), solution: sol };

    if (result.trajectory?.times?.length > 1) {
      ctx.scene.setupPlaybackUI(result.trajectory.times);
      if (result.trajectory?.states?.length >= 2) {
        ctx.scene.addSpacecraftFocusButton();
      }
    }

    setStatus(ctx.els.workflowMgadsmStatusEl,
      `Rendered ${seqLabel} \u2014 J ${sol.total_dv?.toFixed(3)} km/s, TOF ${sol.total_tof_days?.toFixed(0)} d`,
      "ok",
    );
    ctx.logger.append(`MGADSM patched-conic trajectory rendered: ${seqLabel}`);
    let overlayKey = "transfer:mgadsm";
    if (ctx.artifacts) {
      const trajectoryArtifactId = artifactId || latestMgadsmTrajectoryArtifactId || buildMgadsmTrajectoryArtifactId(sequence, sol);
      latestMgadsmTrajectoryArtifactId = ctx.artifacts.registerArtifact({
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
    if (ctx.scene.setMgadsmTrajectoryArc && result.trajectory?.states?.length >= 2) {
      ctx.scene.setMgadsmTrajectoryArc(mgadsmPayload, overlayKey);
    }
    return result;
  }

  function setBodyCatalog(nextBodyCatalog) {
    mgadsmBodyCatalog = Array.isArray(nextBodyCatalog) ? [...nextBodyCatalog] : [];
    syncMgadsmBodyControls();
    scheduleMgadsmEnumeration();
  }

  const flybyBodySelector = ctx.els.workflowMgadsmFlybyCandidatesEl
    ? createBodySelector({
        container: ctx.els.workflowMgadsmFlybyCandidatesEl,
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

  const launchRangePicker = ctx.els.workflowMgadsmLaunchRangeEl
    ? flatpickr(ctx.els.workflowMgadsmLaunchRangeEl, {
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

  function bindEvents() {
    ctx.els.workflowMgadsmOptimizeBtnEl?.addEventListener("click", () => {
      optimizeMGADSMSequence().catch(swallow);
    });
    ctx.els.workflowMgadsmSeedBtnEl?.addEventListener("click", () => {
      seedMgadsmSolutionToSimulation({ runAfterSeed: false }).catch((error) => {
        const msg = error instanceof Error ? error.message : String(error);
        setStatus(ctx.els.workflowMgadsmStatusEl, `Error: ${msg}`, "error");
      });
    });
    ctx.els.workflowMgadsmRunBtnEl?.addEventListener("click", () => {
      propagateAndRenderMgadsmSolution().catch((error) => {
        const msg = error instanceof Error ? error.message : String(error);
        setStatus(ctx.els.workflowMgadsmStatusEl, `Error: ${msg}`, "error");
      });
    });

    const autoEnumerateBindings = [
      [ctx.els.workflowMgadsmDepartureBodyEl, "change"],
      [ctx.els.workflowMgadsmArrivalBodyEl, "change"],
      [ctx.els.workflowMgadsmMissionModeEl, "change"],
      [ctx.els.workflowMgadsmArrivalAsteroidNumberEl, "input"],
      [ctx.els.workflowMgadsmMaxFlybysEl, "input"],
      [ctx.els.workflowMgadsmAllowResonantEl, "change"],
    ];

    for (const [element, eventName] of autoEnumerateBindings) {
      element?.addEventListener(eventName, () => {
        scheduleMgadsmEnumeration();
      });
    }
  }

  syncMgadsmBodyControls();
  bindEvents();
  renderSequenceList(enumeratedSequences);
  renderOptimizeResults(null);
  syncMgadsmActionState();
  scheduleMgadsmEnumeration({ immediate: true });

  return {
    actions: {
      enumerateMGADSMSequences,
      optimizeMGADSMSequence,
      onWorkflowPointClick,
      restoreMgadsmSolutionArtifact,
      seedMgadsmSolutionToSimulation,
      propagateAndRenderMgadsmSolution,
    },
    setBodyCatalog,
  };
}
