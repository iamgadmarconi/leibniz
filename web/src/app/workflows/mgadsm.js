/**
 * MGADSM workflow: thin wrapper over the shared flyby workflow factory,
 * adding DSM-specific trade plot traces, solution artifact registration,
 * and solution restore/point-click actions.
 */

import { formatEpoch } from "../../data/epoch-utils.js";
import {
  formatMissionMode, formatSequenceLabel, summarizeMgadsmSolution,
  buildMgadsmSolutionArtifactId, buildMgadsmTrajectoryArtifactId,
} from "./flyby-shared.js";
import { createFlybyWorkflow } from "./flyby-workflow.js";

// ── MGADSM-specific trade plot traces ────────────────────────────────

function buildMgadsmTradeTraces(solutions, selected, selectedIdx) {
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

  return {
    traces,
    title: `MGADSM Trade Space \u2014 ${solutions.length} solution${solutions.length === 1 ? "" : "s"}`,
  };
}

// ── MGADSM-specific: solution artifact registration ──────────────────

function registerSolutionArtifact(ctx, solution, idx, state) {
  if (!ctx.artifacts || !solution || !Array.isArray(state.optimizeResult?.sequence)) return null;
  const optimization = state.optimizeResult;
  const artifactId = state.latestSolutionArtifactId || buildMgadsmSolutionArtifactId(optimization.sequence, solution);
  const payload = {
    sequence: optimization.sequence,
    optimization_request: optimization.request || null,
    selected_solution_index: idx,
    solution,
    optimization,
  };
  state.latestSolutionArtifactId = ctx.artifacts.registerArtifact({
    id: artifactId,
    type: "mgadsm_solution",
    label: formatSequenceLabel(optimization.sequence),
    params: {
      sequence: optimization.sequence,
      selected_solution_index: idx,
      optimization_request: optimization.request || null,
    },
    payload,
    summary: summarizeMgadsmSolution(solution),
    visible: false,
  });
  return state.latestSolutionArtifactId;
}

// ── MGADSM-specific: restore solution from artifact payload ──────────

function restoreSolutionArtifact(internals, payload) {
  const solution = payload?.solution;
  const optimization = payload?.optimization;
  const sequence = Array.isArray(payload?.sequence) ? payload.sequence : optimization?.sequence;
  if (!solution || !Array.isArray(sequence) || sequence.length < 2) return false;

  const st = internals.state;
  st.optimizeResult = optimization && typeof optimization === "object"
    ? optimization
    : { sequence, solutions: [solution] };
  if (!Array.isArray(st.optimizeResult.solutions) || st.optimizeResult.solutions.length === 0) {
    st.optimizeResult.solutions = [solution];
  }
  const matchedIndex = st.optimizeResult.solutions.findIndex((item) =>
    item === solution
    || (formatEpoch(item?.launch_epoch) === formatEpoch(solution?.launch_epoch)
      && item?.total_dv === solution?.total_dv));
  st.selectedSolutionIndex = matchedIndex >= 0 ? matchedIndex : 0;
  internals.renderOptimizeResults(st.optimizeResult);
  if (st.selectedSolutionIndex >= 0) {
    internals.selectSolution(st.selectedSolutionIndex);
  }
  return true;
}

// ── Factory ──────────────────────────────────────────────────────────

export function createMgadsmWorkflow(ctx) {
  const workflow = createFlybyWorkflow(ctx, {
    label: "MGADSM",
    prefix: "workflowMgadsm",
    trajectoryModel: "mgadsm",
    fetchOptimize: ctx.api.fetchMGADSMOptimize,
    buildTradeTraces: buildMgadsmTradeTraces,
    buildTrajectoryArtifactId: buildMgadsmTrajectoryArtifactId,
    onSolutionSelected: (solution, idx, state) => {
      registerSolutionArtifact(ctx, solution, idx, state);
    },
    buildExtraActions: (internals) => ({
      restoreMgadsmSolutionArtifact: (payload) => restoreSolutionArtifact(internals, payload),
    }),
  });

  return {
    actions: {
      enumerateMGADSMSequences: workflow.actions.enumerateSequences,
      optimizeMGADSMSequence: workflow.actions.optimizeSequence,
      onWorkflowPointClick: workflow.actions.onWorkflowPointClick,
      restoreMgadsmSolutionArtifact: workflow.actions.restoreMgadsmSolutionArtifact,
      seedMgadsmSolutionToSimulation: workflow.actions.seedSolutionToSimulation,
      propagateAndRenderMgadsmSolution: workflow.actions.propagateAndRenderSolution,
    },
    setBodyCatalog: workflow.setBodyCatalog,
  };
}
