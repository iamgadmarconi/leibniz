/**
 * MGA (no DSM) workflow: thin wrapper over the shared flyby workflow factory.
 */

import { formatEpoch } from "../../data/epoch-utils.js";
import { formatMissionMode } from "./flyby-shared.js";
import { createFlybyWorkflow } from "./flyby-workflow.js";

function buildMgaTradeTraces(solutions, selected, _selectedIdx) {
  const traces = [{
    x: solutions.map((sol) => Number(sol.total_tof_days)),
    y: solutions.map((sol) => Number(sol.total_dv)),
    customdata: solutions.map((sol, idx) => ([
      idx,
      String(formatEpoch(sol.launch_epoch)),
      String(formatMissionMode(sol.mission_mode)),
    ])),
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

  return {
    traces,
    title: `MGA Trade Space \u2014 ${solutions.length} solution${solutions.length === 1 ? "" : "s"}`,
  };
}

export function createMgaWorkflow(ctx) {
  const workflow = createFlybyWorkflow(ctx, {
    label: "MGA",
    prefix: "workflowMga",
    trajectoryModel: "mga",
    fetchOptimize: ctx.api.fetchMGAOptimize,
    buildTradeTraces: buildMgaTradeTraces,
    buildTrajectoryArtifactId: () => `mga-trajectory:${Date.now()}`,
  });

  return {
    actions: {
      enumerateMGASequences: workflow.actions.enumerateSequences,
      optimizeMGASequence: workflow.actions.optimizeSequence,
      seedMgaSolutionToSimulation: workflow.actions.seedSolutionToSimulation,
      propagateAndRenderMgaSolution: workflow.actions.propagateAndRenderSolution,
    },
    setBodyCatalog: workflow.setBodyCatalog,
  };
}
