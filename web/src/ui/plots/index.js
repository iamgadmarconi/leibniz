import {
  DEFAULT_PLOT_LAYOUT,
  DEFAULT_PLOT_CONFIG,
  DEFAULT_BASE_STATE_NAMES,
} from "./constants.js";
import { getRequiredElement, getOptionalElement, getStateLabels } from "./utils.js";
import { preloadPlotAssets } from "./assets.js";
import { populatePhaseAxisSelectors, renderPhasePlot } from "./phase-plot.js";
import { renderPerturbationPlot } from "./perturbation-plot.js";
import { renderGroundTrack, updateGroundTrackMarker } from "./ground-track.js";
import { renderWorkflowPanel, activateWorkflowTab, bindWorkflowPointClick } from "./workflow-panel.js";
import { attachMiddleMousePan, bindPhaseAxisHandlers } from "./tab-bindings.js";
import { loadPlotly } from "./plotly-loader.js";
import { normalizeDiagnostics } from "../../data/normalize.js";

export { preloadPlotAssets };

export function createPlotController(config) {
  const {
    root = typeof document !== "undefined" ? document : null,
    plotly = typeof globalThis !== "undefined" ? globalThis.Plotly : null,
    plotLayout = DEFAULT_PLOT_LAYOUT,
    plotConfig = DEFAULT_PLOT_CONFIG,
    baseStateNames = DEFAULT_BASE_STATE_NAMES,
  } = config || {};

  if (!root) {
    throw new Error("createPlotController requires a root document");
  }

  const timeseriesEl = getRequiredElement(root, "timeseries");
  const phaseEl = getRequiredElement(root, "phase");
  const groundTrackEl = getRequiredElement(root, "groundtrack");
  const groundTrackPlotEl = getOptionalElement(root, "groundtrackPlot") || groundTrackEl;
  const groundTrackMetaEl = getOptionalElement(root, "groundtrackMeta");
  const workflowPanelEl = getOptionalElement(root, "workflowpanel");
  const workflowPanelPlotEl = getOptionalElement(root, "workflowpanelPlot") || workflowPanelEl;
  const workflowPanelMetaEl = getOptionalElement(root, "workflowpanelMeta");
  const workflowAxisControlsEl = getOptionalElement(root, "workflowAxisControls");
  const workflowTransferPlotViewEl = getOptionalElement(root, "workflowTransferPlotView");
  const perturbationsPlotEl = getOptionalElement(root, "perturbationsPlot");
  const pertTermSelectEl = getOptionalElement(root, "pertTermSelect");
  const pertComponentSelectEl = getOptionalElement(root, "pertComponentSelect");
  const perturbationAxisControlsEl = getOptionalElement(root, "perturbationAxisControls");
  const hasPerturbationsPanel = Boolean(
    perturbationsPlotEl && pertTermSelectEl && pertComponentSelectEl && perturbationAxisControlsEl,
  );
  const diagPanelEl = getRequiredElement(root, "diagPanel");
  const phaseXSelectEl = getRequiredElement(root, "phaseXSelect");
  const phaseYSelectEl = getRequiredElement(root, "phaseYSelect");
  const phaseAxisControlsEl = getRequiredElement(root, "phaseAxisControls");

  /** @type {import("./index.js").PlotContext} */
  const pctx = {
    root,
    plotly,
    plotLayout,
    plotConfig,
    baseStateNames,
    timeseriesEl,
    phaseEl,
    groundTrackPlotEl,
    groundTrackMetaEl,
    workflowPanelPlotEl,
    workflowPanelMetaEl,
    workflowAxisControlsEl,
    workflowTransferPlotViewEl,
    perturbationsPlotEl,
    pertTermSelectEl,
    pertComponentSelectEl,
    perturbationAxisControlsEl,
    hasPerturbationsPanel,
    diagPanelEl,
    phaseXSelectEl,
    phaseYSelectEl,
    phaseAxisControlsEl,
    latestResult: null,
    latestFrameType: "body_inertial",
    latestReferenceBody: "earth",
    latestTrack: {
      times: [],
      markerLon: [],
      markerLat: [],
      markerAlt: [],
      lineLon: [],
      lineLat: [],
      lineIndexMap: [],
      terminatorLon: [],
      terminatorLat: [],
      subsolarLon: [],
      subsolarLat: [],
    },
    latestCurrentTime: null,
    lastBackdropUpdateMs: 0,
    latestWorkflowPlot: null,
    workflowPointClickHandler: null,
    workflowPointClickListener: null,
    activeSecondaryTab: "timeseries",
  };

  if (!hasPerturbationsPanel) {
    root.querySelectorAll('.secondary-panel .tabs button[data-tab="perturbations"]').forEach((btn) => {
      btn.style.display = "none";
    });
  }

  async function ensurePlotly() {
    if (pctx.plotly) return pctx.plotly;
    pctx.plotly = await loadPlotly();
    return pctx.plotly;
  }

  // Attach middle-mouse pan — needs plotly, so we lazily resolve it.
  ensurePlotly().then((pl) => attachMiddleMousePan(root, pl));

  async function renderResults(result, context = {}) {
    const plotly = await ensurePlotly();

    pctx.latestResult = result;
    pctx.latestFrameType = context.frameType || pctx.latestFrameType;
    pctx.latestReferenceBody = context.referenceBody || pctx.latestReferenceBody;

    const diag = normalizeDiagnostics(result);
    diagPanelEl.innerHTML = `
    <span>Accepted: <b>${diag.accepted_steps}</b></span>
    <span>Rejected: <b>${diag.rejected_steps}</b></span>
    <span>Wall time: <b>${diag.wall_time_ms.toFixed(2)} ms</b></span>
    <span>Points: <b>${result.times?.length ?? 0}</b></span>
  `;

    const states = result.states;
    const hasStateRows = Array.isArray(states) && states.length > 0 && Array.isArray(states[0]);
    const dim = hasStateRows ? states[0].length : 0;
    const cols = (idx) => states.map((row) => row[idx]);
    const stateLabels = getStateLabels(dim, baseStateNames);
    const traces = [];
    if (hasStateRows) {
      for (let idx = 0; idx < Math.min(dim, 6); idx += 1) {
        traces.push({
          x: result.times,
          y: cols(idx),
          name: stateLabels[idx],
          mode: "lines",
        });
      }
    }

    plotly.react(
      timeseriesEl.id,
      traces,
      {
        ...plotLayout,
        xaxis: { ...plotLayout.xaxis, title: "Time (s)" },
        yaxis: { ...plotLayout.yaxis, title: "State" },
        legend: { font: { color: "#8b8fa3" } },
        showlegend: true,
      },
      plotConfig,
    );

    populatePhaseAxisSelectors(pctx, dim);
    renderPhasePlot(pctx, result);
    if (hasPerturbationsPanel) {
      renderPerturbationPlot(pctx, result);
    }
    renderGroundTrack(pctx, result, {
      frameType: pctx.latestFrameType,
      referenceBody: pctx.latestReferenceBody,
      currentTime: result.times && result.times.length > 0 ? result.times[0] : null,
    });
  }

  return {
    renderResults,
    renderPhasePlot: (result) => renderPhasePlot(pctx, result),
    renderGroundTrack: (result, context) => renderGroundTrack(pctx, result, context),
    updateGroundTrackMarker: (t) => updateGroundTrackMarker(pctx, t),
    populatePhaseAxisSelectors: (dim) => populatePhaseAxisSelectors(pctx, dim),
    bindPhaseAxisHandlers: (getLastResult) => bindPhaseAxisHandlers(pctx, getLastResult),
    renderWorkflowPanel: (payload) => renderWorkflowPanel(pctx, payload),
    activateWorkflowTab: () => activateWorkflowTab(pctx),
    bindWorkflowPointClick: (handler) => bindWorkflowPointClick(pctx, handler),
  };
}
