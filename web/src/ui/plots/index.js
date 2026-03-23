import {
  DEFAULT_PLOT_LAYOUT,
  DEFAULT_PLOT_CONFIG,
  DEFAULT_BASE_STATE_NAMES,
  PLOT_SC_SELECT_ALL,
} from "./constants.js";
import { getRequiredElement, getOptionalElement, getStateLabels } from "./utils.js";
import { preloadPlotAssets } from "./assets.js";
import { populatePhaseAxisSelectors, renderPhasePlot } from "./phase-plot.js";
import { renderPerturbationPlot } from "./perturbation-plot.js";
import { renderGroundTrack, updateGroundTrackMarker } from "./ground-track.js";
import { renderWorkflowPanel, activateWorkflowTab, bindWorkflowPointClick } from "./workflow-panel.js";
import { initCoverage, runSensorCoverage, renderSensorCoverage, renderCommsAccess, updateCoverageMarker } from "./coverage/index.js";
import { attachMiddleMousePan, bindPhaseAxisHandlers } from "./tab-bindings.js";
import { loadPlotly } from "./plotly-loader.js";
import { normalizeDiagnostics } from "../../data/normalize.js";

export { preloadPlotAssets, PLOT_SC_SELECT_ALL };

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
  const sensorCoverageMetaEl = getOptionalElement(root, "sensorCoverageMeta");
  const commsAccessPlotEl = getOptionalElement(root, "commsAccessPlot");
  const commsAccessMetaEl = getOptionalElement(root, "commsAccessMeta");
  const plotScSelectorEl = getOptionalElement(root, "plotScSelector");
  const plotScSelectEl = getOptionalElement(root, "plotScSelect");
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
    plotScSelectorEl,
    plotScSelectEl,
    perturbationsPlotEl,
    pertTermSelectEl,
    pertComponentSelectEl,
    perturbationAxisControlsEl,
    hasPerturbationsPanel,
    sensorCoverageMetaEl,
    commsAccessPlotEl,
    commsAccessMetaEl,
    // Comms access uses the plot element for the Plotly timeline
    get coveragePlotEl() { return commsAccessPlotEl; },
    diagPanelEl,
    phaseXSelectEl,
    phaseYSelectEl,
    phaseAxisControlsEl,
    latestResult: null,
    latestFrameType: "body_inertial",
    latestReferenceBody: "earth",
    latestCentralBody: null,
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

    /**
     * Trajectory for time series / phase / diagnostics.
     * When "All spacecraft (overlay)" is selected, uses the first trajectory so those plots stay defined.
     */
    selectedTrajectory() {
      const raw = plotScSelectEl?.value ?? "0";
      if (raw === PLOT_SC_SELECT_ALL) {
        return pctx.latestResult?.trajectories?.[0] ?? null;
      }
      const idx = parseInt(raw, 10);
      const i = Number.isFinite(idx) && idx >= 0 ? idx : 0;
      return pctx.latestResult?.trajectories?.[i] ?? null;
    },
  };

  if (!hasPerturbationsPanel) {
    root.querySelectorAll('.secondary-panel .tabs button[data-tab="perturbations"]').forEach((btn) => {
      btn.style.display = "none";
    });
  }

  initCoverage(pctx);

  /** Populate the shared spacecraft selector from result.trajectories. */
  function syncScSelector(result) {
    if (!plotScSelectEl || !plotScSelectorEl) return;
    const trajectories = result?.trajectories ?? [];
    if (trajectories.length <= 1) {
      plotScSelectorEl.style.display = "none";
      plotScSelectEl.innerHTML = "";
      return;
    }
    plotScSelectorEl.style.display = "";
    const prev = plotScSelectEl.value;
    plotScSelectEl.innerHTML = [
      `<option value="${PLOT_SC_SELECT_ALL}">All spacecraft (overlay)</option>`,
      ...trajectories.map(
        (t, i) => `<option value="${i}">${t.name || `Spacecraft ${i + 1}`}</option>`,
      ),
    ].join("");
    const prevAll = prev === PLOT_SC_SELECT_ALL;
    const prevIdx = parseInt(prev, 10);
    const prevIdxOk = prev !== "" && Number.isFinite(prevIdx) && prevIdx >= 0 && prevIdx < trajectories.length;
    plotScSelectEl.value = prevAll || prevIdxOk ? prev : "0";
  }

  async function ensurePlotly() {
    if (pctx.plotly) return pctx.plotly;
    pctx.plotly = await loadPlotly();
    return pctx.plotly;
  }

  pctx.ensurePlotly = ensurePlotly;

  async function renderWorkflowPanelAsync(payload) {
    await ensurePlotly();
    renderWorkflowPanel(pctx, payload);
  }

  async function resizeWorkflowPanel() {
    const pl = await ensurePlotly();
    if (!pctx.workflowPanelPlotEl) return;
    requestAnimationFrame(() => pl.Plots.resize(pctx.workflowPanelPlotEl));
  }

  // Attach middle-mouse pan — needs plotly, so we lazily resolve it.
  ensurePlotly().then((pl) => attachMiddleMousePan(root, pl));

  /** Re-render timeseries for the current selection (async — needs plotly). */
  pctx.rerenderTimeseries = async () => {
    const pl = await ensurePlotly();
    renderTimeseries(pl);
  };

  /** Render timeseries plot for the currently selected trajectory. */
  function renderTimeseries(plotly) {
    const traj = pctx.selectedTrajectory();
    const states = traj?.states;
    const times = traj?.times;
    const hasStateRows = Array.isArray(states) && states.length > 0 && Array.isArray(states[0]);
    const dim = hasStateRows ? states[0].length : 0;
    const cols = (idx) => states.map((row) => row[idx]);
    const stateLabels = getStateLabels(dim, baseStateNames);
    const traces = [];
    if (hasStateRows) {
      for (let idx = 0; idx < Math.min(dim, 6); idx += 1) {
        traces.push({
          x: times,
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
    return dim;
  }

  async function renderResults(result, context = {}) {
    const plotly = await ensurePlotly();

    pctx.latestResult = result;
    pctx.latestFrameType = context.frameType || pctx.latestFrameType;
    pctx.latestReferenceBody = context.referenceBody || pctx.latestReferenceBody;
    pctx.latestCentralBody = context.centralBody || pctx.latestCentralBody;

    syncScSelector(result);

    const diag = normalizeDiagnostics(result);
    const traj = pctx.selectedTrajectory();
    diagPanelEl.innerHTML = `
    <span>Accepted: <b>${diag.accepted_steps}</b></span>
    <span>Rejected: <b>${diag.rejected_steps}</b></span>
    <span>Wall time: <b>${diag.wall_time_ms.toFixed(2)} ms</b></span>
    <span>Points: <b>${traj?.times?.length ?? 0}</b></span>
  `;

    const dim = renderTimeseries(plotly);
    populatePhaseAxisSelectors(pctx, dim);
    renderPhasePlot(pctx);
    if (hasPerturbationsPanel) {
      renderPerturbationPlot(pctx);
    }
    renderGroundTrack(pctx, result, {
      frameType: pctx.latestFrameType,
      referenceBody: pctx.latestReferenceBody,
      currentTime: traj?.times?.[0] ?? null,
    });

    const sensorCoverageTabBtn = root.getElementById("sensorCoverageTabBtn");
    if (sensorCoverageTabBtn) sensorCoverageTabBtn.style.display = "";
    const commsAccessTabBtn = root.getElementById("commsAccessTabBtn");
    if (commsAccessTabBtn) commsAccessTabBtn.style.display = "";
  }

  return {
    renderResults,
    renderPhasePlot: () => renderPhasePlot(pctx),
    renderGroundTrack: (result, context) => renderGroundTrack(pctx, result, context),
    updateGroundTrackMarker: (t) => updateGroundTrackMarker(pctx, t),
    populatePhaseAxisSelectors: (dim) => populatePhaseAxisSelectors(pctx, dim),
    bindPhaseAxisHandlers: (getLastResult) => bindPhaseAxisHandlers(pctx, getLastResult),
    renderWorkflowPanel: renderWorkflowPanelAsync,
    activateWorkflowTab: () => activateWorkflowTab(pctx),
    resizeWorkflowPanel,
    bindWorkflowPointClick: (handler) => bindWorkflowPointClick(pctx, handler),
    renderSensorCoverage: () => renderSensorCoverage(pctx),
    renderCommsAccess: () => renderCommsAccess(pctx),
    updateCoverageMarker: (t) => updateCoverageMarker(pctx, t),
    runSensorCoverage: () => runSensorCoverage(pctx),
  };
}
