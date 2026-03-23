import { findGraphDiv } from "./utils.js";
import { renderPhasePlot } from "./phase-plot.js";
import { renderPerturbationPlot } from "./perturbation-plot.js";
import { renderGroundTrack } from "./ground-track.js";
import { renderWorkflowPanel, syncWorkflowAxisControls } from "./workflow-panel.js";
import {
  renderSensorCoverage,
  renderCommsAccess,
  applySensorOverlays,
  syncSensorViewConfig,
} from "./coverage/index.js";

export function attachMiddleMousePan(root, plotly) {
  const plotArea = root.querySelector(".secondary-panel .plot-area");
  if (!plotArea) return;

  let panState = null;

  function onMouseDown(e) {
    if (e.button !== 1) return;
    const gd = findGraphDiv(e.target);
    if (!gd || !plotArea.contains(gd)) return;
    e.preventDefault();
    e.stopPropagation();
    const layout = gd._fullLayout;
    if (!layout?.xaxis?.range || !layout?.yaxis?.range) return;
    panState = {
      gd,
      startX: e.clientX,
      startY: e.clientY,
      xRange: [layout.xaxis.range[0], layout.xaxis.range[1]],
      yRange: [layout.yaxis.range[0], layout.yaxis.range[1]],
    };
    document.addEventListener("mousemove", onMouseMove, { passive: false, capture: true });
    document.addEventListener("mouseup", onMouseUp, { capture: true });
  }

  function onMouseMove(e) {
    if (!panState) return;
    e.preventDefault();
    e.stopPropagation();
    const { gd, startX, startY, xRange, yRange } = panState;
    const layout = gd._fullLayout;
    const size = layout?._size;
    if (!size) return;

    const plotW = size.w - (size.l || 0) - (size.r || 0);
    const plotH = size.h - (size.t || 0) - (size.b || 0);
    if (plotW <= 0 || plotH <= 0) return;

    const dx = e.clientX - startX;
    const dy = e.clientY - startY;

    const xSpan = xRange[1] - xRange[0];
    const ySpan = yRange[1] - yRange[0];
    const xDelta = (-dx / plotW) * xSpan;
    const yDelta = (dy / plotH) * ySpan;

    panState.startX = e.clientX;
    panState.startY = e.clientY;
    panState.xRange = [xRange[0] + xDelta, xRange[1] + xDelta];
    panState.yRange = [yRange[0] + yDelta, yRange[1] + yDelta];

    plotly.relayout(gd, {
      "xaxis.range": panState.xRange,
      "yaxis.range": panState.yRange,
    });
  }

  function onMouseUp(e) {
    if (panState) {
      e.preventDefault();
      e.stopPropagation();
    }
    panState = null;
    document.removeEventListener("mousemove", onMouseMove, { capture: true });
    document.removeEventListener("mouseup", onMouseUp, { capture: true });
  }

  plotArea.addEventListener("mousedown", onMouseDown, { passive: false, capture: true });
}

export function bindPhaseAxisHandlers(pctx, getLastResult) {
  if (typeof getLastResult !== "function") {
    throw new Error("bindPhaseAxisHandlers requires getLastResult");
  }

  pctx.phaseXSelectEl.onchange = () => {
    if (getLastResult()) renderPhasePlot(pctx);
  };
  pctx.phaseYSelectEl.onchange = () => {
    if (getLastResult()) renderPhasePlot(pctx);
  };
  if (pctx.hasPerturbationsPanel) {
    pctx.pertTermSelectEl.onchange = () => {
      if (getLastResult()) renderPerturbationPlot(pctx);
    };
    pctx.pertComponentSelectEl.onchange = () => {
      if (getLastResult()) renderPerturbationPlot(pctx);
    };
  }

  // Shared spacecraft selector — re-render active tab on change
  if (pctx.plotScSelectEl) {
    pctx.plotScSelectEl.onchange = () => {
      const result = getLastResult();
      if (!result) return;
      const tab = pctx.activeSecondaryTab;
      if (tab === "timeseries") pctx.rerenderTimeseries();
      if (tab === "phase") renderPhasePlot(pctx);
      if (tab === "perturbations" && pctx.hasPerturbationsPanel) renderPerturbationPlot(pctx);
      if (tab === "groundtrack") {
        renderGroundTrack(pctx, result, {
          frameType: pctx.latestFrameType,
          referenceBody: pctx.latestReferenceBody,
          currentTime: pctx.latestCurrentTime,
        });
      }
      if (tab === "sensorCoverage") {
        applySensorOverlays(pctx);
        void renderSensorCoverage(pctx);
      }
      if (tab === "commsAccess") {
        void pctx.ensurePlotly().then(() => renderCommsAccess(pctx));
      }
      syncSensorViewConfig(pctx);
    };
  }

  pctx.root.querySelectorAll(".secondary-panel .tabs button[data-tab]").forEach((btn) => {
    btn.onclick = () => {
      const tab = btn.dataset.tab;
      pctx.activeSecondaryTab = tab;
      if (tab === "perturbations" && !pctx.hasPerturbationsPanel) {
        return;
      }

      pctx.root.querySelectorAll(".secondary-panel .tabs button[data-tab]").forEach((peerBtn) => {
        peerBtn.classList.remove("active");
      });
      btn.classList.add("active");

      pctx.root.querySelectorAll(".secondary-panel .plot-area > div").forEach((plotDiv) => {
        plotDiv.style.display = plotDiv.id === tab ? "" : "none";
      });
      pctx.phaseAxisControlsEl.style.display = tab === "phase" ? "flex" : "none";
      syncWorkflowAxisControls(pctx, pctx.latestWorkflowPlot);
      if (pctx.hasPerturbationsPanel) {
        pctx.perturbationAxisControlsEl.style.display = tab === "perturbations" ? "flex" : "none";
      }

      const result = getLastResult();
      if (tab === "workflowpanel" && pctx.latestWorkflowPlot) {
        void pctx.ensurePlotly().then(() => renderWorkflowPanel(pctx, pctx.latestWorkflowPlot));
      }
      if (result) {
        if (tab === "phase") renderPhasePlot(pctx);
        if (tab === "perturbations" && pctx.hasPerturbationsPanel) renderPerturbationPlot(pctx);
        if (tab === "groundtrack") {
          renderGroundTrack(pctx, result, {
            frameType: pctx.latestFrameType,
            referenceBody: pctx.latestReferenceBody,
            currentTime: pctx.latestCurrentTime,
          });
        }
        if (tab === "sensorCoverage") {
          void renderSensorCoverage(pctx);
        }
        if (tab === "commsAccess") {
          void pctx.ensurePlotly().then(() => renderCommsAccess(pctx));
        }
      }
      const target = tab === "perturbations" && pctx.hasPerturbationsPanel
        ? pctx.perturbationsPlotEl
        : tab === "workflowpanel"
          ? pctx.workflowPanelPlotEl
          : tab === "groundtrack"
            ? pctx.groundTrackPlotEl
            : tab === "commsAccess"
              ? pctx.commsAccessPlotEl
              : pctx.root.getElementById(tab);
      if (target) {
        void pctx.ensurePlotly().then((pl) => {
          requestAnimationFrame(() => {
            pl.Plots.resize(target);
          });
        });
      }
    };
  });
}
