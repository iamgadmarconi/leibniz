export function syncWorkflowAxisControls(pctx, payload) {
  if (!pctx.workflowAxisControlsEl || !pctx.workflowTransferPlotViewEl) return;
  const controls = payload?.workflowControls;
  const shouldShow = pctx.activeSecondaryTab === "workflowpanel" && controls?.type === "transfer-plot-view";
  pctx.workflowAxisControlsEl.style.display = shouldShow ? "flex" : "none";
  if (shouldShow && Array.isArray(controls?.options)) {
    pctx.workflowTransferPlotViewEl.innerHTML = "";
    for (const option of controls.options) {
      const opt = pctx.root.createElement("option");
      opt.value = String(option?.value || "");
      opt.textContent = String(option?.label || option?.value || "");
      opt.selected = String(option?.value || "") === String(controls?.value || "");
      pctx.workflowTransferPlotViewEl.appendChild(opt);
    }
    pctx.workflowTransferPlotViewEl.value = String(controls?.value || pctx.workflowTransferPlotViewEl.value || "");
  }
}

export function renderWorkflowPanel(pctx, payload) {
  if (!pctx.workflowPanelPlotEl) return;
  pctx.latestWorkflowPlot = payload || null;
  syncWorkflowAxisControls(pctx, payload);
  if (!pctx.plotly) return;
  const xLabel = String(payload?.xLabel || "x");
  const yLabel = String(payload?.yLabel || "y");
  const title = String(payload?.title || "Workflow plot");
  const extraLayout = { ...(payload?.layout || {}) };
  delete extraLayout.xaxis;
  delete extraLayout.yaxis;
  const payloadTraces = Array.isArray(payload?.traces) ? payload.traces : [];
  const tracesFromPayload = payloadTraces
    .map((trace, idx) => {
      if (Array.isArray(trace?.x) && Array.isArray(trace?.y)) {
        const normalized = {
          ...trace,
          name: String(trace?.name || `Trace ${idx + 1}`),
        };
        if (!normalized.type) normalized.type = "scatter";
        if (normalized.type === "scatter" && !normalized.hovertemplate) {
          normalized.hovertemplate = `${normalized.name}<br>${xLabel}: %{x}<br>${yLabel}: %{y}<extra></extra>`;
        }
        return normalized;
      }
      const points = Array.isArray(trace?.points) ? trace.points : [];
      const validPoints = points.filter((p) => Array.isArray(p) && Number.isFinite(p[0]) && Number.isFinite(p[1]));
      const x = validPoints.map((p) => p[0]);
      const y = validPoints.map((p) => p[1]);
      if (x.length === 0 || y.length === 0 || x.length !== y.length) return null;
      const color = String(trace?.color || "#ff9f43");
      const size = Number.isFinite(Number(trace?.size)) ? Number(trace.size) : 4;
      const opacity = Number.isFinite(Number(trace?.opacity)) ? Number(trace.opacity) : 0.85;
      const mode = typeof trace?.mode === "string" ? trace.mode : "markers";
      const symbol = typeof trace?.symbol === "string" ? trace.symbol : "circle";
      const name = String(trace?.name || `Trace ${idx + 1}`);
      return {
        x,
        y,
        mode,
        name,
        marker: { color, size, opacity, symbol },
        line: { color, width: 1.2 },
        hovertemplate: `${name}<br>${xLabel}: %{x}<br>${yLabel}: %{y}<extra></extra>`,
      };
    })
    .filter(Boolean);
  const points = Array.isArray(payload?.points) ? payload.points : [];
  const validPoints = points.filter((p) => Array.isArray(p) && Number.isFinite(p[0]) && Number.isFinite(p[1]));
  const fallbackX = validPoints.map((p) => p[0]);
  const fallbackY = validPoints.map((p) => p[1]);
  const fallbackTraces = fallbackX.length === fallbackY.length && fallbackX.length > 0
    ? [
        {
          x: fallbackX,
          y: fallbackY,
          mode: "markers",
          marker: { color: "#ff9f43", size: 4, opacity: 0.85 },
          hovertemplate: `${xLabel}: %{x}<br>${yLabel}: %{y}<extra></extra>`,
        },
      ]
    : [];
  const traces = tracesFromPayload.length > 0 ? tracesFromPayload : fallbackTraces;
  const annotations = traces.length > 0
    ? []
    : [
        {
          xref: "paper",
          yref: "paper",
          x: 0.5,
          y: 0.5,
          showarrow: false,
          font: { color: "#8b8fa3", size: 12 },
          text: "No workflow data to display.",
        },
      ];
  pctx.plotly.react(
    pctx.workflowPanelPlotEl.id,
    traces,
    {
      ...pctx.plotLayout,
      autosize: true,
      xaxis: {
        ...pctx.plotLayout.xaxis,
        title: { text: xLabel, standoff: 14 },
        automargin: true,
        ...(payload?.layout?.xaxis || {}),
      },
      yaxis: {
        ...pctx.plotLayout.yaxis,
        title: { text: yLabel, standoff: 14 },
        automargin: true,
        ...(payload?.layout?.yaxis || {}),
      },
      title: {
        text: title,
        font: { color: "#8b8fa3", size: 12 },
        y: 0.98,
        yanchor: "top",
        x: 0.5,
        xanchor: "center",
      },
      margin: {
        ...pctx.plotLayout.margin,
        t: Math.max(Number(pctx.plotLayout.margin?.t || 0), 40),
        r: 20,
        b: 38,
      },
      annotations,
      showlegend: typeof payload?.showLegend === "boolean" ? payload.showLegend : tracesFromPayload.length > 1,
      ...extraLayout,
    },
    { ...pctx.plotConfig, ...(payload?.config || {}) },
  );
  requestAnimationFrame(() => {
    pctx.plotly.Plots.resize(pctx.workflowPanelPlotEl);
  });
  attachWorkflowPointClickListener(pctx);
  if (pctx.workflowPanelMetaEl) {
    if (typeof payload?.metaHtml === "string" && payload.metaHtml.trim()) {
      pctx.workflowPanelMetaEl.innerHTML = payload.metaHtml;
      return;
    }
    const rows = Array.isArray(payload?.coefficients) ? payload.coefficients : [];
    if (rows.length === 0) {
      pctx.workflowPanelMetaEl.innerHTML = '<div class="workflow-meta-empty">No coefficient table available.</div>';
    } else {
      const tableRows = rows
        .map(
          (row) =>
            `<tr><td class="workflow-coeff-term">${String(row.term || "")}</td><td class="workflow-coeff-value">${String(row.value || "")}</td></tr>`,
        )
        .join("");
      pctx.workflowPanelMetaEl.innerHTML = `
        <div class="workflow-meta-title">Center manifold coefficients</div>
        <table class="workflow-coeff-table">
          <thead><tr><th>Term</th><th>Value</th></tr></thead>
          <tbody>${tableRows}</tbody>
        </table>
      `;
    }
  }
}

export function activateWorkflowTab(pctx) {
  const btn = pctx.root.querySelector('.secondary-panel .tabs button[data-tab="workflowpanel"]');
  if (btn) btn.click();
}

function attachWorkflowPointClickListener(pctx) {
  if (!pctx.workflowPanelPlotEl) return;
  if (typeof pctx.workflowPanelPlotEl.on !== "function") return;
  if (pctx.workflowPointClickListener && typeof pctx.workflowPanelPlotEl.removeListener === "function") {
    pctx.workflowPanelPlotEl.removeListener("plotly_click", pctx.workflowPointClickListener);
    pctx.workflowPointClickListener = null;
  }
  if (!pctx.workflowPointClickHandler) return;
  pctx.workflowPointClickListener = (eventData) => {
    const point = eventData?.points?.[0];
    if (!point) return;
    pctx.workflowPointClickHandler({
      x: point.x,
      y: point.y,
      traceType: point?.data?.type,
      traceName: point?.data?.name,
      customdata: point?.customdata,
      curveNumber: point?.curveNumber,
      pointNumber: point?.pointNumber,
      eventData,
    });
  };
  pctx.workflowPanelPlotEl.on("plotly_click", pctx.workflowPointClickListener);
}

export function bindWorkflowPointClick(pctx, handler) {
  pctx.workflowPointClickHandler = typeof handler === "function" ? handler : null;
  attachWorkflowPointClickListener(pctx);
}
