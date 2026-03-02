const DEFAULT_PLOT_LAYOUT = {
  paper_bgcolor: "#1a1d27",
  plot_bgcolor: "#1a1d27",
  font: { color: "#e0e0e6", size: 11 },
  margin: { l: 50, r: 20, t: 10, b: 40 },
  xaxis: { gridcolor: "#2a2d3a", zerolinecolor: "#2a2d3a" },
  yaxis: { gridcolor: "#2a2d3a", zerolinecolor: "#2a2d3a" },
};

const DEFAULT_PLOT_CONFIG = { responsive: true, displayModeBar: false };
const DEFAULT_BASE_STATE_NAMES = ["x", "y", "z", "vx", "vy", "vz"];

function getRequiredElement(root, id) {
  const el = root.getElementById(id);
  if (!el) throw new Error(`Missing required element #${id}`);
  return el;
}

function getStateLabels(dim, baseStateNames) {
  return Array.from({ length: dim }, (_, idx) => baseStateNames[idx] || `y[${idx}]`);
}

function getDefaultPhaseYIndex(dim) {
  if (dim <= 1) return 0;
  return dim > 3 ? 3 : 1;
}

function parseAxisIndex(value, fallback, dim) {
  const idx = parseInt(value, 10);
  if (Number.isNaN(idx)) return fallback;
  return Math.max(0, Math.min(dim - 1, idx));
}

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
  if (!plotly) {
    throw new Error("createPlotController requires Plotly");
  }

  const timeseriesEl = getRequiredElement(root, "timeseries");
  const phaseEl = getRequiredElement(root, "phase");
  const diagPanelEl = getRequiredElement(root, "diagPanel");
  const phaseXSelectEl = getRequiredElement(root, "phaseXSelect");
  const phaseYSelectEl = getRequiredElement(root, "phaseYSelect");
  const phaseAxisControlsEl = getRequiredElement(root, "phaseAxisControls");

  function populatePhaseAxisSelectors(dim) {
    const labels = getStateLabels(dim, baseStateNames);
    const prevX = parseAxisIndex(phaseXSelectEl.value, 0, Math.max(1, dim));
    const prevY = parseAxisIndex(phaseYSelectEl.value, getDefaultPhaseYIndex(dim), Math.max(1, dim));

    phaseXSelectEl.innerHTML = "";
    phaseYSelectEl.innerHTML = "";

    for (const [idx, label] of labels.entries()) {
      const xOpt = root.createElement("option");
      xOpt.value = String(idx);
      xOpt.textContent = label;
      phaseXSelectEl.appendChild(xOpt);

      const yOpt = root.createElement("option");
      yOpt.value = String(idx);
      yOpt.textContent = label;
      phaseYSelectEl.appendChild(yOpt);
    }

    if (dim === 0) {
      phaseXSelectEl.disabled = true;
      phaseYSelectEl.disabled = true;
      return;
    }

    phaseXSelectEl.disabled = false;
    phaseYSelectEl.disabled = dim < 2;
    phaseXSelectEl.value = String(Math.min(prevX, dim - 1));
    phaseYSelectEl.value = String(Math.min(prevY, dim - 1));
  }

  function renderPhasePlot(result) {
    const states = result && result.states;
    if (!states || states.length === 0 || !states[0] || states[0].length === 0) return;

    const dim = states[0].length;
    const labels = getStateLabels(dim, baseStateNames);
    const cols = (idx) => states.map((row) => row[idx]);
    const xIdx = parseAxisIndex(phaseXSelectEl.value, 0, dim);
    const yIdx = parseAxisIndex(phaseYSelectEl.value, getDefaultPhaseYIndex(dim), dim);

    plotly.react(
      phaseEl.id,
      [
        {
          x: cols(xIdx),
          y: cols(yIdx),
          mode: "lines",
          line: { color: "#4cdf8b", width: 1.5 },
          hovertemplate: `${labels[xIdx]}: %{x}<br>${labels[yIdx]}: %{y}<extra></extra>`,
        },
      ],
      {
        ...plotLayout,
        xaxis: { ...plotLayout.xaxis, title: labels[xIdx] },
        yaxis: { ...plotLayout.yaxis, title: labels[yIdx] },
      },
      plotConfig,
    );
  }

  function renderResults(result) {
    diagPanelEl.innerHTML = `
    <span>Accepted: <b>${result.diagnostics.accepted_steps}</b></span>
    <span>Rejected: <b>${result.diagnostics.rejected_steps}</b></span>
    <span>Wall time: <b>${result.diagnostics.wall_time_ms.toFixed(2)} ms</b></span>
    <span>Points: <b>${result.times.length}</b></span>
  `;

    const states = result.states;
    const dim = states[0].length;
    const cols = (idx) => states.map((row) => row[idx]);
    const stateLabels = getStateLabels(dim, baseStateNames);
    const traces = [];
    for (let idx = 0; idx < Math.min(dim, 6); idx += 1) {
      traces.push({
        x: result.times,
        y: cols(idx),
        name: stateLabels[idx],
        mode: "lines",
      });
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

    populatePhaseAxisSelectors(dim);
    renderPhasePlot(result);
  }

  function bindPhaseAxisHandlers(getLastResult) {
    if (typeof getLastResult !== "function") {
      throw new Error("bindPhaseAxisHandlers requires getLastResult");
    }

    phaseXSelectEl.onchange = () => {
      const result = getLastResult();
      if (result) renderPhasePlot(result);
    };
    phaseYSelectEl.onchange = () => {
      const result = getLastResult();
      if (result) renderPhasePlot(result);
    };

    root.querySelectorAll(".secondary-panel .tabs button[data-tab]").forEach((btn) => {
      btn.onclick = () => {
        root.querySelectorAll(".secondary-panel .tabs button[data-tab]").forEach((peerBtn) => {
          peerBtn.classList.remove("active");
        });
        btn.classList.add("active");

        const tab = btn.dataset.tab;
        root.querySelectorAll(".secondary-panel .plot-area > div").forEach((plotDiv) => {
          plotDiv.style.display = plotDiv.id === tab ? "" : "none";
        });
        phaseAxisControlsEl.style.display = tab === "phase" ? "flex" : "none";

        const result = getLastResult();
        if (result) {
          if (tab === "phase") renderPhasePlot(result);
          const target = root.getElementById(tab);
          if (target) plotly.Plots.resize(target);
        }
      };
    });
  }

  return {
    renderResults,
    renderPhasePlot,
    populatePhaseAxisSelectors,
    bindPhaseAxisHandlers,
  };
}

export {
  DEFAULT_BASE_STATE_NAMES,
  DEFAULT_PLOT_CONFIG,
  DEFAULT_PLOT_LAYOUT,
};
